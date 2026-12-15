#!/usr/bin/env python3
"""End-to-end integration tests for robotd's controller API + Python duckctrl client.

Suites:
  fake    : host robotd --fake --no-policy (claim, robot.state targets, lease conflict,
            expiry->hold, relax override, plugin load & execution)
  sim     : MuJoCo body_server + host robotd --sim (external controller holds the
            simulated duck standing upright at HOME stiffness + clean handback)
  feetech : native Feetech backend over tools/feetech-emu PTY (torque-off smoke,
            real per-joint HD1910 reg 48..51 writes + readback confirmation in wire
            transaction log, and model-P restoration on leaving custom mode)
  all     : run fake + sim + feetech
"""

from __future__ import annotations

import argparse
import json
import math
import os
import select
import shutil
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

TESTS_DIR = Path(__file__).resolve().parent
PYTHON_DIR = TESTS_DIR.parent
FW_DIR = PYTHON_DIR.parent.parent
sys.path.insert(0, str(PYTHON_DIR))
sys.path.insert(0, str(FW_DIR / "tools" / "feetech-emu"))

from duckctrl import ALL_JOINTS_MASK, Client, NUM_JOINTS
from duckctrl.client import RpcError
from duckctrl.recorder import read_records
from duckctrl.shm import COMMAND_FAILED, COMMAND_TRANSMITTED, COMMAND_BACKEND_ADJUSTED
import duckctrl.shm as shm_module


def write_with_timestamp(lease, target, timestamp_ns, **kwargs):
    """Publish a frame with a controlled production time for freshness tests."""
    original = shm_module.monotonic_ns
    try:
        shm_module.monotonic_ns = lambda: timestamp_ns
        lease.write(target, **kwargs)
    finally:
        shm_module.monotonic_ns = original


def stop_proc(proc: subprocess.Popen[object] | None) -> None:
    if proc is None or proc.poll() is not None:
        return
    proc.terminate()
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()


def wait_socket(path: Path, proc: subprocess.Popen[object], timeout_s: float = 10.0) -> None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if proc.poll() is not None:
            raise RuntimeError(f"process exited early with rc={proc.returncode}")
        if path.exists():
            return
        time.sleep(0.05)
    raise TimeoutError(f"socket {path} did not appear within {timeout_s}s")


def run_lockstep_sine(
    sock: Path,
    read_state,
    joint: int,
    *,
    amp: float = 0.2,
    kp: int = 8,
    duration: float = 1.2,
) -> dict:
    """Run `duckctrl.examples.sine_hold --sync lockstep` as its own process.

    This is the documented client contract exercised for real: the example reads
    `snap.tick` and writes the frame that targets it, so the robotd tick a client can
    see must be the tick the motor loop is still waiting for. While it runs, sample the
    state region and record, per completed tick, whether the lease's command was the one
    applied (`confirmed_kp == kp`) and how long the sensor read preceded the post-apply
    publication, which bounds the lockstep wait for that tick.
    """
    env = {**os.environ, "PYTHONPATH": str(PYTHON_DIR)}
    proc = subprocess.Popen(
        [
            sys.executable,
            "-m",
            "duckctrl.examples.sine_hold",
            "--socket",
            str(sock),
            "--joint",
            str(joint),
            "--amp",
            str(amp),
            "--kp",
            str(kp),
            "--sync",
            "lockstep",
            "--duration",
            str(duration),
        ],
        cwd=str(FW_DIR),
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    ticks: dict[int, dict] = {}
    try:
        while proc.poll() is None:
            try:
                snap = read_state()
            except TimeoutError:
                # The producer only holds the slot open for the duration of one payload
                # copy; a reader that lands inside it must retry, not fail the run.
                continue
            if snap is None or not snap.tick:
                time.sleep(0.002)
                continue
            # A tick's own apply is the post-apply publication; the sensor-stage frame for
            # the tick carries the *previous* tick's applied outcome.
            if snap.applied_tick == snap.tick and snap.tick not in ticks:
                ticks[snap.tick] = {
                    "kp": snap.confirmed_kp[joint],
                    "lag_ns": snap.t_publish_ns - snap.t_read_ns,
                    "target": snap.transmitted_targets_rad[joint],
                }
    finally:
        try:
            output, _ = proc.communicate(timeout=20)
        except subprocess.TimeoutExpired:
            stop_proc(proc)
            output = ""
    targets = [row["target"] for row in ticks.values()]
    return {
        "rc": proc.returncode,
        "output": output or "",
        "ticks": len(ticks),
        "applied": sum(1 for row in ticks.values() if row["kp"] == kp),
        "lags_ns": sorted(row["lag_ns"] for row in ticks.values()),
        "span": (max(targets) - min(targets)) if targets else 0.0,
    }


class StateSubscriber:
    """Separate Unix socket subscribed to `robot.state` notifications."""

    def __init__(self, sock_path: Path) -> None:
        self._sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self._sock.settimeout(5.0)
        self._sock.connect(str(sock_path))
        self._file = self._sock.makefile("rwb", buffering=0)
        self._file.write(
            (json.dumps({"jsonrpc": "2.0", "id": 1, "method": "robot.subscribe", "params": {"hz": 50}}) + "\n").encode()
        )
        ack = json.loads(self._file.readline().decode())
        assert ack["result"]["accepted"], ack

    def next_state(self) -> dict:
        while True:
            ev = json.loads(self._file.readline().decode())
            if ev.get("method") == "robot.state":
                return ev["params"]

    def await_state(self, predicate, timeout_s: float = 3.0) -> dict:
        deadline = time.monotonic() + timeout_s
        last = None
        while time.monotonic() < deadline:
            last = self.next_state()
            if predicate(last):
                return last
        raise AssertionError(f"robot.state predicate never satisfied; last={last}")

    def close(self) -> None:
        self._file.close()
        self._sock.close()


def run_fake_suite(robotd_bin: Path) -> None:
    tmpdir = Path(tempfile.mkdtemp(prefix="duck-int-fake-"))
    proc = None
    sub = None
    try:
        sock = tmpdir / "robotd.sock"
        log = (tmpdir / "robotd.log").open("w")
        proc = subprocess.Popen(
            [str(robotd_bin), "--fake", "--no-policy", "--socket", str(sock)],
            stdout=log,
            stderr=subprocess.STDOUT,
        )
        wait_socket(sock, proc)

        # Build both example plugins into tmpdir.
        hold_so = tmpdir / "hold_plugin.so"
        sine_so = tmpdir / "rust_sine_plugin.so"
        subprocess.run(
            [
                "cc",
                "-shared",
                "-fPIC",
                "-O2",
                "-I",
                str(FW_DIR / "duck-control" / "include"),
                str(FW_DIR / "clients" / "examples" / "hold_plugin.c"),
                "-o",
                str(hold_so),
            ],
            check=True,
        )
        subprocess.run(
            [
                "rustc",
                "--edition=2024",
                "--crate-type=cdylib",
                "-O",
                str(FW_DIR / "clients" / "rust-sine-plugin" / "src" / "lib.rs"),
                "-o",
                str(sine_so),
            ],
            check=True,
        )

        sub = StateSubscriber(sock)
        with Client(str(sock)) as c1, Client(str(sock)) as c2:
            hello = c1.hello()
            assert hello["api_version"] == 43
            layout = c1.layout()
            assert layout["abi_version"] == 2
            assert layout["state_size"] == 1008 and layout["cmd_size"] == 320
            c1.open_state()

            for hz in (75, 125, 500):
                assert not c1.set_loop_rate(hz)["accepted"], hz
            for hz in (50, 100, 150, 200, 50):
                assert c1.set_loop_rate(hz)["accepted"], hz

            # Torque-off: SHM state streams, but setMode(external) is refused.
            snap = c1.wait_next_tick(0)
            assert not snap.ready and not snap.torque_on
            assert snap.confirmed_kp == (0,) * 15 and snap.confirmed_kd == (0,) * 15 and snap.confirmed_torque_limit == (0,) * 15
            refused = c1.set_mode("external")
            assert not refused["accepted"], refused

            # Limp during HOME must cut actual torque and cancel the ramp.
            assert c1.init()["accepted"]
            time.sleep(0.25)
            snap = c1.read_state()
            assert snap and not snap.ready, snap
            homing_torque = snap.torque_on
            # R8: confirmed gains reflect armed P5/D0/1000 during stock HOME.
            assert snap.confirmed_kp == (5,) * 15 and snap.confirmed_kd == (0,) * 15 and snap.confirmed_torque_limit == (1000,) * 15, snap
            assert c1.set_mode("limp")["accepted"]
            time.sleep(2.1)
            snap = c1.read_state()
            assert snap and not snap.ready and not snap.torque_on, snap
            assert snap.confirmed_kp == (0,) * 15 and snap.confirmed_kd == (0,) * 15 and snap.confirmed_torque_limit == (0,) * 15, snap
            assert homing_torque, "SHM must report confirmed torque during HOME"

            # Bring up via robot.init -> Ready and record stock HOME/Ready confirmed gains (R8).
            stock_rec = tmpdir / "fake-stock-home.bin"
            assert c1.recorder_start(str(stock_rec))["accepted"]
            assert c1.init()["accepted"]
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline:
                snap = c1.read_state()
                if snap and snap.ready:
                    break
                time.sleep(0.05)
            assert snap and snap.ready
            assert snap.confirmed_kp == (5,) * 15 and snap.confirmed_kd == (0,) * 15 and snap.confirmed_torque_limit == (1000,) * 15, snap
            assert c1.recorder_stop()["accepted"]
            stock_rows = read_records(stock_rec)
            armed_rows = [r for r in stock_rows if r.flags & shm_module.STATE_FLAG_TORQUE_ON]
            assert armed_rows, "expected armed records during stock HOME/Ready"
            assert all(
                r.confirmed_kp == (5,) * 15 and r.confirmed_kd == (0,) * 15 and r.confirmed_torque_limit == (1000,) * 15
                for r in armed_rows
            ), armed_rows[0]
            home_pose = list(snap.positions_rad)

            # A FIFO without a reader must be rejected without blocking the motor loop.
            fifo = tmpdir / "recorder.fifo"
            os.mkfifo(fifo)
            tick_before = snap.tick
            fifo_result = c1.recorder_start(str(fifo))
            assert not fifo_result["accepted"], fifo_result
            time.sleep(0.15)
            snap = c1.read_state()
            assert snap.tick >= tick_before + 3, (tick_before, snap.tick, fifo_result)
            protected = tmpdir / "protected.bin"
            protected.write_bytes(b"do not truncate")
            link = tmpdir / "recorder-link"
            link.symlink_to(protected)
            assert not c1.recorder_start(str(link))["accepted"]
            assert protected.read_bytes() == b"do not truncate"
            assert not c1.recorder_start("/dev/null")["accepted"]

            # Re-HOME while custom gains are active must restore the normal profile.
            with c1.claim(ALL_JOINTS_MASK, ttl_ms=4000, command_max_age_ms=400) as lease:
                assert c1.set_mode("external")["accepted"]
                snap = c1.read_state()
                lease.write(list(snap.positions_rad), kp=8, kd=3, torque_limit=800)
                time.sleep(0.15)
                assert c1.read_state().confirmed_kp[0] == 8
                assert c1.init()["accepted"]
                time.sleep(0.15)
                assert not c1.read_state().ready
                deadline = time.monotonic() + 4
                while time.monotonic() < deadline and not c1.read_state().ready:
                    time.sleep(0.05)
                assert c1.read_state().ready
                assert c1.set_mode("hold")["accepted"]
                snap = c1.read_state()
                assert (snap.confirmed_kp[0], snap.confirmed_kd[0], snap.confirmed_torque_limit[0]) == (5, 0, 1000)
                assert c1.set_mode("builtin-policy")["accepted"]

            # Lockstep: the example controller writes the frame for the tick it can see,
            # so that tick must be published before the motor thread waits for it, and the
            # wait must end when the frame arrives rather than burning its whole budget.
            lockstep = run_lockstep_sine(sock, c1.read_state, 7, amp=0.2, kp=8, duration=1.2)
            assert lockstep["rc"] == 0, lockstep
            assert "cleanly released lease" in lockstep["output"], lockstep["output"]
            assert lockstep["ticks"] >= 30, lockstep
            assert lockstep["applied"] * 10 >= lockstep["ticks"] * 8, lockstep
            assert lockstep["span"] > 0.15, lockstep
            lags = lockstep["lags_ns"]
            assert lags[len(lags) // 2] < 2_500_000, (
                f"median sensor->post-apply publication lag {lags[len(lags) // 2] / 1e6:.3f} ms "
                "is the whole 4 ms lockstep deadline: the wait is not returning when the frame arrives"
            )
            print(f"    lockstep sine: {lockstep['applied']}/{lockstep['ticks']} ticks applied, "
                  f"median lag {lags[len(lags)//2]/1e6:.3f} ms, span {lockstep['span']:.3f} rad")
            assert c1.set_mode("builtin-policy")["accepted"]
            snap = c1.wait_next_tick(c1.read_state().tick)
            assert snap.confirmed_kp == (5,) * 15 and snap.confirmed_kd == (0,) * 15 and snap.confirmed_torque_limit == (1000,) * 15, snap

            # A second lease's short age must not invalidate the first lease.
            with c1.claim(mask=1, ttl_ms=2000, command_max_age_ms=600) as a, \
                 c2.claim(mask=2, ttl_ms=600, command_max_age_ms=20):
                assert c1.set_mode("external", max_rate_rad_s=2.5)["accepted"]
                snap = c1.wait_next_tick(snap.tick)
                goal = list(snap.positions_rad)
                goal[0] += 0.3
                a.write(goal)
                time.sleep(0.22)
                snap = c1.read_state()
                assert abs(snap.transmitted_targets_rad[0] - goal[0]) < 0.01, snap.transmitted_targets_rad[0]
                assert c1.set_mode("builtin-policy")["accepted"]

            # While a custom controller owns the robot, policy/skill activation is refused
            # outright: accepting it would arm the built-in policy to launch the instant
            # control is handed back (REVIEW2 R3).
            with c1.claim(mask=1, ttl_ms=2000, command_max_age_ms=600) as a:
                assert c1.set_mode("external", max_rate_rad_s=10)["accepted"]
                enabled = c1.enable(True)
                assert not enabled["accepted"], enabled
                assert "custom" in enabled["reason"], enabled
                assert c1.layout()["mode"] == "external"
                for skill in ("kick_left", "stand_test", "roulade"):
                    refused = c1._rpc("robot.do", {"skill": skill})[0]
                    assert not refused["accepted"], (skill, refused)
                    assert "custom" in (refused.get("reason") or ""), (skill, refused)
                # Enabling never took effect, so handing back must not leave the policy armed.
                assert c1.set_mode("builtin-policy")["accepted"]
                time.sleep(0.2)
                assert c1.layout()["mode"] in ("builtin-policy", "limp")
                assert c1.layout()["owned_mask"] == 0
                assert c1.set_mode("external")["accepted"]

            # `robot.enable(false)` from a custom controller returns to the home pose on every
            # backend, not only on Feetech: the reply used to promise "returning to the home
            # pose" while --fake froze the custom posture in place (REVIEW2 R6.2).
            # Leave the mode the previous block entered, then enable before the custom
            # controller takes over: an enable *during* custom mode is refused (R3), and the
            # disable path below needs the policy to have been on.
            assert c1.set_mode("builtin-policy")["accepted"]
            assert c1.enable(True)["accepted"]
            with c1.claim(mask=0b1, ttl_ms=2000, command_max_age_ms=300) as lease:
                entered = c1.set_mode("external", max_rate_rad_s=10)
                assert entered["accepted"], entered
                target = list(c1.read_state().positions_rad)
                target[0] += 0.35
                for _ in range(10):
                    lease.write(target)
                    time.sleep(0.02)
                time.sleep(0.2)
                assert abs(c1.read_state().positions_rad[0] - target[0]) < 0.02
                disabled = c1.enable(False)
                assert disabled["accepted"], disabled
                assert "home pose" in disabled["reason"], disabled
                deadline = time.monotonic() + 1.5
                while time.monotonic() < deadline:
                    snap = c1.read_state()
                    if abs(snap.positions_rad[0] - home_pose[0]) < 0.01:
                        break
                    time.sleep(0.05)
                assert abs(snap.positions_rad[0] - home_pose[0]) < 0.01, (
                    f"custom posture was frozen at {snap.positions_rad[0]} instead of the "
                    f"home pose {home_pose[0]}"
                )
            assert c1.read_state().ready

            # A newly sequenced frame must still be fresh at publication.
            with c1.claim(mask=1, ttl_ms=2000, command_max_age_ms=600) as a:
                assert c1.set_mode("external", max_rate_rad_s=10)["accepted"]
                time.sleep(0.08)
                snap = c1.read_state()
                before = snap.transmitted_targets_rad[0]
                goal = list(snap.positions_rad)
                goal[0] = before - 0.2
                write_with_timestamp(a, goal, 1)
                time.sleep(0.10)
                assert abs(c1.read_state().transmitted_targets_rad[0] - before) < 0.01
                write_with_timestamp(a, goal, time.monotonic_ns() + 200_000_000)
                # An initially future-dated frame must not become valid just by waiting.
                time.sleep(0.30)
                assert abs(c1.read_state().transmitted_targets_rad[0] - before) < 0.01
                a.write(goal)
                time.sleep(0.08)
                assert abs(c1.read_state().transmitted_targets_rad[0] - goal[0]) < 0.01
                assert c1.set_mode("builtin-policy")["accepted"]

            # An explicit production-age limit overrides the two-period default.
            with c1.claim(mask=1, ttl_ms=2000, timestamp_max_age_ms=500) as a:
                assert c1.set_mode("external", max_rate_rad_s=10)["accepted"]
                time.sleep(0.08)
                snap = c1.read_state()
                goal = list(snap.positions_rad)
                goal[0] += 0.15
                write_with_timestamp(a, goal, time.monotonic_ns() - 200_000_000)
                time.sleep(0.08)
                assert abs(c1.read_state().transmitted_targets_rad[0] - goal[0]) < 0.01
                old_goal = list(goal)
                old_goal[0] -= 0.3
                write_with_timestamp(a, old_goal, time.monotonic_ns() - 600_000_000)
                time.sleep(0.08)
                assert abs(c1.read_state().transmitted_targets_rad[0] - goal[0]) < 0.01
                assert c1.set_mode("builtin-policy")["accepted"]

            # Claim joints 0 and 5 (mask = 0b100001) on c1.
            lease1 = c1.claim(mask=0b100001, ttl_ms=360, command_max_age_ms=60, sync_mode="latest")
            # Overlapping claim on c2 must be DENIED.
            try:
                c2.claim(mask=0b1, ttl_ms=400)
                raise AssertionError("overlapping claim should have been denied")
            except RpcError as exc:
                assert "claimed" in str(exc) or "refused" in str(exc)
            # Disjoint claim on c2 (joint 1) must succeed!
            lease2 = c2.claim(mask=0b10, ttl_ms=800, command_max_age_ms=100)
            lease2.release()

            # Enter external mode and drive joint 0 -> +0.35, joint 5 -> -0.25.
            res = c1.set_mode("external", max_rate_rad_s=10)
            assert res["accepted"] and res["mode"] == "external", res
            target = list(snap.positions_rad)
            target[0] = 0.35
            target[5] = -0.25
            for _ in range(10):
                lease1.write(target, kp=12, kd=2, torque_limit=850)
                time.sleep(0.02)

            st = sub.await_state(
                lambda s: s["policy"] == "external"
                and abs(s["targets"][0] - 0.35) < 1e-4
                and abs(s["targets"][5] + 0.25) < 1e-4
            )
            assert abs(st["targets"][0] - 0.35) < 1e-4
            assert abs(st["targets"][5] + 0.25) < 1e-4

            # Let lease1 expire (18 ticks = ~0.36s); writes after expiry must be ignored,
            # and joint 0 stays held at measured pose 0.35.
            time.sleep(0.55)
            target_after = list(target)
            target_after[0] = -0.6
            lease1.write(target_after, kp=15)
            time.sleep(0.12)
            st_held = sub.await_state(lambda s: s["policy"] == "external")
            assert abs(st_held["targets"][0] - 0.35) < 1e-4, (
                f"expected expired lease to hold 0.35, got {st_held['targets'][0]}"
            )
            lease1.close()

            # Run native C + Rust plugins via RPC.
            r = c1.set_mode("plugin", plugin_path=str(hold_so))
            assert r["accepted"] and r["mode"] == "plugin", r
            r = c1.set_mode("plugin", plugin_path=str(sine_so))
            assert r["accepted"] and r["mode"] == "plugin", r
            # Drain any older buffered robot.state frames until plugin frames arrive.
            first_plugin = sub.await_state(lambda s: s["policy"] == "plugin", timeout_s=2.0)
            vals = [first_plugin["targets"][0]]
            for _ in range(30):
                s_ev = sub.next_state()
                if s_ev["policy"] == "plugin":
                    vals.append(s_ev["targets"][0])
            assert max(vals) - min(vals) > 0.015, f"plugin sine span too small: {vals[:5]}"

            # Phase 6: test configurable loop rate (100 Hz) + honest RT surfacing + binary recorder.
            rec_path = tmpdir / "flight.bin"
            r_start = c1.recorder_start(str(rec_path), capacity=256)
            assert r_start["accepted"] and r_start["active"], r_start
            lr = c1.set_loop_rate(100.0, rt_priority=50, mlockall=True)
            assert lr["accepted"] and abs(lr["hz"] - 100.0) < 1e-6, lr
            # On an unprivileged host, rt_applied must be False with an explicit reason (never lied about).
            if not lr["rt_applied"]:
                assert lr.get("reason"), lr
            h100 = c1.health()
            assert abs(h100["control_loop"]["target_hz"] - 100.0) < 1.0, h100
            time.sleep(0.25)
            # Relax must be serviced while the writer owns an active file.
            assert c1.relax()["accepted"]
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                s_shm = c1.read_state()
                if s_shm and not s_shm.torque_on:
                    break
                time.sleep(0.02)
            assert s_shm and not s_shm.torque_on
            r_stop = c1.recorder_stop()
            assert r_stop["accepted"] and not r_stop["active"] and r_stop["written"] >= 15, r_stop
            raw = rec_path.read_bytes()
            assert raw[:8] == b"DUCKRC02"
            assert len(raw) == 32 + r_stop["written"] * 928, (len(raw), r_stop["written"])
            assert len(read_records(rec_path)) == r_stop["written"]

            # robot.relax overrides custom mode immediately -> limp.
            assert c1.relax()["accepted"]
            deadline = time.monotonic() + 2.0
            while time.monotonic() < deadline:
                s_shm = c1.read_state()
                if s_shm and s_shm.mode_name == "limp" and not s_shm.torque_on:
                    break
                time.sleep(0.02)
            assert s_shm and s_shm.mode_name == "limp" and not s_shm.torque_on

            # Confirmed torque is not the same as unconfirmed torque: the client must be
            # able to tell a robot that refused to disarm from one that did.
            assert shm_module.STATE_FLAG_TORQUE_UNKNOWN == 1 << 7
            assert shm_module.MODE_NAMES == {
                0: "limp",
                1: "hold",
                2: "builtin-policy",
                3: "plugin",
                4: "external",
                5: "unknown",
            }
            assert not s_shm.torque_unknown
            assert s_shm.flags & shm_module.STATE_FLAG_TORQUE_UNKNOWN == 0

        print("OK fake suite: claim/conflict/robot.state/expiry->hold/plugins/relax-override")
    finally:
        if sub is not None:
            sub.close()
        stop_proc(proc)
        if sys.exc_info()[0] is None:
            shutil.rmtree(tmpdir, ignore_errors=True)
        else:
            print(f"Integration failure artifacts: {tmpdir}", file=sys.stderr)


def run_sim_suite(robotd_bin: Path, ort_path: Path, sim_python: Path, rl_dir: Path) -> None:
    tmpdir = Path(tempfile.mkdtemp(prefix="duck-int-sim-"))
    body_proc = None
    robot_proc = None
    sub = None
    try:
        # Pick an ephemeral free TCP port.
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]

        policies = FW_DIR / "policies"
        params_path = tmpdir / "robotd.toml"
        params_path.write_text(
            f"""[policy]
enabled = true
walk = "{policies / 'walk' / 'policy.onnx'}"
stand = "{policies / 'stand' / 'policy.onnx'}"
sitstand = "{policies / 'sitstand' / 'policy.onnx'}"
ground_pick = "{policies / 'ground_pick' / 'policy.onnx'}"
kick_left = "{policies / 'kick_left' / 'policy.onnx'}"
kick_right = "none"
roulade = "{policies / 'roulade' / 'policy.onnx'}"

[audio]
enabled = false
device = "default"
"""
        )

        body_env = {**os.environ, "PYTHONPATH": str(rl_dir / "src")}
        body_log = (tmpdir / "body.log").open("w")
        body_proc = subprocess.Popen(
            [
                str(sim_python),
                "-m",
                "mjlab_microduck.sim.body_server",
                "--port",
                str(port),
                "--ducks",
                "1",
                "--keyframe",
                "SIT",
                "--headless",
            ],
            env=body_env,
            stdout=body_log,
            stderr=subprocess.STDOUT,
        )
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            try:
                with socket.create_connection(("127.0.0.1", port), 0.2):
                    break
            except OSError:
                time.sleep(0.1)
        else:
            raise TimeoutError("MuJoCo body_server did not bind TCP port")

        sock = tmpdir / "duck.sock"
        robot_log = (tmpdir / "robotd.log").open("w")
        robot_env = {
            **os.environ,
            "DUCK_RUNTIME_DIR": str(tmpdir),
            "ORT_DYLIB_PATH": str(ort_path),
            "RUST_LOG": "info",
        }
        robot_proc = subprocess.Popen(
            [
                str(robotd_bin),
                "--sim",
                f"127.0.0.1:{port}",
                "--params",
                str(params_path),
                "--socket",
                str(sock),
            ],
            env=robot_env,
            stdout=robot_log,
            stderr=subprocess.STDOUT,
        )
        wait_socket(sock, robot_proc)

        sub = StateSubscriber(sock)
        with Client(str(sock)) as client:
            client.hello()
            for _ in range(60):
                h = client.health()
                if h["healthy"] and h["control_loop"]["ticks"] > 2:
                    break
                time.sleep(0.05)
            assert h["healthy"], h

            # Stand up from SIT via sitstand -> stand policy and wait until steadily upright
            # (after the initial ~2.5s rise/settle transient: 25 consecutive ticks with grav_z < -0.97).
            # Average the equilibrium targets over the steady window to preserve static gravity
            # compensation while cancelling per-tick RL micro-impulses.
            assert client.enable(True)["accepted"]
            enable_t0 = time.monotonic()
            transitions = []
            steady_targets: list[list[float]] = []
            deadline = enable_t0 + 10.0
            while time.monotonic() < deadline:
                ev = sub.next_state()
                pol = ev["policy"]
                if not transitions or transitions[-1] != pol:
                    transitions.append(pol)
                grav_z = ev["safety"]["gravity"][2]
                if (
                    time.monotonic() - enable_t0 >= 2.8
                    and pol in ("stand", "walk")
                    and not ev["safety"]["fallen"]
                    and grav_z < -0.97
                ):
                    steady_targets.append(list(ev["targets"]))
                    if len(steady_targets) >= 25:
                        break
                else:
                    steady_targets.clear()
            assert len(steady_targets) >= 25, f"sim never stabilized upright; transitions={transitions}"
            client.open_state()
            snap = client.wait_next_tick(0)
            assert snap.ready and not snap.fallen and snap.gravity[2] < -0.9, (
                f"transitions={transitions} log={(tmpdir / 'robotd.log').read_text()[-600:]} snap={snap}"
            )

            # Claim all 15 joints, switch to external mode, and run a lightweight 50 Hz
            # closed-loop balance controller over SHM (captured standing pose + hip_pitch/ankle
            # pitch trim at HOME stiffness, plus a gentle head nod on neck_pitch joint 5).
            hold_pose = list(snap.positions_rad)
            with client.claim(ALL_JOINTS_MASK, ttl_ms=1200, command_max_age_ms=100, sync_mode="latest") as lease:
                entry_tick = client.read_state().tick
                res = client.set_mode("external", max_rate_rad_s=7.5)
                assert res["accepted"] and res["mode"] == "external", res
                snap = client.wait_next_tick(entry_tick)
                kp = [max(1, k) for k in snap.confirmed_kp]
                kd = list(snap.confirmed_kd)
                tl = [max(200, t) for t in snap.confirmed_torque_limit]

                t0 = time.monotonic()
                last_renew = t0
                last_tick = snap.tick
                min_grav_z = 0.0
                max_grav_z = -2.0
                ticks_held = 0
                while time.monotonic() - t0 < 2.0:
                    snap = client.wait_next_tick(last_tick, timeout_s=0.3)
                    last_tick = snap.tick
                    assert not snap.fallen, f"sim duck fell under external controller: grav={snap.gravity}"
                    min_grav_z = min(min_grav_z, snap.gravity[2])
                    max_grav_z = max(max_grav_z, snap.gravity[2])
                    u = max(-0.8, min(0.8, 1.8 * snap.gravity[0] + 0.10 * snap.gyro_rad_s[1]))
                    cmd = list(hold_pose)
                    cmd[2] = hold_pose[2] + u
                    cmd[12] = hold_pose[12] - u
                    cmd[4] = hold_pose[4] + u
                    cmd[14] = hold_pose[14] - u
                    cmd[5] = hold_pose[5] + 0.06 * math.sin(2.0 * math.pi * 0.5 * (time.monotonic() - t0))
                    lease.write(cmd, kp=kp, kd=kd, torque_limit=tl)
                    ticks_held += 1
                    if time.monotonic() - last_renew >= 0.4:
                        lease.renew(1200)
                        last_renew = time.monotonic()

                assert ticks_held >= 50, f"expected >=50 ticks in 2s, got {ticks_held}"
                assert max_grav_z < -0.85, f"duck tilted too far: max_grav_z={max_grav_z:.3f}"

                # Confirm robot.state shows external policy and upright gravity.
                ev = sub.await_state(lambda s: s["policy"] == "external", timeout_s=2.0)
                assert not ev["safety"]["fallen"]

                # Return cleanly to builtin-policy.
                back = client.set_mode("builtin-policy")
                assert back["accepted"] and back["mode"] == "builtin-policy", back

            ev_back = sub.await_state(lambda s: s["policy"] != "external", timeout_s=2.0)
            assert not ev_back["safety"]["fallen"]
            print(
                f"OK sim suite: external held sim duck upright for {ticks_held} ticks "
                f"(grav_z in [{min_grav_z:.3f}, {max_grav_z:.3f}], fallen=false)"
            )
    finally:
        if sub is not None:
            sub.close()
        stop_proc(robot_proc)
        stop_proc(body_proc)
        if sys.exc_info()[0] is None:
            shutil.rmtree(tmpdir, ignore_errors=True)
        else:
            print(f"Integration failure artifacts: {tmpdir}", file=sys.stderr)


def run_feetech_suite(robotd_bin: Path, ort_path: Path) -> None:
    from feetech_emu import control_request

    # Keep directory path short (<100 chars for AF_UNIX sockets).
    tmpdir = Path(tempfile.mkdtemp(prefix="ftctrl-", dir="/tmp"))
    emu_proc = None
    robot_proc = None
    sub = None
    try:
        port = tmpdir / "tty"
        control = tmpdir / "ctl.sock"
        sock = tmpdir / "robotd.sock"
        wire_log = tmpdir / "transactions.jsonl"
        calibration = FW_DIR / "tools" / "feetech-emu" / "calibration.toml"
        policies = FW_DIR / "policies"

        params_path = tmpdir / "robotd.toml"
        params_path.write_text(
            f"""[bus]
protocol = "feetech"
port = "/dev/ttyS2"
imu_protocol = "auto"
feetech_calibration = "{calibration}"

[control]
hz = 50

[policy]
custom_only = true
enabled = true
mode = "walk"
walk = "{policies / 'walk' / 'policy.onnx'}"
sitstand = "{policies / 'sitstand' / 'policy.onnx'}"
stand = "none"
ground_pick = "{policies / 'ground_pick' / 'policy.onnx'}"
kick_left = "{policies / 'kick_left' / 'policy.onnx'}"
kick_right = "none"
roulade = "{policies / 'roulade' / 'policy.onnx'}"
gain = 5
action_scale = 0.7
standing_action_scale = 1.0
ground_pick_period = 4.0
ground_pick_action_scale = 1.0
ground_pick_gain_ratio = 1.0

[safety]
limp_fall = false
battery_empty_shutdown = false

[audio]
enabled = false
device = "default"
"""
        )

        emu_log = (tmpdir / "emu.log").open("w")
        emu_proc = subprocess.Popen(
            [
                sys.executable,
                str(FW_DIR / "tools" / "feetech-emu" / "feetech_emu.py"),
                "serve",
                "--link",
                str(port),
                "--control",
                str(control),
                "--log",
                str(wire_log),
                "--calibration",
                str(calibration),
                "--byte-us",
                "0",
            ],
            stdout=subprocess.PIPE,
            stderr=emu_log,
            text=True,
        )
        assert select.select([emu_proc.stdout], [], [], 5)[0], "feetech_emu startup timeout"
        ready = json.loads(emu_proc.stdout.readline())
        assert "port" in ready, ready

        robot_log = (tmpdir / "robotd.log").open("w")
        env = {
            **os.environ,
            "MICRODUCK_ALLOW_PORT_OVERRIDE": "1",
            "ORT_DYLIB_PATH": str(ort_path),
            "RUST_LOG": "info",
        }
        robot_proc = subprocess.Popen(
            [
                str(robotd_bin),
                "--params",
                str(params_path),
                "--port",
                str(port),
                "--socket",
                str(sock),
            ],
            env=env,
            stdout=robot_log,
            stderr=subprocess.STDOUT,
        )
        wait_socket(sock, robot_proc, timeout_s=15.0)

        def ctl(cmd: dict) -> dict:
            res = control_request(control, cmd)
            assert "error" not in res, res
            return res

        with Client(str(sock)) as client:
            client.hello()
            deadline = time.monotonic() + 15.0
            while time.monotonic() < deadline:
                h = client.health()
                if (
                    h["healthy"]
                    and h["imu"]["ready"]
                    and h["bus"]["consecutive_errors"] == 0
                    and h["control_loop"]["ticks"] > 2
                ):
                    break
                time.sleep(0.05)
            assert h["healthy"] and h["imu"]["ready"], h

            rejected_rate = client.set_loop_rate(150)
            assert not rejected_rate["accepted"] and "100" in rejected_rate["reason"], rejected_rate

            # Torque-off smoke: SHM reads real emulated joint angles, custom mode refused.
            ctl({"op": "position", "id": 20, "rad": 0.12})
            client.open_state()
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                snap = client.read_state()
                if snap and abs(snap.positions_rad[0] - 0.12) < 0.003:
                    break
                time.sleep(0.02)
            assert snap and abs(snap.positions_rad[0] - 0.12) < 0.003, snap
            assert not snap.ready and not snap.torque_on
            assert not client.set_mode("external")["accepted"]

            # Limp mid-HOME must cut every register 40 and never re-arm.
            assert client.init()["accepted"]
            time.sleep(0.3)
            assert all(s["torque"] == 1 for s in ctl({"op": "status"})["servos"])
            homing_torque = client.read_state().torque_on
            limp_start = time.monotonic_ns()
            assert client.set_mode("limp")["accepted"]
            time.sleep(2.1)
            limp_end = time.monotonic_ns()
            assert all(s["torque"] == 0 for s in ctl({"op": "status"})["servos"])
            limp_writes = [event for event in map(json.loads, wire_log.read_text().splitlines())
                           if limp_start <= event.get("monotonic_ns", 0) <= limp_end
                           and event.get("instruction") == "SYNC_WRITE" and event.get("address") == 40]
            assert limp_writes and {row["id"] for e in limp_writes for row in e["writes"] if row["data"] == [0]} == {10, 11, 12, 13, 14, 20, 21, 22, 23, 24, 30, 31, 32, 33, 34}
            assert not any(row["data"] == [1] for e in limp_writes for row in e["writes"])
            assert homing_torque, "SHM must report confirmed torque during HOME"

            # Arm via robot.init -> HOME ramp completes (~2s) -> Ready with model P=5, D=0, limit=1000.
            assert client.init()["accepted"]
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline:
                snap = client.read_state()
                if snap and snap.ready:
                    break
                time.sleep(0.05)
            assert snap and snap.ready
            # R8: SHM reflects confirmed stock P5/D0/1000 after stock HOME before any custom mode.
            assert (
                snap.confirmed_kp == (5,) * 15
                and snap.confirmed_kd == (0,) * 15
                and snap.confirmed_torque_limit == (1000,) * 15
            ), snap
            st_armed = ctl({"op": "status"})
            assert all(
                s["torque"] == 1 and s["p"] == 5 and s["d"] == 0 and s["limit"] == 1000
                for s in st_armed["servos"]
            ), st_armed

            # Policy intent must be cleared by limp so the next tick cannot re-arm.
            time.sleep(0.3)
            enabled = client.enable(True)
            assert enabled["accepted"], enabled
            time.sleep(0.15)
            bus, _ = client._rpc("robot.busStatus", {})
            assert bus["policy_enabled"], bus
            enabled_limp_start = time.monotonic_ns()
            assert client.set_mode("limp")["accepted"]
            time.sleep(2.1)
            enabled_limp_end = time.monotonic_ns()
            assert all(s["torque"] == 0 for s in ctl({"op": "status"})["servos"])
            snap_limp = client.read_state()
            assert (
                snap_limp.confirmed_kp == (0,) * 15
                and snap_limp.confirmed_kd == (0,) * 15
                and snap_limp.confirmed_torque_limit == (0,) * 15
            ), snap_limp
            writes = [event for event in map(json.loads, wire_log.read_text().splitlines())
                      if enabled_limp_start <= event.get("monotonic_ns", 0) <= enabled_limp_end
                      and event.get("instruction") == "SYNC_WRITE" and event.get("address") == 40]
            assert writes and not any(row["data"] == [1] for event in writes for row in event["writes"])
            stock_home_rec = tmpdir / "feetech-stock-home.bin"
            assert client.recorder_start(str(stock_home_rec))["accepted"]
            assert client.init()["accepted"]
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline:
                snap = client.read_state()
                if snap and snap.ready:
                    break
                time.sleep(0.05)
            assert snap and snap.ready
            assert client.recorder_stop()["accepted"]
            ft_stock_rows = read_records(stock_home_rec)
            ft_armed_rows = [r for r in ft_stock_rows if r.flags & shm_module.STATE_FLAG_TORQUE_ON]
            assert ft_armed_rows, "expected armed records during Feetech stock HOME/Ready"
            assert all(
                r.confirmed_kp == (5,) * 15
                and r.confirmed_kd == (0,) * 15
                and r.confirmed_torque_limit == (1000,) * 15
                for r in ft_armed_rows
            ), ft_armed_rows[0]

            # Recorder must describe actual wire outcomes, not unsent requests.
            rec_path = tmpdir / "wire-outcomes.bin"
            assert client.recorder_start(str(rec_path))["accepted"]
            with client.claim(1 << 8, ttl_ms=4000, command_max_age_ms=2000) as lease:
                assert client.set_mode("external")["accepted"]
                target = list(client.read_state().positions_rad)
                target[8] = 0.1
                ctl({"op": "fault", "kind": "missing", "id": 33, "opcode": 130, "address": 48, "count": 1})
                fault_start = time.monotonic_ns()
                lease.write(target, kp=9, kd=3, torque_limit=800)
                time.sleep(0.15)
                target[8] = 0.8  # inside generic +/-pi, beyond calibrated head limit
                clamp_start = time.monotonic_ns()
                for _ in range(15):
                    lease.write(target, kp=9, kd=3, torque_limit=800)
                    time.sleep(0.02)
                clamp_end = time.monotonic_ns()
                assert client.recorder_stop()["accepted"]
                rows = [vars(r) for r in read_records(rec_path)]
                events = [e for e in map(json.loads, wire_log.read_text().splitlines()) if e.get("event") == "request"]
                gain_read = next(e for e in events if e.get("monotonic_ns",0)>=fault_start and e.get("address")==48 and e.get("instruction")=="SYNC_READ")
                failed = [r for r in rows if r["t_read_ns"] <= gain_read["monotonic_ns"]][-1]
                assert failed["t_apply_ns"] < gain_read["monotonic_ns"], "unsent failed tick reported applied"
                assert failed["command_flags"] & COMMAND_FAILED
                assert not failed["command_flags"] & COMMAND_TRANSMITTED
                assert failed["applied_tick"] < failed["tick"]
                # R8: failed gain confirmation makes gains truly unknown -> zeros in recorder.
                assert failed["confirmed_kp"] == (0,) * 15 and failed["confirmed_torque_limit"] == (0,) * 15, failed
                window = [e for e in events if failed["t_read_ns"] <= e["monotonic_ns"] < next(r["t_read_ns"] for r in rows if r["tick"]>failed["tick"])]
                assert not any(e.get("address")==42 and e.get("instruction")=="SYNC_WRITE" for e in window), window
                goals = [(e["monotonic_ns"],r["goal_raw"]) for e in events if clamp_start <= e["monotonic_ns"] <= clamp_end and e.get("address")==42 and e.get("instruction")=="SYNC_WRITE" for r in e["writes"] if r["id"]==33]
                assert goals
                # ID33 calibration zero=2017, direction=-1, 4096 counts/revolution.
                transmitted = (2017-goals[-1][1])*math.tau/4096
                recorded = [r for r in rows if clamp_start <= r["t_read_ns"] <= clamp_end][-1]
                assert abs(recorded["transmitted_targets_rad"][8]-transmitted)<1e-9, (recorded, transmitted)
                assert recorded["requested_targets_rad"][8] == 0.8
                assert recorded["command_flags"] & COMMAND_BACKEND_ADJUSTED
                snap = client.read_state()
                assert abs(snap.transmitted_targets_rad[8] - transmitted) < 1e-9
                assert snap.command_flags & COMMAND_TRANSMITTED
                assert snap.applied_tick == snap.tick and snap.t_apply_ns <= snap.t_publish_ns
                handback_rec = tmpdir / "feetech-handback-gains.bin"
                assert client.recorder_start(str(handback_rec))["accepted"]
                assert client.set_mode("builtin-policy")["accepted"]
                time.sleep(1.0)
                assert client.recorder_stop()["accepted"]
                snap_hb = client.read_state()
                assert (
                    snap_hb.confirmed_kp == (5,) * 15
                    and snap_hb.confirmed_kd == (0,) * 15
                    and snap_hb.confirmed_torque_limit == (1000,) * 15
                ), snap_hb
                hb_rows = [r for r in read_records(handback_rec) if r.mode == 2]
                assert hb_rows and all(
                    r.confirmed_kp == (5,) * 15
                    and r.confirmed_kd == (0,) * 15
                    and r.confirmed_torque_limit == (1000,) * 15
                    for r in hb_rows
                ), hb_rows[0] if hb_rows else hb_rows

            # Custom P8/D3/800 must be restored during an explicit HOME ramp.
            with client.claim(ALL_JOINTS_MASK, ttl_ms=4000, command_max_age_ms=400) as lease:
                assert client.set_mode("external")["accepted"]
                snap = client.read_state()
                for _ in range(5):
                    lease.write(list(snap.positions_rad), kp=8, kd=3, torque_limit=800)
                    time.sleep(0.02)
                assert all((s["p"], s["d"], s["limit"]) == (8, 3, 800)
                           for s in ctl({"op": "status"})["servos"])
                restore_start = time.monotonic_ns()
                assert client.init()["accepted"]
                time.sleep(0.15)
                assert not client.read_state().ready
                deadline = time.monotonic() + 4
                while time.monotonic() < deadline and not client.read_state().ready:
                    time.sleep(0.05)
                assert client.read_state().ready
                restored = ctl({"op": "status"})
                assert all((s["p"], s["d"], s["limit"]) == (5, 0, 1000)
                           for s in restored["servos"]), restored
                restore_events = [event for event in map(json.loads, wire_log.read_text().splitlines())
                                  if event.get("monotonic_ns", 0) >= restore_start
                                  and event.get("instruction") == "SYNC_WRITE" and event.get("address") == 48]
                assert any(row["data"] == [232, 3, 5, 0] for e in restore_events for row in e["writes"]), restore_events

            # Policy disable from a custom offset must retain its explicit HOME destination.
            time.sleep(0.4)
            enabled = client.enable(True)
            assert enabled["accepted"], enabled
            with client.claim(1 << 7, ttl_ms=3000, command_max_age_ms=400) as lease:
                assert client.set_mode("external", max_rate_rad_s=5)["accepted"]
                snap = client.read_state()
                target = list(snap.positions_rad)
                target[7] = 0.30
                for _ in range(25):
                    lease.write(target, kp=8, kd=3, torque_limit=800)
                    time.sleep(0.02)
                assert abs(client.read_state().positions_rad[7] - 0.30) < 0.03
                home_start = time.monotonic_ns()
                assert client.enable(False)["accepted"]
                time.sleep(1.0)  # 0.3 rad handback at 0.5 rad/s plus settling
                assert abs(client.read_state().positions_rad[7]) < 0.03
                home_writes = [event for event in map(json.loads, wire_log.read_text().splitlines())
                               if event.get("monotonic_ns", 0) >= home_start
                               and event.get("instruction") == "SYNC_WRITE" and event.get("address") == 42]
                assert any(abs(row["goal_raw"] - 2019) <= 2 for event in home_writes
                           for row in event["writes"] if row["id"] == 32), home_writes

            # R17 `LB`/skill activation and Start must be refused while a custom controller
            # is active, and handback must leave the policy disabled because the enable was
            # never accepted (REVIEW2 R3, the reproduction from the first torque-on plan).
            with client.claim(1 << 7, ttl_ms=4000, command_max_age_ms=2000) as lease:
                assert client.set_mode("external", max_rate_rad_s=5)["accepted"]
                stand = client._rpc("robot.do", {"skill": "stand_test"})[0]
                assert not stand["accepted"], stand
                assert "custom" in (stand.get("reason") or ""), stand
                enabled = client.enable(True)
                assert not enabled["accepted"], enabled
                assert "custom" in enabled["reason"], enabled
                assert client.layout()["mode"] == "external"
                assert client.set_mode("builtin-policy")["accepted"]
                time.sleep(0.3)
                bus, _ = client._rpc("robot.busStatus", {})
                assert not bus["policy_enabled"], bus
                assert client.read_state().mode_name in ("builtin-policy", "limp")
                # With the policy disabled the robot holds; no stand_test has started.
                held = client.read_state()
                time.sleep(0.4)
                assert abs(client.read_state().positions_rad[0] - held.positions_rad[0]) < 0.02

            # A rejected replacement must leave the existing external controller and gains intact.
            with client.claim(1 << 7, ttl_ms=4000, command_max_age_ms=2000) as lease:
                assert client.set_mode("external", max_rate_rad_s=5)["accepted"]
                snap = client.read_state()
                target = list(snap.positions_rad)
                target[7] = 0.30
                for _ in range(25):
                    lease.write(target, kp=8, kd=3, torque_limit=800)
                    time.sleep(0.02)
                assert abs(client.read_state().positions_rad[7] - 0.30) < 0.03
                ctl({"op": "fault", "kind": "missing", "id": 32, "opcode": 130, "address": 48, "count": 1})
                start = time.monotonic_ns()
                rejected = client.set_mode("external", max_rate_rad_s=5)
                assert not rejected["accepted"], rejected
                time.sleep(0.12)
                end = time.monotonic_ns()
                assert client.layout()["mode"] == "external"
                assert (lambda s: (s["p"], s["d"], s["limit"]) == (8, 3, 800))(next(s for s in ctl({"op": "status"})["servos"] if s["id"] == 32))
                events = [json.loads(line) for line in wire_log.read_text().splitlines()]
                writes = [e for e in events if start <= e.get("monotonic_ns", 0) <= end and e.get("instruction") == "SYNC_WRITE"]
                goals = [r["goal_raw"] for e in writes if e.get("address") == 42 for r in e["writes"] if r["id"] == 32]
                assert goals and all(abs(g - 1823) <= 2 for g in goals), goals
                gain_rows = [r for e in writes if e.get("address") == 48 for r in e["writes"] if r["id"] == 32]
                assert all(r["data"] == [32, 3, 8, 3] for r in gain_rows), gain_rows
                handback = client.set_mode("builtin-policy")
                assert handback["accepted"], handback

            # Hand back at most 0.5 rad/s from the last transmitted goal, with and without policy.
            for policy_enabled in (False, True):
                if policy_enabled:
                    time.sleep(1.0)
                    assert client.enable(True)["accepted"]
                    time.sleep(0.2)
                with client.claim(1 << 7, ttl_ms=4000, command_max_age_ms=2000) as lease:
                    assert client.set_mode("external", max_rate_rad_s=5)["accepted"]
                    target = list(client.read_state().positions_rad)
                    target[7] = 0.30
                    for _ in range(25):
                        lease.write(target, kp=8, kd=3, torque_limit=800)
                        time.sleep(0.02)
                    assert abs(client.read_state().positions_rad[7] - 0.30) < 0.03
                    start = time.monotonic_ns()
                    handback = client.set_mode("builtin-policy")
                    assert handback["accepted"], handback
                    time.sleep(0.18)
                    end = time.monotonic_ns()
                    events = [json.loads(line) for line in wire_log.read_text().splitlines() if line.strip()]
                    goals = [(e["monotonic_ns"], r["goal_raw"]) for e in events if e.get("instruction") == "SYNC_WRITE" and e.get("address") == 42 and e.get("monotonic_ns", 0) <= end for r in e["writes"] if r["id"] == 32]
                    before = [goal for ts, goal in goals if ts < start][-1]
                    after = [goal for ts, goal in goals if ts >= start]
                    assert len(after) >= 3
                    restore = next(e for e in events if start <= e.get("monotonic_ns", 0) <= end and e.get("instruction") == "SYNC_WRITE" and e.get("address") == 48 and any(r["id"] == 32 and r["data"] == [232, 3, 5, 0] for r in e["writes"]))
                    confirmation = next(e for e in events if e.get("instruction") == "SYNC_READ" and e.get("address") == 48 and e.get("monotonic_ns", 0) > restore["monotonic_ns"])
                    assert not any(restore["monotonic_ns"] < ts < confirmation["monotonic_ns"] for ts, _ in goals), "goals resumed before gain confirmation"
                    # Measured tick dt, not a nominal per-tick step; wire timestamps include
                    # gain transaction latency, so allow one count / 2 ms timestamp skew.
                    window = [pair for pair in goals if pair[0] < start][-1:] + [pair for pair in goals if pair[0] >= start]
                    assert all(abs(b-a) * math.tau / 4096 <= 0.5 * min(0.05, (tb-ta)/1e9 + 0.002) + math.tau/4096
                               for (ta,a), (tb,b) in zip(window, window[1:])), (policy_enabled, window)
                if policy_enabled:
                    assert client.enable(False)["accepted"]
                    time.sleep(1.0)

            # Lockstep against the real Feetech backend: the example controller must reach
            # the wire (register 48 gains and register 42 goals on ID 32) and the motor
            # thread's wait must end when the frame arrives.
            lockstep_start = time.monotonic_ns()
            lockstep = run_lockstep_sine(sock, client.read_state, 7, amp=0.2, kp=8, duration=1.2)
            lockstep_end = time.monotonic_ns()
            assert lockstep["rc"] == 0, lockstep
            assert lockstep["ticks"] >= 25, lockstep
            assert lockstep["applied"] * 10 >= lockstep["ticks"] * 8, lockstep
            assert lockstep["span"] > 0.15, lockstep
            lags = lockstep["lags_ns"]
            assert lags[len(lags) // 2] < 3_500_000, (
                f"median sensor->post-apply publication lag {lags[len(lags) // 2] / 1e6:.3f} ms "
                "is the whole 4 ms lockstep deadline"
            )
            lockstep_events = [json.loads(line) for line in wire_log.read_text().splitlines()
                               if line.strip()]
            lockstep_goals = {
                row["goal_raw"]
                for event in lockstep_events
                if lockstep_start <= event.get("monotonic_ns", 0) <= lockstep_end
                and event.get("instruction") == "SYNC_WRITE" and event.get("address") == 42
                for row in event["writes"] if row["id"] == 32
            }
            lockstep_gains = [
                row["data"]
                for event in lockstep_events
                if lockstep_start <= event.get("monotonic_ns", 0) <= lockstep_end
                and event.get("instruction") == "SYNC_WRITE" and event.get("address") == 48
                for row in event["writes"] if row["id"] == 32
            ]
            assert len(lockstep_goals) >= 5, lockstep_goals
            assert any(data[2] == 8 for data in lockstep_gains), lockstep_gains
            print(f"    lockstep sine (feetech): {lockstep['applied']}/{lockstep['ticks']} ticks applied, "
                  f"median lag {lags[len(lags)//2]/1e6:.3f} ms, {len(lockstep_goals)} distinct ID32 goals")
            assert client.set_mode("builtin-policy")["accepted"]
            time.sleep(0.3)

            # A configured custom rate below half an HD-1910 count per tick must still move the
            # joint: the slew anchor accumulates the physical target and is only quantized when
            # the goal reaches the wire (REVIEW2 R4, at 100 Hz where one tick is 0.46 counts).
            assert client.set_loop_rate(100)["accepted"]
            with client.claim(1 << 7, ttl_ms=8000, command_max_age_ms=800) as lease:
                snap = client.read_state()
                target = list(snap.positions_rad)
                target[7] += 0.2
                assert client.set_mode("external", max_rate_rad_s=0.07)["accepted"]
                sub_start = time.monotonic_ns()
                for _ in range(100):
                    lease.write(target, kp=8, kd=3, torque_limit=800)
                    time.sleep(0.01)
                sub_end = time.monotonic_ns()
                sub_goals = [row["goal_raw"]
                             for event in map(json.loads, wire_log.read_text().splitlines())
                             if sub_start <= event.get("monotonic_ns", 0) <= sub_end
                             and event.get("instruction") == "SYNC_WRITE" and event.get("address") == 42
                             for row in event["writes"] if row["id"] == 32]
                assert sub_goals, "no ID32 goal reached the wire at all"
                assert max(sub_goals) - min(sub_goals) >= 8, (
                    "a 0.07 rad/s custom slew moved only "
                    f"{max(sub_goals) - min(sub_goals)} counts in 1 s: the anchor is quantized"
                )
                assert client.set_mode("builtin-policy")["accepted"]
                time.sleep(0.3)
            assert client.set_loop_rate(50)["accepted"]

            # A short-age disjoint lease must not shorten another owner's command lifetime.
            with client.claim(1 << 7, ttl_ms=4000, command_max_age_ms=2000) as a, \
                 client.claim(1 << 8, ttl_ms=800, command_max_age_ms=20) as b:
                assert client.set_mode("external", max_rate_rad_s=12.5)["accepted"]
                snap = client.wait_next_tick(snap.tick)
                target = list(snap.positions_rad)
                target[7] = 0.3
                a.write(target)
                time.sleep(0.14)
                age_window_start = time.monotonic_ns()
                time.sleep(0.12)
                age_window_end = time.monotonic_ns()
                age_events = [json.loads(line) for line in wire_log.read_text().splitlines()]
                age_goals = [row["goal_raw"] for event in age_events
                             if age_window_start <= event.get("monotonic_ns", 0) <= age_window_end
                             and event.get("instruction") == "SYNC_WRITE" and event.get("address") == 42
                             for row in event["writes"] if row["id"] == 32]
                # ID 32 calibration: direction -1, zero 2019; 0.3 rad is raw 1823.
                assert len(age_goals) >= 2 and all(abs(raw - 1823) <= 2 for raw in age_goals), age_goals
                handback = client.set_mode("builtin-policy")
                assert handback["accepted"], handback

            # An old client timestamp cannot produce either position or gain writes.
            with client.claim(1 << 7, ttl_ms=2000, command_max_age_ms=400) as a:
                assert client.set_mode("external", max_rate_rad_s=12.5)["accepted"]
                time.sleep(0.08)
                snap = client.read_state()
                target = list(snap.positions_rad)
                target[7] = 0.6
                old_window_start = time.monotonic_ns()
                write_with_timestamp(a, target, 1, kp=12)
                time.sleep(0.12)
                old_window_end = time.monotonic_ns()
                events = [json.loads(line) for line in wire_log.read_text().splitlines()]
                writes = [event for event in events
                          if old_window_start <= event.get("monotonic_ns", 0) <= old_window_end
                          and event.get("instruction") == "SYNC_WRITE"]
                assert not any(event.get("address") == 48 and any(row["id"] == 32
                               for row in event["writes"]) for event in writes), writes
                assert not any(abs(row["goal_raw"] - 1628) <= 2 for event in writes
                               if event.get("address") == 42 for row in event["writes"]
                               if row["id"] == 32), writes
                handback = client.set_mode("builtin-policy")
                assert handback["accepted"], handback

            # Claim all joints, enter external mode, and write custom gains on ONLY
            # joint 0 (ID 20: kp=12, kd=4, limit=800) and joint 2 (ID 22: kp=9, kd=2, limit=750).
            custom_start_ns = time.monotonic_ns()
            with client.claim(ALL_JOINTS_MASK, ttl_ms=1600, command_max_age_ms=100) as lease:
                entry_tick = client.read_state().tick
                res = client.set_mode("external", max_rate_rad_s=7.5)
                assert res["accepted"] and res["mode"] == "external", res
                snap = client.wait_next_tick(entry_tick)
                assert snap.confirmed_kp[0] == 5 and snap.confirmed_kd[0] == 0

                target = list(snap.positions_rad)
                target[0] += 0.12
                kp = [5] * NUM_JOINTS
                kd = [0] * NUM_JOINTS
                tl = [1000] * NUM_JOINTS
                kp[0], kd[0], tl[0] = 12, 4, 800
                kp[2], kd[2], tl[2] = 9, 2, 750

                # Keep producing fresh frames until confirmed, rather than stop
                # publishing during a host/PTy scheduling pause and test a stale frame.
                deadline = time.monotonic() + 2.0
                writes_sent = 0
                while time.monotonic() < deadline:
                    lease.write(target, kp=kp, kd=kd, torque_limit=tl)
                    writes_sent += 1
                    time.sleep(0.02)
                    latest = client.read_state()
                    if writes_sent >= 15 and latest.confirmed_kp[0] == 12:
                        break
                assert latest.confirmed_kp[0] == 12, (latest, client.health())

                # Verify real emulator register state on all 15 servos!
                st_custom = ctl({"op": "status"})
                by_id = {s["id"]: s for s in st_custom["servos"]}
                assert (by_id[20]["p"], by_id[20]["d"], by_id[20]["limit"]) == (12, 4, 800), by_id[20]
                assert (by_id[22]["p"], by_id[22]["d"], by_id[22]["limit"]) == (9, 2, 750), by_id[22]
                for sid, servo in by_id.items():
                    if sid not in (20, 22):
                        assert (servo["p"], servo["d"], servo["limit"]) == (5, 0, 1000), servo

                # Verify joint 0 actually moved to the new target on the emulated servo!
                snap2 = client.wait_next_tick(snap.tick + 5)
                assert abs(snap2.positions_rad[0] - target[0]) < 0.015, (
                    snap2.positions_rad[0],
                    target[0],
                )

                # Leave custom mode -> must restore model P=5, D=0, limit=1000 on all servos!
                back = client.set_mode("builtin-policy")
                assert back["accepted"] and back["mode"] == "builtin-policy", back

            custom_end_ns = time.monotonic_ns()
            # Verify emulator registers restored to model P=5, D=0, limit=1000!
            st_restored = ctl({"op": "status"})
            assert all(
                s["torque"] == 1 and s["p"] == 5 and s["d"] == 0 and s["limit"] == 1000
                for s in st_restored["servos"]
            ), st_restored

            # Fall from a custom offset holds the measured pose before restoring stock gains.
            with client.claim(1 << 7, ttl_ms=4000, command_max_age_ms=2000) as lease:
                assert client.set_mode("external", max_rate_rad_s=0.5)["accepted"]
                target = list(client.read_state().positions_rad)
                target[7] = 0.25
                for _ in range(40):
                    lease.write(target, kp=8, kd=3, torque_limit=800)
                    time.sleep(0.02)
                assert abs(client.read_state().positions_rad[7] - 0.25) < 0.02
                start = time.monotonic_ns()
                ctl({"op": "tilt", "pitch": 90})
                deadline = time.monotonic() + 4
                while time.monotonic() < deadline and not client.read_state().fallen:
                    time.sleep(0.02)
                assert client.read_state().fallen
                time.sleep(0.15)
                servo = next(s for s in ctl({"op": "status"})["servos"] if s["id"] == 32)
                assert abs(servo["position_rad"] - 0.25) < 0.03, servo
                assert (servo["p"], servo["d"], servo["limit"]) == (5, 0, 1000), servo
                events = [json.loads(line) for line in wire_log.read_text().splitlines() if line.strip()]
                writes = [e for e in events if e.get("monotonic_ns", 0) >= start and e.get("instruction") == "SYNC_WRITE"]
                goals = [r["goal_raw"] for e in writes if e.get("address") == 42 for r in e["writes"] if r["id"] == 32]
                assert goals and all(abs(g - 1856) <= 3 for g in goals), goals
                restores = [e for e in writes if e.get("address") == 48 and any(r["id"] == 32 and r["data"] == [232, 3, 5, 0] for r in e["writes"])]
                assert restores, "fall must restore stock gains"
                restore_ns = restores[0]["monotonic_ns"]
                assert any(e.get("address") == 42 and e["monotonic_ns"] < restore_ns for e in writes), "hold must be commanded before gains restore"
                assert any(e.get("instruction") == "SYNC_READ" and e.get("address") == 48 and e.get("monotonic_ns", 0) > restore_ns for e in events), "restore must be confirmed by readback"
                ctl({"op": "tilt", "pitch": 0})
                deadline = time.monotonic() + 4
                while time.monotonic() < deadline and client.read_state().fallen:
                    time.sleep(0.02)
                assert not client.read_state().fallen
                handback = client.set_mode("builtin-policy")
                assert handback["accepted"], handback

            # A newly accepted custom controller must not be destroyed by a fall whose gain
            # restoration has not been confirmed yet: entering custom mode discharges or
            # carries that obligation instead of letting restore_after_fall replace the
            # controller the client was just told about (REVIEW2 R5).
            with client.claim(1 << 7, ttl_ms=4000, command_max_age_ms=2000) as lease:
                assert client.set_mode("external", max_rate_rad_s=0.5)["accepted"]
                target = list(client.read_state().positions_rad)
                target[7] = 0.2
                for _ in range(25):
                    lease.write(target, kp=8, kd=3, torque_limit=800)
                    time.sleep(0.02)
                assert client.read_state().confirmed_kp[7] == 8
                # The fall's restoration loses its register-48 readback several times, so the
                # obligation is still outstanding when the robot is upright again.
                ctl({"op": "fault", "kind": "missing", "id": 32, "opcode": 130, "address": 48, "count": 12})
                ctl({"op": "tilt", "pitch": 90})
                deadline = time.monotonic() + 4
                while time.monotonic() < deadline and not client.read_state().fallen:
                    time.sleep(0.02)
                assert client.read_state().fallen
                time.sleep(0.08)
                ctl({"op": "tilt", "pitch": 0})
                deadline = time.monotonic() + 4
                while time.monotonic() < deadline and client.read_state().fallen:
                    time.sleep(0.01)
                assert not client.read_state().fallen
                # Either the entry is refused while the bus cannot confirm the restoration
                # (fail-safe), or it is accepted and stays the accepted mode. What must not
                # happen is `accepted: true` followed by restore_after_fall replacing the new
                # controller with the fall hold.
                again = client.set_mode("external", max_rate_rad_s=0.5)
                if again["accepted"]:
                    modes = set()
                    deadline = time.monotonic() + 0.6
                    while time.monotonic() < deadline:
                        modes.add(client.layout()["mode"])
                        time.sleep(0.02)
                    assert modes == {"external"}, (
                        f"restore_after_fall replaced the newly accepted controller: {sorted(modes)}"
                    )
                    deadline = time.monotonic() + 2.0
                    while time.monotonic() < deadline:
                        lease.write(target, kp=9, kd=2, torque_limit=900)
                        time.sleep(0.02)
                        if client.read_state().confirmed_kp[7] == 9:
                            break
                    assert client.read_state().confirmed_kp[7] == 9, client.read_state()
                else:
                    assert again["mode"] != "external", again
                    assert "gain" in (again.get("reason") or "") or "fall" in (again.get("reason") or ""), again
                # The refusal path leaves normal goals blocked until the native profile is
                # restored and confirmed; recovery is the documented retry.
                deadline = time.monotonic() + 5
                while time.monotonic() < deadline:
                    left = client.set_mode("builtin-policy")
                    if left["accepted"]:
                        break
                    time.sleep(0.05)
                assert left["accepted"], left
                time.sleep(0.3)

            # Relax retry must never reintroduce model P after restoring pre-arm P32.
            with client.claim(1 << 7, ttl_ms=4000, command_max_age_ms=2000) as lease:
                assert client.set_mode("external")["accepted"]
                target = list(client.read_state().positions_rad)
                for _ in range(5):
                    lease.write(target, kp=8, kd=3, torque_limit=800)
                    time.sleep(0.02)
                ctl({"op": "fault", "kind": "missing", "id": 32, "opcode": 130, "address": 48, "count": 1})
                assert client.relax()["accepted"]
                time.sleep(0.15)
                first = ctl({"op": "status"})["servos"]
                assert all((s["torque"], s["p"], s["d"], s["limit"]) == (0,32,0,1000) for s in first), first
                retry_start = time.monotonic_ns()
                assert client.relax()["accepted"]
                time.sleep(0.15)
                second = ctl({"op": "status"})["servos"]
                assert all((s["torque"], s["p"], s["d"], s["limit"]) == (0,32,0,1000) for s in second), second
                rows = [r for e in map(json.loads, wire_log.read_text().splitlines())
                        if e.get("monotonic_ns", 0) >= retry_start and e.get("instruction") == "SYNC_WRITE"
                        and e.get("address") in (48,50) for r in e["writes"]]
                assert all(r["data"] in ([232,3,32,0], [32]) for r in rows), rows

            # A torque-off confirmed on every servo, followed by a failed pre-arm register
            # restoration, is a limp robot: `robot.relax` must report limp (not unknown), and
            # the next `robot.init` must energise it rather than ramp for two seconds behind
            # an unconfirmed torque state.
            time.sleep(0.2)
            assert client.init()["accepted"]
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline:
                snap = client.read_state()
                if snap and snap.ready:
                    break
                time.sleep(0.05)
            assert snap and snap.ready
            with client.claim(1 << 7, ttl_ms=4000, command_max_age_ms=2000) as lease:
                assert client.set_mode("external")["accepted"]
                target = list(client.read_state().positions_rad)
                for _ in range(5):
                    lease.write(target, kp=8, kd=3, torque_limit=800)
                    time.sleep(0.02)
                # The torque-off succeeds; only the pre-arm register restoration loses its
                # readback, which is exactly the split-brain state REVIEW2 R2 describes.
                ctl({"op": "fault", "kind": "missing", "id": 32, "opcode": 130, "address": 48, "count": 1})
                assert client.relax()["accepted"]
                time.sleep(0.3)
                servos = ctl({"op": "status"})["servos"]
                assert all(s["torque"] == 0 for s in servos), servos
                snap = client.read_state()
                assert snap.mode_name == "limp" and not snap.torque_on and not snap.ready, snap
                assert not (snap.flags & (1 << 7)), (
                    "torque is confirmed off on all 15 servos, so the mode must not be unknown"
                )
                assert client.layout()["mode"] == "limp"
                # Recovery must re-energise: register 40 goes back to 1, and HOME completes.
                init_start = time.monotonic_ns()
                assert client.init()["accepted"]
                deadline = time.monotonic() + 5.0
                while time.monotonic() < deadline:
                    snap = client.read_state()
                    if snap and snap.ready:
                        break
                    time.sleep(0.05)
                assert snap and snap.ready, (snap, ctl({"op": "status"}))
                assert snap.torque_on and not (snap.flags & (1 << 7)), snap
                assert all(s["torque"] == 1 for s in ctl({"op": "status"})["servos"])
                reenable = [event for event in map(json.loads, wire_log.read_text().splitlines())
                            if event.get("monotonic_ns", 0) >= init_start
                            and event.get("instruction") == "SYNC_WRITE" and event.get("address") == 40]
                assert any(row["data"] == [1] for e in reenable for row in e["writes"]), reenable

            # A failed torque readback during HOME cannot be reported as accepted
            # or allow the HOME ramp to finish and report Ready.
            assert client.relax()["accepted"]
            time.sleep(0.2)
            assert client.init()["accepted"]
            time.sleep(0.3)
            assert not client.read_state().ready and client.read_state().torque_on
            ctl({"op": "fault", "kind": "missing", "id": 32, "opcode": 130, "address": 40, "count": 1})
            rejected = client.set_mode("limp")
            assert not rejected["accepted"] and "failed to disable torque" in rejected["reason"], rejected
            assert rejected["mode"] == "unknown", rejected
            time.sleep(2.1)
            uncertain = client.read_state()
            assert not uncertain.ready and not uncertain.torque_on
            assert uncertain.flags & (1 << 7), uncertain
            assert uncertain.mode_name == "unknown", uncertain
            assert client.layout()["mode"] == "unknown"
            ctl({"op": "restore", "id": 32})
            assert client.set_mode("limp")["accepted"]
            assert all(s["torque"] == 0 for s in ctl({"op": "status"})["servos"])

        # Stop daemon + emulator and inspect the wire-level transaction log!
        stop_proc(robot_proc)
        robot_proc = None
        stop_proc(emu_proc)
        emu_proc = None

        events = [json.loads(line) for line in wire_log.read_text().splitlines() if line.strip()]
        reqs = [e for e in events if e.get("event") == "request" and custom_start_ns <= e.get("monotonic_ns", 0) <= custom_end_ns]

        # 1. Handoff readback: SYNC_READ address=48 length=4 across all 15 servos.
        gain_reads = [
            (idx, e)
            for idx, e in enumerate(reqs)
            if e.get("instruction") == "SYNC_READ" and e.get("address") == 48 and e.get("length") == 4
        ]
        gain_writes = [
            (idx, e)
            for idx, e in enumerate(reqs)
            if e.get("instruction") == "SYNC_WRITE" and e.get("address") == 48 and e.get("length") == 4
        ]
        assert len(gain_reads) >= 3, f"expected >=3 reg 48..51 SYNC_READs (handoff+custom+restore), got {len(gain_reads)}"
        assert len(gain_writes) >= 2, f"expected >=2 reg 48..51 SYNC_WRITEs (custom+restore), got {len(gain_writes)}"

        # 2. Custom gain SYNC_WRITE wrote ONLY changed rows (IDs 20 and 22) with exact bytes [lo, hi, kp, kd].
        custom_write_idx, custom_write = gain_writes[0]
        rows = {w["id"]: w["data"] for w in custom_write["writes"]}
        assert set(rows.keys()) == {20, 22}, f"expected only changed IDs 20,22; got {rows}"
        assert rows[20] == [800 & 0xFF, 800 >> 8, 12, 4], rows[20]
        assert rows[22] == [750 & 0xFF, 750 >> 8, 9, 2], rows[22]
        # Followed by readback confirmation SYNC_READ address=48 length=4!
        assert any(idx > custom_write_idx for idx, _ in gain_reads), "missing readback after custom gain write"

        # 3. Restore gain SYNC_WRITE restored model P=5, D=0, limit=1000 on IDs 20 and 22 + readback!
        restore_write_idx, restore_write = gain_writes[-1]
        rrows = {w["id"]: w["data"] for w in restore_write["writes"]}
        assert set(rrows.keys()) == {20, 22}, f"expected restore of IDs 20,22; got {rrows}"
        assert rrows[20] == [1000 & 0xFF, 1000 >> 8, 5, 0], rrows[20]
        assert rrows[22] == [1000 & 0xFF, 1000 >> 8, 5, 0], rrows[22]
        assert any(idx > restore_write_idx for idx, _ in gain_reads), "missing readback after restore gain write"

        print(
            f"OK feetech wire-emu suite: {len(gain_writes)} reg48..51 SYNC_WRITEs + "
            f"{len(gain_reads)} SYNC_READ confirmations; changed-only IDs {{20,22}} written and model P=5 restored"
        )
    finally:
        if sub is not None:
            sub.close()
        stop_proc(robot_proc)
        stop_proc(emu_proc)
        if sys.exc_info()[0] is None:
            shutil.rmtree(tmpdir, ignore_errors=True)
        else:
            print(f"Integration failure artifacts: {tmpdir}", file=sys.stderr)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--suite", choices=("fake", "sim", "feetech", "all"), default="all")
    parser.add_argument(
        "--robotd",
        type=Path,
        default=Path(os.environ.get("CARGO_TARGET_DIR", str(FW_DIR / "target"))) / "debug" / "robotd",
    )
    parser.add_argument(
        "--ort",
        type=Path,
        default=Path(
            os.environ.get(
                "ORT_DYLIB_PATH",
                str(Path.home() / ".local/lib/onnxruntime-1.28.0/lib/libonnxruntime.so.1.28.0"),
            )
        ),
    )
    parser.add_argument(
        "--sim-python",
        type=Path,
        default=Path.home() / ".local/share/microduck-sim-venv/bin/python",
    )
    parser.add_argument(
        "--rl-dir",
        type=Path,
        default=Path("/home/yiwen/microduck/src/microduck_rl"),
    )
    args = parser.parse_args()

    if args.suite in ("fake", "all"):
        run_fake_suite(args.robotd)
    if args.suite in ("sim", "all"):
        run_sim_suite(args.robotd, args.ort, args.sim_python, args.rl_dir)
    if args.suite in ("feetech", "all"):
        run_feetech_suite(args.robotd, args.ort)


if __name__ == "__main__":
    main()
