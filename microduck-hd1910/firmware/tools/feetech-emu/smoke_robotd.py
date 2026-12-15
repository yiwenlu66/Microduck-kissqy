#!/usr/bin/env python3
"""Run native robotd/robotctl against the PTY, assert observed states and wire writes.

Artifacts (daemon log, wire JSONL, state JSONL, summary) stay in --output. No SSH,
real serial device, installed system service, or robot config is modified.
"""
import argparse
import json
import math
import os
from pathlib import Path
import select
import socket
import subprocess
import sys
import time
import tomllib

from feetech_emu import JOINT_IDS, NAMES, control_request, euler_quat

HERE = Path(__file__).resolve().parent


class Rpc:
    def __init__(self, path):
        self.socket = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.socket.settimeout(3)
        self.socket.connect(str(path))
        self.buffer = b""

    def send(self, method, params=None):
        request = {"jsonrpc": "2.0", "id": 1, "method": method, "params": params or {}}
        self.socket.sendall(json.dumps(request).encode() + b"\n")

    def read(self):
        while b"\n" not in self.buffer:
            data = self.socket.recv(1024 * 1024)
            if not data:
                raise RuntimeError("robotd closed IPC stream")
            self.buffer += data
        line, self.buffer = self.buffer.split(b"\n", 1)
        result = json.loads(line)
        if "error" in result:
            raise RuntimeError(result["error"])
        return result

    def close(self):
        self.socket.close()


def call(path, method):
    client = Rpc(path)
    try:
        client.send(method)
        return client.read()["result"]
    finally:
        client.close()


def wait_healthy(path, processes, timeout=20):
    deadline = time.monotonic() + timeout
    health = None
    while time.monotonic() < deadline:
        if any(p.poll() is not None for p in processes):
            raise RuntimeError("child exited; inspect robotd.log/emulator.log")
        try:
            health = call(path, "robot.health")
            if (health.get("healthy") and health.get("imu", {}).get("ready")
                    and health.get("bus", {}).get("consecutive_errors") == 0
                    and health.get("control_loop", {}).get("last_tick_age_ms", 1000) < 100):
                return health
        except (OSError, RuntimeError):
            pass
        time.sleep(0.05)
    raise AssertionError(f"robotd never became healthy: {health}")


def stop(process):
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def run(args):
    root = args.output.resolve()
    root.mkdir(parents=True, exist_ok=False)
    # Keep AF_UNIX paths short even when the artifacts directory has a long name.
    if len(str(root / "control.sock")) >= 100:
        raise ValueError("--output path too long for Unix sockets; use e.g. /tmp/ft-smoke")
    port, control, robot_socket = (root / p for p in ("tty", "control.sock", "robotd.sock"))
    wire = root / "transactions.jsonl"
    processes = []
    stream = None
    with (root / "robotd.log").open("w") as daemon_log, (root / "emulator.log").open("w") as emu_log, \
         (root / "states.jsonl").open("w") as state_log:
        try:
            emu_args = [sys.executable, str(HERE / "feetech_emu.py"), "serve", "--link", str(port),
                        "--control", str(control), "--log", str(wire),
                        "--calibration", str(args.calibration.resolve()), "--byte-us", str(args.byte_us)]
            emu = subprocess.Popen(emu_args, stdout=subprocess.PIPE, stderr=emu_log, text=True)
            processes.append(emu)
            if not select.select([emu.stdout], [], [], 5)[0]:
                raise RuntimeError("emulator startup timeout")
            ready = json.loads(emu.stdout.readline())
            env = {**os.environ, "MICRODUCK_ALLOW_PORT_OVERRIDE": "1"}
            robot_args = [str(args.robotd.resolve()), "--params", str(args.params.resolve()),
                          "--port", str(port), "--socket", str(robot_socket)]
            if args.no_policy:
                robot_args.append("--no-policy")
            robot = subprocess.Popen(robot_args, env=env, stdout=daemon_log, stderr=subprocess.STDOUT)
            processes.append(robot)
            initial_health = wait_healthy(robot_socket, processes)
            stream = Rpc(robot_socket)
            stream.send("robot.subscribe", {"hz": 50})
            acknowledgement = stream.read()["result"]
            assert acknowledgement["accepted"], acknowledgement
            assert args.no_policy or acknowledgement.get("walk"), acknowledgement
            configured = tomllib.loads(args.params.read_text())
            assert Path(configured["bus"]["feetech_calibration"]).resolve() == args.calibration.resolve(), \
                "daemon and emulator must use the same calibration"

            def ctl(command):
                result = control_request(control, command)
                assert "error" not in result, result
                return result

            def next_state():
                while True:
                    result = stream.read()
                    if result.get("method") == "robot.state":
                        state_log.write(json.dumps(result) + "\n")
                        state_log.flush()
                        return result["params"]

            def await_state(predicate, seconds=3):
                deadline = time.monotonic() + seconds
                latest = None
                while time.monotonic() < deadline:
                    latest = next_state()
                    if predicate(latest):
                        return latest
                raise AssertionError(f"state did not converge: {latest}")

            # Distinct nonzero positions prove the stream uses actual bus feedback,
            # rather than daemon defaults or an echo-only fake IO backend.
            ctl({"op": "position", "id": 20, "rad": 0.1})
            ctl({"op": "position", "id": 32, "rad": -0.12})
            measured = await_state(lambda s: abs(s["joints"][0] - 0.1) < 0.002
                                   and abs(s["joints"][7] + 0.12) < 0.002)
            ctl({"op": "tilt", "roll": -4, "pitch": 7})
            expected_quat = euler_quat(-4, 7, 0)
            tilted = await_state(lambda s: abs(sum(a*b for a, b in zip(s["imu"]["quat"], expected_quat))) > 0.99999)
            ctl({"op": "tilt"})
            await_state(lambda s: abs(s["imu"]["quat"][0]) > 0.99999)
            arm_at = time.monotonic_ns()

            def robotctl(*command):
                result = subprocess.run([str(args.robotctl.resolve()), "--robot-socket", str(robot_socket),
                                         "robot", *command], capture_output=True, text=True, timeout=5)
                with (root / "robotctl.log").open("a") as f:
                    f.write(f"{' '.join(command)}: exit {result.returncode}\n{result.stdout}{result.stderr}")
                assert result.returncode == 0, result.stdout + result.stderr

            robotctl("init")
            # Drain the actual 50 Hz state stream throughout the two-second HOME ramp.
            deadline = time.monotonic() + 3
            armed_state = None
            while time.monotonic() < deadline:
                armed_state = next_state()
            armed = ctl({"op": "status"})
            assert all(s["torque"] == 1 and s["p"] == 5 and s["d"] == 0 and s["limit"] == 1000
                       for s in armed["servos"]), armed
            contract_path = Path(configured["policy"]["walk"]).with_name("deployment-contract.json")
            contract = json.loads(contract_path.read_text())
            home = dict(zip(contract["runtime_joint_order"], contract["runtime_home_rad"]))
            # Mouth is not in the 14-action model. After HOME robotd applies its
            # independent default mouth intent: closed = -5 degrees (model.rs).
            home["mouth"] = math.radians(-5)
            errors = [abs(armed_state["joints"][i] - home[NAMES[sid]])
                      for i, sid in enumerate(JOINT_IDS)]
            assert max(errors) < 0.003, errors
            robotctl("relax", "--yes")
            # robotctl acknowledges the intent, not its execution. Wait on actual
            # register state, not a fixed sleep or the CLI's reassuring message.
            deadline = time.monotonic() + 2
            while True:
                relaxed = ctl({"op": "status"})
                if all(s["torque"] == 0 and s["p"] == 32 for s in relaxed["servos"]):
                    break
                assert time.monotonic() < deadline, relaxed
                time.sleep(0.01)
            # A limp position perturbation must now persist despite the last HOME goal.
            ctl({"op": "position", "id": 22, "rad": 0.2})
            await_state(lambda s: abs(s["joints"][2] - 0.2) < 0.002)

            # Faults are injected while the emulated joints are limp. Each is scoped to
            # telemetry so transition readbacks never consume the test's fault early.
            for kind, sid, extra in (("missing", 22, {}), ("checksum", 24, {}),
                                     ("status", 23, {"value": 8}),
                                     ("latency_ms", 200, {"value": 40})):
                ctl({"op": "fault", "kind": kind, "id": sid, "address": 56, **extra})
                time.sleep(0.12)
            ctl({"op": "drop", "id": 10})
            time.sleep(0.15)
            ctl({"op": "restore", "id": 10})
            final_health = wait_healthy(robot_socket, processes)
            # Drain queued frames; a fresh post-recovery tick proves the stream
            # remains alive, rather than merely returning buffered pre-fault data.
            recovery_at = time.monotonic_ns()
            await_state(lambda s: s.get("t_ns", 0) >= recovery_at)
            stream.close()
            stream = None
            stop(robot)
            stop(emu)
            events = [json.loads(line) for line in wire.read_text().splitlines()]
            requests = [e for e in events if e["event"] == "request"]
            writes = [e for e in requests if e["instruction"] == "SYNC_WRITE"]
            assert not any(e.get("address") == 42 and e["monotonic_ns"] < arm_at for e in writes)
            assert not any(e.get("address") == 41 for e in writes), "acceleration must be preserved"
            for address, data in ((50, [5]), (51, [0]), (48, [232, 3]), (40, [1]), (40, [0]), (50, [32])):
                assert any(e.get("address") == address and len(e["writes"]) == 15
                           and all(row["data"] == data for row in e["writes"]) for e in writes), (address, data)
            goals = [e for e in writes if e.get("address") == 42]
            assert len(goals) >= 90, len(goals)
            assert all(e["length"] == 6 and len(e["writes"]) == 15 for e in goals)
            ramp = [(e["elapsed_s"], next(row["goal_raw"] for row in e["writes"] if row["id"] == 22))
                    for e in goals]
            first, last = ramp[0][1], ramp[-1][1]
            assert last - first > 200, ramp
            final_index = next(i for i, (_, value) in enumerate(ramp) if value == last)
            ramp_values = [value for _, value in ramp[:final_index+1]]
            assert len(set(ramp_values)) >= 75, "expected an interpolated ramp, not a delayed jump"
            assert ramp_values == sorted(ramp_values), "HOME ramp must be monotonic"
            ramp_seconds = ramp[final_index][0] - ramp[0][0]
            assert 1.7 < ramp_seconds < 2.6, ramp_seconds
            telemetry = [e for e in requests if e.get("address") == 56 and e["instruction"] == "SYNC_READ"]
            assert all(e["length"] == 15 and e["ids"] == [*JOINT_IDS, 200] for e in telemetry)
            reply_faults = [e["fault"] for e in events if e["event"] == "reply"]
            assert any(e["event"] == "missing" and e["id"] == 22 for e in events)
            assert any(f["checksum"] for f in reply_faults)
            assert any(f["status"] == 8 for f in reply_faults)
            assert any(f["latency_ms"] == 40 for f in reply_faults)
            daemon_log.flush()
            assert "bus read failed" in (root / "robotd.log").read_text()
            summary = {"startup_healthy": initial_health["healthy"], "policies": acknowledgement,
                       "byte_us": args.byte_us, "port": ready["port"],
                       "daemon_command": robot_args, "initial_joints_rad": measured["joints"],
                       "tilted_imu_quat": tilted["imu"]["quat"],
                       "armed_gains": {"p": 5, "d": 0, "limit": 1000},
                       "goal_packets": len(goals), "home_ramp_seconds": ramp_seconds,
                       "left_hip_pitch_raw_range": [first, last], "max_home_error_rad": max(errors),
                       "relaxed_all_torque_off": True, "restored_p": 32,
                       "faults": ["missing", "checksum", "status", "latency_ms", "drop/restore"],
                       "recovered_healthy": final_health["healthy"], "health": final_health,
                       "artifacts": str(root)}
            (root / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
            print(json.dumps(summary, indent=2))
        finally:
            if stream:
                stream.close()
            for process in reversed(processes):
                stop(process)
                if process.stdout:
                    process.stdout.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robotd", type=Path, required=True)
    parser.add_argument("--robotctl", type=Path, required=True)
    parser.add_argument("--params", type=Path, required=True, help="host copy from prepare_params.py")
    parser.add_argument("--calibration", type=Path, default=HERE / "calibration.toml")
    parser.add_argument("--output", type=Path, required=True, help="new artifact directory, e.g. /tmp/ft-smoke")
    parser.add_argument("--byte-us", type=float, default=10)
    parser.add_argument("--no-policy", action="store_true", help="additional diagnostic variant, not the default")
    run(parser.parse_args())


if __name__ == "__main__":
    main()
