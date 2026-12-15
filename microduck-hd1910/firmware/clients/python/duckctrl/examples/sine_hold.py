#!/usr/bin/env python3
"""Example external controller: hold captured pose with a small sine wave on one joint.

Usage:
    PYTHONPATH=clients/python python3 -m duckctrl.examples.sine_hold \
        --socket /tmp/duck-fake.sock --joint 5 --amp 0.08 --freq 0.5 --duration 3.0
"""

from __future__ import annotations

import argparse
import math
import time

from duckctrl import ALL_JOINTS_MASK, Client, JOINT_NAMES, ShmBusy


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--socket", default="/run/robotd.sock", help="robotd Unix socket path")
    parser.add_argument("--joint", type=int, default=5, help="joint index to oscillate (default: 5 neck_pitch)")
    parser.add_argument("--amp", type=float, default=0.08, help="sine amplitude in radians")
    parser.add_argument("--freq", type=float, default=0.5, help="sine frequency in Hz")
    parser.add_argument("--duration", type=float, default=3.0, help="run duration in seconds")
    parser.add_argument("--kp", type=int, default=None, help="optional HD-1910 P gain override (1..32)")
    parser.add_argument("--sync", choices=("latest", "lockstep"), default="latest")
    parser.add_argument("--init", action="store_true", help="send robot.init and wait for Ready")
    args = parser.parse_args()

    if not (0 <= args.joint < len(JOINT_NAMES)):
        raise SystemExit(f"joint must be in 0..{len(JOINT_NAMES) - 1}")

    with Client(args.socket) as client:
        hello = client.hello()
        print(f"connected: api_version={hello['api_version']}")
        client.open_state()

        if args.init:
            res = client.init()
            if not res.get("accepted"):
                raise SystemExit(f"robot.init refused: {res}")
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline:
                try:
                    snap = client.read_state()
                except ShmBusy:
                    time.sleep(0.005)
                    continue
                if snap is not None and snap.ready:
                    break
                time.sleep(0.05)

        snap = None
        for _ in range(10):
            try:
                snap = client.read_state()
                break
            except ShmBusy:
                time.sleep(0.005)
        if snap is None or not snap.ready:
            raise SystemExit("robot is not ready (run robot.init / robot.enable first, or pass --init)")

        base_pos = list(snap.positions_rad)
        with client.claim(ALL_JOINTS_MASK, ttl_ms=1200, command_max_age_ms=100, sync_mode=args.sync) as lease:
            mode = client.set_mode("external", sync_mode=args.sync)
            if not mode.get("accepted"):
                raise SystemExit(f"setMode(external) refused: {mode}")
            snap = client.wait_next_tick(snap.tick)
            kp = [args.kp] * 15 if args.kp is not None else [max(1, k) for k in snap.confirmed_kp]
            kd = list(snap.confirmed_kd)
            tl = [max(200, t) for t in snap.confirmed_torque_limit]

            print(
                f"external active on joint {args.joint} ({JOINT_NAMES[args.joint]}), "
                f"amp={args.amp:.3f} rad, freq={args.freq:.2f} Hz, sync={args.sync}"
            )
            t0 = time.monotonic()
            last_renew = t0
            last_tick = snap.tick
            try:
                while True:
                    now = time.monotonic()
                    elapsed = now - t0
                    if elapsed >= args.duration:
                        break
                    try:
                        snap = client.wait_next_tick(last_tick, timeout_s=0.2)
                    except ShmBusy:
                        continue
                    last_tick = snap.tick
                    cmd = list(base_pos)
                    cmd[args.joint] += args.amp * math.sin(2.0 * math.pi * args.freq * elapsed)
                    target_tick = snap.tick if args.sync == "lockstep" else 0
                    lease.write(cmd, kp=kp, kd=kd, torque_limit=tl, target_tick=target_tick)
                    if now - last_renew >= 0.4:
                        lease.renew(1200)
                        last_renew = now
            except KeyboardInterrupt:
                pass
            finally:
                client.set_mode("builtin-policy")
        print("cleanly released lease and returned to builtin-policy")


if __name__ == "__main__":
    main()
