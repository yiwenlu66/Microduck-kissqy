#!/usr/bin/env python3
"""Protocol, dynamics and real PTY transport regression tests; stdlib only."""
import json
import math
import os
from pathlib import Path
import select
import struct
import subprocess
import sys
import tempfile
import time
import tty
import unittest

from feetech_emu import (Bus, Decoder, JOINT_IDS, Servo, load_calibration, multiply,
                         packet, signmag, u16)

HERE = Path(__file__).resolve().parent


class ProtocolTests(unittest.TestCase):
    def setUp(self):
        self.bus = Bus(load_calibration(HERE / "calibration.toml"))

    def test_known_packet_and_fragmented_noise_recovery(self):
        self.assertEqual(packet(200, 1).hex(), "ffffc8020134")
        good = packet(20, 2, bytes((56, 15)))
        bad = good[:-1] + bytes((good[-1] ^ 0x80,))
        decoder = Decoder()
        self.assertEqual(decoder.feed(b"noise" + bad + good[:3]), [])
        self.assertEqual(decoder.feed(good[3:])[0][:3], (20, 2, bytes((56, 15))))
        self.assertEqual(decoder.bad_checksums, 1)
        self.assertLess(len(decoder.buffer), 4)

    def test_identity_and_telemetry_layout(self):
        for sid in JOINT_IDS:
            _, replies = self.bus.handle(sid, 2, bytes((0, 9)))
            self.assertEqual(replies[0][2], bytes((3, 46, 0, 10, 31, sid, 0, 0, 1)))
        _, replies = self.bus.handle(200, 2, bytes((0, 5)))
        self.assertEqual(replies[0][2], bytes((1, 0, 0, 0x44, 0x4d)))
        _, replies = self.bus.handle(254, 0x82, bytes((56, 15, *JOINT_IDS, 200)))
        self.assertEqual([r[0] for r in replies], [*JOINT_IDS, 200])
        self.assertTrue(all(len(r[2]) == 15 for r in replies))
        for sid, _, block in replies[:-1]:
            self.assertEqual(u16(block, 0), self.bus.servos[sid].calibration["zero_raw"])
            self.assertEqual(block[6], 80)
        core = replies[-1][2]
        x, y, z = struct.unpack_from("<3e", core, 6)
        raw_quat = (math.sqrt(1-x*x-y*y-z*z), x, y, z)
        m = self.bus.imu.mount
        trunk = multiply(raw_quat, (m[0], -m[1], -m[2], -m[3]))
        self.assertGreater(abs(trunk[0]), 0.9999)
        self.assertEqual(core[13:], b"\0\0")
        # Emulated sample counter and the core bytes both move at 120 Hz.
        start = self.bus.imu.started
        self.bus.imu.refresh(start + 1.0)
        a = bytes(self.bus.imu.regs[56:71])
        self.bus.imu.refresh(start + 1.01)
        b = bytes(self.bus.imu.regs[56:71])
        self.assertNotEqual(a[:12], b[:12])
        self.assertNotEqual(a[12], b[12])

    def test_arm_and_restore_register_contract(self):
        rows = bytes((50, 1)) + b"".join(bytes((sid, 5)) for sid in JOINT_IDS)
        self.assertEqual(self.bus.handle(254, 0x83, rows)[1], [])
        for address, data in ((51, b"\0"), (48, b"\xe8\x03"), (40, b"\1")):
            payload = bytes((address, len(data))) + b"".join(bytes((sid,)) + data for sid in JOINT_IDS)
            self.bus.handle(254, 0x83, payload)
        _, replies = self.bus.handle(254, 0x82, bytes((48, 4, *JOINT_IDS)))
        self.assertTrue(all(r[2] == bytes((232, 3, 5, 0)) for r in replies))
        # EEPROM preserved and startup snapshots all inspectable.
        for address, length in ((21, 3), (33, 1), (50, 3), (41, 7)):
            _, replies = self.bus.handle(254, 0x82, bytes((address, length, *JOINT_IDS)))
            self.assertEqual(len(replies), 15)
        self.assertEqual(self.bus.servos[20].regs[21], 32)
        self.assertEqual(self.bus.handle(254, 1, b"")[1], [])
        self.assertEqual(self.bus.handle(253, 1, b"")[1], [])

    def test_sync_write_motion_width_and_invalid_write(self):
        servo = self.bus.servos[20]
        self.bus.handle(20, 3, bytes((41, 27)))
        before = bytes(servo.regs)
        self.bus.handle(254, 0x83, bytes((42, 6, 20, 0x34, 0x08, 0, 0, 0, 0)))
        self.assertEqual(servo.regs[41], 27)
        self.assertEqual(u16(servo.regs, 42), 2100)
        self.assertEqual(servo.regs[:40], before[:40])
        self.bus.handle(254, 0x83, bytes((40, 1, 20)))  # truncated row: no write
        self.assertEqual(servo.regs[40], 0)
        self.bus.handle(200, 3, bytes((0, 255)))  # IMU ACK without mutation
        self.assertEqual(self.bus.imu.regs[0], 1)

    def test_gain_speed_limit_and_limp_dynamics(self):
        slow, fast = Servo(20), Servo(21)
        for servo, p in ((slow, 1), (fast, 5)):
            servo.regs[40], servo.regs[50] = 1, p
            u16(servo.regs, 42, 2148)
            servo.advance(0.01, 4, 100000)
        self.assertGreater(fast.pos - 2048, (slow.pos - 2048) * 4)
        fast.advance(10, 4, 100000)
        self.assertAlmostEqual(fast.pos, 2148)
        slow.pos = 2048
        u16(slow.regs, 42, 3000)
        u16(slow.regs, 48, 500)
        slow.advance(0.1, 4, 100)
        self.assertAlmostEqual(slow.pos, 2053)
        self.assertEqual(signmag(u16(slow.regs, 58)), 1)
        slow.regs[40] = 0
        slow.advance(1, 4, 100)
        self.assertEqual(slow.pos, 2053)
        slow.drift = -10
        slow.advance(0.1, 4, 100)
        self.assertEqual(slow.pos, 2052)
        self.assertEqual(signmag(u16(slow.regs, 60), 10), 0)

    def test_fault_matching_and_control(self):
        self.bus.control({"op": "fault", "kind": "checksum", "id": 20, "address": 56, "count": 2})
        self.assertFalse(self.bus.apply_faults(21, 0x82, 56)["checksum"])
        self.assertFalse(self.bus.apply_faults(20, 0x82, 40)["checksum"])
        self.assertTrue(self.bus.apply_faults(20, 0x82, 56)["checksum"])
        self.assertTrue(self.bus.apply_faults(20, 0x82, 56)["checksum"])
        self.assertFalse(self.bus.apply_faults(20, 0x82, 56)["checksum"])
        self.bus.control({"op": "drop", "id": 22})
        self.assertEqual(self.bus.handle(22, 1, b"")[1], [])
        self.bus.control({"op": "restore", "id": 22})
        self.assertEqual(self.bus.handle(22, 1, b"")[1], [(22, 0, b"")])
        self.bus.control({"op": "position", "id": 20, "rad": 0.1})
        q = self.bus.control({"op": "status"})["servos"][0]["position_rad"]
        self.assertAlmostEqual(q, 0.1)
        self.bus.servos[20].regs[40] = 1
        with self.assertRaisesRegex(ValueError, "limp"):
            self.bus.control({"op": "position", "id": 20, "raw": 2048})


class ParamsTests(unittest.TestCase):
    def test_exact_policy_hash_and_explicit_prefix_remapping(self):
        import hashlib
        import tomllib
        from prepare_params import prepare
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            bundle = root / "walk"
            bundle.mkdir()
            model = bundle / "policy.onnx"
            model.write_bytes(b"content-addressed test model")
            key = hashlib.sha256(model.read_bytes()).hexdigest()[:32]
            custom = root / "studio" / "custom-id"
            custom.mkdir(parents=True)
            (custom / "policy.onnx").write_bytes(b"custom model")
            source = ('[bus]\nprotocol="feetech"\nfeetech_calibration="/robot/calibration.toml"\n'
                      '[policy]\nwalk="/robot/models/' + key + '/policy.onnx"\n'
                      '[[policy.skill]]\nname="custom"\npath="/robot/studio/custom-id/policy.onnx"\n')
            out, mapped, missing = prepare(source, root / "calibration.toml", [bundle],
                                           [("/robot/studio", root / "studio")])
            parsed = tomllib.loads(out)
            self.assertEqual(parsed["policy"]["walk"], str(model.resolve()))
            self.assertEqual(parsed["policy"]["skill"][0]["path"], str(custom / "policy.onnx"))
            self.assertEqual(parsed["bus"]["feetech_calibration"], str(root / "calibration.toml"))
            self.assertEqual(len(mapped), 2)
            self.assertEqual(missing, [])
            _, _, missing = prepare(source, root / "calibration.toml", [bundle])
            self.assertEqual(missing, ["/robot/studio/custom-id/policy.onnx"])


class PtyTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="feetech-test-")
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.proc = subprocess.Popen([sys.executable, str(HERE / "feetech_emu.py"), "serve",
                                      "--link", str(self.root / "tty"),
                                      "--control", str(self.root / "ctl"),
                                      "--log", str(self.root / "bus.jsonl"), "--byte-us", "10"],
                                     stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        self.addCleanup(self.stop)
        self.assertTrue(select.select([self.proc.stdout], [], [], 5)[0], "emulator did not start")
        ready = json.loads(self.proc.stdout.readline())
        self.fd = os.open(ready["port"], os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self.fd)
        self.addCleanup(os.close, self.fd)
        self.decoder = Decoder()

    def stop(self):
        if self.proc.poll() is None:
            self.proc.terminate()
        self.proc.communicate(timeout=3)

    def exchange(self, sid, instruction, params=b"", count=1, timeout=0.1):
        os.write(self.fd, packet(sid, instruction, params))
        replies = []
        deadline = time.monotonic() + timeout
        while len(replies) < count and time.monotonic() < deadline:
            if select.select([self.fd], [], [], max(0, deadline-time.monotonic()))[0]:
                replies.extend(self.decoder.feed(os.read(self.fd, 4096)))
        return replies

    def ctl(self, command):
        from feetech_emu import control_request
        return control_request(self.root / "ctl", command)

    def test_real_pty_handshake_arm_and_faults(self):
        self.assertEqual(self.exchange(20, 1)[0][:3], (20, 0, b""))
        self.assertEqual(self.exchange(200, 2, bytes((0, 5)))[0][2], bytes((1, 0, 0, 68, 77)))
        start = time.monotonic()
        replies = self.exchange(254, 0x82, bytes((56, 15, *JOINT_IDS, 200)), count=16)
        elapsed = time.monotonic() - start
        self.assertEqual([r[0] for r in replies], [*JOINT_IDS, 200])
        self.assertGreater(elapsed, 0.003)  # 360 bytes x 10 us; host wakeups may coalesce
        self.assertLess(elapsed, 0.05)
        self.exchange(254, 0x83, bytes((48, 4, 20, 232, 3, 5, 0)), count=0)
        self.assertEqual(self.exchange(20, 2, bytes((48, 4)))[0][2], bytes((232, 3, 5, 0)))
        self.exchange(20, 3, bytes((40, 1)))
        self.exchange(20, 3, bytes((42, 0x98, 0x08, 0, 0, 0, 0)))  # goal 2200
        time.sleep(0.08)
        measured = u16(self.exchange(20, 2, bytes((56, 15)))[0][2], 0)
        self.assertGreater(measured, 2104)
        self.assertLess(measured, 2201)
        self.assertIn("error", self.ctl({"op": "position", "id": 20, "raw": 2000}))
        self.exchange(20, 3, bytes((40, 0)))
        self.assertTrue(self.ctl({"op": "position", "id": 20, "raw": 2000})["ok"])
        self.assertEqual(u16(self.exchange(20, 2, bytes((56, 2)))[0][2], 0), 2000)
        self.ctl({"op": "fault", "id": 20, "kind": "checksum"})
        self.assertEqual(self.exchange(20, 1, timeout=0.025), [])
        self.assertEqual(self.decoder.bad_checksums, 1)
        self.assertEqual(len(self.exchange(20, 1)), 1)  # one shot consumed
        self.ctl({"op": "fault", "id": 20, "kind": "missing"})
        self.assertEqual(self.exchange(20, 1, timeout=0.025), [])
        self.ctl({"op": "fault", "id": 20, "kind": "latency_ms", "value": 30})
        start = time.monotonic()
        self.assertEqual(len(self.exchange(20, 1)), 1)
        self.assertGreater(time.monotonic()-start, 0.03)
        events = [json.loads(line) for line in (self.root / "bus.jsonl").read_text().splitlines()]
        self.assertTrue(any(e["event"] == "request" and e.get("address") == 48 for e in events))
        self.assertTrue(any(e["event"] == "missing" for e in events))
        self.assertTrue(any(e["event"] == "reply" and e["fault"]["checksum"] for e in events))


if __name__ == "__main__":
    unittest.main()
