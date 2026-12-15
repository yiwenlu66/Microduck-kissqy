import ctypes
from pathlib import Path
import struct
import sys
import tempfile
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from duckctrl.recorder import Record, read_records
from duckctrl.shm import COMMAND_FAILED, COMMAND_TRANSMITTED_VALID

class RecorderTests(unittest.TestCase):
    def test_outcome_roundtrip_and_version_rejection(self):
        r = Record()
        r.tick, r.t_read_ns = 12, 1200
        r.command.requested_targets_rad[8] = 0.8
        r.command.bounded_targets_rad[8] = 0.6
        r.command.transmitted_targets_rad[8] = 0.43565
        r.command.t_apply_ns, r.command.applied_tick = 1100, 11
        r.command.flags = COMMAND_FAILED | COMMAND_TRANSMITTED_VALID
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"flight.bin"
            raw = struct.pack("<8s6I", b"DUCKRC02", 2, ctypes.sizeof(r), 15, 0, 0, 0) + bytes(r)
            path.write_bytes(raw)
            [s] = read_records(path)
            self.assertEqual((s.tick, s.applied_tick, s.t_apply_ns), (12,11,1100))
            self.assertEqual(s.requested_targets_rad[8], 0.8)
            self.assertEqual(s.transmitted_targets_rad[8], 0.43565)
            self.assertEqual(s.command_flags, COMMAND_FAILED | COMMAND_TRANSMITTED_VALID)
            for bad in (raw[:12], raw[:-1], b"DUCKRC01"+raw[8:], raw[:8]+struct.pack("<I",1)+raw[12:]):
                path.write_bytes(bad)
                with self.assertRaises(ValueError): read_records(path)

if __name__ == "__main__": unittest.main()
