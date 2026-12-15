"""Run with: python -m unittest duckframes.test_ring (after cargo build --example fake -p duck-frame-ring)."""
import os
import subprocess
import tempfile
import threading
import time
import unittest
from . import Reader

class CrossProcessTest(unittest.TestCase):
    def test_v1_is_rejected(self):
        with tempfile.NamedTemporaryFile() as f:
            f.write(b"DUCKFRM1" + bytes(56))
            f.flush()
            with self.assertRaisesRegex(ValueError, "unknown frame ring version"):
                Reader(f.name)

    def test_fake_writer_and_concurrent_readers(self):
        binary = os.environ["DUCK_FRAME_FAKE"]
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "frames")
            proc = subprocess.Popen([binary, path])
            try:
                for _ in range(200):
                    if os.path.exists(path):
                        break
                    time.sleep(.01)
                errors, counts = [], []
                def read():
                    try:
                        with Reader(path) as r:
                            previous, count = 0, 0
                            while proc.poll() is None:
                                f = r.latest()
                                if f and f["sequence"] > previous:
                                    previous = f["sequence"]
                                    self.assertEqual(f["capture_ns"], previous * 1_000_000)
                                    self.assertEqual(f["timestamp_flags"], 1)
                                    self.assertEqual(f["data"], bytes([previous % 256]) * 8192)
                                    count += 1
                            counts.append(count)
                    except BaseException as e:
                        errors.append(e)
                threads = [threading.Thread(target=read) for _ in range(4)]
                for t in threads: t.start()
                for t in threads: t.join()
                self.assertEqual(proc.wait(), 0)
                self.assertFalse(errors, errors)
                self.assertEqual(len(counts), 4)
                self.assertTrue(all(c > 1 for c in counts), counts)
            finally:
                if proc.poll() is None:
                    proc.terminate()
                    proc.wait()
