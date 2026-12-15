"""Integration of ctypes client with native seqlock across process boundaries."""
import ctypes
import mmap
import multiprocessing as mp
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from duckctrl import shm

CTX = mp.get_context("fork")


def state_writer(path, ready, done):
    fd = os.open(path, os.O_RDWR)
    mm = mmap.mmap(fd, shm.STATE_REGION_SIZE)
    base = ctypes.addressof(ctypes.c_char.from_buffer(mm)) + 64
    ready.wait()
    for n in range(1, 20001):
        p = shm.StatePayload()
        p.generation = p.tick = p.t_read_ns = p.t_publish_ns = n
        p.owned_mask = p.active_mode = p.flags = n
        for name in ("positions_rad", "velocities_rad_s", "currents_ma", "gyro_rad_s", "gravity", "quat_wxyz", "confirmed_kp", "confirmed_kd", "confirmed_torque_limit"):
            arr = getattr(p, name)
            for i in range(len(arr)):
                arr[i] = n % 251
        for name in ("requested_targets_rad", "bounded_targets_rad", "transmitted_targets_rad"):
            arr = getattr(p.command, name)
            for i in range(len(arr)): arr[i] = n % 251
        p.command.t_apply_ns = p.command.applied_tick = p.command.flags = n
        shm._SEQLOCK.duck_seq_write(base, ctypes.byref(p), ctypes.sizeof(p), (n - 1) * 2)
    done.set()
    mm.close()
    os.close(fd)


def command_reader(fd, ready, done, result):
    mm = mmap.mmap(fd, shm.CMD_REGION_SIZE)
    base = ctypes.addressof(ctypes.c_char.from_buffer(mm)) + 64
    p = shm.CmdPayload()
    seq = ctypes.c_uint64()
    count = 0
    ready.set()
    try:
        while not done.is_set():
            ret = shm._SEQLOCK.duck_seq_read(base, ctypes.byref(p), ctypes.sizeof(p), 16, ctypes.byref(seq))
            if ret != 1:
                continue
            n = p.command_seq
            assert seq.value == n * 2 and p.target_tick == n
            assert p.lease_generation == 7 and p.mask == shm.ALL_JOINTS_MASK
            assert bytes(p.token) == bytes(range(16))
            assert p.t_client_ns > 0
            assert all(p.positions_rad[i] == n + i for i in range(15))
            assert all(p.kp[i] == n % 31 + 1 for i in range(15))
            assert all(p.kd[i] == n % 65 for i in range(15))
            assert all(p.torque_limit[i] == n % 801 + 200 for i in range(15))
            count += 1
        result.put(count)
    except BaseException as exc:
        result.put(repr(exc))
        raise
    finally:
        mm.close()


class SeqlockClientTests(unittest.TestCase):
    def test_state_reader_cross_process(self):
        with tempfile.NamedTemporaryFile() as f:
            f.truncate(shm.STATE_REGION_SIZE)
            header = shm.StateHeader()
            header.magic = shm.SHM_STATE_MAGIC
            header.abi_version = shm.SHM_ABI_VERSION
            header.region_size = shm.STATE_REGION_SIZE
            header.joint_count = 15
            f.write(bytes(header)); f.flush()
            reader = shm.StateReader(f.name)
            self.assertIsNone(reader.read())
            ready, done = CTX.Event(), CTX.Event()
            proc = CTX.Process(target=state_writer, args=(f.name, ready, done))
            proc.start(); ready.set(); count = 0
            try:
                while not done.is_set():
                    try:
                        p = reader.read()
                    except TimeoutError:
                        continue
                    if p is None:
                        continue
                    n = p.generation
                    self.assertEqual((p.seq, p.tick, p.t_read_ns, p.t_publish_ns, p.owned_mask, p.active_mode, p.flags), (n * 2, n, n, n, n, n, n))
                    for name in ("positions_rad", "velocities_rad_s", "currents_ma", "gyro_rad_s", "gravity", "quat_wxyz", "confirmed_kp", "confirmed_kd", "confirmed_torque_limit"):
                        self.assertTrue(all(x == n % 251 for x in getattr(p, name)), (name, n))
                    for name in ("requested_targets_rad", "bounded_targets_rad", "transmitted_targets_rad"):
                        self.assertTrue(all(x == n % 251 for x in getattr(p, name)), (name, n))
                    self.assertEqual((p.t_apply_ns, p.applied_tick, p.command_flags), (n, n, n))
                    count += 1
                proc.join(10)
                self.assertEqual(proc.exitcode, 0)
                self.assertGreater(count, 0)
            finally:
                if proc.is_alive(): proc.terminate(); proc.join()
                reader.close()

    def test_command_writer_cross_process(self):
        fd = os.memfd_create("duck-seqlock-test")
        os.ftruncate(fd, shm.CMD_REGION_SIZE)
        h = shm.CmdHeader()
        h.magic = shm.SHM_CMD_MAGIC; h.abi_version = shm.SHM_ABI_VERSION
        h.region_size = shm.CMD_REGION_SIZE; h.joint_count = 15
        h.leased_mask = shm.ALL_JOINTS_MASK; h.instance_id = 9; h.lease_generation = 7
        for i in range(16): h.token[i] = i
        os.write(fd, bytes(h))
        writer = shm.CmdWriter(fd, bytes(range(16)).hex(), 9, 7, shm.ALL_JOINTS_MASK)
        ready, done, result = CTX.Event(), CTX.Event(), CTX.Queue()
        proc = CTX.Process(target=command_reader, args=(fd, ready, done, result))
        proc.start(); ready.wait(10)
        try:
            for n in range(1, 10001):
                writer.write([n + i for i in range(15)], kp=n % 31 + 1, kd=n % 65, torque_limit=n % 801 + 200, target_tick=n)
            done.set(); proc.join(10)
            self.assertEqual(proc.exitcode, 0)
            self.assertGreater(result.get(timeout=5), 0)
        finally:
            if proc.is_alive(): proc.terminate(); proc.join()
            writer.close()

    def test_missing_helper_fails_closed(self):
        with tempfile.TemporaryDirectory() as tmp:
            src = Path(shm.__file__).parent
            shutil.copytree(src, Path(tmp) / "duckctrl", ignore=shutil.ignore_patterns("*.so", "__pycache__"))
            env = dict(os.environ, PYTHONPATH=tmp)
            p = subprocess.run([sys.executable, "-c", "import duckctrl"], cwd=tmp, env=env, capture_output=True, text=True)
            self.assertNotEqual(p.returncode, 0)
            self.assertIn("native seqlock helper unavailable", p.stderr)


if __name__ == "__main__":
    unittest.main()
