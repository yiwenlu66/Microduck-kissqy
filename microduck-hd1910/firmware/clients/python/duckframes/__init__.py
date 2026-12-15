"""Read Linux duck-frame-ring v2 files without a NumPy dependency.

The ring can be recreated while this mapping remains open. Reopen on producer restart
or configuration changes. `latest` returns immutable pixel bytes, or None.
"""
import ctypes
import ctypes.util
import mmap
import os
import platform
import struct

_LIBC = ctypes.CDLL(None, use_errno=True)
_ATOMIC = ctypes.CDLL(ctypes.util.find_library("atomic") or "libatomic.so.1")
_LOAD = getattr(_ATOMIC, "__atomic_load_8")
_LOAD.argtypes = (ctypes.c_void_p, ctypes.c_int)
_LOAD.restype = ctypes.c_uint64
_LIBC.mmap.argtypes = (ctypes.c_void_p, ctypes.c_size_t, ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_longlong)
_LIBC.mmap.restype = ctypes.c_void_p
_LIBC.munmap.argtypes = (ctypes.c_void_p, ctypes.c_size_t)
# Private expedited membarrier supplies the acquire fence before the second
# sequence load; an ordinary Python/ctypes or struct load is not an ARM fence.
_SYSCALL = {"x86_64": 324, "aarch64": 283}.get(platform.machine())
_CMD_PRIVATE_EXPEDITED = 8
_CMD_REGISTER_PRIVATE_EXPEDITED = 16


def _barrier(command):
    if _SYSCALL is None:
        raise RuntimeError("duckframes supports Linux x86_64 and aarch64 only")
    if _LIBC.syscall(_SYSCALL, command, 0, 0) != 0:
        err = ctypes.get_errno()
        raise OSError(err, os.strerror(err))


TIMESTAMP_UNKNOWN = 0
TIMESTAMP_DRIVER = 1
TIMESTAMP_ESTIMATED = 2
TIMESTAMP_INVALID = 4


class Reader:
    def __init__(self, path):
        _barrier(_CMD_REGISTER_PRIVATE_EXPEDITED)
        fd = os.open(path, os.O_RDONLY | os.O_CLOEXEC)
        self._ptr = None
        try:
            self._length = os.fstat(fd).st_size
            if self._length < 64:
                raise ValueError("short frame ring")
            ptr = _LIBC.mmap(None, self._length, mmap.PROT_READ, mmap.MAP_SHARED, fd, 0)
            if ptr == ctypes.c_void_p(-1).value:
                err = ctypes.get_errno()
                raise OSError(err, os.strerror(err))
            self._ptr = ptr
        finally:
            os.close(fd)
        try:
            head = ctypes.string_at(self._ptr, 64)
            version, self.slots, self.capacity, self.slot_size = struct.unpack_from("<IIII", head, 8)
            if head[:8] != b"DUCKFRM2" or version != 2:
                raise ValueError("unknown frame ring version")
            expected_slot = (72 + self.capacity + 7) & ~7
            if not 2 <= self.slots <= 64 or not 0 < self.capacity <= 64 * 1024 * 1024 or self.slot_size != expected_slot or self._length != 64 + self.slots * self.slot_size:
                raise ValueError("invalid frame ring dimensions")
            self._seen = 0
        except Exception:
            self.close()
            raise

    def close(self):
        if self._ptr is not None:
            _LIBC.munmap(self._ptr, self._length)
            self._ptr = None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def latest(self):
        if self._ptr is None:
            raise ValueError("closed frame ring")
        best = None
        for slot in range(self.slots):
            base = self._ptr + 64 + slot * self.slot_size
            first = _LOAD(base, 2)  # __ATOMIC_ACQUIRE
            if not first or first & 1:
                continue
            header = ctypes.string_at(base + 8, 64)
            seq, capture, start, end, width, height, stride, fmt, exposure, gain, flags, _reserved = struct.unpack("<QQQQIIIIIIII", header)
            length = stride * height
            if length > self.capacity:
                continue
            pixels = ctypes.string_at(base + 72, length)
            _barrier(_CMD_PRIVATE_EXPEDITED)
            second = _LOAD(base, 0)  # relaxed; fence above orders the preceding copy
            if first != second or seq != first // 2:
                continue
            if best is None or seq > best["sequence"]:
                best = {"sequence": seq, "capture_ns": capture, "exposure_start_ns": start,
                        "exposure_end_ns": end, "width": width, "height": height,
                        "stride": stride, "format": fmt.to_bytes(4, "little").decode("ascii"),
                        "exposure_lines": exposure, "gain": gain, "timestamp_flags": flags, "data": pixels}
        if best is not None and best["sequence"] >= self._seen:
            self._seen = best["sequence"]
            return best
        return None
