"""Fixed-layout little-endian shared-memory ABI and libatomic seqlock helpers.

Matches `robotd/src/shm.rs` byte-for-byte. Uses GCC `libatomic.so.1`
(`__atomic_load_8` / `__atomic_store_8`) for real cross-process acquire/release/seq_cst
atomic operations on the seqlock sequence counters.
"""

from __future__ import annotations

import ctypes
import ctypes.util
import mmap
import os
import time
from dataclasses import dataclass
from typing import Sequence

SHM_ABI_VERSION = 2
SHM_STATE_MAGIC = b"DUCKST02"
SHM_CMD_MAGIC = b"DUCKCM02"
NUM_JOINTS = 15
ALL_JOINTS_MASK = (1 << NUM_JOINTS) - 1

FEATURE_LOCKSTEP = 1 << 0
FEATURE_PER_JOINT_GAINS = 1 << 1
FEATURE_MEASURES_VELOCITY = 1 << 2
FEATURE_MEASURES_LOAD = 1 << 3

STATE_FLAG_TORQUE_ON = 1 << 0
STATE_FLAG_READY = 1 << 1
STATE_FLAG_FALLEN = 1 << 2
STATE_FLAG_IMU_READY = 1 << 3
STATE_FLAG_SENSORS_FRESH = 1 << 4
STATE_FLAG_CUSTOM_ACTIVE = 1 << 5
STATE_FLAG_LOCKSTEP_WAITING = 1 << 6

MODE_NAMES = {
    0: "limp",
    1: "hold",
    2: "builtin-policy",
    3: "plugin",
    4: "external",
}

JOINT_NAMES = (
    "left_hip_yaw",
    "left_hip_roll",
    "left_hip_pitch",
    "left_knee",
    "left_ankle",
    "neck_pitch",
    "head_pitch",
    "head_yaw",
    "head_roll",
    "mouth",
    "right_hip_yaw",
    "right_hip_roll",
    "right_hip_pitch",
    "right_knee",
    "right_ankle",
)

# C11 / GCC memory order constants for libatomic.
_ATOMIC_RELAXED = 0
_ATOMIC_ACQUIRE = 2
_ATOMIC_RELEASE = 3
_ATOMIC_SEQ_CST = 5

MAX_SEQLOCK_RETRIES = 16


def _load_libatomic() -> ctypes.CDLL:
    candidates = [
        ctypes.util.find_library("atomic"),
        "libatomic.so.1",
        "/usr/lib/libatomic.so.1",
        "/usr/lib/x86_64-linux-gnu/libatomic.so.1",
        "/usr/lib/aarch64-linux-gnu/libatomic.so.1",
    ]
    for path in candidates:
        if not path:
            continue
        try:
            lib = ctypes.CDLL(path)
            if hasattr(lib, "__atomic_load_8") and hasattr(lib, "__atomic_store_8"):
                lib.__atomic_load_8.argtypes = [ctypes.c_void_p, ctypes.c_int]
                lib.__atomic_load_8.restype = ctypes.c_uint64
                lib.__atomic_store_8.argtypes = [
                    ctypes.c_void_p,
                    ctypes.c_uint64,
                    ctypes.c_int,
                ]
                lib.__atomic_store_8.restype = None
                return lib
        except OSError:
            continue
    raise RuntimeError(
        "libatomic.so.1 is required for cross-process atomic seqlock operations"
    )


_LIBATOMIC = _load_libatomic()
_LIBC = ctypes.CDLL(None, use_errno=True)
_LIBC.mmap.argtypes = [
    ctypes.c_void_p,
    ctypes.c_size_t,
    ctypes.c_int,
    ctypes.c_int,
    ctypes.c_int,
    ctypes.c_long,
]
_LIBC.mmap.restype = ctypes.c_void_p
_LIBC.munmap.argtypes = [ctypes.c_void_p, ctypes.c_size_t]
_LIBC.munmap.restype = ctypes.c_int
_MAP_FAILED = ctypes.c_void_p(-1).value


def atomic_load_u64(addr: int, order: int = _ATOMIC_SEQ_CST) -> int:
    return int(_LIBATOMIC.__atomic_load_8(ctypes.c_void_p(addr), order))


def atomic_store_u64(addr: int, value: int, order: int = _ATOMIC_SEQ_CST) -> None:
    _LIBATOMIC.__atomic_store_8(ctypes.c_void_p(addr), value & 0xFFFFFFFFFFFFFFFF, order)


def monotonic_ns() -> int:
    return time.clock_gettime_ns(time.CLOCK_MONOTONIC)


class StateHeader(ctypes.LittleEndianStructure):
    _fields_ = [
        ("magic", ctypes.c_char * 8),
        ("abi_version", ctypes.c_uint32),
        ("region_size", ctypes.c_uint32),
        ("joint_count", ctypes.c_uint32),
        ("feature_flags", ctypes.c_uint32),
        ("instance_id", ctypes.c_uint64),
        ("period_ns", ctypes.c_uint64),
        ("reserved", ctypes.c_uint64 * 3),
    ]


# Per-tick command outcome flags; TRANSMITTED_VALID survives failed/blocked ticks.
COMMAND_TRANSMITTED = 1 << 0
COMMAND_FAILED = 1 << 1
COMMAND_BLOCKED = 1 << 2
COMMAND_TRANSMITTED_VALID = 1 << 3
COMMAND_BOUNDED = 1 << 4
COMMAND_BACKEND_ADJUSTED = 1 << 5


class CommandOutcome(ctypes.LittleEndianStructure):
    _fields_ = [
        ("requested_targets_rad", ctypes.c_double * NUM_JOINTS),
        ("bounded_targets_rad", ctypes.c_double * NUM_JOINTS),
        ("transmitted_targets_rad", ctypes.c_double * NUM_JOINTS),
        ("t_apply_ns", ctypes.c_uint64),
        ("applied_tick", ctypes.c_uint64),
        ("flags", ctypes.c_uint32),
        ("_pad", ctypes.c_uint32),
    ]


class StatePayload(ctypes.LittleEndianStructure):
    _fields_ = [
        ("generation", ctypes.c_uint64),
        ("tick", ctypes.c_uint64),
        ("t_read_ns", ctypes.c_uint64),
        ("t_publish_ns", ctypes.c_uint64),
        ("owned_mask", ctypes.c_uint32),
        ("active_mode", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("_pad0", ctypes.c_uint32),
        ("positions_rad", ctypes.c_double * NUM_JOINTS),
        ("velocities_rad_s", ctypes.c_double * NUM_JOINTS),
        ("currents_ma", ctypes.c_double * NUM_JOINTS),
        ("command", CommandOutcome),
        ("gyro_rad_s", ctypes.c_double * 3),
        ("gravity", ctypes.c_double * 3),
        ("quat_wxyz", ctypes.c_double * 4),
        ("confirmed_kp", ctypes.c_uint8 * 16),
        ("confirmed_kd", ctypes.c_uint8 * 16),
        ("confirmed_torque_limit", ctypes.c_uint16 * 16),
    ]


class StateSlot(ctypes.LittleEndianStructure):
    _fields_ = [
        ("seq", ctypes.c_uint64),
        ("payload", StatePayload),
    ]


class StateRegion(ctypes.LittleEndianStructure):
    _fields_ = [
        ("header", StateHeader),
        ("slot", StateSlot),
    ]


class CmdHeader(ctypes.LittleEndianStructure):
    _fields_ = [
        ("magic", ctypes.c_char * 8),
        ("abi_version", ctypes.c_uint32),
        ("region_size", ctypes.c_uint32),
        ("joint_count", ctypes.c_uint32),
        ("leased_mask", ctypes.c_uint32),
        ("instance_id", ctypes.c_uint64),
        ("lease_generation", ctypes.c_uint64),
        ("token", ctypes.c_uint8 * 16),
        ("reserved", ctypes.c_uint64),
    ]


class CmdPayload(ctypes.LittleEndianStructure):
    _fields_ = [
        ("command_seq", ctypes.c_uint64),
        ("lease_generation", ctypes.c_uint64),
        ("target_tick", ctypes.c_uint64),
        ("t_client_ns", ctypes.c_uint64),
        ("mask", ctypes.c_uint32),
        ("flags", ctypes.c_uint32),
        ("token", ctypes.c_uint8 * 16),
        ("positions_rad", ctypes.c_double * NUM_JOINTS),
        ("kp", ctypes.c_uint8 * 16),
        ("kd", ctypes.c_uint8 * 16),
        ("torque_limit", ctypes.c_uint16 * 16),
        ("reserved", ctypes.c_uint64 * 1),
    ]


class CmdSlot(ctypes.LittleEndianStructure):
    _fields_ = [
        ("seq", ctypes.c_uint64),
        ("payload", CmdPayload),
    ]


class CmdRegion(ctypes.LittleEndianStructure):
    _fields_ = [
        ("header", CmdHeader),
        ("slot", CmdSlot),
    ]


STATE_REGION_SIZE = ctypes.sizeof(StateRegion)
CMD_REGION_SIZE = ctypes.sizeof(CmdRegion)

# Verify exact binary agreement with `robotd/src/shm.rs`.
assert ctypes.sizeof(StateHeader) == 64
assert StateRegion.slot.offset == 64
assert StateSlot.seq.offset == 0
assert StateSlot.payload.offset == 8
assert STATE_REGION_SIZE == 1008

assert ctypes.sizeof(CmdHeader) == 64
assert CmdRegion.slot.offset == 64
assert CmdSlot.seq.offset == 0
assert CmdSlot.payload.offset == 8
assert CMD_REGION_SIZE == 320


@dataclass(frozen=True)
class Gains:
    kp: int = 5
    kd: int = 0
    torque_limit: int = 1000

    def validate(self) -> None:
        if not (1 <= self.kp <= 32):
            raise ValueError(f"kp must be in 1..=32, got {self.kp}")
        if not (0 <= self.kd <= 64):
            raise ValueError(f"kd must be in 0..=64, got {self.kd}")
        if not (200 <= self.torque_limit <= 1000):
            raise ValueError(f"torque_limit must be in 200..=1000, got {self.torque_limit}")


@dataclass(frozen=True)
class StateSnapshot:
    seq: int
    instance_id: int
    generation: int
    tick: int
    t_read_ns: int
    t_publish_ns: int
    owned_mask: int
    active_mode: int
    mode_name: str
    flags: int
    positions_rad: tuple[float, ...]
    velocities_rad_s: tuple[float, ...]
    currents_ma: tuple[float, ...]
    requested_targets_rad: tuple[float, ...]
    bounded_targets_rad: tuple[float, ...]
    transmitted_targets_rad: tuple[float, ...]
    t_apply_ns: int
    applied_tick: int
    command_flags: int
    gyro_rad_s: tuple[float, float, float]
    gravity: tuple[float, float, float]
    quat_wxyz: tuple[float, float, float, float]
    confirmed_kp: tuple[int, ...]
    confirmed_kd: tuple[int, ...]
    confirmed_torque_limit: tuple[int, ...]

    @property
    def ready(self) -> bool:
        return bool(self.flags & STATE_FLAG_READY)

    @property
    def torque_on(self) -> bool:
        return bool(self.flags & STATE_FLAG_TORQUE_ON)

    @property
    def fallen(self) -> bool:
        return bool(self.flags & STATE_FLAG_FALLEN)

    @property
    def imu_ready(self) -> bool:
        return bool(self.flags & STATE_FLAG_IMU_READY)

    @property
    def sensors_fresh(self) -> bool:
        return bool(self.flags & STATE_FLAG_SENSORS_FRESH)

    @property
    def custom_active(self) -> bool:
        return bool(self.flags & STATE_FLAG_CUSTOM_ACTIVE)


class StateReader:
    """Read-only mmap view of robotd's shared-memory state region."""

    def __init__(self, path: str, expected_instance_id: int | None = None) -> None:
        self._fd: int | None = os.open(path, os.O_RDONLY)
        self._base_addr: int | None = None
        addr = _LIBC.mmap(
            None,
            STATE_REGION_SIZE,
            mmap.PROT_READ,
            mmap.MAP_SHARED,
            self._fd,
            0,
        )
        if addr is None or addr == _MAP_FAILED:
            err = ctypes.get_errno()
            os.close(self._fd)
            self._fd = None
            raise OSError(err, os.strerror(err), path)
        self._base_addr = int(addr)
        self._seq_addr = self._base_addr + StateRegion.slot.offset + StateSlot.seq.offset
        self._payload_addr = self._base_addr + StateRegion.slot.offset + StateSlot.payload.offset
        self._payload_size = ctypes.sizeof(StatePayload)

        header = StateHeader.from_buffer_copy(
            ctypes.string_at(self._base_addr, ctypes.sizeof(StateHeader))
        )
        if bytes(header.magic) != SHM_STATE_MAGIC:
            self.close()
            raise ValueError(f"bad state SHM magic: {header.magic!r}")
        if header.abi_version != SHM_ABI_VERSION:
            self.close()
            raise ValueError(f"unsupported state SHM ABI version: {header.abi_version}")
        if header.region_size != STATE_REGION_SIZE or header.joint_count != NUM_JOINTS:
            self.close()
            raise ValueError(
                f"state SHM size/joints mismatch: size={header.region_size} joints={header.joint_count}"
            )
        if expected_instance_id is not None and header.instance_id != expected_instance_id:
            self.close()
            raise ValueError(
                f"state SHM instance_id mismatch: {header.instance_id} != {expected_instance_id}"
            )
        self.instance_id = int(header.instance_id)
        self.period_ns = int(header.period_ns)
        self.feature_flags = int(header.feature_flags)

    def read(self) -> StateSnapshot | None:
        """Bounded-retry atomic seqlock read. Returns None if no frame published yet."""
        if self._base_addr is None:
            raise RuntimeError("StateReader is closed")
        for _ in range(MAX_SEQLOCK_RETRIES):
            s1 = atomic_load_u64(self._seq_addr, _ATOMIC_SEQ_CST)
            if s1 == 0:
                return None
            if s1 & 1:
                continue
            raw = ctypes.string_at(self._payload_addr, self._payload_size)
            s2 = atomic_load_u64(self._seq_addr, _ATOMIC_SEQ_CST)
            if s1 == s2:
                p = StatePayload.from_buffer_copy(raw)
                return StateSnapshot(
                    seq=s1,
                    instance_id=self.instance_id,
                    generation=int(p.generation),
                    tick=int(p.tick),
                    t_read_ns=int(p.t_read_ns),
                    t_publish_ns=int(p.t_publish_ns),
                    owned_mask=int(p.owned_mask),
                    active_mode=int(p.active_mode),
                    mode_name=MODE_NAMES.get(int(p.active_mode), "unknown"),
                    flags=int(p.flags),
                    positions_rad=tuple(float(p.positions_rad[i]) for i in range(NUM_JOINTS)),
                    velocities_rad_s=tuple(float(p.velocities_rad_s[i]) for i in range(NUM_JOINTS)),
                    currents_ma=tuple(float(p.currents_ma[i]) for i in range(NUM_JOINTS)),
                    requested_targets_rad=tuple(p.command.requested_targets_rad),
                    bounded_targets_rad=tuple(p.command.bounded_targets_rad),
                    transmitted_targets_rad=tuple(p.command.transmitted_targets_rad),
                    t_apply_ns=int(p.command.t_apply_ns),
                    applied_tick=int(p.command.applied_tick),
                    command_flags=int(p.command.flags),
                    gyro_rad_s=(float(p.gyro_rad_s[0]), float(p.gyro_rad_s[1]), float(p.gyro_rad_s[2])),
                    gravity=(float(p.gravity[0]), float(p.gravity[1]), float(p.gravity[2])),
                    quat_wxyz=(
                        float(p.quat_wxyz[0]),
                        float(p.quat_wxyz[1]),
                        float(p.quat_wxyz[2]),
                        float(p.quat_wxyz[3]),
                    ),
                    confirmed_kp=tuple(int(p.confirmed_kp[i]) for i in range(NUM_JOINTS)),
                    confirmed_kd=tuple(int(p.confirmed_kd[i]) for i in range(NUM_JOINTS)),
                    confirmed_torque_limit=tuple(
                        int(p.confirmed_torque_limit[i]) for i in range(NUM_JOINTS)
                    ),
                )
        raise TimeoutError("state SHM seqlock retry budget exhausted")

    def close(self) -> None:
        addr = getattr(self, "_base_addr", None)
        if addr is not None:
            _LIBC.munmap(ctypes.c_void_p(addr), STATE_REGION_SIZE)
            self._base_addr = None
        fd = getattr(self, "_fd", None)
        if fd is not None:
            os.close(fd)
            self._fd = None


class CmdWriter:
    """Single-producer writer for one daemon-created per-lease command memfd."""

    def __init__(
        self,
        fd: int,
        token_hex: str,
        expected_instance_id: int,
        expected_lease_generation: int,
        expected_mask: int,
    ) -> None:
        self._fd: int | None = fd
        self._mm = mmap.mmap(
            fd,
            CMD_REGION_SIZE,
            flags=mmap.MAP_SHARED,
            prot=mmap.PROT_READ | mmap.PROT_WRITE,
        )
        self._base_addr = ctypes.addressof(ctypes.c_char.from_buffer(self._mm))
        self._seq_addr = self._base_addr + CmdRegion.slot.offset + CmdSlot.seq.offset
        self._payload_offset = CmdRegion.slot.offset + CmdSlot.payload.offset
        self._payload_size = ctypes.sizeof(CmdPayload)

        header = CmdHeader.from_buffer_copy(self._mm, 0)
        token_bytes = bytes.fromhex(token_hex)
        if bytes(header.magic) != SHM_CMD_MAGIC:
            self.close()
            raise ValueError(f"bad cmd memfd magic: {header.magic!r}")
        if header.abi_version != SHM_ABI_VERSION or header.region_size != CMD_REGION_SIZE:
            self.close()
            raise ValueError("cmd memfd ABI/size mismatch")
        if header.instance_id != expected_instance_id:
            self.close()
            raise ValueError("cmd memfd instance_id mismatch")
        if header.lease_generation != expected_lease_generation:
            self.close()
            raise ValueError("cmd memfd lease_generation mismatch")
        if header.leased_mask != expected_mask:
            self.close()
            raise ValueError("cmd memfd leased_mask mismatch")
        if bytes(header.token) != token_bytes:
            self.close()
            raise ValueError("cmd memfd token mismatch")

        self.token_bytes = token_bytes
        self.lease_generation = expected_lease_generation
        self.leased_mask = expected_mask
        self._command_seq = 0
        self._seqlock = atomic_load_u64(self._seq_addr, _ATOMIC_SEQ_CST)
        if self._seqlock & 1:
            self._seqlock += 1

    def write(
        self,
        positions_rad: Sequence[float],
        kp: Sequence[int] | int = 5,
        kd: Sequence[int] | int = 0,
        torque_limit: Sequence[int] | int = 1000,
        mask: int | None = None,
        target_tick: int = 0,
    ) -> int:
        if len(positions_rad) != NUM_JOINTS:
            raise ValueError(f"expected {NUM_JOINTS} joint positions, got {len(positions_rad)}")
        use_mask = self.leased_mask if mask is None else int(mask)
        if use_mask == 0 or (use_mask & ~self.leased_mask) != 0:
            raise ValueError(
                f"command mask 0x{use_mask:x} must be non-empty subset of leased 0x{self.leased_mask:x}"
            )
        kp_arr = [int(kp)] * NUM_JOINTS if isinstance(kp, int) else [int(v) for v in kp]
        kd_arr = [int(kd)] * NUM_JOINTS if isinstance(kd, int) else [int(v) for v in kd]
        tl_arr = (
            [int(torque_limit)] * NUM_JOINTS
            if isinstance(torque_limit, int)
            else [int(v) for v in torque_limit]
        )
        if len(kp_arr) != NUM_JOINTS or len(kd_arr) != NUM_JOINTS or len(tl_arr) != NUM_JOINTS:
            raise ValueError(f"gain arrays must have length {NUM_JOINTS}")

        self._command_seq += 1
        payload = CmdPayload()
        payload.command_seq = self._command_seq
        payload.lease_generation = self.lease_generation
        payload.target_tick = int(target_tick)
        payload.t_client_ns = monotonic_ns()
        payload.mask = use_mask
        payload.flags = 0
        for i in range(16):
            payload.token[i] = self.token_bytes[i]
        for i in range(NUM_JOINTS):
            payload.positions_rad[i] = float(positions_rad[i])
            payload.kp[i] = kp_arr[i]
            payload.kd[i] = kd_arr[i]
            payload.torque_limit[i] = tl_arr[i]

        odd = self._seqlock + 1
        even = self._seqlock + 2
        atomic_store_u64(self._seq_addr, odd, _ATOMIC_SEQ_CST)
        self._mm[self._payload_offset : self._payload_offset + self._payload_size] = bytes(payload)
        atomic_store_u64(self._seq_addr, even, _ATOMIC_SEQ_CST)
        self._seqlock = even
        return self._command_seq

    def close(self) -> None:
        mm = getattr(self, "_mm", None)
        if mm is not None:
            mm.close()
            self._mm = None
        fd = getattr(self, "_fd", None)
        if fd is not None:
            os.close(fd)
            self._fd = None
