"""Strict DUCKRC02 parser. Transmitted goals are not hardware acknowledgements."""
from __future__ import annotations
import ctypes
from dataclasses import dataclass
from pathlib import Path
import struct
from .shm import CommandOutcome, NUM_JOINTS

class Record(ctypes.LittleEndianStructure):
    _fields_ = [
        ("tick", ctypes.c_uint64), ("t_read_ns", ctypes.c_uint64), ("t_recv_ns", ctypes.c_uint64),
        ("mode", ctypes.c_uint32), ("owned_mask", ctypes.c_uint32),
        ("flags", ctypes.c_uint32), ("_pad0", ctypes.c_uint32),
        ("positions_rad", ctypes.c_double * NUM_JOINTS),
        ("velocities_rad_s", ctypes.c_double * NUM_JOINTS),
        ("currents_ma", ctypes.c_double * NUM_JOINTS),
        ("command", CommandOutcome),
        ("gyro_rad_s", ctypes.c_double * 3), ("gravity", ctypes.c_double * 3),
        ("quat_wxyz", ctypes.c_double * 4),
        ("kp", ctypes.c_uint8 * 16), ("kd", ctypes.c_uint8 * 16),
        ("torque_limit", ctypes.c_uint16 * 16),
    ]
assert ctypes.sizeof(Record) == 928

@dataclass(frozen=True)
class RecordSnapshot:
    tick: int
    t_read_ns: int
    t_recv_ns: int
    mode: int
    owned_mask: int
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
    gyro_rad_s: tuple[float, ...]
    gravity: tuple[float, ...]
    quat_wxyz: tuple[float, ...]
    confirmed_kp: tuple[int, ...]
    confirmed_kd: tuple[int, ...]
    confirmed_torque_limit: tuple[int, ...]

def read_records(path: str | Path) -> list[RecordSnapshot]:
    raw = Path(path).read_bytes()
    if len(raw) < 32:
        raise ValueError("truncated recorder header")
    magic, version, size, joints = struct.unpack_from("<8sIII", raw)
    if (magic, version, size, joints) != (b"DUCKRC02", 2, ctypes.sizeof(Record), NUM_JOINTS):
        raise ValueError(f"unsupported recorder layout: {magic!r} v{version}, {size} bytes, {joints} joints")
    if (len(raw)-32) % size:
        raise ValueError("truncated recorder record")
    result = []
    for offset in range(32, len(raw), size):
        r = Record.from_buffer_copy(raw, offset)
        result.append(RecordSnapshot(r.tick, r.t_read_ns, r.t_recv_ns, r.mode, r.owned_mask, r.flags,
            tuple(r.positions_rad), tuple(r.velocities_rad_s), tuple(r.currents_ma),
            tuple(r.command.requested_targets_rad), tuple(r.command.bounded_targets_rad),
            tuple(r.command.transmitted_targets_rad), r.command.t_apply_ns, r.command.applied_tick, r.command.flags,
            tuple(r.gyro_rad_s), tuple(r.gravity), tuple(r.quat_wxyz),
            tuple(r.kp)[:NUM_JOINTS], tuple(r.kd)[:NUM_JOINTS], tuple(r.torque_limit)[:NUM_JOINTS]))
    return result
