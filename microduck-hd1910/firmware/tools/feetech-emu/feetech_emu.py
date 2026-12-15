#!/usr/bin/env python3
"""PTY Feetech SCS/STS bus: HD1910 servos and the MD imu_to_dxl board.

No robotd fake IO, pyserial, privileges, or third-party dependencies. See README.md.
"""
import argparse
import errno
import heapq
import json
import math
import os
from pathlib import Path
import selectors
import signal
import socket
import struct
import time
import tty

BROADCAST, IMU_ID = 254, 200
JOINT_IDS = (20, 21, 22, 23, 24, 30, 31, 32, 33, 34, 10, 11, 12, 13, 14)
NAMES = dict(zip(JOINT_IDS, (
    "left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
    "neck_pitch", "head_pitch", "head_yaw", "head_roll", "mouth", "right_hip_yaw",
    "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle")))
INSTRUCTIONS = {1: "PING", 2: "READ", 3: "WRITE", 4: "REG_WRITE", 5: "ACTION",
                8: "REBOOT", 11: "CALIBRATE", 0x82: "SYNC_READ", 0x83: "SYNC_WRITE"}
DEFAULT_MOUNT = (math.sqrt(0.5), 0.0, math.sqrt(0.5), 0.0)


def packet(sid, code, data=b""):
    body = bytes((sid, len(data) + 2, code)) + bytes(data)
    return b"\xff\xff" + body + bytes((~sum(body) & 255,))


class Decoder:
    """Incremental bounded decoder; invalid bytes never become a write."""
    def __init__(self):
        self.buffer = bytearray()
        self.bad_checksums = 0
        self.discarded = 0

    def feed(self, data):
        self.buffer.extend(data)
        result = []
        while len(self.buffer) >= 4:
            if self.buffer[:2] != b"\xff\xff" or self.buffer[2] == 255 or self.buffer[3] < 2:
                del self.buffer[0]
                self.discarded += 1
                continue
            size = self.buffer[3] + 4
            if len(self.buffer) < size:
                break
            raw = bytes(self.buffer[:size])
            if sum(raw[2:]) & 255 != 255:
                self.bad_checksums += 1
                self.discarded += 1
                del self.buffer[0]
                continue
            del self.buffer[:size]
            result.append((raw[2], raw[4], raw[5:-1], raw))
        return result


def signmag(value, bit=15):
    return -int(value & ((1 << bit) - 1)) if value & (1 << bit) else value


def wire_signed(value, bit=15):
    value = round(value)
    return min(abs(value), (1 << bit) - 1) | ((1 << bit) if value < 0 else 0)


def u16(regs, address, value=None):
    if value is None:
        return struct.unpack_from("<H", regs, address)[0]
    struct.pack_into("<H", regs, address, value)


def multiply(a, b):
    w, x, y, z = a
    v, i, j, k = b
    return (w*v-x*i-y*j-z*k, w*i+x*v+y*k-z*j,
            w*j-x*k+y*v+z*i, w*k+x*j-y*i+z*v)


def euler_quat(roll, pitch, yaw):
    r, p, y = (math.radians(a) / 2 for a in (roll, pitch, yaw))
    return multiply(multiply((math.cos(y), 0, 0, math.sin(y)),
                             (math.cos(p), 0, math.sin(p), 0)),
                    (math.cos(r), math.sin(r), 0, 0))


def load_calibration(path):
    # Only Python 3.11+ needs tomllib; without a calibration file Python 3.9+ works.
    import tomllib
    with open(path, "rb") as f:
        return tomllib.load(f)


class Servo:
    def __init__(self, sid, calibration=None):
        self.sid = sid
        self.calibration = calibration or {"zero_raw": 2048, "direction": -1}
        self.regs = bytearray(256)
        self.regs[:9] = bytes((3, 46, 0, 10, 31, sid, 0, 0, 1))  # model 7946
        u16(self.regs, 11, 4095)
        self.regs[13:16] = bytes((70, 84, 60))
        u16(self.regs, 16, 1000)
        self.regs[19:24] = bytes((13, 13, 32, 0, 0))
        u16(self.regs, 28, 500)
        self.regs[33] = 4  # pure position PD, EEPROM
        u16(self.regs, 48, 1000)
        self.regs[50:53] = self.regs[21:24]
        self.regs[55] = 1
        self.regs[62:64] = bytes((80, 29))
        self.pos = float(self.calibration["zero_raw"])
        self.velocity = 0.0
        self.drift = 0.0
        u16(self.regs, 42, round(self.pos))
        self.refresh()

    def advance(self, dt, k, max_speed):
        if self.regs[40] == 1:
            error = signmag(u16(self.regs, 42)) - self.pos
            gain = k * self.regs[50]
            # Exact first-order step, speed-clamped. No overshoot even after a pause.
            step = error * (1 - math.exp(-gain * dt))
            cap = max_speed * min(u16(self.regs, 48) / 1000, 1) * dt
            step = max(-cap, min(cap, step))
        else:
            step = self.drift * dt
        old = self.pos
        self.pos = max(0.0, min(4095.0, self.pos + step))
        self.velocity = (self.pos - old) / dt if dt > 0 else 0
        self.refresh()

    def refresh(self):
        u16(self.regs, 56, round(self.pos))
        u16(self.regs, 58, wire_signed(self.velocity / 50))
        effort = 0
        if self.regs[40] == 1:
            effort = max(-1000, min(1000, (signmag(u16(self.regs, 42)) - self.pos)
                                    * self.regs[50] / 10))
        u16(self.regs, 60, wire_signed(effort, 10))
        self.regs[66] = int(abs(self.velocity) > 1)
        self.regs[67:69] = self.regs[42:44]
        u16(self.regs, 69, wire_signed(effort / 10))

    def write(self, address, data):
        # EEPROM lock matters; read-only identity/feedback cannot be modified.
        for offset, value in enumerate(data, address):
            if 5 <= offset < 40 and self.regs[55] == 0:
                self.regs[offset] = value
            elif 40 <= offset <= 55:
                self.regs[offset] = value
        self.refresh()

    def snapshot(self):
        q = (self.pos - self.calibration["zero_raw"]) * self.calibration["direction"] * math.tau / 4096
        return {"id": self.sid, "name": NAMES.get(self.sid), "position_raw": self.pos,
                "position_rad": q, "goal_raw": signmag(u16(self.regs, 42)),
                "torque": self.regs[40], "p": self.regs[50], "d": self.regs[51],
                "limit": u16(self.regs, 48), "velocity_raw_s": self.velocity}


class Imu:
    def __init__(self, mount):
        norm = math.sqrt(sum(v*v for v in mount))
        self.mount = tuple(v / norm for v in mount)
        self.regs = bytearray(256)
        self.regs[:9] = bytes((1, 0, 0, 0x44, 0x4d, IMU_ID, 0, 0, 1))
        self.regs[236] = 2
        self.tilt = (0.0, 0.0, 0.0)
        self.started = time.monotonic()
        self.refresh(self.started)

    def refresh(self, now):
        sequence = int((now - self.started) * 120) & 0xffffffff
        sensor = multiply(euler_quat(*self.tilt), self.mount)
        # Legacy xyz reconstructs only positive w. q and -q are the same attitude.
        if sensor[0] < 0:
            sensor = tuple(-v for v in sensor)
        # A deterministic +/- 1 gyro LSB dither, like a stationary sensor. The real
        # daemon freezes on an unchanging first 12 bytes even if seq keeps moving.
        gyro = (1 if sequence & 1 else -1, 0, 0)
        core = struct.pack("<hhh3e", *gyro, *sensor[1:])
        self.regs[56:71] = core + bytes((sequence & 255, 0, 0))
        self.regs[124:136] = core
        struct.pack_into("<IHB", self.regs, 136, sequence, 0, 1)
        self.regs[143] = 1
        struct.pack_into("<I", self.regs, 160, int((now - self.started) * 1000) & 0xffffffff)


class Bus:
    def __init__(self, calibration=None, k=4.0, max_speed=2500.0):
        calibration = calibration or {}
        joints = {j["id"]: j for j in calibration.get("joints", [])}
        self.servos = {sid: Servo(sid, joints.get(sid)) for sid in JOINT_IDS}
        self.imu = Imu(calibration.get("imu_mount_quat", DEFAULT_MOUNT))
        self.dropped = set()
        self.faults = []
        self.k, self.max_speed = k, max_speed
        self.last_update = time.monotonic()

    def advance(self, now=None):
        now = time.monotonic() if now is None else now
        dt = max(0, now - self.last_update)
        for servo in self.servos.values():
            servo.advance(dt, self.k, self.max_speed)
        self.imu.refresh(now)
        self.last_update = now

    def registers(self, sid):
        if sid == IMU_ID:
            return self.imu.regs
        return self.servos[sid].regs if sid in self.servos else None

    def handle(self, sid, instruction, params):
        """Return (decoded request, [(id, status, data), ...]); no transport state."""
        self.advance()
        note = {"id": sid, "instruction": INSTRUCTIONS.get(instruction, hex(instruction)),
                "opcode": instruction, "params": list(params)}
        replies = []
        if instruction in (2, 0x82):
            if len(params) < 2 or (instruction == 2 and len(params) != 2):
                note["error"] = "invalid read"
                return note, replies
            address, length = params[:2]
            ids = list(params[2:]) if instruction == 0x82 and sid == BROADCAST else [sid]
            note.update(address=address, length=length, ids=ids)
            for target in ids:
                regs = self.registers(target)
                if regs is not None and target not in self.dropped:
                    if length == 0 or address + length > 256:
                        replies.append((target, 8, b""))
                    else:
                        replies.append((target, 0, bytes(regs[address:address+length])))
        elif instruction in (3, 0x83):
            if not params:
                note["error"] = "empty write"
                return note, replies
            address = params[0]
            rows = []
            if instruction == 0x83:
                if sid != BROADCAST or len(params) < 2 or params[1] == 0 or (len(params)-2) % (params[1]+1):
                    note["error"] = "invalid sync write"
                    return note, replies
                length = params[1]
                rows = [(params[i], params[i+1:i+1+length])
                        for i in range(2, len(params), length+1)]
            else:
                rows = [(target, params[1:]) for target in
                        (list(self.servos) + [IMU_ID] if sid == BROADCAST else [sid])]
                length = len(params) - 1
            note.update(address=address, length=length, writes=[])
            for target, data in rows:
                if address + len(data) > 256:
                    note["error"] = "write outside table"
                    continue
                row = {"id": target, "data": list(data)}
                if target in self.servos and target not in self.dropped:
                    self.servos[target].write(address, data)
                    row.update(self.servos[target].snapshot())
                # IMU writes ACK without changing its table, matching firmware 1.0.
                note["writes"].append(row)
            if instruction == 3 and sid != BROADCAST and self.registers(sid) is not None and sid not in self.dropped:
                replies.append((sid, 0, b""))
        elif instruction == 1:
            if sid != BROADCAST and sid not in self.dropped and self.registers(sid) is not None:
                replies.append((sid, 0, b""))
        else:
            note["error"] = "unsupported instruction (no acknowledgement)"
        return note, replies

    def apply_faults(self, sid, instruction, address):
        result = {"missing": False, "checksum": False, "latency_ms": 0.0, "status": 0}
        for fault in list(self.faults):
            if any(fault.get(key) is not None and fault[key] != value
                   for key, value in (("id", sid), ("opcode", instruction), ("address", address))):
                continue
            kind = fault["kind"]
            result[kind] = fault.get("value", 1) if kind in ("status", "latency_ms") else True
            if fault["count"] > 0:
                fault["count"] -= 1
                if fault["count"] == 0:
                    self.faults.remove(fault)
        return result

    def control(self, command):
        self.advance()
        op = command["op"]
        if op == "status":
            return {"servos": [s.snapshot() for s in self.servos.values()],
                    "tilt_deg": self.imu.tilt, "dropped": sorted(self.dropped), "faults": self.faults}
        if op == "tilt":
            tilt = tuple(float(command.get(key, 0)) for key in ("roll", "pitch", "yaw"))
            if not all(math.isfinite(v) for v in tilt):
                raise ValueError("tilt must be finite degrees")
            self.imu.tilt = tilt
        elif op == "position":
            servo = self.servos[int(command["id"])]
            if servo.regs[40] != 0:
                raise ValueError("position can only be set while limp")
            if ("raw" in command) == ("rad" in command):
                raise ValueError("specify exactly one of raw or rad")
            pos = float(command["raw"]) if "raw" in command else (
                servo.calibration["zero_raw"] + float(command["rad"]) * 4096 / math.tau
                * servo.calibration["direction"])
            if not math.isfinite(pos) or not 0 <= pos <= 4095:
                raise ValueError("position outside single-turn range")
            servo.pos, servo.velocity = pos, 0.0
            servo.refresh()
        elif op == "drift":
            value = float(command["raw_s"])
            if not math.isfinite(value):
                raise ValueError("drift must be finite")
            self.servos[int(command["id"])].drift = value
        elif op in ("drop", "restore"):
            sid = int(command["id"])
            if self.registers(sid) is None:
                raise ValueError("unknown device")
            (self.dropped.add if op == "drop" else self.dropped.discard)(sid)
        elif op == "fault":
            kind = command["kind"]
            if kind not in ("missing", "checksum", "latency_ms", "status"):
                raise ValueError("fault kind: missing, checksum, latency_ms, status")
            count = int(command.get("count", 1))
            if count == 0 or count < -1:
                raise ValueError("count must be positive or -1 (persistent)")
            fault = {"kind": kind, "count": count}
            for key in ("id", "opcode", "address"):
                if key in command:
                    fault[key] = int(command[key])
            if kind in ("latency_ms", "status"):
                value = float(command["value"]) if kind == "latency_ms" else int(command["value"])
                if not math.isfinite(value) or value < 0 or (kind == "status" and value > 255):
                    raise ValueError("invalid fault value")
                fault["value"] = value
            self.faults.append(fault)
        elif op == "clear_faults":
            self.faults.clear()
            self.dropped.clear()
        else:
            raise ValueError("unknown control op")
        return {"ok": True}


class Emulator:
    def __init__(self, bus, link, control, log, byte_us=0, latency_ms=0):
        self.bus, self.link, self.control_path = bus, Path(link), Path(control)
        self.byte_time, self.latency = byte_us / 1e6, latency_ms / 1000
        self.log_file = open(log, "w", buffering=1)
        self.origin = time.monotonic()
        self.selector = selectors.DefaultSelector()
        self.master, self.slave = os.openpty()
        tty.setraw(self.slave)
        self.slave_path = os.ttyname(self.slave)
        os.set_blocking(self.master, False)
        self.decoder = Decoder()
        self.pending = []
        self.serial_sequence = self.transaction = 0
        self.running = True
        self.clients = set()
        self.listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.link_owned = self.socket_owned = False
        try:
            # Do not silently replace another emulator's device or socket.
            self.link.symlink_to(self.slave_path)
            self.link_owned = True
            self.listener.bind(str(self.control_path))
            self.socket_owned = True
            self.listener.listen()
            self.listener.setblocking(False)
            self.selector.register(self.master, selectors.EVENT_READ, "bus")
            self.selector.register(self.listener, selectors.EVENT_READ, "listen")
        except Exception:
            self.close()
            raise
        self.log("start", slave=self.slave_path, link=str(self.link), control=str(self.control_path),
                 byte_us=byte_us, latency_ms=latency_ms)

    def log(self, event, **fields):
        self.log_file.write(json.dumps({"event": event, "monotonic_ns": time.monotonic_ns(),
                                       "elapsed_s": time.monotonic()-self.origin, **fields}) + "\n")

    def receive(self, data):
        bad = self.decoder.bad_checksums
        for sid, instruction, params, raw in self.decoder.feed(data):
            self.transaction += 1
            note, replies = self.bus.handle(sid, instruction, params)
            self.log("request", transaction=self.transaction, raw=raw.hex(), **note)
            due = time.monotonic() + len(raw) * self.byte_time + self.latency
            for target, status, payload in replies:
                fault = self.bus.apply_faults(target, instruction, note.get("address"))
                if fault["missing"]:
                    self.log("missing", transaction=self.transaction, id=target, fault=fault)
                    continue
                response = bytearray(packet(target, fault["status"] or status, payload))
                if fault["checksum"]:
                    response[-1] ^= 0x80
                due += fault["latency_ms"] / 1000
                # Virtual byte times, coalesced only when the host wakes up late.
                for index, byte in enumerate(response):
                    due += self.byte_time
                    self.serial_sequence += 1
                    end = {"transaction": self.transaction, "id": target, "status": response[4],
                           "data": list(payload), "raw": response.hex(), "fault": fault}
                    heapq.heappush(self.pending, (due, self.serial_sequence, byte,
                                                  end if index == len(response)-1 else None))
        if self.decoder.bad_checksums != bad:
            self.log("bad_request_checksum", count=self.decoder.bad_checksums)

    def transmit(self):
        now = time.monotonic()
        ready = []
        while self.pending and self.pending[0][0] <= now:
            ready.append(heapq.heappop(self.pending))
        if not ready:
            return
        try:
            count = os.write(self.master, bytes(row[2] for row in ready))
        except BlockingIOError:
            count = 0
        except OSError as e:
            if e.errno != errno.EIO:
                raise
            count = 0
        for row in ready[:count]:
            if row[3] is not None:
                self.log("reply", **row[3])
        for row in ready[count:]:
            heapq.heappush(self.pending, row)

    def run(self):
        while self.running:
            self.bus.advance()
            self.transmit()
            wait = max(0, min(0.01, self.pending[0][0] - time.monotonic())) if self.pending else 0.01
            for key, _ in self.selector.select(wait):
                if key.data == "bus":
                    try:
                        self.receive(os.read(self.master, 4096))
                    except BlockingIOError:
                        pass
                elif key.data == "listen":
                    client, _ = self.listener.accept()
                    client.setblocking(False)
                    self.clients.add(client)
                    self.selector.register(client, selectors.EVENT_READ, bytearray())
                else:
                    client, buffer = key.fileobj, key.data
                    data = client.recv(65536)
                    buffer.extend(data)
                    if b"\n" in buffer or not data or len(buffer) > 65536:
                        try:
                            if len(buffer) > 65536:
                                raise ValueError("control command too long")
                            command = json.loads(buffer.split(b"\n", 1)[0])
                            result = self.bus.control(command)
                            if command.get("op") != "status":
                                self.log("control", command=command, result=result)
                        except (ValueError, KeyError, TypeError) as e:
                            result = {"error": str(e)}
                        # Responses are bounded (16 devices); blocking send with a short
                        # timeout prevents a disconnected CLI from terminating the bus.
                        try:
                            client.settimeout(0.1)
                            client.sendall(json.dumps(result).encode() + b"\n")
                        except OSError:
                            pass
                        self.selector.unregister(client)
                        self.clients.remove(client)
                        client.close()

    def close(self):
        for client in self.clients:
            client.close()
        self.listener.close()
        self.selector.close()
        os.close(self.master)
        os.close(self.slave)
        if self.link_owned and self.link.is_symlink() and os.readlink(self.link) == self.slave_path:
            self.link.unlink()
        if self.socket_owned:
            self.control_path.unlink(missing_ok=True)
        self.log_file.close()


def control_request(path, command):
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
        client.settimeout(3)
        client.connect(str(path))
        client.sendall(json.dumps(command).encode() + b"\n")
        with client.makefile("rb") as reader:
            return json.loads(reader.readline())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    subs = parser.add_subparsers(dest="command", required=True)
    run = subs.add_parser("serve", help="create a PTY and serve the real wire protocol")
    run.add_argument("--link", default="/tmp/duck-ttyS2")
    run.add_argument("--control", default="/tmp/feetech-emu.sock")
    run.add_argument("--log", default="/tmp/feetech-transactions.jsonl")
    run.add_argument("--calibration", type=Path, default=Path(__file__).with_name("calibration.toml"))
    run.add_argument("--byte-us", type=float, default=0, help="10 models 1 Mbaud 8N1, 0 is unpaced")
    run.add_argument("--latency-ms", type=float, default=0)
    run.add_argument("--k", type=float, default=4, help="tracking rate per RAM P unit, per second")
    run.add_argument("--max-speed", type=float, default=2500, help="encoder counts/s at limit=1000")
    ctl = subs.add_parser("ctl", help="send a JSON command (see README)")
    ctl.add_argument("json", help='e.g. \'{"op":"tilt","pitch":10}\'')
    ctl.add_argument("--control", default="/tmp/feetech-emu.sock")
    args = parser.parse_args()
    if args.command == "ctl":
        result = control_request(args.control, json.loads(args.json))
        print(json.dumps(result, indent=2))
        return int("error" in result)
    if any(not math.isfinite(v) or v < 0 for v in (args.byte_us, args.latency_ms, args.k, args.max_speed)):
        parser.error("timing and dynamics parameters must be finite and nonnegative")
    bus = Bus(load_calibration(args.calibration), args.k, args.max_speed)
    emulator = Emulator(bus, args.link, args.control, args.log, args.byte_us, args.latency_ms)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: setattr(emulator, "running", False))
    print(json.dumps({"slave": emulator.slave_path, "port": str(emulator.link),
                      "control": str(emulator.control_path), "log": args.log}), flush=True)
    try:
        emulator.run()
    finally:
        emulator.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
