"""Unix-socket JSON-RPC + SCM_RIGHTS + shared-memory client for robotd."""

from __future__ import annotations

import json
import os
import socket
import time
from typing import Any, Sequence

from .shm import (
    ALL_JOINTS_MASK,
    DEFAULT_SEQLOCK_BUDGET_MS,
    CmdWriter,
    ShmBusy,
    StateReader,
    StateSnapshot,
)


class RpcError(RuntimeError):
    """Error returned by robotd over JSON-RPC."""


class Lease:
    """An active joint lease backed by a daemon-created per-lease command memfd."""

    def __init__(
        self,
        client: Client,
        token: str,
        lease_generation: int,
        mask: int,
        expires_tick: int,
        writer: CmdWriter,
    ) -> None:
        self._client = client
        self.token = token
        self.lease_generation = lease_generation
        self.mask = mask
        self.expires_tick = expires_tick
        self._writer = writer
        self._released = False

    def write(
        self,
        positions_rad: Sequence[float],
        *,
        kp: Sequence[int] | int = 5,
        kd: Sequence[int] | int = 0,
        torque_limit: Sequence[int] | int = 1000,
        mask: int | None = None,
        target_tick: int = 0,
    ) -> int:
        if self._released:
            raise RuntimeError("cannot write to a released lease")
        return self._writer.write(
            positions_rad,
            kp=kp,
            kd=kd,
            torque_limit=torque_limit,
            mask=mask,
            target_tick=target_tick,
        )

    def renew(self, ttl_ms: int) -> dict[str, Any]:
        res = self._client.renew(self.token, ttl_ms)
        if res.get("accepted"):
            self.expires_tick = int(res["expires_tick"])
        return res

    def release(self) -> dict[str, Any]:
        if self._released:
            return {"accepted": False, "released_mask": 0, "reason": "already released"}
        self._released = True
        self._writer.close()
        return self._client.release(self.token)

    def close(self) -> None:
        if not self._released:
            try:
                self.release()
            except Exception:
                self._writer.close()
                self._released = True

    def __enter__(self) -> Lease:
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()


class Client:
    """Python client for robotd's controller plane and shared-memory state."""

    def __init__(self, socket_path: str = "/run/robotd.sock", timeout: float = 5.0) -> None:
        self.socket_path = socket_path
        self._sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self._sock.settimeout(timeout)
        self._sock.connect(socket_path)
        self._rx_buf = bytearray()
        self._next_id = 1
        self._state_reader: StateReader | None = None
        self._layout: dict[str, Any] | None = None

    def _rpc(
        self,
        method: str,
        params: dict[str, Any] | None = None,
        *,
        expect_fd: bool = False,
    ) -> tuple[dict[str, Any], list[int]]:
        req_id = self._next_id
        self._next_id += 1
        req: dict[str, Any] = {"jsonrpc": "2.0", "id": req_id, "method": method}
        if params is not None:
            req["params"] = params
        raw = (json.dumps(req) + "\n").encode("utf-8")
        self._sock.sendall(raw)

        received_fds: list[int] = []
        while b"\n" not in self._rx_buf:
            if expect_fd:
                chunk, fds, _flags, _addr = socket.recv_fds(self._sock, 4096, 4)
                received_fds.extend(fds)
            else:
                chunk = self._sock.recv(4096)
            if not chunk:
                for fd in received_fds:
                    os.close(fd)
                raise EOFError(f"robotd closed connection during {method}")
            self._rx_buf.extend(chunk)

        nl = self._rx_buf.index(b"\n")
        line = bytes(self._rx_buf[:nl]).decode("utf-8")
        del self._rx_buf[: nl + 1]
        msg = json.loads(line)
        if "error" in msg and msg["error"] is not None:
            for fd in received_fds:
                os.close(fd)
            raise RpcError(f"{method} failed: {msg['error']}")
        return msg["result"], received_fds

    def hello(self, api_version: int = 43) -> dict[str, Any]:
        res, _ = self._rpc("hello", {"api_version": api_version})
        return res

    def health(self) -> dict[str, Any]:
        res, _ = self._rpc("robot.health", {})
        return res

    def init(self) -> dict[str, Any]:
        res, _ = self._rpc("robot.init", {})
        return res

    def relax(self) -> dict[str, Any]:
        res, _ = self._rpc("robot.relax", {})
        return res

    def stop(self) -> dict[str, Any]:
        res, _ = self._rpc("robot.stop", {})
        return res

    def enable(self, on: bool = True, toggle: bool = False) -> dict[str, Any]:
        res, _ = self._rpc("robot.enable", {"on": on, "toggle": toggle})
        return res

    def layout(self) -> dict[str, Any]:
        res, _ = self._rpc("controller.layout", {})
        self._layout = res
        return res

    def open_state(self, *, busy_budget_ms: float = DEFAULT_SEQLOCK_BUDGET_MS) -> StateReader:
        layout = self.layout()
        if self._state_reader is not None:
            if self._state_reader.instance_id == int(layout["instance_id"]):
                self._state_reader.busy_budget_ms = float(busy_budget_ms)
                return self._state_reader
            self._state_reader.close()
        self._state_reader = StateReader(
            layout["state_path"],
            expected_instance_id=int(layout["instance_id"]),
            busy_budget_ms=busy_budget_ms,
        )
        return self._state_reader

    def read_state(self, *, budget_ms: float | None = None) -> StateSnapshot | None:
        if self._state_reader is None:
            self.open_state()
        assert self._state_reader is not None
        return self._state_reader.read(budget_ms=budget_ms)

    def wait_next_tick(self, last_tick: int, timeout_s: float = 0.2) -> StateSnapshot:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            try:
                snap = self.read_state()
            except ShmBusy:
                time.sleep(0.0005)
                continue
            if snap is not None and snap.tick > last_tick:
                return snap
            time.sleep(0.0005)
        raise TimeoutError(f"no new state tick after {last_tick} within {timeout_s}s")

    def set_mode(
        self,
        mode: str,
        *,
        plugin_path: str | None = None,
        plugin_budget_us: int | None = None,
        max_rate_rad_s: float | None = None,
        sync_mode: str | None = None,
        lockstep_deadline_us: int | None = None,
    ) -> dict[str, Any]:
        params: dict[str, Any] = {"mode": mode}
        if plugin_path is not None:
            params["plugin_path"] = plugin_path
        if plugin_budget_us is not None:
            params["plugin_budget_us"] = int(plugin_budget_us)
        if max_rate_rad_s is not None:
            params["max_rate_rad_s"] = float(max_rate_rad_s)
        if sync_mode is not None:
            params["sync_mode"] = sync_mode
        if lockstep_deadline_us is not None:
            params["lockstep_deadline_us"] = int(lockstep_deadline_us)
        res, _ = self._rpc("controller.setMode", params)
        return res

    def claim(
        self,
        mask: int = ALL_JOINTS_MASK,
        ttl_ms: int = 1000,
        *,
        command_max_age_ms: int | None = None,
        timestamp_max_age_ms: int | None = None,
        sync_mode: str | None = None,
        lockstep_deadline_us: int | None = None,
    ) -> Lease:
        if self._layout is None:
            self.layout()
        assert self._layout is not None
        params: dict[str, Any] = {"mask": int(mask), "ttl_ms": int(ttl_ms)}
        if command_max_age_ms is not None:
            params["command_max_age_ms"] = int(command_max_age_ms)
        if timestamp_max_age_ms is not None:
            params["timestamp_max_age_ms"] = int(timestamp_max_age_ms)
        if sync_mode is not None:
            params["sync_mode"] = sync_mode
        if lockstep_deadline_us is not None:
            params["lockstep_deadline_us"] = int(lockstep_deadline_us)
        res, fds = self._rpc("controller.claim", params, expect_fd=True)
        if not res.get("accepted"):
            for fd in fds:
                os.close(fd)
            raise RpcError(f"controller.claim refused: {res.get('reason')}")
        if len(fds) != 1:
            for fd in fds:
                os.close(fd)
            raise RuntimeError(f"expected 1 memfd via SCM_RIGHTS, got {len(fds)}")
        writer = CmdWriter(
            fd=fds[0],
            token_hex=str(res["token"]),
            expected_instance_id=int(self._layout["instance_id"]),
            expected_lease_generation=int(res["lease_generation"]),
            expected_mask=int(res["mask"]),
        )
        return Lease(
            client=self,
            token=str(res["token"]),
            lease_generation=int(res["lease_generation"]),
            mask=int(res["mask"]),
            expires_tick=int(res["expires_tick"]),
            writer=writer,
        )

    def renew(self, token: str, ttl_ms: int) -> dict[str, Any]:
        res, _ = self._rpc("controller.renew", {"token": token, "ttl_ms": int(ttl_ms)})
        return res

    def release(self, token: str) -> dict[str, Any]:
        res, _ = self._rpc("controller.release", {"token": token})
        return res

    def set_loop_rate(
        self,
        hz: float,
        *,
        rt_priority: int | None = None,
        mlockall: bool | None = None,
    ) -> dict[str, Any]:
        params: dict[str, Any] = {"hz": float(hz)}
        if rt_priority is not None:
            params["rt_priority"] = int(rt_priority)
        if mlockall is not None:
            params["mlockall"] = bool(mlockall)
        res, _ = self._rpc("controller.setLoopRate", params)
        return res

    def recorder_start(self, path: str, capacity: int | None = None) -> dict[str, Any]:
        params: dict[str, Any] = {"path": path}
        if capacity is not None:
            params["capacity"] = int(capacity)
        res, _ = self._rpc("controller.recorderStart", params)
        return res

    def recorder_stop(self) -> dict[str, Any]:
        res, _ = self._rpc("controller.recorderStop", {})
        return res

    def close(self) -> None:
        if self._state_reader is not None:
            self._state_reader.close()
            self._state_reader = None
        if self._sock is not None:
            try:
                self._sock.close()
            finally:
                self._sock = None  # type: ignore[assignment]

    def __enter__(self) -> Client:
        return self

    def __exit__(self, exc_type: Any, exc: Any, tb: Any) -> None:
        self.close()
