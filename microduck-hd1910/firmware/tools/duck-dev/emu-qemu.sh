#!/usr/bin/env bash
# Run cross-built aarch64 robotd under qemu-user in --fake mode (ABI/runtime sanity check).
#
# Usage:
#   tools/duck-dev/emu-qemu.sh            # run interactively; Ctrl-C to stop
#   tools/duck-dev/emu-qemu.sh --smoke    # verify --version, JSON-RPC hello/health/state, exit
#
# Environment:
#   QEMU_AARCH64       Path to qemu-aarch64-static (default: ~/.local/bin/qemu-aarch64-static)
#   DUCK_SYSROOT       ARM64 sysroot with libc6 (default: ~/.cache/duck-aarch64-sysroot)
#   DUCK_QEMU_BINARY   Path to aarch64 robotd (default: target/aarch64-unknown-linux-gnu/release/robotd)
#   DUCK_QEMU_SOCKET   Unix socket path (default: /tmp/duck-qemu-fake.sock)
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
FW_DIR="$(cd -- "$SCRIPT_DIR/../.." && pwd)"

SMOKE=0
EXTRA_ARGS=()
for arg in "$@"; do
  if [ "$arg" = "--smoke" ]; then
    SMOKE=1
  else
    EXTRA_ARGS+=("$arg")
  fi
done

QEMU="${QEMU_AARCH64:-$HOME/.local/bin/qemu-aarch64-static}"
SYSROOT="${DUCK_SYSROOT:-$HOME/.cache/duck-aarch64-sysroot}"
BIN="${DUCK_QEMU_BINARY:-${CARGO_TARGET_DIR:-$FW_DIR/target}/aarch64-unknown-linux-gnu/release/robotd}"
SOCK="${DUCK_QEMU_SOCKET:-/tmp/duck-qemu-fake.sock}"
LOG="${DUCK_QEMU_LOG:-/tmp/duck-qemu-fake.log}"

[ -x "$QEMU" ] || { echo "error: qemu-aarch64 not found at $QEMU" >&2; exit 1; }
[ -e "$SYSROOT/lib/ld-linux-aarch64.so.1" ] || { echo "error: arm64 ld-linux missing in $SYSROOT" >&2; exit 1; }
[ -x "$BIN" ] || { echo "error: cross-built robotd not found at $BIN (run build-cross.sh first)" >&2; exit 1; }

[ -S "$SOCK" ] && /bin/rm -f "$SOCK"

PID=""
cleanup() {
  if [ -n "$PID" ]; then
    kill "$PID" 2>/dev/null || true
    wait "$PID" 2>/dev/null || true
  fi
  [ -S "$SOCK" ] && /bin/rm -f "$SOCK" || true
}
trap cleanup EXIT INT TERM

if [ "$SMOKE" -eq 1 ]; then
  VER="$("$QEMU" -L "$SYSROOT" "$BIN" --version)"
  echo "QEMU --version: $VER"
fi

"$QEMU" -L "$SYSROOT" "$BIN" --fake --no-policy --socket "$SOCK" "${EXTRA_ARGS[@]}" >"$LOG" 2>&1 &
PID=$!

for _ in $(seq 1 80); do
  [ -S "$SOCK" ] && break
  sleep 0.1
done
[ -S "$SOCK" ] || { echo "error: qemu robotd did not bind $SOCK (see $LOG)" >&2; tail -n 30 "$LOG" >&2; exit 1; }

if [ "$SMOKE" -eq 1 ]; then
  python3 - "$SOCK" <<'PY'
import json, socket, sys
s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
s.settimeout(5.0)
s.connect(sys.argv[1])
f = s.makefile("rwb", buffering=0)
def rpc(id_, method, params=None):
    req = {"jsonrpc": "2.0", "id": id_, "method": method}
    if params is not None:
        req["params"] = params
    f.write((json.dumps(req) + "\n").encode())
    return json.loads(f.readline().decode())
hello = rpc(1, "hello", {"api_version": 43})
assert hello["result"]["api_version"] == 43, hello
health = rpc(2, "robot.health", {})
assert health["result"]["healthy"] is True, health
sub = rpc(3, "robot.subscribe", {})
assert sub["result"]["accepted"] is True, sub
ev = json.loads(f.readline().decode())
assert ev.get("method") == "robot.state" and len(ev["params"]["joints"]) == 15, ev
print(f"OK qemu-aarch64-fake: api={hello['result']['api_version']} healthy=true joints=15 t_ns={ev['params']['t_ns']}")
PY
  exit 0
fi

echo "==> qemu-aarch64 robotd --fake running (pid=$PID)"
echo "    binary : $BIN"
echo "    socket : $SOCK"
echo "    log    : $LOG"
echo "    Press Ctrl-C to stop."
wait "$PID"
