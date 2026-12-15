#!/usr/bin/env bash
# Run host-native robotd in --fake mode (no hardware, no physics).
#
# Usage:
#   tools/duck-dev/emu-fake.sh             # start interactively; Ctrl-C to stop
#   tools/duck-dev/emu-fake.sh --smoke     # start, verify robotctl health + NDJSON hello/state, stop
#
# Environment:
#   DUCK_FAKE_SOCKET   Unix socket path (default: /tmp/duck-fake.sock)
#   DUCK_FAKE_NO_BUILD Set to 1 to skip `cargo build` if binary exists
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
FW_DIR="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
export PATH="$HOME/.cargo/bin:$HOME/.local/bin:$PATH"

SMOKE=0
EXTRA_ARGS=()
for arg in "$@"; do
  if [ "$arg" = "--smoke" ]; then
    SMOKE=1
  else
    EXTRA_ARGS+=("$arg")
  fi
done

TARGET_DIR="${CARGO_TARGET_DIR:-$FW_DIR/target}/debug"
ROBOTD="$TARGET_DIR/robotd"
ROBOTCTL="$TARGET_DIR/robotctl"

if [ "${DUCK_FAKE_NO_BUILD:-0}" != "1" ] || [ ! -x "$ROBOTD" ] || [ ! -x "$ROBOTCTL" ]; then
  (cd "$FW_DIR" && cargo build --locked --quiet -p robotd -p robotctl)
fi

SOCK="${DUCK_FAKE_SOCKET:-/tmp/duck-fake.sock}"
LOG="${DUCK_FAKE_LOG:-/tmp/duck-fake.log}"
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

"$ROBOTD" --fake --no-policy --socket "$SOCK" "${EXTRA_ARGS[@]}" >"$LOG" 2>&1 &
PID=$!

for _ in $(seq 1 50); do
  [ -S "$SOCK" ] && break
  sleep 0.1
done
[ -S "$SOCK" ] || { echo "error: robotd --fake did not bind $SOCK (see $LOG)" >&2; tail -n 30 "$LOG" >&2; exit 1; }

if [ "$SMOKE" -eq 1 ]; then
  "$ROBOTCTL" --robot-socket "$SOCK" health --json | head -n 25
  python3 - "$SOCK" <<'PY'
import json, socket, sys
s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
s.settimeout(3.0)
s.connect(sys.argv[1])
f = s.makefile("rwb", buffering=0)
def rpc(id_, method, params=None):
    req = {"jsonrpc": "2.0", "id": id_, "method": method}
    if params is not None:
        req["params"] = params
    f.write((json.dumps(req) + "\n").encode())
    return json.loads(f.readline().decode())
hello = rpc(1, "hello", {"api_version": 43})
assert "result" in hello and hello["result"]["api_version"] == 43, f"bad hello: {hello}"
health = rpc(2, "robot.health", {})
assert health["result"]["healthy"] is True, f"unhealthy: {health}"
sub = rpc(3, "robot.subscribe", {})
assert sub["result"]["accepted"] is True, f"sub failed: {sub}"
ev = json.loads(f.readline().decode())
assert ev.get("method") == "robot.state", f"unexpected event: {ev}"
assert len(ev["params"]["joints"]) == 15, f"expected 15 joints"
print(f"OK host-fake: api={hello['result']['api_version']} healthy=true joints=15 t_ns={ev['params']['t_ns']}")
PY
  exit 0
fi

echo "==> robotd --fake running (pid=$PID)"
echo "    socket : $SOCK"
echo "    log    : $LOG"
echo "    example: $ROBOTCTL --robot-socket $SOCK health"
echo "    Press Ctrl-C to stop."
wait "$PID"
