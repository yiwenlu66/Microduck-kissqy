#!/usr/bin/env bash
# Run MuJoCo physics simulator (duck-body) + host-native robotd --sim with ONNX walk policy.
#
# Usage:
#   tools/duck-dev/emu-sim.sh               # headless interactive; Ctrl-C to stop
#   tools/duck-dev/emu-sim.sh --viewer      # open MuJoCo passive viewer window
#   tools/duck-dev/emu-sim.sh --smoke       # stand up + walk forward in physics, verify upright, exit
#
# Environment:
#   DUCK_SIM_RL        Path to microduck_rl clone (default: /home/yiwen/microduck/src/microduck_rl)
#   DUCK_SIM_PYTHON    Python with mujoco+numpy (default: ~/.local/share/microduck-sim-venv/bin/python)
#   ORT_DYLIB_PATH     Host libonnxruntime.so.1.28.0 (default: ~/.local/lib/onnxruntime-1.28.0/lib/libonnxruntime.so.1.28.0)
#   DUCK_SIM_PORT      TCP port for MuJoCo body server (default: 7801)
#   DUCK_SIM_KEYFRAME  Initial MuJoCo keyframe (default: SIT)
#   DUCK_SIM_STATE     Runtime dir for socket/logs/params (default: /tmp/duck-dev-sim)
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
FW_DIR="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
export PATH="$HOME/.cargo/bin:$HOME/.local/bin:$PATH"

SMOKE=0
VIEWER=0
for arg in "$@"; do
  case "$arg" in
    --smoke)  SMOKE=1 ;;
    --viewer) VIEWER=1 ;;
    -h|--help)
      sed -n '2,14p' "${BASH_SOURCE[0]}"
      exit 0
      ;;
    *) echo "error: unknown arg: $arg" >&2; exit 2 ;;
  esac
done

RL_DIR="${DUCK_SIM_RL:-/home/yiwen/microduck/src/microduck_rl}"
SIM_PY="${DUCK_SIM_PYTHON:-$HOME/.local/share/microduck-sim-venv/bin/python}"
ORT="${ORT_DYLIB_PATH:-$HOME/.local/lib/onnxruntime-1.28.0/lib/libonnxruntime.so.1.28.0}"
PORT="${DUCK_SIM_PORT:-7801}"
KEYFRAME="${DUCK_SIM_KEYFRAME:-SIT}"
STATE="${DUCK_SIM_STATE:-/tmp/duck-dev-sim}"
POLICIES="${DUCK_SIM_POLICIES:-$FW_DIR/policies}"

[ -d "$RL_DIR/src/mjlab_microduck/sim" ] || { echo "error: microduck_rl not found at $RL_DIR" >&2; exit 1; }
[ -x "$SIM_PY" ] || { echo "error: sim python not found at $SIM_PY" >&2; exit 1; }
[ -f "$ORT" ] || { echo "error: host ONNX Runtime not found at $ORT" >&2; exit 1; }
[ -f "$POLICIES/walk/policy.onnx" ] || { echo "error: walk policy not found at $POLICIES/walk/policy.onnx" >&2; exit 1; }

TARGET_DIR="${CARGO_TARGET_DIR:-$FW_DIR/target}/debug"
ROBOTD="$TARGET_DIR/robotd"
ROBOTCTL="$TARGET_DIR/robotctl"
if [ "${DUCK_SIM_NO_BUILD:-0}" != "1" ] || [ ! -x "$ROBOTD" ] || [ ! -x "$ROBOTCTL" ]; then
  (cd "$FW_DIR" && cargo build --locked --quiet -p robotd -p robotctl)
fi

mkdir -p "$STATE"
SOCK="$STATE/duck.sock"
[ -S "$SOCK" ] && /bin/rm -f "$SOCK"

cat > "$STATE/robotd.toml" <<TOML
[policy]
enabled = true
walk = "$POLICIES/walk/policy.onnx"
stand = "$POLICIES/stand/policy.onnx"
sitstand = "$POLICIES/sitstand/policy.onnx"
ground_pick = "$POLICIES/ground_pick/policy.onnx"
kick_left = "$POLICIES/kick_left/policy.onnx"
kick_right = "none"
roulade = "$POLICIES/roulade/policy.onnx"

[audio]
device = "default"
TOML

BPID=""
RPID=""
cleanup() {
  [ -n "$RPID" ] && kill "$RPID" 2>/dev/null || true
  [ -n "$BPID" ] && kill "$BPID" 2>/dev/null || true
  [ -n "$RPID" ] && wait "$RPID" 2>/dev/null || true
  [ -n "$BPID" ] && wait "$BPID" 2>/dev/null || true
  [ -S "$SOCK" ] && /bin/rm -f "$SOCK" || true
}
trap cleanup EXIT INT TERM

HEADLESS_ARG=(--headless)
[ "$VIEWER" -eq 1 ] && HEADLESS_ARG=()

PYTHONPATH="$RL_DIR/src" "$SIM_PY" -m mjlab_microduck.sim.body_server \
  --port "$PORT" --ducks 1 --keyframe "$KEYFRAME" "${HEADLESS_ARG[@]}" \
  >"$STATE/body.log" 2>&1 &
BPID=$!

for _ in $(seq 1 60); do
  if python3 -c "import socket; s=socket.create_connection(('127.0.0.1', $PORT), 0.2); s.close()" 2>/dev/null; then
    break
  fi
  sleep 0.1
done

DUCK_RUNTIME_DIR="$STATE" ORT_DYLIB_PATH="$ORT" RUST_LOG="${RUST_LOG:-info}" \
  "$ROBOTD" --sim "127.0.0.1:$PORT" --params "$STATE/robotd.toml" --socket "$SOCK" \
  >"$STATE/robotd.log" 2>&1 &
RPID=$!

for _ in $(seq 1 60); do
  [ -S "$SOCK" ] && break
  sleep 0.1
done
[ -S "$SOCK" ] || { echo "error: robotd --sim did not bind $SOCK (see $STATE/robotd.log)" >&2; tail -n 30 "$STATE/robotd.log" >&2; exit 1; }

if [ "$SMOKE" -eq 1 ]; then
  python3 - "$SOCK" <<'PY'
import json, socket, sys, time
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
for _ in range(40):
    h = rpc(2, "robot.health", {})["result"]
    if h["healthy"] and h["control_loop"]["ticks"] > 2:
        break
    time.sleep(0.05)
assert h["healthy"], f"robotd unhealthy: {h}"
en = rpc(3, "robot.enable", {"on": True})
assert en["result"]["accepted"], f"enable refused: {en}"
sub = rpc(4, "robot.subscribe", {})
assert sub["result"]["accepted"], sub
s2 = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
s2.connect(sys.argv[1])
f2 = s2.makefile("rwb", buffering=0)
t0 = time.monotonic()
next_move = t0
mid = 10
transitions = []
last = None
while time.monotonic() - t0 < 7.0:
    now = time.monotonic()
    if now - t0 > 2.5 and now >= next_move:
        f2.write((json.dumps({"jsonrpc": "2.0", "id": mid, "method": "robot.move", "params": {"vx": 0.15, "vy": 0.0, "vyaw": 0.0}}) + "\n").encode())
        f2.readline()
        mid += 1
        next_move = now + 0.1
    ev = json.loads(f.readline().decode())
    if ev.get("method") == "robot.state":
        last = ev["params"]
        pol = last.get("policy")
        if not transitions or transitions[-1] != pol:
            transitions.append(pol)
assert "walk" in transitions, f"never entered walk policy; transitions={transitions}"
assert last["safety"]["fallen"] is False, f"duck fell: {last['safety']}"
print(f"OK mujoco-sim: transitions={transitions} fallen=false grav_z={last['safety']['gravity'][2]:.3f} odom={[round(x,3) for x in last['odom']['position']]}")
PY
  exit 0
fi

echo "==> MuJoCo duck-body (pid=$BPID, port=$PORT) + robotd --sim (pid=$RPID) running"
echo "    socket   : $SOCK"
echo "    logs     : $STATE/robotd.log, $STATE/body.log"
echo "    stand up : $ROBOTCTL --robot-socket $SOCK robot enable"
echo "    health   : $ROBOTCTL --robot-socket $SOCK health"
echo "    Press Ctrl-C to stop."
wait "$RPID"
