#!/usr/bin/env bash
# Torque-OFF read-only smoke verification against the robot's running robotd.
# Verifies: active MainPID exe, robotctl health, raw NDJSON hello (API 43),
# robot.health, and robot.subscribe state stream with safety.limp == true (torque off).
# NEVER calls robot.init or robot.enable.
#
# Usage:
#   tools/duck-dev/smoke-robot.sh [<expected-exe-path>]
#
# Environment:
#   DUCK_HOST       SSH target (default: radxa@10.42.0.249)
#   DUCK_SUDO_PW    Remote sudo password (default: microduck)
set -euo pipefail

HOST="${DUCK_HOST:-radxa@10.42.0.249}"
SUDO_PW="${DUCK_SUDO_PW:-microduck}"
EXPECTED_EXE="${1:-}"

ssh -o BatchMode=yes -o ConnectTimeout=10 "$HOST" \
  "SUDO_PW='$SUDO_PW' EXPECTED_EXE='$EXPECTED_EXE' bash -s" <<'REMOTE'
set -euo pipefail
r_sudo() { printf '%s\n' "$SUDO_PW" | sudo -S -p '' "$@"; }

PID="$(systemctl show -p MainPID --value robotd)"
EXE="$(r_sudo readlink -f "/proc/${PID}/exe")"
SHA="$(sha256sum "$EXE" | awk '{print $1}')"
echo "pid=${PID} exe=${EXE} sha256=${SHA}"
if [ -n "$EXPECTED_EXE" ] && [ "$EXE" != "$EXPECTED_EXE" ]; then
  echo "error: expected exe=$EXPECTED_EXE got $EXE" >&2
  exit 1
fi

echo "--- robotctl health ---"
ROBOTCTL="/usr/local/bin/robotctl"
if [ -x "$(dirname "$EXE")/robotctl" ]; then
  ROBOTCTL="$(dirname "$EXE")/robotctl"
fi
"$ROBOTCTL" health || true

echo "--- raw NDJSON hello + robot.health + robot.subscribe (5 frames, torque-off) ---"
python3 - <<'PY'
import json, socket, time

s = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
s.settimeout(5.0)
s.connect("/run/robotd.sock")
f = s.makefile("rwb", buffering=0)

def rpc(id_, method, params=None):
    req = {"jsonrpc": "2.0", "id": id_, "method": method}
    if params is not None:
        req["params"] = params
    f.write((json.dumps(req) + "\n").encode())
    return json.loads(f.readline().decode())

hello = rpc(1, "hello", {"api_version": 43})
print("hello:", hello)
assert "result" in hello and hello["result"]["api_version"] == 43, hello

# Wait briefly for control loop to report healthy after restart
health = None
for _ in range(30):
    health = rpc(2, "robot.health", {})["result"]
    if health.get("healthy") and health.get("control_loop", {}).get("ticks", 0) >= 5:
        break
    time.sleep(0.1)
print("health:", json.dumps(health))
assert health["healthy"] is True, health

sub = rpc(3, "robot.subscribe", {})
print("subscribe:", sub)
assert sub["result"]["accepted"] is True, sub

frames = []
for _ in range(5):
    ev = json.loads(f.readline().decode())
    if ev.get("method") == "robot.state":
        frames.append(ev["params"])

assert len(frames) >= 5, f"expected 5 frames, got {len(frames)}"
last = frames[-1]
assert len(last["joints"]) == 15, f"expected 15 joints, got {len(last['joints'])}"
assert last["safety"]["limp"] is True, f"expected torque off (limp=True), got {last['safety']}"
print(
    f"OK torque-off stream: frames={len(frames)} limp={last['safety']['limp']} "
    f"policy={last['policy']} joints0..3={[round(x, 3) for x in last['joints'][:3]]} "
    f"grav={[round(x, 3) for x in last['safety']['gravity']]}"
)
PY
REMOTE
