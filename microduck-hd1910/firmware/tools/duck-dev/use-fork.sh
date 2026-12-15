#!/usr/bin/env bash
# Switch robotd.service and/or mediad.service on the robot to a deployed fork binary under /opt/robot/duck-dev/<sha>/
# via a removable systemd drop-in (zzzzz-duck-dev.conf, sorting above zzzz-r17-0151.conf and
# zzzz-studio-bus.conf). Keeps identical args, params, calibration, and ORT_DYLIB_PATH.
# Torque stays OFF (never calls robot.init or robot.enable).
#
# Usage:
#   tools/duck-dev/use-fork.sh [<sha>] [--with-mediad | --mediad-only] [--frame-ring-path /run/mediad/frames.shm]
#
# Environment:
#   DUCK_HOST       SSH target (default: radxa@10.42.0.249)
#   DUCK_SUDO_PW    Remote sudo password (default: microduck)
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
FW_DIR="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
REPO_ROOT="$(git -C "$FW_DIR" rev-parse --show-toplevel)"

HOST="${DUCK_HOST:-radxa@10.42.0.249}"
SUDO_PW="${DUCK_SUDO_PW:-microduck}"
SHA=""
WITH_MEDIAD=0
WITH_ROBOTD=1
RING_PATH=""

while [ "$#" -gt 0 ]; do
  arg="$1"
  shift
  case "$arg" in
    --with-mediad) WITH_MEDIAD=1 ;;
    --mediad-only) WITH_MEDIAD=1; WITH_ROBOTD=0 ;;
    --frame-ring-path)
      [ "$#" -gt 0 ] || { echo "error: --frame-ring-path requires an absolute path" >&2; exit 2; }
      RING_PATH="$1"; shift
      [[ "$RING_PATH" =~ ^/[a-zA-Z0-9_./-]+$ ]] || { echo "error: unsafe frame ring path" >&2; exit 2; }
      ;;
    -h|--help) sed -n '2,12p' "${BASH_SOURCE[0]}"; exit 0 ;;
    --*) echo "error: unexpected flag: $arg" >&2; exit 2 ;;
    *)
      if [ -z "$SHA" ]; then SHA="$arg"; else echo "error: unexpected arg: $arg" >&2; exit 2; fi
      ;;
  esac
done

[ -n "$SHA" ] || SHA="$(git -C "$REPO_ROOT" rev-parse --short=12 HEAD)"
[[ "$SHA" =~ ^[[:xdigit:]]{7,40}$ ]] || { echo "error: expected Git SHA" >&2; exit 2; }
[ -z "$RING_PATH" ] || [ "$WITH_MEDIAD" -eq 1 ] || { echo "error: ring path requires switching mediad" >&2; exit 2; }
DEST="/opt/robot/duck-dev/${SHA}"

echo "==> Switching ${HOST} -> ${DEST} (robotd=${WITH_ROBOTD}, mediad=${WITH_MEDIAD})"

ssh -o BatchMode=yes -o ConnectTimeout=10 "$HOST" \
  "SUDO_PW='$SUDO_PW' DEST='$DEST' WITH_MEDIAD='$WITH_MEDIAD' WITH_ROBOTD='$WITH_ROBOTD' RING_PATH='$RING_PATH' bash -s" <<'REMOTE'
set -euo pipefail
r_sudo() { printf '%s\n' "$SUDO_PW" | sudo -S -p '' "$@"; }

[ "$WITH_ROBOTD" -eq 0 ] || [ -x "$DEST/robotd" ] || { echo "error: $DEST/robotd missing on robot; run deploy.sh first" >&2; exit 1; }
if [ "$WITH_MEDIAD" -eq 1 ]; then
  [ -x "$DEST/mediad" ] || { echo "error: $DEST/mediad missing on robot" >&2; exit 1; }
fi

TMP_DROPIN="$(mktemp)"
trap 'rm -f "$TMP_DROPIN"' EXIT

if [ "$WITH_ROBOTD" -eq 1 ]; then
  r_sudo install -d -m 0755 /etc/systemd/system/robotd.service.d
  cat > "$TMP_DROPIN" <<EOF
# duck-dev fork override — remove via use-stock.sh to restore stock robotd.
# Sorts strictly after zzzz-r17-0151.conf and zzzz-studio-bus.conf, inheriting
# Environment=ORT_DYLIB_PATH, ReadWritePaths, DeviceAllow, and ConditionPathExists.
[Service]
ExecStart=
ExecStart=${DEST}/robotd --socket /run/robotd.sock --params /etc/robot/feetech-ft5/robotd.toml --port /dev/ttyS2
EOF
  r_sudo install -m 0644 "$TMP_DROPIN" /etc/systemd/system/robotd.service.d/zzzzz-duck-dev.conf
fi

if [ "$WITH_MEDIAD" -eq 1 ]; then
  r_sudo install -d -m 0755 /etc/systemd/system/mediad.service.d
  cat > "$TMP_DROPIN" <<EOF
# duck-dev fork override — remove via use-stock.sh to restore stock mediad.
[Service]
ExecStart=
ExecStart=${DEST}/mediad${RING_PATH:+ --frame-ring-path $RING_PATH}
EOF
  r_sudo install -m 0644 "$TMP_DROPIN" /etc/systemd/system/mediad.service.d/zzzzzzz-duck-dev.conf
fi

r_sudo systemctl daemon-reload
if [ "$WITH_ROBOTD" -eq 1 ]; then
  r_sudo systemctl restart robotd
fi
if [ "$WITH_MEDIAD" -eq 1 ]; then
  r_sudo systemctl restart mediad
fi

if [ "$WITH_ROBOTD" -eq 1 ]; then
  for _ in $(seq 1 40); do
    if systemctl is-active --quiet robotd && [ -S /run/robotd.sock ]; then
      break
    fi
    sleep 0.25
  done

  systemctl is-active --quiet robotd || { echo "error: robotd failed to start" >&2; journalctl -u robotd -n 30 --no-pager >&2; exit 1; }
  PID="$(systemctl show -p MainPID --value robotd)"
  EXE="$(r_sudo readlink -f "/proc/${PID}/exe")"
  echo "robotd active: pid=${PID} exe=${EXE}"
  if [ "$EXE" != "${DEST}/robotd" ]; then
    echo "error: expected ${DEST}/robotd, got ${EXE}" >&2
    exit 1
  fi
fi
if [ "$WITH_MEDIAD" -eq 1 ]; then
  MPID="$(systemctl show -p MainPID --value mediad)"
  MEXE="$(r_sudo readlink -f "/proc/${MPID}/exe")"
  systemctl is-active --quiet mediad && [ "$MEXE" = "${DEST}/mediad" ] || {
    echo "error: expected active ${DEST}/mediad, got ${MEXE}" >&2; exit 1;
  }
  echo "mediad active: pid=${MPID} exe=${MEXE}"
fi
REMOTE
