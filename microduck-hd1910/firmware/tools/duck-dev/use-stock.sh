#!/usr/bin/env bash
# Remove duck-dev systemd drop-in(s) and restore stock robotd (and mediad if overridden).
#
# Usage:
#   tools/duck-dev/use-stock.sh
#
# Environment:
#   DUCK_HOST       SSH target (default: radxa@10.42.0.249)
#   DUCK_SUDO_PW    Remote sudo password (default: microduck)
set -euo pipefail

HOST="${DUCK_HOST:-radxa@10.42.0.249}"
SUDO_PW="${DUCK_SUDO_PW:-microduck}"

echo "==> Restoring stock systemd units on ${HOST}"

ssh -o BatchMode=yes -o ConnectTimeout=10 "$HOST" \
  "SUDO_PW='$SUDO_PW' bash -s" <<'REMOTE'
set -euo pipefail
r_sudo() { printf '%s\n' "$SUDO_PW" | sudo -S -p '' "$@"; }

RESTART_MEDIAD=0
if [ -f /etc/systemd/system/robotd.service.d/zzzzz-duck-dev.conf ]; then
  r_sudo rm -f /etc/systemd/system/robotd.service.d/zzzzz-duck-dev.conf
fi
if [ -f /etc/systemd/system/mediad.service.d/zzzzzzz-duck-dev.conf ]; then
  r_sudo rm -f /etc/systemd/system/mediad.service.d/zzzzzzz-duck-dev.conf
  RESTART_MEDIAD=1
fi

r_sudo systemctl daemon-reload
r_sudo systemctl restart robotd
if [ "$RESTART_MEDIAD" -eq 1 ]; then
  r_sudo systemctl restart mediad
fi

for _ in $(seq 1 40); do
  if systemctl is-active --quiet robotd && [ -S /run/robotd.sock ]; then
    break
  fi
  sleep 0.25
done

systemctl is-active --quiet robotd || { echo "error: stock robotd failed to start" >&2; journalctl -u robotd -n 30 --no-pager >&2; exit 1; }
PID="$(systemctl show -p MainPID --value robotd)"
EXE="$(r_sudo readlink -f "/proc/${PID}/exe")"
echo "stock robotd active: pid=${PID} exe=${EXE}"
if [ "$EXE" != "/opt/robot/feetech-ft5-r5/robotd" ]; then
  echo "error: expected /opt/robot/feetech-ft5-r5/robotd, got ${EXE}" >&2
  exit 1
fi
if [ "$RESTART_MEDIAD" -eq 1 ]; then
  MPID="$(systemctl show -p MainPID --value mediad)"
  MEXE="$(r_sudo readlink -f "/proc/${MPID}/exe")"
  echo "stock mediad active: pid=${MPID} exe=${MEXE}"
fi
REMOTE
