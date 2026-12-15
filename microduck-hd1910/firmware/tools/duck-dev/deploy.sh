#!/usr/bin/env bash
# Deploy cross-built aarch64 binaries to /opt/robot/duck-dev/<sha>/ on the robot.
# Never overwrites stock binaries (/opt/robot/feetech-ft5-r5/) or configs (/etc/robot/feetech-ft5/).
# Never compiles on the robot.
#
# Usage:
#   tools/duck-dev/deploy.sh [<sha>]
#
# Environment:
#   DUCK_HOST       SSH target (default: radxa@10.42.0.249)
#   DUCK_SUDO_PW    Remote sudo password (default: microduck)
#   DUCK_BIN_DIR    Local dir with cross-built binaries (default: target/aarch64-unknown-linux-gnu/release)
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
FW_DIR="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
REPO_ROOT="$(git -C "$FW_DIR" rev-parse --show-toplevel)"

HOST="${DUCK_HOST:-radxa@10.42.0.249}"
SUDO_PW="${DUCK_SUDO_PW:-microduck}"
BIN_DIR="${DUCK_BIN_DIR:-${CARGO_TARGET_DIR:-$FW_DIR/target}/aarch64-unknown-linux-gnu/release}"
SHA="${1:-$(git -C "$REPO_ROOT" rev-parse --short=12 HEAD)}"
DEST="/opt/robot/duck-dev/${SHA}"

[ -x "$BIN_DIR/robotd" ] || { echo "error: $BIN_DIR/robotd not found; run tools/duck-dev/build-cross.sh first" >&2; exit 1; }

# Verify ELF machine is AArch64 before shipping anything to the robot.
readelf -h "$BIN_DIR/robotd" | grep -q 'AArch64' || { echo "error: $BIN_DIR/robotd is not AArch64" >&2; exit 1; }

FILES=("robotd")
for opt in robotctl mediad; do
  if [ -x "$BIN_DIR/$opt" ] && readelf -h "$BIN_DIR/$opt" 2>/dev/null | grep -q 'AArch64'; then
    FILES+=("$opt")
  fi
done

CTL_SOCK="/tmp/duck-ssh-ctl-$$"
SSH_OPTS=(-o BatchMode=yes -o ConnectTimeout=10 -o ControlMaster=auto -o "ControlPath=$CTL_SOCK" -o ControlPersist=60)
cleanup() {
  ssh -o "ControlPath=$CTL_SOCK" -O exit "$HOST" 2>/dev/null || true
}
trap cleanup EXIT

STAGE="/tmp/duck-dev-stage-${SHA}-$$"
echo "==> Staging ${FILES[*]} -> ${HOST}:${DEST}"

LOCAL_SUMS=""
STAGE_PATHS=()
for f in "${FILES[@]}"; do
  sha="$(sha256sum "$BIN_DIR/$f" | awk '{print $1}')"
  LOCAL_SUMS+="${sha}  ${DEST}/${f}"$'\n'
  STAGE_PATHS+=("$BIN_DIR/$f")
done

MANIFEST="$(cat <<EOF
sha=${SHA}
git_head=$(git -C "$REPO_ROOT" rev-parse HEAD)
deployed_utc=$(date -u +%Y-%m-%dT%H:%M:%SZ)
files=${FILES[*]}
EOF
)"

ssh "${SSH_OPTS[@]}" "$HOST" "mkdir -p '$STAGE'"
scp -q "${SSH_OPTS[@]}" "${STAGE_PATHS[@]}" "${HOST}:${STAGE}/"

ssh "${SSH_OPTS[@]}" "$HOST" "SUDO_PW='$SUDO_PW' STAGE='$STAGE' DEST='$DEST' bash -s" <<EOF
set -euo pipefail
r_sudo() { printf '%s\n' "\$SUDO_PW" | sudo -S -p '' "\$@"; }
r_sudo install -d -m 0755 /opt/robot/duck-dev "\$DEST"
for f in ${FILES[*]}; do
  r_sudo install -m 0755 "\$STAGE/\$f" "\$DEST/\$f"
done
printf '%s\n' '$MANIFEST' > "\$STAGE/MANIFEST.txt"
r_sudo install -m 0644 "\$STAGE/MANIFEST.txt" "\$DEST/MANIFEST.txt"
rm -rf "\$STAGE"
EOF

echo "==> Verifying SHA256 checksums on ${HOST}"
printf '%s' "$LOCAL_SUMS" | ssh "${SSH_OPTS[@]}" "$HOST" "sha256sum -c -"

echo "==> Deployed to ${HOST}:${DEST}"
echo "    Switch to fork : tools/duck-dev/use-fork.sh ${SHA}"
echo "    Rollback stock : tools/duck-dev/use-stock.sh"
