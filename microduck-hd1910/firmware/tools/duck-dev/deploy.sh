#!/usr/bin/env bash
# Deploy cross-built aarch64 binaries to /opt/robot/duck-dev/<sha>/ on the robot.
# Never overwrites stock binaries (/opt/robot/feetech-ft5-r5/) or configs (/etc/robot/feetech-ft5/).
# Never compiles on the robot.
#
# Usage:
#   tools/duck-dev/deploy.sh [<sha>] [--mediad-only]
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
SHA=""
MEDIAD_ONLY=0
for arg in "$@"; do
  case "$arg" in
    --mediad-only) MEDIAD_ONLY=1 ;;
    -h|--help) sed -n '2,12p' "${BASH_SOURCE[0]}"; exit 0 ;;
    --*) echo "error: unexpected flag: $arg" >&2; exit 2 ;;
    *) [ -z "$SHA" ] || { echo "error: unexpected arg: $arg" >&2; exit 2; }; SHA="$arg" ;;
  esac
done
[ -n "$SHA" ] || SHA="$(git -C "$REPO_ROOT" rev-parse --short=12 HEAD)"
[[ "$SHA" =~ ^[[:xdigit:]]{7,40}$ ]] || { echo "error: expected Git SHA" >&2; exit 2; }
DEST="/opt/robot/duck-dev/${SHA}"

is_aarch64() {
  [ -x "$BIN_DIR/$1" ] && readelf -h "$BIN_DIR/$1" 2>/dev/null | grep 'AArch64' >/dev/null
}

if [ "$MEDIAD_ONLY" -eq 1 ]; then
  FILES=(mediad)
  SWITCH_ARGS="--mediad-only"
else
  FILES=(robotd)
  SWITCH_ARGS=""
  for opt in robotctl mediad; do
    if is_aarch64 "$opt"; then FILES+=("$opt"); fi
  done
fi
is_aarch64 "${FILES[0]}" || {
  echo "error: no AArch64 ${FILES[0]} in $BIN_DIR; run tools/duck-dev/build-cross.sh first" >&2; exit 1;
}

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
echo "    Switch to fork : tools/duck-dev/use-fork.sh ${SHA} ${SWITCH_ARGS}"
echo "    Rollback stock : tools/duck-dev/use-stock.sh ${SWITCH_ARGS}"
