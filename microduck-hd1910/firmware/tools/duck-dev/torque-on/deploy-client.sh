#!/usr/bin/env bash
# Host-only assembly and file deployment. No daemon/service calls.
set -euo pipefail
trap 'echo "FAIL deploy-client (torque not requested)" >&2' ERR
trap 'echo "FAIL interrupted deployment (torque not requested)" >&2; exit 130' INT TERM
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
fw=$(cd -- "$here/../../.." && pwd)
export PATH="$HOME/.cargo/bin:$HOME/.local/bin:$PATH"
release=${1:-}
[[ $release =~ ^[0-9a-f]{12,40}$ ]] || {
  echo 'FAIL usage: deploy-client.sh <reviewed-fork-release-dir-sha> [--stage-only NEW_DIR]' >&2; exit 2;
}
bins=${DUCK_BIN_DIR:-${CARGO_TARGET_DIR:-$fw/target}/aarch64-unknown-linux-gnu/release}
if [[ $# == 3 && $2 == --stage-only ]]; then
  mkdir -- "$3"
  stage=$(realpath -- "$3")
  local_only=true
elif [[ $# == 1 ]]; then
  : "${DUCK_HOST:?set DUCK_HOST to the intended SSH destination}"
  stage=$(mktemp -d)
  trap 'rm -rf -- "$stage"' EXIT
  local_only=false
else
  echo 'FAIL unexpected deployment arguments' >&2; exit 2
fi
for name in robotd robotctl; do
  readelf -h "$bins/$name" | grep 'Machine:.*AArch64' >/dev/null
done
package="$fw/clients/python/duckctrl"
mkdir -p "$stage/duckctrl/"{examples,native}
cp -- "$package/"*.py "$stage/duckctrl/"
cp -- "$package/examples/"*.py "$stage/duckctrl/examples/"
cp -- "$package/native/"{seqlock.c,layout.h,build.sh} "$stage/duckctrl/native/"
"${ZIG:-zig}" cc -target aarch64-linux-gnu.2.30 -O2 -shared -fPIC -Wall -Wextra -Werror \
  "$package/native/seqlock.c" -o "$stage/duckctrl/native/libduck_seqlock_aarch64.so"
"${ZIG:-zig}" cc -target aarch64-linux-gnu.2.30 -O2 -shared -fPIC -Wall -Wextra -Werror \
  -I"$fw/duck-control/include" "$here/hold_p10_plugin.c" -o "$stage/hold_p10_plugin.so"
for file in RUNBOOK.md verify_bundle.py common.py motion.py pre.sh pre.py a_stock.py c_limp_mid_home.py \
            b_head.py e_plugin.sh e_plugin.py f_100hz.py d_legs.py post.sh post.py; do
  cp -- "$here/$file" "$stage/"
done
python3 - "$stage" "$release" "$bins" "$(git -C "$here" rev-parse HEAD)" <<'PY'
import hashlib
import json
from pathlib import Path
import sys
base, release, bindir, tests = sys.argv[1:]
base = Path(base)
def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()
manifest = dict(release=release, tests_git=tests, duckctrl_version='0.2.0',
                bins={n: sha(Path(bindir)/n) for n in ('robotd', 'robotctl')},
                files={str(p.relative_to(base)): sha(p) for p in sorted(base.rglob('*')) if p.is_file()})
(base / 'bundle.json').write_text(json.dumps(manifest, indent=2) + '\n')
PY
python3 "$stage/verify_bundle.py" --checksums-only
if "$local_only"; then
  echo "PASS staged ABI2 client (including AArch64 helper) + P10 plugin: $stage; no SSH"
  exit 0
fi
# Stage and verify before replacing. Refuse to alter a live test session.
ssh -o BatchMode=yes -o ConnectTimeout=8 "$DUCK_HOST" 'set -eu
  umask 077
  incoming=$(mktemp -d "$HOME/.torque-on.XXXXXX")
  trap '\''rm -rf -- "$incoming"'\'' EXIT
  tar -xf - -C "$incoming"
  python3 -B "$incoming/verify_bundle.py"
  target="$HOME/torque-on"
  if [ -e "$target" ]; then
    mkdir -p "$target/logs"
    exec 9>"$target/logs/.lock"
    flock -n 9 || { echo "FAIL active step lock" >&2; exit 1; }
    test ! -e "$target/logs/session.json" || { echo "FAIL open session; run post.sh first" >&2; exit 1; }
    mv "$target" "$target.previous.$(date -u +%Y%m%dT%H%M%S.%NZ)"
  fi
  mv "$incoming" "$target"
  echo "PASS deploy-client: $target (torque not requested)"
' < <(tar -C "$stage" -cf - .)
