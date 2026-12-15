#!/usr/bin/env bash
# Cross-build aarch64 binaries for Radxa Zero 3 (Debian Trixie, glibc floor 2.31).
#
# Usage:
#   tools/duck-dev/build-cross.sh                  # builds robotd, robotctl, mediad
#   tools/duck-dev/build-cross.sh -p robotd        # custom cargo package args
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
FW_DIR="$(cd -- "$SCRIPT_DIR/../.." && pwd)"

export PATH="$HOME/.cargo/bin:$HOME/.local/bin:$PATH"
SYSROOT="${DUCK_SYSROOT:-$HOME/.cache/duck-aarch64-sysroot}"

for cmd in cargo cargo-zigbuild zig readelf pkg-config; do
  command -v "$cmd" >/dev/null 2>&1 || { echo "error: missing $cmd in PATH" >&2; exit 1; }
done

if [ ! -d "$SYSROOT/usr/lib/aarch64-linux-gnu/pkgconfig" ]; then
  echo "==> Bootstrapping aarch64 sysroot at $SYSROOT"
  DUCK_SYSROOT="$SYSROOT" sh "$FW_DIR/scripts/cross-sysroot.sh"
fi

export PKG_CONFIG_SYSROOT_DIR="$SYSROOT"
export PKG_CONFIG_LIBDIR="$SYSROOT/usr/lib/aarch64-linux-gnu/pkgconfig:$SYSROOT/usr/share/pkgconfig"
export PKG_CONFIG_ALLOW_CROSS=1
export RUSTFLAGS="${RUSTFLAGS:+$RUSTFLAGS }-L ${SYSROOT}/usr/lib/aarch64-linux-gnu"

if [ "$#" -eq 0 ]; then
  PKGS=(-p robotd -p robotctl -p mediad)
  CHECK_BINS=(robotd robotctl mediad)
else
  PKGS=("$@")
  CHECK_BINS=()
  prev=""
  for arg in "$@"; do
    if [ "$prev" = "-p" ] || [ "$prev" = "--package" ]; then
      CHECK_BINS+=("$arg")
    fi
    prev="$arg"
  done
fi

cd "$FW_DIR"
T0=$(date +%s)
cargo board --locked "${PKGS[@]}"
T1=$(date +%s)
echo "==> Cross-build finished in $((T1 - T0))s"

OUT_DIR="${CARGO_TARGET_DIR:-$FW_DIR/target}/aarch64-unknown-linux-gnu/release"
for b in "${CHECK_BINS[@]}"; do
  f="$OUT_DIR/$b"
  [ -x "$f" ] || continue
  max_glibc="$(readelf -V "$f" | grep -oE 'GLIBC_[0-9.]+' | sort -Vu | tail -n 1 || true)"
  sha="$(sha256sum "$f" | awk '{print $1}')"
  sz="$(stat -c %s "$f")"
  printf '  %-10s %10s bytes  max=%-11s  sha256=%s\n' "$b" "$sz" "${max_glibc:-none}" "$sha"
  if [ -n "$max_glibc" ]; then
    ver="${max_glibc#GLIBC_}"
    highest="$(printf '%s\n2.31\n' "$ver" | sort -V | tail -n 1)"
    if [ "$highest" != "2.31" ]; then
      echo "error: $b requires $max_glibc (> GLIBC_2.31)" >&2
      exit 1
    fi
  fi
done
