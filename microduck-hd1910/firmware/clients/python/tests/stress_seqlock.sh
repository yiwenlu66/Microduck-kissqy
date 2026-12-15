#!/bin/sh
# Native and qemu-user executions; qemu does not establish ARM hardware ordering.
set -eu
cd "$(dirname "$0")"
: "${ZIG:=zig}"
: "${QEMU_AARCH64:=qemu-aarch64-static}"
: "${AARCH64_SYSROOT:=$HOME/.cache/duck-aarch64-sysroot}"
tmp=$(mktemp -d)
trap '/bin/rm -rf "$tmp"' EXIT
../duckctrl/native/build.sh
for arch in x86_64 aarch64; do
    cp "../duckctrl/native/libduck_seqlock_${arch}.so" "$tmp/libduck_seqlock_${arch}.so"
    "$ZIG" cc -target "${arch}-linux-gnu.2.30" -O2 -Wall -Wextra -Werror \
        stress_seqlock.c -L"$tmp" -l"duck_seqlock_${arch}" -Wl,-rpath,'$ORIGIN' -o "$tmp/stress-$arch"
done
"$tmp/stress-x86_64" "${1:-100000}"
"$QEMU_AARCH64" -L "$AARCH64_SYSROOT" "$tmp/stress-aarch64" "${1:-100000}"
