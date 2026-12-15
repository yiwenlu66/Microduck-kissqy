#!/bin/sh
set -eu
cd "$(dirname "$0")"
: "${ZIG:=zig}"
for arch in x86_64 aarch64; do
    "$ZIG" cc -target "${arch}-linux-gnu.2.30" -O2 -shared -fPIC \
        -Wall -Wextra -Werror seqlock.c -o "libduck_seqlock_${arch}.so"
done
