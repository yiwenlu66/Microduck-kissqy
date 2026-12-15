# duckctrl Python client

The Linux client uses a native seqlock helper for state snapshots and command
publication. Its memory-ordering fences match `robotd/src/shm.rs`; do not use
an older libatomic-only client on AArch64. There is no Python fallback: import
fails if the helper for the running architecture cannot be loaded.

## Build and use

With Zig 0.15.1 on `PATH`, from this directory run:

```sh
./duckctrl/native/build.sh
PYTHONPATH=. python3 -c 'import duckctrl'
```

The script creates `duckctrl/native/libduck_seqlock_x86_64.so` and
`libduck_seqlock_aarch64.so`, both targeting Linux glibc 2.30 or newer. They
are generated artifacts, not committed. At import, ctypes loads the file named
for `platform.machine()` beside `shm.py`; the relevant `.so` must accompany
the Python package when deploying or installing it. Run the build script
before building a wheel to include both binaries. The client is intended for
Linux x86_64 and AArch64, not other operating systems or architectures.
Import also checks the helper ABI and both payload sizes (ABI2: state936 / command248 bytes). Rebuild the helper after an ABI change; old helpers fail import rather than silently using a stale layout.

[Command stages and recorder2 format](../README.md#command-outcome-abi-v2) describe the 1008-byte state region and successful-send semantics. Python package version0.2.0 requires this ABI.

A command slot must have exactly one producer; do not write the same lease
concurrently from multiple threads or processes.

## Tests

```sh
PYTHONPATH=. python3 tests/test_seqlock.py
./tests/stress_seqlock.sh 100000
PYTHONPATH=. python3 tests/integration_tests.py --suite fake --robotd /path/to/robotd
```

The stress script requires `qemu-aarch64-static` and an AArch64 glibc sysroot;
`AARCH64_SYSROOT` overrides its default `~/.cache/duck-aarch64-sysroot`.
It runs the actual shared libraries with three reader processes per writer and
checks every accepted state-sized and command-sized payload against a complete
counter-derived pattern, including during contention. The Python tests also
exercise `StateReader` and `CmdWriter` across processes. QEMU user-mode checks
ARM ABI and functionality, **not** actual AArch64 hardware memory ordering.
