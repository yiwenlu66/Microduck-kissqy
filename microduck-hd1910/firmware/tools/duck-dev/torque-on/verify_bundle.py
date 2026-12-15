#!/usr/bin/env python3
"""Read-only import and manifest checks; never opens robotd's socket."""
import hashlib
import json
from pathlib import Path
import platform
from sys import argv


def main():
    base = Path(__file__).resolve().parent
    manifest = json.loads((base / 'bundle.json').read_text())
    for name, digest in manifest['files'].items():
        if hashlib.sha256((base / name).read_bytes()).hexdigest() != digest:
            raise ValueError(f'deployment checksum mismatch: {name}')
    if len(argv) == 1:
        if platform.machine() != 'aarch64':
            raise ValueError(f'expected aarch64, found {platform.machine()}')
        from duckctrl import SHM_ABI_VERSION, STATE_REGION_SIZE, CMD_REGION_SIZE
        from duckctrl.shm import _SEQLOCK
        info = (_SEQLOCK.duck_shm_abi_version(), _SEQLOCK.duck_state_payload_size(),
                _SEQLOCK.duck_cmd_payload_size())
        if (SHM_ABI_VERSION, STATE_REGION_SIZE, CMD_REGION_SIZE, info) != (2, 1008, 320, (2, 936, 248)):
            raise ValueError(f'wrong package/helper ABI: {info}')
        print(f'PASS deploy import: aarch64 SHM 2/1008/320, native {info}, release {manifest["release"]}')
    elif argv[1:] == ['--checksums-only']:
        print(f'PASS staged checksums ({len(manifest["files"])} files)')
    else:
        raise ValueError('use verify_bundle.py [--checksums-only]')


if __name__ == '__main__':
    try:
        main()
    except Exception as e:
        raise SystemExit(f'FAIL deploy verification: {e}') from e
