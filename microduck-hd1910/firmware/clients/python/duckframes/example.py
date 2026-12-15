"""python -m duckframes.example /dev/shm/duckframes.ring"""
import sys
import time
from . import Reader

with Reader(sys.argv[1]) as reader:
    previous = 0
    count = 0
    since = time.monotonic()
    while True:
        frame = reader.latest()
        if frame and frame["sequence"] > previous:
            previous = frame["sequence"]
            count += 1
            elapsed = time.monotonic() - since
            if elapsed >= 1:
                stamp = frame["capture_ns"]
                latency = f"{(time.monotonic_ns() - stamp) / 1e6:.1f} ms" if stamp else "unknown (source timestamp unavailable)"
                print(f"{count / elapsed:.1f} fps, sequence={previous}, latency={latency}", flush=True)
                count, since = 0, time.monotonic()
        time.sleep(0.005)
