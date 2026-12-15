# duckframes (experimental)

This is a shared GREY image ring fed by mediad's existing UYVY appsink. It is disabled by default. Protocol v2 supplies `capture_ns` on CLOCK_MONOTONIC with `timestamp_flags`: `TIMESTAMP_DRIVER=1` means the camera source reported accepting its driver timestamp and the reconstructed PTS passed the age check; `TIMESTAMP_INVALID=4` or `TIMESTAMP_UNKNOWN=0` means the time is zero and unusable. `TIMESTAMP_ESTIMATED=2` is reserved. The time is reconstructed from PTS and may differ slightly from the literal V4L2 timestamp. Exposure start/end and AE settings remain unknown (zero), so capture time is not an exposure midpoint. The real camera has sustained 960x540 at 15 fps with driver provenance and stock robotd at 50 Hz, but the initial implementation cost 18.63% of one core. WebRTC/detector coexistence is not yet measured.

The producer rate-gates before mapping camera DMA-BUF memory, precomputes nearest-neighbour row/column indices on configuration, and extracts luma directly into byte-atomic ring slots. It allocates no full-frame scratch buffer and reads only selected rows. The leaky queue holds buffer references, not pixel copies; full-resolution copying remains demand-driven for snapshots/AE/detection. Protocol v2 and reader ordering are unchanged. Fixed chunk loops avoid per-pixel index lookups at 960x540 (three Y bytes per four input pixels) and 640x360 (one per UYVY pair). For the cheaper exact 2:1 sample of the 1280x720 source, request 640x360; no camera mode change is needed. Other dimensions use the same precomputed nearest-neighbour lookup. The 3:4 path gathers its three luma bytes from one unaligned-safe 64-bit **source** load; shared-memory destination stores remain byte atomics.

Start mediad with `--frame-ring-path /run/mediad/frames.shm` (the service-writable tmpfs runtime directory). On `/run/mediad/media.sock`, send one JSON line:

```json
{"jsonrpc":"2.0","id":1,"method":"media.ring.configure","params":{"enabled":true,"width":960,"height":540,"fps":15,"control_core":0}}
```

Set `control_core` to the *actual* control core to exclude it from the raw-appsink thread, or omit it when not known. The raw thread is niced to 10 on first frame; priority/affinity failures are logged. This affects the existing snapshot/exposure/detector appsink thread too, and nice/affinity changes persist for that thread after disabling. The ring is one global configuration, not per-client subscriptions; changing it requires an explicit disable, which affects every reader. It holds a camera-demand lease until disabled, including if the configuring client disconnects. Disable with:

```json
{"jsonrpc":"2.0","id":2,"method":"media.ring.configure","params":{"enabled":false}}
```

Run the example with `PYTHONPATH=clients/python python -m duckframes.example /run/mediad/frames.shm`. `Reader.latest()` returns a dict containing immutable `data` bytes, width, height, stride, fourcc, sequence and metadata, or `None` if all slots were unstable/empty. Rows may be consumed with NumPy as `numpy.frombuffer(frame["data"], dtype=numpy.uint8).reshape(frame["height"], frame["stride"])`. Each returned image is a copy. Python uses `libatomic.so.1` and Linux expedited membarrier for the required cross-process ordering, and currently supports x86_64 and aarch64 only; it fails explicitly if those facilities are unavailable.

Ring v2 readers reject v1 files and vice versa. Driver provenance requires per-buffer positive evidence from GStreamer 1.26 v4l2src DEBUG diagnostics; if its format or timing changes, frames fail closed as INVALID. This diagnostic logging contributes to CPU use. Reopen readers after ring reconfiguration or mediad restart; their old mappings are intentionally not truncated and will remain stale. No notification or automatic reconnect is implemented. A rate lower than requested can result from the input rate or dropped frames. The Rust reader/writer lives in `duck-frame-ring`.

Host test: `cargo build -p duck-frame-ring --example fake` followed by `PYTHONPATH=clients/python DUCK_FRAME_FAKE="$CARGO_TARGET_DIR/debug/examples/fake" python -m unittest duckframes.test_ring -v`.
