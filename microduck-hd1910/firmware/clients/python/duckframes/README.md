# duckframes (experimental)

This is a shared GREY image ring fed by mediad's existing UYVY appsink. It is disabled by default. Protocol v2 supplies `capture_ns` on CLOCK_MONOTONIC with `timestamp_flags`: `TIMESTAMP_DRIVER=1` means the camera source reported accepting its driver timestamp and the reconstructed PTS passed the age check; `TIMESTAMP_INVALID=4` or `TIMESTAMP_UNKNOWN=0` means the time is zero and unusable. `TIMESTAMP_ESTIMATED=2` is reserved. The time is reconstructed from PTS and may differ slightly from the literal V4L2 timestamp. Exposure start/end and AE settings remain unknown (zero), so capture time is not an exposure midpoint. The real camera has sustained 960x540 at 15 fps with driver provenance and stock robotd at 50 Hz, but the initial implementation cost 18.63% of one core. WebRTC/detector coexistence is not yet measured.

The producer rate-gates before mapping camera DMA-BUF memory, precomputes nearest-neighbour row/column indices on configuration, and extracts luma directly into byte-atomic ring slots. It allocates no full-frame scratch buffer and reads only selected rows. The leaky queue holds buffer references, not pixel copies; full-resolution copying remains demand-driven for snapshots/AE/detection. Protocol v2 and reader ordering are unchanged. Fixed chunk loops avoid per-pixel index lookups at 960x540 (three Y bytes per four input pixels) and 640x360 (one per UYVY pair). For an exact 2:1 sample with 56% fewer output bytes, request 640x360; no camera mode change is needed. Other dimensions use the same precomputed nearest-neighbour lookup. The 3:4 path gathers its three luma bytes from one unaligned-safe 64-bit **source** load; shared-memory destination stores remain byte atomics.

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

## Real-duck CPU verification (2026-12-15)

RK3566, GStreamer 1.26.2; mediad's unchanged 1280x720 UYVY/30 fps tee, software AE enabled, three GREY ring slots at 960x540/15 fps. Tested source `230ff8815ca8`, host cross-build GLIBC_2.30, mediad SHA256 `8d2415489eaeb01ce97429d5b0cdcd78286636cb6cf3f03fae9d56682bee0b45`. Only mediad was switched; stock robotd stayed running.

Each window is 62 seconds, with `/proc` CPU tick deltas and per-thread `top`, the same Python reader polling headers at 1 ms, and an optional 50 Hz state subscriber. CPU is percent of **one** core.

| Workload | Before mediad / raw queue CPU % | Optimized mediad / raw queue CPU % | Optimized fps | Age median / p99 / max (ms) |
|---|---:|---:|---:|---:|
| Ring only | 18.63 / 15.49 | **7.77 / 4.37** | 15.009 | 25.40 / 37.20 / 90.21 |
| Ring + 50 Hz state | 19.26 / 15.99 | **8.71 / 5.00** | 15.000 | 25.94 / 37.44 / 51.40 |
| Ring only, 640x360 | — | 7.55 / 4.10 | 15.001 | 24.35 / 32.05 / 53.90 |

The <10% budget is met in both windows; ~5% is not met at 960x540. All 1,861 960x540 frames had validated DRIVER provenance, nonzero increasing timestamps, correct shape, zero sequence gaps and no detected torn reads. The state window delivered 3,101 limp notifications. Initial reads of an already-published frame caused both max-age outliers; excluding those first reads, maxima were 40.43/44.52 ms. Median age before optimization was ~31.5 ms. The optional 640x360 run also delivered 931 valid DRIVER frames with no gaps or detected payload changes, but it saved only ~0.23 percentage point of total CPU. Smaller ring output alone did not reach ~5%: the full-size source, DMA-BUF mapping/coherency and AE raw-frame requests remain. Their individual residual costs were not timed in the final build.

Baseline thread-CPU instrumentation localized 7.51 ms/output frame to extraction/allocation, 1.16 ms to publication, and 0.46 ms/input map to a single DMA-BUF memory. Extraction already decimated; mapping did not. Moving the rate gate, removing per-pixel division, fusing generation/publication and word-gathering source pixels addressed those costs. The production binary has no timing instrumentation. Source/encoder/AE/other-queue CPU was 1.50/1.39/0.29/0.23% ring-only and 1.60/1.53/0.32/0.26% with state; other sampled mediad threads were idle.

The ring was disabled (capture status asleep) between final 960x540 runs and enabled after cooling to <=79 C, followed by three seconds of warmup. The optional 640x360 run began enable at 80.6 C after cooldown plateaued. Thermals still reached ~85 C: 5/32 ring-only and 18/32 state samples had frequency caps below 1.8 GHz. An intermediate scalar-LUT build rose from 9.48% to 12.24% under heavier throttling; do not attribute that increase to the subscriber alone. These results describe 62-second windows, not thermal equilibrium. “Asleep” did not always mean an unowned camera node: `fuser` still saw the fork holding `/dev/video0` before the optional run; the stock restart released it. The final ring-only window had one robotd deadline miss, the state window none; additional misses occurred outside measured windows, including ring-disabled intervals. A post-rollback stock-mediad + state window also had two misses (23 -> 25) with all 3,101 states limp and healthy bus/IMU at boundaries. These observations do not establish zero added misses. WebRTC, detector and snapshot coexistence were not remeasured in this optimization pass.

From `firmware/`, cross-build with `tools/duck-dev/build-cross.sh -p mediad`, deploy with `tools/duck-dev/deploy.sh --mediad-only`, then switch with `tools/duck-dev/use-fork.sh --mediad-only --frame-ring-path /run/mediad/frames.shm`. Wait for the media socket before configuring. Disable the ring and roll back with **`tools/duck-dev/use-stock.sh --mediad-only`**; omitting that flag also restarts robotd.
