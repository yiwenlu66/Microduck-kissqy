# Feetech wire-level emulator

Run **robotd's native Feetech backend** on a host, without root, pyserial, `--fake`,
`--sim`, or physical hardware. Python 3.11+; standard library only. The daemon
still performs its real UART framing, IMU discovery, calibration transforms,
startup torque-off readbacks, arm/gain verification and HOME interpolation.

## Run manually

From `microduck-hd1910/firmware`:

```sh
python3 tools/feetech-emu/feetech_emu.py serve \
  --link /tmp/duck-ttyS2 --control /tmp/feetech-emu.sock \
  --log /tmp/feetech-transactions.jsonl --byte-us 10
```

The first stdout line is JSON containing the actual PTY slave (`/dev/pts/N`),
symlink and control socket. Keep this process running. Baud configuration is
ignored by the PTY. A conflicting link/socket is an error, not overwritten.
SIGINT/SIGTERM removes only this process's link/socket. Logs are replaced on start.

In a second terminal:

```sh
export CARGO_TARGET_DIR="$(git rev-parse --show-toplevel)/../target-emu"
~/.cargo/bin/cargo build --locked -p robotd -p robotctl
# ORT_DYLIB_PATH must name a host-native libonnxruntime (>= 1.23).
MICRODUCK_ALLOW_PORT_OVERRIDE=1 "$CARGO_TARGET_DIR/debug/robotd" \
  --params /tmp/feetech-robotd.toml --port /tmp/duck-ttyS2 \
  --socket /tmp/feetech-robotd.sock
```

`MICRODUCK_ALLOW_PORT_OVERRIDE=1` explicitly bypasses **only** the production
`/dev/ttyS2` name restriction and logs an `EMULATED BUS` warning. Without it, a
non-HAT port is still rejected. This is not fake IO: serial traffic, model
contracts, calibration, gains, safety and all other checks remain enabled.

```sh
"$CARGO_TARGET_DIR/debug/robotctl" --robot-socket /tmp/feetech-robotd.sock robot init
"$CARGO_TARGET_DIR/debug/robotctl" --robot-socket /tmp/feetech-robotd.sock robot relax --yes
```

These commands address **the local emulator socket**, not a robot service.
`robotctl` acknowledges intent; register readbacks and the state stream show
when execution actually completes.

### Prepare the host params file

Use a read-only local copy of the robot's `robotd.toml`. Do not change the robot
configuration. `prepare_params.py` changes only calibration and policy paths:

```sh
python3 tools/feetech-emu/prepare_params.py robotd.original.toml /tmp/feetech-robotd.toml
```

It matches content-addressed model directory names against local ONNX SHA256s in
`policies/` and `packaging/models/`. It preserves every other config value,
including enabled policies, skill parameters, 50 Hz control and audio. The
calibration is this directory's exact round-3 candidate copy, `calibration.toml`.
The emulator and daemon must use the same file.

If model weights are stored outside the checkout, add `--model-root DIR`. For
non-content-addressed roller/studio bundles, copy the complete bundles read-only
to host storage and supply explicit mappings, for example:

```sh
python3 tools/feetech-emu/prepare_params.py robotd.original.toml /tmp/feetech-robotd.toml \
  --model-root /host/model-bundles \
  --path-map /opt/robot/release/roller=/host/roller \
  --path-map /var/lib/microduck-studio/models/actions=/host/studio-bundles
```

The command reports every path replacement and refuses missing models. **All
configured skill networks must be available**: one missing custom skill prevents
robotd from constructing its policy controller, even if walking itself is local.
Keep the ONNX's contract/manifest/sidecars beside it. `--no-policy` is an additional
diagnostic variant, not the default integration test.

## Repeatable integration test

With host-native binaries, prepared config and `ORT_DYLIB_PATH`:

```sh
python3 tools/feetech-emu/smoke_robotd.py \
  --robotd "$CARGO_TARGET_DIR/debug/robotd" \
  --robotctl "$CARGO_TARGET_DIR/debug/robotctl" \
  --params /tmp/feetech-robotd.toml --output /tmp/ft-smoke
```

`--output` must be a new directory with a short path (Unix socket length limit).
The script starts isolated emulator/daemon processes, then stops both. It checks:

- Healthy native startup, IMU readiness, and successful policy loading.
- State subscription reproduces distinct limp joint positions and settable tilt.
- No goals before arming; init writes all 15 P=5, D=0, limit=1000 and torque=1.
- Six-byte address-42 goals ramp from measured pose to model HOME in ~2 s.
- All 14 policy joints reach HOME within 0.003 rad. The separate mouth intent
  closes to -5 degrees after HOME, matching `duck-control/src/model.rs`.
- Relax writes torque=0, restores pre-arm P=32, and permits limp repositioning.
- Missing reply, checksum error, status error, latency, and a dropped servo reach
  the real daemon; healthy telemetry resumes with **zero consecutive bus errors**.

Artifacts: `summary.json`, decoded `transactions.jsonl`, `states.jsonl`,
`robotd.log`, `robotctl.log`, `emulator.log`. Faults intentionally cause dropped
samples/missed ticks. The test never treats `healthy=true` alone as recovery:
robotd can report healthy during a short bus-error streak.

Unit/PTY tests (no Rust or ORT needed):

```sh
(cd tools/feetech-emu && python3 -m unittest -v)
~/.cargo/bin/cargo test --locked -p robotd selftrained_profile::tests
```

## Change the emulated body / inject faults

One newline-terminated JSON command per Unix socket connection; responses are
JSON. `ctl` is a convenience client:

```sh
EMU=tools/feetech-emu/feetech_emu.py
python3 "$EMU" ctl '{"op":"status"}'
python3 "$EMU" ctl '{"op":"tilt","roll":-4,"pitch":7,"yaw":0}'
python3 "$EMU" ctl '{"op":"position","id":22,"rad":0.2}'
python3 "$EMU" ctl '{"op":"position","id":22,"raw":2008}'
python3 "$EMU" ctl '{"op":"drift","id":22,"raw_s":-10}'
python3 "$EMU" ctl '{"op":"drop","id":22}'
python3 "$EMU" ctl '{"op":"restore","id":22}'
python3 "$EMU" ctl '{"op":"fault","kind":"missing","id":22,"address":56}'
python3 "$EMU" ctl '{"op":"fault","kind":"checksum","id":24,"count":3}'
python3 "$EMU" ctl '{"op":"fault","kind":"latency_ms","id":200,"value":40}'
python3 "$EMU" ctl '{"op":"fault","kind":"status","id":23,"value":8}'
python3 "$EMU" ctl '{"op":"clear_faults"}'
```

`position` requires torque off; specify exactly one of `raw` encoder counts or
calibrated `rad`. `drift` is encoder counts/s when limp; default zero holds position.
Tilt is trunk-frame ZYX Euler angles in degrees, not raw chip-axis angles.

Fault selectors `id`, `opcode` and `address` are optional. `count` defaults to one
**matching reply**; `-1` persists until cleared. Omitting `id` can consume several
counts in one sync read. `drop` suppresses all traffic to/from that device until
`restore`; it does not reset its registers. A missing-reply fault still applies
an acknowledged write before suppressing its ACK, matching an ambiguous lost ACK.
`status` injects the status packet's error byte (not register 65). Add
`--control PATH` to `ctl` for isolated instances. `clear_faults` also restores
all dropped devices.

## Emulated contract and fidelity

- 15 HD1910 devices in calibration order: 20–24, 30–34, 10–14. Model **7946**,
  firmware **3.46**, little-endian. Each owns a 256-byte register file. EEPROM
  starts locked; mode=4, EEPROM P/D/I=32/0/0, RAM P/D/I=32/0/0,
  torque=0, torque limit=1000, voltage=8.0 V, temperature=29 °C.
- PING, unicast READ/WRITE, broadcast WRITE and SYNC_READ `0x82` /
  SYNC_WRITE `0x83`. Broadcast writes have no ACK; sync replies preserve requested
  order. Address 42's six-byte command preserves acceleration at 41. Registers
  21/33/41/48/50/40 and feedback 56..70 support startup/arm/relax readbacks.
  Invalid checksums never execute; invalid sync-write rows never partially apply.
- MD IMU id=200, model **0x4D44**, firmware **1.0**, legacy Feetech layout.
  Fast 56/15 = gyro int16 XYZ at 0.0175 dps/LSB, binary16 quaternion XYZ,
  120 Hz sequence byte, status=0, reserved=0. Identity and diagnostics at 124
  are readable; writes ACK without changing the IMU table.
- Sensor quaternion = trunk quaternion × calibration mount (positive-w
  representation). A deterministic +/-1 LSB gyro dither prevents the real
  frozen-core-byte detector from rejecting a stationary body. The counter alone
  would not suffice. Binary16 quantization introduces small attitude error.
- First-order tracking `dq/dt = k * P * (goal-q)` with `k=4 /s/P`, speed-clamped
  to `--max-speed` (2500 encoder counts/s), scaled by torque limit/1000.
  Exact exponential steps avoid overshoot after host scheduling pauses.
  Native velocity feedback is signed magnitude at **50 encoder counts/s/LSB**;
  load/current are simple tracking-error proxies, not physics.
- `--byte-us 10` schedules request plus response byte times at 1 Mbaud 8N1;
  `0` disables pacing. Host wakeups coalesce already-due bytes: this models
  throughput/transaction duration, **not microsecond-accurate UART edges**.
  `--latency-ms` adds fixed transaction latency; selected fault latency is added
  before that reply and subsequent replies in the transaction.
- Every request, decoded write row, reply, control operation and injected missing
  response is JSONL logged with transaction number and host monotonic timestamp.
  Reply logs contain actual transmitted checksum bytes, including corruption.
  Expect roughly hundreds of KB/s at 50 Hz; choose a bounded test duration.

Not a physical digital twin: no joint coupling, contact dynamics, battery sag,
thermal shutdown, motor inertia or transport bit-level collisions. Unsupported
instructions (including commissioning calibration/reboot), DXL2, Qinmo and
`full_q4_v1` are not emulated. Unimplemented registers read zero; the startup/arm
contract above is the supported surface. MuJoCo coupling can later replace the
servo/IMU dynamics without changing the wire transport.

Protocol source of truth: `duck-control/src/{feetech,hd1910,hd1910_test,trunk_imu}.rs`,
`robotd/src/feetech_commissioning.rs`, and microduck-replica's
`hardware/imu_to_dxl/{总线协议.md,firmware/README.md}`.
