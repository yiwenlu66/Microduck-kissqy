# First torque-on: HD-1910 controller fork

**Do not run on hardware until the controller-safety follow-up for REVIEW2 is
reviewed and the exact daemon and clients pass both emulator rehearsals.**
`338c2b3` alone is not the release to arm: in addition to REVIEW2 R1–R6, its
ABI2 state and recorder report zero gains when the custom cache is empty,
including stock HOME and ordinary builtin handback. Zero means unavailable,
not P5. The scripts deliberately fail rather than substitute requested gains.

## Before anyone types `y`

- One driver at the SSH terminal; one person physically supports the duck.
  Agree on **STOP** and identify a reachable physical servo-power disconnect
  before starting. Keep cables slack and fingers, tools and supports clear of
  moving links. Hold the trunk upright and feet clear for **a, c, b, e, f**. Only
  **d** uses the table. Do not try walking, recovery skills, or free standing.
- Charge the pack. Preflight requires motor-bus voltage **7.6–8.5 V**, live
  feedback, ready IMU, healthy bus and 50 Hz (±5%). Verify the tested config is
  the calibrated HD-1910 motion profile with the standard walk contract HOME,
  P5/D0/1000 and `handback_rate_rad_s = 0.5`. Do not change calibration.
- Power off all paired gamepads; close Studio/webpad and other clients that
  send commands. `pre.sh` stops `padd.service` and records its previous active
  state; leave it stopped until `post.sh`. **Never send `robot.enable`, Start or
  LB** during this run. External control is **latest-wins only**.
- `y` means the holder has confirmed the **specific prompt**, not the whole
  session. Do not queue stdin, pipe `yes`, use `--auto-confirm` or run these
  commands as a batch on hardware. Continue supporting until both telemetry and
  the holder confirm the joints are free. If a step fails, do not advance.

## Deploy from the build host (torque off)

Use the reviewed **daemon worktree**, not the test-only branch, to build and
install beside stock. Point `DUCK_HOST` at the intended SSH host explicitly.

```sh
# In the reviewed daemon worktree, under microduck-hd1910/firmware:
export DUCK_HOST=<operator-verified-ssh-target>
export CARGO_TARGET_DIR=<absolute-cross-build-target>
export DUCK_BIN_DIR="$CARGO_TARGET_DIR/aarch64-unknown-linux-gnu/release"
release=$(git rev-parse --short=12 HEAD)
tools/duck-dev/build-cross.sh -p robotd -p robotctl
tools/duck-dev/deploy.sh "$release"
tools/duck-dev/use-fork.sh "$release"    # robotd only, leave mediad alone
# Optional once-over using the existing read-only tool; pre.sh repeats its gates locally:
tools/duck-dev/smoke-robot.sh "/opt/robot/duck-dev/$release/robotd"
# In test/torque-on's firmware directory, with the same env variables and release:
tools/duck-dev/torque-on/deploy-client.sh "$release"
```

`deploy-client.sh` cross-builds the AArch64 helper and P10 plugin using
`zig cc -target aarch64-linux-gnu.2.30 -O2 -shared -fPIC`; no compile on the duck.
It transfers a verified bundle to `~/torque-on/`. The remote import must report
ABI2 state/cmd regions `1008/320` and native payloads `936/248`. It refuses to
replace an open session and keeps prior logs in timestamped backup folders.
It neither switches robotd nor sends any RPC. `DUCK_BIN_DIR` must point to the
**same** binaries used in `deploy.sh`; preflight verifies the live daemon
PID/executable, robotd + robotctl SHA256s, client files and layout.

In one interactive SSH session (`ssh -t`, or SSH in a dedicated tmux pane):

```sh
cd ~/torque-on
sudo -v       # pre/post and executable identity checks use noninteractive sudo
./pre.sh
```

Refresh `sudo -v` between steps if the ticket expires; never pause an armed
step for sudo. Do not use a second controller or a concurrent test. Each step
writes `logs/<UTC-time>-<step>/result.json` and `recorder.bin` (`DUCKRC02`), then
prints `PASS` or `FAIL`. An aborted recorder startup may leave no valid binary;
any partial writer evidence is identified in the JSON. In-flight recordings
use `/run/torque-on-<uid>/` and are copied after recorder stop. `/run` and any
unflushed data may be lost on a power cut; **never wait for logs before cutting
power**. The scripts enforce order and pin the session to one daemon instance.

## Execute one step at a time

| Order | Command (on the duck) | Holder action and expected evidence |
|---|---|---|
| 1 | `./pre.sh` | Keep gamepads off; verify free joints on request. No init. Active reviewed fork, battery/IMU/bus healthy, 50 Hz, `safety.limp=true`, not Ready, no torque or leases. This is the local torque-off equivalent of `smoke-robot.sh`. |
| 2 | `./a_stock.py` | Support upright; expect roughly 2 s HOME sweep, then quiet hold, no balance policy. Ready, 15 measured joints within 5° of audited HOME (mouth closes to −5°), confirmed P5/D0/1000. `robot.relax`; confirm free joints. |
| 3 | `./c_limp_mid_home.py` | Support upright. Sweep stops when `setMode limp` is issued ~0.5 s after `robot.init`; immediate confirmed torque off, no Ready and no re-arm over ≥3 s. Confirm free joints. |
| 4 | `./b_head.py` | Support upright. After HOME, only yaw (joint 7, ID 32, mask `0x80`) moves: ±2° at 0.5 Hz for 10 s, P6, other 14 P5. Script SIGKILLs its own publishing child near +2°; hold at the kill-time angle (≤0.012 rad drift), external mode, P6 and torque remain, lease clears within 1.55 s. New lease moves yaw to +8°; it should then soften to P5 and ramp back to HOME (~0.3 s at ≤0.5 rad/s). For the separately prompted fall phase, **hold the trunk continuously**. At `TILT NOW`, tilt it smoothly beyond 60° (never drop); hold until `UPRIGHT NOW`. Yaw holds +8°, P6→P5, mode Hold (static `0x7fff` authority), and the old external token is invalid. Upright on cue; no resumed motion. `robot.relax` runs while recording; confirm compliance. |
| 5 | `./e_plugin.sh` | Support upright. The single reviewed native plugin captures measured pose and holds all 15 joints at P10/D0/1000, with static `0x7fff` authority and no external lease. Expect a stiffness change, not movement. `builtin-policy` returns all to P5 before relax; confirm free joints. |
| 6 | `./f_100hz.py` | Support upright. Only yaw moves as in **b** for 10 s. Achieved 95–105 Hz, consecutive errors 0 throughout polling; record the missed-deadline delta. Confirm P5 handback and restored 50 Hz before relax. Do not leave the motor loop at 100 Hz. |
| 7 | `./d_legs.py` | **Last**: upright on table; lightly support trunk through HOME, settle at P5, then hover-spot. Policy intent must be disabled. Only 10 legs (mask `0x7c1f`, indices 0–4 and 10–14) lease the captured measured pose, at P8→P16→P24→P32 with D0/1000. Require `<0.02 rad` measured error before each increase and throughout the hold, including 5 s at P32. Script reports each stage's peak absolute leg current in raw counts (and mA only if calibrated); operator watches for rising load, buzz, heat, sag or a tip and stops rather than muscling the stance. **Before handback, confirm you are spotting the trunk**: P32→P5 drops stiffness 6.4× in one tick while goals ramp to HOME, which can tip the duck. Fully support its weight before relax; confirm free joints. |
| 8 | `./post.sh` | Keep trunk supported and controllers off. Confirm relaxed and 50 Hz; restore `padd.service` to its previous active/inactive state. `post.sh` also closes a failed session. It does not switch the daemon. |

On the **build host**, after gathering evidence and confirming free joints:

```sh
tools/duck-dev/use-stock.sh
tools/duck-dev/smoke-robot.sh /opt/robot/feetech-ft5-r5/robotd
```

## Abort / handoff to stock

Say **STOP**, hold the trunk and use **physical power cut immediately** if
anything moves unexpectedly, any joint stays stiff, or torque is uncertain.
Do not wait for a connection, a script, or release of a lease. If the link is
available, press Ctrl-C once; the script attempts `controller.setMode limp`
then `robot.relax` and stops its recorder. If needed, issue separately:

```sh
robotctl robot relax --yes
# Prefer /opt/robot/duck-dev/<release>/robotctl if PATH points to an old client.
```

An accepted relax means the request was queued. **Require verified SHM limp
(no torque/unknown/Ready), `robot.state.safety.limp=true`, and physical joint
compliance** before releasing the trunk. Neither `robot.stop`, closing SSH,
killing a controller, nor killing/restarting robotd is a power cut. If the
process is unreachable or you cut power, leave pads off and do not re-arm;
restore power only with the holder ready, recheck limp, and finish teardown and
rollback rather than resuming the failed step. If `post.sh` cannot operate,
read `logs/session.json` for the saved padd state and restore it manually only
when the duck is verified limp and all controllers are off.

## Host-only rehearsal

From firmware, build native `robotd`/`robotctl` (`cargo build --locked -p robotd
-p robotctl`), then:

```sh
export PYTHONPATH="$PWD/clients/python"
cc -shared -fPIC -O2 clients/python/duckctrl/native/seqlock.c \
  -o "clients/python/duckctrl/native/libduck_seqlock_$(uname -m).so"
T=$(mktemp -d /tmp/torque-on.XXXXXX)
cc -shared -fPIC -O2 -I duck-control/include \
  tools/duck-dev/torque-on/hold_p10_plugin.c -o "$T/hold_p10.so"
# In a second terminal: DUCK_FAKE_SOCKET="$T/robotd.sock" tools/duck-dev/emu-fake.sh
# Or follow tools/feetech-emu/README.md with --link "$T/tty",
# --control "$T/ctl.sock" and robotd --port "$T/tty" --socket "$T/robotd.sock".
args=(--auto-confirm --socket "$T/robotd.sock")
# For wire emulator only: args+=(--emu-control "$T/ctl.sock")
cd tools/duck-dev/torque-on
for step in pre.sh a_stock.py c_limp_mid_home.py b_head.py e_plugin.sh f_100hz.py d_legs.py post.sh; do
  if [[ $step == e_plugin.sh ]]; then
    ./"$step" "${args[@]}" --plugin "$T/hold_p10.so" || break
  else
    ./"$step" "${args[@]}" || break
  fi
done
```

Run with a fresh private directory and wait for healthy IMU, rate and voltage.
FakeIo cannot inject a runtime tilt; **b** reports this sub-step skipped, and
the wire emulator exercises it at 90° and back to 0°. FakeIo doesn't publish
native current data or a hardware torque verdict on the legacy `robot.state`
stream; the fake run checks limp in ABI2 SHM/recorder. The wire run requires
both streams. Neither emulator tests human support, mechanism loads,
current limits or stiffness. `--auto-confirm` checks local socket-peer identity
and requires `--fake` or a matched Feetech emulator PTY; it refuses `/run` and
will never auto-confirm hardware. Host deployment rehearsal:
`deploy-client.sh "$release" --stage-only NEW_DIR` (no SSH).

## Telemetry contract

`confirmed_kp/kd/torque_limit` must describe **backend-confirmed** gain tuples
for stock as well as custom mode, in both ABI2 state and recorder. A missing
readback is unknown, not an assumed gain. The recorder's transmitted goals are
successful transport writes, **not** Feetech per-servo acknowledgements. The
head handback check uses contiguous recorder ticks and `t_read_ns` deltas (the
motor loop captures timestamps just after tick start). It checks P5 on the
first moving transmission and thereafter; sub-0.00005 rad timestamp allowance
accounts for the read timestamp following tick start. The source of positional
tracking evidence is measured feedback, not echoed setpoints.

`duckctrl` 0.2.0 has no public `robot.busStatus`/state subscription API and at
338c2b3 lacked a named torque-unknown flag. This harness uses a small local RPC
adapter for those read-only calls and checks ABI2 bit 7 explicitly. A public
read-only accessor/subscriber and a named flag would remove those adapters;
no client API change is required to run this harness.
