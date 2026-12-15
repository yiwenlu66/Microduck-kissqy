# Custom controllers

`controller.setMode` and Python `Client.set_mode` accept `max_rate_rad_s`, a
physical target velocity in radians/second (maximum/default 12.5). The former
`max_step_rad` parameter is removed and rejected, not reinterpreted. Both the
controller manager and Safety multiply this rate by measured motor-loop elapsed
time, clamped to 1–50 ms. Custom-to-builtin handback uses the same elapsed time
with `[safety] handback_rate_rad_s` (default 0.5).

Only 50, 100, 150 and 200 Hz motor rates are accepted, at startup and through
`controller.setLoopRate`. The full-read Feetech backend accepts only 50 or 100 Hz.
Fake and simulation backends accept all four. The built-in policy and its
command/head/body EMAs stay on a monotonic 50 Hz wall-clock schedule; intermediate
motor ticks retain the previous policy output. Overruns skip obsolete deadlines,
not inference by tick count; missed observations are not replayed in a burst.

Relax restores the final pre-arm P / D=0 / torque-limit=1000 tuple directly after
confirmed torque-off. A lost gain readback retains the entire saved restoration
until confirmation; retries cannot reintroduce the model P in between restores.

## Command outcome ABI (v2)

Install the updated Python client together with robotd: SHM ABI2 uses a 1008-byte
state region and 320-byte command region (`DUCKST02` / `DUCKCM02`). State is now
published **after** the tick's command attempt, so a snapshot's tick and outcome
refer to the same completed tick. After a mode RPC, wait for a state tick newer
than the snapshot taken before that RPC.

State snapshots and `duckctrl.recorder.read_records(path)` expose:

- `requested_targets_rad`: controller request, before manager/Safety bounds.
- `bounded_targets_rad`: after manager/Safety slew, finite/range and feedback-hold
  handling, before backend conversion.
- `transmitted_targets_rad`: last successfully sent goals, including backend
  calibration clamps, feedback holds and encoder quantization.
- `applied_tick` / `t_apply_ns`: tick and monotonic time of that successful send;
  neither advances on blocked/failed attempts. Before the first send they are 0.
- `command_flags`: bit0 transmitted this tick; bit1 attempt failed (including
  gain confirmation); bit2 blocked/no attempt; bit3 transmitted history valid;
  bit4 request bounded; bit5 backend adjusted (clamp/hold/rounding).

A transmitted Feetech broadcast has no goal-register acknowledgement. There is
no claimed confirmed-target array and no extra per-tick readback transaction.
`confirmed_kp/kd/torque_limit` remain separately readback-confirmed gains. Failed
transport can be partial: the retained last-successful goals are history, not a
claim that every servo still holds them. Failed or blocked ticks still emit a
record, with no bit0 and with the retained last-successful timestamp/targets.

Recorder format is `DUCKRC02`, version2, 32-byte header and 928-byte records.
The strict parser rejects old versions, wrong sizes and partial trailing records.
