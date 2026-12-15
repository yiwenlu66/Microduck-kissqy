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
