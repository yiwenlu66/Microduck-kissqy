#!/usr/bin/env python3
import time
from duckctrl import STATE_FLAG_READY, STATE_FLAG_TORQUE_ON
from common import TORQUE_UNKNOWN, accepted, require, run


def body(r):
    t0 = r.init('Hold upright in air. HOME starts, then stops about halfway through its first second; joints go free',
                wait_ready=False)
    while time.monotonic() - t0 < .48:
        s = r.sample()
    elapsed = time.monotonic() - t0
    require(.45 <= elapsed <= .60 and s.torque_on and not s.ready, 'not ~0.5 s into active HOME')
    result = accepted(r.client.set_mode('limp'))
    completed = time.monotonic() - t0
    r.note('mid-HOME before limp', tick=s.tick, elapsed_s=elapsed, flags=s.flags, ready=s.ready, torque_on=s.torque_on)
    r.note('setMode limp', completion_s=completed, **result)
    require(result['mode'] == 'limp', 'limp not confirmed by synchronous RPC')
    r.check_limp(3.05)
    r.compliance()


def records(r, rows):
    window = next(a for a in r.audit['checks'] if a['check'] == 'confirmed limp' and a['seconds'] >= 3)
    rows = [x for x in rows if window['first_tick'] <= x.tick <= window['last_tick']]
    require(len(rows) >= 2 and rows[0].tick == window['first_tick'] and rows[-1].tick == window['last_tick']
            and all(a.tick + 1 == b.tick for a, b in zip(rows, rows[1:])), 'missing mid-HOME recorder ticks')
    duration = (rows[-1].t_read_ns - rows[0].t_read_ns) / 1e9
    bad_flags = TORQUE_UNKNOWN | STATE_FLAG_TORQUE_ON | STATE_FLAG_READY
    require(duration >= 3 and all(x.mode == 0 and not x.flags & bad_flags and not x.owned_mask for x in rows),
            f'mid-HOME limp recorder failed: {duration:.3f} s, did torque re-arm?')
    r.note('contiguous recorder no-rearm', rows=len(rows), seconds=duration)


if __name__ == '__main__':
    raise SystemExit(run('c_limp_mid_home', body, records=records))
