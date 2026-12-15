#!/usr/bin/env python3
import time
from common import accepted, require, run


def body(r):
    t0 = r.init('Hold upright in air. HOME starts, then stops about halfway through its first second; joints go free',
                wait_ready=False)
    while time.monotonic() - t0 < .48:
        s = r.sample()
    elapsed = time.monotonic() - t0
    r.note('mid-HOME before limp', tick=s.tick, elapsed_s=elapsed, flags=s.flags, ready=s.ready, torque_on=s.torque_on)
    require(.45 <= elapsed <= .60 and s.torque_on and not s.ready, 'not ~0.5 s into active HOME')
    result = accepted(r.client.set_mode('limp'))
    r.note('setMode limp', completion_s=time.monotonic()-t0, **result)
    require(result['mode'] == 'limp', 'limp not confirmed by synchronous RPC')
    r.check_limp(3.05)
    r.compliance()


if __name__ == '__main__':
    raise SystemExit(run('c_limp_mid_home', body))
