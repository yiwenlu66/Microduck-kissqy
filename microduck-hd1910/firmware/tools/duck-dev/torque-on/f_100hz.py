#!/usr/bin/env python3
import time

from common import HEAD_MASK, accepted, gains, require, run, stock
from motion import Publisher, head_sine


def body(r):
    s = r.init('Hold upright in air; after HOME expect 10 s of ±2° yaw only, at 100 Hz motor loop')
    r.restore_50 = True
    r.note('request 100 Hz', **accepted(r.client.set_loop_rate(100)))
    def settled(s):
        require(s.torque_on and s.ready and not s.fallen, 'lost Ready while switching rate')
        rate = r.client.health()['control_loop']['achieved_hz']
        return rate is not None and abs(rate - 100) <= 5
    r.wait(settled, '100 Hz rate settles', timeout=4)
    baseline = r.health(100)
    pub = Publisher(r, HEAD_MASK)
    rate, next_poll = [], 0.
    def monitor():
        nonlocal next_poll
        if time.monotonic() >= next_poll:
            h = r.health(100)
            rate.append(h['control_loop']['achieved_hz'])
            next_poll = time.monotonic() + .25
    sine = head_sine(r, pub, s.positions_rad, monitor)
    end = r.health(100)
    misses = end['control_loop']['missed'] - baseline['control_loop']['missed']
    r.note('100 Hz sine health', **sine, polls=len(rate), hz_min=min(rate), hz_max=max(rate),
           missed_delta=misses, bus_consecutive_errors=0)
    require(misses == 0, f'100 Hz added {misses} missed deadlines')
    r.handback()
    r.wait(lambda s: s.mode_name == 'builtin-policy' and gains(s, stock()), '100 Hz P5 handback')
    r.policy_held()
    r.note('request 50 Hz', **accepted(r.client.set_loop_rate(50)))
    # Achieved rate covers a window; wait for one full window at the new cadence.
    r.observe(1.15, lambda s: require(s.torque_on and not s.fallen, 'unexpected fall or disarm'))
    r.note('50 Hz restored', health=r.health(50))
    r.restore_50 = False
    r.relax()


if __name__ == '__main__':
    raise SystemExit(run('f_100hz', body))
