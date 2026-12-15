#!/usr/bin/env python3
import math
import time

from common import (JOINT_NAMES, LEGS, LEG_MASK, call, gains, kp_summary, mixed, require,
                    run, stock, transmitted)
from motion import Publisher


def body(r):
    r.init('Last step: place upright on table with trunk lightly supported. Expect HOME then quiet P5; stay ready to catch')
    r.prompt('Let the weight settle at P5 while spotting the trunk; confirm quiet, stable, unobstructed stance',
             timeout=20, pump=lambda s: require(s.torque_on and s.ready and not s.fallen, 'not stable at P5'))
    r.policy_held()
    initial = r.sample()
    require(gains(initial, stock()), 'legs not settled at confirmed stock P5/D0/1000')
    pose = initial.positions_rad
    pub = Publisher(r, LEG_MASK)
    max_error = 0.
    def pump(s, p):
        nonlocal max_error
        error = max(abs(pose[i]-s.positions_rad[i]) for i in LEGS)
        max_error = max(max_error, error)
        require(error < .02, f'leg error {error:.5f} at tick {s.tick} (> .02 rad), refusing stiffness')
        pub.write(s, pose, p)
    for p in (8, 16, 24, 32):
        max_error = 0.
        def applied(s):
            pump(s, p)
            return transmitted(s) and gains(s, mixed(LEG_MASK, p)) and all(
                abs(s.transmitted_targets_rad[i] - pose[i]) <= .002 for i in LEGS)
        s = r.wait(applied, f'leg P{p} confirmed')
        peak_raw = None
        peak_ma = None
        def hold_check(s):
            nonlocal peak_raw, peak_ma
            pump(s, p)
            require(gains(s, mixed(LEG_MASK, p)) and transmitted(s), f'P{p} hold failed at {s.tick}')
            current = [abs(s.currents_ma[i]) for i in LEGS if math.isfinite(s.currents_ma[i])]
            if current:
                peak_ma = max([peak_ma or 0., *current])
        end = time.monotonic() + (5 if p == 32 else .6)
        next_poll = 0.
        while time.monotonic() < end:
            hold_check(r.sample())
            if r.target != 'fake' and time.monotonic() >= next_poll:
                bus = call(r.client, 'robot.busStatus')
                names = {JOINT_NAMES[i] for i in LEGS}
                currents = {j['name']: abs(j['current_raw']) for j in bus['native']['joints']
                            if j['name'] in names and j['feedback_fresh']}
                require(len(currents) == 10, 'missing fresh raw leg current feedback')
                # Current units are not verified in the deployed calibration; no mA conversion.
                peak_raw = max([peak_raw or 0, *currents.values()])
                next_poll = time.monotonic() + .2
        r.note(f'leg P{p}', tick=s.tick, goal_rad=[pose[i] for i in LEGS], max_error_rad=max_error,
               tolerance_rad=.02, peak_current_raw=peak_raw, peak_current_ma=peak_ma, **kp_summary(s))
    r.prompt('HANDOVER: hover-spot the trunk now. P32→P5 softens 6.4× at once, then legs ramp to HOME; catch any tip',
             timeout=15, pump=lambda s: hold_check(s))
    r.handback()
    s = r.wait(lambda s: s.mode_name == 'builtin-policy' and gains(s, stock()), 'leg handback P5')
    r.note('leg P5 handback', tick=s.tick, **kp_summary(s))
    r.policy_held()
    r.observe(.6, lambda s: require(s.torque_on and not s.fallen and gains(s, stock()), 'unstable leg handback'))
    print('Support the trunk fully now; robot.relax makes the legs go free.', flush=True)
    r.prompt('Confirm you are bearing the duck’s weight before relax', timeout=15,
             pump=lambda s: require(s.torque_on and not s.fallen, 'unstable before relax'))
    r.relax()


if __name__ == '__main__':
    raise SystemExit(run('d_legs', body))
