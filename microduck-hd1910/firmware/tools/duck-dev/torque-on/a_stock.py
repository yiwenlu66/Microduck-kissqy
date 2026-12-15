#!/usr/bin/env python3
from common import HOME, HOME_TOL, gains, kp_summary, require, run, stock


def body(r):
    s = r.init('Hold trunk upright in air, clear all joints; expect a ~2 s sweep to HOME then a quiet hold')
    s = r.wait(lambda s: max(abs(a-b) for a, b in zip(s.positions_rad, HOME)) <= HOME_TOL,
               'all 15 joints within 5 degrees of HOME', timeout=.8)
    errors = [abs(a-b) for a, b in zip(s.positions_rad, HOME)]
    r.note('HOME readiness', tick=s.tick, positions=s.positions_rad, expected=HOME,
           errors_rad=errors, max_error_rad=max(errors), tolerance_rad=HOME_TOL, **kp_summary(s))
    require(s.ready and s.torque_on and not s.fallen and gains(s, stock()), 'not Ready at confirmed P5/D0/1000')
    r.relax()


if __name__ == '__main__':
    raise SystemExit(run('a_stock', body))
