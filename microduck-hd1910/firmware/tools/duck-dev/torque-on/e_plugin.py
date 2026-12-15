import os
from pathlib import Path
from common import ALL_MASK, accepted, gains, kp_summary, require, run, sha, stock, transmitted


def extra(p):
    p.add_argument('--plugin', help='native .so path; emulator only')


def body(r):
    if r.target == 'hardware':
        require(r.args.plugin is None, 'do not override the reviewed plugin on hardware')
        path = Path('/run') / f'torque-on-{os.getuid()}-hold_p10.so'
        require(path.stat().st_uid == 0 and sha(path) == r.manifest['files']['hold_p10_plugin.so'],
                'pre did not install the verified root-owned P10 plugin')
    else:
        require(r.args.plugin, 'provide host-native --plugin in emulator')
        path = Path(r.args.plugin).resolve(strict=True)
    r.init('Hold upright in air, limbs clear. Expect HOME then all 15 joints to stiffen at P10 without a pose change')
    reply = accepted(r.client.set_mode('plugin', plugin_path=str(path), max_rate_rad_s=.5))
    require(reply['mode'] == 'plugin', f'wrong plugin mode: {reply}')
    s = r.wait(lambda s: s.mode_name == 'plugin' and s.torque_on and s.owned_mask == ALL_MASK
               and transmitted(s) and gains(s, stock(10)), 'plugin P10')
    hold = s.transmitted_targets_rad
    max_error = 0.
    def check(s):
        nonlocal max_error
        max_error = max(max_error, max(abs(a-b) for a, b in zip(s.positions_rad, hold)))
        require(max_error <= .02 and s.transmitted_targets_rad == hold,
                f'plugin pose not held at tick {s.tick}: error {max_error:.5f} rad')
        require(s.mode_name == 'plugin' and not s.fallen and s.torque_on and
                s.owned_mask == ALL_MASK and gains(s, stock(10)), 'plugin did not hold P10')
    r.observe(.5, check)
    r.note('P10 plugin hold', tick=s.tick, mode=s.mode_name, owned_mask=s.owned_mask,
           max_pose_error_rad=max_error, **kp_summary(s))
    print('Expect softening P10→P5; keep holding the trunk.', flush=True)
    r.handback()
    after = r.wait(lambda s: s.mode_name == 'builtin-policy' and gains(s, stock()), 'plugin handback P5')
    r.policy_held()
    r.note('P5 handback', tick=after.tick, **kp_summary(after))
    r.relax()


if __name__ == '__main__':
    raise SystemExit(run('e_plugin', body, parse_extra=extra))
