import os
from pathlib import Path
from common import accepted, gains, kp_summary, require, run, sha, stock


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
    s = r.wait(lambda s: s.mode_name == 'plugin' and s.torque_on and not s.owned_mask and gains(s, stock(10)), 'plugin P10')
    r.note('P10 plugin hold', tick=s.tick, mode=s.mode_name, owned_mask=s.owned_mask, **kp_summary(s))
    def check(s):
        require(s.mode_name == 'plugin' and not s.fallen and s.torque_on and gains(s, stock(10)), 'plugin did not hold P10')
    r.observe(.5, check)
    print('Expect softening P10→P5; keep holding the trunk.', flush=True)
    r.handback()
    after = r.wait(lambda s: s.mode_name == 'builtin-policy' and gains(s, stock()), 'plugin handback P5')
    r.policy_held()
    r.note('P5 handback', tick=after.tick, **kp_summary(after))
    r.relax()


if __name__ == '__main__':
    raise SystemExit(run('e_plugin', body, parse_extra=extra))
