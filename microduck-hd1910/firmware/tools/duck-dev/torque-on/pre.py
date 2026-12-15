import math
import os
from common import HERE, command, require, run, unit_state


def body(r):
    print('No torque will be enabled. Keep gamepads powered off and close Studio/other control clients.', flush=True)
    saved = 'emulator'
    if r.target == 'hardware':
        require(not r.manifest['release'].startswith('338c2b3910f0'),
                '338c2b3 predates REVIEW2 follow-up and confirmed stock gain telemetry')
        saved = unit_state('padd.service')
        require(saved in ('active', 'inactive'), f'padd has unexpected state: {saved}')
    r.session = dict(instance=r.instance, padd=saved, status='preparing', passed=[])
    r.write_session()  # preserve previous state even if preflight fails later
    if r.target == 'hardware':
        command('sudo', '-n', 'systemctl', 'stop', 'padd.service')
        require(unit_state('padd.service') == 'inactive', 'could not stop padd')
        command('sudo', '-n', 'install', '-d', '-m', '0700', '-o', str(os.getuid()), str(r.scratch))
        command('sudo', '-n', 'install', '-m', '0644', str(HERE / 'hold_p10_plugin.so'),
                str(r.scratch) + '-hold_p10.so')
    r.note('padd state', previous=saved, now='inactive' if r.target == 'hardware' else saved)
    r.start_record()
    r.check_limp(.25)
    h = r.health(50)
    volts = h.get('battery', {}).get('volts')
    minimum = 7.4 if r.target == 'fake' else 7.6
    r.note('torque-off smoke and voltage', health=h, volts=volts, minimum_volts=minimum, maximum_volts=8.5)
    require(isinstance(volts, (int, float)) and math.isfinite(volts) and minimum <= volts <= 8.5,
            f'battery out of preflight range: {volts}; charge pack before running')
    if r.target == 'hardware':
        r.compliance()
    r.session['status'] = 'prepared'


if __name__ == '__main__':
    raise SystemExit(run('pre', body))
