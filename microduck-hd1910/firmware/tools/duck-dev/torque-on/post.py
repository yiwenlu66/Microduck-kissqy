from common import accepted, command, require, run, unit_state


def body(r):
    print('Teardown: support trunk, keep gamepads powered off, expect free joints.', flush=True)
    r.start_record()
    r.relax()
    r.note('ensure 50 Hz', **accepted(r.client.set_loop_rate(50)))
    r.check_limp(.3)
    was = r.session['padd']
    if r.target == 'hardware':
        require(was in ('active', 'inactive'), f'unknown preflight padd state: {was}')
        if was == 'active':
            r.prompt('Restore padd.service to active? Keep all paired controllers off', timeout=30)
            command('sudo', '-n', 'systemctl', 'start', 'padd.service')
        else:
            command('sudo', '-n', 'systemctl', 'stop', 'padd.service')
        require(unit_state('padd.service') == was, f'padd not restored to {was}')
        r.check_limp(.3)
        command('sudo', '-n', 'rm', '-f', str(r.scratch) + '-hold_p10.so')
    r.note('padd restored', state=was)
    print('From the HOST checkout, run tools/duck-dev/use-stock.sh (robotd only) when ready, then '
          'tools/duck-dev/smoke-robot.sh /opt/robot/feetech-ft5-r5/robotd. No automatic rollback.', flush=True)


if __name__ == '__main__':
    raise SystemExit(run('post', body))
