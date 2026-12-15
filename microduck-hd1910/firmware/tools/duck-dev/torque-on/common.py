"""Harness for the first held-duck test; Linux, standard library + duckctrl."""
import argparse
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import re
import select
import shutil
import signal
import socket
import struct
import subprocess
import sys
import time
from datetime import datetime, timezone

from duckctrl import Client, JOINT_NAMES, SHM_ABI_VERSION, STATE_REGION_SIZE, CMD_REGION_SIZE, ShmBusy
from duckctrl.recorder import read_records
from duckctrl.shm import COMMAND_TRANSMITTED

HERE = Path(__file__).resolve().parent
ROBOT_SOCKET = Path('/run/robotd.sock')
ALL_MASK = 0x7fff
HEAD = 7
HEAD_MASK = 1 << HEAD
LEGS = (0, 1, 2, 3, 4, 10, 11, 12, 13, 14)
LEG_MASK = 0x7c1f
# walk/deployment-contract.json runtime_home_rad, inserting model.rs MOUTH_CLOSED.
HOME = (0., -.0873, -.4579, -.0049, .453, .3491, .3491, 0., 0.,
        math.radians(-5), 0., .0873, .4579, .0049, -.453)
HOME_TOL = math.radians(5)
AMP = math.radians(2)
OFFSET = math.radians(8)
# ABI2 at 338c2b3: the Python package does not yet export this flag.
TORQUE_UNKNOWN = 1 << 7
ORDER = ('pre', 'a_stock', 'c_limp_mid_home', 'b_head', 'e_plugin', 'f_100hz', 'd_legs')


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def accepted(result):
    require(result.get('accepted') is True, f'RPC refused: {result}')
    return result


def call(client, method, **params):
    # duckctrl 0.2.0 has no public generic RPC or busStatus accessor.
    return client._rpc(method, params)[0]


def state_frame(path):
    # A fresh subscription avoids reading queued/stale limp or policy evidence.
    with Client(str(path), timeout=1) as c:
        accepted(call(c, 'robot.subscribe', hz=50))
        while True:
            if b'\n' not in c._rx_buf:
                chunk = c._sock.recv(65536)
                require(chunk, 'robot.state stream disconnected')
                c._rx_buf.extend(chunk)
                continue
            line, _, c._rx_buf = c._rx_buf.partition(b'\n')
            msg = json.loads(line)
            if msg.get('method') == 'robot.state':
                return msg['params']


def command(*argv):
    return subprocess.run(argv, check=True, text=True, stdout=subprocess.PIPE,
                          timeout=10).stdout.strip()


def unit_state(unit):
    return command('systemctl', 'show', '-p', 'ActiveState', '--value', unit)


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def peer(path):
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
        sock.settimeout(1)
        sock.connect(str(path))
        pid, uid, _ = struct.unpack('3i', sock.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12))
    return pid, uid


def precheck_target(args):
    if not args.auto_confirm:
        require(args.socket == ROBOT_SOCKET and not args.emu_control,
                'hardware must use /run/robotd.sock; emulator flags require --auto-confirm')
        return 'hardware'
    require(not args.socket.is_relative_to('/run') and not args.socket.is_relative_to('/dev'),
            '--auto-confirm is forbidden on production paths')
    pid, uid = peer(args.socket)
    require(uid == os.getuid(), 'emulator robotd must run as the invoking user')
    argv = Path(f'/proc/{pid}/cmdline').read_bytes().decode().strip('\0').split('\0')
    require(Path(argv[0]).name == 'robotd', f'not a local robotd: {argv[0]}')
    if '--fake' in argv and not args.emu_control:
        return 'fake'
    require(args.emu_control and '--port' in argv, 'wire mode needs --emu-control and a PTY robotd')
    port = Path(argv[argv.index('--port') + 1]).resolve(strict=True)
    require(re.fullmatch(r'/dev/pts/\d+', str(port)), f'not an emulator PTY: {port}')
    ctl_pid, ctl_uid = peer(args.emu_control)
    ctl_argv = Path(f'/proc/{ctl_pid}/cmdline').read_bytes().decode().strip('\0').split('\0')
    require(ctl_uid == uid and any(Path(a).name == 'feetech_emu.py' for a in ctl_argv)
            and '--link' in ctl_argv and Path(ctl_argv[ctl_argv.index('--link') + 1]).resolve() == port,
            'control socket does not belong to the same Feetech PTY')
    return 'wire'


def gains(s, expected):
    return (tuple(s.confirmed_kp) == tuple(expected) and tuple(s.confirmed_kd) == (0,) * 15
            and tuple(s.confirmed_torque_limit) == (1000,) * 15)


def kp_summary(s):
    return dict(kp=s.confirmed_kp, kd=s.confirmed_kd, limit=s.confirmed_torque_limit)


def stock(p=5):
    return (p,) * 15


def mixed(mask, p):
    return tuple(p if mask & (1 << i) else 5 for i in range(15))


def transmitted(s):
    return bool(s.command_flags & COMMAND_TRANSMITTED and s.applied_tick == s.tick)


class Run:
    def __init__(self, step, args, target):
        self.step, self.args, self.target = step, args, target
        self.scratch = (Path(f'/run/torque-on-{os.getuid()}') if target == 'hardware'
                        else args.output / 'scratch')
        self.session_file = args.output / 'session.json'
        self.output = args.output / (datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ-') + step)
        self.output.mkdir(parents=True)
        self.audit = dict(step=step, target=target, socket=str(args.socket), checks=[], status='RUNNING')
        self.client = None
        self.recording = False
        self.record_path = self.scratch / self.output.name / 'recorder.bin'
        self.restore_50 = False
        self.child = None
        self.last_tick = -1
        self.session = None
        self.save()
        print(f'Evidence: {self.output}', flush=True)

    def save(self):
        temp = self.output / '.result.json.tmp'
        temp.write_text(json.dumps(self.audit, indent=2, allow_nan=False) + '\n')
        temp.replace(self.output / 'result.json')

    def note(self, name, **data):
        data = dict(check=name, **data)
        print(json.dumps(data, allow_nan=False), flush=True)
        self.audit['checks'].append(data)
        self.save()

    def write_session(self):
        tmp = self.session_file.with_suffix('.tmp')
        tmp.write_text(json.dumps(self.session, indent=2) + '\n')
        tmp.replace(self.session_file)

    def connect(self):
        self.client = Client(str(self.args.socket), timeout=1)
        hello = self.client.hello()
        layout = self.client.layout()
        self.note('ABI and daemon', hello=hello, layout=layout)
        require(hello['api_version'] == 43 and
                (layout['abi_version'], layout['state_size'], layout['cmd_size']) == (2, 1008, 320),
                'requires API 43 and SHM ABI2')
        require((SHM_ABI_VERSION, STATE_REGION_SIZE, CMD_REGION_SIZE) == (2, 1008, 320),
                'wrong local duckctrl/native ABI')
        self.instance = layout['instance_id']
        self.client.open_state()

    def hardware_identity(self):
        manifest = json.loads((HERE / 'bundle.json').read_text())
        release = manifest['release']
        require(re.fullmatch('[0-9a-f]{12,40}', release), 'invalid expected release')
        require(unit_state('robotd.service') == 'active', 'robotd.service is not active')
        pid = int(command('systemctl', 'show', '-p', 'MainPID', '--value', 'robotd.service'))
        exe = command('sudo', '-n', 'readlink', f'/proc/{pid}/exe')
        base = Path('/opt/robot/duck-dev') / release
        require(exe == str(base / 'robotd') and peer(self.args.socket)[0] == pid,
                f'socket/service does not belong to reviewed fork: pid={pid} exe={exe}')
        actual = {name: sha(base / name) for name in ('robotd', 'robotctl')}
        require(actual == manifest['bins'], f'daemon/CLI SHA256 mismatch: {actual}')
        for name, checksum in manifest['files'].items():
            require(sha(HERE / name) == checksum, f'changed deployed file: {name}')
        self.note('deploy versions', pid=pid, exe=exe, **manifest)
        return manifest

    def start_record(self):
        self.record_path.parent.mkdir(parents=True)
        # Owned and readable by the operator even when service umask is restrictive.
        self.record_path.touch(mode=0o600, exist_ok=False)
        self.recording = True  # an RPC timeout is ambiguous; attempt stop on abort
        r = self.client.recorder_start(str(self.record_path))
        if r.get('accepted') is False and 'timed out' not in (r.get('reason') or ''):
            self.recording = False  # do not stop someone else's recorder on explicit refusal
        self.note('start recorder', **accepted(r))
        require(r['active'], f'recorder not active: {r}')

    def stop_record(self):
        r = accepted(self.client.recorder_stop())
        self.recording = False
        if self.record_path.exists():
            shutil.copyfile(self.record_path, self.output / 'recorder.bin')
        self.note('stop recorder', **r)
        rows = read_records(self.output / 'recorder.bin')
        require(rows and len(rows) == r['written'] and r['overruns'] == 0 and not r['active'],
                f'incomplete recorder: {r}, parsed={len(rows)}')
        self.record_path.unlink()
        self.record_path.parent.rmdir()
        return rows

    def sample(self):
        end = time.monotonic() + .3
        while time.monotonic() < end:
            try:
                s = self.client.read_state()
            except ShmBusy:  # seqlock contention is not a new observation
                s = None
            if s and s.tick > self.last_tick:
                self.last_tick = s.tick
                require(not s.flags & TORQUE_UNKNOWN and s.active_mode != 5,
                        f'torque unknown at tick {s.tick} flags={s.flags}')
                require(s.sensors_fresh and s.imu_ready and
                        0 <= time.monotonic_ns() - s.t_publish_ns < 250_000_000 and
                        all(map(math.isfinite, (*s.positions_rad, *s.gravity))),
                        f'stale/invalid feedback at tick {s.tick} flags={s.flags}')
                return s
            time.sleep(.001)
        raise TimeoutError(f'SHM tick stalled after {self.last_tick}')

    def wait(self, predicate, label, timeout=3):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            s = self.sample()
            if predicate(s):
                return s
        raise RuntimeError(f'{label} timed out: tick={s.tick} mode={s.mode_name} flags={s.flags} '
                           f'yaw={s.positions_rad[HEAD]:.5f} mask={s.owned_mask:#x} kp={s.confirmed_kp}')

    def observe(self, secs, check):
        end = time.monotonic() + secs
        while time.monotonic() < end:
            check(self.sample())

    def prompt(self, message, *, timeout=90, pump=None):
        print(f'{message} [type y, then Enter]', flush=True)
        if self.args.auto_confirm:
            self.note('emulator auto-confirm', prompt=message)
            return
        require(sys.stdin.isatty(), 'hardware requires interactive stdin (ssh -t), not piped y')
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if select.select([sys.stdin], [], [], 0 if pump else .1)[0]:
                require(sys.stdin.readline().strip() == 'y', 'operator did not confirm')
                self.note('operator confirmed', prompt=message)
                return
            if pump:
                pump(self.sample())
        raise TimeoutError('operator confirmation timed out')

    def health(self, hz, *, achieved=True):
        h = self.client.health()
        loop = h['control_loop']
        rate = loop['achieved_hz']
        require(h['healthy'] and h['imu']['ready'] and h['bus']['consecutive_errors'] == 0 and
                loop['target_hz'] == hz and (not achieved or (rate is not None and abs(rate-hz) <= hz*.05)),
                f'health outside {hz} Hz/5% or bus/IMU unhealthy: {h}')
        return h

    def check_limp(self, duration=0):
        def limp(s):
            return s.mode_name == 'limp' and not (s.torque_on or s.ready or s.custom_active or s.owned_mask)
        def check(s):
            require(limp(s), f'limp lost: tick {s.tick} {s.mode_name} flags={s.flags} mask={s.owned_mask:#x}')
        first = self.wait(limp, 'confirmed limp')
        started = time.monotonic()
        self.observe(duration, check)
        frame = state_frame(self.args.socket)
        require(frame['t_ns'] >= first.t_read_ns, 'stale robot.state frame')
        stream_limp = frame['safety']['limp']
        # Legacy fake robot.state only maps the stock limp-fall gain state;
        # there is no native servo confirmation to expose in that stream.
        if self.target != 'fake':
            require(stream_limp is True, f'robot.state disagrees about limp: {frame["safety"]}')
        s = self.sample()
        check(s)
        self.note('confirmed limp', first_tick=first.tick, last_tick=s.tick,
                  seconds=time.monotonic()-started, mode=s.mode_name, flags=s.flags,
                  owned_mask=s.owned_mask, safety_limp=stream_limp,
                  required_stream_limp=self.target != 'fake')
        return s

    def init(self, instructions, *, wait_ready=True):
        self.check_limp()
        self.health(50)
        self.prompt(instructions)
        # Repeat feedback gates after waiting for the operator.
        self.check_limp()
        self.health(50)
        require(not self.sample().fallen, 'hold upright before robot.init')
        if self.target == 'hardware':
            require(unit_state('padd.service') == 'inactive', 'padd restarted; do not arm')
        at = time.monotonic()
        self.note('robot.init', **accepted(self.client.init()))
        if not wait_ready:
            return at
        s = self.wait(lambda s: s.ready and s.torque_on and s.mode_name == 'builtin-policy', 'Ready', 4)
        self.policy_held()
        return s

    def policy_held(self):
        frame = state_frame(self.args.socket)
        require(frame['policy'] == 'held', f'expected held policy, got {frame["policy"]}')
        if self.target != 'fake':
            bus = call(self.client, 'robot.busStatus')
            require(bus['policy_enabled'] is False, f'policy intent enabled at cycle {bus.get("cycle")}')
        self.note('policy held', policy=frame['policy'], native_intent_checked=self.target != 'fake')

    def handback(self):
        if self.target != 'fake':
            bus = call(self.client, 'robot.busStatus')
            require(bus['policy_enabled'] is False, 'policy armed before handback')
        if self.target == 'hardware':
            require(unit_state('padd.service') == 'inactive', 'padd restarted before handback')
        at = time.monotonic_ns()
        reply = accepted(self.client.set_mode('builtin-policy'))
        require(reply['mode'] == 'builtin-policy', f'wrong handback mode: {reply}')
        self.note('setMode builtin-policy', at_ns=at, **reply)
        return at

    def relax(self):
        self.note('robot.relax', **accepted(self.client.relax()))
        self.check_limp(.2)
        self.compliance()

    def compliance(self):
        self.prompt('Keep supporting the trunk. Confirm joints are physically free, not stiff', timeout=30)

    def tilt(self, pitch):
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
            sock.settimeout(1)
            sock.connect(str(self.args.emu_control))
            sock.sendall(json.dumps(dict(op='tilt', pitch=pitch)).encode() + b'\n')
            with sock.makefile('rb') as data:
                result = json.loads(data.readline())
            require('error' not in result, f'emulator tilt {pitch}: {result}')

    def abort(self):
        print('ABORT: keep supporting trunk. If not immediately free, CUT SERVO POWER. '
              'Then robotctl robot relax --yes when reachable.', file=sys.stderr, flush=True)
        def report(name, **values):
            try:
                self.note(name, **values)
            except OSError as e:
                print(f'{name}: {values} (cannot save JSON: {e})', file=sys.stderr, flush=True)

        actions = [('limp', lambda c: c.set_mode('limp')), ('relax', lambda c: c.relax())]
        if self.restore_50:
            actions.append(('restore 50 Hz', lambda c: c.set_loop_rate(50)))
        for name, action in actions:
            try:
                with Client(str(self.args.socket), timeout=.8) as c:
                    report(f'abort {name}', **action(c))
            except Exception as e:
                report(f'abort {name} unconfirmed', error=str(e))
        if self.child and self.child.poll() is None:
            try:
                self.child.kill()
                self.child.wait(timeout=2)
            except (OSError, subprocess.TimeoutExpired) as e:
                report('abort child completion unconfirmed', error=str(e))
        if self.recording:
            try:
                # Do not reuse a connection that may have an unread timed-out reply.
                if self.client:
                    self.client.close()
                self.client = Client(str(self.args.socket), timeout=1)
                self.stop_record()
            except Exception as e:
                report('abort recorder incomplete', error=str(e), path=str(self.record_path))
        if self.target == 'wire' and self.step == 'b_head':
            try:
                self.tilt(0)
            except Exception as e:
                report('emulator not reset', error=str(e))


def run(step, body, *, records=None, parse_extra=None):
    p = argparse.ArgumentParser(description=f'First torque-on: {step}')
    p.add_argument('--socket', type=Path, default=ROBOT_SOCKET)
    p.add_argument('--auto-confirm', action='store_true', help='local emulator only; never a production socket')
    p.add_argument('--emu-control', type=Path, help='local Feetech emulator control socket')
    p.add_argument('--output', type=Path, help='emulator logs/recorder directory')
    if parse_extra:
        parse_extra(p)
    args = p.parse_args()
    ctx = None
    lock = None
    authorized = False
    try:
        args.socket = args.socket.resolve(strict=True)
        if args.emu_control:
            args.emu_control = args.emu_control.resolve(strict=True)
        target = precheck_target(args)
        require(not args.output or target != 'hardware', 'hardware evidence must stay in ~/torque-on/logs')
        args.output = (args.output or (HERE / 'logs' if target == 'hardware'
                                       else args.socket.parent / 'torque-on-logs')).resolve()
        args.output.mkdir(parents=True, exist_ok=True)
        lock = (args.output / '.lock').open('a')
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        ctx = Run(step, args, target)
        if target == 'hardware':
            ctx.manifest = ctx.hardware_identity()
        authorized = True
        ctx.connect()
        if step == 'pre':
            require(not ctx.session_file.exists(), 'prior session not closed; run post.sh before pre.sh')
        else:
            ctx.session = json.loads(ctx.session_file.read_text())
            if step != 'post':
                require(ctx.session['instance'] == ctx.instance and ctx.session['status'] == 'prepared',
                        'test daemon changed or session failed; finish post and begin again')
                require(step == ORDER[len(ctx.session['passed'])], 'run steps in RUNBOOK order')
                if target == 'hardware':
                    require(unit_state('padd.service') == 'inactive', 'padd must stay inactive')
        if step not in ('pre', 'post'):
            ctx.start_record()
        body(ctx)
        rows = ctx.stop_record() if ctx.recording else []
        if records:
            records(ctx, rows)
        if step == 'post':
            ctx.session_file.unlink()
        else:
            ctx.session['passed'].append(step)
            ctx.write_session()
        ctx.audit['status'] = 'PASS'
        ctx.save()
        print(f'PASS {step}: {ctx.output}', flush=True)
        return 0
    except (Exception, KeyboardInterrupt) as e:
        error = str(e) or type(e).__name__
        if ctx and authorized:
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
                signal.signal(sig, signal.SIG_IGN)
            try:
                ctx.abort()
            finally:
                if ctx.session and ctx.session_file.exists():
                    ctx.session['status'] = 'failed'
                    ctx.write_session()
                ctx.audit.update(status='FAIL', error=error)
                ctx.save()
        elif ctx:
            ctx.audit.update(status='FAIL', error=error)
            ctx.save()
        print(f'FAIL {step}: {error}', file=sys.stderr, flush=True)
        return 1
    finally:
        if ctx and ctx.client:
            ctx.client.close()
        if lock:
            lock.close()


def interrupted(signum, _frame):
    raise KeyboardInterrupt(signal.Signals(signum).name)


for _sig in (signal.SIGTERM, signal.SIGHUP):
    signal.signal(_sig, interrupted)
