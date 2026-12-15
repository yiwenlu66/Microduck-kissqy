#!/usr/bin/env python3
"""External yaw: SIGKILL a child near the peak, then handback and held fall."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from common import (ALL_MASK, AMP, HEAD, HEAD_MASK, OFFSET, Run, Client, gains, kp_summary,
                    mixed, require, run, stock, transmitted)
from motion import Publisher, head_hold, head_pose, head_sine


def child_main(path, ready):
    # Internal child cannot arm torque or be invoked as a standalone step.
    require(os.getppid() == int(os.environ['TORQUE_ON_PARENT']), 'missing crash-test parent')
    r = object.__new__(Run)
    r.last_tick = -1
    with Client(path, timeout=1) as r.client:
        first = r.sample()
        require(first.ready and first.torque_on and first.mode_name == 'builtin-policy' and not first.owned_mask,
                'parent did not prepare Ready')
        pub = Publisher(r, HEAD_MASK)
        stats = head_sine(r, pub, first.positions_rad)
        head_hold(r, pub, first.positions_rad, AMP)
        temp = ready.with_suffix('.tmp')
        temp.write_text(json.dumps(stats))
        temp.replace(ready)
        # Continue until killed. Never voluntarily release or hand back.
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            pub.write(r.sample(), head_pose(first.positions_rad, AMP), 6)
        raise RuntimeError('parent did not SIGKILL child')


def crash(r):
    ready = r.output / 'child-at-peak.json'
    with (r.output / 'child.log').open('w') as log:
        r.child = subprocess.Popen([sys.executable, __file__, '--internal-crash-child', str(r.args.socket), str(ready)],
                                   stdin=subprocess.DEVNULL, stdout=log, stderr=log, start_new_session=True,
                                   env={**os.environ, 'TORQUE_ON_PARENT': str(os.getpid())})
    def waiting(s):
        require(r.child.poll() is None, f'sine child exited {r.child.returncode}; see child.log')
        require(s.torque_on and s.ready and not s.fallen and s.owned_mask in (0, HEAD_MASK), 'child phase lost Ready/authority')
        return ready.is_file()
    peak = r.wait(waiting, 'child near peak after 10 s sine', timeout=14)
    require(peak.owned_mask == HEAD_MASK and gains(peak, mixed(HEAD_MASK, 6))
            and abs(peak.positions_rad[HEAD]-AMP) <= .01, 'child not at P6 yaw peak')
    kill_at = time.monotonic_ns()
    r.child.kill()
    rc = r.child.wait(timeout=1)
    require(rc == -signal.SIGKILL, f'expected SIGKILL, got {rc}')
    r.note('10 s latest-wins sine and SIGKILL', **json.loads(ready.read_text()), kill_ns=kill_at, peak_tick=peak.tick,
           pid=r.child.pid, returncode=rc, owned_mask=peak.owned_mask, yaw_rad=peak.positions_rad[HEAD])
    print('Child died. Yaw should stay near +2° at P6; torque intentionally remains ON.', flush=True)
    max_drift = 0.
    def check(s):
        nonlocal max_drift
        max_drift = max(max_drift, abs(s.positions_rad[HEAD] - peak.positions_rad[HEAD]))
        require(s.mode_name == 'external' and s.torque_on and not s.fallen and s.owned_mask in (HEAD_MASK, 0)
                and gains(s, mixed(HEAD_MASK, 6)) and max_drift <= .012,
                f'crash hold failed at tick {s.tick}: drift={max_drift:.5f}, mask={s.owned_mask:#x}, P={s.confirmed_kp}')
    r.observe(1.55, check)
    s = r.sample()
    check(s)
    require(s.owned_mask == 0, f'lease still owned after 1.55 s: {s.owned_mask:#x}')
    r.note('P6 crash hold', seconds=(time.monotonic_ns()-kill_at)/1e9, tick=s.tick, mode=s.mode_name,
           owned_mask=s.owned_mask, max_drift_rad=max_drift, drift_tolerance_rad=.012, **kp_summary(s))
    return s


def body(r):
    r.init('Hold trunk upright in air. Expect HOME, then only yaw oscillation at ±2° for 10 s')
    s = crash(r)
    # This is an independent client connection, not a renewal of the dead child's token.
    new = Client(str(r.args.socket), timeout=1)
    r.client.close()
    r.client = new
    require(new.layout()['instance_id'] == r.instance, 'daemon changed after SIGKILL')
    pub = Publisher(r, HEAD_MASK)
    before = head_hold(r, pub, s.positions_rad, OFFSET)
    print('Expect yaw return from +8° to HOME without a snap. Keep trunk held.', flush=True)
    at = r.handback()
    after = r.wait(lambda s: s.mode_name == 'builtin-policy' and gains(s, stock()) and
                   abs(s.positions_rad[HEAD]) <= .01, 'P5 and yaw back at HOME')
    r.policy_held()
    r.note('head handback window', before_tick=before.tick, at_ns=at, after_tick=after.tick,
           start_rad=before.transmitted_targets_rad[HEAD], end_rad=after.positions_rad[HEAD], **kp_summary(after))
    if r.target == 'fake':
        r.note('SKIP tilt/fall only', reason='FakeIo has no runtime tilt input; run Feetech wire emulator')
    else:
        r.prompt('Separate fall sub-step: keep the trunk supported throughout. Prepare to re-enter +8° P6 hold', timeout=20,
                 pump=lambda s: require(s.ready and s.torque_on and not s.fallen, 'post-handback hold lost'))
        pub = Publisher(r, HEAD_MASK)
        before = head_hold(r, pub, after.positions_rad, OFFSET)
        r.prompt('Ready to tilt on the next cue? Do not release the duck', timeout=15,
                 pump=lambda s: pub.write(s, head_pose(after.positions_rad, OFFSET), 6))
        print('TILT NOW: smoothly tilt the supported trunk >60°, no drop, then hold until the upright cue. '
              'Expect yaw to stay offset and soften, not snap to HOME.', flush=True)
        if r.target == 'wire':
            r.tilt(90)
        def wait_fall(s):
            if not s.fallen:
                pub.write(s, head_pose(after.positions_rad, OFFSET), 6)
            return s.fallen
        fallen = r.wait(wait_fall, 'fallen flag', timeout=6)
        start = time.monotonic()
        def check(s):
            require(s.torque_on and abs(s.positions_rad[HEAD]-OFFSET) <= .015 and transmitted(s)
                    and abs(s.transmitted_targets_rad[HEAD]-OFFSET) <= .015,
                    f'fall hold snapped/lost torque at tick {s.tick}: yaw={s.positions_rad[HEAD]:.5f}')
        check(fallen)
        def restored(s):
            check(s)
            return s.fallen and s.mode_name == 'hold' and s.owned_mask == ALL_MASK and gains(s, stock())
        held = r.wait(restored, 'daemon fall Hold/P5', timeout=1)
        # owned_mask is static all-joint command authority in Hold, not an
        # external lease bitmap there. The former token must be invalidated.
        lease = pub.lease.release()
        require(not lease['accepted'] and lease['released_mask'] == 0,
                f'fall failed to invalidate the external lease: {lease}')
        r.note('fall revoked external lease', **lease)
        r.note('fall Hold confirmed', before_tick=before.tick, fallen_tick=fallen.tick, restored_tick=held.tick,
               gravity=held.gravity, yaw_rad=held.positions_rad[HEAD], owned_mask=held.owned_mask, **kp_summary(held))
        print('UPRIGHT NOW: support the trunk, yaw must stay at the offset after uprighting.', flush=True)
        if r.target == 'wire':
            r.tilt(0)
        def persist(s):
            check(s)
            require(s.mode_name == 'hold' and s.owned_mask == ALL_MASK and gains(s, stock()), 'old external authority returned')
        up = r.wait(lambda s: (persist(s), not s.fallen)[1], 'upright', timeout=6)
        r.observe(max(1, 10-(time.monotonic()-start)), persist)
        last = r.sample()
        require(not last.fallen, 'fell again after uprighting')
        r.note('no resumed motion after upright', upright_tick=up.tick, last_tick=last.tick,
               seconds_since_fall=time.monotonic()-start, yaw_rad=last.positions_rad[HEAD])
    r.relax()  # still recording


def records(r, rows):
    window = next(x for x in r.audit['checks'] if x['check'] == 'head handback window')
    rows = [s for s in rows if window['before_tick'] <= s.tick <= window['after_tick']]
    require(len(rows) >= 3 and all(b.tick == a.tick+1 for a, b in zip(rows, rows[1:])),
            'missing recorder coverage of head handback')
    require(rows[0].confirmed_kp[HEAD] == 6 and transmitted(rows[0]), 'no transmitted P6 anchor in recorder')
    max_rate = 0.
    max_bounded_rate = 0.
    moves = 0
    count_rad = math.tau / 4096
    move_dt = 0.
    move_travel = 0.
    for a, b in zip(rows, rows[1:]):
        if not transmitted(b):
            continue
        delta = abs(b.transmitted_targets_rad[HEAD]-a.transmitted_targets_rad[HEAD])
        if delta > 1e-7:
            moves += 1
            require(b.mode == 2 and gains(b, stock()), f'yaw moved before P5 builtin handback at tick {b.tick}')
            dt = min(.05, max(.001, (b.t_read_ns-a.t_read_ns)/1e9))
            rate = delta/dt
            max_rate = max(max_rate, rate)
            # R4 float-accumulated handback: bounded float target obeys 0.5 rad/s directly,
            # quantized 4096-count wire delta is <= 0.5*dt + 1 count, and window mean <= 0.5 rad/s.
            bnd_delta = abs(b.bounded_targets_rad[HEAD]-a.bounded_targets_rad[HEAD])
            max_bounded_rate = max(max_bounded_rate, bnd_delta/dt)
            require(bnd_delta <= .5*dt + .00005,
                    f'bounded handback slew exceeded 0.5 rad/s at tick {b.tick}: {bnd_delta/dt:.5f}')
            require(delta <= .5*dt + count_rad + .00005,
                    f'wire handback slew exceeded 0.5 rad/s + 1 count at tick {b.tick}: {rate:.5f}')
            move_dt += dt
            move_travel += delta
    mean_rate = move_travel / move_dt if move_dt > 0 else 0.
    require(mean_rate <= .5 + .01, f'mean handback slew exceeded 0.5 rad/s: {mean_rate:.5f}')
    travel = rows[0].transmitted_targets_rad[HEAD]-rows[-1].transmitted_targets_rad[HEAD]
    r.note('recorder P6→P5 before yaw ramp', rows=len(rows), moving_ticks=moves, max_rad_s=max_rate,
           max_bounded_rad_s=max_bounded_rate, mean_rad_s=mean_rate, limit_rad_s=.5,
           target_travel_rad=travel, timestamp_allowance_rad=.00005)
    require(moves >= 5 and travel >= .12, f'no meaningful measured handback: moves={moves}, travel={travel}')


if __name__ == '__main__':
    if len(sys.argv) == 4 and sys.argv[1] == '--internal-crash-child':
        child_main(sys.argv[2], Path(sys.argv[3]))
    else:
        raise SystemExit(run('b_head', body, records=records))
