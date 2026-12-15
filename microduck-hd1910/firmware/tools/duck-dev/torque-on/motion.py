"""The only live SHM publishers used by the test. Latest-wins; exact masks."""
import math
import time

from common import AMP, HEAD, HEAD_MASK, accepted, gains, mixed, require, transmitted


class Publisher:
    def __init__(self, r, mask):
        self.r, self.mask = r, mask
        self.lease = r.client.claim(mask, ttl_ms=1200, sync_mode='latest')
        require(self.lease.mask == mask, f'wrong lease mask: {self.lease.mask:#x}')
        reply = accepted(r.client.set_mode('external', sync_mode='latest', max_rate_rad_s=.5))
        require(reply['mode'] == 'external', f'wrong mode: {reply}')
        self.renew_at = time.monotonic() + .25

    def write(self, s, pose, p):
        require(s.ready and s.torque_on and not s.fallen and s.mode_name == 'external'
                and s.owned_mask == self.mask, f'not owned/ready/upright at tick {s.tick}, mask={s.owned_mask:#x}')
        self.lease.write(pose, kp=p, kd=0, torque_limit=1000, mask=self.mask)
        if time.monotonic() >= self.renew_at:
            accepted(self.lease.renew(1200))
            self.renew_at = time.monotonic() + .25


def head_pose(base, offset):
    pose = list(base)
    pose[HEAD] = offset  # absolute, centered at the model yaw HOME, zero
    return pose


def head_hold(r, pub, base, offset, timeout=2):
    pose = head_pose(base, offset)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        s = r.sample()
        pub.write(s, pose, 6)
        if (transmitted(s) and gains(s, mixed(HEAD_MASK, 6))
                and abs(s.positions_rad[HEAD] - offset) <= .008
                and abs(s.transmitted_targets_rad[HEAD] - offset) <= .002):
            return s
    raise RuntimeError(f'yaw did not settle to {offset:.5f} at confirmed P6; '
                       f'measured={s.positions_rad[HEAD]:.5f} goal={s.transmitted_targets_rad[HEAD]:.5f}')


def head_sine(r, pub, base, monitor=None):
    head_hold(r, pub, base, AMP)
    t0 = time.monotonic()
    lo, hi = AMP, -AMP
    while time.monotonic() - t0 < 10:
        s = r.sample()
        elapsed = time.monotonic() - t0
        pub.write(s, head_pose(base, AMP * math.cos(math.pi * elapsed)), 6)
        require(gains(s, mixed(HEAD_MASK, 6)) and transmitted(s), f'P6 head sine failed at {s.tick}')
        lo, hi = min(lo, s.positions_rad[HEAD]), max(hi, s.positions_rad[HEAD])
        if monitor:
            monitor()
    require(-AMP-.01 <= lo <= -.7*AMP and .7*AMP <= hi <= AMP+.01,
            f'head sine undershoot/overshoot: lo={lo} hi={hi} wanted ±{AMP}')
    return dict(seconds=time.monotonic()-t0, min_rad=lo, max_rad=hi, amplitude_rad=AMP, frequency_hz=.5)
