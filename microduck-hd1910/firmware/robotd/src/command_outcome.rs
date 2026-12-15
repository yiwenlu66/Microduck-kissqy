//! Command stages. Transport success is NOT a goal-register acknowledgement.
use duck_control::model::NUM_JOINTS;

pub const TRANSMITTED: u32 = 1 << 0;
pub const FAILED: u32 = 1 << 1;
pub const BLOCKED: u32 = 1 << 2;
pub const TRANSMITTED_VALID: u32 = 1 << 3;
pub const BOUNDED: u32 = 1 << 4;
/// Includes backend calibration clamps, feedback holds and encoder rounding.
pub const BACKEND_ADJUSTED: u32 = 1 << 5;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct CommandOutcome {
    pub requested_targets_rad: [f64; NUM_JOINTS],
    pub bounded_targets_rad: [f64; NUM_JOINTS],
    /// Last successful transmission; meaningful only with TRANSMITTED_VALID.
    pub transmitted_targets_rad: [f64; NUM_JOINTS],
    pub t_apply_ns: u64,
    pub applied_tick: u64,
    pub flags: u32,
    pub _pad: u32,
}
impl Default for CommandOutcome {
    fn default() -> Self {
        Self {
            requested_targets_rad: [0.0; NUM_JOINTS],
            bounded_targets_rad: [0.0; NUM_JOINTS],
            transmitted_targets_rad: [0.0; NUM_JOINTS],
            t_apply_ns: 0,
            applied_tick: 0,
            flags: 0,
            _pad: 0,
        }
    }
}
impl CommandOutcome {
    pub fn begin(&mut self, requested: [f64; NUM_JOINTS], bounded: [f64; NUM_JOINTS]) {
        self.requested_targets_rad = requested;
        self.bounded_targets_rad = bounded;
        self.flags &= TRANSMITTED_VALID;
        if requested != bounded {
            self.flags |= BOUNDED;
        }
    }
    pub fn transmitted(&mut self, tick: u64, now: u64, targets: [f64; NUM_JOINTS]) {
        self.transmitted_targets_rad = targets;
        self.t_apply_ns = now;
        self.applied_tick = tick;
        self.flags |= TRANSMITTED | TRANSMITTED_VALID;
        if targets != self.bounded_targets_rad {
            self.flags |= BACKEND_ADJUSTED;
        }
    }
    pub fn failed(&mut self) {
        self.flags |= FAILED;
    }
    pub fn blocked(&mut self) {
        self.flags |= BLOCKED;
    }
}
const _: () = assert!(std::mem::size_of::<CommandOutcome>() == 384);
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn failed_and_blocked_ticks_retain_last_transmission() {
        let mut o = CommandOutcome::default();
        o.begin([1.0; NUM_JOINTS], [0.5; NUM_JOINTS]);
        o.transmitted(10, 100, [0.4; NUM_JOINTS]);
        assert_eq!(
            o.flags,
            TRANSMITTED | TRANSMITTED_VALID | BOUNDED | BACKEND_ADJUSTED
        );
        o.begin([2.0; NUM_JOINTS], [1.0; NUM_JOINTS]);
        o.failed();
        assert_eq!(o.applied_tick, 10);
        assert_eq!(o.t_apply_ns, 100);
        assert_eq!(o.transmitted_targets_rad, [0.4; NUM_JOINTS]);
        assert_eq!(o.flags & TRANSMITTED, 0);
        o.begin([2.0; NUM_JOINTS], [1.0; NUM_JOINTS]);
        o.blocked();
        assert_eq!(o.flags & (TRANSMITTED | FAILED | BLOCKED), BLOCKED);
    }
}
