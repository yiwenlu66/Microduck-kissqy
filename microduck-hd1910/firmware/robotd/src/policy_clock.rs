//! A monotonic 50 Hz policy clock, independent of motor-loop ticks and overruns.
use std::time::{Duration, Instant};
const PERIOD: Duration = Duration::from_millis(20);
#[derive(Default)]
pub struct PolicyClock { next: Option<Instant> }
impl PolicyClock {
    pub fn due(&mut self, now: Instant, motor_period: Duration) -> bool {
        let next = self.next.get_or_insert(now);
        // Choose the nearest motor wake to the deadline. Without this half-period
        // window, tiny negative jitter at 50 Hz would skip an entire inference.
        let deadline = now + motor_period / 2;
        if deadline < *next { return false; }
        // Advance the original schedule, never now+period (which accumulates drift).
        // Missed samples cannot be reconstructed: run once with fresh sensors, no burst.
        let periods = deadline.duration_since(*next).as_nanos() / PERIOD.as_nanos() + 1;
        *next += PERIOD * periods.min(u32::MAX as u128) as u32;
        true
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn inference_cadence_is_50_hz_at_every_accepted_loop_rate() {
        for hz in [50, 100, 150, 200] {
            let mut clock = PolicyClock::default();
            let start = Instant::now();
            let count = (0..hz*10).filter(|i| clock.due(start + Duration::from_secs_f64(*i as f64 / hz as f64), Duration::from_secs_f64(1.0 / hz as f64))).count();
            assert!((count as i64 - 500).abs() <= 1, "{hz} Hz produced {count}");
        }
    }
    #[test]
    fn negative_wakeup_jitter_does_not_skip_50_hz_inference() {
        let mut clock = PolicyClock::default();
        let start = Instant::now();
        let count = (0..500).filter(|i| clock.due(start + Duration::from_micros(*i * 20_000 + if i % 2 == 0 { 200 } else { 0 }), Duration::from_millis(20))).count();
        assert_eq!(count, 500);
    }
    #[test]
    fn overrun_advances_wall_clock_not_tick_decimation() {
        let mut clock = PolicyClock::default();
        let start = Instant::now();
        let count = (0..400).filter(|i| clock.due(start + Duration::from_millis(*i * 25), Duration::from_millis(10))).count();
        // Each 25 ms wake must infer, not every second wake of a nominal 100 Hz loop.
        assert_eq!(count, 400);
        assert!(!clock.due(start + Duration::from_millis(9976), Duration::from_millis(10)));
        assert!(clock.due(start + Duration::from_millis(9995), Duration::from_millis(10)));
    }
}
