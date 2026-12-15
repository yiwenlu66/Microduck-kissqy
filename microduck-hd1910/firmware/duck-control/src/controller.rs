//! Controller primitives. These do not own IO or arm motors; robotd must route every
//! output through its existing safety and power gates before writing it.

use crate::io::Sensors;
use crate::model::NUM_JOINTS;
use std::time::Duration;

/// Measured tick duration for velocity bounds: reject timer jitter amplification
/// below 1 ms and cap a stalled tick at 50 ms of allowed target travel.
pub fn bounded_dt(dt: Duration) -> Duration {
    dt.clamp(Duration::from_millis(1), Duration::from_millis(50))
}

/// HD-1910 RAM register values, not SI PID coefficients.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Gains {
    pub kp: u8,
    pub kd: u8,
    pub torque_limit: u16,
}

impl Gains {
    pub fn valid(self) -> bool {
        (1..=32).contains(&self.kp) && self.kd <= 64 && (200..=1000).contains(&self.torque_limit)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointCommand {
    pub position_rad: f64,
    pub gains: Gains,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Command {
    pub joints: [JointCommand; NUM_JOINTS],
}

impl Command {
    pub fn measured(state: &State) -> Option<Self> {
        if state.sensors.positions.iter().any(|x| !x.is_finite())
            || state.confirmed_gains.iter().any(|g| !g.valid())
        {
            return None;
        }
        Some(Self {
            joints: std::array::from_fn(|i| JointCommand {
                position_rad: state.sensors.positions[i],
                gains: state.confirmed_gains[i],
            }),
        })
    }

    fn valid(&self) -> bool {
        self.joints
            .iter()
            .all(|j| j.position_rad.is_finite() && j.gains.valid())
    }
}

#[derive(Clone, Copy, Debug)]
pub struct State {
    pub sensors: Sensors,
    /// Values confirmed by the backend, never guessed from an unacknowledged write.
    pub confirmed_gains: [Gains; NUM_JOINTS],
    pub tick: u64,
    pub dt: Duration,
}

pub trait Controller {
    fn init(&mut self, _state: &State) -> Result<(), String> {
        Ok(())
    }
    fn step(&mut self, state: &State) -> Result<Command, String>;
    fn stop(&mut self) {}
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    /// Reporting only: the last torque-off attempt was not confirmed.
    Unknown,
    Limp,
    Hold,
    BuiltinPolicy,
    Plugin,
    External,
}

/// A control-thread-owned switch. A successful switch starts with one measured
/// frame at confirmed gains. The manager is deliberately not a replacement for
/// Safety: its caller still owns arm, fall, watchdog, and per-joint limit gates.
pub struct Manager {
    mode: Mode,
    active: Option<Box<dyn Controller + Send>>,
    output: Option<Command>,
    requested: Option<Command>,
    first_frame: bool,
    max_rate_rad_s: f64,
}

impl Manager {
    /// `max_rate_rad_s` bounds physical target velocity, independently
    /// of controller output. It must be positive and finite.
    pub fn new(max_rate_rad_s: f64) -> Result<Self, &'static str> {
        if !max_rate_rad_s.is_finite() || max_rate_rad_s <= 0.0 {
            return Err("max_rate_rad_s must be positive and finite");
        }
        Ok(Self {
            mode: Mode::Limp,
            active: None,
            output: None,
            requested: None,
            first_frame: false,
            max_rate_rad_s,
        })
    }

    pub fn mode(&self) -> Mode {
        self.mode
    }

    /// Select an active controller only with a complete measured pose and
    /// confirmed gains. A failed init leaves the manager holding that pose.
    pub fn select(
        &mut self,
        mode: Mode,
        mut controller: Box<dyn Controller + Send>,
        state: &State,
    ) -> Result<(), String> {
        if !matches!(mode, Mode::BuiltinPolicy | Mode::Plugin | Mode::External) {
            return Err("controller required only for active modes".into());
        }
        self.stop_active();
        let Some(measured) = Command::measured(state) else {
            self.mode = Mode::Limp;
            self.output = None;
            self.requested = None;
            return Err("invalid measured pose or gains".into());
        };
        self.mode = Mode::Hold;
        self.output = Some(measured);
        self.requested = Some(measured);
        if let Err(e) = controller.init(state) {
            controller.stop();
            return Err(e);
        }
        self.mode = mode;
        self.active = Some(controller);
        self.first_frame = true;
        Ok(())
    }

    pub fn hold(&mut self, state: &State) -> Result<(), &'static str> {
        self.stop_active();
        let Some(measured) = Command::measured(state) else {
            self.mode = Mode::Limp;
            self.output = None;
            self.requested = None;
            return Err("invalid measured pose or gains");
        };
        self.mode = Mode::Hold;
        self.output = Some(measured);
        self.requested = Some(measured);
        Ok(())
    }

    /// The caller must independently turn off torque through Safety.
    pub fn limp(&mut self) {
        self.stop_active();
        self.mode = Mode::Limp;
        self.output = None;
        self.requested = None;
    }

    fn stop_active(&mut self) {
        if let Some(mut controller) = self.active.take() {
            controller.stop();
        }
        self.first_frame = false;
    }

    /// Returns None in limp. Controller failure captures measured hold; if the
    /// measurement is unusable, limp is returned instead of inventing a target.
    pub fn step(&mut self, state: &State) -> Result<Option<Command>, String> {
        if self.first_frame {
            self.first_frame = false;
            return Ok(self.output);
        }
        let Some(controller) = self.active.as_mut() else {
            return Ok(self.output);
        };
        let requested = match controller.step(state) {
            Ok(command) if command.valid() => command,
            Ok(_) => return self.fail(state, "invalid controller output".into()),
            Err(error) => return self.fail(state, error),
        };
        self.requested = Some(requested);
        let mut previous = self
            .output
            .expect("active controller has a captured output");
        let max_step = self.max_rate_rad_s * bounded_dt(state.dt).as_secs_f64();
        for (last, next) in previous.joints.iter_mut().zip(requested.joints) {
            last.position_rad += (next.position_rad - last.position_rad)
                .clamp(-max_step, max_step);
            last.gains = next.gains;
        }
        self.output = Some(previous);
        Ok(self.output)
    }

    pub fn requested_command(&self) -> Option<Command> { self.requested }

    /// Re-anchor to the actual transmitted (possibly backend-clamped) goals, or
    /// the previous successful goal after a failed attempt. Never slew from an unsent goal.
    pub fn anchor_output(&mut self, targets: [f64; NUM_JOINTS]) {
        if let Some(output) = self.output.as_mut() {
            for (j, position) in output.joints.iter_mut().zip(targets) { j.position_rad = position; }
        }
    }

    fn fail(&mut self, state: &State, error: String) -> Result<Option<Command>, String> {
        if self.hold(state).is_err() {
            self.limp();
        }
        Err(error)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const GAINS: Gains = Gains {
        kp: 5,
        kd: 0,
        torque_limit: 1000,
    };
    fn state(pos: f64) -> State {
        State {
            sensors: Sensors {
                positions: [pos; NUM_JOINTS],
                ..Sensors::default()
            },
            confirmed_gains: [GAINS; NUM_JOINTS],
            tick: 0,
            dt: Duration::from_millis(20),
        }
    }
    struct Fixed(f64);
    impl Controller for Fixed {
        fn step(&mut self, state: &State) -> Result<Command, String> {
            let mut c = Command::measured(state).unwrap();
            for j in &mut c.joints {
                j.position_rad = self.0;
            }
            Ok(c)
        }
    }
    #[test]
    fn manager_velocity_uses_measured_dt_at_50_and_100_hz() {
        for hz in [50, 100] {
            let mut m = Manager::new(0.5).unwrap();
            let mut observation = state(0.0);
            observation.dt = Duration::from_secs_f64(1.0 / hz as f64);
            m.select(Mode::Plugin, Box::new(Fixed(2.0)), &observation).unwrap();
            m.step(&observation).unwrap();
            for _ in 0..hz { m.step(&observation).unwrap(); }
            assert!((m.output.unwrap().joints[0].position_rad - 0.5).abs() < 1e-9);
        }
        assert_eq!(bounded_dt(Duration::ZERO), Duration::from_millis(1));
        assert_eq!(bounded_dt(Duration::from_secs(5)), Duration::from_millis(50));
    }
    #[test]
    fn switch_starts_measured_then_slews() {
        let mut m = Manager::new(5.0).unwrap();
        m.select(Mode::Plugin, Box::new(Fixed(1.0)), &state(0.2))
            .unwrap();
        assert_eq!(
            m.step(&state(0.2)).unwrap().unwrap().joints[0].position_rad,
            0.2
        );
        assert!((m.step(&state(0.2)).unwrap().unwrap().joints[0].position_rad - 0.3).abs() < 1e-12);
        m.select(Mode::External, Box::new(Fixed(-1.0)), &state(0.25))
            .unwrap();
        assert_eq!(
            m.step(&state(0.25)).unwrap().unwrap().joints[0].position_rad,
            0.25
        );
    }
    #[test]
    fn invalid_controller_output_holds_measured_then_limp_has_no_command() {
        let mut m = Manager::new(5.0).unwrap();
        m.select(Mode::Plugin, Box::new(Fixed(f64::NAN)), &state(0.2))
            .unwrap();
        m.step(&state(0.2)).unwrap();
        assert!(m.step(&state(0.15)).is_err());
        assert_eq!(m.mode(), Mode::Hold);
        assert_eq!(
            m.step(&state(0.1)).unwrap().unwrap().joints[0].position_rad,
            0.15
        );
        m.limp();
        assert!(m.step(&state(0.1)).unwrap().is_none());
    }
    #[test]
    fn failed_hold_preempts_controller_and_enters_limp() {
        let mut m = Manager::new(5.0).unwrap();
        m.select(Mode::Plugin, Box::new(Fixed(1.0)), &state(0.2))
            .unwrap();
        let mut bad = state(0.2);
        bad.sensors.positions[0] = f64::NAN;
        assert!(m.hold(&bad).is_err());
        assert_eq!(m.mode(), Mode::Limp);
        assert!(m.step(&state(0.2)).unwrap().is_none());
    }
    #[test]
    fn rejects_unknown_gains_and_invalid_limit() {
        let mut s = state(0.0);
        s.confirmed_gains[3].kp = 0;
        let mut m = Manager::new(5.0).unwrap();
        assert!(m.select(Mode::Plugin, Box::new(Fixed(0.0)), &s).is_err());
        assert_eq!(m.mode(), Mode::Limp);
        assert!(Manager::new(f64::NAN).is_err());
    }
}
