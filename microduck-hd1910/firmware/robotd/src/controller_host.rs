//! Control-thread controller manager and control-plane mailbox.
//!
//! Owns [`duck_control::controller::Manager`], mode transitions, bumpless handoff,
//! gain restoration, and custom-mode preemption. Never owns [`RobotIo`] directly:
//! every bus read/write passes through [`Safety`] in `control_loop`.

#![allow(dead_code)]

use std::borrow::Cow;
use std::sync::Mutex;
use std::sync::atomic::{AtomicU8, AtomicU32, Ordering};
use std::time::Duration;

use arc_swap::ArcSwapOption;
use duck_control::controller::{Command, Controller, Gains, Manager, Mode, State};
use duck_control::io::{RobotIo, Sensors};
use duck_control::model::NUM_JOINTS;
use duck_control::safety::{DEFAULT_CUSTOM_MAX_STEP_RAD, Safety};
use tokio::sync::{mpsc, oneshot};

pub const ALL_JOINTS_MASK: u32 = (1u32 << NUM_JOINTS) - 1;
const CONTROL_PLANE_CAPACITY: usize = 64;

fn mode_to_u8(mode: Mode) -> u8 {
    match mode {
        Mode::Limp => 0,
        Mode::Hold => 1,
        Mode::BuiltinPolicy => 2,
        Mode::Plugin => 3,
        Mode::External => 4,
    }
}

fn u8_to_mode(v: u8) -> Mode {
    match v {
        0 => Mode::Limp,
        1 => Mode::Hold,
        2 => Mode::BuiltinPolicy,
        3 => Mode::Plugin,
        4 => Mode::External,
        _ => Mode::Limp,
    }
}

pub fn mode_wire_name(mode: Mode) -> &'static str {
    match mode {
        Mode::Limp => "limp",
        Mode::Hold => "hold",
        Mode::BuiltinPolicy => "builtin-policy",
        Mode::Plugin => "plugin",
        Mode::External => "external",
    }
}

/// Mode transition requested by an IPC handler or internal test harness.
pub enum ModeRequest {
    Limp,
    Hold,
    BuiltinPolicy,
    /// Inject a ready-to-run controller implementation (plugin or external adapter).
    Custom {
        mode: Mode,
        controller: Box<dyn Controller + Send>,
        owned_mask: u32,
        max_step_rad: Option<f64>,
    },
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModeStatus {
    pub mode: Mode,
    pub custom_active: bool,
    pub owned_mask: u32,
    pub last_error: Option<String>,
}

pub enum ControlRequest {
    SetMode {
        request: ModeRequest,
        reply: oneshot::Sender<Result<ModeStatus, String>>,
    },
}

/// Thread-safe handle held in [`crate::RobotState`] for IPC tasks to talk to the
/// control thread without ever blocking the control thread.
pub struct ControlPlane {
    tx: mpsc::Sender<ControlRequest>,
    rx: Mutex<Option<mpsc::Receiver<ControlRequest>>>,
    mode: AtomicU8,
    owned_mask: AtomicU32,
    last_error: ArcSwapOption<String>,
}

impl ControlPlane {
    pub fn new() -> Self {
        let (tx, rx) = mpsc::channel(CONTROL_PLANE_CAPACITY);
        Self {
            tx,
            rx: Mutex::new(Some(rx)),
            mode: AtomicU8::new(mode_to_u8(Mode::Limp)),
            owned_mask: AtomicU32::new(0),
            last_error: ArcSwapOption::empty(),
        }
    }

    pub fn take_receiver(&self) -> Option<mpsc::Receiver<ControlRequest>> {
        self.rx.lock().ok().and_then(|mut slot| slot.take())
    }

    pub fn status(&self) -> ModeStatus {
        let mode = u8_to_mode(self.mode.load(Ordering::Relaxed));
        let owned_mask = self.owned_mask.load(Ordering::Relaxed);
        let last_error = self.last_error.load_full().map(|s| (*s).clone());
        ModeStatus {
            mode,
            custom_active: matches!(mode, Mode::Hold | Mode::Plugin | Mode::External),
            owned_mask,
            last_error,
        }
    }

    fn publish_status(&self, mode: Mode, owned_mask: u32, last_error: Option<&str>) {
        self.mode.store(mode_to_u8(mode), Ordering::Relaxed);
        self.owned_mask.store(owned_mask, Ordering::Relaxed);
        self.last_error
            .store(last_error.map(|s| std::sync::Arc::new(s.to_owned())));
    }

    pub async fn set_mode(&self, request: ModeRequest) -> Result<ModeStatus, String> {
        let (reply_tx, reply_rx) = oneshot::channel();
        self.tx
            .try_send(ControlRequest::SetMode {
                request,
                reply: reply_tx,
            })
            .map_err(|e| format!("control plane busy or stopped: {e}"))?;
        tokio::time::timeout(Duration::from_millis(500), reply_rx)
            .await
            .map_err(|_| "control thread timed out handling mode request".to_owned())?
            .map_err(|_| "control thread dropped mode request".to_owned())?
    }
}

/// Snapshot of control-loop readiness gates evaluated before any custom mode entry or step.
#[derive(Debug, Clone, Copy)]
pub struct LoopGates {
    pub ready: bool,
    pub powered_off: bool,
    pub in_limp_fall: bool,
    pub imu_warm: bool,
    pub fallen: bool,
    pub tick: u64,
    pub dt: Duration,
}

/// Output of stepping the custom controller host for one tick.
pub struct CustomStep {
    pub targets: [f64; NUM_JOINTS],
    pub command: Option<Command>,
    pub moving: bool,
    pub label: Cow<'static, str>,
}

/// Control-thread-only owner of [`Manager`] and custom-mode lifecycle.
pub struct ControllerHost {
    rx: Option<mpsc::Receiver<ControlRequest>>,
    manager: Manager,
    /// True whenever the robot is in a custom mode (Hold, Plugin, External).
    custom_active: bool,
    /// True after a custom mode has been entered and its native gains have not yet
    /// been restored back to the backend's normal profile.
    gains_dirty: bool,
    /// Pending restoration when leaving custom mode; blocks normal goals until cleared.
    needs_gain_restore: bool,
    /// Joints currently owned by a custom controller (overlays must not overwrite them).
    owned_mask: u32,
    /// Last confirmed native gains, refreshed on handoff and used when building `State`.
    confirmed_gains: Option<[Gains; NUM_JOINTS]>,
    /// Last command captured or emitted by custom mode (used when falling back during fall/blind).
    last_command: Option<Command>,
    last_error: Option<String>,
    /// Track `robot.stop` generation so explicit stops preempt active custom modes.
    last_stop_generation: u64,
    /// Track `snapshot.enabled` to detect gamepad Start-off falling edges.
    last_enabled: bool,
}

impl ControllerHost {
    pub fn new(plane: &ControlPlane, initial_stop_generation: u64, initial_enabled: bool) -> Self {
        Self {
            rx: plane.take_receiver(),
            manager: Manager::new(DEFAULT_CUSTOM_MAX_STEP_RAD)
                .expect("default custom slew limit is valid"),
            custom_active: false,
            gains_dirty: false,
            needs_gain_restore: false,
            owned_mask: 0,
            confirmed_gains: None,
            last_command: None,
            last_error: None,
            last_stop_generation: initial_stop_generation,
            last_enabled: initial_enabled,
        }
    }

    pub fn is_custom(&self) -> bool {
        self.custom_active
    }

    pub fn owned_mask(&self) -> u32 {
        if self.custom_active {
            self.owned_mask
        } else {
            0
        }
    }

    pub fn blocks_normal_goals(&self) -> bool {
        self.needs_gain_restore
    }

    /// Current effective mode for reporting.
    pub fn effective_mode(&self, bringup_ready: bool) -> Mode {
        if self.custom_active {
            self.manager.mode()
        } else if bringup_ready {
            Mode::BuiltinPolicy
        } else {
            Mode::Limp
        }
    }

    /// Preempt custom modes when higher-priority safety/power/gamepad actions occur.
    /// Returns `true` if a custom mode was preempted into built-in or limp.
    #[allow(clippy::too_many_arguments)]
    pub fn apply_preempts<T: RobotIo>(
        &mut self,
        safety: &mut Safety<T>,
        sensors: Option<&Sensors>,
        gates: LoopGates,
        stop_generation: u64,
        enabled: bool,
        force_limp: bool,
        force_builtin: bool,
    ) -> bool {
        let stop_edge = stop_generation != self.last_stop_generation;
        self.last_stop_generation = stop_generation;
        let enable_falling_edge = self.last_enabled && !enabled;
        self.last_enabled = enabled;

        if !self.custom_active {
            if force_limp || !gates.ready || gates.powered_off {
                self.needs_gain_restore = false;
                self.gains_dirty = false;
                self.confirmed_gains = None;
            }
            return false;
        }

        // Torque cut / limp / reboot / poweroff: immediately drop custom authority.
        if force_limp || !gates.ready || gates.powered_off {
            tracing::warn!("preempting custom controller to limp");
            self.manager.limp();
            self.custom_active = false;
            self.owned_mask = 0;
            self.confirmed_gains = None;
            self.last_command = None;
            self.gains_dirty = false;
            self.needs_gain_restore = false;
            safety.reset_custom_slew(None);
            return true;
        }

        // Explicit init / home / shutdown-sit / limp-fall / gamepad Start-off: exit to built-in.
        if force_builtin || enable_falling_edge || gates.in_limp_fall {
            tracing::warn!(
                force_builtin,
                enable_falling_edge,
                in_limp_fall = gates.in_limp_fall,
                "preempting custom controller to built-in"
            );
            self.exit_to_builtin(safety, gates.ready && !gates.powered_off);
            return true;
        }

        // Explicit `robot.stop` overrides active Plugin/External modes into measured Hold.
        if stop_edge && matches!(self.manager.mode(), Mode::Plugin | Mode::External) {
            tracing::warn!("robot.stop preempted active custom controller to hold");
            if let (Some(sensors), Some(gains)) = (sensors, self.confirmed_gains) {
                let state = State {
                    sensors: *sensors,
                    confirmed_gains: gains,
                    tick: gates.tick,
                    dt: gates.dt,
                };
                if let Err(err) = self.manager.hold(&state) {
                    tracing::warn!(error = %err, "hold capture failed on robot.stop; dropping to limp");
                    self.manager.limp();
                    self.custom_active = false;
                    self.owned_mask = 0;
                    self.last_error = Some(err.to_owned());
                    self.needs_gain_restore = self.gains_dirty;
                    return true;
                }
                self.owned_mask = ALL_JOINTS_MASK;
                self.last_command = Command::measured(&state);
            } else {
                // No valid measurement to hold: exit cleanly rather than keep running custom.
                self.exit_to_builtin(safety, gates.ready && !gates.powered_off);
                return true;
            }
        }

        false
    }

    fn exit_to_builtin<T: RobotIo>(&mut self, safety: &mut Safety<T>, torque_on: bool) {
        self.manager.limp();
        self.custom_active = false;
        self.owned_mask = 0;
        self.last_command = None;
        self.confirmed_gains = None;
        safety.reset_custom_slew(None);
        if self.gains_dirty && torque_on {
            match safety.restore_joint_gains() {
                Ok(()) => {
                    self.gains_dirty = false;
                    self.needs_gain_restore = false;
                }
                Err(e) => {
                    tracing::warn!(
                        error = %e,
                        "failed to restore normal joint gains leaving custom mode; blocking normal goals until restored"
                    );
                    self.last_error = Some(format!("gain restore failed: {e}"));
                    self.needs_gain_restore = true;
                }
            }
        } else {
            self.gains_dirty = false;
            self.needs_gain_restore = false;
        }
    }

    /// Retry pending gain restoration before normal goals resume.
    pub fn service_gain_restore<T: RobotIo>(
        &mut self,
        safety: &mut Safety<T>,
        torque_on: bool,
    ) {
        if !self.needs_gain_restore {
            return;
        }
        if !torque_on {
            self.needs_gain_restore = false;
            self.gains_dirty = false;
            return;
        }
        match safety.restore_joint_gains() {
            Ok(()) => {
                tracing::info!("restored normal joint gains after custom mode");
                self.needs_gain_restore = false;
                self.gains_dirty = false;
            }
            Err(e) => {
                tracing::warn!(error = %e, "retrying normal joint gain restoration failed");
                self.last_error = Some(format!("gain restore failed: {e}"));
            }
        }
    }

    /// Drain non-blocking control-plane requests at the top of the tick.
    /// Returns `true` if `Limp` mode requested torque-off (caller updates `bringup = Limp`).
    pub fn drain_requests<T: RobotIo>(
        &mut self,
        safety: &mut Safety<T>,
        sensors: Option<&Sensors>,
        gates: LoopGates,
        plane: &ControlPlane,
    ) -> bool {
        let mut torque_cut = false;
        while let Some(req) = self.rx.as_mut().and_then(|rx| rx.try_recv().ok()) {
            match req {
                ControlRequest::SetMode { request, reply } => {
                    let result = self.handle_set_mode(
                        request,
                        safety,
                        sensors,
                        gates,
                        &mut torque_cut,
                    );
                    let _ = reply.send(result);
                }
            }
        }
        self.publish(plane, gates.ready && !torque_cut);
        torque_cut
    }

    fn handle_set_mode<T: RobotIo>(
        &mut self,
        request: ModeRequest,
        safety: &mut Safety<T>,
        sensors: Option<&Sensors>,
        gates: LoopGates,
        torque_cut: &mut bool,
    ) -> Result<ModeStatus, String> {
        match request {
            ModeRequest::Limp => {
                self.manager.limp();
                self.custom_active = false;
                self.owned_mask = 0;
                self.confirmed_gains = None;
                self.last_command = None;
                self.gains_dirty = false;
                self.needs_gain_restore = false;
                safety.reset_custom_slew(None);
                if gates.ready {
                    safety
                        .set_torque(false)
                        .map_err(|e| format!("failed to disable torque: {e}"))?;
                    *torque_cut = true;
                }
                self.last_error = None;
                Ok(ModeStatus {
                    mode: Mode::Limp,
                    custom_active: false,
                    owned_mask: 0,
                    last_error: None,
                })
            }
            ModeRequest::BuiltinPolicy => {
                self.exit_to_builtin(safety, gates.ready && !gates.powered_off);
                if self.needs_gain_restore {
                    return Err(self
                        .last_error
                        .clone()
                        .unwrap_or_else(|| "failed to restore normal joint gains".into()));
                }
                self.last_error = None;
                Ok(ModeStatus {
                    mode: if gates.ready {
                        Mode::BuiltinPolicy
                    } else {
                        Mode::Limp
                    },
                    custom_active: false,
                    owned_mask: 0,
                    last_error: None,
                })
            }
            ModeRequest::Hold => {
                let state = self.prepare_custom_handoff(safety, sensors, gates)?;
                self.manager.hold(&state).map_err(|e| e.to_owned())?;
                safety.reset_custom_slew(Some(state.sensors.positions));
                self.custom_active = true;
                self.gains_dirty = true;
                self.needs_gain_restore = false;
                self.owned_mask = ALL_JOINTS_MASK;
                self.confirmed_gains = Some(state.confirmed_gains);
                self.last_command = Command::measured(&state);
                self.last_error = None;
                Ok(ModeStatus {
                    mode: Mode::Hold,
                    custom_active: true,
                    owned_mask: self.owned_mask,
                    last_error: None,
                })
            }
            ModeRequest::Custom {
                mode,
                controller,
                owned_mask,
                max_step_rad,
            } => {
                if !matches!(mode, Mode::Plugin | Mode::External) {
                    return Err("custom controller requires Plugin or External mode".into());
                }
                if let Some(limit) = max_step_rad {
                    if !limit.is_finite() || limit <= 0.0 {
                        return Err("max_step_rad must be positive and finite".into());
                    }
                    // Controller-supplied restrictions can only tighten Safety's ceiling.
                    let tightened = limit.min(safety.custom_max_step_rad());
                    self.manager = Manager::new(tightened).map_err(|e| e.to_owned())?;
                } else {
                    self.manager =
                        Manager::new(safety.custom_max_step_rad()).map_err(|e| e.to_owned())?;
                }
                let state = self.prepare_custom_handoff(safety, sensors, gates)?;
                self.manager.select(mode, controller, &state)?;
                safety.reset_custom_slew(Some(state.sensors.positions));
                self.custom_active = true;
                self.gains_dirty = true;
                self.needs_gain_restore = false;
                self.owned_mask = owned_mask & ALL_JOINTS_MASK;
                self.confirmed_gains = Some(state.confirmed_gains);
                self.last_command = Command::measured(&state);
                self.last_error = None;
                Ok(ModeStatus {
                    mode,
                    custom_active: true,
                    owned_mask: self.owned_mask,
                    last_error: None,
                })
            }
        }
    }

    fn prepare_custom_handoff<T: RobotIo>(
        &mut self,
        safety: &mut Safety<T>,
        sensors: Option<&Sensors>,
        gates: LoopGates,
    ) -> Result<State, String> {
        if gates.powered_off {
            return Err("cannot enter custom mode: robot is powering off".into());
        }
        if !gates.ready {
            return Err(
                "cannot enter custom mode: robot is not ready (torque must be enabled via robot.init or robot.enable)"
                    .into(),
            );
        }
        if gates.in_limp_fall || gates.fallen {
            return Err("cannot enter custom mode: robot is fallen".into());
        }
        if !gates.imu_warm {
            return Err("cannot enter custom mode: IMU is not ready".into());
        }
        let sensors = sensors
            .copied()
            .ok_or_else(|| "cannot enter custom mode: no valid sensor reading".to_owned())?;
        if sensors.positions.iter().any(|p| !p.is_finite()) {
            return Err("cannot enter custom mode: non-finite joint positions".into());
        }
        let confirmed_gains = safety
            .read_joint_gains()
            .map_err(|e| format!("cannot confirm native joint gains for handoff: {e}"))?;
        Ok(State {
            sensors,
            confirmed_gains,
            tick: gates.tick,
            dt: gates.dt,
        })
    }

    /// Step the active custom controller for this tick.
    pub fn step_custom(
        &mut self,
        sensors: Option<&Sensors>,
        hold: [f64; NUM_JOINTS],
        gates: LoopGates,
        plane: &ControlPlane,
    ) -> CustomStep {
        let result = match (sensors, self.confirmed_gains) {
            (Some(sensors), Some(confirmed_gains)) => {
                // While fallen, do not advance the custom controller; let Safety::apply_custom
                // enforce the fall gate and report Limit::Fall without changing gains.
                if gates.fallen {
                    if let Some(cmd) = self.last_command {
                        CustomStep {
                            targets: hold,
                            command: Some(cmd),
                            moving: false,
                            label: Cow::Borrowed("custom_fall_hold"),
                        }
                    } else {
                        CustomStep {
                            targets: hold,
                            command: None,
                            moving: false,
                            label: Cow::Borrowed("custom_fall_hold"),
                        }
                    }
                } else {
                    let state = State {
                        sensors: *sensors,
                        confirmed_gains,
                        tick: gates.tick,
                        dt: gates.dt,
                    };
                    match self.manager.step(&state) {
                        Ok(Some(cmd)) => {
                            self.last_command = Some(cmd);
                            let targets = cmd.joints.map(|j| j.position_rad);
                            let mode = self.manager.mode();
                            let label = match mode {
                                Mode::Hold => Cow::Borrowed("custom_hold"),
                                Mode::Plugin => Cow::Borrowed("plugin"),
                                Mode::External => Cow::Borrowed("external"),
                                _ => Cow::Borrowed("held"),
                            };
                            CustomStep {
                                targets,
                                command: Some(cmd),
                                moving: mode != Mode::Hold,
                                label,
                            }
                        }
                        Ok(None) => {
                            self.custom_active = false;
                            self.owned_mask = 0;
                            CustomStep {
                                targets: hold,
                                command: None,
                                moving: false,
                                label: Cow::Borrowed("held"),
                            }
                        }
                        Err(e) => {
                            tracing::warn!(error = %e, "custom controller step failed; holding measured pose");
                            self.last_error = Some(e);
                            if self.manager.mode() == Mode::Hold {
                                let held = self
                                    .manager
                                    .step(&state)
                                    .ok()
                                    .flatten()
                                    .or(self.last_command);
                                self.last_command = held;
                                let targets = held
                                    .map(|c| c.joints.map(|j| j.position_rad))
                                    .unwrap_or(hold);
                                CustomStep {
                                    targets,
                                    command: held,
                                    moving: false,
                                    label: Cow::Borrowed("custom_hold"),
                                }
                            } else {
                                self.custom_active = false;
                                self.owned_mask = 0;
                                CustomStep {
                                    targets: hold,
                                    command: None,
                                    moving: false,
                                    label: Cow::Borrowed("held"),
                                }
                            }
                        }
                    }
                }
            }
            // Blind bus: hold without advancing custom controller or writing custom gains.
            _ => CustomStep {
                targets: hold,
                command: None,
                moving: false,
                label: Cow::Borrowed("custom_blind_hold"),
            },
        };
        self.publish(plane, gates.ready);
        result
    }

    /// Confirm custom gains only after [`Safety::apply_custom`] succeeds without
    /// a fall gate; on failure, keep confirmed gains unchanged (or re-read on next handoff).
    pub fn on_custom_apply_ok(&mut self, cmd: &Command, fall_gated: bool) {
        if !fall_gated {
            self.confirmed_gains = Some(cmd.joints.map(|j| j.gains));
        }
    }

    pub fn on_custom_apply_err(&mut self, err: &str) {
        self.last_error = Some(err.to_owned());
    }

    pub fn publish(&self, plane: &ControlPlane, bringup_ready: bool) {
        plane.publish_status(
            self.effective_mode(bringup_ready),
            self.owned_mask(),
            self.last_error.as_deref(),
        );
    }
}
