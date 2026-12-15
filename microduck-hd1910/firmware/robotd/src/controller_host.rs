//! Control-thread controller manager, external lease/SHM arbitration, and
//! non-blocking control-plane mailbox.
//!
//! Owns [`duck_control::controller::Manager`], [`duck_control::lease::LeaseBook`],
//! per-lease [`crate::shm::CmdShm`] mappings, bumpless handoff, gain restoration,
//! and custom-mode preemption. Never owns [`RobotIo`] directly: every bus
//! read/write passes through [`Safety`] in `control_loop`.

use std::borrow::Cow;
use std::os::fd::OwnedFd;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU8, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use arc_swap::ArcSwapOption;
use duck_control::controller::{Command, Controller, Gains, JointCommand, Manager, Mode, State};
use duck_control::io::{RobotIo, Sensors};
use duck_control::lease::{LeaseBook, Token};
use duck_control::model::NUM_JOINTS;
use duck_control::safety::{DEFAULT_CUSTOM_MAX_RATE_RAD_S, Safety};
use duck_ipc_proto as proto;
use tokio::sync::{mpsc, oneshot};

use crate::command_outcome::CommandOutcome;
use crate::recorder::{DEFAULT_RECORDER_CAPACITY, Record, Recorder};
use crate::shm::{
    CmdShm, FEATURE_LOCKSTEP, FEATURE_MEASURES_LOAD, FEATURE_MEASURES_VELOCITY,
    FEATURE_PER_JOINT_GAINS, SHM_ABI_VERSION, STATE_FLAG_CUSTOM_ACTIVE, STATE_FLAG_FALLEN,
    STATE_FLAG_IMU_READY, STATE_FLAG_LOCKSTEP_WAITING, STATE_FLAG_READY, STATE_FLAG_SENSORS_FRESH,
    STATE_FLAG_TORQUE_ON, STATE_FLAG_TORQUE_UNKNOWN, StateShm, decode_token, encode_token, random_token, random_u64,
};

pub const ALL_JOINTS_MASK: u32 = (1u32 << NUM_JOINTS) - 1;
const CONTROL_PLANE_CAPACITY: usize = 64;
const MAX_REQUESTS_PER_TICK: usize = 8;
/// Default command staleness: five 50 Hz ticks, so the fallback is a duration rather than a
/// rate-dependent tick count.
const DEFAULT_COMMAND_MAX_AGE_MS: u64 = 100;
/// Longest lease lifetime accepted, so a typo cannot park a deadman past the operator's
/// patience (10 minutes).
const MAX_LEASE_MS: u64 = 600_000;
const DEFAULT_LOCKSTEP_DEADLINE_US: u64 = 4_000;

fn mode_to_u8(mode: Mode) -> u8 {
    match mode {
        Mode::Unknown => 5,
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
        5 => Mode::Unknown,
        _ => Mode::Unknown,
    }
}

pub fn mode_wire_name(mode: Mode) -> &'static str {
    match mode {
        Mode::Unknown => "unknown",
        Mode::Limp => "limp",
        Mode::Hold => "hold",
        Mode::BuiltinPolicy => "builtin-policy",
        Mode::Plugin => "plugin",
        Mode::External => "external",
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SyncMode {
    LatestWins,
    Lockstep { deadline: Duration },
}

impl SyncMode {
    pub fn parse(mode: Option<&str>, deadline_us: Option<u64>) -> Result<Self, String> {
        match mode.unwrap_or("latest") {
            "latest" | "latest-wins" => Ok(Self::LatestWins),
            "lockstep" => {
                let us = deadline_us.unwrap_or(DEFAULT_LOCKSTEP_DEADLINE_US);
                if us == 0 || us > 50_000 {
                    return Err("lockstep_deadline_us must be in 1..=50000".into());
                }
                Ok(Self::Lockstep {
                    deadline: Duration::from_micros(us),
                })
            }
            other => Err(format!(
                "unknown sync_mode {other:?}; expected \"latest\" or \"lockstep\""
            )),
        }
    }
}

/// Mode transition requested by an IPC handler or internal test harness.
pub enum ModeRequest {
    Limp,
    Hold,
    BuiltinPolicy,
    External {
        max_rate_rad_s: Option<f64>,
        sync_mode: Option<SyncMode>,
    },
    /// Inject a ready-to-run controller implementation (plugin or test harness).
    #[allow(dead_code)]
    Custom {
        mode: Mode,
        controller: Box<dyn Controller + Send>,
        owned_mask: u32,
        max_rate_rad_s: Option<f64>,
    },
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModeStatus {
    pub mode: Mode,
    pub custom_active: bool,
    pub owned_mask: u32,
    pub last_error: Option<String>,
}

pub struct ClaimOutcome {
    pub result: proto::ControllerClaimResult,
    pub cmd_fd: Option<OwnedFd>,
}

pub enum ControlRequest {
    SetMode {
        request: ModeRequest,
        reply: oneshot::Sender<Result<ModeStatus, String>>,
    },
    Claim {
        params: proto::ControllerClaimParams,
        reply: oneshot::Sender<ClaimOutcome>,
    },
    Renew {
        params: proto::ControllerRenewParams,
        reply: oneshot::Sender<proto::ControllerRenewResult>,
    },
    Release {
        token: String,
        reply: oneshot::Sender<proto::ControllerReleaseResult>,
    },
    ReleaseTokens {
        tokens: Vec<String>,
    },
    SetLoopRate {
        params: proto::ControllerSetLoopRateParams,
        reply: oneshot::Sender<proto::ControllerLoopRateResult>,
    },
    RecorderStart {
        params: proto::ControllerRecorderStartParams,
        reply: oneshot::Sender<proto::ControllerRecorderResult>,
    },
    RecorderStop {
        reply: oneshot::Sender<proto::ControllerRecorderResult>,
    },
}

/// Thread-safe handle held in [`crate::RobotState`] for IPC tasks to talk to the
/// control thread without ever blocking the control thread.
pub struct ControlPlane {
    tx: mpsc::Sender<ControlRequest>,
    rx: Mutex<Option<mpsc::Receiver<ControlRequest>>>,
    state_shm: Arc<StateShm>,
    mode: AtomicU8,
    owned_mask: AtomicU32,
    state_generation: AtomicU64,
    last_error: ArcSwapOption<String>,
}

impl ControlPlane {
    pub fn new(period_ns: u64, state_path: Option<PathBuf>) -> Self {
        let instance_id = random_u64();
        let default_path = std::env::temp_dir().join(format!(
            "robotd-state-{}-{instance_id:016x}.shm",
            std::process::id()
        ));
        let chosen = state_path.unwrap_or_else(|| default_path.clone());
        let initial_features = FEATURE_LOCKSTEP | FEATURE_PER_JOINT_GAINS;
        let state_shm = StateShm::create(chosen, instance_id, period_ns, initial_features)
            .or_else(|e| {
                tracing::warn!(
                    error = %e,
                    "failed to create state shm at preferred path; falling back to temp dir"
                );
                StateShm::create(default_path, instance_id, period_ns, initial_features)
            })
            .expect("failed to create shared-memory state region");
        let (tx, rx) = mpsc::channel(CONTROL_PLANE_CAPACITY);
        Self {
            tx,
            rx: Mutex::new(Some(rx)),
            state_shm: Arc::new(state_shm),
            mode: AtomicU8::new(mode_to_u8(Mode::Limp)),
            owned_mask: AtomicU32::new(0),
            state_generation: AtomicU64::new(1),
            last_error: ArcSwapOption::empty(),
        }
    }

    pub fn take_receiver(&self) -> Option<mpsc::Receiver<ControlRequest>> {
        self.rx.lock().ok().and_then(|mut slot| slot.take())
    }

    pub fn state_shm(&self) -> &Arc<StateShm> {
        &self.state_shm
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

    pub fn layout(&self) -> proto::ControllerLayoutResult {
        let st = self.status();
        proto::ControllerLayoutResult {
            abi_version: SHM_ABI_VERSION,
            instance_id: self.state_shm.instance_id(),
            state_path: self.state_shm.path().to_string_lossy().into_owned(),
            state_size: self.state_shm.region_size(),
            cmd_size: std::mem::size_of::<crate::shm::CmdRegion>() as u32,
            joint_count: NUM_JOINTS as u32,
            joint_names: duck_control::model::JOINT_NAMES
                .iter()
                .map(|s| (*s).to_owned())
                .collect(),
            feature_flags: self.state_shm.feature_flags(),
            period_ns: self.state_shm.period_ns(),
            mode: mode_wire_name(st.mode).to_owned(),
            owned_mask: st.owned_mask,
            last_error: st.last_error,
        }
    }

    fn publish_status(&self, mode: Mode, owned_mask: u32, last_error: Option<&str>) {
        self.mode.store(mode_to_u8(mode), Ordering::Relaxed);
        self.owned_mask.store(owned_mask, Ordering::Relaxed);
        self.last_error
            .store(last_error.map(|s| Arc::new(s.to_owned())));
    }

    fn bump_generation(&self) -> u64 {
        self.state_generation.fetch_add(1, Ordering::Relaxed) + 1
    }

    pub fn generation(&self) -> u64 {
        self.state_generation.load(Ordering::Relaxed)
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

    pub async fn claim(&self, params: proto::ControllerClaimParams) -> ClaimOutcome {
        let (reply_tx, reply_rx) = oneshot::channel();
        if let Err(e) = self.tx.try_send(ControlRequest::Claim {
            params,
            reply: reply_tx,
        }) {
            return ClaimOutcome {
                result: proto::ControllerClaimResult {
                    accepted: false,
                    reason: Some(format!("control plane busy or stopped: {e}")),
                    token: None,
                    lease_generation: None,
                    mask: 0,
                    cmd_size: std::mem::size_of::<crate::shm::CmdRegion>() as u32,
                    expires_tick: 0,
                },
                cmd_fd: None,
            };
        }
        match tokio::time::timeout(Duration::from_millis(500), reply_rx).await {
            Ok(Ok(outcome)) => outcome,
            _ => ClaimOutcome {
                result: proto::ControllerClaimResult {
                    accepted: false,
                    reason: Some("control thread timed out handling claim".into()),
                    token: None,
                    lease_generation: None,
                    mask: 0,
                    cmd_size: std::mem::size_of::<crate::shm::CmdRegion>() as u32,
                    expires_tick: 0,
                },
                cmd_fd: None,
            },
        }
    }

    pub async fn renew(
        &self,
        params: proto::ControllerRenewParams,
    ) -> proto::ControllerRenewResult {
        let (reply_tx, reply_rx) = oneshot::channel();
        if let Err(e) = self.tx.try_send(ControlRequest::Renew {
            params,
            reply: reply_tx,
        }) {
            return proto::ControllerRenewResult {
                accepted: false,
                reason: Some(format!("control plane busy or stopped: {e}")),
                expires_tick: 0,
            };
        }
        match tokio::time::timeout(Duration::from_millis(500), reply_rx).await {
            Ok(Ok(res)) => res,
            _ => proto::ControllerRenewResult {
                accepted: false,
                reason: Some("control thread timed out handling renew".into()),
                expires_tick: 0,
            },
        }
    }

    pub async fn release(&self, token: String) -> proto::ControllerReleaseResult {
        let (reply_tx, reply_rx) = oneshot::channel();
        if let Err(e) = self.tx.try_send(ControlRequest::Release {
            token,
            reply: reply_tx,
        }) {
            return proto::ControllerReleaseResult {
                accepted: false,
                released_mask: 0,
                reason: Some(format!("control plane busy or stopped: {e}")),
            };
        }
        match tokio::time::timeout(Duration::from_millis(500), reply_rx).await {
            Ok(Ok(res)) => res,
            _ => proto::ControllerReleaseResult {
                accepted: false,
                released_mask: 0,
                reason: Some("control thread timed out handling release".into()),
            },
        }
    }

    /// Best-effort release of all leases claimed on a Unix socket that just closed.
    pub fn release_on_disconnect(&self, tokens: Vec<String>) {
        if tokens.is_empty() {
            return;
        }
        let _ = self.tx.try_send(ControlRequest::ReleaseTokens { tokens });
    }

    pub async fn set_loop_rate(
        &self,
        params: proto::ControllerSetLoopRateParams,
    ) -> proto::ControllerLoopRateResult {
        let (reply_tx, reply_rx) = oneshot::channel();
        if let Err(e) = self.tx.try_send(ControlRequest::SetLoopRate {
            params,
            reply: reply_tx,
        }) {
            return proto::ControllerLoopRateResult {
                accepted: false,
                hz: 1e9 / self.state_shm.period_ns().max(1) as f64,
                rt_applied: false,
                reason: Some(format!("control plane busy or stopped: {e}")),
            };
        }
        match tokio::time::timeout(Duration::from_millis(500), reply_rx).await {
            Ok(Ok(res)) => res,
            _ => proto::ControllerLoopRateResult {
                accepted: false,
                hz: 1e9 / self.state_shm.period_ns().max(1) as f64,
                rt_applied: false,
                reason: Some("control thread timed out handling setLoopRate".into()),
            },
        }
    }

    pub async fn recorder_start(
        &self,
        params: proto::ControllerRecorderStartParams,
    ) -> proto::ControllerRecorderResult {
        let (reply_tx, reply_rx) = oneshot::channel();
        if let Err(e) = self.tx.try_send(ControlRequest::RecorderStart {
            params,
            reply: reply_tx,
        }) {
            return proto::ControllerRecorderResult {
                accepted: false,
                active: false,
                path: None,
                written: 0,
                overruns: 0,
                reason: Some(format!("control plane busy or stopped: {e}")),
            };
        }
        match tokio::time::timeout(Duration::from_millis(500), reply_rx).await {
            Ok(Ok(res)) => res,
            outcome => proto::ControllerRecorderResult {
                accepted: false,
                active: false,
                path: None,
                written: 0,
                overruns: 0,
                reason: Some(if outcome.is_err() {
                    "recorder start timed out; operation may still complete"
                } else {
                    "recorder start failed: writer stopped"
                }.into()),
            },
        }
    }

    pub async fn recorder_stop(&self) -> proto::ControllerRecorderResult {
        let (reply_tx, reply_rx) = oneshot::channel();
        if let Err(e) = self
            .tx
            .try_send(ControlRequest::RecorderStop { reply: reply_tx })
        {
            return proto::ControllerRecorderResult {
                accepted: false,
                active: false,
                path: None,
                written: 0,
                overruns: 0,
                reason: Some(format!("control plane busy or stopped: {e}")),
            };
        }
        match tokio::time::timeout(Duration::from_millis(500), reply_rx).await {
            Ok(Ok(res)) => res,
            outcome => proto::ControllerRecorderResult {
                accepted: false,
                active: false,
                path: None,
                written: 0,
                overruns: 0,
                reason: Some(if outcome.is_err() {
                    "recorder stop timed out; operation may still complete"
                } else {
                    "recorder stop failed: writer stopped"
                }.into()),
            },
        }
    }
}

fn client_timestamp_is_fresh(client_ns: u64, now_ns: u64, max_age_ns: u64) -> bool {
    client_ns > 0
        && client_ns <= now_ns.saturating_add(1_000_000)
        && now_ns.saturating_sub(client_ns) <= max_age_ns
}

#[cfg(test)]
mod fall_supersede_tests {
    use super::*;
    use crate::intents::Intents;
    use duck_control::controller::Gains;
    use duck_control::io::FakeIo;
    use duck_control::safety::{Safety, SafetyConfig};
    use duck_control::Sensors;

    fn addressed_state() -> State {
        State {
            sensors: Sensors {
                positions: [0.0; NUM_JOINTS],
                ..Sensors::default()
            },
            confirmed_gains: [Gains {
                kp: 8,
                kd: 3,
                torque_limit: 800,
            }; NUM_JOINTS],
            tick: 1,
            dt: Duration::from_millis(20),
        }
    }

    fn gates(tick: u64) -> LoopGates {
        LoopGates {
            ready: true,
            torque_on: true,
            torque_unknown: false,
            powered_off: false,
            in_limp_fall: false,
            imu_warm: true,
            fallen: false,
            tick,
            dt: Duration::from_millis(20),
        }
    }

    /// A controller that fails, seen on a tick whose measured pose is non-finite, leaves
    /// nothing to hold: the exit must drop any anchor rather than leave one behind, and must
    /// keep normal goals gated on the native gain restoration instead of resuming at gains
    /// nobody read back.
    #[test]
    fn lease_ttl_and_command_age_scale_with_loop_rate_in_milliseconds() {
        let plane = ControlPlane::new(20_000_000, None);
        let shm = plane.state_shm();
        let mut bus = ExternalBus::new(Arc::clone(&shm));
        let p50 = proto::ControllerClaimParams {
            mask: 0b1,
            ttl_ms: 1000,
            command_max_age_ms: Some(100),
            timestamp_max_age_ms: None,
            sync_mode: None,
            lockstep_deadline_us: None,
        };
        let c50 = bus.claim(1, 10, &p50);
        assert!(c50.result.accepted);
        assert_eq!(c50.result.expires_tick, 10 + 50);

        shm.set_period_ns(10_000_000);
        let p100 = proto::ControllerClaimParams {
            mask: 0b10,
            ttl_ms: 1000,
            command_max_age_ms: Some(100),
            timestamp_max_age_ms: None,
            sync_mode: None,
            lockstep_deadline_us: None,
        };
        let c100 = bus.claim(1, 10, &p100);
        assert!(c100.result.accepted);
        assert_eq!(c100.result.expires_tick, 10 + 100);
        // Renewing the 50 Hz lease at 100 Hz uses the current 10 ms period.
        let r100 = bus.renew(
            20,
            &proto::ControllerRenewParams {
                token: c50.result.token.unwrap(),
                ttl_ms: 1000,
            },
        );
        assert!(r100.accepted);
        assert_eq!(r100.expires_tick, 20 + 100);
        assert_eq!(bus.ticks_for(100, "command_max_age_ms").unwrap(), 10);
    }

    struct AlwaysFails;
    impl Controller for AlwaysFails {
        fn step(&mut self, _state: &State) -> Result<Command, String> {
            Err("controller failure".into())
        }
    }

    #[tokio::test]
    async fn a_non_finite_frame_abandons_custom_mode_without_an_anchor_or_ungated_goals() {
        let plane = ControlPlane::new(20_000_000, None);
        let mut host = ControllerHost::new(&plane, 0, false);
        let mut safety = Safety::new(FakeIo::at([0.0; NUM_JOINTS]), SafetyConfig::default());
        safety.set_torque(true).expect("fake torque on");
        let state = addressed_state();
        let mut replacement = Manager::new(5.0).expect("rate");
        replacement
            .select(Mode::External, Box::new(AlwaysFails), &state)
            .expect("external controller");
        host.manager = replacement;
        host.custom_active = true;
        host.gains_dirty = true;
        host.confirmed_gains = Some(state.confirmed_gains);
        host.last_command = Command::measured(&state);
        host.handback_anchor = Some(state.sensors.positions);

        // First step consumes the captured first frame; the second sees the bad sample.
        let _ = host.step_custom(Some(&state.sensors), [0.0; NUM_JOINTS], gates(2), &plane);
        let mut broken = state.sensors;
        broken.positions[3] = f64::NAN;
        let step = host.step_custom(Some(&broken), [0.0; NUM_JOINTS], gates(3), &plane);
        assert!(step.command.is_none());
        assert!(!host.is_custom());
        assert!(
            host.handback_anchor.is_none(),
            "a non-finite frame cannot anchor a ramp"
        );
        assert!(
            host.blocks_normal_goals(),
            "goals must stay blocked until the native gains are restored"
        );
    }

    /// A fall whose gain restoration never confirmed must not swallow the controller a client
    /// enters right after: `handle_set_mode` may not leave `fall_hold` where the next
    /// `step_custom` will command it and `restore_after_fall` will replace the new controller.
    #[tokio::test]
    async fn entering_a_custom_mode_supersedes_a_pending_fall_restoration() {
        let plane = ControlPlane::new(20_000_000, None);
        let mut host = ControllerHost::new(&plane, 0, false);
        let mut safety = Safety::new(FakeIo::at([0.0; NUM_JOINTS]), SafetyConfig::default());
        safety.set_torque(true).expect("fake torque on");
        let state = addressed_state();
        host.manager.hold(&state).expect("measured hold");
        host.static_owned_mask = ALL_JOINTS_MASK;
        host.custom_active = true;
        host.gains_dirty = true;
        host.confirmed_gains = Some(state.confirmed_gains);
        // The fall captured this pose and its restoration is still unconfirmed.
        host.fall_hold = Command::measured(&state);
        host.fall_restore_pending = true;

        let mut torque_cut = false;
        let status = host
            .handle_set_mode(
                ModeRequest::External {
                    max_rate_rad_s: Some(1.0),
                    sync_mode: None,
                },
                &mut safety,
                Some(&state.sensors),
                gates(2),
                &plane,
                &Intents::new(),
                &mut torque_cut,
            )
            .expect("external entry");
        assert_eq!(status.mode, Mode::External);

        let step = host.step_custom(
            Some(&state.sensors),
            [0.0; NUM_JOINTS],
            gates(2),
            &plane,
        );
        assert_eq!(
            step.label, "external",
            "the freshly accepted controller must step, not the captured fall hold"
        );
        assert!(
            !host.fall_restore_pending(),
            "the new controller supersedes the fall's captured hold"
        );
    }
}

#[cfg(test)]
mod timestamp_tests {
    use super::client_timestamp_is_fresh;

    #[test]
    fn timestamp_age_and_future_skew_boundaries() {
        let now = 1_000_000_000;
        assert!(client_timestamp_is_fresh(now - 40_000_000, now, 40_000_000));
        assert!(!client_timestamp_is_fresh(
            now - 40_000_001,
            now,
            40_000_000
        ));
        assert!(client_timestamp_is_fresh(now + 1_000_000, now, 40_000_000));
        assert!(!client_timestamp_is_fresh(now + 1_000_001, now, 40_000_000));
        assert!(!client_timestamp_is_fresh(0, now, 40_000_000));
    }
}

struct ActiveLease {
    token: Token,
    mask: u32,
    lease_generation: u64,
    expires_tick: u64,
    command_max_age_ms: u64,
    max_age_ns: Option<u64>,
    sync_mode: SyncMode,
    shm: CmdShm,
    last_command_seq: Option<u64>,
    last_accepted_seq: Option<u64>,
}

/// Control-thread-only external lease & command-memfd arbiter.
/// Shared via `Arc<Mutex<_>>` solely between [`ControllerHost`] and [`ExternalShmController`]
/// on the same control thread (never contended across threads).
struct ExternalBus {
    state_shm: Arc<StateShm>,
    book: LeaseBook,
    leases: Vec<ActiveLease>,
    next_generation: u64,
    default_sync_mode: SyncMode,
    /// Captured hold target per joint; updated once when a joint enters hold/expires/releases.
    hold_joints: [JointCommand; NUM_JOINTS],
    /// Joints that had a fresh valid external command on the previous tick.
    active_mask: u32,
    /// Monotonic timestamp (ns) when the most recent external command was received.
    last_recv_ns: u64,
}

impl ExternalBus {
    fn new(state_shm: Arc<StateShm>) -> Self {
        let default_joint = JointCommand {
            position_rad: 0.0,
            gains: Gains {
                kp: duck_control::deployment::firmware_p(),
                kd: 0,
                torque_limit: 1000,
            },
        };
        Self {
            state_shm,
            book: LeaseBook::default(),
            leases: Vec::new(),
            next_generation: 1,
            default_sync_mode: SyncMode::LatestWins,
            hold_joints: [default_joint; NUM_JOINTS],
            active_mask: 0,
            last_recv_ns: 0,
        }
    }

    /// The control period this bus converts lease durations against.
    fn period_ns(&self) -> u64 {
        self.state_shm.period_ns().max(1)
    }

    /// Convert a lease duration in milliseconds to control ticks, rounding up so the
    /// deadman is never shorter than the client asked for.
    fn ticks_for(&self, ms: u64, what: &str) -> Result<u64, String> {
        if ms == 0 || ms > MAX_LEASE_MS {
            return Err(format!("{what} must be in 1..={MAX_LEASE_MS} ms"));
        }
        let ticks = (ms.saturating_mul(1_000_000)).div_ceil(self.period_ns());
        Ok(ticks.max(1))
    }

    fn leased_mask(&self) -> u32 {
        self.leases.iter().fold(0u32, |acc, l| acc | l.mask)
    }

    fn has_lockstep_leases(&self) -> bool {
        self.leases
            .iter()
            .any(|l| matches!(l.sync_mode, SyncMode::Lockstep { .. }))
    }

    fn max_lockstep_deadline(&self) -> Duration {
        self.leases
            .iter()
            .filter_map(|l| match l.sync_mode {
                SyncMode::Lockstep { deadline } => Some(deadline),
                SyncMode::LatestWins => None,
            })
            .max()
            .unwrap_or(Duration::ZERO)
    }

    fn claim(
        &mut self,
        instance_id: u64,
        tick: u64,
        params: &proto::ControllerClaimParams,
    ) -> ClaimOutcome {
        let cmd_size = std::mem::size_of::<crate::shm::CmdRegion>() as u32;
        let fail = |reason: String| ClaimOutcome {
            result: proto::ControllerClaimResult {
                accepted: false,
                reason: Some(reason),
                token: None,
                lease_generation: None,
                mask: 0,
                cmd_size,
                expires_tick: 0,
            },
            cmd_fd: None,
        };

        let sync_mode = match params.sync_mode.as_deref() {
            Some(_) => {
                match SyncMode::parse(params.sync_mode.as_deref(), params.lockstep_deadline_us) {
                    Ok(m) => m,
                    Err(e) => return fail(e),
                }
            }
            None => self.default_sync_mode,
        };
        let command_max_age_ms = params
            .command_max_age_ms
            .unwrap_or(DEFAULT_COMMAND_MAX_AGE_MS);
        if let Err(e) = self.ticks_for(command_max_age_ms, "command_max_age_ms") {
            return fail(e);
        }
        let ttl_ticks = match self.ticks_for(params.ttl_ms, "ttl_ms") {
            Ok(ticks) => ticks,
            Err(e) => return fail(e),
        };
        let max_age_ns = match params.timestamp_max_age_ms {
            Some(ms) => match ms.checked_mul(1_000_000).filter(|ns| *ns > 0) {
                Some(ns) => Some(ns),
                None => {
                    return fail("timestamp_max_age_ms must be positive and fit in nanoseconds".into())
                }
            },
            None => None,
        };
        // Expire any overdue leases first so stale expired leases don't block a fresh claim.
        self.prune_expired(tick);

        let token = match random_token() {
            Ok(t) => t,
            Err(e) => return fail(format!("failed to generate lease token: {e}")),
        };
        if let Err(e) = self.book.claim(token, params.mask, tick, ttl_ticks) {
            return fail(e.to_owned());
        }
        let lease_generation = self.next_generation;
        self.next_generation = self.next_generation.wrapping_add(1).max(1);
        let expires_tick = tick.saturating_add(ttl_ticks);

        let (shm, client_fd) =
            match CmdShm::create(instance_id, lease_generation, token, params.mask) {
                Ok(pair) => pair,
                Err(e) => {
                    let _ = self.book.release(token);
                    return fail(format!("failed to allocate command memfd: {e}"));
                }
            };

        self.leases.push(ActiveLease {
            token,
            mask: params.mask,
            lease_generation,
            expires_tick,
            command_max_age_ms,
            max_age_ns,
            sync_mode,
            shm,
            last_command_seq: None,
            last_accepted_seq: None,
        });

        ClaimOutcome {
            result: proto::ControllerClaimResult {
                accepted: true,
                reason: None,
                token: Some(encode_token(&token)),
                lease_generation: Some(lease_generation),
                mask: params.mask,
                cmd_size,
                expires_tick,
            },
            cmd_fd: Some(client_fd),
        }
    }

    fn renew(
        &mut self,
        tick: u64,
        params: &proto::ControllerRenewParams,
    ) -> proto::ControllerRenewResult {
        let token = match decode_token(&params.token) {
            Ok(t) => t,
            Err(e) => {
                return proto::ControllerRenewResult {
                    accepted: false,
                    reason: Some(e.to_owned()),
                    expires_tick: 0,
                };
            }
        };
        let ttl_ticks = match self.ticks_for(params.ttl_ms, "ttl_ms") {
            Ok(ticks) => ticks,
            Err(e) => {
                return proto::ControllerRenewResult {
                    accepted: false,
                    reason: Some(e),
                    expires_tick: 0,
                }
            }
        };
        match self.book.renew(token, tick, ttl_ticks) {
            Ok(()) => {
                let expires_tick = tick.saturating_add(ttl_ticks);
                if let Some(lease) = self.leases.iter_mut().find(|l| l.token == token) {
                    lease.expires_tick = expires_tick;
                }
                proto::ControllerRenewResult {
                    accepted: true,
                    reason: None,
                    expires_tick,
                }
            }
            Err(e) => {
                self.prune_expired(tick);
                proto::ControllerRenewResult {
                    accepted: false,
                    reason: Some(e.to_owned()),
                    expires_tick: 0,
                }
            }
        }
    }

    fn release(&mut self, token_hex: &str) -> proto::ControllerReleaseResult {
        let token = match decode_token(token_hex) {
            Ok(t) => t,
            Err(e) => {
                return proto::ControllerReleaseResult {
                    accepted: false,
                    released_mask: 0,
                    reason: Some(e.to_owned()),
                };
            }
        };
        match self.book.release(token) {
            Some(mask) => {
                self.leases.retain(|l| l.token != token);
                self.next_generation = self.next_generation.wrapping_add(1).max(1);
                proto::ControllerReleaseResult {
                    accepted: true,
                    released_mask: mask,
                    reason: None,
                }
            }
            None => proto::ControllerReleaseResult {
                accepted: false,
                released_mask: 0,
                reason: Some("unknown lease".into()),
            },
        }
    }

    fn invalidate_all(&mut self) {
        self.book = LeaseBook::default();
        self.leases.clear();
        self.active_mask = 0;
        // The sync mode belongs to the external session that requested it. Leaving the
        // session must not leave a later, unrelated client with a lockstep default whose
        // frames it never intends to address to a specific tick.
        self.default_sync_mode = SyncMode::LatestWins;
        self.next_generation = self.next_generation.wrapping_add(1).max(1);
    }

    fn prune_expired(&mut self, tick: u64) -> u32 {
        let (expired_mask, _, _) = self.book.sample(tick, u64::MAX);
        if expired_mask != 0 {
            self.leases.retain(|l| tick < l.expires_tick);
            self.next_generation = self.next_generation.wrapping_add(1).max(1);
        }
        expired_mask
    }

    /// Poll all active leases' command memfds and submit valid new frames to [`LeaseBook`].
    /// Returns `true` if every lockstep lease has already delivered a valid frame for `tick`.
    fn poll_shm(&mut self, tick: u64) -> bool {
        let mut all_lockstep_ready = true;
        for lease in &mut self.leases {
            let is_lockstep = matches!(lease.sync_mode, SyncMode::Lockstep { .. });
            let mut lockstep_matched = false;
            if let Ok(Some(payload)) = lease.shm.try_read() {
                let now_ns = proto::clock::monotonic_ns();
                let max_age_ns = lease
                    .max_age_ns
                    .unwrap_or_else(|| self.state_shm.period_ns().saturating_mul(2));
                let timestamp_ok =
                    client_timestamp_is_fresh(payload.t_client_ns, now_ns, max_age_ns);
                let header_ok = payload.token == lease.token
                    && payload.lease_generation == lease.lease_generation
                    && payload.mask != 0
                    && (payload.mask & !lease.mask) == 0;
                let tick_ok = !is_lockstep || payload.target_tick == tick;
                let fresh_seq = lease
                    .last_command_seq
                    .is_none_or(|prev| payload.command_seq > prev);
                if header_ok && fresh_seq && !timestamp_ok {
                    // Consume rejected frames so a future-dated frame cannot mature later.
                    lease.last_command_seq = Some(payload.command_seq);
                } else if header_ok && timestamp_ok && tick_ok && fresh_seq {
                    let cmd = payload.to_command();
                    if self
                        .book
                        .submit(lease.token, tick, payload.command_seq, payload.mask, &cmd)
                        .is_ok()
                    {
                        lease.last_command_seq = Some(payload.command_seq);
                        lease.last_accepted_seq = Some(payload.command_seq);
                        self.last_recv_ns = now_ns;
                        if is_lockstep {
                            lockstep_matched = true;
                        }
                    }
                } else if header_ok
                    && timestamp_ok
                    && is_lockstep
                    && payload.target_tick == tick
                    && lease.last_accepted_seq == Some(payload.command_seq)
                    && lease.last_command_seq == Some(payload.command_seq)
                {
                    lockstep_matched = true;
                }
            }
            if is_lockstep && !lockstep_matched {
                all_lockstep_ready = false;
            }
        }
        all_lockstep_ready
    }

    fn capture_hold_all(&mut self, state: &State) -> Result<(), String> {
        let measured = Command::measured(state).ok_or("invalid measured state")?;
        self.hold_joints = measured.joints;
        self.active_mask = 0;
        Ok(())
    }

    fn step_external(&mut self, state: &State) -> Result<Command, String> {
        let _ = self.poll_shm(state.tick);
        let period_ns = self.period_ns();
        let leases = &self.leases;
        let (expired_mask, _stale_mask, slots) = self.book.sample_by_age(state.tick, |token| {
            leases
                .iter()
                .find(|lease| lease.token == token)
                .map(|lease| {
                    (lease.command_max_age_ms.saturating_mul(1_000_000))
                        .div_ceil(period_ns)
                        .max(1)
                })
                .expect("every lease book entry has an external lease")
        });
        if expired_mask != 0 {
            self.leases.retain(|l| state.tick < l.expires_tick);
            self.next_generation = self.next_generation.wrapping_add(1).max(1);
        }

        let mut now_active = 0u32;
        let mut out = self.hold_joints;
        for i in 0..NUM_JOINTS {
            let bit = 1u32 << i;
            if let Some(cmd) = slots[i] {
                out[i] = cmd;
                now_active |= bit;
            } else {
                // Transition from actively driven -> stale/expired/released: capture measured pose ONCE.
                if (self.active_mask & bit) != 0
                    && state.sensors.positions[i].is_finite()
                    && state.confirmed_gains[i].valid()
                {
                    self.hold_joints[i] = JointCommand {
                        position_rad: state.sensors.positions[i],
                        gains: state.confirmed_gains[i],
                    };
                }
                out[i] = self.hold_joints[i];
            }
        }
        self.active_mask = now_active;
        Ok(Command { joints: out })
    }
}

struct ExternalShmController {
    bus: Arc<Mutex<ExternalBus>>,
}

impl Controller for ExternalShmController {
    fn init(&mut self, state: &State) -> Result<(), String> {
        self.bus.lock().unwrap().capture_hold_all(state)
    }

    fn step(&mut self, state: &State) -> Result<Command, String> {
        self.bus.lock().unwrap().step_external(state)
    }

    fn stop(&mut self) {
        self.bus.lock().unwrap().active_mask = 0;
    }
}

/// Snapshot of control-loop readiness gates evaluated before any custom mode entry or step.
#[derive(Debug, Clone, Copy)]
pub struct LoopGates {
    pub ready: bool,
    pub torque_on: bool,
    pub torque_unknown: bool,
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

/// Outcome of draining non-blocking control-plane requests at the top of a tick.
#[derive(Debug, Default, Clone, Copy)]
pub struct DrainOutcome {
    pub limp_requested: bool,
    pub torque_cut: bool,
    pub new_period: Option<Duration>,
}

/// Control-thread-only owner of [`Manager`] and custom-mode lifecycle.
pub struct ControllerHost {
    rx: Option<mpsc::Receiver<ControlRequest>>,
    manager: Manager,
    external_bus: Arc<Mutex<ExternalBus>>,
    recorder: Option<Recorder>,
    /// True whenever the robot is in a custom mode (Hold, Plugin, External).
    custom_active: bool,
    /// True after a custom mode has been entered and its native gains have not yet
    /// been restored back to the backend's normal profile.
    gains_dirty: bool,
    /// Pending restoration when leaving custom mode; blocks normal goals until cleared.
    needs_gain_restore: bool,
    /// Explicit owned mask for non-External custom modes (Hold / Plugin / test custom).
    static_owned_mask: u32,
    /// Last confirmed native gains, refreshed on handoff and updated ONLY post-apply.
    confirmed_gains: Option<[Gains; NUM_JOINTS]>,
    /// Last command captured or emitted by custom mode (used when falling back during fall/blind).
    last_command: Option<Command>,
    fall_hold: Option<Command>,
    fall_restore_pending: bool,
    handback_anchor: Option<[f64; NUM_JOINTS]>,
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
            manager: Manager::new(DEFAULT_CUSTOM_MAX_RATE_RAD_S)
                .expect("default custom slew limit is valid"),
            external_bus: Arc::new(Mutex::new(ExternalBus::new(Arc::clone(plane.state_shm())))),
            recorder: None,
            custom_active: false,
            gains_dirty: false,
            needs_gain_restore: false,
            static_owned_mask: 0,
            confirmed_gains: None,
            last_command: None,
            fall_hold: None,
            fall_restore_pending: false,
            handback_anchor: None,
            last_error: None,
            last_stop_generation: initial_stop_generation,
            last_enabled: initial_enabled,
        }
    }

    pub fn is_custom(&self) -> bool {
        self.custom_active
    }

    pub fn owned_mask(&self) -> u32 {
        if !self.custom_active {
            return 0;
        }
        if self.manager.mode() == Mode::External {
            let leased = self.external_bus.lock().unwrap().leased_mask();
            leased | self.static_owned_mask
        } else {
            self.static_owned_mask
        }
    }

    pub fn blocks_normal_goals(&self) -> bool {
        self.needs_gain_restore
    }

    /// Current effective mode for reporting.
    pub fn effective_mode(&self, gates: LoopGates) -> Mode {
        if gates.torque_unknown {
            Mode::Unknown
        } else if self.custom_active {
            self.manager.mode()
        } else if gates.ready || gates.torque_on {
            Mode::BuiltinPolicy
        } else {
            Mode::Limp
        }
    }

    /// Publish sensors and mode metadata to the read-only shared-memory state region.
    #[allow(clippy::too_many_arguments)]
    pub fn publish_state_shm<T: RobotIo>(
        &self,
        plane: &ControlPlane,
        safety: &Safety<T>,
        sensors: Option<&Sensors>,
        sensors_fresh: bool,
        t_read_ns: u64,
        command: CommandOutcome,
        gates: LoopGates,
    ) {
        let mut features = FEATURE_LOCKSTEP | FEATURE_PER_JOINT_GAINS;
        if safety.measures_velocity() {
            features |= FEATURE_MEASURES_VELOCITY;
        }
        if safety.measures_load() {
            features |= FEATURE_MEASURES_LOAD;
        }
        plane.state_shm().set_feature_flags(features);

        let Some(sensors) = sensors else {
            return;
        };
        let mut flags = 0u32;
        if gates.ready {
            flags |= STATE_FLAG_READY;
        }
        if gates.torque_on {
            flags |= STATE_FLAG_TORQUE_ON;
        }
        if gates.torque_unknown {
            flags |= STATE_FLAG_TORQUE_UNKNOWN;
        }
        if gates.fallen {
            flags |= STATE_FLAG_FALLEN;
        }
        if gates.imu_warm {
            flags |= STATE_FLAG_IMU_READY;
        }
        if sensors_fresh {
            flags |= STATE_FLAG_SENSORS_FRESH;
        }
        if self.custom_active {
            flags |= STATE_FLAG_CUSTOM_ACTIVE;
        }
        if self.custom_active
            && self.manager.mode() == Mode::External
            && self.external_bus.lock().unwrap().has_lockstep_leases()
        {
            flags |= STATE_FLAG_LOCKSTEP_WAITING;
        }
        let t_publish_ns = proto::clock::monotonic_ns();
        let mode_code = mode_to_u8(self.effective_mode(gates)) as u32;
        let payload = StateShm::build_payload(
            plane.generation(),
            gates.tick,
            t_read_ns,
            t_publish_ns,
            self.owned_mask(),
            mode_code,
            flags,
            sensors,
            command,
            safety.confirmed_joint_gains(),
        );
        plane.state_shm().publish(&payload);
    }

    /// Whether the current tick will pause for lockstep command delivery before apply.
    pub fn is_lockstep_waiting(&self) -> bool {
        self.custom_active
            && self.manager.mode() == Mode::External
            && self.external_bus.lock().unwrap().has_lockstep_leases()
    }

    /// Wait up to the bounded lockstep deadline for active lockstep leases to deliver
    /// commands for `tick`. Never delays the motor safety loop beyond `min(deadline, period/2)`.
    pub fn wait_lockstep_if_needed(&mut self, tick: u64, tick_start: Instant, period: Duration) {
        if !self.custom_active || self.manager.mode() != Mode::External {
            return;
        }
        let deadline_budget = {
            let bus = self.external_bus.lock().unwrap();
            if !bus.has_lockstep_leases() {
                return;
            }
            bus.max_lockstep_deadline().min(period / 2)
        };
        let deadline = tick_start + deadline_budget;
        loop {
            if self.external_bus.lock().unwrap().poll_shm(tick) {
                break;
            }
            let now = Instant::now();
            if now >= deadline {
                break;
            }
            let rem = deadline - now;
            if rem > Duration::from_micros(300) {
                std::thread::sleep(Duration::from_micros(150));
            } else {
                std::hint::spin_loop();
            }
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
        plane: &ControlPlane,
    ) -> bool {
        let stop_edge = stop_generation != self.last_stop_generation;
        self.last_stop_generation = stop_generation;
        let enable_falling_edge = self.last_enabled && !enabled;
        self.last_enabled = enabled;

        if force_limp {
            self.external_bus.lock().unwrap().invalidate_all();
            plane.bump_generation();
        }

        if !self.custom_active {
            if safety.confirmed_torque() == Some(false) {
                self.needs_gain_restore = false;
                self.gains_dirty = false;
                self.confirmed_gains = None;
            }
            return false;
        }

        // Homing is not torque-off. Preserve/fulfil gain restoration unless
        // the backend has actually confirmed a torque cut.
        if force_limp || !gates.ready || gates.powered_off {
            tracing::warn!(torque = ?safety.confirmed_torque(), "preempting custom controller");
            self.exit_to_builtin(safety, plane);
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
            self.exit_to_builtin(safety, plane);
            return true;
        }

        // Explicit `robot.stop` overrides active Plugin/External modes into measured Hold
        // and invalidates all external leases.
        if stop_edge && matches!(self.manager.mode(), Mode::Plugin | Mode::External) {
            tracing::warn!("robot.stop preempted active custom controller to hold");
            self.external_bus.lock().unwrap().invalidate_all();
            plane.bump_generation();
            if let (Some(sensors), Some(gains)) = (sensors, self.confirmed_gains) {
                let state = State {
                    sensors: *sensors,
                    confirmed_gains: gains,
                    tick: gates.tick,
                    dt: gates.dt,
                };
                if let Err(err) = self.manager.hold(&state) {
                    tracing::warn!(error = %err, "hold capture failed on robot.stop; dropping to limp");
                    self.abandon_custom_mode(plane);
                    self.last_error = Some(err.to_owned());
                    return true;
                }
                self.static_owned_mask = ALL_JOINTS_MASK;
                self.last_command = Command::measured(&state);
            } else {
                self.exit_to_builtin(safety, plane);
                return true;
            }
        }

        false
    }

    /// Leave custom mode when the measured pose or the confirmed gains are unusable.
    ///
    /// No handback anchor can be derived from a non-finite frame, so this clears the anchor
    /// instead of leaving one behind, and it keeps `needs_gain_restore` set so normal goals
    /// stay blocked until the native profile is restored and confirmed — a jump here would be
    /// a jump at gains nobody read back.
    fn abandon_custom_mode(&mut self, plane: &ControlPlane) {
        self.manager.limp();
        self.external_bus.lock().unwrap().invalidate_all();
        plane.bump_generation();
        self.custom_active = false;
        self.static_owned_mask = 0;
        self.last_command = None;
        self.fall_hold = None;
        self.fall_restore_pending = false;
        self.handback_anchor = None;
        self.confirmed_gains = None;
        self.needs_gain_restore = self.gains_dirty;
    }

    /// Bound normal goals from the last successfully transmitted custom goal.
    pub fn limit_handback(&self, targets: [f64; NUM_JOINTS], max_step: f64) -> ([f64; NUM_JOINTS], bool) {
        let Some(anchor) = self.handback_anchor else { return (targets, true); };
        if targets.iter().any(|value| !value.is_finite()) { return (anchor, false); }
        let mut limited = false;
        let result = std::array::from_fn(|i| {
            let delta = targets[i] - anchor[i];
            if delta.abs() > max_step { limited = true; }
            anchor[i] + delta.clamp(-max_step, max_step)
        });
        (result, !limited)
    }

    pub fn on_handback_write(&mut self, transmitted: Option<[f64; NUM_JOINTS]>, complete: bool) {
        if self.handback_anchor.is_some() {
            self.handback_anchor = if complete { None } else { transmitted };
        }
    }

    fn exit_to_builtin<T: RobotIo>(
        &mut self,
        safety: &mut Safety<T>,
        plane: &ControlPlane,
    ) {
        if self.custom_active {
            self.handback_anchor = if safety.confirmed_torque() == Some(false) {
                None
            } else {
                // The unquantized goal: a quantized anchor makes the ramp stall for any
                // configured rate whose per-tick step is smaller than half an encoder count.
                safety.last_applied_targets()
            };
        }
        self.manager.limp();
        self.external_bus.lock().unwrap().invalidate_all();
        plane.bump_generation();
        self.custom_active = false;
        self.static_owned_mask = 0;
        self.last_command = None;
        self.fall_hold = None;
        self.fall_restore_pending = false;
        self.confirmed_gains = None;
        safety.reset_custom_slew(None);
        if self.gains_dirty && safety.confirmed_torque() == Some(true) {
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
        } else if safety.confirmed_torque() == Some(false) {
            self.gains_dirty = false;
            self.needs_gain_restore = false;
        } else {
            self.needs_gain_restore = self.gains_dirty;
        }
    }

    /// Retry pending gain restoration before normal goals resume.
    pub fn service_gain_restore<T: RobotIo>(&mut self, safety: &mut Safety<T>) {
        if !self.needs_gain_restore {
            return;
        }
        match safety.confirmed_torque() {
            Some(false) => {
                self.handback_anchor = None;
                self.needs_gain_restore = false;
                self.gains_dirty = false;
                return;
            }
            None => return,
            Some(true) => {}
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
    pub fn drain_requests<T: RobotIo>(
        &mut self,
        safety: &mut Safety<T>,
        sensors: Option<&Sensors>,
        mut gates: LoopGates,
        plane: &ControlPlane,
        intents: &crate::intents::Intents,
    ) -> DrainOutcome {
        let mut outcome = DrainOutcome::default();
        for _ in 0..MAX_REQUESTS_PER_TICK {
            let Some(req) = self.rx.as_mut().and_then(|rx| rx.try_recv().ok()) else {
                break;
            };
            match req {
                ControlRequest::SetMode { request, reply } => {
                    if matches!(&request, ModeRequest::Limp) {
                        outcome.limp_requested = true;
                        // If several requests arrive in one tick, the last
                        // disarm's outcome is authoritative.
                        outcome.torque_cut = false;
                    }
                    let result = self.handle_set_mode(
                        request,
                        safety,
                        sensors,
                        gates,
                        plane,
                        intents,
                        &mut outcome.torque_cut,
                    );
                    if outcome.limp_requested {
                        gates.ready = false;
                        gates.torque_on = safety.confirmed_torque() == Some(true);
                        // Unconfirmed torque, not the disarm call's return, is what makes the
                        // published mode unknown; a confirmed cut is never reported as unknown.
                        gates.torque_unknown = safety.confirmed_torque().is_none();
                    }
                    // The RPC failure path reads this status to form its reply.
                    // Publish the result before waking that RPC task.
                    self.publish(plane, gates);
                    let _ = reply.send(result);
                }
                ControlRequest::Claim { params, reply } => {
                    let claim_outcome = self.external_bus.lock().unwrap().claim(
                        plane.state_shm().instance_id(),
                        gates.tick,
                        &params,
                    );
                    if claim_outcome.result.accepted {
                        plane.bump_generation();
                    }
                    let _ = reply.send(claim_outcome);
                }
                ControlRequest::Renew { params, reply } => {
                    let res = self.external_bus.lock().unwrap().renew(gates.tick, &params);
                    let _ = reply.send(res);
                }
                ControlRequest::Release { token, reply } => {
                    let res = self.external_bus.lock().unwrap().release(&token);
                    if res.accepted {
                        plane.bump_generation();
                    }
                    let _ = reply.send(res);
                }
                ControlRequest::ReleaseTokens { tokens } => {
                    let mut any = false;
                    let mut bus = self.external_bus.lock().unwrap();
                    for tok in tokens {
                        if bus.release(&tok).accepted {
                            any = true;
                        }
                    }
                    drop(bus);
                    if any {
                        plane.bump_generation();
                    }
                }
                ControlRequest::SetLoopRate { params, reply } => {
                    let (res, maybe_period) = self.handle_set_loop_rate(params, plane, safety.feetech_control_status().is_some());
                    if let Some(p) = maybe_period {
                        outcome.new_period = Some(p);
                    }
                    let _ = reply.send(res);
                }
                ControlRequest::RecorderStart { params, reply } => {
                    self.handle_recorder_start(params, reply);
                }
                ControlRequest::RecorderStop { reply } => {
                    self.handle_recorder_stop(reply);
                }
            }
        }
        self.publish(plane, gates);
        outcome
    }

    fn handle_set_loop_rate(
        &mut self,
        params: proto::ControllerSetLoopRateParams,
        plane: &ControlPlane,
        feetech: bool,
    ) -> (proto::ControllerLoopRateResult, Option<Duration>) {
        let current_hz = 1e9 / plane.state_shm().period_ns().max(1) as f64;
        if ![50.0, 100.0, 150.0, 200.0].contains(&params.hz) || (feetech && params.hz > 100.0) {
            return (
                proto::ControllerLoopRateResult {
                    accepted: false,
                    hz: current_hz,
                    rt_applied: false,
                    reason: Some(if feetech { "Feetech loop rate must be 50 or 100 Hz (full-read backend maximum 100 Hz)" } else { "loop rate must be one of 50, 100, 150, 200 Hz" }.into()),
                },
                None,
            );
        }
        let period = Duration::from_secs_f64(1.0 / params.hz);
        let period_ns = period.as_nanos().min(u64::MAX as u128) as u64;
        plane.state_shm().set_period_ns(period_ns);

        let mut rt_requested = false;
        let mut rt_errors: Vec<String> = Vec::new();
        if let Some(prio) = params.rt_priority {
            rt_requested = true;
            if !(1..=99).contains(&prio) {
                rt_errors.push(format!("rt_priority {prio} out of 1..=99"));
            } else {
                let param = libc::sched_param {
                    sched_priority: prio,
                };
                let rc = unsafe { libc::sched_setscheduler(0, libc::SCHED_FIFO, &param) };
                if rc != 0 {
                    rt_errors.push(format!(
                        "SCHED_FIFO(prio={prio}) failed: {}",
                        std::io::Error::last_os_error()
                    ));
                }
            }
        }
        if params.mlockall == Some(true) {
            rt_requested = true;
            let rc = unsafe { libc::mlockall(libc::MCL_CURRENT | libc::MCL_FUTURE) };
            if rc != 0 {
                rt_errors.push(format!(
                    "mlockall failed: {}",
                    std::io::Error::last_os_error()
                ));
            }
        }
        let rt_applied = rt_requested && rt_errors.is_empty();
        let reason = if rt_errors.is_empty() {
            None
        } else {
            Some(rt_errors.join("; "))
        };
        (
            proto::ControllerLoopRateResult {
                accepted: true,
                hz: params.hz,
                rt_applied,
                reason,
            },
            Some(period),
        )
    }

    fn handle_recorder_start(
        &mut self,
        params: proto::ControllerRecorderStartParams,
        reply: oneshot::Sender<proto::ControllerRecorderResult>,
    ) {
        if self.recorder.as_ref().is_some_and(Recorder::finished) {
            self.recorder = None;
        }
        if let Some(existing) = &self.recorder {
            let _ = reply.send(proto::ControllerRecorderResult {
                accepted: false,
                active: !existing.stopping(),
                path: Some(existing.path().to_string_lossy().into_owned()),
                written: existing.written(),
                overruns: existing.overruns(),
                reason: Some("recorder is running or stopping; wait for it to close".into()),
            });
            return;
        }
        let path = PathBuf::from(&params.path);
        let cap = params.capacity.unwrap_or(DEFAULT_RECORDER_CAPACITY);
        match Recorder::start(path, cap, reply) {
            Ok(rec) => self.recorder = Some(rec),
            Err(e) => tracing::error!(error = %e, "failed to spawn recorder writer"),
        }
    }

    fn handle_recorder_stop(&mut self, reply: oneshot::Sender<proto::ControllerRecorderResult>) {
        if let Some(rec) = self.recorder.as_mut() {
            if rec.stopping() {
                let _ = reply.send(proto::ControllerRecorderResult {
                    accepted: false,
                    active: false,
                    path: Some(rec.path().to_string_lossy().into_owned()),
                    written: rec.written(),
                    overruns: rec.overruns(),
                    reason: Some("recorder is still stopping".into()),
                });
            } else {
                rec.stop(reply);
            }
        } else {
            let _ = reply.send(proto::ControllerRecorderResult {
                accepted: true,
                active: false,
                path: None,
                written: 0,
                overruns: 0,
                reason: None,
            });
        }
    }

    /// Record one completed control tick into the non-blocking binary recorder if active.
    #[allow(clippy::too_many_arguments)]
    pub fn record_tick<T: RobotIo>(
        &self,
        safety: &Safety<T>,
        sensors: Option<&Sensors>,
        sensors_fresh: bool,
        t_read_ns: u64,
        command: CommandOutcome,
        gates: LoopGates,
    ) {
        let Some(rec) = &self.recorder else {
            return;
        };
        let Some(sensors) = sensors else {
            return;
        };
        let mut flags = 0u32;
        if gates.ready {
            flags |= STATE_FLAG_READY;
        }
        if gates.torque_on {
            flags |= STATE_FLAG_TORQUE_ON;
        }
        if gates.torque_unknown {
            flags |= STATE_FLAG_TORQUE_UNKNOWN;
        }
        if gates.fallen {
            flags |= STATE_FLAG_FALLEN;
        }
        if gates.imu_warm {
            flags |= STATE_FLAG_IMU_READY;
        }
        if sensors_fresh {
            flags |= STATE_FLAG_SENSORS_FRESH;
        }
        if self.custom_active {
            flags |= STATE_FLAG_CUSTOM_ACTIVE;
        }
        let t_recv_ns = self.external_bus.lock().unwrap().last_recv_ns;
        let mode_code = mode_to_u8(self.effective_mode(gates)) as u32;
        rec.record(Record::build(
            gates.tick,
            t_read_ns,
            t_recv_ns,
            mode_code,
            self.owned_mask(),
            flags,
            sensors,
            command,
            safety.confirmed_joint_gains(),
        ));
    }

    fn handle_set_mode<T: RobotIo>(
        &mut self,
        request: ModeRequest,
        safety: &mut Safety<T>,
        sensors: Option<&Sensors>,
        gates: LoopGates,
        plane: &ControlPlane,
        intents: &crate::intents::Intents,
        torque_cut: &mut bool,
    ) -> Result<ModeStatus, String> {
        match request {
            ModeRequest::Limp => {
                // Clear the same policy enable intent as robot.relax, even on a bus error.
                intents.begin_relax_now();
                // Drop custom authority *before* touching torque: a failed disarm must not
                // leave the old controller stepping a robot that is being disarmed, not even
                // for the one tick before `!gates.ready` would preempt it.
                self.manager.limp();
                self.external_bus.lock().unwrap().invalidate_all();
                plane.bump_generation();
                self.custom_active = false;
                self.static_owned_mask = 0;
                self.confirmed_gains = None;
                self.last_command = None;
                self.fall_hold = None;
                self.fall_restore_pending = false;
                self.handback_anchor = None;
                self.gains_dirty = false;
                self.needs_gain_restore = false;
                safety.reset_custom_slew(None);
                self.last_error = None;
                let disarm = safety.set_torque(false).err().map(|e| e.to_string());
                // The readback, not the call's own result, decides what may be claimed:
                // after a successful torque-off a lost register-48 restoration is still a
                // limp robot, and reporting it as unknown would hide that from the operator.
                if safety.confirmed_torque() == Some(false) {
                    if let Some(e) = disarm {
                        tracing::warn!(
                            error = %e,
                            "torque off confirmed, but leaving custom mode did not finish cleanly"
                        );
                        self.last_error =
                            Some(format!("torque off confirmed; disarm reported: {e}"));
                    }
                    *torque_cut = true;
                    Ok(ModeStatus {
                        mode: Mode::Limp,
                        custom_active: false,
                        owned_mask: 0,
                        last_error: self.last_error.clone(),
                    })
                } else {
                    Err(match disarm {
                        Some(e) => format!("failed to disable torque: {e}"),
                        None => "failed to disable torque: state unconfirmed".to_owned(),
                    })
                }
            }
            ModeRequest::BuiltinPolicy => {
                self.exit_to_builtin(safety, plane);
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
                let (state, restore_owed) = self.prepare_custom_handoff(safety, sensors, gates)?;
                let mut replacement = Manager::new(safety.custom_max_rate_rad_s()).map_err(|e| e.to_owned())?;
                replacement.hold(&state).map_err(|e| e.to_owned())?;
                self.manager.limp();
                self.manager = replacement;
                self.external_bus.lock().unwrap().invalidate_all();
                safety.reset_custom_slew(Some(state.sensors.positions));
                self.custom_active = true;
                self.handback_anchor = None;
                self.gains_dirty = true;
                self.needs_gain_restore = restore_owed;
                self.static_owned_mask = ALL_JOINTS_MASK;
                self.confirmed_gains = Some(state.confirmed_gains);
                self.last_command = Command::measured(&state);
                self.last_error = None;
                plane.bump_generation();
                Ok(ModeStatus {
                    mode: Mode::Hold,
                    custom_active: true,
                    owned_mask: self.owned_mask(),
                    last_error: None,
                })
            }
            ModeRequest::External {
                max_rate_rad_s,
                sync_mode,
            } => {
                let limit = max_rate_rad_s.unwrap_or_else(|| safety.custom_max_rate_rad_s());
                if !limit.is_finite() || limit <= 0.0 {
                    return Err("max_rate_rad_s must be positive and finite".into());
                }
                let (state, restore_owed) = self.prepare_custom_handoff(safety, sensors, gates)?;
                let mut replacement = Manager::new(limit.min(safety.custom_max_rate_rad_s())).map_err(|e| e.to_owned())?;
                let ctrl = Box::new(ExternalShmController { bus: Arc::clone(&self.external_bus) });
                replacement.select(Mode::External, ctrl, &state)?;
                self.manager.limp();
                self.manager = replacement;
                if let Some(sync) = sync_mode {
                    let mut bus = self.external_bus.lock().unwrap();
                    bus.default_sync_mode = sync;
                    for lease in &mut bus.leases { lease.sync_mode = sync; }
                }
                safety.reset_custom_slew(Some(state.sensors.positions));
                self.custom_active = true;
                self.handback_anchor = None;
                self.gains_dirty = true;
                self.needs_gain_restore = restore_owed;
                self.static_owned_mask = 0;
                self.confirmed_gains = Some(state.confirmed_gains);
                self.last_command = Command::measured(&state);
                self.last_error = None;
                plane.bump_generation();
                Ok(ModeStatus {
                    mode: Mode::External,
                    custom_active: true,
                    owned_mask: self.owned_mask(),
                    last_error: None,
                })
            }
            ModeRequest::Custom {
                mode,
                controller,
                owned_mask,
                max_rate_rad_s,
            } => {
                if !matches!(mode, Mode::Plugin | Mode::External) {
                    return Err("custom controller requires Plugin or External mode".into());
                }
                let limit = max_rate_rad_s.unwrap_or_else(|| safety.custom_max_rate_rad_s());
                if !limit.is_finite() || limit <= 0.0 {
                    return Err("max_rate_rad_s must be positive and finite".into());
                }
                let (state, restore_owed) = self.prepare_custom_handoff(safety, sensors, gates)?;
                let mut replacement = Manager::new(limit.min(safety.custom_max_rate_rad_s())).map_err(|e| e.to_owned())?;
                replacement.select(mode, controller, &state)?;
                self.manager.limp();
                self.manager = replacement;
                if mode == Mode::Plugin {
                    self.external_bus.lock().unwrap().invalidate_all();
                }
                safety.reset_custom_slew(Some(state.sensors.positions));
                self.custom_active = true;
                self.handback_anchor = None;
                self.gains_dirty = true;
                self.needs_gain_restore = restore_owed;
                self.static_owned_mask = owned_mask & ALL_JOINTS_MASK;
                self.confirmed_gains = Some(state.confirmed_gains);
                self.last_command = Command::measured(&state);
                self.last_error = None;
                plane.bump_generation();
                Ok(ModeStatus {
                    mode,
                    custom_active: true,
                    owned_mask: self.owned_mask(),
                    last_error: None,
                })
            }
        }
    }

    /// Prepare the measured pose and confirmed gains a new custom controller starts from.
    ///
    /// The returned flag reports whether the native gain profile is still unconfirmed after
    /// a fall interrupted its restoration; the caller must keep normal/custom goals blocked
    /// until it is, instead of driving at gains nobody has read back.
    fn prepare_custom_handoff<T: RobotIo>(
        &mut self,
        safety: &mut Safety<T>,
        sensors: Option<&Sensors>,
        gates: LoopGates,
    ) -> Result<(State, bool), String> {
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
        // A fall can leave an unconfirmed gain restoration plus the pose it captured. The
        // controller just accepted supersedes that hold: clear it, or this tick's
        // `step_custom` commands the old fall pose and `restore_after_fall`'s
        // `manager.hold()` replaces the controller the client was just told about.
        // Discharge the restoration here (best effort) and, when the backend cannot
        // confirm it, keep every goal blocked through `needs_gain_restore` until it does.
        let mut restore_owed = false;
        if self.fall_restore_pending {
            restore_owed = safety.restore_joint_gains().is_err();
            self.fall_hold = None;
            self.fall_restore_pending = false;
        }
        let confirmed_gains = safety
            .read_joint_gains()
            .map_err(|e| format!("cannot confirm native joint gains for handoff: {e}"))?;
        Ok((
            State {
                sensors,
                confirmed_gains,
                tick: gates.tick,
                dt: gates.dt,
            },
            restore_owed,
        ))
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
                if gates.fallen || self.fall_restore_pending {
                    if self.fall_hold.is_none() {
                        let state = State { sensors: *sensors, confirmed_gains, tick: gates.tick, dt: gates.dt };
                        if let Some(command) = Command::measured(&state) {
                            self.manager.hold(&state).expect("measured state already validated");
                            self.external_bus.lock().unwrap().invalidate_all();
                            plane.bump_generation();
                            self.static_owned_mask = ALL_JOINTS_MASK;
                            self.fall_hold = Some(command);
                            self.last_command = Some(command);
                            self.fall_restore_pending = true;
                        }
                    }
                    let command = self.fall_hold;
                    CustomStep {
                        targets: command.map(|c| c.joints.map(|j| j.position_rad)).unwrap_or(hold),
                        command,
                        moving: false,
                        label: Cow::Borrowed("custom_fall_hold"),
                    }
                } else {
                    self.fall_hold = None;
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
                            self.abandon_custom_mode(plane);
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
                                self.abandon_custom_mode(plane);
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
            _ => CustomStep {
                targets: hold,
                command: None,
                moving: false,
                label: Cow::Borrowed("custom_blind_hold"),
            },
        };
        self.publish(plane, gates);
        result
    }

    pub fn fall_restore_pending(&self) -> bool { self.fall_restore_pending }

    /// The captured fall goal must reach the bus before restoring native gains.
    pub fn restore_after_fall<T: RobotIo>(&mut self, safety: &mut Safety<T>, gates: LoopGates) {
        if !self.fall_restore_pending { return; }
        let Some(command) = self.fall_hold else { return; };
        let result = safety.restore_joint_gains().and_then(|()| safety.read_joint_gains());
        match result {
            Ok(gains) => {
                let mut sensors = Sensors::default();
                sensors.positions = command.joints.map(|j| j.position_rad);
                let state = State { sensors, confirmed_gains: gains, tick: gates.tick, dt: gates.dt };
                if self.manager.hold(&state).is_ok() {
                    self.fall_hold = Command::measured(&state);
                    self.last_command = self.fall_hold;
                    self.confirmed_gains = Some(gains);
                    self.gains_dirty = false;
                    self.fall_restore_pending = false;
                    safety.reset_custom_slew(Some(sensors.positions));
                }
            }
            Err(e) => {
                self.last_error = Some(format!("fall gain restoration failed: {e}"));
            }
        }
    }

    /// Confirm custom gains only after [`Safety::apply_custom`] succeeds without
    /// a fall gate.
    pub fn on_custom_apply_ok(&mut self, cmd: &Command, fall_gated: bool, transmitted: [f64; NUM_JOINTS]) {
        self.manager.anchor_output(transmitted);
        if let Some(last) = self.last_command.as_mut() {
            for (j, position) in last.joints.iter_mut().zip(transmitted) { j.position_rad = position; }
        }
        if !fall_gated {
            self.confirmed_gains = Some(cmd.joints.map(|j| j.gains));
        }
    }

    pub fn requested_targets(&self) -> Option<[f64; NUM_JOINTS]> {
        self.manager.requested_command().map(|cmd| cmd.joints.map(|j| j.position_rad))
    }

    pub fn on_custom_apply_err(&mut self, err: &str, anchor: Option<[f64; NUM_JOINTS]>) {
        if let Some(anchor) = anchor {
            self.manager.anchor_output(anchor);
            if let Some(last) = self.last_command.as_mut() {
                for (j, position) in last.joints.iter_mut().zip(anchor) { j.position_rad = position; }
            }
        }
        self.last_error = Some(err.to_owned());
    }

    pub fn publish(&self, plane: &ControlPlane, gates: LoopGates) {
        plane.publish_status(
            self.effective_mode(gates),
            self.owned_mask(),
            self.last_error.as_deref(),
        );
    }
}
