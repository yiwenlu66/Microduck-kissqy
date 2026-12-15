// Modified 2026-10 by fanhao375 (microduck-replica): trunk IMU module over I2C; optional servo P/D/torque-limit file; BNO08x gyro-integrated attitude; see IMU-MODULE.md at the repository root.
//! `robotd` — the robot control daemon.
//!
//! The 50 Hz control loop, the `robot.*` socket, and the health the updater gates on
//! (`docs/design/robotd-design.md` §1.4, §3.4).
//!
//! **Health is why the daemon has the shape it does.** The updater's auto-rollback is only
//! meaningful if `robot.health` means something, and it used to mean "the loop ticked once" —
//! so every rollback was tested against a placeholder. It now means **the loop is meeting its
//! deadline**: a loop running at 60% of target is alive, answers every request, and is badly
//! broken.
//!
//! Holding the pose with no policy (`policy.enabled = false`) stays the right thing to be doing
//! while someone deliberately breaks releases at a bench: the bus sees the real load at the
//! real rate, and nothing falls over when a bad build lands.
//!
//! Every method must be answerable *while the robot is in a bad state*,
//! since that is exactly when it is asked. So the IPC side reads atomics the control loop
//! publishes and never calls into the loop — a wedged loop reports itself unhealthy rather
//! than hanging the caller.

mod chorale;
mod communication_stats;
mod control;
mod controller_host;
mod command_outcome;
mod policy_clock;
mod feetech_commissioning;
mod feetech_read_only;
mod home_start;
mod intents;
mod params;
mod process_safety;
mod raw_codec;
mod raw_stream;
mod recorder;
mod roller;
mod selftrained_profile;
mod service_client;
mod shm;
mod soc;
mod sound;
mod telemetry_geometry;
mod telemetry_system;
mod theremin;
mod trunk_imu_i2c;
mod trunk_imu_raw_log;

use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU8, AtomicU32, AtomicU64, Ordering};
use std::time::{Duration, Instant};

use arc_swap::{ArcSwap, ArcSwapOption};
use clap::{Parser, Subcommand};
#[cfg(test)]
use duck_control::DEFAULT_POSITION;
use duck_control::fall::{FallPredictor, FallPredictorConfig};
use duck_control::io::RobotIo;
use duck_control::obs::{BodyPose, Command as PolicyCommand};
use duck_control::policy::{DEFAULT_STANDING_THRESHOLD, Policy, PolicyError, PolicyPaths};
use duck_control::safety::{Safety, SafetyConfig};
use duck_control::trunk_imu::{HostImu, TrunkImuKind};
use duck_control::{FakeIo, NUM_JOINTS};
use duck_ipc_proto as proto;
use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader};
use tokio::net::{UnixListener, UnixStream};

use control::{Controller, Driving, SkillTuning, Tuning};
use intents::Intents;
use params::{Mode, Params, Slot};

/// What to do when the shutdown sequence completes. Injected so the tests can observe the
/// call instead of powering off the machine running them.
type PowerOff = Arc<dyn Fn() + Send + Sync>;

/// Model API version this build implements (`updater-design.md` §5.5). Bump when the
/// sensor-input / actuator-output contract a model sees changes.
// API 2 adds explicit recurrent state; API 1 feed-forward models remain supported.
const MODEL_API: u32 = 2;

/// Socket mode. Same reasoning as `updaterd`'s: the group decides who may ask.
const SOCKET_MODE: u32 = 0o660;

const MAX_LINE: usize = 64 * 1024;

/// How often the loop logs a summary at `info`.
///
/// Per-tick logging would be ~4.3M lines a day at 50 Hz. That is not merely noise: under a
/// journal size cap it is what *evicts* the logs support needs.
const LOOP_SUMMARY_INTERVAL: Duration = Duration::from_secs(300);

/// How often an *isolated* dropped bus transaction is worth a line.
///
/// One drop is ordinary on a serial bus and a run of them is a fault, so the loop logs the first
/// of a run and every tenth after it. That rule reads `consecutive_errors`, which resets on the
/// next good read — so it never fired on the case a board actually produces: one drop, one good
/// read, one drop, at about a hertz, forever `consecutive=1`. Every one of them was logged.
///
/// Which is the failure [`LOOP_SUMMARY_INTERVAL`] exists to prevent, arriving by another door: a
/// journal under a size cap, filled with the most ordinary event the robot has, evicting the
/// history somebody will need — and, since `duckctl logs` reads that journal over a radio, forty
/// lines of it saying nothing else.
///
/// So an isolated drop gets one line a minute, carrying how many it stands for. A *run* is not
/// rate-limited: that is the spasm, and it stays as loud as it was.
const BUS_DROP_QUIET: Duration = Duration::from_secs(60);

/// How fast the beak follows the vowel being sung, as a time constant.
///
/// A vowel is a step — `ah` opens the mouth to 0.90 and `mm` to 0.02 — and a servo asked to jump
/// between them on a 20 ms tick twitches rather than sings. This is roughly how fast a jaw moves.
const CHORALE_MOUTH_TAU_S: f64 = 0.09;

/// How far a subscriber may fall behind before it starts losing frames.
///
/// Five seconds at 50 Hz. State is advisory: a client that cannot keep up gets a gap, never
/// backpressure onto the control loop. Same rule the updater applies to progress.
const STATE_BUFFER: usize = 256;

/// Window over which the achieved rate is measured, and therefore how quickly a degraded
/// loop becomes visible to the health gate. Doubles as the slow-sensor sampling interval
/// ([`publish_slow_sensors`]).
const RATE_WINDOW: Duration = Duration::from_secs(1);

/// How long the ramp to the home pose takes when the policy is first enabled.
///
/// The same two seconds `robotd init` uses, and for the same reason: fast enough that nobody wonders
/// whether the button did anything, slow enough that a robot going from limp to standing does not
/// snap. Not a parameter yet — one number with no evidence that anyone wants a different one.
const HOME_RAMP: Duration = Duration::from_secs(2);
/// Smoothing on the reported battery voltage. At one sample per [`RATE_WINDOW`] this is a
/// ~10 s time constant, which is what makes the number readable: the raw voltage sags
/// several tenths of a volt on every step and recovers between them, so an unsmoothed
/// reading swings while the pack is doing nothing unusual. Borrowed, with the figure, from
/// `microduck_runtime`.
const BATTERY_EMA_ALPHA: f64 = 0.1;

/// How long the shutdown sit gets before torque is cut and the machine powers off, when no
/// controller is there to say. The sitstand descent is a deliberate ~2 s glide; the prototype
/// gives it four seconds, and a running controller derives the same from the set's `ramp_s`
/// (`Controller::shutdown_sit_secs`).
const SHUTDOWN_SIT: Duration = Duration::from_secs(4);

/// How many consecutive failed bus reads the policy may drive through on the last good
/// sample before it stops.
///
/// **One dropped Dynamixel transaction is ordinary** — `robotd` says so itself when it logs
/// one — and it must therefore be *invisible*. It was not: a failed read used to stop the
/// policy for that tick, which commanded the hold pose and reset the controller, so every
/// ordinary dropped read produced a visible twitch. Measured on a bench robot at ~8 drops a
/// minute with a monitor attached, which is exactly the reported "random tiny spasms".
///
/// Coasting is safe because the observation is *already* a tick old by construction: at
/// 50 Hz the policy is trained on data of exactly this age, and a second tick of it is
/// inside that. Three ticks (60 ms) covers a drop, a retry and a slow tick; past that the
/// robot genuinely cannot see, and holding still is the honest answer.
const COAST_TICKS: u32 = 3;

/// How long driving must have been interrupted before the controller is reset.
///
/// The reset zeroes the action history the policy observes and drops the low-pass anchor,
/// which is right after a real pause and is itself a discontinuity after a 20 ms hiccup —
/// the very jolt it exists to prevent.
const RESET_AFTER_PAUSE: Duration = Duration::from_millis(200);

/// Mean leg-joint deviation from the home pose above which a boot counts as seated —
/// hips and knees folded far from standing. The prototype's threshold.
const SEATED_BOOT_RAD: f64 = 0.30;

/// Where the limp-fall sequence is (`[safety] limp_fall`).
///
/// The daemon's only answer to a fall, and it runs *during* one rather than after it: the
/// trigger is [`duck_control::fall::FallPredictor`], not the `fallen` verdict, because a
/// verdict that waits for the robot to be down cannot make it soft before it lands.
///
/// The verdict is still tracked and published throughout — it just does not gate anything.
#[derive(Debug, Clone, Copy, PartialEq)]
enum LimpFall {
    Idle,
    /// Gains at `gain_limp`, joints commanded to wherever they already are — the softest
    /// thing the servos can do short of cutting torque, which would drop the head on the
    /// floor and lose the pose the next phase ramps from.
    Limp {
        since: Instant,
        landing: Landing,
    },
    /// Ramping from where the robot landed back to the standing pose, so the standing
    /// policy starts from the still, known posture it stands up from cleanly.
    Posing {
        from: [f64; NUM_JOINTS],
        since: Instant,
    },
}

/// Watching a limping robot for the moment it stops moving.
///
/// The end of the limp is read from the gyro rather than timed, because the falls are not
/// all the same length: a stumble is over in a few hundred milliseconds and a topple off a
/// table takes most of a second, and ending the limp early is landing stiff after all.
/// Debounced, because a tumbling robot passes through instants of near-zero rate on its
/// way over — one quiet sample is not a landing.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
struct Landing {
    still_for: Duration,
}

impl Landing {
    /// One tick. `rate` is the gyro magnitude in rad/s, or `None` for a tick with no fresh
    /// sample — which resets rather than accumulates: a robot nobody can read is not a
    /// robot anybody has seen go still.
    fn observe(&mut self, rate: Option<f64>, period: Duration, below: f64, held: Duration) -> bool {
        self.still_for = match rate {
            Some(rate) if rate < below => self.still_for.saturating_add(period),
            _ => Duration::ZERO,
        };
        self.still_for >= held
    }
}

impl LimpFall {
    /// The interpolated pose target for this tick, or `None` once the ramp is done.
    ///
    /// The same linear shape as [`Bringup::homing_target`], and separate from it on
    /// purpose: that ramp is bring-up from limp at the policy gain over a fixed two
    /// seconds, this one is a landed robot being put back into shape, and both its
    /// duration and its gain are tunable because both depend on how the robot lands.
    fn pose_target(&self, now: Instant, over: Duration) -> Option<[f64; NUM_JOINTS]> {
        let LimpFall::Posing { from, since } = self else {
            return None;
        };
        let t = now.duration_since(*since).as_secs_f64() / over.as_secs_f64();
        if t >= 1.0 {
            return None;
        }
        let mut target = [0.0; NUM_JOINTS];
        for (i, slot) in target.iter_mut().enumerate() {
            *slot = from[i] + (duck_control::deployment::home()[i] - from[i]) * t;
        }
        Some(target)
    }
}

#[derive(Parser, Debug)]
#[command(name = "robotd", about = "Robot control daemon", version)]
struct Args {
    /// Socket to serve the `robot.*` API on. `updaterd --robot-socket` must match.
    #[arg(long, default_value = "/run/robotd.sock")]
    socket: PathBuf,

    /// Params file. Defaults to `/etc/robot/robotd.toml`, which may be absent — an
    /// unprovisioned board comes up on defaults. A path given here must exist.
    #[arg(long)]
    params: Option<PathBuf>,

    /// Serial port override, for a board wired differently from the shipped default.
    #[arg(long)]
    port: Option<String>,

    /// Run against a robot made of nothing. For laptop development and tests, and for the cases
    /// `--sim` does not cover: no physics, no falling over, positions that echo back perfectly.
    #[arg(long)]
    fake: bool,

    /// Run against a robot in MuJoCo, at `host:port`.
    ///
    /// **The same daemon, a simulated body.** Everything above `duck_control::io::RobotIo` — the
    /// loop, the policy, safety, fall detection, odometry, kinematics, every IPC call — is the code
    /// that runs on a robot, unchanged and unable to tell. `duck_control::sim` has the protocol and
    /// the reasons for its shape; `docs/design/simulation.md` has what it is and is not a twin of.
    ///
    /// Nothing is connected until the first tick, and a simulator that goes away is retried on
    /// every tick after — restarting MuJoCo must not mean restarting the duck.
    #[arg(long, conflicts_with = "fake")]
    sim: Option<String>,

    /// Do not load a policy: run the loop and hold the startup pose.
    ///
    /// Distinct from a policy that failed to load, which is unhealthy. This is the
    /// configuration to use when the thing under test is the updater rather than the gait —
    /// nothing falls over when a deliberately broken release lands.
    #[arg(long)]
    no_policy: bool,

    /// Read raw Feetech/FT5 telemetry inside robotd. Blocks ALL motor writes and intents.
    #[arg(long, conflicts_with = "fake")]
    read_only: bool,

    /// Commission HD1910 joints through this service's socket and single bus owner.
    #[arg(long, conflicts_with_all = ["fake", "read_only"])]
    commissioning: bool,

    /// Report unhealthy. For exercising the updater's rollback path on a bench robot
    /// without having to break a real build.
    #[arg(long)]
    unhealthy: bool,

    /// Report that it is not safe to restart, as if the robot were moving.
    #[arg(long)]
    busy: bool,

    #[command(subcommand)]
    command: Option<Command>,
}

#[derive(Subcommand, Debug)]
enum Command {
    /// Report the installed R17 adapter identity without opening a bus or socket.
    DeploymentInfo,
    /// Validate a deployment ONNX with the same loader, without opening a bus or socket.
    ValidatePolicy { path: PathBuf },
    /// Print the running daemon's native bus report over its socket. Does not open a UART.
    BusStatus,
    /// Position, centre and calibrate joints through the running commissioning service.
    Bus {
        #[command(subcommand)]
        command: feetech_commissioning::BusCommand,
    },
    /// Enable the configured policy through the running service; no UART is opened here.
    EnablePolicy,
    /// Disable policy motion through the running service (return to home).
    DisablePolicy,
    /// Release all joints through the running motion service.
    Relax,
    /// Enable torque and move to the home pose, then exit.
    ///
    /// Explicit, and separate from running the daemon, because the control loop must never
    /// move the robot on its own: `robotd` restarting during an update would otherwise make
    /// a standing robot lurch, which is both a fall risk and a confounder when the thing
    /// under test is the updater.
    Init {
        #[arg(long, default_value = "2s", value_parser = parse_duration)]
        duration: Duration,
    },
}

fn parse_duration(raw: &str) -> Result<Duration, String> {
    let (value, scale) = match raw.strip_suffix("ms") {
        Some(v) => (v, 1u64),
        None => match raw.strip_suffix('s') {
            Some(v) => (v, 1000),
            None => (raw, 1000),
        },
    };
    value
        .parse::<u64>()
        .map(|n| Duration::from_millis(n * scale))
        .map_err(|_| format!("expected e.g. 500ms or 2s, got {raw:?}"))
}

/// What the control loop publishes about itself.
///
/// Atomics rather than a mutex on purpose: the IPC side must never be able to block on the
/// control loop. A robot whose loop is wedged still has to be able to say "I am not
/// healthy" — if answering required the loop's lock, the one situation where `updaterd`
/// needs an answer is the situation it would hang in.
/// [`Mode`] as the byte [`RobotState::mode`] holds, and back.
///
/// Two tiny functions rather than a numeric cast, so the mapping is written down once: a mode
/// added later gets a code here and nowhere else, and an unknown byte reads as walking rather
/// than panicking on the IPC thread.
fn mode_code(mode: Mode) -> u8 {
    match mode {
        Mode::Walk => 0,
        Mode::Roller => 1,
    }
}

fn mode_of(code: u8) -> Mode {
    match code {
        roller::CROUCH_CODE | roller::SPIN_CODE => Mode::Roller,
        _ => Mode::Walk,
    }
}

/// The policy file names for one mode, as a set.
///
/// `None` in a skill slot doubles as "this robot cannot do that", which is what lets `dispatch`
/// refuse a `robot.do` for a skill this mode has no network for instead of queueing a request the
/// loop will drop — and roller mode is exactly that case: no standing network, a crouch where the
/// ground pick was.
#[derive(Debug, Clone, Default)]
struct PolicyNames {
    walk: Option<String>,
    stand: Option<String>,
    sitstand: Option<String>,
    ground_pick: Option<String>,
    /// The configurable one-shots this robot has, in priority order — the names a client may
    /// ask for, and the answer to "what can this robot do".
    skills: Vec<String>,
}

impl PolicyNames {
    /// The names for `policy`, or all-`None` when no policy is wanted.
    fn of(policy: &params::ResolvedPolicy) -> Self {
        if !policy.enabled {
            return Self::default();
        }
        let name = |path: &Option<std::path::PathBuf>| path.as_deref().and_then(file_name);
        Self {
            walk: file_name(&policy.walk),
            stand: name(&policy.stand),
            sitstand: name(&policy.sitstand),
            ground_pick: name(&policy.ground_pick),
            skills: policy.skills.iter().map(|s| s.name.clone()).collect(),
        }
    }
}

/// Why a slot is not running what was asked of it, for as long as that stays true.
///
/// A `Vec` rather than seven fields or a map: it is empty on nearly every robot, at most seven
/// long, and the linear scan is over a list shorter than the branch predictor's memory.
#[derive(Debug, Default, Clone)]
struct SlotErrors(Vec<(Slot, String)>);

impl SlotErrors {
    fn get(&self, slot: Slot) -> Option<&str> {
        self.0
            .iter()
            .find(|(s, _)| *s == slot)
            .map(|(_, reason)| reason.as_str())
    }

    fn set(&mut self, slot: Slot, reason: String) {
        self.clear(slot);
        self.0.push((slot, reason));
    }

    fn clear(&mut self, slot: Slot) {
        self.0.retain(|(s, _)| *s != slot);
    }
}

/// Where a policy file came from, for `robot.policies`.
///
/// Three origins, and the path is enough to tell them apart because the path is *made* of the
/// answer: the official set lives in its own directory, and a fetched policy lands under
/// `<library>/<org>/<name>/<revision>/`, so the org that published it is a path component. A
/// file anywhere else is one somebody put there by hand.
///
/// **Not a security boundary**, and nothing here pretends otherwise. Someone who can edit
/// `robotd.toml` can point a slot at a directory named to look official, and someone who can do
/// that can run whatever they like anyway. What stands between a bad policy and a broken robot
/// is the safety layer and the shape gate, not this label
/// (`docs/design/policy-channel-design.md` §2). This is here so a person can see what they are
/// running.
fn origin_of(path: &std::path::Path) -> &'static str {
    if path.starts_with(params::POLICY_DIR) {
        return "official";
    }
    if let Ok(rest) = path.strip_prefix(params::POLICY_LIBRARY)
        && let Some(org) = rest.components().next()
    {
        return if org.as_os_str() == OFFICIAL_ORG {
            "official"
        } else {
            "community"
        };
    }
    "local"
}

/// The org whose policies are official. One constant, matching `updater::policy::OFFICIAL_ORG`:
/// a robot that can be *told* which org to trust has a badge that means nothing.
const OFFICIAL_ORG: &str = "pollen-robotics";

/// The per-slot answer to `robot.policies`: what is loaded, from where, and why not.
///
/// Derived rather than stored, from the three things that between them decide it — what config
/// says, what that resolved to, and what failed. Storing it instead would be a fourth place for
/// the same fact, updated from three.
fn slot_report(
    policy_params: &params::PolicyParams,
    cfg: &params::ResolvedPolicy,
    errors: &SlotErrors,
) -> Vec<proto::PolicySlot> {
    Slot::ALL
        .into_iter()
        .map(|slot| {
            let path = cfg.slot(slot);
            proto::PolicySlot {
                slot: slot.as_str().to_owned(),
                path: path.map(|p| p.display().to_string()),
                origin: path.map(|p| origin_of(p).to_owned()),
                overridden: policy_params.slot(slot).is_some(),
                error: errors.get(slot).map(str::to_owned),
            }
        })
        .collect()
}

/// Drop any *overridden* slot whose file will not load, before the controller is built.
///
/// The sharp edge of `robotctl policy load` writing config: a file that loaded when it was tried
/// can be gone by the next boot — deleted, on a wiped library, on a reflashed board whose config
/// was restored. Without this the daemon reports unhealthy on every start, and `updaterd`'s
/// health gate then rolls back daemon releases for a reason no release caused: an update loop
/// over a missing file no update could have supplied.
///
/// So an override that will not load costs its slot and nothing else. The slot falls back to the
/// mode's default, the reason is recorded, and health reports **degraded** — the state for a
/// fault that belongs to the board rather than to the release being gated, where reverting the
/// daemon cannot help and only churns the boot counter.
///
/// **Only overrides.** An official path that will not load is a broken bundle and must reach the
/// health gate as unhealthy, which is exactly what rolls it back.
///
/// **And only faults that name a file.** A missing ONNX Runtime fails every path equally; taking
/// it as evidence against each override in turn would silently strip a board's whole
/// configuration because a dylib was not installed. `docs/design/policy-channel-design.md` §5.
fn drop_unloadable_overrides(policy_params: &mut params::PolicyParams, errors: &mut SlotErrors) {
    drop_unloadable_overrides_with(policy_params, errors, duck_control::policy::validate)
}

/// [`drop_unloadable_overrides`] with the check injected, so its two rules can be tested on a
/// machine that has no ONNX Runtime — which is every machine this repository's tests run on, and
/// is itself one of the cases the rules are about.
fn drop_unloadable_overrides_with(
    policy_params: &mut params::PolicyParams,
    errors: &mut SlotErrors,
    validate: impl Fn(&std::path::Path) -> Result<(), PolicyError>,
) {
    if !policy_params.enabled {
        return;
    }
    if policy_params.custom_only {
        for slot in Slot::ALL {
            let cfg = policy_params.resolved();
            let Some(path) = cfg.slot(slot) else {
                continue;
            };
            let result = if !path.with_file_name("deployment-contract.json").is_file() {
                Err(PolicyError::Inference(
                    "self-trained-only mode requires an exported deployment contract".into(),
                ))
            } else {
                validate(path)
            };
            if let Err(error) = result {
                errors.set(slot, error.to_string());
                if slot == Slot::Walk {
                    policy_params.enabled = false;
                } else {
                    policy_params.set_slot(slot, Some("none".into()));
                }
            }
        }
        return;
    }
    // A `walk = "none"` already in the file, from a `policy load walk none` this daemon used to
    // accept. `resolved` now falls back rather than panicking, so the robot walks — but it walks
    // with something the config does not name, which is exactly what this reports.
    if policy_params
        .slot(Slot::Walk)
        .as_deref()
        .is_some_and(params::is_none_sentinel)
    {
        tracing::error!("[policy] walk = \"none\" cannot be honoured; using this robot's own");
        errors.set(
            Slot::Walk,
            "the walking policy cannot be switched off; using this robot's own".to_owned(),
        );
        policy_params.set_slot(Slot::Walk, None);
    }

    for slot in Slot::ALL {
        if policy_params.slot(slot).is_none() {
            continue;
        }
        let cfg = policy_params.resolved();
        // A slot set to the literal "none" resolves to nothing, and disabling a capability on
        // purpose is not a fault to fall back from.
        let Some(path) = cfg.slot(slot) else {
            continue;
        };
        let Err(e) = validate(path) else {
            continue;
        };
        if e.path().is_none() {
            tracing::error!(error = %e, "cannot validate policies at all; leaving config alone");
            return;
        }
        tracing::error!(
            slot = slot.as_str(),
            path = %path.display(),
            error = %e,
            "override will not load; falling back to this slot's default"
        );
        errors.set(slot, e.to_string());
        policy_params.set_slot(slot, None);
    }
}

struct RobotState {
    read_only: AtomicBool,
    commissioning: AtomicBool,
    feetech: bool,
    bus_commands: feetech_commissioning::Commands,
    bus_status: ArcSwapOption<serde_json::Value>,
    startup_servo_observations: ArcSwapOption<duck_control::feetech::observations::Snapshot>,
    startup_imu_observation: ArcSwapOption<duck_control::feetech::imu_observation::Snapshot>,
    bus_snapshot: ArcSwapOption<feetech_commissioning::Status>,
    bus_calibration: ArcSwapOption<serde_json::Value>,
    raw: raw_stream::Hub,
    startup: tokio::sync::watch::Sender<serde_json::Value>,
    deployment_error: ArcSwapOption<String>,
    control_exited: Arc<tokio::sync::Notify>,
    /// Session-only multiplier shared by every policy; Home/calibration remain unchanged.
    /// Epoch for every timestamp below. `Instant` so the clock cannot go backwards.
    started: Instant,
    ticks: AtomicU64,
    #[cfg(test)]
    policy_inferences: AtomicU64,
    /// Ticks whose work overran the period. Cumulative, for diagnosis; the rate check is
    /// what catches a sustained problem.
    missed: AtomicU64,
    /// Microseconds since `started` at the last completed tick.
    last_tick_us: AtomicU64,
    /// Achieved rate over the last window, as `f64::to_bits`. Zero until the first window
    /// closes, which is why the stall check carries the first second.
    achieved_hz: AtomicU64,
    /// Consecutive failed bus reads. Reset by any success.
    consecutive_errors: AtomicU32,
    /// Failed attempts to bring the bus up — opening it, verifying its registers, or
    /// reading the startup pose. Non-zero means the loop is still waiting for a robot to
    /// answer and has never commanded anything.
    startup_bus_failures: AtomicU32,
    /// Motor-bus voltage, EMA-smoothed, as `f64::to_bits`. Zero means *not read yet* — a
    /// distinction that has to survive to the wire, since zero volts and unknown volts look
    /// nothing alike to whoever is deciding whether to charge the robot.
    battery_v: AtomicU64,
    /// Hottest servo of the last thermal sample: temperature as `f64::to_bits`, and which
    /// joint it was. Zero means *not read yet*, same as the battery.
    motor_max_c: AtomicU64,
    motor_mean_c: AtomicU64,
    /// Index into [`duck_control::JOINT_NAMES`] of the hottest joint.
    motor_hottest: AtomicU32,
    /// Hottest board thermal zone, as `f64::to_bits`. Zero means no reading — off Linux, or a
    /// kernel with no thermal sysfs ([`soc`]).
    cpu_temp_c: AtomicU64,
    /// What the board's clock is capped at, and how far the thermal governor wound it down.
    ///
    /// A swap rather than four atomics, because the four numbers are one reading: a level
    /// paired with the ceiling from a different sample would describe a board that never
    /// existed. `None` until the first sample, and forever on a board with no `cpufreq` sysfs.
    cpu_throttle: ArcSwapOption<proto::CpuThrottle>,
    /// Mirrors of the bus's own IMU diagnostics, refreshed with the thermal sample. Held here
    /// so the IPC side can report them without touching the loop's IO.
    imu_stale_blocks: AtomicU64,
    /// Stale reads in a row as of the last sample. Sampled rather than watched, which is fine
    /// for the fault it describes: a board that has stopped refreshing keeps repeating, so its
    /// run is still growing whenever the next sample lands.
    imu_stale_run: AtomicU64,
    imu_ready: AtomicBool,
    shutdown: AtomicBool,
    /// Fan-out for `robot.state`. Bounded and lossy by design — see [`STATE_BUFFER`].
    /// Each receiver shares the immutable frame before its own rate check.
    state_tx: tokio::sync::broadcast::Sender<Arc<proto::RobotState>>,
    /// What `btd` should be advertising, published when it changes.
    ///
    /// A broadcast channel like the state stream, and for the same reason: `btd` subscribes, and a
    /// `robotd` with nobody subscribed must not be blocked by that. Small buffer — a subscriber
    /// that has fallen behind on beacons wants the newest one, not a backlog of beats that have
    /// already passed.
    chorale_tx: tokio::sync::broadcast::Sender<proto::ChoraleAdvertise>,
    /// Why the policy is not loaded, if it is not. Set once at startup; the loop keeps
    /// running and holds the pose, so a broken bundle is a rollback rather than a crash.
    policy_error: ArcSwapOption<String>,
    /// Why the last policy change failed, when it named no slot to blame it on.
    ///
    /// **Not [`RobotState::policy_error`]**, and the difference is the health verdict.
    /// That one is the release's own policy failing to load, which is unhealthy and rolls the
    /// release back. This is somebody's *change* failing — a reload after a skill was added, a
    /// whole-robot reset — where the robot is still running the policy it had, so it is degraded
    /// and a rollback would fix nothing.
    ///
    /// A change to one slot is reported on that slot instead, which says more.
    policy_change_error: ArcSwapOption<String>,
    /// Which policy files this process is running, as file names. `None` when the policy is
    /// disabled.
    ///
    /// From the params rather than from the loaded network, and therefore known before the
    /// control thread has finished loading anything — a client that subscribes during startup
    /// gets the answer rather than a race. What *failed* to load is `policy_error`; this is
    /// what was asked for, and the pair is what distinguishes "no policy wanted" from "the
    /// policy this release ships would not load".
    ///
    /// **One swap for the whole set rather than seven fields**, because a mode switch replaces
    /// all of them at once: a reader that caught `walk` from roller beside `stand` from walking
    /// would be told about a robot that does not exist. Swapped by the control loop, which is
    /// the only thing that loads a policy.
    policies: ArcSwap<PolicyNames>,
    /// The per-slot report `robot.policies` serves — paths, origins, and any slot whose override
    /// could not be loaded.
    ///
    /// Beside [`Self::policies`] rather than replacing it: that one is read every time a client
    /// asks which skills exist, on a hot path, and answers with file names alone. This is the
    /// whole picture and is read when somebody asks a question about policies, which is rare.
    /// Swapped together and by the same thread, so the two cannot disagree.
    policy_slots: ArcSwap<Vec<proto::PolicySlot>>,
    /// `[policy] enabled`. A startup constant — nothing switches it at runtime — and it is here
    /// because `robot.policies` has to distinguish a robot that is deliberately holding its pose
    /// from one whose slots merely look empty.
    policy_enabled: bool,
    /// The config file this robot was started with, for the two calls that write it.
    ///
    /// Everything else here reads config once at startup and keeps what it parsed. `pad.bind` has
    /// to write, because `padd` re-reads `[pad]` from the file every second — a binding held only
    /// in memory would be reverted before anybody let go of the phone.
    config_path: PathBuf,
    /// Whether this robot can make a sound at all: audio enabled, and a bank with wavs in
    /// it. Same job as the `policy_*` fields above — false is "this robot cannot do that",
    /// which is what lets `dispatch` refuse a `robot.sound` with a reason instead of
    /// accepting it into silence. Read once at startup, like the policies: the postinstall
    /// renders the bank and restarts robotd, so a bank cannot appear under a running one.
    has_voice: bool,
    /// Whether a theremin can be picked up: the params allow one, and the depth stream is
    /// actually delivering frames. Published by the loop rather than read once at startup,
    /// because unlike a voice bank the sensor comes and goes — `tofd` restarts, the ToF
    /// drops off the I²C bus — and an accepted theremin on a duck with no depth is a
    /// feature that silently does nothing.
    theremin_ready: AtomicBool,
    /// Whether `[theremin] enabled` allows an instrument at all, and there is a voice to play
    /// it in. Read once at startup, like the policies — and kept separate from
    /// [`State::theremin_ready`] so that the refusal can name the switch. Off is the default,
    /// so "the feature is not turned on" is the answer most of these refusals want, and
    /// sending that person to look at `tofd` wastes their evening.
    theremin_allowed: bool,
    /// Whether this robot's config allows it to sing with others. Read once at startup, like the
    /// policies: `[chorale] accept`, false by default.
    chorale_accepted: bool,
    /// `walk` or `roller`, as `robot.mode` reports it.
    ///
    /// Not constant any more: `robot.setMode` switches it while the robot runs, so this is stored
    /// rather than read from the params it started as. An `AtomicU8` over [`Mode`] because it is
    /// read on the IPC side and written by the control loop, and there is nothing to allocate.
    mode: AtomicU8,
    /// Published by the loop so the IPC side can answer without consulting it.
    fallen: AtomicBool,
    /// The policy is driving and has been asked for a non-zero velocity.
    moving: AtomicBool,
    /// The HOME ramp completed and torque is on. Actual upright HOME readiness
    /// is tracked separately by `home_start`.
    ///
    /// False covers two different states on purpose — never brought up, and ramping — because a
    /// client can act on neither: the answer to both is "wait, or press Start". The journal
    /// distinguishes them.
    homed: AtomicBool,
    /// Manual LB started outside the running policy returns HOME. The existing
    /// wire name also covers recovery from limp or an interrupted HOME ramp.
    home_recovery: AtomicBool,
    home_start: ArcSwapOption<home_start::Report>,
    enable_refusal: ArcSwapOption<String>,

    /// The duck is parked in its seat, latched there by `sit_toggle`.
    ///
    /// **Published because "stand up" means two different calls.** A duck on its feet stands with
    /// `robot.init`; a duck in the seat is *held* there by a latch this daemon drives, and `init`
    /// argues with it rather than winning. What ends a sit is `robot.do sit_toggle`, and a client
    /// cannot know which of the two to send without this — the playground sent `init` at a seated
    /// duck and watched the two fight.
    ///
    /// Not `busy`: a seated duck is parked, not travelling, which is the distinction
    /// [`control::Controller::busy`] already draws.
    sitting: AtomicBool,

    period_us: AtomicU64,
    min_achieved_hz: f64,
    stall_periods: u32,
    max_consecutive_errors: u32,
    force_unhealthy: bool,
    force_busy: bool,
    controller_plane: Arc<controller_host::ControlPlane>,
}

impl RobotState {
    #[cfg(test)]
    fn new(
        params: &Params,
        config_path: &std::path::Path,
        force_unhealthy: bool,
        force_busy: bool,
    ) -> Self {
        Self::new_with_state_shm(params, config_path, force_unhealthy, force_busy, None)
    }

    fn new_with_state_shm(
        params: &Params,
        config_path: &std::path::Path,
        force_unhealthy: bool,
        force_busy: bool,
        state_shm_path: Option<PathBuf>,
    ) -> Self {
        let period_ns = params.period().as_nanos().min(u64::MAX as u128) as u64;
        Self {
            read_only: AtomicBool::new(false),
            commissioning: AtomicBool::new(false),
            feetech: params.bus.protocol == params::BusProtocol::Feetech,
            bus_commands: feetech_commissioning::Commands::default(),
            bus_status: ArcSwapOption::empty(),
            startup_servo_observations: ArcSwapOption::empty(),
            startup_imu_observation: ArcSwapOption::empty(),
            bus_snapshot: ArcSwapOption::empty(),
            bus_calibration: ArcSwapOption::empty(),
            raw: raw_stream::Hub::default(),
            startup: tokio::sync::watch::channel(serde_json::json!({"steps":{}})).0,
            deployment_error: ArcSwapOption::empty(),
            control_exited: Arc::new(tokio::sync::Notify::new()),
            started: Instant::now(),
            ticks: AtomicU64::new(0),
            #[cfg(test)]
            policy_inferences: AtomicU64::new(0),
            missed: AtomicU64::new(0),
            last_tick_us: AtomicU64::new(0),
            achieved_hz: AtomicU64::new(0),
            consecutive_errors: AtomicU32::new(0),
            startup_bus_failures: AtomicU32::new(0),
            battery_v: AtomicU64::new(0),
            motor_max_c: AtomicU64::new(0),
            motor_mean_c: AtomicU64::new(0),
            motor_hottest: AtomicU32::new(0),
            cpu_temp_c: AtomicU64::new(0),
            cpu_throttle: ArcSwapOption::empty(),
            imu_stale_blocks: AtomicU64::new(0),
            imu_stale_run: AtomicU64::new(0),
            imu_ready: AtomicBool::new(false),
            shutdown: AtomicBool::new(false),
            state_tx: tokio::sync::broadcast::Sender::new(STATE_BUFFER),
            chorale_tx: tokio::sync::broadcast::Sender::new(8),
            policy_error: ArcSwapOption::empty(),
            policy_change_error: ArcSwapOption::empty(),
            policies: ArcSwap::from_pointee(PolicyNames::of(&params.policy.resolved())),
            policy_slots: ArcSwap::from_pointee(slot_report(
                &params.policy,
                &params.policy.resolved(),
                &SlotErrors::default(),
            )),
            policy_enabled: params.policy.enabled,
            config_path: config_path.to_owned(),
            has_voice: params.audio.enabled && has_any_wav(&params.audio.bank),
            theremin_ready: AtomicBool::new(false),
            theremin_allowed: params.theremin.enabled && params.audio.enabled,
            chorale_accepted: params.chorale.accept,
            mode: AtomicU8::new(mode_code(params.policy.mode)),
            fallen: AtomicBool::new(false),
            moving: AtomicBool::new(false),
            homed: AtomicBool::new(false),
            home_recovery: AtomicBool::new(false),
            home_start: ArcSwapOption::empty(),
            enable_refusal: ArcSwapOption::empty(),
            sitting: AtomicBool::new(false),
            period_us: AtomicU64::new(params.period().as_micros() as u64),
            min_achieved_hz: params.update_gate.min_achieved_hz,
            stall_periods: params.update_gate.stall_periods,
            max_consecutive_errors: params.update_gate.max_consecutive_errors,
            force_unhealthy,
            force_busy,
            controller_plane: Arc::new(controller_host::ControlPlane::new(
                period_ns,
                state_shm_path,
            )),
        }
    }

    fn health(&self) -> proto::HealthResult {
        // Everything the robot can say about itself, attached to every answer whatever the
        // verdict — and consulted by none of the checks below.
        //
        // Two separate jobs in one method, deliberately. `healthy`/`degraded` are the update
        // system's inputs and may only reflect what a *release* can be blamed for. The rest
        // is a description of the robot for whoever is looking at it, and it travels on the
        // same answer because a robot behaving oddly is asked exactly one question, once.
        let describe =
            |healthy: bool, degraded: bool, reason: Option<String>| proto::HealthResult {
                healthy,
                degraded,
                reason,
                battery: self.battery(),
                motors: self.motor_thermal(),
                cpu_temp_c: {
                    // Zero is "never read", the same sentinel the battery uses: a board at
                    // 0 °C is a sensor that is not there, not a cold robot.
                    let c = f64::from_bits(self.cpu_temp_c.load(Ordering::Relaxed));
                    (c > 0.0).then_some(c)
                },
                cpu_throttle: self.cpu_throttle.load_full().map(|t| *t),
                control_loop: Some(self.loop_health()),
                bus: proto::BusHealth {
                    consecutive_errors: self.consecutive_errors.load(Ordering::Relaxed),
                    startup_failures: self.startup_bus_failures.load(Ordering::Relaxed),
                },
                imu: Some(proto::ImuHealth {
                    ready: self.imu_ready.load(Ordering::Relaxed),
                    stale_blocks: self.imu_stale_blocks.load(Ordering::Relaxed),
                    consecutive_stale_blocks: self.imu_stale_run.load(Ordering::Relaxed),
                }),
            };

        let unhealthy = |reason: String| describe(false, false, Some(reason));
        // Not healthy, but not the release's fault either — see `HealthResult::degraded`.
        let degraded = |reason: String| describe(false, true, Some(reason));

        if self.force_unhealthy {
            return unhealthy("forced unhealthy by --unhealthy".into());
        }

        // "Starting" is not "started". The gate polls, so it will see the transition.
        if self.ticks.load(Ordering::Relaxed) == 0 {
            // Distinguish "starting" from "cannot see a robot". Both mean no ticks, but only
            // one of them is going to resolve on its own, and the update system quotes this
            // string as the reason it rolled a release back — so it has to name the cause.
            let waiting = self.startup_bus_failures.load(Ordering::Relaxed);
            if waiting > 0 {
                if let Some(status) = self.bus_status.load_full()
                    && let Some(error) = status.get("error").and_then(serde_json::Value::as_str)
                {
                    return degraded(format!("motor bus startup: {error}"));
                }
                // Degraded, not unhealthy: an unpowered bench board must not roll back every
                // release shipped to it. The bus not answering is the same before and after.
                return degraded(format!(
                    "no robot on the motor bus after {waiting} attempts; \
                     is servo power on and the bus wired?"
                ));
            }
            return unhealthy("control loop has not completed a cycle yet".into());
        }

        // A daemon that came up but cannot run its policy is not healthy, however well the
        // loop is ticking. This is what makes the updater roll back a release whose bundle
        // is wrong, instead of leaving a robot that holds a pose and never walks again.
        if let Some(reason) = self.policy_error.load_full() {
            return unhealthy(format!("policy unavailable: {reason}"));
        }

        // A slot running its default because an override would not load. Degraded rather than
        // unhealthy, and the distinction is load-bearing: this is a property of the *board* —
        // somebody's file is missing — so reverting the daemon cannot fix it, and gating on it
        // would make every subsequent release fail its health check over a stale config line.
        // The robot walks; it walks with the policy it shipped with, and says so.
        let fell_back = self.policy_slots.load();
        let mut fell_back = fell_back
            .iter()
            .filter_map(|slot| slot.error.as_ref().map(|e| format!("{}: {e}", slot.slot)))
            .peekable();
        if fell_back.peek().is_some() {
            return degraded(format!(
                "using the default policy where an override would not load — {}",
                fell_back.collect::<Vec<_>>().join("; ")
            ));
        }

        // A reload or a reset that would not build. Same verdict and the same reasoning as the
        // slots above: the robot kept the policy it had, so it walks, and no release the update
        // gate could revert to would change the outcome.
        if let Some(reason) = self.policy_change_error.load_full() {
            return degraded(format!("the last policy change did not take — {reason}"));
        }

        let errors = self.consecutive_errors.load(Ordering::Relaxed);
        if errors >= self.max_consecutive_errors {
            return unhealthy(format!("{errors} consecutive bus read failures"));
        }

        // A wedged loop stops stamping. This is what turns a hung control thread into an
        // honest answer instead of a socket that keeps saying "healthy" forever.
        let now_us = self.started.elapsed().as_micros() as u64;
        let stale_us = now_us.saturating_sub(self.last_tick_us.load(Ordering::Relaxed));
        let period_us = self.period_us.load(Ordering::Relaxed).max(1);
        let stall_limit_us = period_us.saturating_mul(self.stall_periods as u64);
        if stale_us > stall_limit_us {
            return unhealthy(format!("control loop stalled for {} ms", stale_us / 1000));
        }

        let hz = f64::from_bits(self.achieved_hz.load(Ordering::Relaxed));
        if hz > 0.0 && hz < self.min_achieved_hz {
            return unhealthy(format!(
                "control loop at {hz:.1} Hz, below the {:.1} Hz floor",
                self.min_achieved_hz
            ));
        }

        describe(true, false, None)
    }

    /// The loop's own numbers, as the readout reports them.
    fn loop_health(&self) -> proto::LoopHealth {
        let hz = f64::from_bits(self.achieved_hz.load(Ordering::Relaxed));
        let now_us = self.started.elapsed().as_micros() as u64;
        proto::LoopHealth {
            target_hz: 1_000_000.0 / self.period_us.load(Ordering::Relaxed).max(1) as f64,
            // Zero is the "no window has closed yet" sentinel, not a measured rate.
            achieved_hz: (hz > 0.0).then_some(hz),
            ticks: self.ticks.load(Ordering::Relaxed),
            missed: self.missed.load(Ordering::Relaxed),
            last_tick_age_ms: now_us.saturating_sub(self.last_tick_us.load(Ordering::Relaxed))
                / 1000,
        }
    }

    /// The hottest servo of the last thermal sample, or `None` before the first one.
    fn motor_thermal(&self) -> Option<proto::MotorThermal> {
        let max_c = f64::from_bits(self.motor_max_c.load(Ordering::Relaxed));
        if max_c <= 0.0 {
            return None;
        }
        let hottest = self.motor_hottest.load(Ordering::Relaxed) as usize;
        Some(proto::MotorThermal {
            hottest: duck_control::JOINT_NAMES
                .get(hottest)
                .unwrap_or(&"unknown")
                .to_string(),
            max_c,
            mean_c: f64::from_bits(self.motor_mean_c.load(Ordering::Relaxed)),
        })
    }

    /// The last battery reading, mapped to a percentage — or `None` if there has not been
    /// one.
    ///
    /// Zero is the "never read" sentinel rather than a measurement: the atomic starts there,
    /// and a robot whose bus cannot answer never leaves it. Reporting that as `0.00 V, 0%`
    /// would put a flat-battery warning in front of anyone whose robot has been up for less
    /// than a second.
    fn battery(&self) -> Option<proto::Battery> {
        let volts = f64::from_bits(self.battery_v.load(Ordering::Relaxed));
        (volts > 0.0).then(|| proto::Battery {
            volts,
            percent: duck_control::battery_percent(volts),
        })
    }

    fn safe_to_restart(&self) -> proto::SafeToRestartResult {
        if self.force_busy {
            return proto::SafeToRestartResult {
                safe: false,
                reason: Some("forced busy by --busy".into()),
            };
        }
        // Restarting motor control mid-stride is how a robot falls over
        // (`updater-design.md` §7.2). A robot that is merely standing, or already down, is
        // safe to interrupt — it is going nowhere either way.
        if self.moving.load(Ordering::Relaxed) {
            return proto::SafeToRestartResult {
                safe: false,
                reason: Some("the robot is walking".into()),
            };
        }
        proto::SafeToRestartResult {
            safe: true,
            reason: None,
        }
    }
}

#[tokio::main]
async fn main() -> ExitCode {
    // A disconnected optional client/player must never terminate motor control.
    if let Err(error) = process_safety::ignore_sigpipe() {
        eprintln!("cannot isolate broken pipes: {error}");
        return ExitCode::FAILURE;
    }

    let args = Args::parse();
    if matches!(args.command, Some(Command::DeploymentInfo)) {
        println!(
            "{}",
            serde_json::json!({"build":feetech_commissioning::BUILD,
            "official_version":env!("CARGO_PKG_VERSION"),"model_api":2})
        );
        return ExitCode::SUCCESS;
    }
    if let Some(Command::ValidatePolicy { path }) = &args.command {
        return match duck_control::policy::validate_and_warm(path) {
            Ok(()) => {
                println!(
                    "{}",
                    serde_json::json!({"valid":true,"input":"obs","observations":61,"actions":14})
                );
                ExitCode::SUCCESS
            }
            Err(error) => {
                eprintln!("{error}");
                ExitCode::FAILURE
            }
        };
    }

    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info")),
        )
        .with_writer(std::io::stderr)
        .init();

    // Client commands must not replace the running daemon's public identity.
    // The owning daemon/init publishes it only after acquiring its lock below.
    if matches!(args.command, Some(Command::BusStatus)) {
        return feetech_read_only::show(&args.socket).await;
    }
    match args.command.as_ref() {
        Some(Command::Bus { command }) => {
            return feetech_commissioning::cli(&args.socket, command).await;
        }
        Some(Command::EnablePolicy) => {
            return service_client::call(
                &args.socket,
                "robot.enable",
                serde_json::json!({"on":true}),
            )
            .await;
        }
        Some(Command::DisablePolicy) => {
            return service_client::call(
                &args.socket,
                "robot.enable",
                serde_json::json!({"on":false}),
            )
            .await;
        }
        Some(Command::Relax) => {
            return service_client::call(&args.socket, "robot.relax", serde_json::json!({})).await;
        }
        _ => {}
    }

    let explicit = args.params.is_some();
    let params_path = args
        .params
        .clone()
        .unwrap_or_else(|| PathBuf::from(params::DEFAULT_PATH));

    tracing::info!(step=1, status="starting", path=%params_path.display(), "startup: read main configuration");
    let mut params = match Params::load(&params_path, explicit) {
        Ok(params) => params,
        Err(e) => {
            tracing::error!(step=1, status="failed", error = %e, "startup: bad main configuration");
            return ExitCode::FAILURE;
        }
    };
    if let Some(port) = args.port.clone() {
        params.bus.port = port;
    }
    if args.no_policy || args.read_only || args.commissioning {
        params.policy.enabled = false;
    }
    if args.read_only || args.commissioning {
        if args.command.is_some() || params.bus.protocol != params::BusProtocol::Feetech {
            tracing::error!(
                "--read-only/--commissioning requires bus.protocol=feetech and no subcommand"
            );
            return ExitCode::FAILURE;
        }
        params.policy.enabled = false;
        params.audio.enabled = false;
    }

    if let Some(Command::Init { duration }) = args.command {
        // init opens the motor bus itself. Keep ownership until the whole ramp returns,
        // so neither a daemon nor another init can join it partway through.
        let _instance_lock = match claim_lock(&args.socket) {
            Ok(lock) => lock,
            Err(e) => {
                tracing::error!(path = %args.socket.display(), error = %e, "cannot claim robot IPC socket");
                return ExitCode::FAILURE;
            }
        };
        duck_ipc_proto::log_startup_identity!("robotd");
        if params.bus.protocol == params::BusProtocol::Feetech {
            return service_client::call(&args.socket, "robot.init", serde_json::json!({})).await;
        }
        return run_init(&params, duration);
    }

    // Own the endpoint before publishing an identity or starting a thread that can touch
    // the motors. Keep the lock through control-thread shutdown and socket cleanup.
    let (_instance_lock, listener) = match claim_socket(&args.socket).await {
        Ok(owned) => owned,
        Err(e) => {
            tracing::error!(path = %args.socket.display(), error = %e, "cannot claim robot IPC socket");
            return ExitCode::FAILURE;
        }
    };
    duck_ipc_proto::log_startup_identity!("robotd");

    let state_shm_path = PathBuf::from(format!("{}.state.shm", args.socket.display()));
    let state = Arc::new(RobotState::new_with_state_shm(
        &params,
        &params_path,
        args.unhealthy,
        args.busy,
        Some(state_shm_path),
    ));
    state
        .read_only
        .store(args.read_only || args.commissioning, Ordering::Relaxed);
    state
        .commissioning
        .store(args.commissioning, Ordering::Relaxed);

    if args.unhealthy {
        tracing::warn!("--unhealthy: will report unhealthy, so updates will roll back");
    }
    if args.busy {
        tracing::warn!("--busy: will refuse restarts, so updates will be held off");
    }

    let intents = Arc::new(Intents::new());

    // The real thing. `setsid` detaches the command from this process's cgroup, so the
    // poweroff proceeds while systemd is busy killing robotd itself.
    let poweroff: PowerOff = Arc::new(|| {
        let result = std::process::Command::new("setsid")
            .args(["sh", "-c", "systemctl poweroff"])
            .spawn();
        if let Err(e) = result {
            tracing::error!(error = %e, "cannot power off");
        }
    });

    let control = match spawn_control_thread(
        &args,
        &params,
        Arc::clone(&state),
        Arc::clone(&intents),
        poweroff,
    ) {
        Ok(handle) => handle,
        Err(e) => {
            tracing::error!(error = %e, "cannot start the control loop");
            return ExitCode::FAILURE;
        }
    };

    state.startup_step(1, "success", "配置读取、实例锁、IPC socket、控制线程已启动");
    let serving = serve(
        Arc::clone(&state),
        Arc::clone(&intents),
        listener,
        args.socket.clone(),
    );
    let mut code = ExitCode::SUCCESS;
    tokio::select! {
        result = serving => {
            if let Err(e) = result {
                tracing::error!(error = %e, "IPC server stopped");
                code = ExitCode::FAILURE;
            }
        }
        signal = shutdown() => tracing::warn!(signal, "service shutdown requested"),
        _ = state.control_exited.notified() => {
            state.startup_step(1, "failed", "控制线程意外结束；主服务退出并交由 systemd 恢复，具体原因见前一条日志");
            code = ExitCode::FAILURE;
        }
    }

    // Ask the loop to stop and let it finish the tick it is in, rather than aborting
    // mid-transaction and leaving a half-written packet on the bus.
    state.shutdown.store(true, Ordering::Relaxed);
    let _ = control.join();
    let _ = std::fs::remove_file(&args.socket);
    code
}

/// Enable torque and ramp to the home pose.
#[cfg(target_os = "linux")]
fn run_init(params: &Params, duration: Duration) -> ExitCode {
    // The same open as the daemon's, replacement adoption included: `init` is what someone
    // reaches for right after a motor swap, and it must not be the one path that refuses the
    // new servo.
    if params.bus.protocol == params::BusProtocol::Feetech {
        return ExitCode::FAILURE;
    }
    let Some(BusIo::Dynamixel(mut io)) = open_bus(&params.bus, None, 0, None) else {
        return ExitCode::FAILURE;
    };
    if let Err(e) = io.set_torque(true) {
        tracing::error!(error = %e, "cannot enable torque");
        return ExitCode::FAILURE;
    }
    // Before the ramp, not after: position_p_gain is a RAM register that survives this
    // process, so whatever was written last is what the robot stands up with. A previous fall
    // leaves `gain_limp` (50) there, and `init` would then take the robot to its home pose at
    // a third of the intended stiffness — soft enough to be a fall risk in the one command
    // whose whole job is establishing a known state.
    //
    // `robotd`'s control loop sets its own gain on the first tick, so this only governs the
    // ramp and the window before the daemon starts — which is exactly the window where the
    // robot is standing up unsupported.
    if let Err(e) = io.set_gain(params.policy.gain) {
        tracing::error!(error = %e, gain = params.policy.gain, "cannot set the position gain");
        return ExitCode::FAILURE;
    }
    if let Err(e) = io.interpolate_to(
        &duck_control::deployment::home(),
        duration,
        Duration::from_millis(20),
    ) {
        tracing::error!(error = %e, "interpolation to the home pose failed");
        return ExitCode::FAILURE;
    }
    tracing::warn!(?duration, "at home pose, torque enabled");
    ExitCode::SUCCESS
}

#[cfg(not(target_os = "linux"))]
fn run_init(_params: &Params, _duration: Duration) -> ExitCode {
    tracing::error!("init needs a real bus; this build is not on the robot");
    ExitCode::FAILURE
}

/// Start the control loop on its own OS thread, with its own current-thread runtime.
///
/// Its own thread because the bus read is *blocking* serial I/O — on a shared runtime it
/// would occupy a worker for the duration of every transaction. Its own runtime so IPC work
/// can never be scheduled in front of a tick. This mirrors the prototype, where the loop
/// likewise had a runtime to itself and everything else lived on threads.
fn spawn_control_thread(
    args: &Args,
    params: &Params,
    state: Arc<RobotState>,
    intents: Arc<Intents>,
    poweroff: PowerOff,
) -> std::io::Result<std::thread::JoinHandle<()>> {
    if !args.fake && args.sim.is_none() && params.bus.protocol == params::BusProtocol::Feetech
        && params.control.hz > 100 {
        return Err(std::io::Error::new(std::io::ErrorKind::InvalidInput,
            "Feetech full-read backend supports only 50 or 100 Hz (maximum 100 Hz)"));
    }
    let period = params.period();
    let fake = args.fake;
    let sim = args.sim.clone();
    let bus = params.bus.clone();
    let read_only = args.read_only;
    let commissioning = args.commissioning;
    let params = params.clone();
    // So a reload can re-read `[policy]` without a restart. The path rather than the loaded
    // params, because the point is to pick up what has been written since.
    let params_path = args
        .params
        .clone()
        .unwrap_or_else(|| PathBuf::from(params::DEFAULT_PATH));

    if !fake && sim.is_none() && !read_only && bus.protocol == params::BusProtocol::Feetech {
        state.bus_status.store(Some(Arc::new(serde_json::json!({
            "build":feetech_commissioning::BUILD,
            "mode":if commissioning { "commissioning" } else { "motion" },
            "phase":"configuring_bus","port":bus.port,"configured_imu_profile":bus.imu_profile.label()
        }))));
    }

    std::thread::Builder::new()
        .name("control".into())
        .spawn(move || {
            let _exit = ControlThreadExit(Arc::clone(&state.control_exited));
            let runtime = match tokio::runtime::Builder::new_current_thread()
                .enable_time()
                .build()
            {
                Ok(runtime) => runtime,
                Err(e) => {
                    tracing::error!(error = %e, "cannot build the control runtime");
                    return;
                }
            };

            // A trunk IMU module is read by a thread of its own, started once here, so that
            // commissioning, read-only and every startup retry share one reader and one lock on
            // the device. `None` for the bus board, and for `--fake` and `--sim`.
            let host_imu = if fake || sim.is_some() {
                None
            } else {
                match trunk_imu_i2c::spawn_for(&params.trunk_imu) {
                    None => None,
                    Some(Ok(reader)) => {
                        // What a BNO08x publishes is the one thing here that changes the
                        // gravity the policy sees, so it is in the line that names the source.
                        let fusion = (reader.kind() == TrunkImuKind::Bno08x)
                            .then(|| params.trunk_imu.bno08x_fusion.label());
                        let raw_log = fusion
                            .and(params.trunk_imu.bno08x_raw_log_path())
                            .unwrap_or("-");
                        tracing::warn!(
                            source = reader.kind().label(),
                            device = %params.trunk_imu.i2c_device,
                            address = params.trunk_imu.i2c_address,
                            bno08x_fusion = fusion.unwrap_or("-"),
                            bno08x_raw_log = raw_log,
                            "trunk IMU is a module on I2C; ID 200 is not read"
                        );
                        Some(reader)
                    }
                    Some(Err(e)) => {
                        tracing::error!(error = %e, "cannot start the trunk IMU reader");
                        return;
                    }
                }
            };
            let host = host_imu.as_ref().map(|reader| reader as &dyn HostImu);

            if commissioning {
                let calibration_path =
                    params
                        .bus
                        .feetech_calibration
                        .as_deref()
                        .unwrap_or_else(|| {
                            std::path::Path::new("/etc/robot/feetech-ft5/hd1910-calibration.toml")
                        });
                runtime.block_on(feetech_commissioning::run(
                    &params.bus.port,
                    params.bus.imu_protocol.label(),
                    params.bus.imu_profile.label(),
                    params.bus.imu_quaternion.label(),
                    &state,
                    period,
                    calibration_path,
                    host,
                ));
                return;
            }
            if read_only {
                runtime.block_on(feetech_read_only::run(
                    &params.bus.port,
                    params.bus.imu_protocol.label(),
                    params.bus.imu_profile.label(),
                    params.bus.imu_quaternion.label(),
                    &state,
                    period,
                    host,
                ));
                return;
            }
            if fake {
                tracing::warn!("--fake: no bus, no robot");
                runtime.block_on(control_loop(
                    FakeIo::at(duck_control::deployment::home()),
                    state,
                    intents,
                    params,
                    params_path,
                    period,
                    poweroff,
                ));
                return;
            }

            // No `open_bus_waiting` equivalent, deliberately: `RemoteIo` connects lazily and
            // reconnects on every tick, so a duck started before its simulator simply reports
            // unhealthy until the simulator answers — which is what a robot with no power on the
            // bus does too, by a different route.
            if let Some(addr) = sim {
                tracing::warn!(%addr, "--sim: the body is in MuJoCo");
                runtime.block_on(control_loop(
                    duck_control::sim::RemoteIo::at(addr),
                    state,
                    intents,
                    params,
                    params_path,
                    period,
                    poweroff,
                ));
                return;
            }

            // Waiting, not one shot. `open_bus` verifies motor registers, which means it
            // talks to the servos — so on an unpowered board it fails and this used to fall
            // straight off the end of the thread. No control loop was ever created, and
            // because nothing had been *attempted* the health reason was the bland "control
            // loop has not completed a cycle yet", forever, whatever happened to the robot
            // afterwards. Retrying the read alone was not enough: execution never got there.
            runtime.block_on(async move {
                if let Some(io) = open_bus_waiting(&bus, host_imu.as_ref(), &state).await {
                    control_loop(io, state, intents, params, params_path, period, poweroff).await;
                }
            });
        })
}

struct ControlThreadExit(Arc<tokio::sync::Notify>);
impl Drop for ControlThreadExit {
    fn drop(&mut self) { self.0.notify_one(); }
}

impl RobotState {
    fn publish_startup_native(
        &self,
        mut report: serde_json::Value,
        native: Option<duck_control::feetech_snapshot::Snapshot>,
    ) {
        if let Some(native) = native {
            let mut value = serde_json::to_value(native.metadata.as_ref()).expect("native metadata");
            value.as_object_mut().unwrap().extend(
                serde_json::to_value(&native.dynamic)
                    .expect("native diagnostics")
                    .as_object().unwrap().clone(),
            );
            value["hd1910"] = serde_json::to_value(&native.hd1910).expect("native registers");
            report["configured_imu_profile"] = serde_json::json!(native.metadata.configured_imu_profile);
            self.publish_startup_native_report(
                report,
                value,
                native.dynamic.servo_observations,
                native.dynamic.imu_observation,
            );
        } else {
            self.startup_servo_observations.store(None);
            self.startup_imu_observation.store(None);
            self.bus_status.store(Some(Arc::new(report)));
        }
    }

    fn publish_startup_native_report(
        &self,
        mut report: serde_json::Value,
        native: serde_json::Value,
        observations: duck_control::feetech::observations::Snapshot,
        imu_observation: Option<duck_control::feetech::imu_observation::Snapshot>,
    ) {
        // Keep the native capture clock outside the JSON cache so repeated RPC replies age.
        self.startup_servo_observations.store(Some(Arc::new(observations)));
        self.startup_imu_observation.store(imu_observation.map(Arc::new));
        report["native"] = native;
        self.bus_status.store(Some(Arc::new(report)));
    }

    fn startup_step(&self, step: u8, status: &str, detail: &str) {
        let detail = if status == "waiting" { detail.split("; request_sent=").next().unwrap_or(detail) } else { detail };
        let row = serde_json::json!({"status":status,"detail":detail});
        let key = step.to_string();
        let changed = self.startup.send_if_modified(|report| {
            if report["steps"][&key] == row { return false; }
            report["steps"][&key] = row;
            report["build"] = serde_json::json!(feetech_commissioning::BUILD);
            true
        });
        if changed { tracing::info!(step, status, detail, "startup status"); }
    }
}

/// The real bus on the board; a fake elsewhere, so `open_bus_waiting` has one signature.
#[cfg(target_os = "linux")]
type BusIo = duck_control::hardware::HardwareIo;
#[cfg(not(target_os = "linux"))]
type BusIo = FakeIo;

/// Open and verify the bus, waiting for a robot to answer.
///
/// Same reasoning as [`adopt_startup_pose`], one step earlier: an unpowered board cannot
/// pass `check_registers`, and that is a condition someone fixes by flipping a switch, not
/// one to abandon the control loop over.
///
/// Returns `None` only if shutdown is requested while waiting.
///
/// `host_imu` is the trunk IMU module's reader, when `[trunk_imu]` names one: each attempt hands
/// the I/O a clone, so the reader (and its lock on the device) outlives failed attempts and
/// belongs to whichever attempt succeeds.
async fn open_bus_waiting(
    bus: &params::Bus,
    host_imu: Option<&trunk_imu_i2c::TrunkImuReader>,
    state: &RobotState,
) -> Option<BusIo> {
    let mut attempt = 0u32;
    state.startup_step(2, "starting", "读取保存标定、打开串口、关闭并确认扭矩、初始化 IMU");
    while !state.shutdown.load(Ordering::Relaxed) {
        if let Some(io) = open_bus(bus, host_imu, attempt, Some(state)) {
            state.startup_bus_failures.store(0, Ordering::Relaxed);
            return Some(io);
        }
        attempt += 1;
        state.startup_bus_failures.store(attempt, Ordering::Relaxed);
        if !cfg!(target_os = "linux") { return None; }
        // The existing official startup wait owns this retry, with no helper,
        // acknowledgement, configuration copy, cold-reopen pass or extra timer.
        tokio::time::sleep(STARTUP_RETRY_INTERVAL).await;
    }
    None
}

/// Open and verify the bus, or explain why not.
#[cfg(target_os = "linux")]
fn open_bus(
    bus: &params::Bus,
    host_imu: Option<&trunk_imu_i2c::TrunkImuReader>,
    attempt: u32,
    state: Option<&RobotState>,
) -> Option<BusIo> {
    // First attempt and every thirtieth — about one line per 30 s while waiting.
    let loud = attempt == 0 || attempt.is_multiple_of(STARTUP_READ_LOG_EVERY);
    let port = bus.port.as_str();

    if bus.protocol == params::BusProtocol::Feetech {
        let mut diagnostic_native = None;
        let mut open = || -> Result<_, Box<dyn std::error::Error>> {
            let path = bus.feetech_calibration.as_ref().ok_or(
                "Feetech motion requires a calibration file; start --commissioning to capture it through robotd"
            )?;
            let calibration: duck_control::feetech::Calibration =
                toml::from_str(&std::fs::read_to_string(path)?)?;
            let kind = host_imu.map_or(TrunkImuKind::Bus, |reader| reader.kind());
            if let Some(state) = state {
                let mut report =
                    feetech_commissioning::calibration_status(&calibration, path, kind);
                report["configured_imu_profile"] = serde_json::json!(bus.imu_profile.label());
                state.bus_calibration.store(Some(Arc::new(report)));
            }
            if let Err(problem) = calibration.validate_motion_for(kind) {
                // An uncommissioned but structurally valid configuration still names
                // the sole UART. Preserve the motion refusal and collect reads only.
                if host_imu.is_none() && calibration.validate().is_ok() {
                    diagnostic_native = (|| -> Result<_, Box<dyn std::error::Error>> {
                        let mut raw = duck_control::feetech::Bus::open(port)?;
                        raw.set_imu_protocol(bus.imu_protocol.label())?;
                        raw.set_imu_profile(bus.imu_profile.label())?;
                        raw.set_imu_quaternion(bus.imu_quaternion.label())?;
                        let mut io = duck_control::feetech::FeetechIo::for_startup(
                            raw,
                            calibration.clone(),
                        )?;
                        io.observe_startup_imu();
                        Ok(io.feetech_snapshot())
                    })()
                    .ok()
                    .flatten();
                }
                return Err(problem.into());
            }
            // Optional servo P/D/torque limit (servo-test-parameters.json), read before the
            // bus is opened: a bad file stops motion startup without touching the servos.
            let servo_test = duck_control::hd1910_test::load(path)?;
            let mut raw = duck_control::feetech::Bus::open(port)?;
            raw.set_imu_protocol(bus.imu_protocol.label())?;
            raw.set_imu_profile(bus.imu_profile.label())?;
            raw.set_imu_quaternion(bus.imu_quaternion.label())?;
            let mut io = match host_imu {
                Some(reader) => duck_control::feetech::FeetechIo::for_startup_with_imu(
                    raw,
                    calibration.clone(),
                    Box::new(reader.clone()),
                )?,
                None => duck_control::feetech::FeetechIo::for_startup(raw, calibration.clone())?,
            };
            io.set_servo_test(servo_test);
            let initialized = (|| -> Result<(), Box<dyn std::error::Error>> {
                io.confirm_startup_limp()?;
                if let Some(state) = state {
                    let report = feetech_commissioning::calibration_status_for_bus(
                        &calibration, path, kind, &io.bus,
                    );
                    state.bus_calibration.store(Some(Arc::new(report)));
                }
                if kind == TrunkImuKind::Bus {
                    calibration.validate_bus_mount_for(
                        io.bus.imu_board().protocol(), io.bus.imu_profile(),
                    )?;
                }
                Ok(())
            })();
            if initialized.is_err() {
                io.observe_startup_imu();
            }
            diagnostic_native = io.feetech_snapshot();
            initialized?;
            Ok(io)
        };
        return match open() {
            Ok(io) => {
                tracing::warn!(
                    "native Feetech selected; startup torque OFF confirmed; init/enable remains explicit"
                );
                Some(BusIo::Feetech(io))
            }
            Err(e) => {
                if let Some(state) = state {
                    state.startup_step(2, "waiting", &e.to_string());
                    state.publish_startup_native(serde_json::json!({
                        "build":feetech_commissioning::BUILD,"mode":"motion",
                        "phase":"waiting_for_bus","port":port,"configured_imu_profile":bus.imu_profile.label(),"error":e.to_string()
                    }), diagnostic_native);
                }
                if loud { tracing::warn!(error = %e, port, attempt, "hardware initialization waiting"); }
                None
            }
        };
    }

    let mut io = match duck_control::bus::DynamixelIo::open(port, bus.fast_sync_read) {
        Ok(io) => io,
        Err(e) => {
            if loud {
                tracing::error!(error = %e, port, attempt, "cannot open the bus; waiting");
            }
            return None;
        }
    };
    // Under the same `loud` rule as everything else here — a board waiting on servo power
    // retries this forever. Worth saying at all because the whole tick budget hangs off it,
    // and "turned off in robotd.toml" is otherwise indistinguishable from "this board is slow".
    if !bus.fast_sync_read && loud {
        tracing::warn!("bus.fast_sync_read is off; every sync read is a plain one");
    }
    if !adopt_missing_servo(&mut io, loud) {
        return None;
    }
    match io.check_registers() {
        Ok(0) => tracing::info!("motor registers already correct"),
        Ok(n) => tracing::warn!(corrected = n, "motor registers corrected"),
        Err(e) => {
            if loud {
                tracing::error!(
                    error = %e,
                    attempt,
                    "motor register check failed; waiting, is servo power on?"
                );
            }
            return None;
        }
    }
    Some(BusIo::Dynamixel(io))
}

/// The motor-swap path: if exactly one expected servo is silent and a factory-fresh one
/// answers instead, flash the new one as the missing joint.
///
/// A ping census of the fifteen expected IDs is all a complete bus pays for this. The
/// factory-defaults probe — which reopens the port at 57 600 baud — only runs once a single
/// servo is known to be missing, so an ordinary boot never scans for anything.
///
/// Returns whether the bus is worth checking further. `false` is "keep waiting": every servo
/// unpowered, a servo missing with nothing fresh to replace it, or two missing at once, which
/// cannot be told apart and is left to a human.
#[cfg(target_os = "linux")]
fn adopt_missing_servo(io: &mut duck_control::bus::DynamixelIo, loud: bool) -> bool {
    use duck_control::bus::replacement_target;

    let missing = match io.missing_servos() {
        Ok(missing) => missing,
        Err(e) => {
            if loud {
                tracing::error!(error = %e, "cannot ping the servos; waiting, is servo power on?");
            }
            return false;
        }
    };
    if missing.is_empty() {
        return true;
    }
    if missing.len() == duck_control::NUM_JOINTS {
        // Not a swap, just no power yet; `check_registers` below says so in the words people
        // already know.
        return true;
    }
    let Some(id) = replacement_target(&missing) else {
        if loud {
            tracing::error!(
                ?missing,
                "several servos are missing; a replacement can only be adopted one at a time, waiting"
            );
        }
        return false;
    };
    match io.adopt_replacement(id) {
        Ok(true) => true,
        Ok(false) => {
            if loud {
                tracing::error!(
                    id,
                    "servo missing and nothing answers at factory defaults (id 1, 57600 baud); \
                     is it plugged in? waiting"
                );
            }
            false
        }
        Err(e) => {
            if loud {
                tracing::error!(error = %e, id, "adopting the replacement servo failed; waiting");
            }
            false
        }
    }
}

#[cfg(not(target_os = "linux"))]
fn open_bus(
    _bus: &params::Bus,
    _host_imu: Option<&trunk_imu_i2c::TrunkImuReader>,
    _attempt: u32,
    _state: Option<&RobotState>,
) -> Option<BusIo> {
    tracing::error!("no bus on this platform; use --fake");
    None
}

/// Backoff after a failed startup read or incomplete joint feedback.
///
/// A second, not a control period: the read itself already carries a 30 ms bus timeout, and
/// a board waiting for someone to switch servo power on is not in a hurry. Fast enough that
/// powering the robot brings it up while your hand is still on the switch.
const STARTUP_RETRY_INTERVAL: Duration = Duration::from_secs(1);

/// Log one waiting line, then one every this many attempts — about one per 30 s.
const STARTUP_READ_LOG_EVERY: u32 = 30;

/// Adopt the pose the robot is already in, waiting for the bus to answer.
///
/// Never move on start: the servos hold their last commanded goal while this process is
/// dead, so a restart mid-update leaves a standing robot standing, with no gap. That
/// requires a successful read, so there is nothing to command until one lands.
///
/// This used to be a single read that logged and returned on failure — which killed the
/// control thread for the life of the process. `robotd` stayed up and kept answering the
/// socket, so a board booted before its servos were powered was permanently inert: powering
/// them changed nothing and only `systemctl restart robotd` helped, with no hint anywhere
/// that a restart was what was needed. Retrying makes the ordinary order of operations —
/// power the board, then power the servos — just work.
///
/// Read through `Safety` rather than the bus directly: safety owns the only `RobotIo`, so
/// this is the only way to reach it, and going through it keeps that invariant intact even
/// for the one read that happens before the loop starts.
///
/// Returns `None` only if shutdown is requested while waiting.
/// How far the robot has got towards being drivable.
///
/// This is what made pressing Start on a fresh robot do nothing visible: the policy ran, the loop
/// wrote positions, and the servos ignored them because they had no torque. Torque came from
/// `robotd init` — a separate subcommand that opens the motor bus itself, so it needs the daemon
/// stopped, and which appeared in no documentation.
///
/// The invariant the old design protected is narrower than "never touch torque", and it survives
/// intact: **nothing here runs because a process started.** A `robotd` restarted by an update finds
/// `Limp`, writes nothing new, and leaves a standing robot standing. Only an explicit
/// `robot.enable` moves it on, which is a human pressing Start.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Bringup {
    /// No torque asked for yet. The loop still reads, publishes and holds — it just cannot make the
    /// robot do anything, which is the correct state for a robot nobody has asked to move.
    Limp,
    /// Torque-off failed: stop the HOME ramp without claiming a known power state.
    TorqueUnknown,
    /// Torque is on and the joints are ramping to the home pose. The policy does not drive yet: it
    /// would be stepping from wherever the robot was slumped, which is exactly the lurch the ramp
    /// exists to avoid.
    Homing {
        from: [f64; NUM_JOINTS],
        since: Instant,
    },
    /// At the home pose with torque on. The policy drives when enabled.
    Ready,
}

impl Bringup {
    /// The interpolated target for this tick, or `None` once the ramp is done.
    ///
    /// Linear, like `DynamixelIo::interpolate_to` which `robotd init` uses — same shape, except this
    /// one is computed per tick instead of blocking the thread, because here the loop is running.
    fn homing_target(&self, now: Instant) -> Option<[f64; NUM_JOINTS]> {
        let Bringup::Homing { from, since } = self else {
            return None;
        };
        let t = now.duration_since(*since).as_secs_f64() / HOME_RAMP.as_secs_f64();
        if t >= 1.0 {
            return None;
        }
        let mut target = [0.0; NUM_JOINTS];
        for (i, slot) in target.iter_mut().enumerate() {
            *slot = from[i] + (duck_control::deployment::home()[i] - from[i]) * t;
        }
        Some(target)
    }
}

/// One low-pass step toward `target`.
///
/// A non-finite target is dropped, not folded in: `ema += α·(inf − ema)` is `inf` on this
/// tick and on every tick after, because nothing finite can climb back out of it. The wire
/// can produce one — JSON parses `1e400` as infinity — and the safety layer below refuses
/// non-finite joint targets rather than clamping them, so a single bad `robot.move` would
/// otherwise freeze the robot on its hold pose until reboot.
fn slew(ema: &mut f64, target: f64, alpha: f64) {
    if target.is_finite() {
        *ema += alpha * (target - *ema);
    }
}

async fn adopt_startup_pose<T: RobotIo>(
    safety: &mut Safety<T>,
    state: &RobotState,
    period: Duration,
) -> Option<[f64; NUM_JOINTS]> {
    let mut attempt = 0u32;
    // The decoder needs 25 accepted samples. One-second fault backoff between
    // good reads would turn that confirmation into 24 seconds of startup delay.
    // Only this initial, bounded burst uses the existing control period; invalid
    // quaternion data cannot keep an unready robot polling at 50 Hz forever.
    let mut imu_confirmation_reads = duck_control::imu::SFLP_READY_SAMPLES.saturating_sub(1);

    while !state.shutdown.load(Ordering::Relaxed) {
        match safety.read() {
            Ok(sensors) => {
                if let Some(status) = safety.feetech_control_status() {
                    if !status.all_joints_fresh || status.joints_held {
                        state.startup_step(2, "waiting", "等待全部关节的新鲜反馈；未发送目标");
                        publish_startup_bus_wait(safety, state, "等待全部关节的新鲜反馈；未发送目标");
                        tokio::time::sleep(STARTUP_RETRY_INTERVAL).await;
                        continue;
                    }
                    if !status.imu_ready {
                        publish_startup_bus_wait(safety, state, "等待 IMU 数据；确认融合就绪；未发送目标");
                        let delay = if imu_confirmation_reads > 0 {
                            imu_confirmation_reads -= 1;
                            state.startup_step(2, "waiting", "关节反馈已有效；确认 IMU 融合就绪；未发送目标");
                            period
                        } else {
                            state.startup_step(2, "waiting", "关节反馈已有效；IMU 仍未就绪，按原间隔等待；未发送目标");
                            STARTUP_RETRY_INTERVAL
                        };
                        tokio::time::sleep(delay).await;
                        continue;
                    }
                }
                state.startup_bus_failures.store(0, Ordering::Relaxed);
                state.startup_step(2, "success", "第一份有效关节与 IMU 反馈已读取");
                if attempt > 0 {
                    // Only worth a line if it had to wait — otherwise "control loop running"
                    // below already says everything, and this would just double it.
                    tracing::warn!(
                        attempt,
                        hz = 1.0 / period.as_secs_f64(),
                        "the motor bus answered; holding the pose found at startup"
                    );
                }
                return Some(sensors.positions);
            }
            Err(e) => {
                attempt += 1;
                // Published before sleeping, so `robot.health` can name the cause on the
                // very first failure rather than after the first log line.
                state.startup_bus_failures.store(attempt, Ordering::Relaxed);
                state.startup_step(2, "waiting", &e.to_string());
                publish_startup_bus_wait(safety, state, &e.to_string());
                if attempt == 1 || attempt.is_multiple_of(STARTUP_READ_LOG_EVERY) {
                    tracing::warn!(
                        error = %e,
                        attempt,
                        "no answer from the motor bus; waiting, not commanding anything"
                    );
                }
                tokio::time::sleep(STARTUP_RETRY_INTERVAL).await;
            }
        }
    }

    None
}

fn publish_startup_bus_wait<T: RobotIo>(safety: &Safety<T>, state: &RobotState, error: &str) {
    state.publish_startup_native(serde_json::json!({
        "build":feetech_commissioning::BUILD,"mode":"motion",
        "phase":"waiting_for_bus","error":error,
    }), safety.feetech_snapshot());
}

fn wants_walking_scale(twist: [f64; 3], body_active: bool) -> bool {
    !body_active && twist.iter().any(|v| v.abs() > 1e-6)
}

/// The tick.
///
/// ```text
/// read → observe (fall) → gate (deadman) → policy → safety.apply
/// ```
///
/// Safety holds the only `RobotIo`, so everything above it can propose targets and nothing
/// above it can command a motor.
///
/// A policy that failed to load is survivable, and deliberately so: the loop keeps running
/// at rate, holds its pose, and `robot.health` says why. The updater then rolls the release
/// back. The alternative — refusing to start — becomes a crashloop under
/// `Restart=always` and reaches the health gate as `Unreachable`, which blames the wrong
/// thing in the journal.
/// Load one mode's policy bundle, reporting why not.
///
/// `Ok(None)` is "no policy was wanted", which is healthy; `Err` is "one was wanted and could not
/// be loaded", which is not. Collapsing those two would either make a bench robot look broken or
/// let a release with an unusable bundle pass the health gate.
///
/// Separate from [`build_controller`] because two callers want opposite things from a failure.
/// Startup and a mode switch want it recorded as *the* policy error, which is unhealthy and gets
/// the release rolled back. A `robot.loadPolicy` wants the reason handed back so it can keep the
/// controller it already had — a robot must not lose its gait because somebody tried a file.
/// A policy change between being asked for and being applied.
///
/// The networks load on a thread of their own. `Policy::load` validates and warms up every
/// session, which is most of a second on the board, and this loop cannot stop for that: the
/// swap used to happen only at the home pose, where a stalled command stream cost nothing, but
/// a change to a network that is not driving now happens wherever the robot is — mid-sit,
/// mid-stride — and a walking robot whose targets stop arriving for a second falls over.
struct PendingSwap {
    change: intents::PolicyChange,
    /// The config the change asks for, from the one that is running.
    candidate: params::PolicyParams,
    cfg: params::ResolvedPolicy,
    /// The network that was driving when the request landed is one this change replaces. The
    /// robot goes home first and the new controller starts fresh there, as every change used to.
    /// Otherwise the new controller is swapped in wherever the robot is and continues from the
    /// old one's state — see [`Controller::carry_over`].
    disturbs: bool,
    loading: std::sync::mpsc::Receiver<Result<Option<Controller>, String>>,
    /// What the thread came back with, once it has.
    built: Option<Result<Option<Controller>, String>>,
}

impl PendingSwap {
    /// Collect the thread's answer if it has one. Called once a tick; never blocks.
    fn poll(&mut self) {
        if self.built.is_some() {
            return;
        }
        match self.loading.try_recv() {
            Ok(result) => self.built = Some(result),
            Err(std::sync::mpsc::TryRecvError::Empty) => {}
            Err(std::sync::mpsc::TryRecvError::Disconnected) => {
                self.built = Some(Err(
                    "the policy loading thread ended without a result".to_owned()
                ))
            }
        }
    }

    fn ready(&self) -> bool {
        self.built.is_some()
    }
}

/// Does a change replace the network that is driving the robot right now?
///
/// The report that made this a question: `policy load walk <file>`, a walk, a sit, then `policy
/// reset walk` — and the robot ramped to home and stood up. The reset was right about the config
/// and wrong about the robot: nothing it changed was running. The `sitstand` network had the
/// robot, and it was the same file before and after.
///
/// So a change is compared against what is driving, by the resolved path of that one network — or
/// the whole skill list when a skill is driving, because a skill is addressed by its index in it.
/// `None` driving, or a network that resolves to the same file, is a change the robot need not
/// move for.
///
/// A reload is the exception, and disturbs whatever is in motion: it exists for the case where
/// every path is unchanged and the bytes behind them are not, so the paths cannot say whether the
/// running network is affected. It is also the one change that is never issued while somebody is
/// trying a gait.
///
/// **A seated robot is disturbed by nothing.** The second report: `robotctl policy update` on a
/// robot sitting on the bench, and it ramped to home and stood up — the update ends in a reload,
/// and the reload took the mode switch's path because the sitstand network was driving. But the
/// home-first ramp exists to stop a network being swapped under a *moving* gait, and a seated
/// robot is parked: the network holds a static pose on a constant flag, and `busy()` already says
/// sitting is not travelling. Swapping bytes under that is exactly what `carry_over` was built
/// for — the seat, the flag and the filter anchor go across, and the next tick holds the same
/// pose from the same place. Standing it up to change a file it was not using was the surprise.
fn change_disturbs(
    driving: Option<&Driving>,
    change: &intents::PolicyChange,
    before: &params::ResolvedPolicy,
    after: &params::ResolvedPolicy,
) -> bool {
    let Some(driving) = driving else {
        return false;
    };
    if matches!(driving, Driving::Seated) {
        return false;
    }
    if matches!(change, intents::PolicyChange::Reload) {
        return true;
    }
    match driving {
        Driving::Walk => before.walk != after.walk,
        Driving::Stand => before.stand != after.stand,
        Driving::SitStand => before.sitstand != after.sitstand,
        Driving::Seated => false,
        Driving::GroundPick => before.ground_pick != after.ground_pick,
        Driving::Skill(_) => before.skills != after.skills,
    }
}

/// The config a change asks for, from the one that is running.
///
/// `None` when it cannot be read — a reload of a file that will not parse — which leaves the robot
/// exactly as it is. It is the caller's file and their mistake to fix, and dropping a working
/// policy set over a syntax error would be the worse of the two outcomes.
fn candidate_params(
    change: &intents::PolicyChange,
    current: &params::PolicyParams,
    params_path: &std::path::Path,
    slot_errors: &mut SlotErrors,
) -> Option<params::PolicyParams> {
    let mut candidate = current.clone();
    match change {
        intents::PolicyChange::Slot { slot, path } => candidate.set_slot(*slot, path.clone()),
        intents::PolicyChange::ResetAll => {
            for slot in Slot::ALL {
                candidate.set_slot(slot, None);
            }
        }
        // Re-read `[policy]` from disk, so a skill added since startup is one this robot has
        // without a restart.
        //
        // **Only `[policy]`, and the mode is kept.** The daemons read their config once at
        // startup and that stays true of everything else here — re-reading `[safety]` or
        // `[control]` under a running loop is a different and much larger promise. The mode is
        // carried over because `robot.setMode` deliberately does not write config: adopting the
        // file's mode here would undo a live switch as a side effect of adding a skill.
        intents::PolicyChange::Reload => match params::Params::load(params_path, false) {
            Ok(fresh) => {
                let mode = candidate.mode;
                candidate = fresh.policy;
                candidate.mode = mode;
                // A file may name a skill this board cannot load; the same check startup runs
                // drops it and reports degraded rather than failing.
                drop_unloadable_overrides(&mut candidate, slot_errors);
            }
            Err(e) => {
                tracing::error!(
                    error = %e,
                    path = %params_path.display(),
                    "reload: config will not parse; keeping what is running"
                );
                return None;
            }
        },
    }
    Some(candidate)
}

fn try_controller(
    policy_cfg: &params::ResolvedPolicy,
    limp_fall: bool,
) -> Result<Option<Controller>, PolicyError> {
    if !policy_cfg.enabled {
        tracing::warn!("policy disabled; holding the startup pose");
        return Ok(None);
    }
    {
        let tuning = Tuning {
            action_scale: policy_cfg.action_scale,
            standing_action_scale: policy_cfg.standing_action_scale,
            standing_gain_ratio: policy_cfg.standing_gain_ratio,
            gain: policy_cfg.gain,
            head_lowpass: policy_cfg.head_lowpass,
            legs_lowpass: policy_cfg.legs_lowpass,
        };
        let skills = SkillTuning {
            ground_pick_period: policy_cfg.ground_pick_period,
            ground_pick_end_phase: policy_cfg.ground_pick_end_phase,
            ground_pick_action_scale: policy_cfg.ground_pick_action_scale,
            ground_pick_gain_ratio: policy_cfg.ground_pick_gain_ratio,
            sitstand_rise_s: policy_cfg.sitstand_rise_s,
            sitstand_ramp_s: policy_cfg.sitstand_ramp_s,
            skills: policy_cfg.skills.clone(),
        };
        let paths = PolicyPaths {
            walk: policy_cfg.walk.clone(),
            stand: policy_cfg.stand.clone(),
            sitstand: policy_cfg.sitstand.clone(),
            ground_pick: policy_cfg.ground_pick.clone(),
            // Only the skills whose file resolves — a slot switched off with `"none"` is
            // already filtered out by `resolved_skills`.
            skills: policy_cfg
                .skills
                .iter()
                .filter_map(|skill| skill.resolved_path())
                .collect(),
        };
        match Policy::load(&paths, DEFAULT_STANDING_THRESHOLD) {
            Ok(mut policy) => {
                // Roller mode has no standing network — command magnitude stops selecting
                // it. Nothing else reserves it: limp-fall hands back by *letting* the
                // standing network be selected, which is what stands the robot up.
                // Zero twist continues walking; the stand slot is reserved for fallen recovery.
                policy.set_standing_disabled(policy_cfg.mode == params::Mode::Roller || limp_fall);
                tracing::warn!(
                    mode = policy_cfg.mode.as_str(),
                    walk = %policy_cfg.walk.display(),
                    stand = ?policy_cfg.stand.as_ref().map(|p| p.display().to_string()),
                    sitstand = ?policy_cfg.sitstand.as_ref().map(|p| p.display().to_string()),
                    ground_pick = ?policy_cfg.ground_pick.as_ref().map(|p| p.display().to_string()),
                    kicks = policy_cfg.kick_left.is_some() || policy_cfg.kick_right.is_some(),
                    roulade = ?policy_cfg.roulade.as_ref().map(|p| p.display().to_string()),
                    limp_fall,
                    "policy loaded"
                );
                let controller = Controller::new(policy, tuning, skills);
                Ok(Some(controller))
            }
            Err(e) => Err(e),
        }
    }
}

/// How many times the torque cut on the way to a power-off is tried before giving up.
const POWEROFF_TORQUE_ATTEMPTS: u32 = 3;

/// Cut torque before a power-off, and keep asking until every servo has heard.
///
/// This is the one bus write that has to land. The poweroff it precedes kills this process, so a
/// servo the cut did not reach stays stiff with nothing left running to tell it otherwise — and
/// a robot that sat down and switched off with its legs locked is exactly how a single dropped
/// ack presented, reported in the journal by the last tick that could have retried and acted on by
/// nobody. Torque writes are idempotent, so asking three times costs a few milliseconds on a tick
/// where the robot is sitting still, and it is the last thing this loop does that matters.
fn cut_torque_before_poweroff<T: RobotIo>(safety: &mut Safety<T>) {
    for attempt in 1..=POWEROFF_TORQUE_ATTEMPTS {
        match safety.set_torque(false) {
            Ok(()) => return,
            Err(e) => {
                tracing::warn!(error = %e, attempt, "cannot cut torque before power off")
            }
        }
    }
    tracing::error!(
        attempts = POWEROFF_TORQUE_ATTEMPTS,
        "torque may still be on; powering off anyway"
    );
}

/// Load the other mode's bundle, and only then say the mode changed.
///
/// `Policy::load` validates and warms up each network, so this blocks the loop for a moment.
/// Both callers are places where that costs nothing: a robot holding the home pose, or one with
/// no torque at all.
fn load_mode(
    target_code: u8,
    policy_params: &mut params::PolicyParams,
    policy_cfg: &mut params::ResolvedPolicy,
    controller: &mut Option<Controller>,
    limp_fall: bool,
    state: &RobotState,
    slot_errors: &SlotErrors,
) {
    let target = mode_of(target_code);
    let mut candidate = policy_params.clone();
    candidate.mode = target;
    let cfg = roller::resolved(candidate.resolved(), target_code);
    // A rejected or non-loadable roller model must never discard the working Walk
    // controller. No new mode is published before all networks are ready.
    let built = match try_controller(&cfg, limp_fall) {
        Ok(Some(controller)) => controller,
        Ok(None) => {
            tracing::error!(mode = target.as_str(), "mode switch refused: no policy controller loaded");
            return;
        }
        Err(error) => {
            tracing::error!(mode = target.as_str(), error = %error,
                "mode switch failed: preserving previous controller and mode");
            state.policy_change_error.store(Some(Arc::new(error.to_string())));
            return;
        }
    };
    *controller = Some(built);
    *policy_params = candidate;
    state.policy_error.store(None);
    state.policy_change_error.store(None);
    // Published together with the mode, and only after the load: a client that reads
    // `robot.mode` and gets the new one must not then be told the old mode's networks.
    state.policies.store(Arc::new(PolicyNames::of(&cfg)));
    state.mode.store(target_code, Ordering::Relaxed);
    state
        .policy_slots
        .store(Arc::new(slot_report(policy_params, &cfg, slot_errors)));
    *policy_cfg = cfg;
    tracing::warn!(
        mode = target.as_str(),
        loaded = controller.is_some(),
        "mode switch complete"
    );
}

/// [`try_controller`], with a failure recorded as *the* policy error.
///
/// The startup and mode-switch path: a policy that was wanted and would not load makes the robot
/// unhealthy, which is what gets a bad release rolled back rather than leaving a duck that holds
/// a pose and never walks again.
fn build_controller(
    policy_cfg: &params::ResolvedPolicy,
    limp_fall: bool,
    state: &RobotState,
) -> Option<Controller> {
    match try_controller(policy_cfg, limp_fall) {
        Ok(controller) => controller,
        Err(e) => {
            tracing::error!(error = %e, "policy unavailable; holding the pose");
            state.policy_error.store(Some(Arc::new(e.to_string())));
            None
        }
    }
}

async fn control_loop<T: RobotIo>(
    io: T,
    state: Arc<RobotState>,
    intents: Arc<Intents>,
    mut params: Params,
    // Where `[policy]` is re-read from on a reload, so adding a skill needs no restart.
    params_path: PathBuf,
    mut period: Duration,
    poweroff: PowerOff,
) {
    // Owned rather than borrowed from `params`, because neither the mode nor the slots stay
    // what the file said: `robot.setMode` replaces the mode, `robot.loadPolicy` replaces one
    // slot, and the line below drops any override this board cannot actually load.
    let feetech = params.bus.protocol == params::BusProtocol::Feetech;
    let initial_cfg = roller::resolved(params.policy.resolved(), mode_code(params.policy.mode));
    let mut safety = Safety::new(io, SafetyConfig {
        fall_gravity_z: params.safety.fall_gravity_z,
        fall_debounce: Duration::from_millis(params.safety.fall_debounce_ms),
        deadman: Duration::from_millis(params.safety.deadman_ms),
        gain_running: initial_cfg.gain,
        gain_limp: params.safety.gain_limp,
    });
    state.startup_step(2, "waiting", "等待第一份有效关节与 IMU 反馈；未发送目标");
    let Some(mut hold) = adopt_startup_pose(&mut safety, &state, period).await else { return; };
    let mut startup_pose_ready = true;
    state.startup_step(2, "success", "硬件初始化与第一份有效反馈完成");
    state.startup_step(3, "starting", "加载随包模型配置与推理运行时");
    let profile_error = selftrained_profile::configure(&mut params, !feetech).err();
    state.deployment_error.store(profile_error.as_ref().map(|s| Arc::new(s.clone())));
    let mut policy_params = params.policy.clone();
    let mut slot_errors = SlotErrors::default();
    // Contract errors disable model actions, not hardware sampling or IPC.
    if let Some(reason) = &profile_error {
        state.policy_error.store(Some(Arc::new(reason.clone())));
        state.startup_step(3, "failed", reason);
    } else {
        drop_unloadable_overrides(&mut policy_params, &mut slot_errors);
    }
    let mut policy_cfg = roller::resolved(policy_params.resolved(), mode_code(policy_params.mode));
    state.policies.store(Arc::new(PolicyNames::of(&policy_cfg)));
    state.policy_slots.store(Arc::new(slot_report(&policy_params, &policy_cfg, &slot_errors)));

    // Was the robot powered on already sitting? A seated duck has hips and knees folded
    // far from the standing pose. If so, the first bring-up rises via the sitstand network
    // instead of dragging the legs through the linear ramp — the ramp is for a robot that
    // is roughly standing.
    const LEG_JOINTS: [usize; 10] = [0, 1, 2, 3, 4, 10, 11, 12, 13, 14];
    let leg_deviation = LEG_JOINTS
        .iter()
        .map(|&j| (hold[j] - duck_control::deployment::home()[j]).abs())
        .sum::<f64>()
        / LEG_JOINTS.len() as f64;
    let mut seated_boot = leg_deviation > SEATED_BOOT_RAD;
    if seated_boot {
        tracing::warn!(
            deviation = format!("{leg_deviation:.2}"),
            "seated boot detected — will stand up via the sitstand policy"
        );
    }

    // Loaded once here and again on a mode switch — see `build_controller`.
    let mut controller = if profile_error.is_some() { None } else {
        build_controller(&policy_cfg, params.safety.limp_fall, &state)
    };
    if let Some(reason) = state.policy_error.load_full() {
        state.startup_step(3, "failed", reason.as_str());
    } else {
        state.startup_step(3, "success", if controller.is_some() { "随包模型可用" } else { "策略按配置关闭" });
    }
    state.bus_status.store(Some(Arc::new(serde_json::json!({"build":feetech_commissioning::BUILD,"mode":"motion","phase":"control"}))));
    state.startup_step(4, "starting", "等待首个 50 Hz 控制周期完成");

    let mut ticker = control_ticker(period);
    // `Skip`, not `Burst` and not `Delay`.
    //
    // `Burst` replays a backlog back to back, stacking motor commands — clearly wrong. But
    // `Delay` is wrong too, and less obviously: it schedules the next tick at *now + period*
    // after each one, so every tick's wakeup latency is added to the period rather than
    // absorbed. A few milliseconds of scheduler jitter becomes a permanent rate loss.
    //
    // Measured, not reasoned about: with `Delay` this loop reported 43.1 Hz against a 50 Hz
    // target and `missed = 0` — not overrunning its work, just being rescheduled late every
    // time. With a real bus read costing 3–8 ms it would have been nearer 35 Hz, and it
    // would have looked like a hardware problem.
    //
    // `Skip` keeps the original schedule and drops missed ticks, which is what a control
    // loop wants: no backlog, no drift.

    let mut window_start = Instant::now();
    let mut window_ticks = 0u64;
    let mut last_summary = Instant::now();
    // Dropped bus reads: when one was last reported, how many have gone unreported since, and how
    // many happened in this summary window. See [`BUS_DROP_QUIET`].
    let mut last_bus_drop: Option<Instant> = None;
    let mut bus_drops_quiet = 0u32;
    let mut bus_drops_window = 0u32;
    let mut was_driving = false;
    let mut home_recovery = false;
    let mut home_start_guard = home_start::Guard::default();
    let mut policy_enable_latched = false;
    let mut policy_enable_generation = 0;
    let mut bringup = Bringup::Limp;
    let initial_snap = intents.snapshot();
    let mut controller_host = controller_host::ControllerHost::new(
        &state.controller_plane,
        initial_snap.stop_generation,
        initial_snap.enabled,
    );
    // A mode switch in flight: the mode to end up in, once the robot is home. `None` the rest of
    // the time, which is nearly always.
    let mut mode_change: Option<u8> = None;
    let mut roller_heading = roller::Heading::default();
    // A policy load in flight, for the same reason and on the same path as `mode_change`: the
    // robot goes home first, and the swap happens there.
    let mut pending_swap: Option<PendingSwap> = None;

    // Command smoothing stays at the trained 50 Hz policy rate, not the motor rate.
    let mut policy_clock = policy_clock::PolicyClock::default();
    let mut previous_tick = None;
    let mut cached_builtin_step: Option<([f64; NUM_JOINTS], u16, bool, std::borrow::Cow<'static, str>)> =
        None;
    let cmd_alpha = params.control.cmd_alpha.clamp(0.0, 1.0);
    let head_alpha = params.control.head_alpha.clamp(0.0, 1.0);
    // Whether measured velocity and load go on the state stream. Read once: it is a startup
    // setting like the rest of `[control]`, and `robotctl configure` writing the file takes
    // effect on the next start of the daemon, not mid-tick.
    let publish_measurements = params.control.publish_velocity_and_load;
    let mut twist_ema = [0.0f64; 3];
    let mut head_ema = [0.0f64; 4];
    let mut body_ema = [0.0f64; 3];

    // Coasting over a dropped bus read, and where the robot actually is.
    //
    // `known_positions` is updated from every sample that arrives and is what a fallback
    // holds. It used to be `hold`, which is only assigned when driving *stops* — and the
    // assignment needed a sample, which is the one thing a failed read does not have. So a
    // drop mid-stride held whatever `hold` was last set to, which after bring-up is the home
    // pose: one tick of "snap to standing" at full gain, mid-motion.
    let mut coast = Coast::new();
    let mut stopped_driving_at: Option<Instant> = None;

    // Contact odometry, ticked at the loop's own rate on the sample the loop already
    // read — the prototype ran it at 100 Hz on extra bus reads, which is exactly the
    // bus pressure the spasms investigation taught this loop not to add.
    let mut odometry = odometry::Odometry::alpha();

    // The sit-then-power-off sequence.
    let mut shutdown_sit: Option<Instant> = None;
    let mut powered_off = false;
    let mut warned_imu_warming = false;

    // Limp-fall (`[safety] limp_fall`): the predictor that sees a fall start, and where the
    // sequence it drives has got to. Built whether or not the mode is on — it costs a
    // multiply-subtract per tick, and having the numbers computed on every robot is what
    // makes the thresholds tunable against a recording from a robot that was not running
    // the mode.
    let mut falling = FallPredictor::new(FallPredictorConfig {
        tilt_z: params.safety.limp_fall_tilt_z,
        predicted_z: params.safety.limp_fall_predict_z,
        lookahead: Duration::from_millis(params.safety.limp_fall_lookahead_ms),
        debounce: Duration::from_millis(params.safety.limp_fall_debounce_ms),
    });
    let limp_fall_still = Duration::from_millis(params.safety.limp_fall_still_ms);
    let limp_fall_max = Duration::from_millis(params.safety.limp_fall_max_ms);
    let limp_fall_pose = Duration::from_millis(params.safety.limp_fall_pose_ms);
    let mut limp_fall = LimpFall::Idle;

    // The voice, and the ear. Both optional equipment: a robot without a codec or a bank
    // walks identically — the player degrades to a debug line, and the mic worker is only
    // spawned when configured, with its own retry loop when arecord flaps.
    let mut voice = params
        .audio
        .enabled
        .then(|| sound::Sound::new(params.audio.bank.clone(), params.audio.device.clone()));
    let pet: Option<pet_detect::worker::PetHandle> = if params.audio.enabled
        && params.audio.pet_detect_resolved(params.policy.mode)
        && let Some(model) = params.audio.pet_model_resolved()
        && model.exists()
    {
        match pet_detect::worker::PetHandle::spawn(pet_detect::worker::PetConfig {
            alsa_device: params.audio.capture_device(),
            model_path: model.clone(),
            enter_threshold: params.audio.pet_enter_threshold,
            exit_threshold: params.audio.pet_exit_threshold,
        }) {
            Ok(handle) => {
                tracing::warn!(model = %model.display(), "petting detection listening");
                Some(handle)
            }
            Err(e) => {
                // Not unhealthy: the classifier is a feature, not the robot. A missing
                // model on a release that ships one is caught by the packaging tripwires.
                tracing::warn!(error = %e, "petting detection unavailable");
                None
            }
        }
    } else {
        // Configured on but nothing to run: a bench robotd, a board that predates the
        // model, or audio off. Quietly so on purpose — the mic is optional equipment.
        None
    };

    // The theremin. `[theremin] enabled` is off by default, so on most ducks this is `None`
    // and nothing here subscribes to depth at all — `tofd` keeps its own counsel, and
    // `robotctl monitor` is unaffected either way, since it subscribes to `tofd` itself.
    //
    // On a duck that has turned it on, the depth reader starts *now* and parks on `tofd`'s
    // socket whether or not anyone ever asks for an instrument: one blocked read costs
    // nothing, and connecting lazily would make the first arming window wait for a
    // connection as well as for frames — a second of silence that reads as a broken feature.
    // Also off when audio is off, since a theremin with no voice is a mouth opening for no
    // reason.
    let mut theremin = (params.theremin.enabled && params.audio.enabled)
        .then(|| theremin::Theremin::spawn(params.theremin.socket.clone(), params.theremin.hand()));
    // How far the beak is open for the chorale, slewed across ticks — see where it is written.
    let mut chorale_mouth = 0.0f64;
    // And how the head sways while singing, applied to the next tick's command.
    let mut chorale_head = [0.0f64; 4];

    // The note the theremin is holding, kept across ticks so a hand leaving the frame fades
    // the note at its own pitch instead of gliding to the bottom of the range on its way out.
    let mut theremin_hz = 0.0f64;

    // The chorale. Off unless the config opted in — see `[chorale] accept`, and note that off
    // means putting nothing on the air rather than declining politely.
    let mut chorale = (params.chorale.accept && params.audio.enabled)
        .then(|| {
            let personality = voice.as_mut().and_then(|v| v.personality())?;
            // `DUCK_CHORALE_PIECE=<id>` pins the conductor's pick — a bench lever for testing
            // one piece, read once like everything else about this process's configuration.
            let forced_piece = std::env::var("DUCK_CHORALE_PIECE")
                .ok()
                .and_then(|v| v.parse::<u8>().ok());
            Some(chorale::Chorale::new(
                personality.pitch_center_hz,
                personality.seed,
                forced_piece,
            ))
        })
        .flatten();
    if chorale.is_some() {
        tracing::warn!("chorale: this robot will sing with others");
    }

    // Say hello in this robot's own voice as the control loop comes up, as the prototype
    // does — the greet is also the audible "robotd is running" on a headless board. Its
    // own switch, because the reason to want it gone (restarting the daemon all day) is
    // not a reason to give up the triggers and the mic that `audio.enabled = false` takes
    // with it.
    if let Some(voice) = voice.as_mut()
        && params.audio.greet
    {
        voice.play("greet", false);
    }

    // When the joints in `sensors` were actually read, `CLOCK_MONOTONIC` ns — the clock
    // `tof.frame` and a mapper share. Stamped at the read, not at publish, because
    // `controller.step()` (an ONNX forward pass) sits between the two and would bias every
    // `robot.state` timestamp by one inference otherwise. It rides the coast: a coasted tick
    // republishes the last fresh sample, so it must republish that sample's read time too.
    let mut sensors_read_ns = 0u64;
    // ID 200 is only on the bus when the trunk IMU is the bus board.
    let mut communication_stats = communication_stats::CommunicationStats::new(
        duck_control::model::JOINT_IDS
            .into_iter()
            .chain((params.trunk_imu.source == params::TrunkImuSource::Bus).then_some(200)),
    );
    let raw_port: Arc<str> = Arc::from(params.bus.port.as_str());
    let mut raw_models = raw_stream::ModelCache::default();
    let mut motion_report_started = false;
    let mut command_outcome = command_outcome::CommandOutcome::default();
    while !state.shutdown.load(Ordering::Relaxed) {
        ticker.tick().await;
        let tick_start = Instant::now();
        let measured_dt = duck_control::controller::bounded_dt(previous_tick
            .map_or(period, |at| tick_start.saturating_duration_since(at)));
        previous_tick = Some(tick_start);
        let policy_due = policy_clock.due(tick_start, period);

        let read_at = proto::clock::monotonic_ns();
        let (mut fresh, mut read_error) = match safety.read() {
            Ok(sensors) => {
                state.consecutive_errors.store(0, Ordering::Relaxed);
                if !startup_pose_ready {
                    hold = sensors.positions;
                    startup_pose_ready = true;
                    seated_boot = LEG_JOINTS
                        .iter()
                        .map(|&j| (hold[j] - duck_control::deployment::home()[j]).abs())
                        .sum::<f64>()
                        / LEG_JOINTS.len() as f64
                        > SEATED_BOOT_RAD;
                }
                sensors_read_ns = read_at;
                (Some(sensors), None)
            }
            Err(e) => {
                let n = state.consecutive_errors.fetch_add(1, Ordering::Relaxed) + 1;
                bus_drops_window += 1;

                // A run of them is a fault, and stays as loud as it was: every tenth, at once.
                // An isolated drop is ordinary, and `consecutive` resets on the next good read —
                // so `n == 1` was true of every drop on a bus that recovers each time, and
                // logging on it filled the journal. One line per [`BUS_DROP_QUIET`], saying how
                // many it stands for.
                let a_run = n.is_multiple_of(10);
                let due = last_bus_drop.is_none_or(|at| at.elapsed() >= BUS_DROP_QUIET);
                if a_run || due {
                    tracing::warn!(
                        error = %e,
                        consecutive = n,
                        // Zero on a run, and on the first drop after a quiet spell. Non-zero is
                        // the rate: that many more happened and were not worth their own lines.
                        also = bus_drops_quiet,
                        "bus read failed"
                    );
                    last_bus_drop = Some(Instant::now());
                    bus_drops_quiet = 0;
                } else {
                    bus_drops_quiet += 1;
                }
                (None, Some(e.to_string()))
            }
        };

        // Coast over a dropped read on the last good sample — see [`COAST_TICKS`]. The
        // distinction between "fresh" and "what the policy steps from" matters twice below:
        // safety only observes fresh samples, so a repeat cannot feed the fall debounce, and
        // `known_positions` only advances on fresh ones, so a coasted tick cannot pretend to
        // know where the joints have moved to.
        let mut sensors = coast.sample(fresh);

        if let Some(fresh) = fresh.as_ref() {
            safety.observe(fresh, period);
            // Only once the orientation filter has converged: seeding the anchor from a
            // quaternion that is still swinging would put the world origin somewhere the
            // robot never was. A coasted tick is skipped too — repeating a stale sample
            // into the estimator would tell it the robot froze, which it did not.
            if safety.imu_ready() {
                odometry.update(&fresh.positions, fresh.imu.quat);
            }
        }
        state.fallen.store(safety.fallen(), Ordering::Relaxed);
        if feetech {
            state.imu_ready.store(safety.imu_ready(), Ordering::Relaxed);
        }

        // As upstream: IMU readiness gates policy inference below; it does not
        // manufacture a robot.relax request. Failed observations coast then hold.
        let mut snapshot = intents.snapshot();
        let (gated, deadman) = safety.gate(snapshot.command, snapshot.twist_age);
        let mut limits: Vec<duck_control::safety::Limit> = deadman.into_iter().collect();

        // An explicit `robot.init` / `robot.relax`, taken once.
        //
        // Before the enable-driven bring-up below, so a `relax` that arrives in the same tick as a
        // still-set `enabled` flag wins — `request_relax` clears that flag, and reading the request
        // first means the order cannot invert.
        let power_request = intents.take_power_request();
        match power_request {
            // The power-off has been asked for and torque is off. Standing the robot up now would
            // hand the poweroff a robot mid-ramp, stiff, which is the outcome the sit exists to
            // avoid.
            Some(intents::PowerRequest::Init) if powered_off => {
                tracing::warn!("robot.init ignored: the robot is powering off")
            }
            Some(intents::PowerRequest::Init) => {
                if feetech && bringup == Bringup::Ready {
                    // Keep the absolute destination even when this HOME request
                    // lands after a sensor pause; the backend still owns blind holds.
                    hold = duck_control::deployment::home();
                }
                if feetech && let Some(controller) = controller.as_mut() {
                    // HOME owns the target now. A stale seat/skill must not resume
                    // when the next Start enables the walking policy.
                    controller.reset_for_home();
                }
                match (bringup, safety.confirmed_torque(), sensors.as_ref()) {
                    // Unlike `enable`, this needs no policy: "stand up" is a reasonable thing to ask of
                    // a robot with no walking network at all, and it is what a bench robot needs before
                    // anything else can be tested.
                    //
                    // Keyed on the torque readback, not on `bringup`: after a partial
                    // `robot.relax` the ramp state can still say `Ready` while every servo
                    // is limp, and a "re-home from the current pose" then ramps for two
                    // seconds with every write suppressed and never energises anything.
                    (_, _, Some(sensors)) if safety.confirmed_torque() != Some(true) => {
                        // An interrupted relax can leave the backend owing a pre-arm
                        // restoration, which its arm path refuses to override ("relax
                        // first"). Discharge it here, while the robot is confirmed off and
                        // nothing can move, rather than leaving `init` a silent no-op.
                        if safety.confirmed_torque() == Some(false)
                            && safety
                                .feetech_control_status()
                                .is_some_and(|status| status.restore_pending)
                            && let Err(e) = safety.set_torque(false)
                        {
                            tracing::warn!(
                                error = %e,
                                "robot.init: could not discharge a pending gain restoration"
                            );
                        }
                        match safety.set_torque(true) {
                            Ok(()) => {
                                if !feetech
                                    && seated_boot
                                    && controller.as_ref().is_some_and(|c| c.has_sitstand())
                                {
                                    seated_boot = false;
                                    tracing::warn!(
                                        "robot.init: seated boot — rising via the sitstand policy"
                                    );
                                    controller
                                        .as_mut()
                                        .expect("checked above")
                                        .begin_boot_rise();
                                    bringup = Bringup::Ready;
                                } else {
                                    tracing::warn!(
                                        ?HOME_RAMP,
                                        "robot.init: torque on, ramping to home"
                                    );
                                    bringup = Bringup::Homing {
                                        from: sensors.positions,
                                        since: tick_start,
                                    };
                                }
                            }
                            Err(e) => tracing::warn!(error = %e, "cannot enable torque"),
                        }
                    }
                    // Already up (or up but with stale ramp bookkeeping): ramp back to home
                    // from wherever the joints are, as the prototype's init_position always
                    // does — Start on a robot stopped mid-crouch must not hand the policy
                    // that crouch as its starting pose. The policy holds off while Homing
                    // runs and resumes at Ready.
                    (Bringup::Ready | Bringup::Limp | Bringup::TorqueUnknown, _, Some(sensors)) => {
                        tracing::warn!(?HOME_RAMP, "robot.init: re-homing from the current pose");
                        bringup = Bringup::Homing {
                            from: sensors.positions,
                            since: tick_start,
                        };
                    }
                    // Mid-ramp, or no sample to ramp from: nothing to do, and saying so beats
                    // a silent no-op.
                    (state, _, _) => tracing::info!(?state, "robot.init: nothing to bring up"),
                }
            }
            Some(intents::PowerRequest::Home) => {
                if bringup == Bringup::Ready && !powered_off {
                    // Explicit policy-off retains its direct HOME target. It must
                    // work even when a blind bus already cleared `was_driving`, and on
                    // every backend: `robot.enable(false)` answers with the home pose.
                    if let Some(controller) = controller.as_mut() {
                        controller.reset_for_home();
                    }
                    hold = duck_control::deployment::home();
                }
            }
            Some(intents::PowerRequest::Relax) => {
                // `robot.relax` is a torque-off request, so what the loop may claim is
                // decided by the hardware readback, never by the disarm call's own return:
                // a lost register-48 restoration after a successful torque-off is a limp
                // robot, while a dropped servo readback is not.
                if let Err(e) = safety.set_torque(false) {
                    tracing::warn!(error = %e, "cannot cut torque; the robot is still powered");
                }
                was_driving = false;
                if feetech && let Some(controller) = controller.as_mut() {
                    // A stopped policy-origin LB must not leave a frozen
                    // active timer that blocks the next limp recovery.
                    controller.reset_for_home();
                }
                match safety.confirmed_torque() {
                    Some(false) => {
                        tracing::warn!("robot.relax: torque off");
                        // Back to the start, so the next `init` or Start ramps from where
                        // the robot ends up rather than assuming it is still at HOME.
                        bringup = Bringup::Limp;
                    }
                    // Torque is on, or the cut could not be confirmed. Either way the
                    // ramp bookkeeping is a lie: cancel it instead of finishing to
                    // `Ready` with a servo still stiff (or a limp robot hidden by the
                    // state machine).
                    state => {
                        tracing::warn!(?state, "robot.relax: torque state unconfirmed");
                        bringup = Bringup::TorqueUnknown;
                        hold = coast.known_positions(hold);
                    }
                }
            }
            None => {}
        }

        // `robot.rebootMotors`: torque off everywhere, then REBOOT the named servos (every servo
        // when none are named). The rebooted servos are off the bus for a few hundred milliseconds
        // — the reads fail and the loop coasts through it — and come back with torque off and
        // EEPROM gains; the forgotten gain cache makes the next write restore the gains, and the
        // robot is back at limp, so the next `init` or Start brings it up like a fresh boot. Torque
        // off first on purpose: a tripped servo is usually a leg, and a robot standing on the other
        // leg while one reboots is not a robot to leave standing.
        let reboot_request = intents.take_reboot_motors();
        let rebooting = reboot_request.is_some();
        if let Some(ids) = reboot_request {
            let ids: Vec<u8> = if ids.is_empty() {
                duck_control::model::JOINT_IDS.to_vec()
            } else {
                ids
            };
            if let Err(e) = safety.set_torque(false) {
                tracing::warn!(error = %e, "robot.rebootMotors: torque off failed on a servo; rebooting anyway");
            }
            match safety.reboot_motors(&ids) {
                Ok(()) => tracing::warn!(
                    ?ids,
                    "robot.rebootMotors: rebooted; init or Start brings the robot up"
                ),
                Err(e) => tracing::warn!(error = %e, ?ids, "robot.rebootMotors: failed part-way"),
            }
            bringup = Bringup::Limp;
            was_driving = false;
        }

        // A power/cancel request can arrive after the top-of-tick snapshot. Use
        // its current enable state before considering a new LB edge.
        snapshot = intents.snapshot();
        let recovery_request = intents.take_home_skill();
        if home_recovery {
            let finished = !controller
                .as_ref()
                .is_some_and(|c| c.skill_has_time("stand_test"));
            if !snapshot.enabled || bringup != Bringup::Ready || powered_off || finished {
                intents.set_enabled(false);
                snapshot.enabled = false;
                home_recovery = false;
                if let Some(controller) = controller.as_mut() {
                    controller.reset_for_home();
                }
                hold = duck_control::deployment::home();
                tracing::warn!(finished, "manual recovery ended; returning HOME");
            }
        }

        // One-shot skill requests, taken once per tick like the power request. They need a
        // driving robot — the prototype's buttons likewise did nothing until the policy ran.
        let requests = intents.take_skills();
        if requests.any() {
            match controller.as_mut() {
                Some(controller)
                    if snapshot.enabled && bringup == Bringup::Ready && shutdown_sit.is_none() =>
                {
                    let outcome = |what: &str, result: Result<(), &'static str>| match result {
                        Ok(()) => tracing::warn!(skill = what, "skill started"),
                        Err(reason) => tracing::warn!(skill = what, reason, "skill refused"),
                    };
                    if requests.ground_pick && !home_recovery && !safety.fallen() {
                        outcome("ground_pick", controller.start_ground_pick());
                    }
                    if requests.sit_toggle && !home_recovery {
                        match controller.sit_toggle() {
                            Ok(direction) => tracing::warn!(direction, "sit toggle"),
                            Err(reason) => tracing::warn!(reason, "sit toggle refused"),
                        }
                    }
                    // The configurable one-shots, in priority order. A held button lands here
                    // every tick, so only the *start* of one is journal-worthy: `Ok(false)` is a
                    // chain refresh and stays quiet.
                    for index in requests.requested() {
                        let name = controller
                            .skill_names()
                            .get(index)
                            .cloned()
                            .unwrap_or_else(|| index.to_string());
                        if home_recovery && name != "stand_test" {
                            continue;
                        }
                        match controller.start_skill(index) {
                            Ok(true) => tracing::warn!(skill = %name, "skill started"),
                            Ok(false) => {}
                            Err(reason) => {
                                tracing::debug!(skill = %name, reason, "skill refused");
                            }
                        }
                    }
                }
                _ => tracing::info!("skill request ignored: the policy is not driving"),
            }
        }

        // Sounds: the wheee hold as a level, then the one-shot tags queued by clients. In
        // that order, because the ride owns the PCM while it lasts — the one-shots have to
        // see the ride this tick started (they wait) or the release this tick did (they
        // play). The hold is held only while `padd`'s re-notifications stay fresh; a client
        // that dies mid-ride leaves a ride that lands rather than one that loops forever.
        if let Some(voice) = voice.as_mut() {
            let hold = if powered_off {
                intents::WheeeHold::Released
            } else {
                intents.wheee_hold()
            };
            voice.theremin_settle();
            voice.wheee(hold);
            for tag in intents.take_sounds() {
                voice.play(tag.as_str(), false);
            }

            // Petting: coo, exactly when the prototype coos — not fallen, no scripted move
            // in flight. The verdict is used bare here (not the armed fall gate): this is a
            // sound cue, and cooing while face-down would be worse than staying quiet.
            if let Some(pet) = pet.as_ref() {
                while let Some(ev) = pet.try_recv_event() {
                    match ev {
                        pet_detect::PettingEvent::Start => {
                            let calm =
                                !safety.fallen() && controller.as_ref().is_none_or(|c| !c.busy());
                            if calm {
                                tracing::info!("petting started");
                                voice.play("coo", false);
                            } else {
                                tracing::debug!("petting detected (ignored: busy or down)");
                            }
                        }
                        pet_detect::PettingEvent::End => tracing::debug!("petting ended"),
                    }
                }
                // Ambient sound events have no consumer until the autonomous brain arrives;
                // surfaced at debug so mic tuning on a bench has data to look at.
                while let Some(ev) = pet.try_recv_sound() {
                    tracing::debug!(event = ?ev, "ambient sound");
                }
            }
        }

        // A drive-mode switch: `robot.setMode`, which the pad's held D-pad up sends.
        //
        // The robot goes back to its home pose first and the policies load there, for the reason
        // the prototype relaunched into pose 0: swapping the network under a moving gait means the
        // next tick is a different policy's idea of what the legs were doing. Torque stays on
        // throughout — the robot holds itself up across the swap rather than sitting down.
        let mode_request = intents.take_mode_switch();
        let mode_requested = mode_request.is_some();
        if let Some(code) = mode_request {
            let target = mode_of(code);
            if code == state.mode.load(Ordering::Relaxed) {
                tracing::info!(
                    mode = target.as_str(),
                    "already in that mode; nothing to switch"
                );
            } else if mode_change.is_some() {
                tracing::warn!(mode = target.as_str(), "a mode switch is already in flight");
            } else if pending_swap.is_some() {
                // The other half of the guard on the policy change below. A change is derived
                // from the params that are running, so a switch accepted now would rebuild
                // everything at the home pose and then have the load land on top of it, putting
                // the old mode's params, networks and slot report back with `robot.mode` still
                // saying the new one.
                tracing::warn!(
                    mode = target.as_str(),
                    "mode switch refused: a policy change is still loading; ask again when it lands"
                );
            } else if shutdown_sit.is_some() || powered_off {
                // The robot is on its way down. Homing from inside the sit would stand it back
                // up at gain, and the sit would then cut the torque out from under it: the shape
                // of #159, by a third door after `robot.init` and the enable-driven bring-up.
                tracing::warn!(
                    mode = target.as_str(),
                    "mode switch refused: the robot is shutting down"
                );
            } else {
                // What happens next depends on where the robot is, so the line a human reads off
                // it should too: a limp robot swaps where it stands and does not move, and saying
                // "going home" about that describes a ramp nobody is going to see.
                if bringup == Bringup::Limp {
                    tracing::warn!(
                        from = policy_params.mode.as_str(),
                        to = target.as_str(),
                        "mode switch: swapping the policies now; the robot is limp and stays limp"
                    );
                } else {
                    tracing::warn!(
                        from = policy_params.mode.as_str(),
                        to = target.as_str(),
                        "mode switch: going home before loading the other policies"
                    );
                }
                // The prototype's cue, and worth keeping: one quack for walking, two for roller,
                // so the robot says which mode it is going to without anybody reading a log.
                if let Some(voice) = voice.as_mut() {
                    voice.play("chirp", false);
                    if target == Mode::Roller {
                        voice.play("chirp", false);
                    }
                }
                mode_change = Some(code);
            }
        }

        // A switch in flight, taken from whatever state the robot is in. Every tick rather than
        // only on the tick the request landed, because the two things it needs are not always
        // there on that tick, and a request that could not be acted on must wait rather than
        // vanish: it used to arm `mode_change` and do nothing else on a blind tick, and nothing
        // looked at `mode_change` again until the robot next homed for some other reason, with
        // every later request refused as "already in flight".
        //
        // Waiting is what makes "the robot went down while a switch was pending" a state of its
        // own, and the gate for it belongs here rather than in the arms below: every state the
        // robot can reach while waiting gets the same answer, and none of them can be written
        // without one. The request site refuses a switch on a robot that is shutting down; a
        // switch that was already waiting when the shutdown began is that same request arriving
        // late, and `robot.init` is turned away on this path for the same reason.
        if let Some(target_code) = mode_change {
            let target = mode_of(target_code);
            if shutdown_sit.is_some() || powered_off {
                mode_change = None;
                tracing::warn!(
                    mode = target.as_str(),
                    "mode switch dropped: the robot is shutting down"
                );
            } else {
                match bringup {
                    // Ramping. The end of the ramp does the swap, with the robot still at home.
                    Bringup::Homing { .. } | Bringup::TorqueUnknown => {}
                    // Nothing is moving, so there is no gait to protect and no home to ramp to.
                    // Swap now and stay limp: `Ready` means torque on and at home, and a ramp
                    // written to servos nobody powered is neither. Going through `Homing` from
                    // here used to leave the robot `Ready` with no torque write, so the next
                    // Start found no bring-up to do and the policy drove a robot that could
                    // not move.
                    Bringup::Limp => {
                        mode_change = None;
                        load_mode(
                            target_code,
                            &mut policy_params,
                            &mut policy_cfg,
                            &mut controller,
                            params.safety.limp_fall,
                            &state,
                            &slot_errors,
                        );
                    }
                    // Home the robot with the machinery `init` and a fall recovery already use: it
                    // ramps per tick, and `driving` is false until it reaches Ready. From a sample,
                    // which is where the ramp starts, so a blind tick waits for the next one.
                    Bringup::Ready => {
                        if let Some(sensors) = sensors.as_ref() {
                            bringup = Bringup::Homing {
                                from: sensors.positions,
                                since: tick_start,
                            };
                        }
                    }
                }
            }
        }

        // A policy change: `robot.loadPolicy`. The networks load on their own thread, and where
        // the swap then happens depends on what is driving — see `change_disturbs`.
        //
        // A change to the network that has the robot takes the mode switch's path and for the
        // same reason: swapping a network under a moving gait means the next tick is a different
        // policy's idea of what the legs were doing. So the robot goes home first and the swap
        // happens there, torque on throughout. A change to any other network is swapped in
        // wherever the robot is, carrying the running state across, so a `walk` reset under a
        // seated robot is a config change and not a stand-up.
        let policy_change_request = intents.take_policy_change();
        let policy_change_requested = policy_change_request.is_some();
        if let Some(change) = policy_change_request {
            if mode_change.is_some() || pending_swap.is_some() {
                tracing::warn!("a policy change is already in flight; ignoring this one");
            } else if shutdown_sit.is_some() {
                // A change to the network driving takes the mode switch's path home, and from
                // inside the sit that stands the robot up at gain until the sit cuts the torque
                // out from under it: the shape of #159, by one more door. Nothing about a
                // shutdown wants a new network.
                tracing::warn!(
                    change = describe_change(&change),
                    "policy change refused: the robot is shutting down"
                );
            } else if let Some(candidate) =
                candidate_params(&change, &policy_params, &params_path, &mut slot_errors)
            {
                let cfg = roller::resolved(candidate.resolved(), state.mode.load(Ordering::Relaxed));
                // Only a network that stepped last tick counts as driving: a robot that is
                // disabled, limp or mid-ramp has nothing running that a swap could interrupt.
                let driving = if was_driving {
                    controller.as_ref().and_then(|c| c.driving())
                } else {
                    None
                };
                let disturbs = change_disturbs(driving.as_ref(), &change, &policy_cfg, &cfg);
                let (tx, rx) = std::sync::mpsc::sync_channel(1);
                let load_cfg = cfg.clone();
                let limp_fall = params.safety.limp_fall;
                let spawned = std::thread::Builder::new()
                    .name("policy-load".to_owned())
                    .spawn(move || {
                        // A receiver that has gone away is a loop that has stopped; nothing
                        // to do with the result then.
                        let _ = tx
                            .send(try_controller(&load_cfg, limp_fall).map_err(|e| e.to_string()));
                    });
                match spawned {
                    Err(e) => tracing::error!(
                        change = describe_change(&change),
                        error = %e,
                        "cannot start loading the policy; keeping what is running"
                    ),
                    Ok(_) => {
                        if disturbs {
                            tracing::warn!(
                                change = describe_change(&change),
                                driving = %driving.as_ref().map_or_else(String::new, |d| d.to_string()),
                                "policy change replaces the network driving: going home before swapping"
                            );
                            // Home first only when the robot is actually up. The ramp exists to
                            // stop a network being swapped under a moving gait, and a robot
                            // lying limp on a bench has no gait to protect — while standing one
                            // up because somebody loaded a file would be a surprise of its own,
                            // and on a table a nasty one. So the swap below waits for the ramp
                            // when there is one and happens as soon as the load lands when
                            // there is not.
                            if bringup == Bringup::Ready
                                && let Some(sensors) = sensors.as_ref()
                            {
                                bringup = Bringup::Homing {
                                    from: sensors.positions,
                                    since: tick_start,
                                };
                            }
                        } else {
                            tracing::warn!(
                                change = describe_change(&change),
                                driving = %driving.as_ref().map_or_else(|| "nothing".to_owned(), |d| d.to_string()),
                                "policy change leaves the network driving alone: swapping in place"
                            );
                        }
                        pending_swap = Some(PendingSwap {
                            change,
                            candidate,
                            cfg,
                            disturbs,
                            loading: rx,
                            built: None,
                        });
                    }
                }
            }
        }
        if let Some(pending) = pending_swap.as_mut() {
            pending.poll();
        }

        // The sit-then-power-off sequence: `robot.shutdown`, or a genuinely empty pack.
        // The battery reading is a ~10 s EMA refreshed once a second, so a load sag cannot
        // reach the floor — a pack that gets there is spent.
        let battery_v = f64::from_bits(state.battery_v.load(Ordering::Relaxed));
        let battery_empty = params.safety.battery_empty_shutdown
            && battery_v > 0.0
            && battery_v <= duck_control::model::BATTERY_EMPTY_V;
        if !powered_off && shutdown_sit.is_none() && (intents.take_shutdown() || battery_empty) {
            let can_sit = snapshot.enabled
                && bringup == Bringup::Ready
                && !safety.fallen()
                && controller.as_ref().is_some_and(|c| c.has_sitstand());
            if can_sit {
                tracing::warn!(battery_empty, "shutdown: sitting down before power off");
                // Goodbye peck; non-blocking — it plays out during the sit.
                if let Some(voice) = voice.as_mut() {
                    voice.play("peck", false);
                }
                controller
                    .as_mut()
                    .expect("can_sit checked the controller")
                    .begin_shutdown_sit();
                shutdown_sit = Some(tick_start);
            } else {
                tracing::warn!(battery_empty, "shutdown: cutting torque and powering off");
                cut_torque_before_poweroff(&mut safety);
                // Goodbye peck; blocking, so it is heard before the poweroff kills this
                // process's cgroup. The one deliberate block in the loop, on its last tick.
                if let Some(voice) = voice.as_mut() {
                    voice.play("peck", true);
                }
                intents.set_enabled(false);
                bringup = Bringup::Limp;
                powered_off = true;
                poweroff();
            }
        }
        let shutdown_sit_hold = controller.as_ref().map_or(SHUTDOWN_SIT, |c| {
            Duration::from_secs_f64(c.shutdown_sit_secs())
        });
        if let Some(started) = shutdown_sit
            && !powered_off
            && tick_start.duration_since(started) >= shutdown_sit_hold
        {
            tracing::warn!("sit complete: cutting torque and powering off");
            cut_torque_before_poweroff(&mut safety);
            intents.set_enabled(false);
            bringup = Bringup::Limp;
            powered_off = true;
            poweroff();
        }

        // All R17 LB edges use the original named skill, including a fallen
        // robot that is limp or mid-HOME. The torque-on backend first preloads
        // measured goals and confirms torque, so no old HOME goal can fire.
        if let Some(request) = recovery_request
            && feetech
        {
            let start = (|| -> Result<bool, String> {
                if power_request.is_some() || rebooting {
                    return Err("LB 起身已被本轮 HOME / 卸力 / 舵机重启请求取消".into());
                }
                if shutdown_sit.is_some() || powered_off {
                    return Err("正在关机，不能启动 LB 起身".into());
                }
                if controller_host.is_custom() {
                    return Err("外部控制器正在控制机器人，请先退出自定义模式再按 LB".into());
                }
                if mode_requested
                    || policy_change_requested
                    || mode_change.is_some()
                    || pending_swap.is_some()
                {
                    return Err("正在切换模式或加载模型，请完成后重新按 LB".into());
                }
                let native = safety.feetech_control_status();
                let sensor_ready = |sample: Option<&duck_control::Sensors>,
                                    native: Option<duck_control::feetech::FeetechControlStatus>,
                                    warm: bool| {
                    home_start::recovery_sensors_ready(
                        sample,
                        native.is_some_and(|d| d.all_joints_fresh && !d.joints_held),
                        warm && native.is_some_and(|d| d.imu_mount_verified && d.imu_ready),
                    )
                };
                if !sensor_ready(fresh.as_ref(), native, safety.imu_ready()) {
                    return Err(
                        "LB 起身需要本轮新鲜、完整的关节反馈和就绪 IMU，请恢复后重新按键".into(),
                    );
                }
                let allow_upright = bringup == Bringup::Ready;
                if !allow_upright && !safety.fallen() {
                    return Err("卸力或回 HOME 途中，仅确认倒地后可按 LB 起身".into());
                }
                let controller = controller.as_mut().ok_or("LB 起身模型未加载")?;
                if !controller
                    .skill_names()
                    .get(request.index)
                    .is_some_and(|s| s == "stand_test")
                {
                    return Err("LB 起身模型未加载或已更换，请重新按键".into());
                }
                if snapshot.enabled
                    && bringup == Bringup::Ready
                    && controller.skill_has_time("stand_test")
                {
                    return Ok(false);
                }
                let return_home = home_recovery || !snapshot.enabled || bringup != Bringup::Ready;
                if bringup != Bringup::Limp
                    && native.and_then(|d| d.torque_state_confirmed) != Some(true)
                {
                    return Err("关节上力状态未确认，不能启动 LB 起身".into());
                }
                if !intents.activate_home_skill(request) {
                    return Err("LB 起身请求已取消，请重新按键".into());
                }
                // A daemon restart can begin in software Limp while hardware
                // still holds torque. Match Feetech's existing rollback rule:
                // only an entry confirmed OFF may be made limp on entry failure.
                let entry_torque_was_off =
                    native.and_then(|d| d.torque_state_confirmed) == Some(false);
                if bringup == Bringup::Limp {
                    hold = fresh.as_ref().expect("entry checked the sample").positions;
                    if let Err(e) = safety.set_torque(true) {
                        intents.set_enabled(false);
                        snapshot.enabled = false;
                        return Err(format!("LB 起身上力失败：{e}"));
                    }
                    // Torque readback can outlast a control tick. The first model
                    // observation must be from after that transaction, never from
                    // the old pre-enable pose. This extra read exists only on LB's
                    // explicit limp -> torque-on edge, not in the 50 Hz steady path.
                    let read_at = proto::clock::monotonic_ns();
                    let next = safety.read();
                    let ready = next.as_ref().is_ok_and(|sample| {
                        sensor_ready(
                            Some(sample),
                            safety.feetech_control_status(),
                            safety.imu_ready(),
                        )
                    });
                    if !ready {
                        if entry_torque_was_off && let Err(e) = safety.set_torque(false) {
                            tracing::warn!(error = %e, "LB entry rollback could not confirm torque off");
                        }
                        intents.set_enabled(false);
                        snapshot.enabled = false;
                        fresh = None;
                        sensors = None;
                        read_error =
                            Some("LB torque-on completed without fresh entry sensors".into());
                        state.consecutive_errors.fetch_add(1, Ordering::Relaxed);
                        return Err(if entry_torque_was_off {
                            "LB 上力后反馈未就绪，已请求卸力；恢复反馈后重新按键"
                        } else {
                            "LB 上力后反馈未就绪，已取消起身并保留原有上力；恢复反馈后重新按键"
                        }
                        .into());
                    }
                    let next = next.expect("ready checked the sample");
                    safety.observe(&next, Duration::ZERO);
                    state.fallen.store(safety.fallen(), Ordering::Relaxed);
                    fresh = Some(next);
                    sensors = coast.sample(fresh);
                    sensors_read_ns = read_at;
                    if !allow_upright && !safety.fallen() {
                        if entry_torque_was_off && let Err(e) = safety.set_torque(false) {
                            tracing::warn!(error = %e, "LB posture-change rollback could not confirm torque off");
                        }
                        intents.set_enabled(false);
                        snapshot.enabled = false;
                        return Err("上力期间姿态已改变，取消本次起身；确认倒地后重新按 LB".into());
                    }
                }
                if !intents.home_skill_current(request) {
                    if bringup == Bringup::Limp
                        && entry_torque_was_off
                        && let Err(e) = safety.set_torque(false)
                    {
                        tracing::warn!(error = %e, "cancelled LB entry could not confirm torque off");
                    }
                    intents.set_enabled(false);
                    snapshot = intents.snapshot();
                    return Err("LB 起身已由 HOME / 停止 / 卸力请求取消".into());
                }
                // A fallen recovery can take over a ground-pick, seat or another
                // named skill. Upright policy-origin LB keeps the old arbitration.
                if return_home || safety.fallen() {
                    controller.reset_for_home();
                }
                controller
                    .start_skill(request.index)
                    .map_err(str::to_owned)?;
                hold = fresh
                    .as_ref()
                    .expect("entry required a current sample")
                    .positions;
                bringup = Bringup::Ready;
                seated_boot = false;
                limp_fall = LimpFall::Idle;
                falling.reset();
                home_recovery = return_home;
                snapshot = intents.snapshot();
                state.enable_refusal.store(None);
                tracing::warn!(
                    return_home,
                    "LB recovery started from the current measured pose"
                );
                Ok(true)
            })();
            if let Err(reason) = start {
                state.enable_refusal.store(Some(Arc::new(reason.clone())));
                tracing::warn!(%reason, "LB recovery refused");
            }
        }
        state.home_recovery.store(home_recovery, Ordering::Relaxed);

        // Limp-fall (`[safety] limp_fall`): catch the fall on the way down.
        //
        // The standing policy is a good stand-up-er and a bad faller. It stands a still
        // robot up cleanly from face-down or face-up; asked to do it out of a dynamic fall
        // it tries, fails, tries again — at walking gain, against the floor — and the
        // motors pay for every attempt. So take the fall away from it: go soft before the
        // landing, let the robot arrive limp, put it back into the standing pose, and only
        // then hand it over. What the policy then sees is the case it is good at.
        //
        // Everything here is off the policy's path by construction: `driving` is false for
        // the whole sequence, so the controller is not stepped and the targets below come
        // from this block. Nothing in `safety` needs telling: the fall verdict gates
        // nothing, so the pose ramp moves a robot lying on the floor like any other tick.
        if params.safety.limp_fall {
            // Abandoned mid-sequence: someone cut the torque, disabled the policy, or the
            // shutdown sit started. Whatever took over owns the robot now — drop out rather
            // than finishing a pose ramp nobody asked for, and hold where the robot is
            // rather than snapping back to a pose it collapsed out of a second ago.
            if limp_fall != LimpFall::Idle
                && !(snapshot.enabled
                    && bringup == Bringup::Ready
                    && shutdown_sit.is_none()
                    && !powered_off)
            {
                tracing::warn!("limp-fall abandoned — something else took the robot");
                limp_fall = LimpFall::Idle;
                falling.reset();
                hold = coast.known_positions(hold);
            }
            match limp_fall {
                LimpFall::Idle => {
                    // Only on a fresh sample: a coasted one is the same reading twice, and
                    // feeding it to a debounce would let one bad tick count three times.
                    let eligible = was_driving
                        // Already down. There is no fall left to catch, and this is what
                        // stops the sequence firing at a robot on the floor working its way
                        // upright: a stand-up rocks, and a rock is a tilt with a rate on it.
                        // Limping through that would be an endless limp-pose-retry loop.
                        && !safety.fallen()
                        && shutdown_sit.is_none()
                        && !powered_off
                        // A roulade tips the robot over on purpose, a ground pick pitches it
                        // forward, and a sit is not a fall. Limping through any of them would
                        // break a move that was working.
                        && controller
                            .as_ref()
                            .is_some_and(|c| !c.busy() && !c.is_sitting());
                    match fresh.as_ref() {
                        Some(fresh) if eligible && safety.imu_ready() => {
                            if falling.observe(&fresh.imu, period) {
                                tracing::warn!(
                                    gravity_z = format!("{:.2}", fresh.imu.gravity[2]),
                                    rate =
                                        format!("{:.2}", FallPredictor::gravity_z_rate(&fresh.imu)),
                                    gain = params.safety.gain_limp,
                                    "falling — going limp to land soft"
                                );
                                limp_fall = LimpFall::Limp {
                                    since: tick_start,
                                    landing: Landing::default(),
                                };
                            }
                        }
                        // Not eligible, or blind for this tick. Drop any debounce in
                        // progress rather than resuming it later against a robot that has
                        // moved on.
                        _ => falling.reset(),
                    }
                }
                LimpFall::Limp { since, mut landing } => {
                    let rate = fresh
                        .as_ref()
                        .map(|s| s.imu.gyro.iter().map(|w| w * w).sum::<f64>().sqrt());
                    let landed = landing.observe(
                        rate,
                        period,
                        params.safety.limp_fall_still_rate,
                        limp_fall_still,
                    );
                    // Whatever the gyro says: a robot held in someone's hands, or resting
                    // against something that keeps nudging it, must not stay limp forever.
                    let timed_out = tick_start.duration_since(since) >= limp_fall_max;
                    if landed || timed_out {
                        // From where the robot actually is. `hold` is where it was when
                        // driving stopped, which is a pose it has since collapsed out of —
                        // ramping from that would start with a jump.
                        let from = coast.known_positions(hold);
                        tracing::warn!(
                            limp_ms = tick_start.duration_since(since).as_millis(),
                            timed_out,
                            pose_ms = limp_fall_pose.as_millis(),
                            "landed — posing back to standing"
                        );
                        limp_fall = LimpFall::Posing {
                            from,
                            since: tick_start,
                        };
                    } else {
                        limp_fall = LimpFall::Limp { since, landing };
                    }
                }
                LimpFall::Posing { since, .. } => {
                    if tick_start.duration_since(since) >= limp_fall_pose {
                        tracing::warn!("posed — handing back to the standing policy");
                        limp_fall = LimpFall::Idle;
                        falling.reset();
                        hold = duck_control::deployment::home();
                        // Hand back to the policy, and let it choose. The twist has been
                        // held at zero through the whole sequence, so with nobody driving
                        // the standing network is what command magnitude selects — which
                        // is the stand-up. A client that *is* driving gets its walk back;
                        // the humans stay in charge, here as everywhere else.
                        if let Some(controller) = controller.as_mut() {
                            controller.reset();
                        }
                    }
                }
            }
        }
        let in_limp_fall = limp_fall != LimpFall::Idle;

        // Smooth the command. The limp-fall sequence holds the twist at zero outright, so
        // the robot is not handed back mid-command; and leaving body-pose mode snaps the
        // body back to nominal rather than gliding, which is its B-button exit.
        let twist_target = if in_limp_fall { [0.0; 3] } else { gated.twist };
        let movement_requested = wants_walking_scale(twist_target, snapshot.pose.active);
        if in_limp_fall {
            twist_ema = [0.0; 3];
        }
        if policy_due {
            for (ema, target) in twist_ema.iter_mut().zip(twist_target) {
                slew(ema, target, cmd_alpha);
            }
            for (ema, target) in head_ema.iter_mut().zip(gated.head) {
                slew(ema, target, head_alpha);
            }
            if snapshot.pose.active {
                for (ema, target) in body_ema.iter_mut().zip(snapshot.pose.body) {
                    slew(ema, target, cmd_alpha);
                }
            } else {
                body_ema = [0.0; 3];
            }
        }
        let command = PolicyCommand {
            twist: twist_ema,
            // The chorale's sway rides on top of whatever the head was asked to do, computed
            // last tick (20 ms stale, invisible at sway speed) and slewed to zero when the
            // singing stops so the head settles rather than snaps.
            head: [
                head_ema[0] + chorale_head[0],
                head_ema[1] + chorale_head[1],
                head_ema[2] + chorale_head[2],
                head_ema[3] + chorale_head[3],
            ],
            body: BodyPose {
                z: body_ema[0],
                roll: body_ema[1],
                pitch: body_ema[2],
            },
        };

        // Bring the robot up when someone asks it to drive and it has no torque yet.
        //
        // Not gated on the fall: a fallen robot ramps like any other, as the prototype
        // does. Being down is a report, and the humans stay in charge.
        //
        // Needs a sample: `from` is where the joints actually are, and starting a ramp from a
        // position nobody read would be the lurch this exists to avoid.
        // `controller.is_some()` as well, because this call means "enable the policy": powering the
        // joints to run a policy that is disabled or would not load is work towards nothing, and it
        // would make a release whose bundle is broken stand the robot up and then hold. A robot that
        // should stand without a policy is what `robotd init` is for.
        //
        // And never once the power-off has begun. `snapshot.enabled` was read at the top of this
        // tick, and the sit-complete path above clears the flag *and* sets `Limp` in the middle
        // of it — so without the guard, the very tick that cut torque for the poweroff turned it
        // back on and started ramping the robot to home. Seen on the robot as "sits, stands back
        // up, switches off", or when the poweroff was quicker, "sits, switches off, stiff".
        if !powered_off
            && let (Bringup::Limp, true, true, Some(sensors)) = (
                bringup,
                snapshot.enabled,
                controller.is_some(),
                sensors.as_ref(),
            )
        {
            match safety.set_torque(true) {
                Ok(()) => {
                    if seated_boot && controller.as_ref().is_some_and(|c| c.has_sitstand()) {
                        // Seated boot: hold the seat and rise via the sitstand network —
                        // the linear ramp would drag folded legs sideways through the floor.
                        seated_boot = false;
                        tracing::warn!("seated boot — rising via the sitstand policy");
                        controller
                            .as_mut()
                            .expect("checked above")
                            .begin_boot_rise();
                        bringup = Bringup::Ready;
                    } else {
                        tracing::warn!(
                            ?HOME_RAMP,
                            "enabling the policy: torque on, ramping to home"
                        );
                        bringup = Bringup::Homing {
                            from: sensors.positions,
                            since: tick_start,
                        };
                    }
                }
                // Reported, not fatal, and it stays `Limp` so the next tick tries again: a bus that
                // dropped one transaction is ordinary, and a robot that refused to ever come up
                // because of it would be worse than one that keeps asking.
                Err(e) => tracing::warn!(error = %e, "cannot enable torque; the robot stays limp"),
            }
        }

        // The ramp finishing is what makes the policy eligible to drive.
        //
        // Unless the robot went home for a swap whose networks are still loading. Then it holds
        // here, at the pose the ramp reached, until they land: the ramp exists so the swap happens
        // at rest, and going `Ready` with the old controller for the second the load still needs
        // would hand it the robot for exactly that second.
        if let Bringup::Homing { .. } = bringup
            && bringup.homing_target(tick_start).is_none()
            && pending_swap
                .as_ref()
                .is_some_and(|p| p.disturbs && !p.ready())
        {
            hold = duck_control::deployment::home();
        } else if let Bringup::Homing { .. } = bringup
            && bringup.homing_target(tick_start).is_none()
        {
            // Home, and a switch waiting: load the other mode's bundle here, where the robot is
            // standing still at a known pose with torque on. `Policy::load` validates and warms
            // up each network, so this blocks the loop for a moment — deliberately, and in the one
            // place where a stalled command stream costs nothing, because the robot is holding a
            // pose rather than mid-stride. Missed ticks in that window are expected.
            if let Some(target_code) = mode_change.take() {
                load_mode(
                    target_code,
                    &mut policy_params,
                    &mut policy_cfg,
                    &mut controller,
                    params.safety.limp_fall,
                    &state,
                    &slot_errors,
                );
            }

            tracing::warn!("at the home pose; the policy has the robot");
            bringup = Bringup::Ready;
            hold = duck_control::deployment::home();
        }
        // A loaded policy change, applied where it is safe to: at the home pose the ramp above
        // just reached when the change replaces the network driving, or wherever the robot is
        // when it does not. Never mid-ramp, which is the one state where the joints are moving
        // somewhere they have not arrived.
        //
        // What differs from a mode switch is the failure. A mode switch that will not load
        // leaves the robot unhealthy, because the release it shipped in is broken. A load is
        // somebody *trying* a file, and losing the gait you had over it would be a worse answer
        // than the file being refused — so nothing is swapped unless the new controller built.
        if !matches!(bringup, Bringup::Homing { .. })
            && let Some(swap) = pending_swap.take_if(|p| p.ready())
        {
            let PendingSwap {
                change,
                candidate,
                cfg,
                disturbs,
                built,
                ..
            } = swap;
            match built.expect("take_if checked the load has finished") {
                Ok(mut built) => {
                    // The network driving is unchanged, so the robot need not notice: the
                    // new controller takes over the old one's seat, skill and filter state
                    // and the next tick is the same network from the same place.
                    if !disturbs
                        && let (Some(new), Some(old)) = (built.as_mut(), controller.as_ref())
                    {
                        new.carry_over(old);
                    }
                    controller = built;
                    policy_params = candidate;
                    // Whatever this slot could not do before, it is not doing it now: either
                    // it loaded, or it went back to a default that is known to.
                    match &change {
                        intents::PolicyChange::Slot { slot, .. } => slot_errors.clear(*slot),
                        // A reload re-reads every file, so every slot's verdict is fresh again.
                        intents::PolicyChange::ResetAll | intents::PolicyChange::Reload => {
                            slot_errors = SlotErrors::default()
                        }
                    }
                    state.policy_error.store(None);
                    state.policy_change_error.store(None);
                    state.policies.store(Arc::new(PolicyNames::of(&cfg)));
                    state.policy_slots.store(Arc::new(slot_report(
                        &policy_params,
                        &cfg,
                        &slot_errors,
                    )));
                    policy_cfg = cfg;
                    tracing::warn!(
                        change = describe_change(&change),
                        loaded = controller.is_some(),
                        in_place = !disturbs,
                        "policy change complete"
                    );
                }
                Err(e) => {
                    // `candidate` is dropped, so config, the resolved paths and the running
                    // networks are all still the ones that were working a tick ago.
                    tracing::error!(
                        change = describe_change(&change),
                        error = %e,
                        "policy change failed; keeping the policy that was running"
                    );
                    // Recorded against the slot so the failure outlives the log line: it is
                    // what `robot.policies` shows the caller polling for an outcome, and what
                    // makes health degraded until the slot is loaded or reset. It does not
                    // make the robot unhealthy — nothing about the release is wrong.
                    match change {
                        intents::PolicyChange::Slot { slot, .. } => {
                            slot_errors.set(slot, e);
                            state.policy_slots.store(Arc::new(slot_report(
                                &policy_params,
                                &policy_cfg,
                                &slot_errors,
                            )));
                        }
                        // A reload or a whole-robot reset names no slot to hang this on, and
                        // without somewhere to put it the failure was a log line on the robot
                        // and silence on the wire — while `robot.setSkill` answered "accepted"
                        // and triggered exactly this reload. Degraded, not unhealthy: the robot
                        // is still running what it had, so there is nothing for a rollback to
                        // repair.
                        intents::PolicyChange::Reload | intents::PolicyChange::ResetAll => {
                            state.policy_change_error.store(Some(Arc::new(e)));
                        }
                    }
                }
            }
        }

        state
            .homed
            .store(bringup == Bringup::Ready, Ordering::Relaxed);
        // Beside `homed` and for the same reason: a client deciding what to press needs the
        // robot's answer, not its own guess. No controller means no seat to be in.
        state.sitting.store(
            controller.as_ref().is_some_and(|c| c.is_sitting()),
            Ordering::Relaxed,
        );

        // The policy must not start on an unconverged orientation filter — the first
        // seconds of projected gravity are whatever the filter is mid-way through deciding,
        // and a gait stepping against that horizon is the prototype's "crazy start".
        let imu_warm = safety.imu_ready();
        if snapshot.enabled && !imu_warm && !warned_imu_warming {
            tracing::warn!(
                "IMU converging (keep the robot still) — the policy starts when it is ready"
            );
            warned_imu_warming = true;
        }

        // Drive with a fresh sample or one inside the official three-tick coast
        // window. After that window, hold the last measured pose until recovery.
        //
        // And only once the ramp is done, or the policy's first step would come from wherever the
        // robot was slumped. A fall does not stop the driving, as the prototype does not
        // stop it: the policy keeps going and the humans stay in charge.
        if feetech {
            // Keep the guard at its original point in the tick. These flags need
            // no UART transaction or deep copy of the full diagnostic payload.
            let native = safety.feetech_control_status();
            let report = home_start_guard.observe(
                tick_start,
                fresh.as_ref(),
                &duck_control::deployment::home(),
                home_start::Conditions {
                    home_phase: bringup == Bringup::Ready && !in_limp_fall && !powered_off,
                    all_joints_fresh: native
                        .as_ref()
                        .is_some_and(|d| d.all_joints_fresh && !d.joints_held),
                    imu_ready: imu_warm
                        && native
                            .as_ref()
                            .is_some_and(|d| d.imu_mount_verified && d.imu_ready),
                    torque_confirmed: native
                        .as_ref()
                        .is_some_and(|d| d.torque_state_confirmed == Some(true) && !d.joints_held),
                },
            );
            if snapshot.enable_generation != policy_enable_generation {
                policy_enable_generation = snapshot.enable_generation;
                policy_enable_latched = false;
            }
            if home_recovery {
                // A lying robot cannot satisfy the upright Walk start check.
                // This exception only owns LB recovery, never ordinary enable.
                policy_enable_latched = true;
            } else if let Some(reason) =
                home_start::check_edge(&mut snapshot.enabled, &mut policy_enable_latched, &report)
            {
                // Refusal is final for this request: becoming HOME later cannot start it.
                intents.set_enabled(false);
                state.enable_refusal.store(Some(Arc::new(reason.clone())));
                tracing::warn!(%reason, "R17 policy start refused before inference");
            }
            state.home_start.store(Some(Arc::new(report)));
        }

        let loop_gates = controller_host::LoopGates {
            ready: bringup == Bringup::Ready,
            torque_on: safety.confirmed_torque() == Some(true),
            // Derived from the hardware readback, not the bringup state machine: a partial
            // torque-off that leaves one servo stiff must never be reported as limp or
            // ready just because the ramp bookkeeping still says `Ready`.
            torque_unknown: safety.confirmed_torque().is_none(),
            powered_off,
            in_limp_fall,
            imu_warm,
            fallen: safety.fallen(),
            tick: state.ticks.load(Ordering::Relaxed) + 1,
            dt: measured_dt,
        };
        let force_limp = matches!(power_request, Some(intents::PowerRequest::Relax))
            || rebooting
            || powered_off;
        let force_builtin = matches!(
            power_request,
            Some(intents::PowerRequest::Init | intents::PowerRequest::Home)
        ) || shutdown_sit.is_some();
        let preempted = controller_host.apply_preempts(
            &mut safety,
            sensors.as_ref(),
            loop_gates,
            snapshot.stop_generation,
            snapshot.enabled,
            force_limp,
            force_builtin,
            &state.controller_plane,
        );
        if preempted && !matches!(power_request, Some(intents::PowerRequest::Init | intents::PowerRequest::Home)) {
            hold = coast.known_positions(hold);
        }
        let drain = controller_host.drain_requests(
            &mut safety,
            sensors.as_ref(),
            loop_gates,
            &state.controller_plane,
            &intents,
        );
        if drain.limp_requested {
            snapshot.enabled = false;
            if !drain.torque_cut {
                // A partially failed disarm must not continue the HOME ramp.
                bringup = Bringup::TorqueUnknown;
                hold = coast.known_positions(hold);
                was_driving = false;
            }
        }
        if drain.torque_cut {
            bringup = Bringup::Limp;
            was_driving = false;
            if feetech && let Some(controller) = controller.as_mut() {
                controller.reset_for_home();
            }
        }
        if let Some(new_period) = drain.new_period {
            period = new_period;
            ticker = control_ticker(period);
            state
                .period_us
                .store(period.as_micros().max(1) as u64, Ordering::Relaxed);
            window_start = Instant::now();
            window_ticks = 0;
        }
        controller_host.service_gain_restore(&mut safety);
        let custom_mode = controller_host.is_custom();

        // Publish the sensor snapshot for this tick *before* waiting for a lockstep
        // command that targets it. A lockstep client reads `snap.tick` and writes the
        // frame for that same tick, so the tick it can see must be the one still to
        // come; publishing only after the apply advertised tick T-1 for the whole wait
        // window and made every conforming frame stale-on-arrival. The command outcome
        // carried here is the previous tick's, whose `applied_tick` identifies exactly
        // which frame it describes; the post-apply publication below replaces it with
        // this tick's outcome.
        let shm_gates = controller_host::LoopGates {
            ready: bringup == Bringup::Ready,
            torque_on: safety.confirmed_torque() == Some(true),
            torque_unknown: safety.confirmed_torque().is_none(),
            ..loop_gates
        };
        if controller_host.is_lockstep_waiting() {
            let prior_outcome = command_outcome;
            controller_host.publish_state_shm(
                &state.controller_plane,
                &safety,
                sensors.as_ref(),
                fresh.is_some(),
                sensors_read_ns,
                prior_outcome,
                shm_gates,
            );
            controller_host.wait_lockstep_if_needed(loop_gates.tick, tick_start, period);
        }

        let driving = !custom_mode
            && snapshot.enabled
            && bringup == Bringup::Ready
            && controller.is_some()
            // The limp-fall sequence owns the robot for its duration: the whole point is
            // that the policy is *not* driving while the robot falls, lands and is posed.
            && !in_limp_fall
            && sensors.is_some()
            && imu_warm
            && !powered_off;

        if driving && !was_driving {
            // Starting fresh: a stale previous action in the observation, or a filter
            // anchored to where the robot was a minute ago, would both show up as a lurch.
            //
            // Only after a real pause, though. Past `COAST_TICKS` of a bad bus this edge
            // fires again within a few ticks, and resetting then re-introduces exactly the
            // discontinuity the reset is for: a zeroed action the policy observes, and a
            // low-pass filter with no anchor.
            if reset_on_resume(stopped_driving_at, tick_start)
                && let Some(controller) = controller.as_mut()
            {
                controller.reset();
            }
        }
        if was_driving && !driving {
            stopped_driving_at = Some(tick_start);
            if !snapshot.enabled {
                // Even a brief explicit disable ends the recurrent episode. The resume
                // grace period below is for dropped sensor reads, not a user's stop.
                if let Some(controller) = controller.as_mut() {
                    if feetech {
                        controller.reset_for_home();
                    } else {
                        controller.reset();
                    }
                }
                // A deliberate stop returns to the home pose — the prototype's Start-off
                // ("policy DISABLED - returning to default pose"). Commanded directly, no
                // ramp: the servos do the travel at their own speed, and the robot is
                // standing at home when Start next hands it to the policy.
                hold = duck_control::deployment::home();
            } else {
                // Any other stop — IMU cooling, a blind bus, the armed fall gate — freezes
                // where the robot *is*, from the last sample that arrived. Captured once,
                // not re-read each tick, or the hold target would sag under gravity.
                //
                // Deliberately not gated on a sample arriving this tick: the stop that
                // matters most is the one caused by a read failing, and requiring a reading
                // then is requiring the thing that just failed.
                hold = coast.known_positions(hold);
            }
        }
        was_driving = driving;
        if !driving {
            roller_heading.reset();
            cached_builtin_step = None;
        }

        let scale_mult = if policy_cfg.voltage_adapt && battery_v > 0.0 {
            policy_cfg.nominal_voltage / battery_v.clamp(6.0, 9.5)
        } else {
            1.0
        };
        let mut custom_command: Option<duck_control::controller::Command> = None;
        let (mut targets, gain, moving, policy_label) = if custom_mode {
            let step = controller_host.step_custom(
                if loop_gates.fallen { fresh.as_ref() } else { sensors.as_ref() },
                hold,
                loop_gates,
                &state.controller_plane,
            );
            custom_command = step.command;
            (step.targets, policy_cfg.gain, step.moving, step.label)
        } else {
            match (driving, sensors.as_ref()) {
                // The limp-fall sequence, before anything else — `driving` is false throughout,
                // so without this it would fall through to the hold branch and the robot would
                // be commanded its pre-fall pose at walking gain, which is precisely the thing
                // the mode exists to stop.
                //
                // `moving` stays true for the whole sequence: the joints are travelling (down,
                // then back to the pose), and `safeToRestart` must not say yes in the middle of
                // a fall.
                _ if in_limp_fall => match limp_fall {
                    // Command the joints where they already are, at limp gain. Following the
                    // measurement rather than holding a fixed pose is what makes it soft: a
                    // fixed target grows an error as the robot collapses, and an error at any
                    // gain is a motor pushing back against the floor.
                    LimpFall::Limp { .. } => (
                        coast.known_positions(hold),
                        params.safety.gain_limp,
                        true,
                        "limp_fall".into(),
                    ),
                    LimpFall::Posing { .. } => (
                        // Past the end of the ramp the target is the pose itself — the state
                        // machine above clears `Posing` on the same tick, so this is the one
                        // frame where the two can disagree.
                        limp_fall
                            .pose_target(tick_start, limp_fall_pose)
                            .unwrap_or(duck_control::deployment::home()),
                        params.safety.limp_fall_pose_gain,
                        true,
                        "limp_pose".into(),
                    ),
                    LimpFall::Idle => unreachable!("in_limp_fall excludes Idle"),
                },
                (true, Some(sensors)) => {
                    let run_inference = policy_due || cached_builtin_step.is_none();
                    if run_inference {
                        let controller = controller.as_mut().expect("driving implies a controller");
                        let adapted = if policy_cfg.mode == Mode::Roller {
                            if fresh.is_some() {
                                roller_heading.adapt(&command, &sensors.imu, tick_start)
                            } else {
                                roller_heading.reset();
                                PolicyCommand { twist: [0.0; 3], ..command }
                            }
                        } else {
                            roller_heading.reset();
                            command
                        };
                        let policy_dt = 0.02;
                        let out = match controller.step(
                            sensors,
                            &adapted,
                            snapshot.pose.active,
                            policy_dt,
                            scale_mult,
                        ) {
                            Ok(step) => {
                                #[cfg(test)]
                                state.policy_inferences.fetch_add(1, Ordering::Relaxed);
                                (
                                    step.targets,
                                    step.gain,
                                    // A scripted move is motion whatever the twist says; so is walking.
                                    step.busy || command.twist_magnitude() > 0.0,
                                    step.label,
                                )
                            },
                            Err(e) => {
                                tracing::warn!(error = %e, "inference failed; holding");
                                (hold, policy_cfg.gain, false, "held".into())
                            }
                        };
                        cached_builtin_step = Some(out.clone());
                        out
                    } else {
                        cached_builtin_step
                            .clone()
                            .unwrap_or_else(|| (hold, policy_cfg.gain, false, "held".into()))
                    }
                }
                // Ramping to the home pose. `moving` is true, because it is: the joints are travelling,
                // and `safeToRestart` must not say yes in the middle of it.
                _ if bringup.homing_target(tick_start).is_some() => (
                    bringup
                        .homing_target(tick_start)
                        .expect("just checked it is Some"),
                    policy_cfg.gain,
                    true,
                    "homing".into(),
                ),
                _ => (hold, policy_cfg.gain, false, "held".into()),
            }
        };
        let owned_mask = controller_host.owned_mask();
        let mouth_externally_owned = (owned_mask & (1 << duck_control::model::MOUTH_INDEX)) != 0;
        state.moving.store(moving, Ordering::Relaxed);

        // The theremin: a hand's distance in front of the beak, turned into a note and a
        // mouth opening. Before the mouth is written, because while an instrument is up it
        // *is* what the mouth is doing — the intent from a client is not competing with it.
        let mut theremin_state = None;
        if let Some(instrument) = theremin.as_mut() {
            // Whether an instrument could be picked up right now, for the IPC side to
            // refuse on. Republished every tick because the sensor can go away under a
            // running daemon.
            state.theremin_ready.store(
                instrument.has_frames() && voice.is_some(),
                Ordering::Relaxed,
            );
            if let Some(active) = intents.take_theremin_request() {
                instrument.set_active(active);
            }
            // Nothing takes the instrument away but asking. Walking used to drop it, because
            // a captured background is a picture of one spot — with no background there is
            // nothing to invalidate, and a duck that plays while it walks is a feature.
            let note = instrument.tick(tick_start);
            match note {
                Some(note) => {
                    let mut block = note.state;
                    // Silence keeps the last pitch rather than gliding to the bottom of the
                    // range: a fade at the note you were playing is a note ending, and a fade
                    // on the way down is a note falling over.
                    let level = match note.closeness {
                        Some(closeness) => {
                            if let Some(voice) = voice.as_mut()
                                && let Some(hz) = voice.theremin_hz_at(closeness)
                            {
                                theremin_hz = hz;
                            }
                            block.note_hz = Some(theremin_hz);
                            1.0
                        }
                        None => 0.0,
                    };
                    if let Some(voice) = voice.as_mut() {
                        // Idempotent, so this is also what picks the instrument up on the
                        // first tick after the request — there is no separate start edge to
                        // get wrong.
                        if voice.theremin_start() {
                            voice.theremin_set(theremin_hz, level, note.mouth);
                        }
                    }
                    // Whatever the policy is doing, unlike the mouth *intent* below. The
                    // mouth is not part of any policy, and a duck playing a theremin while
                    // sitting — which is how anyone will first try this — has to be able to
                    // open its beak: gating on `driving` made the visible half of the whole
                    // gesture silently absent on a sitting robot.
                    if snapshot.enabled && bringup == Bringup::Ready && !mouth_externally_owned {
                        targets[duck_control::model::MOUTH_INDEX] =
                            duck_control::model::mouth_target(note.mouth);
                    }
                    theremin_state = Some(block);
                }
                // The instrument is down. Putting the voice down too is idempotent, so this
                // covers both "it was just dropped" and "there has never been one".
                None => {
                    if let Some(voice) = voice.as_mut() {
                        voice.theremin_stop();
                    }
                }
            }
        }

        // The chorale: where in the piece the ensemble is, and this duck's line of it. Before the
        // mouth, like the theremin, because while a duck is singing its beak is doing that.
        let mut chorale_state = None;
        if let Some(ensemble) = chorale.as_mut() {
            if let Some((active, piece_pin)) = intents.take_chorale_request() {
                ensemble.set_active(active, tick_start, piece_pin);
            }
            for heard in intents.take_chorale_heard() {
                ensemble.heard(&heard, tick_start);
            }
            let tick = ensemble.tick(tick_start);
            if let Some(advertise) = tick.advertise {
                // Handed to whatever `btd` connection is subscribed. Only when it changes, which
                // is about once a beat rather than fifty times a second.
                let _ = state.chorale_tx.send(advertise);
            }
            // The mouth: a target from the vowel being sung, written on every tick **while a
            // chorale is up** — which is the bug this replaced. Writing it only while a note
            // actually sounded left the target at whatever the hold pose had put there between
            // notes, so a beak could simply stay open.
            //
            // "While a chorale is up" and not "while this robot may sing", which was the *second*
            // bug: owning the mouth whenever `[chorale] accept` was true meant the trigger could
            // not open it any more, on a robot that was not singing and might never sing. Opting in
            // grants the chorale nothing until it is actually running.
            let mut head_target = [0.0f64; 4];
            let mouth_target = match tick.singing {
                Some((part, beats)) => {
                    if let Some(voice) = voice.as_mut()
                        && voice.sing_start(ensemble.score(), part)
                    {
                        voice.sing_at(beats, true);
                    }
                    let line = ensemble.score().line(part);
                    let (mut low, mut high) = (127.0f64, 0.0f64);
                    let mut current = None;
                    for note in line {
                        low = low.min(f64::from(note.midi));
                        high = high.max(f64::from(note.midi));
                        if beats >= note.start_beat && beats < note.end_beat() {
                            current = Some(*note);
                        }
                    }
                    match current {
                        Some(note) => {
                            // Where this note sits in the duck's own line, for the head lift.
                            let reach = ((f64::from(note.midi) - low) / (high - low).max(1.0))
                                .clamp(0.0, 1.0);
                            head_target = chorale::head_expression(beats, reach);
                            // The audio releases the last 8% of a note so a repeated pitch
                            // re-articulates; the beak does the same, visibly — without this a
                            // run of same-vowel notes reads as one long weird note.
                            let sung = (beats - note.start_beat) / note.beats;
                            if sung < 0.92 {
                                note.vowel.open()
                            } else {
                                note.vowel.open() * 0.2
                            }
                        }
                        // Between notes: beak closed, but keep swaying — a singer breathing is
                        // still part of the choir.
                        None => {
                            head_target = chorale::head_expression(beats, 0.0);
                            0.0
                        }
                    }
                }
                None => {
                    if let Some(voice) = voice.as_mut() {
                        voice.sing_stop();
                    }
                    0.0
                }
            };
            if ensemble.active() {
                // Slewed, not snapped. A vowel is a step — `ah` is 0.90 and `mm` is 0.05 — and a
                // servo asked to jump between them on a 20 ms tick twitches rather than sings.
                // The head rides the same slew: the sway targets are already smooth sinusoids,
                // and the slew is what makes the *start and stop* of singing gentle.
                let alpha = (period.as_secs_f64() / CHORALE_MOUTH_TAU_S).clamp(0.0, 1.0);
                chorale_mouth += (mouth_target - chorale_mouth) * alpha;
                for (offset, target) in chorale_head.iter_mut().zip(head_target) {
                    *offset += (target - *offset) * alpha;
                }
                if snapshot.enabled && bringup == Bringup::Ready && !mouth_externally_owned {
                    targets[duck_control::model::MOUTH_INDEX] =
                        duck_control::model::mouth_target(chorale_mouth);
                }
                chorale_state = Some(proto::ChoraleState {
                    listening: true,
                    part: tick.singing.map(|(part, _)| part.as_str().to_owned()),
                    beats: tick.singing.map(|(_, beats)| beats),
                    joining: tick.joining,
                    voices: tick.voices as u32,
                });
            } else {
                // Nothing on the wire and nothing on the servo: the mouth belongs to whoever else
                // wants it, which is the trigger — and the head settles back to where it was
                // asked to look, through the same slew rather than a snap.
                chorale_mouth = 0.0;
                let alpha = (period.as_secs_f64() / CHORALE_MOUTH_TAU_S).clamp(0.0, 1.0);
                for offset in chorale_head.iter_mut() {
                    *offset += (0.0 - *offset) * alpha;
                }
            }
        }

        // R17: a homed robot holding HOME can use the same official mouth intent.
        // Startup, homing, relax, limp-fall and a blind bus still keep the held target.
        let mouth_ready = mouth_intent_ready(
            bringup == Bringup::Ready,
            in_limp_fall,
            sensors.is_some(),
            imu_warm,
            powered_off,
        );
        if mouth_ready
            && theremin_state.is_none()
            && chorale_state.is_none()
            && !mouth_externally_owned
        {
            targets[duck_control::model::MOUTH_INDEX] =
                duck_control::model::mouth_target(snapshot.mouth);
        }
        if !mouth_externally_owned
            && let Some(cmd) = custom_command.as_mut()
        {
            cmd.joints[duck_control::model::MOUTH_INDEX].position_rad =
                targets[duck_control::model::MOUTH_INDEX];
        }

        let requested_targets = if custom_mode { controller_host.requested_targets().unwrap_or(targets) } else { targets };

        // Expose the same per-joint hold targets enforced by the Feetech writer.
        // This hardware-adapter extension does not reset the policy controller.
        if targets.iter().all(|v| v.is_finite()) {
            for (i, (target, measured)) in targets
                .iter_mut()
                .zip(safety.held_joint_positions())
                .enumerate()
            {
                if let Some(measured) = measured {
                    *target = measured;
                    if let Some(cmd) = custom_command.as_mut() {
                        cmd.joints[i].position_rad = measured;
                    }
                }
            }
        }
        let mut handback_complete = false;
        if !custom_mode {
            // The anchor this steps away from is the backend's *unquantized* last goal, so a
            // sub-count step accumulates instead of being rounded away every tick. No
            // half-count reservation is needed here: rounding only choices which count the
            // same float target lands on, it does not restore the step that was discarded.
            let step = params.safety.handback_rate_rad_s * measured_dt.as_secs_f64();
            (targets, handback_complete) = controller_host.limit_handback(targets, step);
        }
        let bounded_targets = if let Some(cmd) = custom_command.as_ref() {
            if loop_gates.fallen || controller_host.fall_restore_pending() { targets }
            else { safety.bounded_custom_targets(cmd, measured_dt) }
        } else { targets };
        let bounded_targets = if bounded_targets.iter().all(|v| v.is_finite()) {
            bounded_targets.map(|v| v.clamp(duck_control::safety::ACTUATOR_MIN, duck_control::safety::ACTUATOR_MAX))
        } else { hold };
        command_outcome.begin(requested_targets, bounded_targets);
        // Feetech silently suppresses goals while disabled; that is blocked, not sent.
        if startup_pose_ready && !controller_host.blocks_normal_goals()
            && (!feetech || safety.confirmed_torque() == Some(true)) {
            if let Some(cmd) = custom_command {
                let fall_pending = controller_host.fall_restore_pending();
                let result = if fall_pending && !loop_gates.fallen {
                    safety.apply(targets, targets, gain)
                } else {
                    safety.apply_custom(cmd, measured_dt, if loop_gates.fallen { targets } else { hold }, gain)
                };
                match result {
                    Ok(applied) => {
                        let fall_gated = applied.limited_by(duck_control::safety::Limit::Fall);
                        let transmitted = safety.last_transmitted_targets().expect("successful apply transmits targets");
                        command_outcome.transmitted(loop_gates.tick, proto::clock::monotonic_ns(), transmitted);
                        // The manager's slew state advances from the physical goal the
                        // backend accepted, not from the count the encoder rounded it to.
                        let applied_targets = safety.last_applied_targets().unwrap_or(transmitted);
                        controller_host.on_custom_apply_ok(&cmd, fall_gated || fall_pending, applied_targets);
                        if fall_pending {
                            controller_host.restore_after_fall(&mut safety, loop_gates);
                        }
                        targets = transmitted;
                        limits.extend(applied.limits);
                    }
                    Err(e) => {
                        tracing::warn!(error = %e, "custom bus write failed");
                        command_outcome.failed();
                        controller_host.on_custom_apply_err(&e.to_string(), safety.last_custom_targets());
                    }
                }
            } else if !custom_mode {
                match safety.apply(targets, hold, gain) {
                    Ok(applied) => {
                        let transmitted = safety.last_transmitted_targets().expect("successful apply transmits targets");
                        command_outcome.transmitted(loop_gates.tick, proto::clock::monotonic_ns(), transmitted);
                        targets = transmitted;
                        // Anchor the handback to the goal that was actually commanded: it is
                        // the only value that shows a sub-count step making progress.
                        // Anchor the handback to the goal that was actually commanded: it is
                        // the only value that shows a sub-count step making progress.
                        controller_host.on_handback_write(
                            Some(safety.last_applied_targets().unwrap_or(transmitted)),
                            handback_complete,
                        );
                        limits.extend(applied.limits);
                    },
                    // Upstream keeps the last motor goal when a write fails and tries the
                    // next tick. A transport error is not an instruction to drop the robot.
                    Err(e) => { command_outcome.failed(); tracing::warn!(error = %e, "bus write failed"); },
                }
            } else { command_outcome.blocked(); }
        } else { command_outcome.blocked(); }
        controller_host.publish_state_shm(
            &state.controller_plane,
            &safety,
            sensors.as_ref(),
            fresh.is_some(),
            sensors_read_ns,
            command_outcome,
            shm_gates,
        );
        controller_host.record_tick(
            &safety,
            sensors.as_ref(),
            fresh.is_some(),
            sensors_read_ns,
            command_outcome,
            shm_gates,
        );

        // These post-apply facts include the torque/clamp verdict of this tick.
        // Accounting is independent of reports and of whether anyone is connected.
        let native_control = safety.feetech_control_status();
        if let Some(trace) = safety.feetech_sync_trace() {
            communication_stats.observe(trace);
        }
        let raw_bus = safety.feetech_snapshot().map(|native| {
            if !motion_report_started
                && startup_pose_ready
                && fresh.is_some()
                && native.dynamic.all_joints_fresh
                && native.dynamic.imu_ready
            {
                // A numeric snapshot exists before any usable sensor read. Keep
                // HOME refused until the first complete, converged observation,
                // or its accepted request would be consumed on a blind tick.
                state.bus_status.store(None);
                motion_report_started = true;
            }
            raw_models.capture(controller.as_ref());
            let loaded = controller.is_some() && state.policy_error.load().is_none();
            raw_stream::Bus {
                port: raw_port.clone(),
                loaded_models: raw_models.loaded(),
                active_model: raw_models.active(),
                skills: raw_stream::Skills {
                    getup: loaded && state.policies.load().stand.is_some(),
                    pick: loaded && state.policies.load().ground_pick.is_some(),
                },
                dynamic: raw_stream::BusDynamic {
                    device_communication: communication_stats.clone(),
                    startup_pose_ready,
                    last_cycle_error: read_error,
                    cycle: state.ticks.load(Ordering::Relaxed) + 1,
                    fresh_sample: fresh.is_some(),
                    all_joints_fresh: fresh.is_some() && native.dynamic.all_joints_fresh,
                    partial_sample: fresh.is_some() && !native.dynamic.all_joints_fresh,
                    read_recovery: if fresh.is_some() {
                        "fresh"
                    } else if sensors.is_some() {
                        "coasting"
                    } else {
                        "holding"
                    },
                    homed: state.homed.load(Ordering::Relaxed),
                    home_start_guard: state.home_start.load_full(),
                    last_enable_refusal: state.enable_refusal.load_full(),
                    policy_enabled: intents.enabled(),
                    home_recovery,
                    walk_action_scale: policy_cfg.action_scale,
                    walking_action_scale: policy_cfg.action_scale,
                    hold_action_scale: policy_cfg.action_scale,
                    head_lowpass: policy_cfg.head_lowpass.unwrap_or(1.0),
                    legs_lowpass: policy_cfg.legs_lowpass.unwrap_or(1.0),
                    action_scale: policy_cfg.action_scale,
                    voltage_scale_mult: scale_mult,
                    voltage_adapt: policy_cfg.voltage_adapt,
                    nominal_voltage: policy_cfg.nominal_voltage,
                    active_action_scale: if driving {
                        controller.as_ref().and_then(|c| c.applied_action_scale())
                    } else {
                        None
                    },
                    active_target_filters: if driving
                        && controller
                            .as_ref()
                            .and_then(|c| c.applied_action_scale())
                            .is_some()
                    {
                        controller.as_ref().map(|c| {
                            let (head_lowpass, legs_lowpass) = c.active_target_filters();
                            raw_stream::TargetFilters {
                                head_lowpass,
                                legs_lowpass,
                            }
                        })
                    } else {
                        None
                    },
                    scale_use: if driving
                        && controller
                            .as_ref()
                            .is_some_and(|c| c.active_uniform_profile())
                    {
                        "joint_uniform"
                    } else if driving && policy_label == "walk" {
                        if movement_requested {
                            "walking"
                        } else {
                            "hold"
                        }
                    } else {
                        policy_label.as_ref()
                    }
                    .to_owned(),
                    model_action_scales: raw_stream::ActionScales {
                        walk: policy_cfg.action_scale,
                        stand: policy_cfg.standing_action_scale,
                        stand_test: policy_cfg
                            .skills
                            .iter()
                            .find(|s| s.name == "stand_test")
                            .and_then(|s| s.params.action_scale)
                            .unwrap_or(policy_cfg.action_scale),
                        sitstand: 1.0,
                        ground_pick: policy_cfg.ground_pick_action_scale,
                        roulade: policy_cfg
                            .skills
                            .iter()
                            .find(|s| s.name == "roulade")
                            .and_then(|s| s.params.action_scale)
                            .unwrap_or(policy_cfg.action_scale),
                    },
                },
                native,
            }
        });

        // Only assemble a frame when somebody is subscribed. On a robot nobody usually is,
        // and this would otherwise be a per-tick allocation on the thread that should not
        // be visiting the allocator without a reason.
        let official_subscribed = state.state_tx.receiver_count() > 0;
        let raw_state = if (official_subscribed || state.raw.subscribed())
            && let Some(sensors) = sensors.as_ref()
        {
            let frame = Arc::new(proto::RobotState {
                t: state.started.elapsed().as_secs_f64(),
                movement: proto::MoveState {
                    requested: snapshot.command.twist,
                    applied: command.twist,
                    limited_by: limits.iter().map(|l| limit_name(*l).to_owned()).collect(),
                },
                head: command.head,
                policy: policy_label.to_string(),
                safety: proto::SafetyState {
                    fallen: safety.fallen(),
                    // Limp means "the robot is actually at limp gain" — which now happens
                    // in exactly one place, the limp-fall sequence riding a fall down. A
                    // bare fall verdict is a report, not a state.
                    limp: matches!(limp_fall, LimpFall::Limp { .. })
                        || (feetech
                            && native_control
                                .as_ref()
                                .is_some_and(|d| d.torque_state_confirmed == Some(false))),
                    gravity: sensors.imu.gravity,
                    gain: if feetech { None } else { safety.gain() },
                },
                control_loop: proto::LoopState {
                    hz: f64::from_bits(state.achieved_hz.load(Ordering::Relaxed)),
                    missed: state.missed.load(Ordering::Relaxed),
                },
                joints: sensors.positions.to_vec(),
                targets: targets.to_vec(),
                // Empty is *not reported* on this wire, and both of these have two ways of
                // being that: `[control] publish_velocity_and_load = false` on a robot whose
                // operator does not want the bytes, and a backend with nothing to report —
                // `--fake` has no servos, and a simulator may send no load. Neither may become
                // a block of zeros, which reads as a robot at rest under no load.
                velocities: if publish_measurements && safety.measures_velocity() {
                    sensors.velocities.to_vec()
                } else {
                    Vec::new()
                },
                currents_ma: if publish_measurements && safety.measures_load() {
                    sensors.currents_ma.to_vec()
                } else {
                    Vec::new()
                },
                odom: proto::OdomState {
                    position: odometry.position(),
                    yaw: odometry.yaw(),
                },
                theremin: theremin_state.clone(),
                chorale: chorale_state.clone(),
                t_ns: sensors_read_ns,
                imu: Some(proto::ImuState {
                    gyro: sensors.imu.gyro,
                    quat: sensors.imu.quat,
                    // The same read as `quat`: the snapshot keeps the view of the sample it used.
                    fusion: raw_bus
                        .as_ref()
                        .and_then(|bus| bus.native.imu_fusion)
                        .map(imu_fusion_state),
                }),
                frames: official_subscribed
                    .then(|| mapping::frames_at(mapping::head_joints_of(&sensors.positions))),
                skeleton: if official_subscribed {
                    mapping::skeleton_at(&sensors.positions)
                } else {
                    Vec::new()
                },
            });
            if official_subscribed {
                let _ = state.state_tx.send(frame.clone());
            }
            Some(frame)
        } else {
            None
        };
        if raw_bus.is_some() || raw_state.is_some() {
            state.raw.publish(raw_stream::Snapshot {
                cycle: state.ticks.load(Ordering::Relaxed) + 1,
                state: raw_state,
                bus: raw_bus,
            });
        }

        let ticks = state.ticks.fetch_add(1, Ordering::Relaxed) + 1;
        if ticks == 1 { state.startup_step(4, "success", "首个控制周期完成；50 Hz 循环运行，运动需显式请求"); }
        state.last_tick_us.store(
            state.started.elapsed().as_micros() as u64,
            Ordering::Relaxed,
        );
        if tick_start.elapsed() > period {
            state.missed.fetch_add(1, Ordering::Relaxed);
        }

        window_ticks += 1;
        let window = window_start.elapsed();
        if window >= RATE_WINDOW {
            let hz = window_ticks as f64 / window.as_secs_f64();
            state.achieved_hz.store(hz.to_bits(), Ordering::Relaxed);
            window_start = Instant::now();
            window_ticks = 0;

            publish_slow_sensors(&mut safety, &state);

            if last_summary.elapsed() >= LOOP_SUMMARY_INTERVAL {
                tracing::info!(
                    total = ticks,
                    hz = format!("{hz:.1}"),
                    missed = state.missed.load(Ordering::Relaxed),
                    // Every dropped bus read in this window, reported or suppressed. The warnings
                    // above are rate-limited, so this is where the true rate lives.
                    bus_drops = bus_drops_window,
                    driving,
                    fallen = safety.fallen(),
                    battery_v = format!(
                        "{:.2}",
                        f64::from_bits(state.battery_v.load(Ordering::Relaxed))
                    ),
                    motor_max_c = format!(
                        "{:.0}",
                        f64::from_bits(state.motor_max_c.load(Ordering::Relaxed))
                    ),
                    cpu_c = format!(
                        "{:.0}",
                        f64::from_bits(state.cpu_temp_c.load(Ordering::Relaxed))
                    ),
                    "control loop"
                );
                last_summary = Instant::now();
                bus_drops_window = 0;
            }
        }
    }
    // Like upstream, service teardown does not implicitly change motor torque.
    // Installation/power-off tools must explicitly request robot.relax beforehand.
    tracing::info!("control loop stopped");
}

/// Stable wire names for the reasons a command was altered.
///
/// Spelled out rather than `Debug`-formatted: this goes over the wire, and a client
/// branching on it must not break because a variant was renamed in Rust.
/// A path's file name, for reporting which policy is loaded. `None` for a path that ends in
/// something that is not a file name — reported as unknown rather than as an empty string,
/// which would read as "no policy".
fn file_name(path: &std::path::Path) -> Option<String> {
    Some(path.file_name()?.to_string_lossy().into_owned())
}

/// Shared by motion control and raw telemetry in the same control thread.
fn control_ticker(period: Duration) -> tokio::time::Interval {
    let mut ticker = tokio::time::interval(period);
    ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    ticker
}

/// The sample a tick steps from, and how stale it may get.
///
/// Exists as a type rather than three variables in the loop because it *was* three variables
/// in the loop, and the bug lived in the gap between them: a failed read stopped the policy
/// for one tick, which commanded `hold` — a pose only ever assigned when driving stops, and
/// the assignment needed a sample, which is the one thing a failed read does not have. Mid
/// stride that meant one tick of "snap to the home pose" at full gain, then a controller
/// reset on the way back in. Roughly eight times a minute on a loaded board.
struct Coast {
    last: Option<duck_control::Sensors>,
    ticks: u32,
}

impl Coast {
    fn new() -> Self {
        Self {
            last: None,
            ticks: 0,
        }
    }

    /// Feed a tick's read result; get back what the policy may step from.
    fn sample(&mut self, fresh: Option<duck_control::Sensors>) -> Option<duck_control::Sensors> {
        match fresh {
            Some(sensors) => {
                self.ticks = 0;
                self.last = Some(sensors);
                Some(sensors)
            }
            None if self.ticks < COAST_TICKS => {
                self.ticks += 1;
                self.last
            }
            None => None,
        }
    }

    /// Where the joints were the last time anything was actually read — what a fallback
    /// holds. `fallback` covers the ticks before the first successful read.
    fn known_positions(&self, fallback: [f64; NUM_JOINTS]) -> [f64; NUM_JOINTS] {
        self.last.map_or(fallback, |sensors| sensors.positions)
    }
}

/// Whether resuming from `stopped_at` warrants resetting the controller.
///
/// The reset zeroes the action history the policy observes and drops the low-pass anchor.
/// After a real pause that is right — the robot may be somewhere else entirely. After a
/// 20 ms bus hiccup it is itself the discontinuity the reset exists to prevent.
fn reset_on_resume(stopped_at: Option<Instant>, now: Instant) -> bool {
    stopped_at.is_none_or(|since| now.duration_since(since) >= RESET_AFTER_PAUSE)
}

/// Whether a voice bank has anything to play. One directory walk at startup: the bank is a
/// tree of per-tag directories, and an empty one (postinstall's `ensure-bank` failed, which
/// the hook deliberately downgrades to a warning) is exactly the case a `robot.sound` must
/// not answer "accepted" to.
fn has_any_wav(bank: &std::path::Path) -> bool {
    let Ok(tags) = std::fs::read_dir(bank) else {
        return false;
    };
    tags.filter_map(Result::ok).any(|tag| {
        std::fs::read_dir(tag.path()).is_ok_and(|mut wavs| {
            wavs.any(|w| w.is_ok_and(|w| w.path().extension().is_some_and(|ext| ext == "wav")))
        })
    })
}

/// The snapshot's fusion view as the state stream says it: the other orientation under the
/// name of what it is.
fn imu_fusion_state(tick: duck_control::feetech_snapshot::ImuFusionTick) -> proto::ImuFusionState {
    use duck_control::gyro_fusion::{FusionMode, Verdict};
    proto::ImuFusionState {
        verdict: match tick.verdict {
            Verdict::Follow => proto::ImuFusionVerdict::Follow,
            Verdict::Accepted => proto::ImuFusionVerdict::Accepted,
            Verdict::Rejected => proto::ImuFusionVerdict::Rejected,
            Verdict::Slew => proto::ImuFusionVerdict::Slew,
            Verdict::RealignLong => proto::ImuFusionVerdict::RealignLong,
            Verdict::RealignGap => proto::ImuFusionVerdict::RealignGap,
            Verdict::Fallback => proto::ImuFusionVerdict::Fallback,
            Verdict::Disabled => proto::ImuFusionVerdict::Disabled,
        },
        theta_deg: tick.theta_deg,
        fused: (tick.mode == FusionMode::Chip).then_some(tick.other_quat),
        chip: (tick.mode == FusionMode::Gyro).then_some(tick.other_quat),
    }
}

fn limit_name(limit: duck_control::safety::Limit) -> &'static str {
    use duck_control::safety::Limit;
    match limit {
        Limit::Deadman => "deadman",
        Limit::Range => "joint_range",
        Limit::NotFinite => "not_finite",
        Limit::Slew => "slew",
        Limit::Fall => "fall",
    }
}

/// Sample and publish everything that does not need sampling every tick, once per
/// [`RATE_WINDOW`].
///
/// Not part of the tick. The voltage/temperature registers are a second bus transaction —
/// about a millisecond — which is nothing once a second and would be 5% of the budget at
/// 50 Hz. A second is also faster than a pack can drain or a servo can heat up.
///
/// Called from the loop thread because that thread owns the IO, and nothing else may touch
/// the bus: a transaction issued from the IPC side would interleave bytes with a tick and
/// corrupt both. The IMU counters come from the same `io`, so they are mirrored here rather
/// than reached for from the socket.
fn publish_slow_sensors<T: RobotIo>(io: &mut Safety<T>, state: &RobotState) {
    let stale = io.imu_stale();
    state.imu_stale_blocks.store(stale.total, Ordering::Relaxed);
    state.imu_stale_run.store(stale.run, Ordering::Relaxed);
    state.imu_ready.store(io.imu_ready(), Ordering::Relaxed);

    // Before the bus read, and unconditionally: this is a `sysfs` read that owes the motor bus
    // nothing, and a board cooking behind a blocked vent is *more* likely to be worth seeing on
    // a robot whose servos have stopped answering, not less.
    if let Some(celsius) = soc::hottest_zone_c() {
        state.cpu_temp_c.store(celsius.to_bits(), Ordering::Relaxed);
    }
    // Same read, same reason, and kept as the last good one on a miss rather than cleared:
    // `None` from here means the board has no `cpufreq` sysfs at all, which does not become
    // true halfway through an uptime.
    if let Some(throttle) = soc::cpu_throttle() {
        state
            .cpu_throttle
            .store(Some(std::sync::Arc::new(throttle)));
    }

    match io.slow_sensors() {
        Ok(slow) => {
            let previous = f64::from_bits(state.battery_v.load(Ordering::Relaxed));
            // Seed from the first reading rather than blending up from zero, which would
            // spend ten seconds reporting a battery flatter than it is.
            let smoothed = if previous > 0.0 {
                BATTERY_EMA_ALPHA * slow.volts + (1.0 - BATTERY_EMA_ALPHA) * previous
            } else {
                slow.volts
            };
            state.battery_v.store(smoothed.to_bits(), Ordering::Relaxed);

            // Temperature is not smoothed: a servo's case is already a slow signal, and an
            // EMA would only delay the one reading anybody cares about — the joint climbing
            // towards its overheat shutdown.
            let (hottest, max_c) = slow.temps_c.iter().enumerate().fold(
                (0usize, f64::MIN),
                |(best, high), (joint, &t)| {
                    if t > high { (joint, t) } else { (best, high) }
                },
            );
            let mean_c = slow.temps_c.iter().sum::<f64>() / slow.temps_c.len() as f64;
            state.motor_max_c.store(max_c.to_bits(), Ordering::Relaxed);
            state
                .motor_mean_c
                .store(mean_c.to_bits(), Ordering::Relaxed);
            state.motor_hottest.store(hottest as u32, Ordering::Relaxed);
        }
        // Keep the last sample. A single failed transaction is ordinary on a serial bus, and
        // dropping to "unknown" over one would make the reported battery flicker. A bus that
        // is really gone already shows up in the verdict and in `bus.consecutive_errors`.
        Err(e) => tracing::debug!(error = %e, "slow-sensor read failed; keeping the last sample"),
    }
}

/// Own an endpoint even when no listener exists, as during startup or standalone init.
fn claim_lock(socket_path: &Path) -> std::io::Result<std::fs::File> {
    use std::fs::{OpenOptions, TryLockError};
    use std::io::{Error, ErrorKind};

    if let Some(parent) = socket_path.parent().filter(|p| !p.as_os_str().is_empty()) {
        std::fs::create_dir_all(parent)?;
    }

    // Append, rather than replace the extension: distinct --socket paths need distinct
    // locks. Never unlink this file, even at shutdown — a waiter could already have the
    // old inode open. The kernel releases the lock on exit, including SIGKILL.
    let mut lock_path = socket_path.as_os_str().to_os_string();
    lock_path.push(".lock");
    let lock = OpenOptions::new()
        .create(true)
        .read(true)
        .write(true)
        .truncate(false)
        .open(lock_path)?;
    match lock.try_lock() {
        Ok(()) => (),
        Err(TryLockError::WouldBlock) => {
            return Err(Error::new(
                ErrorKind::AddrInUse,
                "another robotd owns this socket",
            ));
        }
        Err(TryLockError::Error(e)) => return Err(e),
    }
    Ok(lock)
}

/// Claim one daemon endpoint, including the window before there is a listener to probe.
async fn claim_socket(socket_path: &Path) -> std::io::Result<(std::fs::File, UnixListener)> {
    use std::io::ErrorKind;
    use std::os::unix::fs::{FileTypeExt, PermissionsExt};

    let lock = claim_lock(socket_path)?;
    // Before bind, not after it. A regular file or a symlink at the path is a typo, and it is
    // refused here on every platform rather than left to the kernel: Linux fails to bind over
    // either, which is what made this look enforced, but macOS follows a dangling symlink and
    // creates the socket at its target, so a daemon there came up serving through a path nobody
    // asked for. That is the one platform `cargo test --workspace` is promised on.
    match std::fs::symlink_metadata(socket_path) {
        Ok(existing) if !existing.file_type().is_socket() => {
            return Err(std::io::Error::new(
                ErrorKind::AddrInUse,
                "the socket path exists and is not a socket; refusing to bind over it",
            ));
        }
        Ok(_) => (),
        Err(e) if e.kind() == ErrorKind::NotFound => (),
        Err(e) => return Err(e),
    }
    let listener = match UnixListener::bind(socket_path) {
        Ok(listener) => listener,
        Err(e) if e.kind() == ErrorKind::AddrInUse => {
            // An older daemon may own the socket without holding our new lock. Only a
            // real socket that refuses connections is stale; a timeout or a permission error
            // is not permission to remove somebody else's path.
            match tokio::time::timeout(Duration::from_secs(1), UnixStream::connect(socket_path))
                .await
            {
                Ok(Err(probe)) if probe.kind() == ErrorKind::ConnectionRefused => {
                    tracing::warn!(path = %socket_path.display(), "removing stale socket");
                    std::fs::remove_file(socket_path)?;
                    UnixListener::bind(socket_path)?
                }
                Ok(Err(probe)) => return Err(probe),
                _ => return Err(e),
            }
        }
        Err(e) => return Err(e),
    };
    std::fs::set_permissions(socket_path, std::fs::Permissions::from_mode(SOCKET_MODE))?;
    Ok((lock, listener))
}

async fn serve(
    state: Arc<RobotState>,
    intents: Arc<Intents>,
    listener: UnixListener,
    socket_path: PathBuf,
) -> std::io::Result<()> {
    tracing::info!(
        path = %socket_path.display(),
        mode = format!("{SOCKET_MODE:o}"),
        model_api = MODEL_API,
        "serving robot IPC"
    );

    loop {
        let (stream, _) = match listener.accept().await {
            Ok(pair) => pair,
            Err(e) => {
                tracing::warn!(error = %e, "accept failed");
                continue;
            }
        };
        let state = Arc::clone(&state);
        let intents = Arc::clone(&intents);
        tokio::spawn(async move {
            if let Err(e) = handle(state, intents, stream).await {
                tracing::debug!(error = %e, "connection ended");
            }
        });
    }
}

async fn handle(
    state: Arc<RobotState>,
    intents: Arc<Intents>,
    stream: UnixStream,
) -> std::io::Result<()> {
    let peer = stream.peer_cred()?;
    let (read_half, mut write_half) = stream.into_split();
    let mut lines = BufReader::new(read_half).lines();

    // `None` until the client subscribes. Once set, the connection is both a request
    // channel and a state stream, so the loop below waits on whichever speaks first.
    let mut states: Option<tokio::sync::broadcast::Receiver<Arc<proto::RobotState>>> = None;
    // What to advertise, once `btd` has subscribed. A second stream on the same connection, which
    // is why the read loop selects over a pair of options rather than one receiver.
    let mut beacons: Option<tokio::sync::broadcast::Receiver<proto::ChoraleAdvertise>> = None;
    let mut decimate = Duration::ZERO;
    let mut last_sent: Option<Instant> = None;

    struct LeaseGuard {
        plane: Arc<controller_host::ControlPlane>,
        tokens: Vec<String>,
    }
    impl Drop for LeaseGuard {
        fn drop(&mut self) {
            self.plane
                .release_on_disconnect(std::mem::take(&mut self.tokens));
        }
    }
    let mut lease_guard = LeaseGuard {
        plane: Arc::clone(&state.controller_plane),
        tokens: Vec::new(),
    };

    loop {
        // Three things can happen: a request arrives, a state frame is due for a subscriber, or a
        // beacon is due for `btd`. Written as nested selects rather than one, because the two
        // streams are independent options and a client normally has neither.
        let line = match (states.as_mut(), beacons.as_mut()) {
            (None, None) => lines.next_line().await?,
            (None, Some(rx)) => {
                tokio::select! {
                    line = lines.next_line() => line?,
                    received = rx.recv() => {
                        match received {
                            Ok(advertise) => {
                                write_line(
                                    &mut write_half,
                                    &proto::Request::notify(&proto::Call::ChoraleBeaconSet(advertise)),
                                )
                                .await?;
                            }
                            // Lagged: `btd` fell behind on beats. The newest beacon is the only
                            // one worth having — an old beat is a beat that has already passed.
                            Err(tokio::sync::broadcast::error::RecvError::Lagged(n)) => {
                                tracing::debug!(dropped = n, "chorale subscriber fell behind");
                            }
                            Err(tokio::sync::broadcast::error::RecvError::Closed) => return Ok(()),
                        }
                        continue;
                    }
                }
            }
            (Some(rx), beacon_rx) => {
                let mut pending = beacon_rx;
                tokio::select! {
                    line = lines.next_line() => line?,
                    received = async {
                        match pending.as_mut() {
                            Some(rx) => rx.recv().await,
                            // Never resolves, so the select falls to the other arms.
                            None => std::future::pending().await,
                        }
                    } => {
                        match received {
                            Ok(advertise) => {
                                write_line(
                                    &mut write_half,
                                    &proto::Request::notify(&proto::Call::ChoraleBeaconSet(advertise)),
                                )
                                .await?;
                            }
                            Err(tokio::sync::broadcast::error::RecvError::Lagged(n)) => {
                                tracing::debug!(dropped = n, "chorale subscriber fell behind");
                            }
                            Err(tokio::sync::broadcast::error::RecvError::Closed) => return Ok(()),
                        }
                        continue;
                    }
                    received = rx.recv() => {
                        match received {
                            Ok(state) => {
                                // Decimate per subscriber: a dashboard asking for 10 Hz
                                // should not cost what a digital twin asking for 50 does.
                                let due = last_sent
                                    .map(|at| at.elapsed() >= decimate)
                                    .unwrap_or(true);
                                if due {
                                    last_sent = Some(Instant::now());
                                    write_line(&mut write_half, &proto::Request::notify_state(&state))
                                        .await?;
                                }
                            }
                            // Lagged: the client fell behind and lost frames. That is the
                            // designed behaviour — state is advisory and must never apply
                            // backpressure to the control loop — so carry on from the newest.
                            Err(tokio::sync::broadcast::error::RecvError::Lagged(n)) => {
                                tracing::debug!(dropped = n, "state subscriber fell behind");
                            }
                            Err(tokio::sync::broadcast::error::RecvError::Closed) => return Ok(()),
                        }
                        continue;
                    }
                }
            }
        };
        let Some(line) = line else { return Ok(()) };

        if line.trim().is_empty() {
            continue;
        }
        if line.len() > MAX_LINE {
            let response = proto::Response::err(
                None,
                proto::Error::new(proto::code::INVALID_REQUEST, "request too large"),
            );
            write_line(&mut write_half, &response).await?;
            continue;
        }

        let request: proto::Request = match serde_json::from_str(&line) {
            Ok(request) => request,
            Err(e) => {
                let response = proto::Response::err(
                    None,
                    proto::Error::new(proto::code::PARSE_ERROR, e.to_string()),
                );
                write_line(&mut write_half, &response).await?;
                continue;
            }
        };

        if request.method == proto::method::ROBOT_RAW_SUBSCRIBE {
            if let Some(id) = request.id.clone() {
                let params = request.params.unwrap_or_else(|| serde_json::json!({}));
                if let Err(error) = serde_json::from_value::<proto::RawSubscribeParams>(params) {
                    write_line(
                        &mut write_half,
                        &proto::Response::err(
                            Some(id),
                            proto::Error::new(proto::code::INVALID_PARAMS, error.to_string()),
                        ),
                    )
                    .await?;
                    continue;
                }
                drop(states);
                drop(beacons);
                return raw_stream::serve(state, lines, write_half, id).await;
            }
            continue;
        }

        if request.method.starts_with("controller.") {
            if let Some(id) = request.id.clone() {
                handle_controller_rpc(
                    &state,
                    &mut lease_guard.tokens,
                    &mut write_half,
                    id,
                    &request.method,
                    request.params.unwrap_or_else(|| serde_json::json!({})),
                )
                .await?;
            }
            continue;
        }

        if matches!(
            request.method.as_str(),
            "robot.relax" | "robot.init" | "robot.enable" | "robot.shutdown"
        ) || (request.method == "robot.busCommand"
            && request
                .params
                .as_ref()
                .and_then(|p| p.get("action"))
                .and_then(|a| a.as_str())
                == Some("relax"))
        {
            tracing::warn!(method = %request.method, peer_uid = peer.uid(), peer_pid = ?peer.pid(),
                "control request received (not execution confirmation)");
        }

        if state.commissioning.load(Ordering::Relaxed)
            && matches!(request.method.as_str(), "robot.relax" | "robot.stop")
        {
            let response = feetech_commissioning::dispatch(
                &state,
                request.id.clone().unwrap_or(proto::Id::Number(0)),
                serde_json::json!({"action":"relax"}),
            )
            .await;
            if request.id.is_some() {
                write_line(&mut write_half, &response).await?;
            }
            continue;
        }
        if request.method == "robot.busCommand" {
            if let Some(id) = request.id.clone() {
                let response = feetech_commissioning::dispatch(
                    &state,
                    id,
                    request.params.clone().unwrap_or_default(),
                )
                .await;
                write_line(&mut write_half, &response).await?;
            }
            continue;
        }
        if request.method == "robot.startupSubscribe" {
            let mut receiver = state.startup.subscribe();
            let first = receiver.borrow_and_update().clone();
            write_line(&mut write_half, &serde_json::json!({"jsonrpc":"2.0","id":request.id,"result":first})).await?;
            loop {
                tokio::select! {
                    changed = receiver.changed() => {
                        if changed.is_err() { break; }
                        let report = receiver.borrow_and_update().clone();
                        write_line(&mut write_half, &serde_json::json!({"jsonrpc":"2.0","method":"robot.startup","params":report})).await?;
                    }
                    _ = lines.next_line() => break,
                }
            }
            return Ok(());
        }
        if request.method == "robot.busStatus" {
            if let Some(id) = request.id.clone() {
                if let Some(report) = state.bus_status.load_full()
                    && startup_phase(report.get("phase").and_then(serde_json::Value::as_str))
                {
                    // An empty native snapshot already exists while ID 200 is
                    // warming. Keep the actual startup phase visible to clients.
                    let response = BorrowedBusStatus {
                        jsonrpc: proto::JSONRPC_VERSION,
                        id: &id,
                        result: aged_bus_report(&state, report.as_ref()),
                    };
                    write_line(&mut write_half, &response).await?;
                } else if let Some(report) = state.bus_snapshot.load_full() {
                    let response = proto::Response::ok(Some(id), report.as_ref());
                    write_line(&mut write_half, &response).await?;
                } else if let Some(snapshot) = state.raw.latest.load_full()
                    && let Some(bus) = snapshot.bus.as_ref()
                {
                    let report = bus.report();
                    let response = BorrowedBusStatus {
                        jsonrpc: proto::JSONRPC_VERSION,
                        id: &id,
                        result: std::borrow::Cow::Borrowed(&report),
                    };
                    write_line(&mut write_half, &response).await?;
                } else if let Some(report) = state.bus_status.load_full() {
                    let response = BorrowedBusStatus {
                        jsonrpc: proto::JSONRPC_VERSION,
                        id: &id,
                        result: aged_bus_report(&state, report.as_ref()),
                    };
                    write_line(&mut write_half, &response).await?;
                } else {
                    let response = proto::Response::err(
                        Some(id),
                        proto::Error::new(
                            proto::code::INVALID_REQUEST,
                            "native bus report is not available in this mode",
                        ),
                    );
                    write_line(&mut write_half, &response).await?;
                }
            }
            continue;
        }
        let call = request.as_call();

        // Notifications get no reply, per the spec. Continuous intents arrive this way —
        // at 50 Hz a response per message would be pure overhead, and there is nothing
        // useful to say about a velocity that is superseded 20 ms later.
        let Some(id) = request.id.clone() else {
            if !state.read_only.load(Ordering::Relaxed)
                && let Ok(call) = call
            {
                apply_intent(&state, &intents, &call);
            }
            continue;
        };

        if let Ok(proto::Call::ChoraleSubscribe) = &call {
            // `btd` asking what to put on the air. One connection carries both directions: this
            // stream down, and `chorale.heard` notifications up.
            beacons = Some(state.chorale_tx.subscribe());
        }

        if let Ok(proto::Call::RobotSubscribe(params)) = &call {
            decimate = params
                .hz
                .filter(|hz| *hz > 0)
                .map(|hz| Duration::from_secs_f64(1.0 / hz as f64))
                .unwrap_or(Duration::ZERO);
            // Subscribing again replaces the rate rather than opening a second stream.
            states = Some(state.state_tx.subscribe());
            last_sent = None;
        }

        let response = match call {
            Ok(call) => dispatch(&state, &intents, id, &call),
            Err(e) => proto::Response::err(Some(id), e),
        };
        write_line(&mut write_half, &response).await?;
    }
}

async fn handle_controller_rpc(
    state: &RobotState,
    conn_tokens: &mut Vec<String>,
    write_half: &mut tokio::net::unix::OwnedWriteHalf,
    id: proto::Id,
    method: &str,
    params: serde_json::Value,
) -> std::io::Result<()> {
    use std::os::fd::AsRawFd;

    if state.read_only.load(Ordering::Relaxed) && method != proto::method::CONTROLLER_LAYOUT {
        let resp = proto::Response::err(
            Some(id),
            proto::Error::new(
                proto::code::INVALID_REQUEST,
                "robotd is read-only: controller mutations are disabled",
            ),
        );
        return write_line(write_half, &resp).await;
    }

    match method {
        proto::method::CONTROLLER_LAYOUT => {
            if let Err(e) = serde_json::from_value::<proto::ControllerLayoutParams>(params) {
                let resp = proto::Response::err(
                    Some(id),
                    proto::Error::new(proto::code::INVALID_PARAMS, e.to_string()),
                );
                return write_line(write_half, &resp).await;
            }
            let layout = state.controller_plane.layout();
            write_line(write_half, &proto::Response::ok(Some(id), &layout)).await
        }
        proto::method::CONTROLLER_CLAIM => {
            let parsed: proto::ControllerClaimParams = match serde_json::from_value(params) {
                Ok(p) => p,
                Err(e) => {
                    let resp = proto::Response::err(
                        Some(id),
                        proto::Error::new(proto::code::INVALID_PARAMS, e.to_string()),
                    );
                    return write_line(write_half, &resp).await;
                }
            };
            let outcome = state.controller_plane.claim(parsed).await;
            if outcome.result.accepted
                && let Some(fd) = outcome.cmd_fd
            {
                if let Some(tok) = &outcome.result.token {
                    conn_tokens.push(tok.clone());
                }
                let resp = proto::Response::ok(Some(id), &outcome.result);
                let mut line = serde_json::to_string(&resp)
                    .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e))?;
                line.push('\n');
                return shm::write_line_with_fd(write_half, line.as_bytes(), fd.as_raw_fd()).await;
            }
            write_line(write_half, &proto::Response::ok(Some(id), &outcome.result)).await
        }
        proto::method::CONTROLLER_RENEW => {
            let parsed: proto::ControllerRenewParams = match serde_json::from_value(params) {
                Ok(p) => p,
                Err(e) => {
                    let resp = proto::Response::err(
                        Some(id),
                        proto::Error::new(proto::code::INVALID_PARAMS, e.to_string()),
                    );
                    return write_line(write_half, &resp).await;
                }
            };
            let res = state.controller_plane.renew(parsed).await;
            write_line(write_half, &proto::Response::ok(Some(id), &res)).await
        }
        proto::method::CONTROLLER_RELEASE => {
            let parsed: proto::ControllerReleaseParams = match serde_json::from_value(params) {
                Ok(p) => p,
                Err(e) => {
                    let resp = proto::Response::err(
                        Some(id),
                        proto::Error::new(proto::code::INVALID_PARAMS, e.to_string()),
                    );
                    return write_line(write_half, &resp).await;
                }
            };
            let res = state.controller_plane.release(parsed.token.clone()).await;
            if res.accepted {
                conn_tokens.retain(|t| t != &parsed.token);
            }
            write_line(write_half, &proto::Response::ok(Some(id), &res)).await
        }
        proto::method::CONTROLLER_SET_MODE => {
            let parsed: proto::ControllerSetModeParams = match serde_json::from_value(params) {
                Ok(p) => p,
                Err(e) => {
                    let resp = proto::Response::err(
                        Some(id),
                        proto::Error::new(proto::code::INVALID_PARAMS, e.to_string()),
                    );
                    return write_line(write_half, &resp).await;
                }
            };
            let mode_req = match parsed.mode.as_str() {
                "limp" => Ok(controller_host::ModeRequest::Limp),
                "hold" => Ok(controller_host::ModeRequest::Hold),
                "builtin-policy" | "builtin" => Ok(controller_host::ModeRequest::BuiltinPolicy),
                "external" => {
                    let sync = match parsed.sync_mode.as_deref() {
                        Some(_) => controller_host::SyncMode::parse(
                            parsed.sync_mode.as_deref(),
                            parsed.lockstep_deadline_us,
                        )
                        .map(Some),
                        None => Ok(None),
                    };
                    sync.map(|sync_mode| controller_host::ModeRequest::External {
                        max_rate_rad_s: parsed.max_rate_rad_s,
                        sync_mode,
                    })
                }
                "plugin" => match parsed.plugin_path.as_deref() {
                    Some(path_str) if !path_str.is_empty() => {
                        let path = PathBuf::from(path_str);
                        let budget = match parsed.plugin_budget_us {
                            Some(0) => None,
                            Some(us) => Some(Duration::from_micros(us)),
                            None => Some(Duration::from_millis(5)),
                        };
                        match tokio::task::spawn_blocking(move || {
                            // SAFETY: Caller explicitly requested loading this trusted native plugin.
                            unsafe { duck_control::plugin::Plugin::load(&path, budget) }
                        })
                        .await
                        {
                            Ok(Ok(plugin)) => Ok(controller_host::ModeRequest::Custom {
                                mode: duck_control::controller::Mode::Plugin,
                                controller: Box::new(plugin),
                                owned_mask: controller_host::ALL_JOINTS_MASK,
                                max_rate_rad_s: parsed.max_rate_rad_s,
                            }),
                            Ok(Err(e)) => Err(format!("plugin load failed: {e}")),
                            Err(e) => Err(format!("plugin loader task failed: {e}")),
                        }
                    }
                    _ => Err("plugin mode requires a non-empty plugin_path".to_owned()),
                },
                other => Err(format!(
                    "unknown controller mode {other:?}; expected limp, hold, builtin-policy, plugin, or external"
                )),
            };
            let result = match mode_req {
                Ok(req) => match state.controller_plane.set_mode(req).await {
                    Ok(st) => proto::ControllerModeResult {
                        accepted: true,
                        mode: controller_host::mode_wire_name(st.mode).to_owned(),
                        owned_mask: st.owned_mask,
                        reason: None,
                    },
                    Err(reason) => {
                        let st = state.controller_plane.status();
                        proto::ControllerModeResult {
                            accepted: false,
                            mode: controller_host::mode_wire_name(st.mode).to_owned(),
                            owned_mask: st.owned_mask,
                            reason: Some(reason),
                        }
                    }
                },
                Err(reason) => {
                    let st = state.controller_plane.status();
                    proto::ControllerModeResult {
                        accepted: false,
                        mode: controller_host::mode_wire_name(st.mode).to_owned(),
                        owned_mask: st.owned_mask,
                        reason: Some(reason),
                    }
                }
            };
            write_line(write_half, &proto::Response::ok(Some(id), &result)).await
        }
        proto::method::CONTROLLER_SET_LOOP_RATE => {
            let parsed: proto::ControllerSetLoopRateParams = match serde_json::from_value(params) {
                Ok(p) => p,
                Err(e) => {
                    let resp = proto::Response::err(
                        Some(id),
                        proto::Error::new(proto::code::INVALID_PARAMS, e.to_string()),
                    );
                    return write_line(write_half, &resp).await;
                }
            };
            let res = state.controller_plane.set_loop_rate(parsed).await;
            write_line(write_half, &proto::Response::ok(Some(id), &res)).await
        }
        proto::method::CONTROLLER_RECORDER_START => {
            let parsed: proto::ControllerRecorderStartParams = match serde_json::from_value(params)
            {
                Ok(p) => p,
                Err(e) => {
                    let resp = proto::Response::err(
                        Some(id),
                        proto::Error::new(proto::code::INVALID_PARAMS, e.to_string()),
                    );
                    return write_line(write_half, &resp).await;
                }
            };
            let res = state.controller_plane.recorder_start(parsed).await;
            write_line(write_half, &proto::Response::ok(Some(id), &res)).await
        }
        proto::method::CONTROLLER_RECORDER_STOP => {
            if let Err(e) = serde_json::from_value::<proto::ControllerRecorderStopParams>(params) {
                let resp = proto::Response::err(
                    Some(id),
                    proto::Error::new(proto::code::INVALID_PARAMS, e.to_string()),
                );
                return write_line(write_half, &resp).await;
            }
            let res = state.controller_plane.recorder_stop().await;
            write_line(write_half, &proto::Response::ok(Some(id), &res)).await
        }
        _ => {
            let resp = proto::Response::err(
                Some(id),
                proto::Error::new(
                    proto::code::METHOD_NOT_FOUND,
                    format!("unknown method {method:?}"),
                ),
            );
            write_line(write_half, &resp).await
        }
    }
}

/// Answer one request.
///
/// Synchronous and allocation-light on purpose: these answers must be available even when
/// everything else is broken.
/// Apply a continuous intent. Shared by the notification path and the request path, so a
/// client that sends `robot.move` with an `id` is not silently ignored — the spec permits
/// either, and refusing one because of a framing choice would be a surprise.
fn mouth_intent_ready(
    homed: bool,
    falling: bool,
    sensors: bool,
    imu_warm: bool,
    powered_off: bool,
) -> bool {
    homed && !falling && sensors && imu_warm && !powered_off
}

fn apply_intent(state: &RobotState, intents: &Intents, call: &proto::Call) -> bool {
    match call {
        proto::Call::RobotMove(p) => {
            intents.set_twist([p.vx, p.vy, p.vyaw]);
            true
        }
        proto::Call::RobotHead(p) => {
            intents.set_head([p.neck_pitch, p.head_pitch, p.head_yaw, p.head_roll]);
            true
        }
        proto::Call::RobotPose(p) => {
            intents.set_pose(intents::PoseIntent {
                body: [p.z, p.roll, p.pitch],
                active: p.active,
            });
            true
        }
        proto::Call::RobotMouth(p) => {
            intents.set_mouth(p.open);
            true
        }
        // A beacon `btd` heard. A notification because it is one-way and frequent, and because
        // there is nothing to say back about a beat.
        proto::Call::ChoraleHeard(p) => {
            intents.heard_chorale(p.clone());
            true
        }
        // A skill as a notification: how a client spells "the button is held" — `padd`
        // resends `roulade` every tick to keep a chain alive, and an answer per resend
        // would be pure overhead. The one-shot press stays a request (`dispatch` refuses
        // it with a reason); the loop arbitrates either way.
        proto::Call::RobotDo(p) => {
            if bus_startup_refusal(state).is_none() {
                queue_skill(state, intents, &p.skill);
            }
            true
        }
        // Same story for the wheee hold, which arrives per tick while the trigger is down.
        proto::Call::RobotSound(p) => {
            intents.request_sound(*p);
            true
        }
        _ => false,
    }
}

/// One phrase for the journal: which of the three things a pending change is.
fn describe_change(change: &intents::PolicyChange) -> String {
    match change {
        intents::PolicyChange::Slot {
            slot,
            path: Some(path),
        } => format!("{slot} <- {}", path.display()),
        intents::PolicyChange::Slot { slot, path: None } => format!("{slot} reset"),
        intents::PolicyChange::ResetAll => "all slots reset".to_owned(),
        intents::PolicyChange::Reload => "reload".to_owned(),
    }
}

/// Is the robot already in the state a `robot.loadPolicy` is asking for?
///
/// `Some(reason)` when the answer is yes and there is nothing to queue. The alternative is a
/// visible ten-second non-event: the robot goes home, reloads seven networks, and comes back to
/// exactly what it was running. `robot.setMode` has treated "already in that mode" as an
/// acceptance since it existed, and for the same reason — the caller asked for a state and that
/// state is what they have.
///
/// **A slot carrying an error is never already-done, whatever its path says.** An override that
/// failed at boot has been dropped in memory, so the slot reads as not-overridden and running the
/// default — which looks exactly like a slot that was never touched. Resetting it is how the
/// error and the config line that caused it get cleared, so that request has to go through.
fn already_loaded(
    state: &RobotState,
    slot: Option<Slot>,
    path: Option<&std::path::Path>,
) -> Option<String> {
    let slots = state.policy_slots.load();
    let settled = |reported: &proto::PolicySlot| -> bool {
        if reported.error.is_some() {
            return false;
        }
        match path {
            Some(path) => reported.path.as_deref() == Some(path.display().to_string().as_str()),
            None => !reported.overridden,
        }
    };

    match slot {
        Some(slot) => {
            let reported = slots.iter().find(|s| s.slot == slot.as_str())?;
            settled(reported).then(|| match path {
                Some(path) => format!("{slot} is already running {}", path.display()),
                None => format!("{slot} is already this robot's own policy"),
            })
        }
        None => slots
            .iter()
            .all(settled)
            .then(|| "every slot is already this robot's own policy".to_owned()),
    }
}

/// Validate a `robot.loadPolicy` and, if it holds up, queue it for the loop.
///
/// **The file is opened here**, on the IPC runtime rather than the control thread. The swap
/// itself happens at the home pose seconds later, so without this the answer to
/// `robotctl policy load walk some-51d-thing.onnx` would be "accepted" followed by a robot that
/// did not change, and the reason would be a journal line. Validating first turns that into
/// `observation width is 51, expected 61` before the caller's command returns.
///
/// It is not a guarantee — the file can still be replaced between here and the home pose — which
/// is why the loop keeps the controller it has when the real load fails.
/// Every skill this robot has, as the table a client edits and sends back.
///
/// Read from the config file rather than from the running snapshot, because the two answer
/// different questions: the snapshot says what is *loaded*, and this says what is *configured* —
/// which is what an editor needs, including an entry whose file has gone missing.
///
/// `built_in` carries the two names `robot.do` answers to that are not table entries at all:
/// `ground_pick` writes a scripted phase and `sit_toggle` is latched. A client offering "what can
/// this robot do" needs both lists, and would otherwise conclude those two do not exist.
fn skills_report(state: &RobotState) -> proto::SkillsResult {
    let configured = params::Params::load(&state.config_path, false)
        .map(|p| p.policy.clone())
        .unwrap_or_default();
    let overridden: std::collections::HashSet<String> =
        configured.skills.iter().map(|s| s.name.clone()).collect();

    let names = state.policies.load();
    proto::SkillsResult {
        skills: configured
            .resolved_skills()
            .iter()
            .map(|skill| proto::SkillParams {
                name: skill.name.clone(),
                path: skill.path.as_ref().map(|p| p.display().to_string()),
                duration: Some(skill.duration),
                command: Some(skill.command),
                unwind: Some(skill.unwind),
                unwind_s: Some(skill.unwind_s),
                chain: Some(skill.chain),
                action_scale: skill.params.action_scale,
                gain_ratio: skill.params.gain_ratio,
                overridden: overridden.contains(&skill.name),
            })
            .collect(),
        built_in: ["ground_pick", "sit_toggle"]
            .into_iter()
            .filter(|name| {
                names.skills.iter().all(|s| s != name)
                    && match *name {
                        "ground_pick" => names.ground_pick.is_some(),
                        _ => names.sitstand.is_some(),
                    }
            })
            .map(str::to_owned)
            .collect(),
    }
}

/// Add a skill, or change one.
///
/// **Written to the config file and reloaded here**, so one call is the whole operation. The
/// alternative was a client writing and then remembering to call `robot.reloadPolicies`, and a
/// client that forgot would leave a robot whose file and behaviour disagree until the next
/// restart — the exact state `robotctl policy load` exists to reconcile.
///
/// The reload is what checks the policy: it opens the file and refuses the shape, reporting the
/// slot as degraded rather than taking the robot down. So this validates what it cheaply can —
/// a name, a length, a path that exists — and leaves the network to the loader.
fn set_skill_request(
    p: &proto::SkillParams,
    state: &RobotState,
    intents: &Intents,
) -> proto::IntentResult {
    if p.name.trim().is_empty() {
        return proto::IntentResult::refused(
            "a skill needs a name; it is what `robot.do` asks for",
        );
    }
    // The two the daemon drives itself. Checked here so the refusal arrives before the file is
    // read and the answer names the caller's own request; `edit::set_skill` refuses the same
    // names for whoever comes the other way, which is the writer `robotctl policy add` uses.
    if params::DAEMON_OWNED_SKILLS.contains(&p.name.as_str()) {
        return proto::IntentResult::refused(format!(
            "{} is driven by the robot itself and cannot be a table entry",
            p.name
        ));
    }

    // An existing entry supplies whatever this call leaves out, so a client may send one field.
    let existing = params::Params::load(&state.config_path, false)
        .ok()
        .and_then(|params| {
            params
                .policy
                .resolved_skills()
                .into_iter()
                .find(|s| s.name == p.name)
        });

    let duration = match p.duration.or(existing.as_ref().map(|s| s.duration)) {
        Some(duration) if duration > 0.0 => duration,
        Some(_) => {
            return proto::IntentResult::refused("a skill's duration must be more than zero");
        }
        None => {
            return proto::IntentResult::refused(format!(
                "{:?} is new here, so it needs a duration — how long it runs, in seconds",
                p.name
            ));
        }
    };

    let path = match &p.path {
        Some(path) => Some(std::path::PathBuf::from(path)),
        None => existing.as_ref().and_then(|s| s.path.clone()),
    };
    // **Through the same gate `robot.loadPolicy` puts a slot's file through**, and for a sharper
    // reason here: a skill is not one of `Slot::ALL`, so the startup check that drops an
    // unloadable *slot* override never looks at it. Without this, a skill pointed at something
    // that is not a policy is accepted, the reload it triggers fails building the controller,
    // the robot keeps what it had, and the only trace is a log line — the caller is told the
    // skill was added and finds out by pressing the button.
    if let Some(path) = &path
        && !params::is_none_sentinel(path)
    {
        if !path.exists() {
            return proto::IntentResult::refused(format!("no such file: {}", path.display()));
        }
        // Only when the error is about the *file*. A board with no ONNX runtime cannot validate
        // anything, and refusing a config edit on those grounds would send somebody to replace a
        // policy that is fine — the same distinction `drop_unloadable_overrides` draws at
        // startup, and what `PolicyError::path` exists for.
        if let Err(e) = duck_control::policy::validate(path)
            && e.path().is_some()
        {
            return proto::IntentResult::refused(e.to_string());
        }
    }

    let skill = params::SkillDef {
        name: p.name.clone(),
        path,
        duration,
        command: p
            .command
            .or(existing.as_ref().map(|s| s.command))
            .unwrap_or_default(),
        unwind: p
            .unwind
            .or(existing.as_ref().map(|s| s.unwind))
            .unwrap_or_default(),
        unwind_s: p
            .unwind_s
            .or(existing.as_ref().map(|s| s.unwind_s))
            .unwrap_or(0.0),
        chain: p
            .chain
            .or(existing.as_ref().map(|s| s.chain))
            .unwrap_or(false),
        params: params::SkillOverrides {
            action_scale: p
                .action_scale
                .or(existing.as_ref().and_then(|s| s.params.action_scale)),
            gain_ratio: p
                .gain_ratio
                .or(existing.as_ref().and_then(|s| s.params.gain_ratio)),
        },
    };

    if let Err(e) = params::edit::set_skill(&state.config_path, &skill) {
        return proto::IntentResult::refused(e);
    }
    intents.request_policy_change(intents::PolicyChange::Reload);
    proto::IntentResult::accepted()
}

/// Take a skill out of the table.
///
/// A skill this robot's release ships comes back when the override is removed, which is why this
/// says which happened rather than only that it worked.
fn remove_skill_request(
    p: &proto::SkillNameParams,
    state: &RobotState,
    intents: &Intents,
) -> proto::IntentResult {
    match params::edit::remove_skill(&state.config_path, &p.name) {
        Ok(false) => {
            proto::IntentResult::already(format!("no configured skill called {:?}", p.name))
        }
        Err(e) => proto::IntentResult::refused(e),
        Ok(true) => {
            intents.request_policy_change(intents::PolicyChange::Reload);
            proto::IntentResult::accepted()
        }
    }
}

/// What each bindable pad button runs, with the two things a client cannot work out alone.
///
/// `overridden` saves it knowing the defaults, and `error` names a binding that will do nothing
/// when pressed — a skill somebody removed, or a name typed wrong before this daemon could check
/// it. Pressing the button is otherwise the only way to discover that, and a button that silently
/// does nothing reads as a broken robot rather than a stale config.
fn pad_bindings_report(config: &std::path::Path, state: &RobotState) -> proto::PadBindingsResult {
    let bindings = params::edit::pad_bindings(config).unwrap_or_default();
    let defaults = params::PadParams::default();
    let known = do_names(&state.policies.load());

    proto::PadBindingsResult {
        bindings: params::PadParams::BUTTONS
            .iter()
            .filter_map(|button| {
                let skill = bindings.skill(button)?;
                Some(proto::PadBinding {
                    button: (*button).to_owned(),
                    skill: skill.to_owned(),
                    overridden: Some(skill) != defaults.skill(button),
                    // An empty binding is a button switched off on purpose, not a fault.
                    error: (!skill.is_empty() && !known.iter().any(|s| s == skill))
                        .then(|| format!("this robot has no skill called {skill:?}")),
                })
            })
            .collect(),
    }
}

/// Put a skill on a button, or clear it.
///
/// **Written to the config file, because there is nowhere else it could go.** `padd` re-reads
/// `[pad]` every second, so a binding held in memory here would be reverted before the caller let
/// go of the phone. That also means this needs no reload call and no restart: the change is live
/// within a second of the write.
///
/// The name is checked against the skills this robot has, which is the reason this call is served
/// here rather than beside the rest of `pad.*` in `configd`. A refusal naming the real skills is
/// worth much more than a button that turns out to do nothing.
fn bind_pad_request(p: &proto::PadBindParams, state: &RobotState) -> proto::IntentResult {
    let defaults = params::PadParams::default();
    if defaults.skill(&p.button).is_none() {
        return proto::IntentResult::refused(format!(
            "no bindable button called {:?}; expected one of {}",
            p.button,
            params::PadParams::names()
        ));
    }

    // Absent is "put it back", exactly as an absent path is for `robot.loadPolicy`.
    let wanted = match p.skill.as_deref() {
        Some(skill) => skill,
        None => defaults.skill(&p.button).unwrap_or_default(),
    };

    if !wanted.is_empty() {
        let known = do_names(&state.policies.load());
        if !known.iter().any(|s| s == wanted) {
            return proto::IntentResult::refused(format!(
                "this robot has no skill called {wanted:?} — it has {}",
                if known.is_empty() {
                    "none".to_owned()
                } else {
                    known.join(", ")
                }
            ));
        }
    }

    let current = params::edit::pad_bindings(&state.config_path).unwrap_or_default();
    if current.skill(&p.button) == Some(wanted) {
        return proto::IntentResult::already(format!("{} already runs {wanted:?}", p.button));
    }

    match params::edit::bind_pad(&state.config_path, &p.button, wanted) {
        Ok(()) => proto::IntentResult::accepted(),
        Err(e) => proto::IntentResult::refused(e),
    }
}

fn load_policy_request(
    p: &proto::LoadPolicyParams,
    state: &RobotState,
    intents: &Intents,
) -> proto::IntentResult {
    // The one combination the wire type allows and nothing means: there is no such thing as
    // loading one file into every slot.
    if p.slot.is_none() && p.path.is_some() {
        return proto::IntentResult::refused(
            "a path needs a slot; omit both to reset every slot to its default",
        );
    }

    let slot = match p.slot.as_deref() {
        None => None,
        Some(name) => match Slot::parse(name) {
            Some(slot) => Some(slot),
            None => {
                return proto::IntentResult::refused(format!(
                    "no policy slot named {name:?}; expected one of {}",
                    Slot::names()
                ));
            }
        },
    };

    // Writing an override a disabled loop will never read is a config edit that silently does
    // nothing, which is the failure `robotctl policy load` exists to remove.
    if !state.policy_enabled {
        return proto::IntentResult::refused(
            "policies are disabled on this robot; set [policy] enabled = true first",
        );
    }

    let path = match p.path.as_deref() {
        None => None,
        // The literal that turns a slot off, exactly as `[policy] <slot> = "none"` does. It names
        // no file, so there is nothing to make absolute and nothing to open — and it has to be
        // reachable from here, because the one published community policy that needs a slot
        // disabled is the reason a person would ever want to.
        Some(path) if params::is_none_sentinel(std::path::Path::new(path)) => {
            match slot {
                None => {
                    return proto::IntentResult::refused(
                        "a slot to disable, or omit both to reset",
                    );
                }
                // The one slot that cannot be empty: a robot with no walking network has nothing
                // to run, and every other slot resolving to it is what makes the rest optional.
                // Refused here rather than left to the config layer, which now falls back
                // instead of honouring it — a request that would be quietly ignored is worse
                // than one that is answered.
                Some(Slot::Walk) => {
                    return proto::IntentResult::refused(
                        "the walking policy cannot be switched off — it is what every other \
                         slot falls back to. `policy reset walk` returns it to this robot's own",
                    );
                }
                Some(_) => {}
            }
            Some(PathBuf::from("none"))
        }
        Some(path) => {
            let path = PathBuf::from(path);
            // `robotd`'s working directory is not the caller's, so a relative path would name a
            // different file at each end — a refusal is better than loading the wrong one.
            if !path.is_absolute() {
                return proto::IntentResult::refused(format!(
                    "{} is not an absolute path",
                    path.display()
                ));
            }
            if let Err(e) = duck_control::policy::validate(&path) {
                return proto::IntentResult::refused(e.to_string());
            }
            Some(path)
        }
    };

    // **Written down before it is asked for.** A slot is a config key and nothing else, so a
    // load the file does not record is one the next restart undoes — which is the ephemeral
    // "try it until reboot" mode §3 of the policy-channel design considered and rejected. It
    // was that mode by accident for as long as `robotctl` wrote the file and the method did
    // not, which made `policy load` and `robot.loadPolicy` the same words with different
    // durability depending on who asked.
    //
    // Before the request rather than after, because the write is the half that can still
    // refuse: a file this daemon cannot write is a refusal the caller can act on, where a
    // robot that swapped and then failed to record it is a surprise saved up for the next boot.
    let slots = match slot {
        Some(slot) => vec![slot],
        None => Slot::ALL.to_vec(),
    };
    let recorded = match params::edit::set_slots(&state.config_path, &slots, path.as_deref()) {
        Ok(recorded) => recorded,
        Err(e) => return proto::IntentResult::refused(e),
    };

    // Last, because it is the only check that needs the file to have been resolved and found
    // valid: "already running this" is a claim about a policy that exists.
    if let Some(reason) = already_loaded(state, slot, path.as_deref()) {
        tracing::info!(reason, recorded, "policy load: nothing to do");
        // A robot already running it whose file said otherwise is not a robot with nothing to
        // do — the file has just stopped disagreeing, and the caller is the only one who can
        // see that this is why their next reboot will behave differently.
        return proto::IntentResult::already(match recorded {
            true => format!("{reason}; {} now says so too", state.config_path.display()),
            false => reason,
        });
    }

    intents.request_policy_change(match slot {
        Some(slot) => intents::PolicyChange::Slot { slot, path },
        None => intents::PolicyChange::ResetAll,
    });
    proto::IntentResult::accepted()
}

/// Turn a skill name into a request the loop will see, or `false` if this robot has no such
/// skill.
///
/// The two that are not in the configurable list keep their names: `ground_pick` writes a
/// scripted phase rather than a constant, and `sit_toggle` is latched and is driven internally
/// by the shutdown sit and the seated-boot rise as well as by a button. Everything else is an
/// index into what config says this robot can do.
///
/// One load of the published names for the whole decision: they are the *current* mode's, and
/// reading them twice could straddle a mode switch.
/// Every name `robot.do` answers to on this robot, in the order [`queue_skill`] tries them.
///
/// **`policies.skills` is not that list**, and the difference is a real trap: `ground_pick` and
/// `sit_toggle` are driven by their own arm of the cascade rather than being config entries, so
/// they are absent from it while being perfectly good things to ask for. A caller validating a
/// skill name against `skills` alone rejects two of the five the pad ships bound to — which is
/// exactly what `pad.bindings` did until a test caught it.
///
/// Both are conditional on the policy behind them being loaded, because a robot whose `sitstand`
/// slot is switched off genuinely cannot sit.
fn do_names(policies: &PolicyNames) -> Vec<String> {
    let mut names: Vec<String> = Vec::new();
    if policies.ground_pick.is_some() {
        names.push("ground_pick".to_owned());
    }
    if policies.sitstand.is_some() {
        names.push("sit_toggle".to_owned());
    }
    names.extend(policies.skills.iter().cloned());
    names
}

fn queue_skill(state: &RobotState, intents: &Intents, skill: &str) -> bool {
    let policies = state.policies.load();
    match skill {
        "ground_pick" if policies.ground_pick.is_some() => {
            intents.request_ground_pick();
            true
        }
        "sit_toggle" if policies.sitstand.is_some() => {
            intents.request_sit_toggle();
            true
        }
        name => match policies.skills.iter().position(|s| s == name) {
            Some(index) => {
                intents.request_skill(index);
                true
            }
            None => false,
        },
    }
}

fn bus_startup_refusal(state: &RobotState) -> Option<String> {
    if !state.feetech {
        return None;
    }
    if let Some(reason) = state.deployment_error.load_full() {
        return Some(format!("模型部署配置不可用，采集继续；动作未接受：{reason}"));
    }
    let status = state.bus_status.load_full()?;
    let phase = status.get("phase")?.as_str()?;
    if !startup_phase(Some(phase)) {
        return None;
    }
    Some(
        status
            .get("error")
            .and_then(serde_json::Value::as_str)
            .map_or_else(
                || "固件尚未完成总线初始化，请等待启动完成后重新按键".into(),
                |error| format!("固件总线尚未就绪：{error}；请在恢复后重新按键"),
            ),
    )
}

fn startup_phase(phase: Option<&str>) -> bool {
    matches!(
        phase,
        Some(
            "configuring_bus"
                | "waiting_for_bus"
                | "configuration_error"
        )
    )
}

fn dispatch(
    state: &RobotState,
    intents: &Intents,
    id: proto::Id,
    call: &proto::Call,
) -> proto::Response {
    if state.read_only.load(Ordering::Relaxed)
        && !matches!(
            call,
            proto::Call::RobotHealth
                | proto::Call::RobotSafeToRestart
                | proto::Call::RobotModelApi
                | proto::Call::RobotRemoteSessionActive
                | proto::Call::Hello(_)
        )
    {
        return proto::Response::err(
            Some(id),
            proto::Error::new(
                proto::code::INVALID_REQUEST,
                "robotd is read-only: motor commands are disabled; uncalibrated telemetry is available via robot.busStatus",
            ),
        );
    }
    match call {
        proto::Call::RobotMove(_)
        | proto::Call::RobotHead(_)
        | proto::Call::RobotPose(_)
        | proto::Call::RobotMouth(_) => {
            apply_intent(state, intents, call);
            proto::Response::ok(Some(id), &proto::IntentResult::accepted())
        }

        // Gaze as a point: the IK runs here, against the same MJCF the policies train on,
        // and the answer is the joints the head was sent to — so a client can hold the gaze
        // by resending them as `robot.head`, or notice `clamped` and move the robot instead.
        // Never refused: an aim is an intent like `robot.head`, and the closest-possible
        // gaze at a clamped target is still the most useful thing the head can do.
        proto::Call::RobotLook(p) => {
            static HEAD_FK: std::sync::LazyLock<kinematics::head::HeadFk> =
                std::sync::LazyLock::new(kinematics::head::HeadFk::alpha);
            let gaze = HEAD_FK.look_at([p.x, p.y, p.z], p.neck_pitch);
            intents.set_head(gaze.joints);
            let [neck_pitch, head_pitch, head_yaw, head_roll] = gaze.joints;
            proto::Response::ok(
                Some(id),
                &proto::LookResult {
                    head: proto::HeadParams {
                        neck_pitch,
                        head_pitch,
                        head_yaw,
                        head_roll,
                    },
                    clamped: gaze.clamped,
                },
            )
        }

        // A skill request is queued for the loop's next tick. Refused here only for what
        // this side can already know — the skill was never configured, or the entry
        // feedback is unavailable; the loop still arbitrates against whatever move is mid-flight, exactly as
        // the prototype's buttons did.
        proto::Call::RobotDo(p) => {
            // Not refused for being down. A skill on a fallen robot is the human's call, and
            // refusing it is how a robot ends up unable to do the thing that would have
            // righted it.
            // Refused before the name is even looked at, because "accepted" followed by
            // nothing is the worst answer available: the loop drops a skill request whenever
            // the policy is not driving, and it says so only in the journal. That silence cost
            // an evening once already.
            let result = if let Some(reason) = bus_startup_refusal(state) {
                proto::IntentResult::refused(reason)
            } else if state.controller_plane.status().custom_active {
                // Refused here rather than queued: the loop drops a skill request whenever
                // the built-in policy is not driving, and only says so in the journal.
                proto::IntentResult::refused(
                    "a custom controller owns the robot; leave custom mode before starting a skill",
                )
            } else if state.feetech && p.skill == "stand_test" {
                if let Some(index) = state
                    .policies
                    .load()
                    .skills
                    .iter()
                    .position(|s| s == "stand_test")
                {
                    let reason = state.home_start.load_full().map_or_else(
                        || Some("LB 起身正在等待新鲜关节反馈和就绪 IMU".into()),
                        |report| {
                            report.recovery_refusal(
                                Instant::now(),
                                state.homed.load(Ordering::Relaxed),
                                state.fallen.load(Ordering::Relaxed),
                            )
                        },
                    );
                    if let Some(reason) = reason {
                        proto::IntentResult::refused(reason)
                    } else {
                        intents.request_home_skill(index);
                        proto::IntentResult::accepted()
                    }
                } else {
                    proto::IntentResult::refused("LB 起身模型未加载")
                }
            } else if state.home_recovery.load(Ordering::Relaxed) && p.skill != "stand_test" {
                proto::IntentResult::refused("手动起身正在运行；Start 可取消回 HOME")
            } else if !intents.enabled() {
                // Only the pad can start the policy: `robotctl robot` has `init` and `relax`
                // and no `enable`, so naming a command here would be naming one that does not
                // exist.
                proto::IntentResult::refused("the policy is not driving — press Start on the pad")
            } else if !state.homed.load(Ordering::Relaxed) {
                proto::IntentResult::refused(
                    "the robot is still going to its home pose; try again in a moment",
                )
            } else if queue_skill(state, intents, &p.skill) {
                proto::IntentResult::accepted()
            } else {
                let known = do_names(&state.policies.load());
                proto::IntentResult::refused(if known.is_empty() {
                    "this robot has no skills configured".to_owned()
                } else {
                    format!(
                        "no skill named {:?}; this robot has {}",
                        p.skill,
                        known.join(", ")
                    )
                })
            };
            proto::Response::ok(Some(id), &result)
        }

        // Picking the theremin up, or putting it down. Refused here for what this side can
        // already know — no voice, no depth frames, the feature switched off — and *not* for
        // circumstance: the loop puts the instrument down by itself when the robot starts
        // walking or goes over, which is a thing that happens after the answer.
        //
        // Note what the answer does not promise: arming. That takes about half a second of
        // depth frames, because the theremin's zero is whatever is in front of the duck at
        // that moment, and one frame is not a background. Whether it took, and the one
        // refusal a player will actually hit — a hand already in front of the beak — arrive
        // in `robot.state`'s theremin block.
        proto::Call::RobotTheremin(p) => {
            let result = if !state.has_voice {
                proto::ThereminResult {
                    accepted: false,
                    reason: Some("this robot has no voice to play a theremin in".to_owned()),
                }
            } else if p.active && !state.theremin_allowed {
                proto::ThereminResult {
                    accepted: false,
                    reason: Some(
                        "the theremin is off by default — turn `[theremin] enabled` on with \
                         `robotctl configure`, which offers the robotd restart it needs"
                            .to_owned(),
                    ),
                }
            } else if p.active && !state.theremin_ready.load(Ordering::Relaxed) {
                proto::ThereminResult {
                    accepted: false,
                    reason: Some(
                        "no depth frames — the ToF sensor is not delivering (is tofd running?)"
                            .to_owned(),
                    ),
                }
            } else {
                intents.request_theremin(p.active);
                proto::ThereminResult {
                    accepted: true,
                    reason: None,
                }
            };
            proto::Response::ok(Some(id), &result)
        }

        // A sound is queued for the loop's next tick. Never refused for *circumstance* —
        // unlike a skill it moves nothing, and a chirp out of a fallen robot is
        // diagnostics, not danger — but refused when this robot has no voice at all, the
        // same way `robot.do` refuses a skill that was never configured.
        //
        // That refusal is the whole value of `robotctl quack`: its job is to tell you which
        // duck you are talking to, and an accepted-then-silent quack inverts the answer —
        // you hear nothing, conclude you are on the wrong duck, and go looking.
        proto::Call::RobotSound(p) => {
            let result = if state.has_voice {
                intents.request_sound(*p);
                proto::IntentResult::accepted()
            } else {
                proto::IntentResult::refused(
                    "this robot has no voice: audio is disabled, or its bank is empty \
                     (run `sounds ensure-bank`)",
                )
            };
            proto::Response::ok(Some(id), &result)
        }

        // Sit, then power the machine off. Never refused for being inconvenient — a robot
        // that cannot sit (no sitstand policy, not driving) cuts torque and powers off
        // directly, which is still what was asked for.
        proto::Call::RobotShutdown => {
            intents.request_shutdown();
            proto::Response::ok(Some(id), &proto::IntentResult::accepted())
        }

        // Switch drive mode. Refused here for the two things this side knows: a mode nobody has
        // heard of, and a robot with no policy to switch between — the loop arbitrates the rest.
        //
        // "Already in that mode" is an acceptance rather than a refusal: the caller asked for a
        // state and that state is what they get, and a pad held a beat too long should not report
        // an error.
        proto::Call::RobotSetMode(p) => {
            let code = match p.mode.as_str() {
                "walk" => Some(0),
                "roller" | "roller_crouch" => Some(roller::CROUCH_CODE),
                "roller_spin" => Some(roller::SPIN_CODE),
                _ => None,
            };
            let active = state.mode.load(Ordering::Relaxed);
            let action_change = code.is_some_and(|c| c != 0 && mode_of(active) == Mode::Roller);
            let result = match code {
                None => proto::IntentResult::refused("mode must be walk, roller, roller_crouch or roller_spin"),
                Some(_) if state.policies.load().walk.is_none() => proto::IntentResult::refused(
                    "no policy on this robot, so there is nothing to switch between",
                ),
                Some(c) if c != 0 && !roller::available() => proto::IntentResult::refused(
                    "roller ONNX models are not installed; original walking policy unchanged",
                ),
                Some(_c) if action_change &&
                    (!state.homed.load(Ordering::Relaxed) ||
                     state.moving.load(Ordering::Relaxed) ||
                     state.sitting.load(Ordering::Relaxed)) => proto::IntentResult::refused(
                    "roller change requires stationary HOME with no active skill",
                ),
                Some(c) if c == active => proto::IntentResult::already("mode already selected"),
                Some(c) => {
                    intents.request_mode_switch(c);
                    proto::IntentResult::accepted()
                }
            };
            proto::Response::ok(Some(id), &result)
        }

        // What each slot is running, from where, and why it is not running what was asked. Served
        // from the snapshot the control loop publishes, so it answers during startup too rather
        // than racing the first load.
        // The geometry the mapping fields of `robot.state` are stated in. Constant for the
        // life of the process, read from the same asset the FK runs on.
        proto::Call::RobotModel => proto::Response::ok(Some(id), &mapping::model()),

        proto::Call::RobotPolicies => proto::Response::ok(
            Some(id),
            &proto::PoliciesResult {
                mode: mode_of(state.mode.load(Ordering::Relaxed))
                    .as_str()
                    .to_owned(),
                enabled: state.policy_enabled,
                slots: state.policy_slots.load().as_ref().clone(),
                skills: state.policies.load().skills.clone(),
                // The same flag `robot.do` refuses on, so a client can wait for it rather than
                // be told no and guess whether asking again would help.
                homed: Some(state.homed.load(Ordering::Relaxed)),
                sitting: Some(state.sitting.load(Ordering::Relaxed)),
                change_error: state
                    .policy_change_error
                    .load_full()
                    .map(|e| e.as_ref().clone()),
            },
        ),

        // What each pad button runs. `robotd` answers rather than `configd`, which owns the rest
        // of `pad.*`, because this is the daemon that knows which skills exist — see the routing
        // comment on `Call::PadBindings`.
        proto::Call::PadBindings => {
            proto::Response::ok(Some(id), &pad_bindings_report(&state.config_path, state))
        }

        proto::Call::PadBind(p) => proto::Response::ok(Some(id), &bind_pad_request(p, state)),

        proto::Call::RobotSkills => proto::Response::ok(Some(id), &skills_report(state)),

        proto::Call::RobotSetSkill(p) => {
            proto::Response::ok(Some(id), &set_skill_request(p, state, intents))
        }

        proto::Call::RobotRemoveSkill(p) => {
            proto::Response::ok(Some(id), &remove_skill_request(p, state, intents))
        }

        proto::Call::RobotLoadPolicy(p) => {
            proto::Response::ok(Some(id), &load_policy_request(p, state, intents))
        }

        // Re-read every slot, whatever the paths say.
        //
        // The one case `robot.loadPolicy` cannot serve, and not for want of trying: installing a
        // newer official set swaps `/opt/robot/policies/current` underneath the slots, so every
        // path still resolves to the same string and `already_loaded` correctly concludes there
        // is nothing to do. It is right about the paths and wrong about the bytes. This is how
        // whatever moved the symlink says so.
        //
        // No short-circuit for the same reason: "already loaded" is the answer this exists to
        // disbelieve.
        proto::Call::RobotReloadPolicies => {
            let result = if !state.policy_enabled {
                proto::IntentResult::refused(
                    "policies are disabled on this robot; set [policy] enabled = true first",
                )
            } else {
                intents.request_policy_change(intents::PolicyChange::Reload);
                proto::IntentResult::accepted()
            };
            proto::Response::ok(Some(id), &result)
        }

        proto::Call::RobotMode => proto::Response::ok(
            Some(id),
            &proto::ModeResult {
                mode: mode_of(state.mode.load(Ordering::Relaxed))
                    .as_str()
                    .to_owned(),
                roller_action: (mode_of(state.mode.load(Ordering::Relaxed)) == Mode::Roller)
                    .then(|| if state.mode.load(Ordering::Relaxed) == roller::SPIN_CODE {
                        "spin".to_owned()
                    } else { "crouch".to_owned() }),
            },
        ),

        // Handled by the caller, which owns the connection; answering here keeps the
        // request/response pairing in one place.
        // The acknowledgement carries the policy identity: it is constant for the life of the
        // process, so sending it once here costs nothing, where putting it on every frame
        // would allocate two strings per tick on the control thread.
        // Start or stop looking for other ducks. Refused for what this side can know: no voice to
        // sing with, and — the one that matters — a robot whose config has not opted in. A chorale
        // moves the mouth and the head, so an un-opted-in robot does not merely decline, it never
        // goes on the air at all.
        proto::Call::RobotChorale(p) => {
            let result = if !state.chorale_accepted {
                proto::ChoraleResult {
                    accepted: false,
                    reason: Some(
                        "this robot has not opted in to singing with others (`[chorale] accept` \
                         in robotd.toml)"
                            .to_owned(),
                    ),
                }
            } else if !state.has_voice {
                proto::ChoraleResult {
                    accepted: false,
                    reason: Some("this robot has no voice to sing with".to_owned()),
                }
            } else if let Some(id) = p.piece.filter(|id| !chorale::known_piece(*id)) {
                // Refused at the door with the catalogue, rather than accepted into the coin:
                // a pin that silently did not pin is exactly the confusion it exists to end.
                proto::ChoraleResult {
                    accepted: false,
                    reason: Some(format!(
                        "piece {id} is not on this robot — it has {}",
                        chorale::piece_catalogue()
                    )),
                }
            } else {
                intents.request_chorale(p.active, p.piece);
                proto::ChoraleResult {
                    accepted: true,
                    reason: None,
                }
            };
            proto::Response::ok(Some(id), &result)
        }

        // `btd` subscribing to what to advertise. The stream itself is set up by the caller; this
        // only acknowledges, and is deliberately not refused for a robot that has not opted in —
        // `btd` may subscribe at boot and the answer can change without it reconnecting.
        proto::Call::ChoraleSubscribe => proto::Response::ok(
            Some(id),
            &proto::ChoraleResult {
                accepted: true,
                reason: None,
            },
        ),

        proto::Call::RobotSubscribe(_) => {
            let policies = state.policies.load();
            proto::Response::ok(
                Some(id),
                &proto::SubscribeResult {
                    accepted: true,
                    walk: policies.walk.clone(),
                    stand: policies.stand.clone(),
                    sitstand: policies.sitstand.clone(),
                    ground_pick: policies.ground_pick.clone(),
                    skills: policies.skills.clone(),
                    unavailable: state.policy_error.load_full().map_or_else(
                        || {
                            policies.walk.is_none().then(|| {
                                "no policy configured; holding the startup pose".to_owned()
                            })
                        },
                        |e| Some(format!("policy would not load: {e}")),
                    ),
                },
            )
        }

        proto::Call::RobotStop => {
            intents.stop();
            proto::Response::ok(Some(id), &proto::IntentResult::accepted())
        }

        // Refuse starting a stopped R17 policy outside measured HOME.
        // An already running policy retains official fall/recovery transitions.
        proto::Call::RobotEnable(p) => {
            // `toggle` flips the robot's own state — the pad's Start. Evaluated here, not
            // in the client, because a client-side belief drifts (relax, shutdown, either
            // side restarting) and a stale one turns Start into a no-op every other press.
            let was_enabled = intents.enabled();
            let on = if p.toggle {
                !(was_enabled || intents.home_skill_pending())
            } else {
                p.on
            };
            let starting = on && !was_enabled;
            // A custom controller owns the motors. Accepting this would do nothing now and
            // arm the built-in policy (or the R17 recovery skill) to start driving the
            // moment control is handed back, which is not what the operator asked for.
            if on && state.controller_plane.status().custom_active {
                let reason = "cannot enable the policy while a custom controller owns the robot; leave custom mode first";
                state.enable_refusal.store(Some(Arc::new(reason.to_owned())));
                return proto::Response::ok(Some(id), &proto::IntentResult::refused(reason));
            }
            if on && let Some(reason) = bus_startup_refusal(state) {
                state.enable_refusal.store(Some(Arc::new(reason.clone())));
                return proto::Response::ok(Some(id), &proto::IntentResult::refused(reason));
            }
            if starting && state.feetech {
                let reason = state.home_start.load_full().map_or_else(
                    || Some("不能进入保持：尚未确认实际 HOME 和直立姿态，请先回 HOME".into()),
                    |report| report.refusal(Instant::now()),
                );
                if let Some(reason) = reason {
                    if p.toggle {
                        // Start is also the way back to HOME. The entry guard may
                        // refuse inference, but must not strand the recovery button.
                        intents.request_init();
                        state.enable_refusal.store(None);
                        return proto::Response::ok(
                            Some(id),
                            &proto::IntentResult {
                                accepted: true,
                                reason: Some(
                                    "正在回 HOME，策略保持关闭；到位后再次按 Start 进入保持".into(),
                                ),
                            },
                        );
                    }
                    state.enable_refusal.store(Some(Arc::new(reason.clone())));
                    tracing::warn!(%reason, "R17 policy start refused at IPC");
                    return proto::Response::ok(
                        Some(id),
                        &proto::IntentResult {
                            accepted: false,
                            reason: Some(reason),
                        },
                    );
                }
            }
            if starting
                && state.feetech
                && (!state.imu_ready.load(Ordering::Relaxed)
                    || state.consecutive_errors.load(Ordering::Relaxed) != 0)
            {
                return proto::Response::ok(
                    Some(id),
                    &proto::IntentResult {
                        accepted: false,
                        reason: Some("Feetech enable needs live sensors and a verified IMU".into()),
                    },
                );
            }
            if starting
                && state.feetech
                && (state.policy_error.load().is_some() || state.policies.load().walk.is_none())
            {
                return proto::Response::ok(
                    Some(id),
                    &proto::IntentResult {
                        accepted: false,
                        reason: Some(
                            "walking policy is unavailable; use init for position-only standing"
                                .into(),
                        ),
                    },
                );
            }
            if starting {
                state.enable_refusal.store(None);
            }
            let result = {
                intents.set_enabled(on);
                if state.feetech && p.toggle && !on && bus_startup_refusal(state).is_none() {
                    // A paused policy may already have stopped driving, so its
                    // falling-edge hold is not enough to execute Start-off HOME.
                    intents.request_init();
                    state.enable_refusal.store(None);
                } else if !on
                    && was_enabled
                    && bus_startup_refusal(state).is_none()
                    && (state.feetech || state.controller_plane.status().custom_active)
                {
                    // The web/CLI explicit stop is direct HOME, including after
                    // inference has already paused. An idle disable must not arm it.
                    //
                    // The non-Feetech backends have no direct-HOME path of their own, so a
                    // custom controller that held the robot used to be frozen in its own
                    // posture while this same reply promised the home pose.
                    intents.request_home_hold();
                    state.enable_refusal.store(None);
                }
                // Ordinary explicit disable keeps the direct HOME path.
                // R17 Start-off additionally requests init above, including while paused.
                // From limp, enable-triggered bring-up still ramps torque on as ever.
                proto::IntentResult {
                    accepted: true,
                    reason: Some(
                        if on {
                            "enabled — driving"
                        } else {
                            "disabled — returning to the home pose"
                        }
                        .to_owned(),
                    ),
                }
            };
            proto::Response::ok(Some(id), &result)
        }

        // Power to the joints, which is the pair `robot.enable` is not: enabling asks the *policy*
        // to drive and brings a limp robot up on the way, while these two are the decision itself.
        //
        // Both only *ask*. The control loop owns the only `RobotIo` handle, so nothing here touches
        // the bus — which is also why `robotd init` needs the daemon stopped and these do not.
        proto::Call::RobotInit => {
            // Never refused for gravity: init works whatever the robot is lying on, which
            // is the prototype's behaviour and what a bench actually needs.
            let result = if let Some(reason) = bus_startup_refusal(state) {
                proto::IntentResult::refused(reason)
            } else {
                intents.request_init();
                proto::IntentResult::accepted()
            };
            proto::Response::ok(Some(id), &result)
        }

        // Never refused. Going limp is always safe *for the robot* — it is the people around it who
        // need to know, which is why `robotctl` asks for `--yes` and BLE cannot reach this at all.
        proto::Call::RobotRelax => {
            intents.request_relax();
            proto::Response::ok(Some(id), &proto::IntentResult::accepted())
        }

        // Never refused: a robot with a tripped servo is exactly the one that needs it.
        proto::Call::RobotRebootMotors(p) => {
            intents.request_reboot_motors(p.ids.clone());
            proto::Response::ok(Some(id), &proto::IntentResult::accepted())
        }

        proto::Call::RobotHealth => proto::Response::ok(Some(id), &state.health()),
        proto::Call::RobotSafeToRestart => proto::Response::ok(Some(id), &state.safe_to_restart()),
        proto::Call::RobotModelApi => proto::Response::ok(
            Some(id),
            &proto::ModelApiResult {
                model_api: MODEL_API,
            },
        ),
        // No media stack, so no session can be live. `mediad` owns the real answer
        // (architecture.md §5.2); reporting `false` here is honest for now, and the updater
        // treats unknown as false anyway.
        proto::Call::RobotRemoteSessionActive => {
            proto::Response::ok(Some(id), &proto::SessionActiveResult { active: false })
        }
        proto::Call::Hello(_) => proto::Response::ok(
            Some(id),
            &proto::HelloResult {
                api_version: proto::API_VERSION,
                daemon_version: proto::semver::Version::parse(env!("CARGO_PKG_VERSION")).ok(),
                revision: proto::build_info!().revision.map(str::to_owned),
            },
        ),
        // `update.*` is `updaterd`'s namespace. A client reaching here aimed at the wrong
        // socket, so say that rather than report a generic failure.
        other => proto::Response::err(
            Some(id),
            proto::Error::new(
                proto::code::METHOD_NOT_FOUND,
                format!("{} is not served by robotd", other.method()),
            ),
        ),
    }
}

/// The motion cache is already a JSON Value. Serializing its borrowed envelope
/// avoids Response::ok's second Value tree; typed reports keep their original path.
#[derive(serde::Serialize)]
struct BorrowedBusStatus<'a> {
    jsonrpc: &'static str,
    id: &'a proto::Id,
    result: std::borrow::Cow<'a, serde_json::Value>,
}

fn aged_bus_report<'a>(
    state: &RobotState,
    report: &'a serde_json::Value,
) -> std::borrow::Cow<'a, serde_json::Value> {
    if !report["native"]["servo_observations"].is_object()
        && !report["native"]["imu_observation"].is_object()
    {
        return std::borrow::Cow::Borrowed(report);
    }
    let raw = state.raw.latest.load_full();
    let startup = state.startup_servo_observations.load_full();
    let startup_imu = state.startup_imu_observation.load_full();
    let imu = raw
        .as_ref()
        .and_then(|raw| raw.bus.as_ref())
        .and_then(|bus| bus.native.dynamic.imu_observation.as_ref())
        .or(startup_imu.as_deref());
    let observation = raw.as_ref()
        .and_then(|raw| raw.bus.as_ref())
        .map(|bus| &bus.native.dynamic.servo_observations)
        .or(startup.as_deref());
    if observation.is_some() || imu.is_some() {
        let mut value = report.clone();
        if let Some(observation) = observation {
            value["native"]["servo_observations"] =
                serde_json::to_value(observation).expect("servo observations");
        }
        if let Some(imu) = imu.filter(|_| report["native"]["imu_observation"].is_object()) {
            value["native"]["imu_observation"] =
                serde_json::to_value(imu).expect("IMU observation");
        }
        std::borrow::Cow::Owned(value)
    } else {
        std::borrow::Cow::Borrowed(report)
    }
}

async fn write_line<T: serde::Serialize>(
    out: &mut tokio::net::unix::OwnedWriteHalf,
    message: &T,
) -> std::io::Result<()> {
    let mut line = serde_json::to_vec(message)
        .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e))?;
    line.push(b'\n');
    out.write_all(&line).await?;
    out.flush().await
}

/// Resolve on SIGTERM (systemd stop) or SIGINT (Ctrl-C).
async fn shutdown() -> &'static str {
    use tokio::signal::unix::{SignalKind, signal};
    let mut term = match signal(SignalKind::terminate()) {
        Ok(s) => s,
        Err(e) => {
            tracing::warn!(error = %e, "cannot listen for SIGTERM");
            return std::future::pending().await;
        }
    };
    let mut int = match signal(SignalKind::interrupt()) {
        Ok(s) => s,
        Err(_) => return std::future::pending().await,
    };
    tokio::select! {
        _ = term.recv() => "SIGTERM",
        _ = int.recv() => "SIGINT",
    }
}

/// What `robot.state` carries for a mapper, and what `robot.model` answers: sensor poses from
/// the head FK, and the static geometry they are stated in. One place, the `kinematics` crate,
/// so a laptop or a server that pairs a picture with a pose asks rather than transcribes.
mod mapping {
    use std::sync::LazyLock;

    use duck_ipc_proto as proto;

    static FK: LazyLock<kinematics::head::HeadFk> = LazyLock::new(kinematics::head::HeadFk::alpha);
    static TOF: LazyLock<kinematics::tof::Reprojector> =
        LazyLock::new(kinematics::tof::Reprojector::alpha);

    /// The head joints, in [`kinematics::head::HeadFk`]'s order, out of a full joint vector.
    const HEAD: [&str; 4] = ["neck_pitch", "head_pitch", "head_yaw", "head_roll"];

    pub fn head_joints_of(positions: &[f64]) -> [f64; 4] {
        let mut out = [0.0; 4];
        for (slot, name) in out.iter_mut().zip(HEAD) {
            if let Some(i) = proto::JOINT_NAMES.iter().position(|n| *n == name) {
                *slot = positions.get(i).copied().unwrap_or(0.0);
            }
        }
        out
    }

    fn pose(p: kinematics::Pose) -> proto::PoseState {
        proto::PoseState {
            pos: p.pos,
            quat: p.quat.wxyz(),
        }
    }

    /// Every body's pose in the trunk frame, in [`Model::body_names`] order, from the full measured
    /// joint vector — the whole skeleton for a viewer. The model's joint order is the MJCF's, not
    /// the wire's, so the angles are gathered by name from [`proto::JOINT_NAMES`]-ordered positions.
    pub fn skeleton_at(positions: &[f64]) -> Vec<proto::PoseState> {
        let model = kinematics::Model::alpha();
        let angles: Vec<f64> = model
            .joint_names()
            .map(|n| {
                proto::JOINT_NAMES
                    .iter()
                    .position(|w| *w == n)
                    .and_then(|i| positions.get(i).copied())
                    .unwrap_or(0.0)
            })
            .collect();
        model.body_poses(&angles).into_iter().map(pose).collect()
    }

    fn skeleton_links() -> Vec<proto::SkeletonLink> {
        let model = kinematics::Model::alpha();
        let parents = model.body_parents();
        model
            .body_names()
            .enumerate()
            .map(|(i, name)| proto::SkeletonLink {
                name: name.to_owned(),
                parent: parents[i],
            })
            .collect()
    }

    pub fn frames_at(head: [f64; 4]) -> proto::FramesState {
        proto::FramesState {
            camera: pose(FK.camera_in_trunk_cv2(head)),
            tof: pose(FK.tof_in_trunk(head)),
            head_imu: FK.head_imu_in_trunk(head).map(pose),
        }
    }

    pub fn model() -> proto::ModelResult {
        let model = kinematics::Model::alpha();
        proto::ModelResult {
            asset: "alpha".to_owned(),
            trunk_height_m: model.trunk_height_m(),
            joint_names: proto::JOINT_NAMES.iter().map(|s| (*s).to_owned()).collect(),
            head_joints: HEAD.iter().map(|s| (*s).to_owned()).collect(),
            tof_beams: TOF.beams().to_vec(),
            tof_fov_deg: kinematics::tof::FOV_DEG,
            frames_at_zero: frames_at([0.0; 4]),
            skeleton: skeleton_links(),
        }
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        #[test]
        fn head_joints_come_out_of_the_wire_order() {
            let mut joints = [0.0; 15];
            joints[5] = 0.1;
            joints[6] = 0.2;
            joints[7] = 0.3;
            joints[8] = 0.4;
            assert_eq!(head_joints_of(&joints), [0.1, 0.2, 0.3, 0.4]);
        }

        #[test]
        fn the_model_says_what_the_frames_are_stated_in() {
            let m = model();
            assert_eq!(m.tof_beams.len(), 64);
            assert_eq!(m.joint_names.len(), 15);
            assert!(m.trunk_height_m > 0.05 && m.trunk_height_m < 0.3);
            // Camera and ToF are parallel, a couple of centimetres apart.
            let f = m.frames_at_zero;
            let d: f64 = (0..3)
                .map(|i| (f.camera.pos[i] - f.tof.pos[i]).powi(2))
                .sum::<f64>()
                .sqrt();
            assert!(d > 0.01 && d < 0.05, "camera-tof distance {d}");
        }

        #[test]
        fn the_skeleton_topology_and_poses_line_up() {
            let links = model().skeleton;
            assert!(!links.is_empty(), "a skeleton is served");
            assert_eq!(links[0].parent, None, "the root has no parent");
            assert!(
                links[1..].iter().all(|l| l.parent.is_some()),
                "every other link has a parent"
            );
            // A pose per link, in the same order, and every parent precedes its child.
            let poses = skeleton_at(&[0.0; 15]);
            assert_eq!(poses.len(), links.len(), "one pose per link");
            assert!(
                links
                    .iter()
                    .enumerate()
                    .all(|(i, l)| l.parent.is_none_or(|p| p < i))
            );
        }

        #[test]
        fn the_skeleton_moves_with_a_leg_joint() {
            let mut bent = [0.0; 15];
            let knee = proto::JOINT_NAMES
                .iter()
                .position(|n| n.contains("knee"))
                .expect("a knee joint");
            bent[knee] = 0.8;
            // Bending a knee moves some body, but never the root (trunk_base sits at identity).
            let rest = skeleton_at(&[0.0; 15]);
            let moved = skeleton_at(&bent);
            assert_eq!(rest[0].pos, moved[0].pos, "the root does not move");
            assert!(
                rest.iter().zip(&moved).any(|(a, b)| a.pos != b.pos),
                "a leg body moved"
            );
        }

        #[test]
        fn frames_move_with_the_head() {
            let a = frames_at([0.0; 4]).camera.pos;
            let b = frames_at([0.0, 0.0, 1.0, 0.0]).camera.pos;
            assert!(a != b);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The fusion view's other orientation is named by what it is: the fused attitude when the
    /// robot publishes the chip's, the chip's when it publishes the fused one.
    #[test]
    fn the_imu_fusion_view_names_the_other_orientation() {
        use duck_control::feetech_snapshot::ImuFusionTick;
        use duck_control::gyro_fusion::{FusionMode, Verdict};
        let tick = |mode| ImuFusionTick {
            mode,
            verdict: Verdict::Slew,
            theta_deg: 6.5,
            other_quat: [0.5; 4],
        };
        let chip = imu_fusion_state(tick(FusionMode::Chip));
        assert_eq!(
            (chip.fused, chip.chip, chip.verdict, chip.theta_deg),
            (Some([0.5; 4]), None, proto::ImuFusionVerdict::Slew, 6.5)
        );
        let gyro = imu_fusion_state(tick(FusionMode::Gyro));
        assert_eq!((gyro.fused, gyro.chip), (None, Some([0.5; 4])));
    }

    // Drive the real quaternion decoder through startup, rather than making the
    // readiness flag become true after an arbitrary number of fake reads.
    struct StartupWarmIo {
        inner: FakeIo,
        decoder: duck_control::imu::SflpDecoder,
        reads: Arc<std::sync::atomic::AtomicUsize>,
        valid_quaternion: bool,
        incomplete_reads: usize,
    }

    impl RobotIo for StartupWarmIo {
        fn read(&mut self) -> duck_control::io::Result<duck_control::Sensors> {
            self.reads.fetch_add(1, Ordering::Relaxed);
            let mut sensors = self.inner.read()?;
            let mut raw = [0; duck_control::imu::IMU_BLOCK_LEN];
            if self.valid_quaternion {
                raw[6..8].copy_from_slice(&0x3800u16.to_le_bytes()); // x = 0.5
            }
            sensors.imu = self.decoder.decode(&raw);
            Ok(sensors)
        }
        fn feetech_control_status(&self) -> Option<duck_control::feetech::FeetechControlStatus> {
            Some(duck_control::feetech::FeetechControlStatus {
                restore_pending: false,
                all_joints_fresh: self.inner.reads > self.incomplete_reads,
                joints_held: self.inner.reads <= self.incomplete_reads,
                imu_ready: self.decoder.ready(),
                imu_mount_verified: true,
                torque_state_confirmed: Some(false),
            })
        }
        fn write(&mut self, _: &duck_control::JointTargets) -> duck_control::io::Result<()> {
            panic!("startup must not send targets")
        }
        fn set_gain(&mut self, _: u16) -> duck_control::io::Result<()> {
            panic!("startup must not send gains")
        }
        fn set_torque(&mut self, _: bool) -> duck_control::io::Result<()> {
            panic!("startup must not write torque")
        }
        fn reboot(&mut self, _: u8) -> duck_control::io::Result<()> {
            panic!("startup must not reboot hardware")
        }
        fn slow_sensors(&mut self) -> duck_control::io::Result<duck_control::SlowSensors> {
            panic!("startup must not add diagnostic reads")
        }
    }

    fn startup_warm_io(failures: u32, incomplete_reads: usize, valid_quaternion: bool)
        -> (Safety<StartupWarmIo>, Arc<std::sync::atomic::AtomicUsize>)
    {
        let reads = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let io = StartupWarmIo {
            inner: FakeIo::at(DEFAULT_POSITION).failing_reads(failures),
            decoder: duck_control::imu::SflpDecoder::default(),
            reads: Arc::clone(&reads), valid_quaternion, incomplete_reads,
        };
        (Safety::new(io, SafetyConfig::default()), reads)
    }

    #[tokio::test(start_paused = true)]
    async fn startup_imu_confirmation_uses_control_period_without_writes() {
        let (mut safety, reads) = startup_warm_io(0, 0, true);
        let state = state();
        let period = Duration::from_millis(20);
        let began = tokio::time::Instant::now();
        assert_eq!(adopt_startup_pose(&mut safety, &state, period).await, Some(DEFAULT_POSITION));
        assert_eq!(reads.load(Ordering::Relaxed), 25);
        assert_eq!(began.elapsed(), period * 24);
    }

    #[tokio::test(start_paused = true)]
    async fn startup_read_failures_keep_one_second_backoff_before_imu_confirmation() {
        let (mut safety, reads) = startup_warm_io(2, 0, true);
        let state = state();
        let period = Duration::from_millis(20);
        let began = tokio::time::Instant::now();
        assert!(adopt_startup_pose(&mut safety, &state, period).await.is_some());
        assert_eq!(reads.load(Ordering::Relaxed), 27);
        assert_eq!(began.elapsed(), Duration::from_secs(2) + period * 24);
        assert_eq!(state.startup_bus_failures.load(Ordering::Relaxed), 0);
    }

    #[tokio::test(start_paused = true)]
    async fn startup_incomplete_joint_feedback_never_uses_fast_confirmation() {
        let (mut safety, reads) = startup_warm_io(0, 26, true);
        let state = state();
        let began = tokio::time::Instant::now();
        assert!(adopt_startup_pose(&mut safety, &state, Duration::from_millis(20)).await.is_some());
        assert_eq!(reads.load(Ordering::Relaxed), 27);
        assert_eq!(began.elapsed(), Duration::from_secs(26));
    }

    #[tokio::test(start_paused = true)]
    async fn startup_invalid_imu_does_not_wait_forever_at_fifty_hz() {
        let (mut safety, reads) = startup_warm_io(0, 0, false);
        let state = state();
        let result = tokio::time::timeout(Duration::from_secs(2),
            adopt_startup_pose(&mut safety, &state, Duration::from_millis(20))).await;
        assert!(result.is_err(), "zero quaternion must never satisfy startup");
        assert_eq!(reads.load(Ordering::Relaxed), 26, "only one bounded warmup burst");
        assert_eq!(state.startup.borrow()["steps"]["2"]["status"], "waiting");
        assert_eq!(state.bus_status.load().as_ref().unwrap()["phase"], "waiting_for_bus");
    }

    #[test]
    fn startup_notifications_only_publish_changes_and_keep_late_snapshot() {
        let state = state();
        let mut receiver = state.startup.subscribe();
        receiver.borrow_and_update();
        state.startup_step(2, "waiting", "IMU not ready");
        assert!(receiver.has_changed().unwrap());
        receiver.borrow_and_update();
        state.startup_step(2, "waiting", "IMU not ready");
        assert!(!receiver.has_changed().unwrap());
        state.startup_step(2, "success", "first valid sample");
        state.startup_step(3, "failed", "model unavailable");
        state.startup_step(4, "success", "first completed cycle");
        let late = state.startup.subscribe();
        let report = late.borrow();
        assert_eq!(report["steps"]["3"]["status"], "failed");
        assert_eq!(report["steps"]["4"]["status"], "success");
    }

    #[tokio::test]
    async fn control_completion_is_an_event_even_before_main_starts_waiting() {
        let state = state();
        drop(ControlThreadExit(Arc::clone(&state.control_exited)));
        state.control_exited.notified().await;
    }

    /// A `RobotState` over a real config file, for the two calls that write one.
    fn state_over(text: &str) -> (tempfile::TempDir, Arc<RobotState>) {
        let dir = tempfile::tempdir().expect("tempdir");
        let path = dir.path().join("robotd.toml");
        std::fs::write(&path, text).expect("write");
        let params = Params::load(&path, true).expect("valid config");
        let state = Arc::new(RobotState::new(&params, &path, false, false));
        (dir, state)
    }

    /// **A new skill needs a duration and an existing one does not**, so a client may send one
    /// field. Without the fallback, changing a skill's command would silently reset its length.
    #[test]
    fn setting_a_skill_keeps_what_the_call_left_out() {
        let dir = tempfile::tempdir().expect("tempdir");
        let onnx = dir.path().join("bow.onnx");
        std::fs::write(
            &onnx,
            include_bytes!("../../duck-control/tests/fixtures/feedforward.onnx"),
        )
        .expect("write");
        let (_cfg, state) = state_over("");
        let intents = Intents::default();

        // New, with no duration: refused, and it says why rather than guessing one.
        let bare = set_skill_request(
            &proto::SkillParams {
                name: "polite-bow".to_owned(),
                path: Some(onnx.display().to_string()),
                ..Default::default()
            },
            &state,
            &intents,
        );
        assert!(!bare.accepted);
        assert!(
            bare.reason.unwrap_or_default().contains("duration"),
            "the missing field is named"
        );

        let added = set_skill_request(
            &proto::SkillParams {
                name: "polite-bow".to_owned(),
                path: Some(onnx.display().to_string()),
                duration: Some(4.0),
                ..Default::default()
            },
            &state,
            &intents,
        );
        assert!(added.accepted, "{added:?}");

        // Now change only the command. The duration and the path must survive.
        let changed = set_skill_request(
            &proto::SkillParams {
                name: "polite-bow".to_owned(),
                command: Some([1.0, 0.0, 0.0]),
                ..Default::default()
            },
            &state,
            &intents,
        );
        assert!(changed.accepted, "{changed:?}");

        let written = params::Params::load(&state.config_path, false).expect("valid");
        let skill = written
            .policy
            .resolved_skills()
            .into_iter()
            .find(|s| s.name == "polite-bow")
            .expect("still there");
        assert_eq!(skill.duration, 4.0, "kept");
        assert_eq!(skill.command, [1.0, 0.0, 0.0], "changed");
        assert_eq!(skill.path.as_deref(), Some(onnx.as_path()), "kept");
    }

    /// **A path that is not there is refused now rather than reported degraded later.**
    /// The alternative is a robot that says it is unwell at every restart over a typo.
    #[test]
    fn a_skill_pointing_at_nothing_is_refused() {
        let (_cfg, state) = state_over("");
        let result = set_skill_request(
            &proto::SkillParams {
                name: "polite-bow".to_owned(),
                path: Some("/var/lib/robot/policies/nope.onnx".to_owned()),
                duration: Some(4.0),
                ..Default::default()
            },
            &state,
            &Intents::default(),
        );
        assert!(!result.accepted);
        assert!(result.reason.unwrap_or_default().contains("no such file"));
    }

    /// The two the daemon drives itself may not become table entries: an entry answering to
    /// either would shadow it with a network fed an all-zero command it never trained on.
    #[test]
    fn a_skill_cannot_take_a_name_the_daemon_drives() {
        let (_cfg, state) = state_over("");
        for name in ["ground_pick", "sit_toggle"] {
            let result = set_skill_request(
                &proto::SkillParams {
                    name: name.to_owned(),
                    duration: Some(4.0),
                    ..Default::default()
                },
                &state,
                &Intents::default(),
            );
            assert!(!result.accepted, "{name} was accepted");
        }
    }

    /// **`robot.skills` lists the built-ins separately**, because they are not table entries and
    /// a client that only read the table would conclude they do not exist.
    #[test]
    fn the_skills_report_names_the_daemon_driven_ones_apart() {
        let (_cfg, state) = state_over("");
        let report = skills_report(&state);

        assert!(
            report.skills.iter().any(|s| s.name == "roulade"),
            "the table has the configurable ones"
        );
        assert!(
            report.skills.iter().all(|s| !s.overridden),
            "nothing is overridden on a bare config"
        );
        assert!(
            !report.skills.iter().any(|s| s.name == "ground_pick"),
            "the scripted one is not a table entry"
        );
    }

    /// Removing something that was never configured is not a failure — asking twice must not
    /// look like one — and a skill the release ships comes back rather than vanishing.
    #[test]
    fn removing_a_skill_that_is_not_configured_says_so() {
        let (_cfg, state) = state_over("");
        let result = remove_skill_request(
            &proto::SkillNameParams {
                name: "polite-bow".to_owned(),
            },
            &state,
            &Intents::default(),
        );
        assert!(result.accepted, "not an error");
        assert!(result.reason.unwrap_or_default().contains("no configured"));
    }

    /// **A binding naming a skill this robot does not have is reported, not silently kept.**
    ///
    /// Pressing the button is otherwise the only way to find out, and a button that does nothing
    /// reads as a broken robot rather than a stale config. The skill somebody removed is the
    /// realistic way to arrive here, not a typo.
    #[test]
    fn a_binding_for_a_missing_skill_is_named() {
        let (_dir, state) = state_over("[pad]\nx = \"polite-bow\"\n");
        let report = pad_bindings_report(&state.config_path, &state);

        let x = report
            .bindings
            .iter()
            .find(|b| b.button == "x")
            .expect("x is bindable");
        assert_eq!(x.skill, "polite-bow");
        assert!(x.overridden, "it is not the default");
        assert!(
            x.error
                .as_deref()
                .unwrap_or_default()
                .contains("polite-bow"),
            "the name is in the reason: {:?}",
            x.error
        );

        // A button nobody touched is neither overridden nor in error.
        let a = report
            .bindings
            .iter()
            .find(|b| b.button == "a")
            .expect("a is bindable");
        assert!(!a.overridden);
        assert_eq!(a.error, None);
    }

    /// **`policies.skills` is not the list of names `robot.do` answers to**, and validating
    /// against it rejects two of the five the pad ships bound to. This is the test that caught
    /// it: `ground_pick` and `sit_toggle` have their own arm of the cascade rather than being
    /// config entries, so they are absent from `skills` while being perfectly good asks.
    #[test]
    fn the_daemon_driven_skills_count_as_skills() {
        let names = do_names(&PolicyNames {
            ground_pick: Some("alpha_ground_pick.onnx".to_owned()),
            sitstand: Some("alpha_sitstand.onnx".to_owned()),
            skills: vec!["roulade".to_owned()],
            ..Default::default()
        });
        assert_eq!(names, ["ground_pick", "sit_toggle", "roulade"]);

        // And a slot switched off takes its name away, because that robot really cannot sit.
        let without = do_names(&PolicyNames {
            ground_pick: None,
            sitstand: None,
            skills: vec!["roulade".to_owned()],
            ..Default::default()
        });
        assert_eq!(without, ["roulade"]);
    }

    /// **An unknown skill is refused with the list, before anything is written.**
    ///
    /// The whole reason this call is served by `robotd` rather than beside the rest of `pad.*` in
    /// `configd`: a refusal naming the real skills is worth much more than a dead button.
    #[test]
    fn binding_an_unknown_skill_is_refused_naming_the_real_ones() {
        let (_dir, state) = state_over("");
        let before = std::fs::read_to_string(state.config_path.clone()).expect("read");

        let result = bind_pad_request(
            &proto::PadBindParams {
                button: "x".to_owned(),
                skill: Some("nonsense".to_owned()),
            },
            &state,
        );

        assert!(!result.accepted, "{result:?}");
        let reason = result.reason.unwrap_or_default();
        assert!(reason.contains("nonsense"), "{reason}");
        assert!(
            reason.contains("roulade"),
            "names what it does have: {reason}"
        );
        assert_eq!(
            std::fs::read_to_string(&state.config_path).expect("read"),
            before,
            "nothing was written"
        );
    }

    /// A button this build does not have is refused with the five it does, the same shape a bad
    /// policy slot is.
    #[test]
    fn binding_an_unknown_button_names_the_real_ones() {
        let (_dir, state) = state_over("");
        let result = bind_pad_request(
            &proto::PadBindParams {
                button: "triangle".to_owned(),
                skill: Some("roulade".to_owned()),
            },
            &state,
        );
        assert!(!result.accepted);
        let reason = result.reason.unwrap_or_default();
        assert!(
            reason.contains("triangle") && reason.contains("dpad_down"),
            "{reason}"
        );
    }

    /// **An empty skill switches a button off; an absent one puts it back.** Two different
    /// wishes, and neither may be spelled the way the other is — the same three-state field
    /// `robot.loadPolicy` uses for a path.
    #[test]
    fn an_empty_skill_is_off_and_an_absent_one_is_the_default() {
        let (_dir, state) = state_over("");

        let off = bind_pad_request(
            &proto::PadBindParams {
                button: "x".to_owned(),
                skill: Some(String::new()),
            },
            &state,
        );
        assert!(off.accepted, "{off:?}");
        assert_eq!(
            params::edit::pad_bindings(&state.config_path).unwrap().x,
            "",
            "switched off"
        );

        let back = bind_pad_request(
            &proto::PadBindParams {
                button: "x".to_owned(),
                skill: None,
            },
            &state,
        );
        assert!(back.accepted, "{back:?}");
        assert_eq!(
            params::edit::pad_bindings(&state.config_path).unwrap().x,
            "roulade",
            "back to what the robot ships with"
        );
    }

    /// Asking for what is already there does no work and says so, like `policy reset` on an
    /// untouched slot. A write would be a file change with nothing behind it.
    #[test]
    fn binding_what_is_already_bound_writes_nothing() {
        let (_dir, state) = state_over("");
        let result = bind_pad_request(
            &proto::PadBindParams {
                button: "x".to_owned(),
                skill: Some("roulade".to_owned()),
            },
            &state,
        );
        assert!(result.accepted);
        assert!(
            result.reason.unwrap_or_default().contains("already"),
            "an acceptance that queued no work"
        );
    }

    /// The limp-fall pose ramp: starts where the robot landed, ends at the standing pose,
    /// and reports itself finished rather than pinning at the end — the state machine reads
    /// `None` as "hand back to the policy".
    #[test]
    fn the_limp_fall_pose_ramp_ends_at_the_standing_pose() {
        let landed = [0.7; NUM_JOINTS];
        let over = Duration::from_secs(1);
        let since = Instant::now();
        let posing = LimpFall::Posing {
            from: landed,
            since,
        };

        let start = posing.pose_target(since, over).expect("t = 0");
        assert_eq!(start, landed, "the ramp starts from where the robot landed");

        let half = posing
            .pose_target(since + over / 2, over)
            .expect("mid-ramp");
        for (i, value) in half.iter().enumerate() {
            let expected = landed[i] + (DEFAULT_POSITION[i] - landed[i]) * 0.5;
            assert!((value - expected).abs() < 1e-9);
        }

        assert!(
            posing.pose_target(since + over, over).is_none(),
            "a finished ramp is None, not the endpoint held forever"
        );
    }

    /// Only the posing phase has a ramp. Asking the limp phase for one must not hand back
    /// a target — that phase follows the joints down, it does not drive them anywhere.
    #[test]
    fn only_the_posing_phase_ramps() {
        let over = Duration::from_secs(1);
        let now = Instant::now();
        assert!(LimpFall::Idle.pose_target(now, over).is_none());
        assert!(
            LimpFall::Limp {
                since: now,
                landing: Landing::default(),
            }
            .pose_target(now, over)
            .is_none()
        );
    }

    /// The landing detector. The limp ends when the robot has been still for the full hold,
    /// not on the first quiet sample — a robot tumbling over passes through instants of
    /// near-zero rate on the way, and ending the limp on one of those is landing stiff
    /// after all.
    #[test]
    fn the_landing_needs_the_robot_to_stay_still() {
        let period = Duration::from_millis(20);
        let held = Duration::from_millis(60);
        let mut landing = Landing::default();

        // Still, but not for long enough yet.
        assert!(!landing.observe(Some(0.1), period, 1.0, held));
        assert!(!landing.observe(Some(0.1), period, 1.0, held));
        // One tumbling sample restarts the count from zero.
        assert!(!landing.observe(Some(4.0), period, 1.0, held));
        assert!(!landing.observe(Some(0.1), period, 1.0, held));
        assert!(!landing.observe(Some(0.1), period, 1.0, held));
        assert!(
            landing.observe(Some(0.1), period, 1.0, held),
            "three ticks still"
        );
    }

    /// A tick with no fresh sample is not evidence of stillness. A robot nobody can read is
    /// not a robot anybody has seen stop moving, and a bad bus must not end the limp.
    #[test]
    fn a_blind_tick_is_not_a_landing() {
        let period = Duration::from_millis(20);
        let held = Duration::from_millis(60);
        let mut landing = Landing::default();

        assert!(!landing.observe(Some(0.1), period, 1.0, held));
        assert!(!landing.observe(Some(0.1), period, 1.0, held));
        assert!(
            !landing.observe(None, period, 1.0, held),
            "blind, not still"
        );
        assert!(
            !landing.observe(Some(0.1), period, 1.0, held),
            "counting again"
        );
    }

    /// Limp-fall ships OFF (the default gait has no standing network to hand back to), and
    /// switched on it must refuse a fallen robot nothing.
    ///
    /// This is the contract that answers "I booted it face-down and pressed Start": enable
    /// and init are never refused for gravity, whatever the mode is set to.
    #[test]
    fn limp_fall_ships_off_and_refuses_nothing() {
        let mut params = Params::default();
        assert!(
            !params.safety.limp_fall,
            "off by default: velstand loads no standing policy"
        );
        params.safety.limp_fall = true;

        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());
        let id = || proto::Id::Number(1);
        s.fallen.store(true, Ordering::Relaxed);

        let enabled: proto::IntentResult = dispatch(
            &s,
            &intents,
            id(),
            &proto::Call::RobotEnable(proto::EnableParams {
                on: true,
                toggle: false,
            }),
        )
        .result_as()
        .unwrap();
        assert!(
            enabled.accepted,
            "Start on a robot lying on the floor is how someone asks it to stand up"
        );
        assert!(intents.enabled());

        let init: proto::IntentResult = dispatch(&s, &intents, id(), &proto::Call::RobotInit)
            .result_as()
            .unwrap();
        assert!(init.accepted, "nor may init refuse for gravity");
    }

    fn r17_guard_state() -> RobotState {
        let mut params = Params::default();
        params.bus.protocol = params::BusProtocol::Feetech;
        let state = RobotState::new(&params, Path::new("/test/robotd.toml"), false, false);
        state.imu_ready.store(true, Ordering::Relaxed);
        state.homed.store(true, Ordering::Relaxed);
        state.policies.store(Arc::new(PolicyNames {
            walk: Some("/test/walk/policy.onnx".into()),
            stand: None,
            ground_pick: None,
            sitstand: None,
            skills: Vec::new(),
        }));
        state
    }

    fn r17_enable(
        state: &RobotState,
        intents: &Intents,
        on: bool,
        toggle: bool,
    ) -> proto::IntentResult {
        dispatch(
            state,
            intents,
            proto::Id::Number(1),
            &proto::Call::RobotEnable(proto::EnableParams { on, toggle }),
        )
        .result_as()
        .unwrap()
    }

    fn r17_home_report(tilt: f64) -> home_start::Report {
        let mut sensors = duck_control::io::Sensors::default();
        sensors.imu.gravity = [tilt.to_radians().sin(), 0.0, -tilt.to_radians().cos()];
        let mut guard = home_start::Guard::default();
        let mut report = None;
        for _ in 0..3 {
            report = Some(guard.observe(
                Instant::now(),
                Some(&sensors),
                &[0.0; NUM_JOINTS],
                home_start::Conditions {
                    home_phase: true,
                    all_joints_fresh: true,
                    imu_ready: true,
                    torque_confirmed: true,
                },
            ));
        }
        report.unwrap()
    }

    #[test]
    fn r17_homed_flag_alone_cannot_enable_and_home_does_not_replay_the_press() {
        let state = r17_guard_state();
        let intents = Intents::new();
        assert!(!r17_enable(&state, &intents, true, false).accepted);
        assert!(!intents.enabled());
        state.home_start.store(Some(Arc::new(r17_home_report(0.0))));
        assert!(
            !intents.enabled(),
            "becoming HOME must not replay a rejected press"
        );
        assert!(r17_enable(&state, &intents, true, false).accepted);
        assert!(intents.enabled());
    }

    #[test]
    fn r17_start_outside_home_requests_home_without_enabling() {
        let state = r17_guard_state();
        let intents = Intents::new();
        state
            .home_start
            .store(Some(Arc::new(r17_home_report(20.0))));
        let home = r17_enable(&state, &intents, false, true);
        assert!(home.accepted);
        assert!(home.reason.unwrap().contains("正在回 HOME"));
        assert!(!intents.enabled());
        assert_eq!(
            intents.take_power_request(),
            Some(intents::PowerRequest::Init)
        );
        intents.set_enabled(true);
        assert!(
            r17_enable(&state, &intents, true, false).accepted,
            "already enabled is idempotent and retains official recovery"
        );
        assert!(r17_enable(&state, &intents, false, true).accepted);
        assert!(!intents.enabled());
        assert_eq!(
            intents.take_power_request(),
            Some(intents::PowerRequest::Init)
        );
        assert!(r17_enable(&state, &intents, false, false).accepted);
    }

    #[test]
    fn r17_explicit_disable_returns_home_only_after_an_enabled_policy() {
        for (enabled, feetech, starting_bus, return_home) in [
            (true, true, false, true),
            (false, true, false, false),
            (true, false, false, false),
            (true, true, true, false),
        ] {
            let mut state = r17_guard_state();
            state.feetech = feetech;
            if starting_bus {
                state.bus_status.store(Some(Arc::new(serde_json::json!({
                    "phase": "waiting_for_bus"
                }))));
            }
            let intents = Intents::new();
            intents.set_enabled(enabled);
            assert!(r17_enable(&state, &intents, false, false).accepted);
            assert!(!intents.enabled());
            assert_eq!(
                intents.take_power_request(),
                return_home.then_some(intents::PowerRequest::Home),
                "enabled={enabled}, feetech={feetech}, starting_bus={starting_bus}"
            );
        }

        // A redundant disable must not replace a pending explicit relax with HOME.
        let state = r17_guard_state();
        let intents = Intents::new();
        intents.request_relax();
        assert!(r17_enable(&state, &intents, false, false).accepted);
        assert_eq!(
            intents.take_power_request(),
            Some(intents::PowerRequest::Relax)
        );
    }

    #[test]
    fn r17_init_needs_no_home_imu_or_readiness_precheck() {
        let state = r17_guard_state();
        state.imu_ready.store(false, Ordering::Relaxed);
        state.consecutive_errors.store(5, Ordering::Relaxed);
        state.homed.store(false, Ordering::Relaxed);
        state.fallen.store(true, Ordering::Relaxed);
        let intents = Intents::new();
        let result: proto::IntentResult = dispatch(
            &state,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotInit,
        )
        .result_as()
        .unwrap();
        assert!(result.accepted);
        assert_eq!(
            intents.take_power_request(),
            Some(intents::PowerRequest::Init)
        );
        assert!(!intents.enabled());
        assert!(
            !r17_enable(&state, &intents, true, false).accepted,
            "HOME acceptance must not bypass the policy entry guard"
        );
    }

    #[test]
    fn r17_startup_refuses_motion_without_queuing_it_for_later() {
        // The IPC socket outlives a failed startup. An accepted HOME made padd
        // believe the robot was up although no control thread could consume it.
        let state = r17_guard_state();
        for phase in [
            "configuring_bus",
            "waiting_for_bus",
            "configuration_error",
        ] {
            state.bus_status.store(Some(Arc::new(serde_json::json!({
                "mode":"motion","phase":phase,"error":"Feetech ID 200 response timeout"
            }))));
            let intents = Intents::new();
            let init: proto::IntentResult = dispatch(
                &state,
                &intents,
                proto::Id::Number(1),
                &proto::Call::RobotInit,
            )
            .result_as()
            .unwrap();
            assert!(!init.accepted, "{phase}");
            assert!(!r17_enable(&state, &intents, true, false).accepted);
            assert!(!r17_enable(&state, &intents, false, true).accepted);
            let skill: proto::IntentResult = dispatch(
                &state,
                &intents,
                proto::Id::Number(1),
                &proto::Call::RobotDo(proto::DoParams {
                    skill: "stand_test".into(),
                }),
            )
            .result_as()
            .unwrap();
            assert!(!skill.accepted);
            assert_eq!(intents.take_power_request(), None);
            assert!(!intents.enabled() && !intents.home_skill_pending());
            assert!(r17_enable(&state, &intents, false, false).accepted);
        }
        state.bus_status.store(Some(Arc::new(
            serde_json::json!({"mode":"motion","phase":"control"}),
        )));
        let intents = Intents::new();
        let init: proto::IntentResult = dispatch(
            &state,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotInit,
        )
        .result_as()
        .unwrap();
        assert!(init.accepted);
        assert_eq!(
            intents.take_power_request(),
            Some(intents::PowerRequest::Init)
        );
    }

    #[tokio::test]
    async fn r17_empty_snapshot_and_warming_imu_do_not_accept_home() {
        // ID 200 can identify itself before it supplies a usable attitude. Drive
        // the real loop through failed reads and convergence while its native
        // snapshot is already available; neither phase may consume a HOME press.
        use duck_control::feetech_snapshot as snapshot;
        struct StartingIo {
            stage: Arc<AtomicU8>,
            inner: FakeIo,
        }
        impl RobotIo for StartingIo {
            fn read(&mut self) -> duck_control::io::Result<duck_control::Sensors> {
                if self.stage.load(Ordering::Relaxed) == 0 {
                    Err(duck_control::io::IoError::Simulated)
                } else {
                    self.inner.read()
                }
            }
            fn write(
                &mut self,
                targets: &duck_control::JointTargets,
            ) -> duck_control::io::Result<()> {
                self.inner.write(targets)
            }
            fn set_gain(&mut self, gain: u16) -> duck_control::io::Result<()> {
                self.inner.set_gain(gain)
            }
            fn set_torque(&mut self, on: bool) -> duck_control::io::Result<()> {
                self.inner.set_torque(on)
            }
            fn reboot(&mut self, id: u8) -> duck_control::io::Result<()> {
                self.inner.reboot(id)
            }
            fn slow_sensors(&mut self) -> duck_control::io::Result<duck_control::SlowSensors> {
                self.inner.slow_sensors()
            }
            fn imu_ready(&self) -> bool {
                self.stage.load(Ordering::Relaxed) >= 2
            }
            fn feetech_snapshot(&self) -> Option<snapshot::Snapshot> {
                let ready = self.stage.load(Ordering::Relaxed) >= 2;
                let metadata = Arc::new(snapshot::Metadata {
                    configured_imu_profile: "legacy",
                    backend: "feetech_ft6",
                    imu_source: "bus",
                    imu_bus: None,
                    read_timing_revision: "test",
                    motion_enabled: true,
                    calibration_complete: true,
                    imu_mount_verified: true,
                    velocity_source: "test",
                    velocity_rad_s_per_count: None,
                    current_available: false,
                    joints: Vec::new(),
                });
                Some(snapshot::Snapshot {
                    metadata: metadata.clone(),
                    dynamic: snapshot::Dynamic {
                        servo_observations: duck_control::feetech::observations::Snapshot::empty(metadata.clone()),
                        imu_observation: None,
                        torque_enabled: false,
                        torque_state_confirmed: Some(false),
                        gain_mode: "test",
                        sample_age_ms: None,
                        imu_ready: ready,
                        imu_sequence: None,
                        imu_age_ms: None,
                        imu_age_upper_bound_ms: None,
                        imu_status: None,
                        imu_raw: None,
                        imu_full_raw: None,
                        imu_reader: None,
                        command_clamps_total: 0,
                        partial_samples_total: 0,
                        all_joints_fresh: self.stage.load(Ordering::Relaxed) > 0,
                        stale_joint_ids: Default::default(),
                        held_joint_ids: Default::default(),
                        joints: snapshot::JointSamples {
                            samples: Default::default(),
                            metadata,
                        },
                        sync: Default::default(),
                        telemetry: Default::default(),
                        hd1910: snapshot::HdState {
                            temporary_gains_applied: false,
                            restore_pending: false,
                        },
                    },
                    hd1910: duck_control::hd1910::State::default().diagnostics(),
                    imu_fusion: None,
                })
            }
        }
        let mut params = Params::default();
        params.bus.protocol = params::BusProtocol::Feetech;
        params.policy.enabled = false;
        params.audio.enabled = false;
        let state = Arc::new(RobotState::new(
            &params,
            Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        state.bus_status.store(Some(Arc::new(
            serde_json::json!({"mode":"motion","phase":"configuring_bus"}),
        )));
        let intents = Arc::new(Intents::new());
        let stage = Arc::new(AtomicU8::new(0));
        let handle = tokio::spawn(control_loop(
            StartingIo {
                stage: stage.clone(),
                inner: FakeIo::at(DEFAULT_POSITION).frozen(),
            },
            state.clone(),
            intents.clone(),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(2),
            noop_poweroff(),
        ));
        for current in [0, 1] {
            let before = state.ticks.load(Ordering::Relaxed);
            stage.store(current, Ordering::Relaxed);
            until(
                || state.ticks.load(Ordering::Relaxed) >= before + 3,
                Duration::from_secs(1),
                "loop did not tick",
            )
            .await;
            assert!(
                state.bus_status.load().is_some(),
                "stage {current} retired startup"
            );
            let init: proto::IntentResult = dispatch(
                &state,
                &intents,
                proto::Id::Number(1),
                &proto::Call::RobotInit,
            )
            .result_as()
            .unwrap();
            assert!(!init.accepted, "stage {current} accepted HOME");
            assert_eq!(intents.take_power_request(), None);
            assert!(
                state.raw.latest.load().is_some(),
                "test requires an already published native snapshot"
            );
            let line = ipc_response(
                state.clone(),
                serde_json::json!({
                    "jsonrpc":"2.0","id":1,"method":"robot.busStatus"
                }),
            )
            .await;
            let response: serde_json::Value = serde_json::from_str(&line).unwrap();
            assert_eq!(
                response["result"]["phase"], "configuring_bus",
                "stage {current} concealed startup behind raw snapshot"
            );
        }
        stage.store(2, Ordering::Relaxed);
        until(
            || state.bus_status.load().is_none(),
            Duration::from_secs(1),
            "ready sensors did not retire startup",
        )
        .await;
        let line = ipc_response(
            state.clone(),
            serde_json::json!({
                "jsonrpc":"2.0","id":1,"method":"robot.busStatus"
            }),
        )
        .await;
        let response: serde_json::Value = serde_json::from_str(&line).unwrap();
        assert_eq!(response["result"]["phase"], "control");
        let init: proto::IntentResult = dispatch(
            &state,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotInit,
        )
        .result_as()
        .unwrap();
        assert!(init.accepted);
        state.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
    }

    #[test]
    fn r17_old_home_feedback_cannot_enable() {
        let state = r17_guard_state();
        let intents = Intents::new();
        let mut report = r17_home_report(0.0);
        report.at -= Duration::from_millis(100);
        state.home_start.store(Some(Arc::new(report)));
        assert!(!r17_enable(&state, &intents, true, false).accepted);
        assert!(!intents.enabled());
    }

    /// The theremin ships **off**, and the refusal has to name the switch.
    ///
    /// The switch and a silent depth stream are different problems with the same symptom, and
    /// they used to share one message. Now that off is the default, that message would send
    /// every first-time player to inspect a `tofd` that is running perfectly.
    #[test]
    fn a_switched_off_theremin_names_the_switch_and_not_tofd() {
        let ask = |params: &Params| -> proto::ThereminResult {
            let mut s = RobotState::new(
                params,
                std::path::Path::new("/test/robotd.toml"),
                false,
                false,
            );
            // A voice, which `RobotState::new` decides by looking for wavs on disk: a test
            // machine has no bank, and without this every answer here is "no voice to play in".
            s.has_voice = true;
            dispatch(
                &s,
                &Arc::new(Intents::new()),
                proto::Id::Number(1),
                &proto::Call::RobotTheremin(proto::ThereminParams { active: true }),
            )
            .result_as()
            .expect("a theremin answer")
        };

        let params = Params::default();
        assert!(!params.theremin.enabled, "the theremin ships off");
        let refused = ask(&params);
        assert!(!refused.accepted);
        let reason = refused.reason.expect("a refusal says why");
        assert!(reason.contains("[theremin] enabled"), "{reason}");
        assert!(!reason.contains("tofd"), "not tofd's fault: {reason}");

        // Switched on, and the honest complaint becomes the one about depth — `theremin_ready`
        // is published by the loop, which is not running under a dispatch test.
        let mut on = Params::default();
        on.theremin.enabled = true;
        let refused = ask(&on);
        assert!(!refused.accepted);
        let reason = refused.reason.expect("a refusal says why");
        assert!(reason.contains("tofd"), "{reason}");
    }

    fn state() -> RobotState {
        RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        )
    }

    fn ipc_pair(
        state: Arc<RobotState>,
    ) -> (UnixStream, tokio::task::JoinHandle<std::io::Result<()>>) {
        let (client, server) = UnixStream::pair().expect("IPC socket pair");
        let task = tokio::spawn(handle(state, Arc::new(Intents::new()), server));
        (client, task)
    }

    async fn ipc_line(reader: &mut BufReader<UnixStream>) -> String {
        let mut line = String::new();
        let read = tokio::time::timeout(Duration::from_secs(2), reader.read_line(&mut line))
            .await
            .expect("IPC reply within two seconds")
            .expect("read IPC reply");
        assert!(
            read > 0 && line.ends_with('\n'),
            "one complete NDJSON reply"
        );
        line
    }

    /// Use the real socket handler so envelope checks include route selection
    /// and the bytes actually written, including commissioning's typed branch.
    pub(super) async fn ipc_response(state: Arc<RobotState>, request: serde_json::Value) -> String {
        let (mut client, task) = ipc_pair(state);
        client
            .write_all(format!("{request}\n").as_bytes())
            .await
            .expect("send IPC request");
        let mut reader = BufReader::new(client);
        let line = ipc_line(&mut reader).await;
        drop(reader);
        tokio::time::timeout(Duration::from_secs(2), task)
            .await
            .expect("IPC handler retires after EOF")
            .expect("IPC task")
            .expect("IPC handler");
        line
    }

    /// A borrowed cache must keep the old wire shape and follow cache replacement,
    /// including signed feedback, empty fields, large counters and escaped IDs.
    #[tokio::test]
    async fn motion_bus_status_preserves_wire_and_follows_replaced_cache() {
        let state = Arc::new(state());
        let reports = [
            serde_json::json!({
                "build": feetech_commissioning::BUILD,
                "mode": "motion", "phase": "control", "cycle": u64::MAX,
                "policy_enabled": false,
                "native": {"joints": [{"id": 22, "position_raw": -4096,
                    "position_rad": -0.0, "current_ma": null}],
                    "last_error": "飞特 \"回包\"\n状态", "held_joint_ids": []}
            }),
            serde_json::json!({
                "build": feetech_commissioning::BUILD,
                "mode": "motion", "phase": "control", "cycle": 2,
                "policy_enabled": true,
                "native": {"joints": [], "last_error": null, "held_joint_ids": [22]}
            }),
            serde_json::Value::Null,
        ];
        for report in reports {
            state.bus_status.store(Some(Arc::new(report.clone())));
            for id in [proto::Id::Number(0), proto::Id::Text("状态\n\"22\"".into())] {
                let expected = proto::Response::ok(Some(id.clone()), &report);
                let line = ipc_response(
                    Arc::clone(&state),
                    serde_json::json!({"jsonrpc":"2.0", "id": id,
                        "method":"robot.busStatus"}),
                )
                .await;
                assert_eq!(
                    line,
                    format!("{}\n", serde_json::to_string(&expected).unwrap())
                );
            }
        }
    }

    /// No cache must still be an error, never an apparently successful null report.
    #[tokio::test]
    async fn missing_bus_status_preserves_error_response() {
        let id = proto::Id::Text("missing-report".into());
        let expected = proto::Response::err(
            Some(id.clone()),
            proto::Error::new(
                proto::code::INVALID_REQUEST,
                "native bus report is not available in this mode",
            ),
        );
        let line = ipc_response(
            Arc::new(state()),
            serde_json::json!({"jsonrpc":"2.0", "id":id, "method":"robot.busStatus"}),
        )
        .await;
        assert_eq!(
            line,
            format!("{}\n", serde_json::to_string(&expected).unwrap())
        );
    }

    /// A poweroff that powers nothing off — the loop under test must never reach the real
    /// one, and a test that wants to observe the call builds its own counter.
    fn noop_poweroff() -> PowerOff {
        Arc::new(|| {})
    }

    /// Mark the loop as having just ticked, `ticks` times.
    fn ticked(s: &RobotState, ticks: u64) {
        s.ticks.store(ticks, Ordering::Relaxed);
        s.last_tick_us
            .store(s.started.elapsed().as_micros() as u64, Ordering::Relaxed);
    }

    /// Before the loop has run, health must be false. Claiming readiness early would let an
    /// update commit against a robot that never actually started.
    #[test]
    fn not_healthy_until_the_loop_has_ticked() {
        let s = state();
        assert!(!s.health().healthy);
        assert!(s.health().reason.unwrap().contains("not completed a cycle"));

        ticked(&s, 1);
        assert!(s.health().healthy);
    }

    /// **The point of slice 1.** A loop that ticked once and then wedged must report
    /// unhealthy, not stay healthy forever on the strength of that one tick. This is what
    /// the updater's auto-rollback actually gates on.
    /// `robot.setMode` is accepted, refused or a no-op — and never a parse error.
    ///
    /// The refusals are what this test is for. A robot with no policy has nothing to switch
    /// between, and a mode nobody has heard of must come back naming the two that exist rather
    /// than as a decode failure the caller cannot act on.
    #[test]
    fn setting_the_mode_accepts_refuses_and_says_which() {
        let params = Params::default();
        assert_eq!(params.policy.mode, Mode::Walk, "the shipped default");
        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());
        let id = || proto::Id::Number(1);
        let set = |mode: &str| -> proto::IntentResult {
            dispatch(
                &s,
                &intents,
                id(),
                &proto::Call::RobotSetMode(proto::SetModeParams {
                    mode: mode.to_owned(),
                }),
            )
            .result
            .expect("a result")
            .as_object()
            .map(|o| serde_json::from_value(serde_json::Value::Object(o.clone())).expect("shape"))
            .expect("an object")
        };

        // This deployment uses the self-trained walking mode.
        assert!(!set("roller").accepted);
        assert_eq!(intents.take_mode_switch(), None);

        // The same mode is an acceptance, not a refusal: the caller asked for a state.
        assert!(set("walk").accepted);
        assert_eq!(intents.take_mode_switch(), Some(mode_code(Mode::Walk)));

        let refused = set("hovercraft");
        assert!(!refused.accepted);
        let reason = refused.reason.unwrap_or_default();
        assert!(
            reason.contains("walk") && reason.contains("roller"),
            "{reason}"
        );
        assert_eq!(
            intents.take_mode_switch(),
            None,
            "a refused switch must not reach the loop"
        );

        // A robot with no policy at all: nothing to switch between, and saying so beats homing
        // the robot for a swap that would load nothing.
        let mut bare = Params::default();
        bare.policy.enabled = false;
        let s = RobotState::new(
            &bare,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let response = dispatch(
            &s,
            &intents,
            id(),
            &proto::Call::RobotSetMode(proto::SetModeParams {
                mode: "roller".to_owned(),
            }),
        );
        let result: proto::IntentResult =
            serde_json::from_value(response.result.expect("a result")).expect("shape");
        assert!(!result.accepted);
        assert!(
            result.reason.unwrap_or_default().contains("no policy"),
            "the reason must name the cause"
        );
    }

    /// Roller mode has no standing network, and the published set must say so.
    ///
    /// This is the reason the names are swapped as a set rather than left at what startup
    /// resolved: `dispatch` refuses a `robot.do` for a skill whose slot is `None`, so a stale set
    /// would have the robot accepting a kick in a mode with no kick network — or refusing the
    /// crouch that roller mode does have.
    #[test]
    fn the_published_policy_names_are_one_modes_answer() {
        let mut walking = Params::default();
        walking.policy.stand = Some(PathBuf::from("/srv/alpha_stand.onnx"));
        let walk = PolicyNames::of(&walking.policy.resolved());
        assert!(walk.stand.is_some(), "walking can carry a standing network");

        let mut rolling = Params::default();
        rolling.policy.mode = Mode::Roller;
        let roller = PolicyNames::of(&rolling.policy.resolved());
        assert!(
            roller.stand.is_none(),
            "roller mode loads no standing network"
        );
        assert_ne!(
            walk.walk, roller.walk,
            "the driving network differs by mode"
        );
        assert_ne!(
            walk.ground_pick, roller.ground_pick,
            "the ground-pick slot holds the crouch in roller mode"
        );

        // Disabled means every slot empty, which is what `robot.subscribe` reports as "no policy
        // configured" rather than as a load failure.
        let mut off = Params::default();
        off.policy.enabled = false;
        let none = PolicyNames::of(&off.policy.resolved());
        assert!(none.walk.is_none() && none.skills.is_empty());
    }

    #[tokio::test]
    async fn r17_motion_reads_loaded_calibration_but_rejects_raw_mutations() {
        let s = state();
        let expected = serde_json::json!({"calibration_path":"/exact.toml","calibration":{"imu_mount_verified":true,"joints":[]}});
        s.bus_calibration.store(Some(Arc::new(expected.clone())));
        let answer = feetech_commissioning::dispatch(
            &s,
            proto::Id::Number(1),
            serde_json::json!({"action":"calibration-status"}),
        )
        .await;
        assert_eq!(serde_json::to_value(answer).unwrap()["result"], expected);
        let rejected = feetech_commissioning::dispatch(
            &s,
            proto::Id::Number(2),
            serde_json::json!({"action":"relax"}),
        )
        .await;
        assert!(
            serde_json::to_value(rejected).unwrap()["error"]["message"]
                .as_str()
                .unwrap()
                .contains("commissioning mode")
        );
    }
    #[test]
    fn r17_home_hold_mouth_never_bypasses_startup_relax_fall_or_missing_sensors() {
        assert!(mouth_intent_ready(true, false, true, true, false));
        for flags in [
            (false, false, true, true, false),
            (true, true, true, true, false),
            (true, false, false, true, false),
            (true, false, true, false, false),
            (true, false, true, true, true),
        ] {
            assert!(!mouth_intent_ready(
                flags.0, flags.1, flags.2, flags.3, flags.4
            ));
        }
    }

    #[test]
    fn a_stalled_loop_reports_unhealthy() {
        // A short window so the test does not sleep for the real 500 ms default. Two
        // periods at 50 Hz is 40 ms.
        let mut params = Params::default();
        params.update_gate.stall_periods = 2;
        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );

        s.ticks.store(1, Ordering::Relaxed);
        // Last tick stamped at time zero while `started` keeps advancing — the shape of a
        // loop that stopped.
        s.last_tick_us.store(0, Ordering::Relaxed);
        std::thread::sleep(Duration::from_millis(60));

        let health = s.health();
        assert!(!health.healthy);
        assert!(
            health.reason.as_deref().unwrap().contains("stalled"),
            "{:?}",
            health.reason
        );
    }

    /// **Regression.** The stall check must not fire on ordinary scheduler jitter.
    ///
    /// It was originally three periods — 60 ms at 50 Hz — which a loaded machine exceeds
    /// routinely. That failed the gate test outright, and on a board it would report a
    /// perfectly good release unhealthy and roll it back: exactly the false positive the
    /// health gate exists not to produce. Stall detects a *wedged* loop; `min_achieved_hz`
    /// owns degradation, and conflating them makes both worse.
    #[test]
    fn a_late_tick_is_not_a_stalled_loop() {
        let s = state();
        let params = Params::default();
        s.ticks.store(100, Ordering::Relaxed);

        // 100 ms late: five whole periods, far past anything the old threshold tolerated,
        // and still nowhere near a loop that has died.
        let late_by = Duration::from_millis(100);
        assert!(
            late_by.as_micros() as u64 > params.period().as_micros() as u64 * 3,
            "the jitter under test must exceed the old three-period threshold"
        );
        let now_us = s.started.elapsed().as_micros() as u64;
        s.last_tick_us.store(
            now_us.saturating_sub(late_by.as_micros() as u64),
            Ordering::Relaxed,
        );

        let health = s.health();
        assert!(
            health.healthy,
            "a merely late loop must stay healthy, got {:?}",
            health.reason
        );
    }

    /// A loop running at 60% of target is alive and answers every request. Rate is the only
    /// thing that distinguishes it from a healthy one.
    #[test]
    fn a_slow_loop_reports_unhealthy() {
        let s = state();
        ticked(&s, 100);
        s.achieved_hz.store(30.0f64.to_bits(), Ordering::Relaxed);

        let health = s.health();
        assert!(!health.healthy);
        let reason = health.reason.unwrap();
        assert!(reason.contains("30.0"), "{reason}");
        assert!(reason.contains("45.0"), "{reason}");
    }

    /// The rate is unknown until the first window closes, and unknown must not read as
    /// failing — otherwise every startup would report unhealthy for its first second and the
    /// update gate would roll back a perfectly good release.
    #[test]
    fn an_unmeasured_rate_is_not_treated_as_a_slow_one() {
        let s = state();
        ticked(&s, 5);
        assert_eq!(s.achieved_hz.load(Ordering::Relaxed), 0);
        assert!(s.health().healthy);
    }

    /// One dropped transaction is ordinary; a sustained run of them means the bus is gone,
    /// and a robot that cannot read its own joints is not healthy whatever the loop rate.
    #[test]
    fn sustained_bus_failures_report_unhealthy() {
        let s = state();
        ticked(&s, 100);
        s.consecutive_errors.store(9, Ordering::Relaxed);
        assert!(
            s.health().healthy,
            "9 errors is under the default floor of 10"
        );

        s.consecutive_errors.store(10, Ordering::Relaxed);
        let health = s.health();
        assert!(!health.healthy);
        assert!(health.reason.unwrap().contains("consecutive"));
    }

    /// `--unhealthy` must win over a healthy loop: it exists to exercise rollback.
    #[test]
    fn forced_unhealthy_overrides_a_running_loop() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            true,
            false,
        );
        ticked(&s, 100);
        assert!(!s.health().healthy);
        assert!(s.health().reason.unwrap().contains("--unhealthy"));
    }

    #[test]
    fn safe_to_restart_unless_forced_busy() {
        assert!(state().safe_to_restart().safe);
        let busy = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            true,
        )
        .safe_to_restart();
        assert!(!busy.safe);
        assert!(busy.reason.unwrap().contains("--busy"));
    }

    /// Every method must come back off `dispatch` in the shape the updater parses.
    ///
    /// The health tests call `state.health()` directly, which type-checks but says nothing
    /// about what goes over the socket — `dispatch` could answer with a completely different
    /// JSON shape and they would all still pass. `tests/updater_gate.rs` catches that
    /// against a live process; this runs in microseconds and fails on the exact method.
    #[test]
    fn dispatch_answers_every_method_in_the_typed_shape() {
        let s = state();
        ticked(&s, 1);
        let id = || proto::Id::Number(1);

        let health: proto::HealthResult =
            dispatch(&s, &Intents::new(), id(), &proto::Call::RobotHealth)
                .result_as()
                .expect("robot.health must deserialize as HealthResult");
        assert!(health.healthy);

        let safe: proto::SafeToRestartResult =
            dispatch(&s, &Intents::new(), id(), &proto::Call::RobotSafeToRestart)
                .result_as()
                .expect("robot.safeToRestart must deserialize as SafeToRestartResult");
        assert!(safe.safe);

        let session: proto::SessionActiveResult = dispatch(
            &s,
            &Intents::new(),
            id(),
            &proto::Call::RobotRemoteSessionActive,
        )
        .result_as()
        .expect("robot.remoteSessionActive must deserialize as SessionActiveResult");
        assert!(!session.active);

        let mode: proto::ModeResult = dispatch(&s, &Intents::new(), id(), &proto::Call::RobotMode)
            .result_as()
            .expect("robot.mode must deserialize as ModeResult");
        assert_eq!(mode.mode, "walk");
    }

    /// `robot.look` is a promise with two halves: the head actually moves (the intent is
    /// set), and the answer names the joints it moves to — so a client can hold the gaze by
    /// resending them as `robot.head`. A left-of-robot target must come back with a
    /// left-turning yaw, or the IK's sign conventions broke between the crate and the wire.
    #[test]
    fn robot_look_moves_the_head_and_answers_with_the_joints() {
        let intents = Intents::new();
        let state = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let look: proto::LookResult = dispatch(
            &state,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLook(proto::LookParams {
                x: 0.5,
                y: 0.5,
                z: 0.0,
                neck_pitch: 0.1,
            }),
        )
        .result_as()
        .expect("robot.look must answer with a LookResult");

        assert!(!look.clamped, "an ahead-left point is well inside reach");
        assert!(look.head.head_yaw > 0.2, "left target, leftward yaw");
        assert!((look.head.neck_pitch - 0.1).abs() < 1e-9, "posture is held");

        let sent = intents.snapshot().command.head;
        assert_eq!(
            sent,
            [
                look.head.neck_pitch,
                look.head.head_pitch,
                look.head.head_yaw,
                look.head.head_roll
            ],
            "the answer must be exactly what the head was sent"
        );
    }

    /// `robotctl quack` exists to answer "which duck am I talking to", and it answers by
    /// making a noise. A robot that cannot make one must say so — accepting the call and
    /// staying silent inverts the answer, sending whoever asked off to look for a duck they
    /// were already connected to.
    #[test]
    fn robot_sound_is_refused_by_a_robot_with_no_voice() {
        let intents = Intents::new();
        let id = || proto::Id::Number(1);
        let quack = || {
            proto::Call::RobotSound(proto::SoundParams {
                tag: proto::SoundTag::Chirp,
                hold: None,
            })
        };

        // Audio off: the robot is quiet by configuration, and says so.
        let mut params = Params::default();
        params.audio.enabled = false;
        let mute = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let refused: proto::IntentResult = dispatch(&mute, &intents, id(), &quack())
            .result_as()
            .unwrap();
        assert!(!refused.accepted);
        assert!(refused.reason.is_some(), "a refusal must say why");
        assert!(intents.take_sounds().is_empty(), "a refusal must not queue");

        // Audio on, but the bank never rendered (`ensure-bank` failed, which the
        // postinstall downgrades to a warning): same silence, so the same answer.
        let empty = std::env::temp_dir().join(format!("bank-empty-{}", std::process::id()));
        std::fs::create_dir_all(&empty).unwrap();
        let mut params = Params::default();
        params.audio.bank = empty.clone();
        let bankless = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let refused: proto::IntentResult = dispatch(&bankless, &intents, id(), &quack())
            .result_as()
            .unwrap();
        assert!(!refused.accepted, "an empty bank is a robot with no voice");

        // A rendered bank: accepted, and actually queued for the loop to play.
        std::fs::create_dir_all(empty.join("chirp")).unwrap();
        std::fs::write(empty.join("chirp/chirp_a.wav"), b"RIFF").unwrap();
        let voiced = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let accepted: proto::IntentResult = dispatch(&voiced, &intents, id(), &quack())
            .result_as()
            .unwrap();
        assert!(accepted.accepted);
        assert_eq!(intents.take_sounds(), vec![proto::SoundTag::Chirp]);
        std::fs::remove_dir_all(&empty).ok();
    }

    /// A skill whose network was never configured is refused at the door with a reason —
    /// not queued for a loop that would silently drop it. And a configured one is queued:
    /// the request must reach the intents for the loop to take.
    #[test]
    fn robot_do_refuses_what_is_not_configured_and_queues_what_is() {
        let s = state(); // default params: every walk-mode skill configured
        let intents = Intents::new();
        let id = || proto::Id::Number(1);
        // A skill needs the policy driving, which is the pad's Start and the home ramp done.
        intents.set_enabled(true);
        s.homed.store(true, Ordering::Relaxed);

        let accepted: proto::IntentResult = dispatch(
            &s,
            &intents,
            id(),
            &proto::Call::RobotDo(proto::DoParams {
                skill: "ground_pick".into(),
            }),
        )
        .result_as()
        .unwrap();
        assert!(accepted.accepted);
        assert!(
            intents.take_skills().ground_pick,
            "the request must be queued"
        );

        // A skill switched off with the `"none"` sentinel is a robot without it; asking must
        // refuse, not queue — and the refusal names what this robot *does* have, since the set
        // is config and a client cannot assume it.
        let mut params = Params::default();
        params.policy.skills = vec![params::SkillDef {
            name: "kick_left".into(),
            path: Some(PathBuf::from("none")),
            duration: 0.5,
            chain: false,
            ..Default::default()
        }];
        let unconfigured = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        unconfigured.homed.store(true, Ordering::Relaxed);
        let refused: proto::IntentResult = dispatch(
            &unconfigured,
            &intents,
            id(),
            &proto::Call::RobotDo(proto::DoParams {
                skill: "kick_left".into(),
            }),
        )
        .result_as()
        .unwrap();
        assert!(!refused.accepted);
        let reason = refused.reason.unwrap();
        assert!(reason.contains("roulade"), "names what it has: {reason}");
        assert_eq!(intents.take_skills().skills, 0, "a refusal must not queue");

        // A fall never refuses a skill: `fallen` is a report, not a wall. Refusing here is
        // how a robot ends up unable to do the thing that would have righted it.
        s.fallen.store(true, Ordering::Relaxed);
        let down: proto::IntentResult = dispatch(
            &s,
            &intents,
            id(),
            &proto::Call::RobotDo(proto::DoParams {
                skill: "sit_toggle".into(),
            }),
        )
        .result_as()
        .unwrap();
        assert!(down.accepted, "fallen must not refuse a skill");
        assert!(intents.take_skills().sit_toggle);
    }

    /// The pose and mouth intents land in their slots like move and head do — including via
    /// the notification path, which is how they actually arrive at 50 Hz.
    #[test]
    fn pose_and_mouth_intents_reach_their_slots() {
        let intents = Intents::new();
        assert!(apply_intent(
            &RobotState::new(
                &Params::default(),
                std::path::Path::new("/test/robotd.toml"),
                false,
                false,
            ),
            &intents,
            &proto::Call::RobotPose(proto::PoseParams {
                z: -0.01,
                roll: 0.1,
                pitch: -0.2,
                active: true,
            }),
        ));
        assert!(apply_intent(
            &RobotState::new(
                &Params::default(),
                std::path::Path::new("/test/robotd.toml"),
                false,
                false,
            ),
            &intents,
            &proto::Call::RobotMouth(proto::MouthParams { open: 0.5 }),
        ));

        let snap = intents.snapshot();
        assert_eq!(snap.pose.body, [-0.01, 0.1, -0.2]);
        assert!(snap.pose.active);
        assert_eq!(snap.mouth, 0.5);
    }

    /// `robot.shutdown` on a robot that cannot sit (no policy driving) cuts torque and
    /// powers off — the request must never be silently lost. The sit-first path needs a
    /// policy and therefore ONNX Runtime, so it is exercised on a board rather than here.
    #[tokio::test(start_paused = true)]
    async fn a_shutdown_request_without_a_sit_cuts_torque_and_powers_off() {
        let mut params = Params::default();
        params.policy.enabled = false;
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        intents.request_shutdown();

        let powered = Arc::new(AtomicBool::new(false));
        let observed = Arc::clone(&powered);
        let poweroff: PowerOff = Arc::new(move || observed.store(true, Ordering::Relaxed));

        // The battery must read as healthy, or this would also exercise the empty-pack path.
        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(control_loop(
            FakeIo::at(DEFAULT_POSITION),
            loop_state,
            Arc::clone(&intents),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(2),
            poweroff,
        ));

        let deadline = Instant::now() + Duration::from_secs(5);
        while !powered.load(Ordering::Relaxed) && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        assert!(
            powered.load(Ordering::Relaxed),
            "poweroff must have been asked for"
        );
    }

    /// **Nothing powers the joints again after the poweroff has been asked for.**
    ///
    /// The report from a board: Select held, the robot sat, and then either stood back up before
    /// the board went dark or went dark with its legs locked. Two causes, one guard: the
    /// sit-complete tick cut torque and set `Limp` with the enabled flag already snapshotted as
    /// `true`, so the "limp and enabled" block later in the same tick turned torque straight back
    /// on and started the home ramp. That block needs a loaded controller, which needs ONNX
    /// Runtime, so it is exercised on a board; `robot.init`, the other way to power a limp robot,
    /// is checked here — it must not either.
    #[tokio::test(start_paused = true)]
    async fn a_powered_off_robot_is_not_stood_up_again() {
        let params = Params::default();
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        intents.set_enabled(true);
        intents.request_shutdown();

        let powered = Arc::new(AtomicBool::new(false));
        let observed = Arc::clone(&powered);
        let poweroff: PowerOff = Arc::new(move || observed.store(true, Ordering::Relaxed));

        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let loop_intents = Arc::clone(&intents);
        let handle = tokio::spawn(async move {
            let mut io = FakeIo::at(DEFAULT_POSITION);
            control_loop(
                Borrowed(&mut io),
                loop_state,
                loop_intents,
                params,
                PathBuf::from("/nonexistent/robotd.toml"),
                Duration::from_millis(2),
                poweroff,
            )
            .await;
            tx.send((io.torque, io.torque_writes)).unwrap();
        });

        let deadline = Instant::now() + Duration::from_secs(5);
        while !powered.load(Ordering::Relaxed) && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        assert!(powered.load(Ordering::Relaxed), "poweroff was asked for");

        // Somebody presses the button that stands a limp robot up.
        intents.request_init();
        let ticks = s.ticks.load(Ordering::Relaxed);
        while s.ticks.load(Ordering::Relaxed) < ticks + 10 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        let (torque, writes) = rx.recv().unwrap();
        assert_eq!(
            torque,
            Some(false),
            "torque is off at power off and stays off"
        );
        assert_eq!(
            writes, 1,
            "one write: the cut. Anything more powered the joints again"
        );
    }

    /// `FakeIo` by reference, so a test can read what the loop did to it after the loop ends.
    struct Borrowed<'a, T>(&'a mut T);
    impl<T: RobotIo> RobotIo for Borrowed<'_, T> {
        fn read(&mut self) -> duck_control::io::Result<duck_control::Sensors> {
            self.0.read()
        }
        fn write(&mut self, t: &duck_control::JointTargets) -> duck_control::io::Result<()> {
            self.0.write(t)
        }
        fn set_gain(&mut self, kp: u16) -> duck_control::io::Result<()> {
            self.0.set_gain(kp)
        }
        fn set_torque(&mut self, on: bool) -> duck_control::io::Result<()> {
            self.0.set_torque(on)
        }
        fn reboot(&mut self, id: u8) -> duck_control::io::Result<()> {
            self.0.reboot(id)
        }
        fn slow_sensors(&mut self) -> duck_control::io::Result<duck_control::SlowSensors> {
            self.0.slow_sensors()
        }
    }

    /// **A change to a network that is not driving does not move the robot.**
    ///
    /// The report from a board: `policy load walk <file>`, a walk, a sit, `policy reset walk` —
    /// and the robot ramped to home and stood up. The `sitstand` network had the robot and the
    /// reset did not touch it. Only a change to the file behind the network that is running is a
    /// reason to go home first.
    #[test]
    fn resetting_a_slot_that_is_not_driving_does_not_disturb() {
        let mut overridden = Params::default().policy;
        overridden.set_slot(Slot::Walk, Some(PathBuf::from("/srv/mine.onnx")));
        let before = overridden.resolved();
        let mut reset = overridden.clone();
        reset.set_slot(Slot::Walk, None);
        let after = reset.resolved();
        assert_ne!(
            before.walk, after.walk,
            "the fixture must change the walk file"
        );
        let change = intents::PolicyChange::Slot {
            slot: Slot::Walk,
            path: None,
        };

        assert!(
            !change_disturbs(Some(&Driving::SitStand), &change, &before, &after),
            "a seated robot keeps sitting through a walk reset"
        );
        assert!(
            !change_disturbs(Some(&Driving::Stand), &change, &before, &after),
            "a standing robot keeps standing through a walk reset"
        );
        assert!(
            change_disturbs(Some(&Driving::Walk), &change, &before, &after),
            "a walking robot is running the file being replaced"
        );
        assert!(
            !change_disturbs(None, &change, &before, &after),
            "nothing driving, nothing to protect"
        );
    }

    /// The whole-robot reset compares every slot, and still only the driving one decides.
    #[test]
    fn a_whole_reset_disturbs_only_through_the_driving_slot() {
        let mut overridden = Params::default().policy;
        overridden.set_slot(Slot::Walk, Some(PathBuf::from("/srv/mine.onnx")));
        overridden.set_slot(Slot::Roulade, Some(PathBuf::from("/srv/roll.onnx")));
        let before = overridden.resolved();
        let after = Params::default().policy.resolved();

        assert!(!change_disturbs(
            Some(&Driving::SitStand),
            &intents::PolicyChange::ResetAll,
            &before,
            &after
        ));
        assert!(change_disturbs(
            Some(&Driving::Walk),
            &intents::PolicyChange::ResetAll,
            &before,
            &after
        ));
        // The roulade slot feeds the skill list, and a skill is addressed by its index in that
        // list — so a reset that changes the list is a change to whichever skill is running.
        assert!(change_disturbs(
            Some(&Driving::Skill("kick_left".into())),
            &intents::PolicyChange::ResetAll,
            &before,
            &after
        ));
    }

    /// A skill is addressed by its index in the skill list, so any change to the list is a
    /// change to the skill running — even one that only adds an entry after it.
    #[test]
    fn a_changed_skill_list_disturbs_a_running_skill() {
        let before = Params::default().policy.resolved();
        let with_bow = params::PolicyParams {
            skills: vec![params::SkillDef {
                name: "polite-bow".into(),
                path: Some(PathBuf::from("/srv/bow.onnx")),
                duration: 4.0,
                ..Default::default()
            }],
            ..Default::default()
        };
        let after = with_bow.resolved();
        assert_ne!(before.skills, after.skills, "the fixture must add a skill");
        let change = intents::PolicyChange::Slot {
            slot: Slot::Walk,
            path: None,
        };

        assert!(change_disturbs(
            Some(&Driving::Skill("kick_left".into())),
            &change,
            &before,
            &after
        ));
        assert!(
            !change_disturbs(Some(&Driving::Walk), &change, &before, &after),
            "and a gait does not care about the skill list"
        );
    }

    /// A reload cannot read its effect off the paths — same names, maybe different bytes — so it
    /// disturbs whatever is in motion, and nothing when nothing is.
    #[test]
    fn a_reload_disturbs_whatever_is_driving() {
        let cfg = Params::default().policy.resolved();
        for moving in [
            Driving::Walk,
            Driving::Stand,
            Driving::SitStand,
            Driving::GroundPick,
        ] {
            assert!(
                change_disturbs(Some(&moving), &intents::PolicyChange::Reload, &cfg, &cfg),
                "{moving} is in motion"
            );
        }
        assert!(!change_disturbs(
            None,
            &intents::PolicyChange::Reload,
            &cfg,
            &cfg
        ));
    }

    /// **`robotctl policy update` on a seated robot must not stand it up.** The update ends in a
    /// reload; the reload found the sitstand network driving and went home first — which is the
    /// stand-up. A seated robot is parked, and no change moves it: the swap happens in place and
    /// the seat carries across.
    #[test]
    fn nothing_disturbs_a_seated_robot() {
        let before = Params::default().policy.resolved();
        let mut other = Params::default().policy;
        other.sitstand = Some(std::path::PathBuf::from("/srv/other_sitstand.onnx"));
        let after = other.resolved();
        assert_ne!(before.sitstand, after.sitstand);

        for change in [
            intents::PolicyChange::Reload,
            intents::PolicyChange::ResetAll,
            intents::PolicyChange::Slot {
                slot: Slot::SitStand,
                path: Some(std::path::PathBuf::from("/srv/other_sitstand.onnx")),
            },
        ] {
            assert!(
                !change_disturbs(Some(&Driving::Seated), &change, &before, &after),
                "{} under a seated robot swaps in place",
                describe_change(&change)
            );
        }
        // And the same network in motion — the rise — still goes home first.
        assert!(change_disturbs(
            Some(&Driving::SitStand),
            &intents::PolicyChange::Reload,
            &before,
            &before
        ));
    }

    /// Loading the same file a slot already resolves to changes nothing, whoever is driving.
    #[test]
    fn a_change_to_the_same_file_disturbs_nothing() {
        let cfg = Params::default().policy.resolved();
        let change = intents::PolicyChange::Slot {
            slot: Slot::Walk,
            path: Some(cfg.walk.clone()),
        };
        assert!(!change_disturbs(Some(&Driving::Walk), &change, &cfg, &cfg));
    }

    /// Subscribing answers with the policy this process is running.
    ///
    /// Sent once, in the acknowledgement, rather than on every frame: it cannot change while
    /// the process lives, and two strings per tick on the control thread is a cost paid fifty
    /// times a second for an answer that never differs.
    #[test]
    fn subscribing_names_the_policy() {
        let mut params = Params::default();
        params.policy.enabled = true;
        params.policy.walk = Some("/opt/robot/releases/7/alpha_walking.onnx".into());
        params.policy.stand = Some("/opt/robot/releases/7/alpha_stand.onnx".into());
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));

        let result: proto::SubscribeResult = dispatch(
            &s,
            &Intents::new(),
            proto::Id::Number(1),
            &proto::Call::RobotSubscribe(proto::SubscribeParams { hz: Some(10) }),
        )
        .result_as()
        .expect("robot.subscribe must deserialize as SubscribeResult");

        assert!(result.accepted);
        // File names, not paths: the directory is what `robotctl version` reports, and the
        // name is the part that differs between two builds someone is comparing.
        assert_eq!(result.walk.as_deref(), Some("alpha_walking.onnx"));
        assert_eq!(result.stand.as_deref(), Some("alpha_stand.onnx"));
        assert_eq!(result.unavailable, None);
    }

    /// A policy that was wanted and would not load is a different situation from one that was
    /// never wanted, and both end up as `policy: "held"` on the stream. The acknowledgement is
    /// where they are told apart.
    #[test]
    fn subscribing_distinguishes_no_policy_from_a_broken_one() {
        let mut params = Params::default();
        params.policy.enabled = false;
        let disabled = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let result: proto::SubscribeResult = dispatch(
            &disabled,
            &Intents::new(),
            proto::Id::Number(1),
            &proto::Call::RobotSubscribe(proto::SubscribeParams::default()),
        )
        .result_as()
        .unwrap();
        assert_eq!(result.walk, None);
        assert!(
            result
                .unavailable
                .as_deref()
                .is_some_and(|u| u.contains("no policy configured")),
            "{:?}",
            result.unavailable
        );

        params.policy.enabled = true;
        let broken = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        broken
            .policy_error
            .store(Some(Arc::new("ONNX Runtime not loadable".to_owned())));
        let result: proto::SubscribeResult = dispatch(
            &broken,
            &Intents::new(),
            proto::Id::Number(1),
            &proto::Call::RobotSubscribe(proto::SubscribeParams::default()),
        )
        .result_as()
        .unwrap();
        // The name it tried is still reported: "which policy failed" is the question.
        assert!(result.walk.is_some(), "{result:?}");
        assert!(
            result
                .unavailable
                .as_deref()
                .is_some_and(|u| u.contains("ONNX Runtime not loadable")),
            "{:?}",
            result.unavailable
        );
    }

    /// `update.*` is a valid call that this daemon does not serve. It must be refused with a
    /// message naming the right daemon, not answered with something invented.
    #[test]
    fn calls_belonging_to_updaterd_are_refused() {
        let s = state();
        let response = dispatch(
            &s,
            &Intents::new(),
            proto::Id::Number(1),
            &proto::Call::Status,
        );
        let error = response.error.expect("update.status must be refused");
        assert_eq!(error.code, proto::code::METHOD_NOT_FOUND);
        assert!(error.message.contains("robotd"), "{}", error.message);
    }

    #[test]
    fn model_api_is_reported() {
        let s = state();
        let response = dispatch(
            &s,
            &Intents::new(),
            proto::Id::Number(1),
            &proto::Call::RobotModelApi,
        );
        let result: proto::ModelApiResult = response.result_as().unwrap();
        assert_eq!(result.model_api, MODEL_API);
    }

    #[test]
    fn durations_accept_seconds_and_millis() {
        assert_eq!(parse_duration("2s").unwrap(), Duration::from_secs(2));
        assert_eq!(parse_duration("500ms").unwrap(), Duration::from_millis(500));
        assert_eq!(parse_duration("3").unwrap(), Duration::from_secs(3));
        assert!(parse_duration("soon").is_err());
    }

    /// **The spasm.** One dropped bus read is ordinary — `robotd` logs it as such — and it
    /// must be invisible. It was not: the tick lost its sample, so the policy stopped, the
    /// loop commanded `hold`, and `hold` was the home pose left over from bring-up. On a
    /// board with a monitor attached that happened ~8 times a minute, each one a jerk toward
    /// standing mid-stride, followed by a controller reset on the way back.
    ///
    /// Three assertions, one per link in that chain.
    #[test]
    fn a_dropped_read_is_survived_rather_than_jerked_through() {
        let mut walking = duck_control::Sensors::default();
        walking.positions[2] = 0.9; // mid-stride, nowhere near the home pose
        let mut coast = Coast::new();

        // A fresh sample is what it says it is, and it is remembered.
        assert_eq!(coast.sample(Some(walking)), Some(walking));
        assert_eq!(coast.known_positions(DEFAULT_POSITION), walking.positions);

        // 1. A drop keeps the policy driving on the last sample rather than dropping it.
        for tick in 1..=COAST_TICKS {
            assert_eq!(
                coast.sample(None),
                Some(walking),
                "drop {tick} must coast, not go blind"
            );
        }

        // 2. Past the coast the robot really is blind, and says so.
        assert_eq!(
            coast.sample(None),
            None,
            "a bus that stays down must stop the policy"
        );

        // 3. And even then the fallback holds where the robot *was*, never the home pose:
        // this is the assertion whose absence was the bug.
        assert_eq!(
            coast.known_positions(DEFAULT_POSITION),
            walking.positions,
            "a blind tick must hold the last known pose, not snap to home"
        );
        assert_ne!(coast.known_positions(DEFAULT_POSITION), DEFAULT_POSITION);

        // A sample arriving clears the coast, so the next drop gets the full allowance.
        assert_eq!(coast.sample(Some(walking)), Some(walking));
        assert_eq!(coast.sample(None), Some(walking));
    }

    /// The other half of the same jerk: coming back from a one-tick interruption must not
    /// reset the controller, because that zeroes the action the policy observes and drops the
    /// low-pass anchor — the discontinuity the reset is meant to avoid.
    #[test]
    fn a_hiccup_does_not_reset_the_controller_but_a_pause_does() {
        let now = Instant::now();

        assert!(
            !reset_on_resume(Some(now - Duration::from_millis(20)), now),
            "one tick of a bad bus is not a pause"
        );
        assert!(
            !reset_on_resume(Some(now - (RESET_AFTER_PAUSE / 2)), now),
            "nor is anything inside the window"
        );
        assert!(
            reset_on_resume(Some(now - RESET_AFTER_PAUSE), now),
            "a real pause resets"
        );
        assert!(
            reset_on_resume(None, now),
            "the first time the policy ever drives is a reset"
        );
    }

    /// **The startup invariant.** The loop must command the pose it *found*, not the home
    /// pose and nothing interpolated — an update restarting `robotd` while the robot stands
    /// must not move it.
    ///
    /// `frozen()` so the fake robot does not follow commands: if the loop were re-reading
    /// and re-adopting each tick, a tracking fake would hide the bug.
    #[tokio::test]
    async fn the_loop_holds_the_pose_it_started_in() {
        let mut resting = DEFAULT_POSITION;
        resting[0] = 0.42; // deliberately not the home pose
        let io = FakeIo::at(resting).frozen();

        let s = Arc::new(RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe(&mut io, loop_state, Duration::from_millis(2)).await;
            tx.send(io.last_written).unwrap();
        });

        while s.ticks.load(Ordering::Relaxed) < 5 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        let written = rx.recv().unwrap().expect("the loop must command something");
        assert_eq!(
            written.positions, resting,
            "the loop moved the robot instead of holding where it found it"
        );
    }

    /// **The policy-failure contract.** A policy that cannot load must not stop the robot
    /// working: the loop keeps ticking at rate, holds its pose, and health says why.
    ///
    /// This is the branch that makes a broken bundle a rollback instead of an outage. It
    /// nearly did not work at all — `ort` does not return an error when ONNX Runtime is
    /// missing, it `expect`s deep inside a lazy init, so the control thread died, no tick
    /// ever landed, and health reported "the loop has not completed a cycle" forever. The
    /// daemon looked wedged rather than saying what was wrong.
    ///
    /// Works whether or not ONNX Runtime is installed: with it, the bogus path fails to
    /// load; without it, the runtime probe fails first. Either way the contract is the same.
    #[tokio::test]
    async fn an_unloadable_policy_holds_the_pose_and_reports_why() {
        let mut params = Params::default();
        params.policy.walk = Some(PathBuf::from("/nonexistent/definitely-not-a-policy.onnx"));
        params.policy.stand = None;

        let resting = DEFAULT_POSITION;
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        // Enabled, so this is not passing merely because nothing asked the robot to move.
        intents.set_enabled(true);
        intents.set_twist([0.4, 0.0, 0.0]);

        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(control_loop(
            FakeIo::at(resting).frozen(),
            loop_state,
            Arc::clone(&intents),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(2),
            noop_poweroff(),
        ));

        let deadline = Instant::now() + Duration::from_secs(5);
        while s.ticks.load(Ordering::Relaxed) < 5 && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        let ticks = s.ticks.load(Ordering::Relaxed);
        let health = s.health();
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        assert!(
            ticks >= 5,
            "the loop must keep running without a policy, got {ticks} ticks"
        );
        assert!(!health.healthy, "a robot that cannot walk is not healthy");
        let reason = health.reason.unwrap_or_default();
        assert!(
            reason.contains("policy"),
            "health must name the policy as the cause, got {reason:?}"
        );
        // The detail, not just the category. The updater quotes this string as the reason it
        // rolled a release back, so "policy unavailable" on its own is not actionable — that
        // is the same failure as the useless "loop has not completed a cycle" this branch
        // exists to avoid. Which detail arrives depends on the machine: the bogus path where
        // ONNX Runtime is installed, the runtime's own diagnosis where it is not.
        assert!(
            reason.contains("velstand.onnx")
                || reason.contains("definitely-not-a-policy.onnx")
                || reason.contains("/nonexistent/deployment-contract.json")
                || reason.contains("ONNX Runtime"),
            "health must carry the underlying cause, got {reason:?}"
        );
        assert!(
            !s.moving.load(Ordering::Relaxed),
            "nothing should be reported as moving"
        );
    }

    /// **The reporting claim.** Safety says it reports what it refused rather than silently
    /// altering commands — that is only true if the reason reaches the state stream.
    ///
    /// The deadman is the easiest limit to provoke: intents start maximally stale, so a
    /// loop with the policy enabled and nothing driving it must publish a frame whose twist
    /// was zeroed and whose `limited_by` says why. Without this, a client watching the robot
    /// ignore its command has no way to tell a limit from a bug.
    #[tokio::test]
    async fn the_state_stream_reports_why_a_command_was_refused() {
        let params = Params {
            policy: params::PolicyParams {
                enabled: false,
                ..params::PolicyParams::default()
            },
            ..Params::default()
        };
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let mut states = s.state_tx.subscribe();

        let intents = Arc::new(Intents::new());
        intents.set_enabled(true);
        // Asked for, but never refreshed — so already past the deadman.
        intents.set_twist([0.4, 0.0, 0.0]);
        tokio::time::sleep(Duration::from_millis(params.safety.deadman_ms + 20)).await;

        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(control_loop(
            FakeIo::at(DEFAULT_POSITION),
            loop_state,
            Arc::clone(&intents),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(2),
            noop_poweroff(),
        ));

        let frame = tokio::time::timeout(Duration::from_secs(5), states.recv())
            .await
            .expect("a frame within five seconds")
            .expect("the stream stayed open");

        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        assert_eq!(
            frame.movement.requested,
            [0.4, 0.0, 0.0],
            "what the client asked for must survive to the stream"
        );
        assert_eq!(
            frame.movement.applied, [0.0; 3],
            "a stale twist must be zeroed"
        );
        assert!(
            frame.movement.limited_by.contains(&"deadman".to_owned()),
            "the reason must be named, got {:?}",
            frame.movement.limited_by
        );
        assert_eq!(frame.policy, "held", "no policy was loaded");
        assert_eq!(frame.joints.len(), NUM_JOINTS);
    }

    /// Measured velocity and load must reach the state stream.
    ///
    /// They arrive in the same twelve-byte block as position (`bus.rs`, register 124), so the
    /// loop has had them all along and only ever published position. A client outside the
    /// daemon cannot recover either one: differencing `joints` across frames is wrong for any
    /// subscriber that asked for a decimated rate, and load has no substitute at all.
    ///
    /// The fake reports values that are distinguishable from each other and from the joint
    /// angles, so a block landing in the wrong field fails here rather than on a robot.
    #[tokio::test]
    async fn the_state_stream_carries_measured_velocity_and_load() {
        let params = Params {
            policy: params::PolicyParams {
                enabled: false,
                ..params::PolicyParams::default()
            },
            ..Params::default()
        };
        let s = Arc::new(RobotState::new(
            &params,
            &PathBuf::from("/nonexistent/robotd.toml"),
            false,
            false,
        ));
        let mut states = s.state_tx.subscribe();

        let mut io = FakeIo::at(DEFAULT_POSITION);
        let velocities = std::array::from_fn(|i| (i as f64 + 1.0) * 0.01);
        let currents = std::array::from_fn(|i| 100.0 + i as f64);
        io.set_velocities(velocities);
        io.set_currents_ma(currents);

        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(control_loop(
            io,
            loop_state,
            Arc::new(Intents::new()),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(2),
            noop_poweroff(),
        ));

        let frame = tokio::time::timeout(Duration::from_secs(5), states.recv())
            .await
            .expect("a frame within five seconds")
            .expect("the stream stayed open");

        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        assert_eq!(
            frame.velocities.len(),
            duck_control::NUM_JOINTS,
            "one velocity per joint, mouth included, indexed as JOINT_NAMES"
        );
        assert_eq!(
            frame.currents_ma.len(),
            duck_control::NUM_JOINTS,
            "one current per joint"
        );
        assert_eq!(frame.velocities, velocities.to_vec(), "velocity block");
        assert_eq!(frame.currents_ma, currents.to_vec(), "load block");
        // ...and not confused with each other, or with the angles the robot is holding.
        assert_ne!(frame.velocities, frame.currents_ma);
        assert_ne!(frame.velocities, frame.joints);
    }

    /// Two consumers must share one immutable tick without changing the state
    /// notification or turning the bounded, lossy queue into a growing history.
    #[tokio::test]
    async fn state_subscribers_share_frames_and_preserve_wire_and_queue_bound() {
        let mut params = Params::default();
        params.policy.enabled = false;
        params.audio.enabled = false;
        let state = Arc::new(RobotState::new(
            &params,
            Path::new("/nonexistent/robotd.toml"),
            false,
            false,
        ));
        let mut first = state.state_tx.subscribe();
        let mut second = state.state_tx.subscribe();
        let (client_a, server_a) = ipc_pair(Arc::clone(&state));
        let (client_b, server_b) = ipc_pair(Arc::clone(&state));
        let mut client_a = BufReader::new(client_a);
        let mut client_b = BufReader::new(client_b);
        for (client, hz) in [(&mut client_a, 20), (&mut client_b, 50)] {
            let request = serde_json::json!({"jsonrpc":"2.0", "id":1,
                "method":"robot.subscribe", "params":{"hz":hz}});
            client
                .get_mut()
                .write_all(format!("{request}\n").as_bytes())
                .await
                .unwrap();
            let reply: proto::Response = serde_json::from_str(&ipc_line(client).await).unwrap();
            assert_eq!(reply.result.as_ref().unwrap()["accepted"], true);
        }
        assert_eq!(state.state_tx.receiver_count(), 4);

        let control = tokio::spawn(control_loop(
            FakeIo::at(DEFAULT_POSITION),
            Arc::clone(&state),
            Arc::new(Intents::new()),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(20),
            noop_poweroff(),
        ));
        let frame_a = tokio::time::timeout(Duration::from_secs(2), first.recv())
            .await
            .unwrap()
            .unwrap();
        let frame_b = second.recv().await.unwrap();
        state.shutdown.store(true, Ordering::Relaxed);
        control.await.unwrap();
        assert!(
            Arc::ptr_eq(&frame_a, &frame_b),
            "the same control tick is shared"
        );
        let expected = format!(
            "{}\n",
            serde_json::to_string(&proto::Request::notify_state(frame_a.as_ref())).unwrap()
        );
        assert_eq!(ipc_line(&mut client_a).await, expected);
        assert_eq!(ipc_line(&mut client_b).await, expected);
        drop(client_a);
        drop(client_b);
        server_a.abort();
        server_b.abort();
        let _ = server_a.await;
        let _ = server_b.await;

        let mut stalled = state.state_tx.subscribe();
        for _ in 0..=STATE_BUFFER {
            state.state_tx.send(Arc::clone(&frame_a)).unwrap();
        }
        assert!(matches!(
            stalled.try_recv(),
            Err(tokio::sync::broadcast::error::TryRecvError::Lagged(1))
        ));
        assert!(Arc::ptr_eq(&stalled.try_recv().unwrap(), &frame_a));
    }

    /// A backend with no servos must report *nothing*, not a robot at rest.
    ///
    /// `FakeIo` fills `Sensors` with zeros and `--fake` is the default backend on any host that
    /// is not the robot, so without this the loop puts fifteen zero velocities and zero
    /// milliamps on the stream while `joints` sweeps through the home ramp — a dashboard draws
    /// a robot moving under no load rather than a robot that cannot say. Empty is how this wire
    /// says "not reported", and a backend that measures neither has to reach it.
    #[tokio::test]
    async fn a_backend_that_measures_neither_publishes_neither() {
        let frame = a_frame_from(FakeIo::at(DEFAULT_POSITION), Params::default()).await;

        assert!(
            frame.velocities.is_empty(),
            "a fake robot reports no velocity, not zero velocity: {:?}",
            frame.velocities
        );
        assert!(
            frame.currents_ma.is_empty(),
            "and no load, not zero load: {:?}",
            frame.currents_ma
        );
        // The frame is otherwise the frame it always was.
        assert_eq!(frame.joints.len(), NUM_JOINTS);
    }

    /// `[control] publish_velocity_and_load = false` takes both blocks off the stream, on a
    /// backend that does measure them.
    ///
    /// The way out if the bytes turn out to cost something on a particular robot, or a consumer
    /// turns out to mishandle the fields: off is *absent*, which is what a daemon predating them
    /// sends, and never a block of zeros.
    #[tokio::test]
    async fn the_config_can_take_both_blocks_off_the_stream() {
        let mut io = FakeIo::at(DEFAULT_POSITION);
        io.set_velocities([0.3; NUM_JOINTS]);
        io.set_currents_ma([250.0; NUM_JOINTS]);

        let mut params = Params::default();
        params.control.publish_velocity_and_load = false;

        let frame = a_frame_from(io, params).await;

        assert!(frame.velocities.is_empty(), "{:?}", frame.velocities);
        assert!(frame.currents_ma.is_empty(), "{:?}", frame.currents_ma);
    }

    /// Run the loop over one backend until it publishes a frame, and stop it.
    async fn a_frame_from(io: FakeIo, params: Params) -> Arc<proto::RobotState> {
        let params = Params {
            policy: params::PolicyParams {
                enabled: false,
                ..params.policy
            },
            ..params
        };
        let s = Arc::new(RobotState::new(
            &params,
            &PathBuf::from("/nonexistent/robotd.toml"),
            false,
            false,
        ));
        let mut states = s.state_tx.subscribe();

        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(control_loop(
            io,
            loop_state,
            Arc::new(Intents::new()),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(2),
            noop_poweroff(),
        ));

        let frame = tokio::time::timeout(Duration::from_secs(5), states.recv())
            .await
            .expect("a frame within five seconds")
            .expect("the stream stayed open");

        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
        frame
    }

    /// Assembling a frame allocates, on the thread that should not be visiting the
    /// allocator without reason. With nobody subscribed — the normal case on a robot —
    /// nothing should be built at all.
    #[tokio::test]
    async fn no_subscribers_means_no_frames() {
        let params = Params {
            policy: params::PolicyParams {
                enabled: false,
                ..params::PolicyParams::default()
            },
            ..Params::default()
        };
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        assert_eq!(s.state_tx.receiver_count(), 0);

        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(control_loop(
            FakeIo::at(DEFAULT_POSITION),
            loop_state,
            Arc::new(Intents::new()),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(2),
            noop_poweroff(),
        ));
        while s.ticks.load(Ordering::Relaxed) < 5 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        // Subscribing afterwards must find an empty channel: nothing was published while
        // no one was listening.
        let mut late = s.state_tx.subscribe();
        assert!(
            late.try_recv().is_err(),
            "frames were built with nobody subscribed"
        );
    }

    /// **The regression.** A board powered on before its servos gets no answer from the bus.
    /// That used to kill the control thread outright — `robotd` stayed up, kept serving the
    /// socket, and never ticked again no matter what happened to the robot afterwards. Only
    /// `systemctl restart robotd` recovered it, and nothing said so.
    ///
    /// So: fail the first few reads, then answer, and require the loop to be running.
    #[tokio::test(start_paused = true)]
    async fn the_loop_waits_for_the_bus_rather_than_giving_up() {
        let mut resting = DEFAULT_POSITION;
        resting[0] = 0.42;
        // Three failures is arbitrary; one is enough to have broken the old code.
        let io = FakeIo::at(resting).failing_reads(3).frozen();

        let s = Arc::new(RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe(&mut io, loop_state, Duration::from_millis(2)).await;
            tx.send(io.last_written).unwrap();
        });

        // Bounded, so a regression fails the test instead of hanging CI forever.
        for _ in 0..10_000 {
            if s.ticks.load(Ordering::Relaxed) >= 3 {
                break;
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        assert!(
            s.ticks.load(Ordering::Relaxed) >= 3,
            "the loop never started ticking; it gave up on the bus instead of waiting"
        );

        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        // And it still adopted the pose it found rather than the home pose — waiting must
        // not cost the startup invariant.
        let written = rx.recv().unwrap().expect("the loop must command something");
        assert_eq!(written.positions, resting);
    }

    /// **The invariant the battery field lives or dies by.** A flat pack must be reported and
    /// must not touch the verdict.
    ///
    /// If it ever did, updating a robot on a low battery would roll the release back — and the
    /// replacement would be judged on the same low battery, so the robot could not be updated
    /// at all until someone noticed and charged it. The whole reason `degraded` exists is to
    /// keep board conditions out of the rollback decision; a battery that gated would walk
    /// straight back into it.
    #[test]
    fn a_flat_battery_is_reported_and_changes_no_verdict() {
        let s = state();
        ticked(&s, 100);
        // Below BATTERY_EMPTY_V: the pack is done and the robot is struggling.
        s.battery_v.store(6.1f64.to_bits(), Ordering::Relaxed);

        let health = s.health();
        let battery = health.battery.expect("a flat battery is still a reading");
        assert!(battery.volts < duck_control::BATTERY_EMPTY_V);
        assert_eq!(battery.percent, 0.0);

        assert!(health.healthy, "{:?}", health.reason);
        assert!(!health.degraded);
    }

    /// Zero volts is what the atomic holds before the first read lands, and it must reach the
    /// wire as absent rather than as a pack at 0 V — otherwise `robotctl health` announces a
    /// flat battery on every robot that has been up for less than a second.
    #[test]
    fn an_unread_battery_is_absent_not_empty() {
        let s = state();
        ticked(&s, 1);
        assert_eq!(s.battery_v.load(Ordering::Relaxed), 0);
        assert!(s.health().battery.is_none());
    }

    /// The reading travels on every answer, not only the healthy one — a robot that is
    /// unhealthy *because* it is out of power is exactly when someone wants to see the pack.
    #[test]
    fn battery_is_reported_alongside_an_unhealthy_verdict() {
        let s = state();
        s.startup_bus_failures.store(4, Ordering::Relaxed);
        s.battery_v.store(7.5f64.to_bits(), Ordering::Relaxed);
        s.motor_max_c.store(48.0f64.to_bits(), Ordering::Relaxed);

        let health = s.health();
        assert!(!health.healthy);
        assert!(
            health.battery.is_some(),
            "battery dropped from a bad answer"
        );
        // The rest of the description too: an unhealthy robot is exactly when someone needs
        // the whole picture, not a verdict on its own.
        assert!(health.motors.is_some(), "thermals dropped");
        assert!(health.control_loop.is_some(), "loop section dropped");
        assert!(health.imu.is_some(), "imu section dropped");
        // And the number *this* verdict was based on: "no robot on the motor bus" is only
        // actionable next to the count of attempts behind it.
        assert_eq!(health.bus.startup_failures, 4);
    }

    /// The loop section must carry the numbers the verdict was decided from, so a reader can
    /// check it rather than take it on faith.
    ///
    /// That distinction has already paid once: 43.9 Hz with `missed = 0` is a loop being
    /// *woken* late, not a loop doing too much, and the two have entirely different fixes.
    #[test]
    fn the_loop_section_reports_what_the_verdict_used() {
        let s = state();
        ticked(&s, 2490);
        s.achieved_hz.store(49.8f64.to_bits(), Ordering::Relaxed);
        s.missed.store(3, Ordering::Relaxed);

        let l = s.health().control_loop.expect("loop section");
        assert_eq!(l.achieved_hz, Some(49.8));
        assert_eq!(l.target_hz, 50.0);
        assert_eq!(l.ticks, 2490);
        assert_eq!(l.missed, 3);

        // Unmeasured stays unmeasured rather than becoming 0 Hz — that would describe a
        // stopped loop, which is the opposite of "started less than a second ago".
        s.achieved_hz.store(0, Ordering::Relaxed);
        assert_eq!(s.health().control_loop.unwrap().achieved_hz, None);
    }

    /// The hottest joint is named, not merely measured. "48 °C" prompts "which one?", and the
    /// answer decides whether it is the knee holding the robot up or something wrong.
    #[test]
    fn thermals_name_the_hottest_joint() {
        let s = state();
        ticked(&s, 100);
        let knee = duck_control::JOINT_NAMES
            .iter()
            .position(|n| *n == "left_knee")
            .unwrap();
        s.motor_max_c.store(48.0f64.to_bits(), Ordering::Relaxed);
        s.motor_mean_c.store(36.0f64.to_bits(), Ordering::Relaxed);
        s.motor_hottest.store(knee as u32, Ordering::Relaxed);

        let motors = s.health().motors.expect("thermals");
        assert_eq!(motors.hottest, "left_knee");
        assert_eq!(motors.max_c, 48.0);
        assert_eq!(motors.mean_c, 36.0);

        // A servo cooking must not change the verdict, for the same reason a flat pack must
        // not: it is a fact about the robot, not evidence about the release.
        assert!(s.health().healthy);
    }

    /// Unread thermals are absent, not 0 °C — which would read as a robot in a freezer.
    #[test]
    fn unread_thermals_are_absent() {
        let s = state();
        ticked(&s, 1);
        assert!(s.health().motors.is_none());
        assert!(s.health().cpu_temp_c.is_none());
        assert!(s.health().cpu_throttle.is_none());
    }

    /// Board and servo temperatures are separate readings, and the case that justifies both is
    /// them disagreeing: a board cooking behind a blocked vent while the motors sit idle and
    /// cool. One number could not express it.
    #[test]
    fn a_hot_board_and_cool_motors_are_both_reported() {
        let s = state();
        ticked(&s, 100);
        s.cpu_temp_c.store(84.0f64.to_bits(), Ordering::Relaxed);
        s.motor_max_c.store(31.0f64.to_bits(), Ordering::Relaxed);
        s.motor_mean_c.store(30.0f64.to_bits(), Ordering::Relaxed);

        let health = s.health();
        assert_eq!(health.cpu_temp_c, Some(84.0));
        assert_eq!(health.motors.expect("thermals").max_c, 31.0);
        // And neither touches the verdict — a warm afternoon is not a bad release.
        assert!(health.healthy);
    }

    /// A board wound down to a fraction of its clock is still healthy. The rule the battery
    /// and the servos already follow, and it matters most here: a duck throttled to 408 MHz
    /// walks badly, and rolling the release back would judge its replacement on the same hot
    /// board — so a robot that got warm once could never be updated again.
    #[test]
    fn a_throttled_board_is_reported_and_still_healthy() {
        let s = state();
        ticked(&s, 100);
        s.cpu_temp_c.store(95.0f64.to_bits(), Ordering::Relaxed);
        s.cpu_throttle
            .store(Some(std::sync::Arc::new(proto::CpuThrottle {
                level: 6,
                max_level: 6,
                khz: 408_000,
                max_khz: 1_800_000,
            })));

        let health = s.health();
        let throttle = health.cpu_throttle.expect("the reading was published");
        assert!(throttle.throttled());
        assert_eq!(throttle.khz, 408_000);
        assert!(health.healthy);
    }

    /// While waiting, health must say *why*. The update system quotes this string as the
    /// reason it rolled a release back, and "control loop has not completed a cycle yet"
    /// describes a robot that is about to start, not one that cannot see its servos.
    #[test]
    fn health_names_the_bus_while_waiting_for_it() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        s.startup_bus_failures.store(4, Ordering::Relaxed);

        let health = s.health();
        assert!(!health.healthy);
        let reason = health.reason.unwrap();
        assert!(
            reason.contains("motor bus") && reason.contains("servo power"),
            "unactionable reason: {reason}"
        );
    }

    /// **The regression.** A bus that cannot be *opened* — or whose register check fails,
    /// which is what an unpowered board does — used to fall off the end of the control
    /// thread. No loop was created and nothing had been recorded, so health fell back to
    /// "control loop has not completed a cycle yet" for the life of the process: the one
    /// message that says nothing about the cause. Retrying the first *read* did not help,
    /// because execution never reached it.
    #[tokio::test(start_paused = true)]
    async fn a_bus_that_cannot_be_opened_is_reported_rather_than_abandoned() {
        let s = Arc::new(RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let waiter_state = Arc::clone(&s);
        let nowhere = params::Bus {
            port: "/dev/definitely-not-a-bus".into(),
            ..Default::default()
        };
        let handle = tokio::spawn(async move {
            open_bus_waiting(&nowhere, None, &waiter_state)
                .await
                .is_none()
        });

        // Bounded, so a regression fails rather than hanging CI.
        for _ in 0..10_000 {
            if s.startup_bus_failures.load(Ordering::Relaxed) > 0 {
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        assert!(
            s.startup_bus_failures.load(Ordering::Relaxed) > 0,
            "an unopenable bus must be recorded, or health cannot explain the silence"
        );
        // Which is exactly what health needs to name it and to pass the update gate.
        assert!(s.health().degraded);

        s.shutdown.store(true, Ordering::Relaxed);
        assert!(handle.await.unwrap(), "must give up only on shutdown");
    }

    /// A bad servo-test-parameters.json stops motion startup before the UART is opened: the
    /// bus status is waiting_for_bus and names the file. Without the file, or with a good one,
    /// the same start goes on to the port (which does not exist here).
    #[cfg(target_os = "linux")]
    #[test]
    fn a_bad_servo_parameters_file_waits_for_the_bus_before_the_port_is_opened() {
        let dir = std::env::temp_dir().join(format!(
            "robotd-servo-parameters-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        let calibration = dir.join("hd1910-calibration.toml");
        std::fs::write(
            &calibration,
            include_str!("../../packaging/hd1910-calibration.robot.toml"),
        )
        .unwrap();
        let bus = params::Bus {
            protocol: params::BusProtocol::Feetech,
            feetech_calibration: Some(calibration),
            port: "/dev/definitely-not-a-bus".into(),
            ..Default::default()
        };
        let waiting_error = |file: Option<&str>| {
            let parameters = dir.join("servo-test-parameters.json");
            match file {
                Some(text) => std::fs::write(&parameters, text).unwrap(),
                None => std::fs::remove_file(&parameters).unwrap_or(()),
            }
            let s = RobotState::new(
                &Params::default(),
                std::path::Path::new("/test/robotd.toml"),
                false,
                false,
            );
            assert!(open_bus(&bus, None, 0, Some(&s)).is_none());
            let status = s.bus_status.load_full().expect("waiting status");
            assert_eq!(status["phase"], "waiting_for_bus");
            status["error"].as_str().unwrap().to_owned()
        };
        let bad = waiting_error(Some(r#"{"kp":33,"kd":0,"torque_limit":681}"#));
        assert!(bad.contains("servo test P must be 1..=32"), "{bad}");
        for file in [Some(r#"{"kp":3,"kd":0,"torque_limit":681}"#), None] {
            let error = waiting_error(file);
            assert!(!error.contains("servo test"), "{error}");
        }
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[cfg(target_os = "linux")]
    #[test]
    fn configured_qinmo_profile_is_visible_when_discovery_cannot_start() {
        let directory = tempfile::tempdir().unwrap();
        let calibration = directory.path().join("calibration.toml");
        std::fs::write(
            &calibration,
            include_str!("../../packaging/hd1910-calibration.robot.toml"),
        )
        .unwrap();
        let bus = params::Bus {
            protocol: params::BusProtocol::Feetech,
            imu_profile: params::ImuBusProfile::Qinmo,
            feetech_calibration: Some(calibration),
            port: "/dev/definitely-not-a-qinmo-bus".into(),
            ..Default::default()
        };
        let state = RobotState::new(
            &Params::default(),
            Path::new("/test/robotd.toml"),
            false,
            false,
        );
        assert!(open_bus(&bus, None, 0, Some(&state)).is_none());
        let report = state.bus_status.load_full().unwrap();
        assert_eq!(report["configured_imu_profile"], "qinmo");
        assert!(report.get("imu_bus").is_none());
        let calibration = state.bus_calibration.load_full().unwrap();
        assert_eq!(calibration["configured_imu_profile"], "qinmo");
        assert_eq!(calibration["imu_source"], "bus");
        assert_eq!(calibration["imu_mount"]["verified"], false);
        assert!(
            calibration["imu_binding_validation"]
                .as_str()
                .unwrap()
                .contains("discovery")
        );
    }

    /// A silent bus must be *degraded*, not unhealthy: it reports the same before and after
    /// a swap, so rolling a release back cannot fix it and only wastes an update. An
    /// unpowered bench board is the case that has to keep updating.
    #[test]
    fn a_silent_bus_is_degraded_rather_than_unhealthy() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        s.startup_bus_failures.store(4, Ordering::Relaxed);

        let health = s.health();
        assert!(!health.healthy);
        assert!(
            health.degraded,
            "an unpowered board would roll back releases"
        );
    }

    // ── the policy channel ───────────────────────────────────────────────
    //
    // `docs/design/policy-channel-design.md`. These are the rules that keep `policy load` from
    // being a way to break a robot: what is refused before anything is queued, and what a
    // failure costs.

    fn shape_error(path: &str) -> PolicyError {
        PolicyError::Shape {
            path: PathBuf::from(path),
            what: "observation width",
            expected: "61".into(),
            got: "51".into(),
        }
    }

    /// **A board with no ONNX Runtime must keep its overrides.**
    ///
    /// The failure this prevents is quiet and total: without the check, a missing dylib fails
    /// every path in turn, each failure reads as "that slot's file is bad", and a robot silently
    /// loses its whole policy configuration because a library was not installed. The daemon then
    /// runs release defaults it was told not to, while the config file still says otherwise.
    #[test]
    fn a_fault_that_names_no_file_drops_nothing() {
        let mut policy = params::PolicyParams::default();
        policy.set_slot(Slot::Walk, Some(PathBuf::from("/srv/mine.onnx")));
        policy.set_slot(Slot::Roulade, Some(PathBuf::from("/srv/roll.onnx")));
        let mut errors = SlotErrors::default();

        drop_unloadable_overrides_with(&mut policy, &mut errors, |_| {
            Err(PolicyError::RuntimeMissing {
                searched: "libonnxruntime.so".into(),
                detail: "cannot open shared object file".into(),
            })
        });

        assert_eq!(
            policy.slot(Slot::Walk).as_deref(),
            Some(std::path::Path::new("/srv/mine.onnx")),
            "a missing runtime is not evidence against anybody's file"
        );
        assert!(policy.slot(Slot::Roulade).is_some());
        assert!(errors.get(Slot::Walk).is_none(), "and nothing to report");
    }

    /// An override that will not load costs its slot, and the slot falls back to the default
    /// rather than emptying — a robot that loses `walk` cannot walk at all.
    #[test]
    fn an_unloadable_override_falls_back_to_the_default() {
        let mut policy = params::PolicyParams::default();
        policy.set_slot(Slot::Walk, Some(PathBuf::from("/srv/mine.onnx")));
        let mut errors = SlotErrors::default();

        drop_unloadable_overrides_with(&mut policy, &mut errors, |path| {
            Err(shape_error(&path.display().to_string()))
        });

        assert!(policy.slot(Slot::Walk).is_none(), "the override is dropped");
        assert_eq!(
            policy.resolved().walk,
            PathBuf::from(params::POLICY_DIR).join("velstand.onnx"),
            "and the slot resolves to this robot's own policy"
        );
        let reason = errors.get(Slot::Walk).expect("the reason is kept");
        assert!(reason.contains("51"), "and it names the shape: {reason}");
    }

    /// **Only overrides are dropped.** An official path that will not load is a broken release,
    /// and it has to reach the health gate as unhealthy — that is what rolls it back. Quietly
    /// falling back would leave a duck standing still and a release that passed.
    #[test]
    fn an_official_path_is_never_validated_away() {
        let mut policy = params::PolicyParams::default();
        policy.set_slot(Slot::Walk, Some(PathBuf::from("/srv/mine.onnx")));
        let asked = std::cell::RefCell::new(Vec::new());
        let mut errors = SlotErrors::default();

        drop_unloadable_overrides_with(&mut policy, &mut errors, |path| {
            asked.borrow_mut().push(path.display().to_string());
            Ok(())
        });

        assert_eq!(
            asked.into_inner(),
            vec!["/srv/mine.onnx".to_string()],
            "the six slots resolving to release defaults are not this check's business"
        );
    }

    /// **The health-gate rule.** A slot running its default because somebody's override went
    /// missing is degraded, never unhealthy.
    ///
    /// Get this wrong and a stale config line rolls back every daemon release that follows it:
    /// the robot is unhealthy at boot, the gate reverts, the next release fails the same way, and
    /// nothing in the update could ever have supplied the file. Degraded passes the gate and
    /// still says what is wrong.
    #[test]
    fn a_slot_that_fell_back_is_degraded_and_not_unhealthy() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        s.ticks.store(1, Ordering::Relaxed);
        s.last_tick_us
            .store(s.started.elapsed().as_micros() as u64, Ordering::Relaxed);

        let mut slots = s.policy_slots.load().as_ref().clone();
        slots[0].error = Some("/srv/mine.onnx: observation width is 51, expected 61".into());
        s.policy_slots.store(Arc::new(slots));

        let health = s.health();
        assert!(!health.healthy);
        assert!(health.degraded, "this must not roll a release back");
        let reason = health.reason.unwrap();
        assert!(reason.contains("walk"), "it names the slot: {reason}");
        assert!(reason.contains("51"), "and the reason: {reason}");
    }

    /// A slot name this build does not have must come back as a refusal listing the ones it does.
    /// `ground_pick` against `groundPick` is the mistake worth costing one line rather than a
    /// debugging session.
    #[test]
    fn an_unknown_slot_is_refused_with_the_names() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: Some("groundPick".into()),
                path: Some("/srv/x.onnx".into()),
            }),
        )
        .result_as()
        .unwrap();

        assert!(!result.accepted);
        let reason = result.reason.unwrap();
        assert!(reason.contains("ground_pick"), "{reason}");
        assert!(intents.take_policy_change().is_none(), "nothing was queued");
    }

    /// **`robot.loadPolicy` writes the file.** A slot is a config key and nothing else, so a
    /// swap nothing records is one the next restart undoes — which made the method and
    /// `robotctl policy load` the same words with different durability depending on who asked.
    ///
    /// A reset is the half testable without a runtime: it takes the same path and skips only the
    /// shape gate. It also covers the case worth being sure about, where the loop has nothing to
    /// do and the *file* does — a hand-edited override nobody restarted into is reconciled here,
    /// and the caller is told, because it is the only visible sign that the next boot changed.
    #[test]
    fn a_reset_clears_the_config_key_even_when_the_loop_has_nothing_to_do() {
        let dir = tempfile::tempdir().expect("tempdir");
        let config = dir.path().join("robotd.toml");
        std::fs::write(&config, "[policy]\nwalk = \"/srv/never-loaded.onnx\"\n").expect("write");

        let s = RobotState::new(&Params::default(), &config, false, false);
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: Some("walk".into()),
                path: None,
            }),
        )
        .result_as()
        .unwrap();

        assert!(result.accepted);
        let written = std::fs::read_to_string(&config).expect("read");
        assert!(!written.contains("never-loaded"), "{written}");
        let reason = result.reason.expect("the loop had nothing to do");
        assert!(
            reason.contains("robotd.toml"),
            "it says the file moved: {reason}"
        );
    }

    /// `robotd`'s working directory is not the caller's, so a relative path names a different
    /// file at each end. Refused rather than resolved against whatever the daemon happens to be
    /// sitting in.
    #[test]
    fn a_relative_policy_path_is_refused() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: Some("walk".into()),
                path: Some("mine.onnx".into()),
            }),
        )
        .result_as()
        .unwrap();

        assert!(!result.accepted);
        assert!(result.reason.unwrap().contains("absolute"));
        assert!(intents.take_policy_change().is_none());
    }

    /// The one combination the wire type can express and nothing means. Refused with the thing
    /// the caller probably meant, because "omit both" is not guessable from a rejection.
    #[test]
    fn a_path_without_a_slot_is_refused() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: None,
                path: Some("/srv/x.onnx".into()),
            }),
        )
        .result_as()
        .unwrap();

        assert!(!result.accepted);
        assert!(result.reason.unwrap().contains("omit both"));
    }

    /// The sentinel that switches a slot off has to reach the loop: it names no file, so the
    /// absolute-path rule and the shape check both have to stand aside for it. This is what
    /// `RemiFabre/microduck-flamingo-cycle` needs — it does its own two-foot stand, so the
    /// standing network must not be selectable by command magnitude.
    #[test]
    fn a_slot_can_be_switched_off_by_name() {
        // A real file, because an accepted load is recorded in one before it is queued.
        let dir = tempfile::tempdir().expect("tempdir");
        let config = dir.path().join("robotd.toml");
        std::fs::write(&config, "[policy]\n").expect("write");

        let s = RobotState::new(&Params::default(), &config, false, false);
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: Some("stand".into()),
                path: Some("none".into()),
            }),
        )
        .result_as()
        .unwrap();

        assert!(result.accepted, "{:?}", result.reason);
        assert_eq!(
            intents.take_policy_change(),
            Some(intents::PolicyChange::Slot {
                slot: Slot::Stand,
                path: Some(PathBuf::from("none"))
            })
        );
        let written = std::fs::read_to_string(&config).expect("read");
        assert!(
            written.contains("stand = \"none\""),
            "the sentinel is recorded, or the next boot undoes it: {written}"
        );
    }

    /// **The walking slot cannot be switched off**, and asking must be refused rather than
    /// accepted-then-ignored.
    ///
    /// It was accepted, and `resolved` panicked on the result — in the control thread, so the
    /// robot stopped ticking while the daemon carried on answering its socket, and the config it
    /// had already written panicked the same way at every restart after.
    #[test]
    fn the_walking_slot_cannot_be_switched_off() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: Some("walk".into()),
                path: Some("none".into()),
            }),
        )
        .result_as()
        .unwrap();

        assert!(!result.accepted);
        let reason = result.reason.unwrap();
        assert!(
            reason.contains("policy reset walk"),
            "with the way out: {reason}"
        );
        assert!(intents.take_policy_change().is_none(), "and nothing queued");
    }

    /// A board that already has `walk = "none"` — written before it was refused — must come up
    /// walking and say why, not carry the fault forever. Degraded, like every other override this
    /// board cannot honour: the release is fine, and rolling one back would fix nothing.
    #[test]
    fn a_config_that_disables_walking_is_repaired_at_startup() {
        let mut policy = params::PolicyParams::default();
        policy.set_slot(Slot::Walk, Some(PathBuf::from("none")));
        let mut errors = SlotErrors::default();

        drop_unloadable_overrides_with(&mut policy, &mut errors, |_| Ok(()));

        assert!(policy.slot(Slot::Walk).is_none(), "the line is dropped");
        assert!(
            policy.resolved().walk.starts_with(params::POLICY_DIR),
            "and the robot walks"
        );
        assert!(
            errors
                .get(Slot::Walk)
                .unwrap()
                .contains("cannot be switched off"),
            "and health says so"
        );
    }

    /// But "switch off" needs a slot to switch off. Without one it is indistinguishable from
    /// asking to reset everything, and guessing between those two is not on.
    #[test]
    fn switching_off_with_no_slot_is_refused() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: None,
                path: Some("none".into()),
            }),
        )
        .result_as()
        .unwrap();

        assert!(!result.accepted);
        assert!(intents.take_policy_change().is_none());
    }

    /// Writing an override a disabled loop will never read is a config edit that silently does
    /// nothing — the exact failure `robotctl policy load` exists to remove.
    #[test]
    fn loading_is_refused_while_policies_are_disabled() {
        let mut params = Params::default();
        params.policy.enabled = false;
        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: Some("walk".into()),
                path: None,
            }),
        )
        .result_as()
        .unwrap();

        assert!(!result.accepted);
        assert!(result.reason.unwrap().contains("disabled"));
    }

    /// **Resetting a slot nobody overrode is an acceptance with nothing behind it.**
    ///
    /// The report from a board: `policy reset` on an untouched robot still sent it home, reloaded
    /// seven networks and came back to exactly what it was running. The caller asked for a state
    /// and already had it, which is what `robot.setMode` has always called an acceptance.
    #[test]
    fn resetting_an_untouched_slot_queues_nothing() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: Some("walk".into()),
                path: None,
            }),
        )
        .result_as()
        .unwrap();

        assert!(
            result.accepted,
            "asking for the state you have is not an error"
        );
        let reason = result
            .reason
            .expect("an acceptance that did nothing says so");
        assert!(reason.contains("already"), "{reason}");
        assert!(
            intents.take_policy_change().is_none(),
            "and the loop is never told to go home"
        );
    }

    /// The same for the whole-robot reset, which is the one somebody types when they are not sure
    /// what they changed — and therefore the one most often already true.
    #[test]
    fn resetting_everything_on_an_untouched_robot_queues_nothing() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: None,
                path: None,
            }),
        )
        .result_as()
        .unwrap();

        assert!(result.accepted);
        assert!(result.reason.is_some(), "nothing to do, and it says so");
        assert!(intents.take_policy_change().is_none());
    }

    /// One overridden slot is enough to make a whole-robot reset real work. The short-circuit is
    /// an optimisation, and an optimisation that skipped a reset somebody needed would be a bug
    /// that hides the file they are trying to get rid of.
    #[test]
    fn one_override_makes_a_whole_reset_real_work() {
        let mut params = Params::default();
        params
            .policy
            .set_slot(Slot::KickLeft, Some(PathBuf::from("/srv/mine.onnx")));
        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: None,
                path: None,
            }),
        )
        .result_as()
        .unwrap();

        assert!(result.accepted);
        assert!(
            result.reason.is_none(),
            "there is work to do: {:?}",
            result.reason
        );
        // Also the proof that the naming-neither-slot-nor-file shape reaches the loop at all,
        // rather than being caught by one of the refusals above it.
        assert_eq!(
            intents.take_policy_change(),
            Some(intents::PolicyChange::ResetAll)
        );
    }

    /// **A slot that fell back is never "already done".**
    ///
    /// An override that failed at boot was dropped in memory, so the slot reads as
    /// not-overridden and running the default — indistinguishable from a slot nobody touched.
    /// Short-circuiting there would make `policy reset` refuse to clear the one thing it is most
    /// needed for: the error, and the config line still causing it at every boot.
    #[test]
    fn a_slot_that_fell_back_is_never_already_done() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let mut slots = s.policy_slots.load().as_ref().clone();
        slots[0].error = Some("/srv/gone.onnx: No such file".into());
        s.policy_slots.store(Arc::new(slots));

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotLoadPolicy(proto::LoadPolicyParams {
                slot: Some("walk".into()),
                path: None,
            }),
        )
        .result_as()
        .unwrap();

        assert!(result.accepted);
        assert!(
            result.reason.is_none(),
            "clearing the error is the work: {:?}",
            result.reason
        );
        assert!(intents.take_policy_change().is_some());
    }

    /// **The index a client's skill name resolves to must be the index the loop runs.**
    ///
    /// Three lists are derived from the resolved skills — the names `robot.policies` publishes,
    /// the paths handed to `Policy`, and the definitions the controller reads for durations —
    /// and a client's request is routed by *position* in the first. If they ever disagreed in
    /// length or order, asking for one skill would run another, which is the kind of wrong that
    /// looks like a bad policy rather than a bad index.
    ///
    /// They agree because `resolved_skills` drops anything whose path does not resolve, so every
    /// surviving entry contributes exactly one element to each list. This pins that.
    #[test]
    fn every_derived_skill_list_is_the_same_length_and_order() {
        let mut params = Params::default();
        params.policy.skills = vec![
            params::SkillDef {
                name: "polite-bow".into(),
                path: Some(PathBuf::from("/srv/bow.onnx")),
                duration: 4.0,
                chain: false,
                ..Default::default()
            },
            // Switched off, so it must contribute to none of the three.
            params::SkillDef {
                name: "kick_right".into(),
                path: Some(PathBuf::from("none")),
                duration: 0.5,
                chain: false,
                ..Default::default()
            },
        ];
        let resolved = params.policy.resolved();

        let published = PolicyNames::of(&resolved).skills;
        let paths: Vec<_> = resolved
            .skills
            .iter()
            .filter_map(|s| s.resolved_path())
            .collect();

        assert_eq!(
            published,
            vec![
                "roulade".to_string(),
                "kick_left".to_string(),
                "polite-bow".to_string()
            ],
            "kick_right is switched off and roulade keeps its place"
        );
        assert_eq!(paths.len(), published.len(), "one path per published name");
        assert_eq!(
            resolved.skills.len(),
            published.len(),
            "and one definition per path"
        );
    }

    /// **A skill asked for while the policy is not driving is refused, not accepted.**
    ///
    /// The loop drops a skill request unless `enabled` and homed, and said so only in the
    /// journal — so the answer to a client was "accepted" followed by a robot that did nothing.
    /// That is the same silence that made a policy load look broken earlier, and it is worth a
    /// sentence rather than a log line nobody is tailing.
    ///
    /// The message names the pad and nothing else, because nothing else can start the policy:
    /// `robotctl robot` has `init` and `relax` and no `enable`.
    #[test]
    fn a_skill_before_start_is_refused_with_what_to_do() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotDo(proto::DoParams {
                skill: "roulade".into(),
            }),
        )
        .result_as()
        .unwrap();

        assert!(!result.accepted);
        let reason = result.reason.unwrap();
        assert!(reason.contains("Start"), "{reason}");
        assert_eq!(intents.take_skills().skills, 0, "and nothing was queued");
    }

    /// Enabled but still ramping home is its own answer — it resolves on its own in a second,
    /// which "press Start" would send somebody chasing the wrong thing.
    #[test]
    fn a_skill_mid_ramp_says_to_wait() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());
        intents.set_enabled(true);

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotDo(proto::DoParams {
                skill: "roulade".into(),
            }),
        )
        .result_as()
        .unwrap();

        assert!(!result.accepted);
        assert!(result.reason.unwrap().contains("home pose"));
    }

    /// **A reload picks up a skill added since startup.**
    ///
    /// Adding one is a config write, and a robot only has the skills its loop resolved — so
    /// without re-reading the file, `policy add` meant `systemctl restart robotd`, which is a
    /// poor answer to "I want to try a gait".
    #[test]
    fn a_reload_re_reads_the_skills_from_disk() {
        let dir = tempfile::tempdir().unwrap();
        let config = dir.path().join("robotd.toml");
        std::fs::write(&config, "[policy]\n").unwrap();
        assert_eq!(
            params::Params::load(&config, false)
                .unwrap()
                .policy
                .resolved()
                .skills
                .len(),
            3,
            "the built-in three"
        );

        std::fs::write(
            &config,
            "[policy]\n[[policy.skill]]\nname = \"polite-bow\"\npath = \"/srv/bow.onnx\"\nduration = 4.0\n",
        )
        .unwrap();
        let names: Vec<String> = params::Params::load(&config, false)
            .unwrap()
            .policy
            .resolved()
            .skills
            .iter()
            .map(|s| s.name.clone())
            .collect();
        assert!(names.contains(&"polite-bow".to_string()), "{names:?}");
    }

    /// **A live mode switch survives a reload.** `robot.setMode` deliberately does not write
    /// config, so adopting the file's mode would undo a switch as a side effect of adding a
    /// skill — a duck on wheels quietly going back to legs because somebody tried a bow.
    #[test]
    fn a_reload_keeps_the_mode_the_robot_is_in() {
        let mut on_disk = params::PolicyParams::default();
        assert_eq!(on_disk.mode, Mode::Walk, "the file says walk");

        // What the loop does: take the file's `[policy]`, keep the mode it is running.
        let live = Mode::Roller;
        on_disk.mode = live;
        assert_eq!(on_disk.resolved().mode, Mode::Roller);
        assert!(
            on_disk.resolved().walk.ends_with("roller.onnx"),
            "and the roller's own networks with it"
        );
    }

    /// **A reload must not touch anybody's overrides.**
    ///
    /// `Reload` and `ResetAll` both name no slot and no path, and while the intent was a pair of
    /// `Option`s they were the same value — so installing a newer policy set, which ends in a
    /// reload, would have silently thrown away every `robotctl policy load` on the board. Three
    /// things to say needs three things to say them with.
    #[test]
    fn a_reload_is_not_a_reset() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotReloadPolicies,
        )
        .result_as()
        .unwrap();

        assert!(result.accepted, "{:?}", result.reason);
        assert_eq!(
            intents.take_policy_change(),
            Some(intents::PolicyChange::Reload),
            "a reload must be distinguishable from resetting every slot"
        );
    }

    /// And a reload is never short-circuited, because "already loaded" is exactly the answer it
    /// exists to disbelieve: installing a set swaps a symlink underneath unchanged paths, so
    /// every slot still resolves to the same string while the bytes behind it are new.
    #[test]
    fn a_reload_is_queued_even_when_nothing_looks_changed() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        // A robot with no overrides at all — the state `policy reset` would call already done.
        let result: proto::IntentResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotReloadPolicies,
        )
        .result_as()
        .unwrap();

        assert!(result.accepted);
        assert!(result.reason.is_none(), "{:?}", result.reason);
        assert!(intents.take_policy_change().is_some());
    }

    /// `homed` rides the read a client already makes, and it has to *move* — a field that is
    /// always false is as useless as no field, because the thing a caller wants to know is when it
    /// stopped being false. A client that installs a policy triggers a reload, the reload sends
    /// the robot home, and the `robot.do` that follows is refused by its own previous call; this
    /// is what it waits on instead.
    #[test]
    fn robot_policies_publishes_the_flag_robot_do_refuses_on() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let read = |s: &RobotState| -> proto::PoliciesResult {
            dispatch(
                s,
                &intents,
                proto::Id::Number(1),
                &proto::Call::RobotPolicies,
            )
            .result_as()
            .unwrap()
        };

        s.homed.store(false, Ordering::Relaxed);
        assert_eq!(
            read(&s).homed,
            Some(false),
            "a robot on its way home says so, rather than saying nothing"
        );

        s.homed.store(true, Ordering::Relaxed);
        assert_eq!(read(&s).homed, Some(true), "and says when it has arrived");

        // The seat, for the same reason and with the same shape: a client choosing between
        // `robot.init` and `robot.do sit_toggle` has no other way to know which one stands a duck
        // up, and guessing sits a standing one down every other press.
        assert_eq!(read(&s).sitting, Some(false), "a duck on its feet says so");
        s.sitting.store(true, Ordering::Relaxed);
        assert_eq!(
            read(&s).sitting,
            Some(true),
            "and a duck in its seat says so"
        );
    }

    /// `robot.policies` answers for every slot, including the empty ones, and says where each
    /// file came from. A client rendering a table needs the empty rows too — "this robot has no
    /// standing network" is an answer, not a gap.
    #[test]
    fn robot_policies_reports_every_slot_with_its_origin() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::PoliciesResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotPolicies,
        )
        .result_as()
        .unwrap();

        assert_eq!(result.mode, "walk");
        assert!(result.enabled);
        assert_eq!(result.slots.len(), Slot::ALL.len());
        for slot in &result.slots {
            // `stand` is the empty row by default — velstand stands on its own — and an
            // empty slot has no file to have come from anywhere.
            let expected = (slot.slot != "stand").then_some("official");
            assert_eq!(
                slot.origin.as_deref(),
                expected,
                "a default robot runs the release's own set: {slot:?}"
            );
            assert!(!slot.overridden, "{slot:?}");
            assert!(slot.error.is_none(), "{slot:?}");
        }
    }

    /// The three origins, told apart by the path — because the path is made of the answer.
    #[test]
    fn origin_comes_from_where_the_file_lives() {
        use std::path::Path;

        assert_eq!(
            origin_of(&Path::new(params::POLICY_DIR).join("alpha_walking.onnx")),
            "official",
            "the set the robot fetched from our own repo"
        );
        assert_eq!(
            origin_of(
                &Path::new(params::POLICY_LIBRARY)
                    .join("pollen-robotics/microduck-flamingo/main/policy.onnx")
            ),
            "official",
            "and one fetched singly from the same org"
        );
        assert_eq!(
            origin_of(
                &Path::new(params::POLICY_LIBRARY)
                    .join("RemiFabre/microduck-flamingo-cycle/main/policy.onnx")
            ),
            "community",
            "a stranger's, which is the whole point of the label"
        );
        assert_eq!(
            origin_of(Path::new("/home/pierre/my_walking.onnx")),
            "local",
            "and something somebody scp'd, which has no provenance at all"
        );
    }

    /// The library root itself, with no org under it, must not read as official — the org is the
    /// evidence, and a path with none of it is not a claim to anything.
    #[test]
    fn the_bare_library_root_is_not_official() {
        assert_eq!(
            origin_of(std::path::Path::new(params::POLICY_LIBRARY)),
            "local"
        );
    }

    /// An overridden slot must report as such, and a file outside the release is not `official`
    /// — the badge is what the whole origin split rests on, so it cannot be decoration.
    #[test]
    fn an_override_reports_as_local_and_overridden() {
        let mut params = Params::default();
        params
            .policy
            .set_slot(Slot::Walk, Some(PathBuf::from("/srv/mine.onnx")));
        let s = RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let intents = Arc::new(Intents::new());

        let result: proto::PoliciesResult = dispatch(
            &s,
            &intents,
            proto::Id::Number(1),
            &proto::Call::RobotPolicies,
        )
        .result_as()
        .unwrap();

        let walk = result
            .slots
            .iter()
            .find(|s| s.slot == "walk")
            .expect("walk is always reported");
        assert_eq!(walk.origin.as_deref(), Some("local"));
        assert!(walk.overridden);
        assert_eq!(walk.path.as_deref(), Some("/srv/mine.onnx"));
    }

    /// The other unhealthy states *are* evidence about the release, so they must not be
    /// degraded — otherwise auto-rollback stops working for the cases it exists for.
    #[test]
    fn a_broken_control_loop_is_not_degraded() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        s.ticks.store(1, Ordering::Relaxed);
        s.consecutive_errors
            .store(s.max_consecutive_errors, Ordering::Relaxed);

        let health = s.health();
        assert!(!health.healthy);
        assert!(!health.degraded, "this must still roll back");
    }

    /// Before any read is attempted there is nothing to blame, so the plain starting-up
    /// message is still the honest one.
    #[test]
    fn health_says_merely_starting_before_the_first_read_fails() {
        let s = RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        );
        let reason = s.health().reason.unwrap();
        assert!(reason.contains("not completed a cycle"), "{reason}");
    }

    /// A robot whose bus never answers must still shut down promptly. Waiting forever is
    /// correct; ignoring `systemctl stop` while doing it is not.
    #[tokio::test(start_paused = true)]
    async fn waiting_for_the_bus_still_honours_shutdown() {
        let io = FakeIo::at(DEFAULT_POSITION).failing_reads(u32::MAX);

        let s = Arc::new(RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe(&mut io, loop_state, Duration::from_millis(2)).await;
        });

        // Let it fail at least once, so shutdown lands mid-wait rather than before the start.
        for _ in 0..10_000 {
            if s.startup_bus_failures.load(Ordering::Relaxed) > 0 {
                break;
            }
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        assert!(s.startup_bus_failures.load(Ordering::Relaxed) > 0);

        s.shutdown.store(true, Ordering::Relaxed);
        handle
            .await
            .expect("the loop must exit when asked, even with no bus");
        assert_eq!(
            s.ticks.load(Ordering::Relaxed),
            0,
            "nothing should have been commanded without a successful read"
        );
    }

    /// `control_loop` takes its IO by value, which makes the fake unreachable afterwards.
    /// This borrows instead so a test can inspect what was written.
    async fn control_loop_probe<T: RobotIo>(io: &mut T, state: Arc<RobotState>, period: Duration) {
        control_loop_probe_with(io, state, Arc::new(Intents::new()), period).await
    }

    /// As above, with the intents the caller wants to drive — for the tests that need to press
    /// Start.
    async fn control_loop_probe_with<T: RobotIo>(
        io: &mut T,
        state: Arc<RobotState>,
        intents: Arc<Intents>,
        period: Duration,
    ) {
        struct Borrowed<'a, T>(&'a mut T);
        impl<T: RobotIo> RobotIo for Borrowed<'_, T> {
            fn read(&mut self) -> duck_control::io::Result<duck_control::Sensors> {
                self.0.read()
            }
            fn write(&mut self, t: &duck_control::JointTargets) -> duck_control::io::Result<()> {
                self.0.write(t)
            }
            fn set_gain(&mut self, kp: u16) -> duck_control::io::Result<()> {
                self.0.set_gain(kp)
            }
            fn set_torque(&mut self, on: bool) -> duck_control::io::Result<()> {
                self.0.set_torque(on)
            }
            fn reboot(&mut self, id: u8) -> duck_control::io::Result<()> {
                self.0.reboot(id)
            }
            fn slow_sensors(&mut self) -> duck_control::io::Result<duck_control::SlowSensors> {
                self.0.slow_sensors()
            }
        }
        control_loop(
            Borrowed(io),
            state,
            intents,
            Params::default(),
            PathBuf::from("/nonexistent/robotd.toml"),
            period,
            noop_poweroff(),
        )
        .await
    }

    /// **A restart must not move the robot**, and that is the invariant the old "never touch torque"
    /// rule existed to protect. It is unchanged: the loop reads, publishes and holds, and asks for no
    /// torque at all until someone enables the policy.
    ///
    /// `torque: None` is the assertion — not `Some(false)`. Nothing wrote to those registers, so an
    /// update that restarts `robotd` mid-stand leaves the servos exactly as they were.
    #[tokio::test]
    async fn a_restart_asks_for_no_torque() {
        let io = FakeIo::at(DEFAULT_POSITION).frozen();
        let s = Arc::new(RobotState::new(
            &Params::default(),
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe(&mut io, loop_state, Duration::from_millis(2)).await;
            tx.send((io.torque, io.torque_writes)).unwrap();
        });

        while s.ticks.load(Ordering::Relaxed) < 5 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        let (torque, writes) = rx.recv().unwrap();
        assert_eq!(torque, None, "the loop powered the joints on its own");
        assert_eq!(writes, 0, "torque was written {writes} times at startup");
        assert!(!s.homed.load(Ordering::Relaxed));
    }

    /// Enabling a policy that is not there must not power the joints either.
    ///
    /// `robot.enable` means "enable the policy", so bringing the robot up to run one that is disabled
    /// or would not load is work towards nothing — and on a release whose bundle is broken it would
    /// stand the robot up and then hold it there, which reads as working. A robot that should stand
    /// without a policy is what `robotd init` is for.
    #[tokio::test]
    async fn enabling_without_a_policy_leaves_the_joints_limp() {
        let io = FakeIo::at(DEFAULT_POSITION).frozen();
        let mut params = Params::default();
        params.policy.enabled = false;
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        intents.set_enabled(true);

        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let loop_intents = Arc::clone(&intents);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe_with(&mut io, loop_state, loop_intents, Duration::from_millis(2))
                .await;
            tx.send(io.torque).unwrap();
        });

        while s.ticks.load(Ordering::Relaxed) < 5 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        assert_eq!(rx.recv().unwrap(), None, "powered up with no policy to run");
        assert!(!s.homed.load(Ordering::Relaxed));
    }

    /// **`robot.init` powers the joints and ramps, with no policy anywhere.**
    ///
    /// This is the path CI could not reach before: `enable` requires a loaded policy, and there is no
    /// ONNX Runtime here. `init` deliberately does not, because standing up is a reasonable thing to
    /// ask of a robot with no walking network — which also makes the whole bring-up testable.
    #[tokio::test]
    async fn robot_init_powers_the_joints_and_ramps_home() {
        let mut resting = DEFAULT_POSITION;
        resting[0] = DEFAULT_POSITION[0] + 0.4;
        // `frozen`, so reported positions do not chase the targets: the ramp has to be driven by the
        // clock rather than by the robot appearing to arrive.
        let io = FakeIo::at(resting).frozen();

        let mut params = Params::default();
        params.policy.enabled = false;
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        intents.request_init();

        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let loop_intents = Arc::clone(&intents);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe_with(&mut io, loop_state, loop_intents, Duration::from_millis(2))
                .await;
            tx.send((io.torque, io.torque_writes, io.last_written))
                .unwrap();
        });

        while s.ticks.load(Ordering::Relaxed) < 5 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        let (torque, writes, written) = rx.recv().unwrap();
        assert_eq!(torque, Some(true), "init did not power the joints");
        assert_eq!(writes, 1, "torque written {writes} times, not once");

        // Mid-ramp: commanded somewhere between where it was and home, not either end. The ramp
        // being real is the point — a jump straight to home is the lurch it exists to avoid.
        let written = written.expect("the loop must command something").positions;
        let (from, to) = (resting[0], DEFAULT_POSITION[0]);
        assert!(
            written[0] < from && written[0] > to,
            "commanded {} outside the ramp {from}..{to}",
            written[0]
        );
    }

    /// **`robot.relax` cuts power and goes back to the start**, so the next bring-up ramps from
    /// wherever the robot ended up rather than assuming it is still standing at home.
    #[tokio::test]
    async fn robot_relax_cuts_power_and_returns_to_limp() {
        let io = FakeIo::at(DEFAULT_POSITION).frozen();
        let mut params = Params::default();
        params.policy.enabled = false;
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        intents.request_init();

        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let loop_intents = Arc::clone(&intents);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe_with(&mut io, loop_state, loop_intents, Duration::from_millis(2))
                .await;
            tx.send((io.torque, io.torque_writes)).unwrap();
        });

        // Let the init land, then let go.
        while s.ticks.load(Ordering::Relaxed) < 3 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        let ticks_at_relax = s.ticks.load(Ordering::Relaxed);
        intents.request_relax();
        while s.ticks.load(Ordering::Relaxed) < ticks_at_relax + 3 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();

        let (torque, writes) = rx.recv().unwrap();
        assert_eq!(torque, Some(false), "relax left the joints powered");
        assert_eq!(writes, 2, "expected one on and one off, got {writes}");
        assert!(
            !s.homed.load(Ordering::Relaxed),
            "still reporting homed after relax"
        );
    }

    /// **`robot.rebootMotors` cuts torque, reboots the named servos and returns to limp.**
    #[tokio::test]
    async fn robot_reboot_motors_reboots_the_named_servos_and_returns_to_limp() {
        let io = FakeIo::at(DEFAULT_POSITION).frozen();
        let mut params = Params::default();
        params.policy.enabled = false;
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        intents.request_init();

        let (tx, rx) = std::sync::mpsc::channel();
        let loop_state = Arc::clone(&s);
        let loop_intents = Arc::clone(&intents);
        let handle = tokio::spawn(async move {
            let mut io = io;
            control_loop_probe_with(&mut io, loop_state, loop_intents, Duration::from_millis(2))
                .await;
            tx.send((io.torque, io.reboots.clone(), io.last_gain))
                .unwrap();
        });
        while s.ticks.load(Ordering::Relaxed) < 3 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        let at = s.ticks.load(Ordering::Relaxed);
        intents.request_reboot_motors(vec![7]);
        while s.ticks.load(Ordering::Relaxed) < at + 4 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
        let (torque, reboots, last_gain) = rx.recv().unwrap();
        assert_eq!(
            torque,
            Some(false),
            "the joints must be unpowered after a reboot"
        );
        assert_eq!(reboots, vec![7], "only the named servo is rebooted");
        assert_eq!(
            last_gain,
            Some(params.policy.gain),
            "the gain is written again after the reboot"
        );
        assert!(
            !s.homed.load(Ordering::Relaxed),
            "still reporting homed after a reboot"
        );
        assert!(
            !intents.snapshot().enabled,
            "a reboot must stop the policy asking to drive"
        );
    }

    /// Relaxing clears `enabled` too. Otherwise the very next tick sees a robot that was asked to
    /// drive, brings it back up, and the robot someone just let go of stands up again.
    #[test]
    fn relaxing_stops_the_policy_asking_to_drive() {
        let intents = Intents::new();
        intents.set_enabled(true);
        intents.request_relax();
        assert!(!intents.snapshot().enabled);
        assert_eq!(
            intents.take_power_request(),
            Some(intents::PowerRequest::Relax)
        );
        // Taken once: a bus transaction per joint is not something to repeat every tick.
        assert_eq!(intents.take_power_request(), None);
    }

    /// The last request wins. Asking to stand up and then to let go within one tick must not stand
    /// the robot up.
    #[test]
    fn the_later_power_request_replaces_the_earlier_one() {
        let intents = Intents::new();
        intents.request_init();
        intents.request_relax();
        assert_eq!(
            intents.take_power_request(),
            Some(intents::PowerRequest::Relax)
        );
    }

    /// The ramp itself, which is the part that decides whether a robot stands up or snaps.
    ///
    /// Tested directly because the loop cannot reach it in CI: bringing up requires a loaded policy,
    /// and there is no ONNX Runtime here. What runs on the board is this arithmetic plus one
    /// `set_torque`.
    #[test]
    fn the_home_ramp_starts_where_the_robot_is_and_ends_at_home() {
        let mut resting = DEFAULT_POSITION;
        resting[0] = DEFAULT_POSITION[0] + 0.5;
        let since = Instant::now();
        let bringup = Bringup::Homing {
            from: resting,
            since,
        };

        // At the start it commands where the robot already is: no step, no lurch.
        let first = bringup.homing_target(since).expect("ramping");
        assert_eq!(first, resting);

        // Halfway is halfway, per joint.
        let mid = bringup
            .homing_target(since + HOME_RAMP / 2)
            .expect("still ramping");
        assert!(
            (mid[0] - (resting[0] + DEFAULT_POSITION[0]) / 2.0).abs() < 1e-6,
            "{}",
            mid[0]
        );

        // And it ends — `None` is what promotes the state to `Ready`, so a ramp that never
        // finished would leave the policy permanently locked out.
        assert!(bringup.homing_target(since + HOME_RAMP).is_none());
        assert!(
            bringup
                .homing_target(since + HOME_RAMP + Duration::from_secs(1))
                .is_none()
        );

        // Neither other state ramps anything.
        assert!(Bringup::Limp.homing_target(since).is_none());
        assert!(Bringup::Ready.homing_target(since).is_none());
    }

    /// A bus a test can take down and bring back, for a request that has to arrive on a blind tick.
    struct Flaky {
        inner: FakeIo,
        down: Arc<AtomicBool>,
    }
    impl RobotIo for Flaky {
        fn read(&mut self) -> duck_control::io::Result<duck_control::Sensors> {
            if self.down.load(Ordering::Relaxed) {
                return Err(duck_control::io::IoError::Simulated);
            }
            self.inner.read()
        }
        fn write(&mut self, t: &duck_control::JointTargets) -> duck_control::io::Result<()> {
            self.inner.write(t)
        }
        fn set_gain(&mut self, kp: u16) -> duck_control::io::Result<()> {
            self.inner.set_gain(kp)
        }
        fn set_torque(&mut self, on: bool) -> duck_control::io::Result<()> {
            self.inner.set_torque(on)
        }
        fn reboot(&mut self, id: u8) -> duck_control::io::Result<()> {
            self.inner.reboot(id)
        }
        fn slow_sensors(&mut self) -> duck_control::io::Result<duck_control::SlowSensors> {
            self.inner.slow_sensors()
        }
        fn imu_stale(&self) -> duck_control::io::ImuStale {
            self.inner.imu_stale()
        }
        fn imu_ready(&self) -> bool {
            self.inner.imu_ready()
        }
    }

    async fn until(what: impl Fn() -> bool, deadline: Duration, or: &str) {
        let started = Instant::now();
        while !what() {
            assert!(started.elapsed() < deadline, "{or}");
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
    }

    /// **A mode switch and a policy change cannot both be in flight.** The guard existed one way:
    /// a change is refused while a switch is in flight, because the switch is about to rebuild
    /// everything the change was derived from. The other way was open. A switch accepted while
    /// a load was still on its thread went home, swapped in the other mode's bundle, and then the
    /// load landed and put the old mode's params, networks and slot report back, with
    /// `robot.mode` still reporting the new one. On a robot a load is most of a second, which is
    /// a long time to be holding D-pad up in.
    ///
    /// With no runtime here the load lands within a tick, so the window is the gap between the
    /// thread starting and the loop polling it. Several tries, so that main trips it and the fix
    /// never does. The check after each is the invariant itself: `robot.mode` and the walk slot
    /// name the same mode.
    #[tokio::test]
    async fn a_mode_switch_is_not_undone_by_a_policy_load_that_lands_after_it() {
        let mut params = Params::default();
        // The load has to land for the bug to show, and there is no runtime here to load with.
        params.policy.enabled = false;
        let s = Arc::new(RobotState::new(
            &params,
            std::path::Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        let handle = tokio::spawn(control_loop(
            FakeIo::at(DEFAULT_POSITION).frozen(),
            Arc::clone(&s),
            Arc::clone(&intents),
            params,
            PathBuf::from("/test/robotd.toml"),
            Duration::from_millis(2),
            noop_poweroff(),
        ));

        until(
            || s.ticks.load(Ordering::Relaxed) >= 5,
            Duration::from_secs(2),
            "no ticks",
        )
        .await;
        intents.request_init();
        until(
            || s.homed.load(Ordering::Relaxed),
            HOME_RAMP + Duration::from_secs(2),
            "init never reached home",
        )
        .await;

        let walk_slot = |s: &RobotState| {
            s.policy_slots
                .load()
                .iter()
                .find(|slot| slot.slot == "walk")
                .and_then(|slot| slot.path.clone())
                .unwrap_or_default()
        };
        for attempt in 0..5 {
            let mode = mode_of(s.mode.load(Ordering::Relaxed));
            let target = if mode == Mode::Roller {
                Mode::Walk
            } else {
                Mode::Roller
            };

            intents.request_policy_change(intents::PolicyChange::Slot {
                slot: params::Slot::KickLeft,
                path: None,
            });
            // Taken on the next tick, which starts its load. The switch lands on the tick after.
            let at = s.ticks.load(Ordering::Relaxed);
            until(
                || s.ticks.load(Ordering::Relaxed) > at,
                Duration::from_secs(2),
                "stalled",
            )
            .await;
            intents.request_mode_switch(mode_code(target));

            // A switch that was accepted starts a ramp; give it and the load time to finish.
            let at = s.ticks.load(Ordering::Relaxed);
            until(
                || s.ticks.load(Ordering::Relaxed) >= at + 10,
                Duration::from_secs(2),
                "stalled",
            )
            .await;
            if !s.homed.load(Ordering::Relaxed) {
                tokio::time::sleep(HOME_RAMP + Duration::from_millis(300)).await;
            }

            let mode = mode_of(s.mode.load(Ordering::Relaxed));
            let walk = walk_slot(&s);
            assert_eq!(
                mode == Mode::Roller,
                walk.ends_with("roller.onnx"),
                "attempt {attempt}: robot.mode says {mode:?} and the walk slot is {walk}"
            );
        }

        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
    }

    /// A switch that lands on a tick with no sample must wait for one, not vanish.
    ///
    /// It used to arm `mode_change` and do nothing else, because homing needs a pose to ramp
    /// from. Nothing ever looked at `mode_change` again until the robot next homed for some
    /// other reason, and every later `robot.setMode` was refused as "already in flight". One
    /// dropped read during a held D-pad, and the mode could not be changed again without
    /// `robot.init` or a restart.
    #[tokio::test]
    async fn a_mode_switch_that_arrives_on_a_blind_tick_is_not_lost() {
        let down = Arc::new(AtomicBool::new(false));
        let io = Flaky {
            inner: FakeIo::at(DEFAULT_POSITION),
            down: Arc::clone(&down),
        };
        let s = Arc::new(state());
        let intents = Arc::new(Intents::new());
        let handle = tokio::spawn({
            let s = Arc::clone(&s);
            let intents = Arc::clone(&intents);
            async move {
                let mut io = io;
                control_loop_probe_with(&mut io, s, intents, Duration::from_millis(2)).await;
            }
        });

        // Up and at home, which is the state a switch ramps from.
        until(
            || s.ticks.load(Ordering::Relaxed) >= 5,
            Duration::from_secs(2),
            "no ticks",
        )
        .await;
        intents.request_init();
        until(
            || s.homed.load(Ordering::Relaxed),
            HOME_RAMP + Duration::from_secs(2),
            "init never reached home",
        )
        .await;

        // The bus goes away for longer than the coast, so the loop is blind.
        down.store(true, Ordering::Relaxed);
        until(
            || s.consecutive_errors.load(Ordering::Relaxed) > COAST_TICKS + 1,
            Duration::from_secs(2),
            "the loop never went blind",
        )
        .await;

        // The switch arrives now, and sits through a few blind ticks.
        intents.request_mode_switch(mode_code(Mode::Roller));
        let at = s.ticks.load(Ordering::Relaxed);
        until(
            || s.ticks.load(Ordering::Relaxed) >= at + 3,
            Duration::from_secs(2),
            "stalled",
        )
        .await;

        // The bus comes back. The switch must complete from here.
        down.store(false, Ordering::Relaxed);
        until(
            || mode_of(s.mode.load(Ordering::Relaxed)) == Mode::Roller,
            HOME_RAMP + Duration::from_secs(2),
            "a switch that arrived on a blind tick was lost, and the mode never changed",
        )
        .await;

        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
    }

    /// A limp robot has no gait to protect and no home to ramp to, so the swap is immediate and
    /// the robot stays limp.
    ///
    /// It used to go `Homing` from `Limp`, which is a ramp written to servos nobody powered, and
    /// then `Ready` — the state that means "torque on, at home" — without a torque write. The
    /// next Start then found `Ready` rather than `Limp`, so the bring-up that turns torque on
    /// never ran, and the policy drove a robot that could not move.
    #[tokio::test]
    async fn a_mode_switch_on_a_limp_robot_swaps_the_policies_and_leaves_it_limp() {
        let io = FakeIo::at(DEFAULT_POSITION).frozen();
        let s = Arc::new(state());
        let intents = Arc::new(Intents::new());
        let (tx, rx) = std::sync::mpsc::channel();
        let handle = tokio::spawn({
            let s = Arc::clone(&s);
            let intents = Arc::clone(&intents);
            async move {
                let mut io = io;
                control_loop_probe_with(&mut io, s, intents, Duration::from_millis(2)).await;
                tx.send(io.torque).unwrap();
            }
        });
        until(
            || s.ticks.load(Ordering::Relaxed) >= 5,
            Duration::from_secs(2),
            "no ticks",
        )
        .await;

        intents.request_mode_switch(mode_code(Mode::Roller));
        until(
            || mode_of(s.mode.load(Ordering::Relaxed)) == Mode::Roller,
            HOME_RAMP + Duration::from_secs(2),
            "the mode never changed",
        )
        .await;
        // Long enough that a ramp, if one was started, has finished and promoted the state.
        tokio::time::sleep(HOME_RAMP + Duration::from_millis(200)).await;
        assert!(
            !s.homed.load(Ordering::Relaxed),
            "a limp robot was promoted to Ready by a mode switch, with no torque written"
        );

        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
        assert_eq!(
            rx.recv().unwrap(),
            None,
            "a mode switch must not touch torque"
        );
    }

    /// A robot on its way down is not switched. Homing from inside the sit would stand it back
    /// up at gain, and then the sit would cut the torque out from under it — #159 by a third door,
    /// after `robot.init` and the enable-driven bring-up.
    ///
    /// The sit itself needs the sitstand network, so this drives the sibling path CI can reach:
    /// no policy, so `robot.shutdown` powers off at once. The gate is the same one.
    #[tokio::test]
    async fn a_mode_switch_after_power_off_is_refused() {
        let io = FakeIo::at(DEFAULT_POSITION).frozen();
        let s = Arc::new(state());
        let intents = Arc::new(Intents::new());
        let handle = tokio::spawn({
            let s = Arc::clone(&s);
            let intents = Arc::clone(&intents);
            async move {
                let mut io = io;
                control_loop_probe_with(&mut io, s, intents, Duration::from_millis(2)).await;
            }
        });
        until(
            || s.ticks.load(Ordering::Relaxed) >= 5,
            Duration::from_secs(2),
            "no ticks",
        )
        .await;
        intents.request_init();
        until(
            || s.homed.load(Ordering::Relaxed),
            HOME_RAMP + Duration::from_secs(2),
            "init never reached home",
        )
        .await;

        intents.request_shutdown();
        let at = s.ticks.load(Ordering::Relaxed);
        until(
            || s.ticks.load(Ordering::Relaxed) >= at + 3,
            Duration::from_secs(2),
            "stalled",
        )
        .await;

        intents.request_mode_switch(mode_code(Mode::Roller));
        tokio::time::sleep(HOME_RAMP + Duration::from_millis(500)).await;
        assert_eq!(
            mode_of(s.mode.load(Ordering::Relaxed)),
            Mode::Walk,
            "a mode switch went through on a robot that was powering off"
        );

        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
    }

    /// A switch that was *already waiting* when the robot went down is dropped too.
    ///
    /// The request site only sees the requests that arrive after the shutdown. This one arrives
    /// before it: the switch arms and starts its ramp, and the `robot.shutdown` that follows
    /// cannot sit — `can_sit` wants `Bringup::Ready` and the robot is mid-ramp — so it cuts
    /// torque and powers off, leaving `Limp` with `powered_off` set. The `Limp` arm then took
    /// that as "nothing is moving, swap now" and ran the blocking policy load on a robot on its
    /// way out.
    #[tokio::test]
    async fn a_mode_switch_waiting_when_the_robot_goes_down_is_dropped() {
        let io = FakeIo::at(DEFAULT_POSITION).frozen();
        let s = Arc::new(state());
        let intents = Arc::new(Intents::new());
        let handle = tokio::spawn({
            let s = Arc::clone(&s);
            let intents = Arc::clone(&intents);
            async move {
                let mut io = io;
                control_loop_probe_with(&mut io, s, intents, Duration::from_millis(2)).await;
            }
        });
        until(
            || s.ticks.load(Ordering::Relaxed) >= 5,
            Duration::from_secs(2),
            "no ticks",
        )
        .await;
        intents.request_init();
        until(
            || s.homed.load(Ordering::Relaxed),
            HOME_RAMP + Duration::from_secs(2),
            "init never reached home",
        )
        .await;

        // The switch goes first, and is still ramping a few ticks later: `HOME_RAMP` is seconds
        // and the tick is milliseconds.
        intents.request_mode_switch(mode_code(Mode::Roller));
        let at = s.ticks.load(Ordering::Relaxed);
        until(
            || s.ticks.load(Ordering::Relaxed) >= at + 3,
            Duration::from_secs(2),
            "stalled",
        )
        .await;

        // Mid-ramp, so this powers off rather than sitting.
        intents.request_shutdown();
        tokio::time::sleep(HOME_RAMP + Duration::from_millis(500)).await;
        assert_eq!(
            mode_of(s.mode.load(Ordering::Relaxed)),
            Mode::Walk,
            "a mode switch that was waiting when the robot powered off went through anyway"
        );

        s.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
    }

    /// `1e400` on the wire parses as infinity. Folded into the EMA it is permanent — nothing
    /// finite climbs back out — and with the safety layer refusing non-finite targets, one bad
    /// `robot.move` would freeze the robot on its hold pose until reboot. Dropped instead.
    #[test]
    fn a_non_finite_command_does_not_poison_the_filter() {
        let mut ema = 0.5;
        slew(&mut ema, f64::INFINITY, 0.3);
        slew(&mut ema, f64::NEG_INFINITY, 0.3);
        slew(&mut ema, f64::NAN, 0.3);
        assert_eq!(ema, 0.5, "non-finite targets are dropped, not folded in");

        // And the filter still works afterwards: the next real command slews as always.
        slew(&mut ema, 1.0, 0.3);
        assert!((ema - 0.65).abs() < 1e-12, "{}", ema);
    }
    #[test]
    fn custom_only_missing_export_disables_walk_without_stock_fallback() {
        let mut policy = params::PolicyParams {
            custom_only: true,
            walk: Some("/nonexistent/selftrained/policy.onnx".into()),
            ..Default::default()
        };
        let mut errors = SlotErrors::default();
        drop_unloadable_overrides_with(&mut policy, &mut errors, |_| Ok(()));
        assert!(!policy.enabled);
        assert_eq!(
            policy.walk.as_deref(),
            Some(std::path::Path::new("/nonexistent/selftrained/policy.onnx"))
        );
    }
    #[test]
    fn custom_only_missing_optional_export_disables_that_slot() {
        let path = std::path::PathBuf::from(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../policies/walk/policy.onnx"
        ));
        let mut policy = params::PolicyParams {
            custom_only: true,
            walk: Some(path.clone()),
            stand: Some("/nonexistent/getup.onnx".into()),
            ..Default::default()
        };
        let mut errors = SlotErrors::default();
        drop_unloadable_overrides_with(&mut policy, &mut errors, |_| Ok(()));
        assert!(policy.enabled);
        assert_eq!(policy.walk, Some(path));
        assert_eq!(policy.stand, Some("none".into()));
    }
}

#[cfg(test)]
mod feetech_r9_tests;

#[cfg(test)]
mod feetech_recovery_tests;

#[cfg(test)]
mod stability_tests;

#[cfg(test)]
mod controller_wiring_tests {
    use super::*;
    use duck_control::controller::{Command as CtrlCommand, Controller as CtrlTrait, Gains, Mode as CtrlMode, State as CtrlState};

    struct SharedIo<T: RobotIo>(Arc<std::sync::Mutex<T>>, Arc<AtomicBool>, Arc<std::sync::Mutex<Vec<(Instant, [f64; NUM_JOINTS])>>>);

    /// Test-only read-only view of robotd's published state slot, performing the same
    /// seqlock read `duckctrl.StateReader` does — what a lockstep client actually sees.
    struct StateProbe {
        base: *mut u8,
    }
    impl StateProbe {
        fn open(path: &str) -> Self {
            use std::os::fd::AsRawFd;
            let file = std::fs::File::open(path).expect("state shm exists");
            let len = std::mem::size_of::<shm::StateRegion>();
            let base = unsafe {
                libc::mmap(
                    std::ptr::null_mut(),
                    len,
                    libc::PROT_READ,
                    libc::MAP_SHARED,
                    file.as_raw_fd(),
                    0,
                )
            };
            assert_ne!(base, libc::MAP_FAILED);
            Self {
                base: base.cast::<u8>(),
            }
        }
        fn read(&self) -> shm::StatePayload {
            let slot = std::mem::offset_of!(shm::StateRegion, slot);
            let payload_at = slot + std::mem::offset_of!(shm::StateSlot, payload);
            let seq_at = self.base.wrapping_add(slot).cast::<AtomicU64>();
            for _ in 0..64 {
                let before = unsafe { (*seq_at).load(Ordering::Acquire) };
                if before == 0 || before % 2 == 1 {
                    continue;
                }
                std::sync::atomic::fence(Ordering::Acquire);
                let payload = unsafe {
                    std::ptr::read_unaligned(self.base.wrapping_add(payload_at).cast::<shm::StatePayload>())
                };
                std::sync::atomic::fence(Ordering::Acquire);
                let after = unsafe { (*seq_at).load(Ordering::Acquire) };
                if before == after {
                    return payload;
                }
            }
            panic!("state seqlock never settled");
        }
    }
    impl Drop for StateProbe {
        fn drop(&mut self) {
            unsafe {
                libc::munmap(
                    self.base.cast::<libc::c_void>(),
                    std::mem::size_of::<shm::StateRegion>(),
                );
            }
        }
    }

    impl<T: RobotIo> RobotIo for SharedIo<T> {
        fn read(&mut self) -> duck_control::io::Result<duck_control::Sensors> {
            self.0.lock().unwrap().read()
        }
        fn write(&mut self, targets: &duck_control::io::JointTargets) -> duck_control::io::Result<()> {
            self.0.lock().unwrap().write(targets)?;
            self.2.lock().unwrap().push((Instant::now(), targets.positions));
            Ok(())
        }
        fn set_gain(&mut self, kp: u16) -> duck_control::io::Result<()> {
            self.0.lock().unwrap().set_gain(kp)
        }
        fn read_joint_gains(&mut self) -> duck_control::io::Result<[Gains; NUM_JOINTS]> {
            if self.1.swap(false, Ordering::SeqCst) { return Err(duck_control::io::IoError::Simulated); }
            self.0.lock().unwrap().read_joint_gains()
        }
        fn set_joint_gains(&mut self, gains: &[Gains; NUM_JOINTS]) -> duck_control::io::Result<()> {
            self.0.lock().unwrap().set_joint_gains(gains)
        }
        fn restore_joint_gains(&mut self) -> duck_control::io::Result<()> {
            self.0.lock().unwrap().restore_joint_gains()
        }
        fn confirmed_joint_gains(&self) -> Option<[Gains; NUM_JOINTS]> {
            self.0.lock().unwrap().confirmed_joint_gains()
        }
        fn initial_confirmed_torque(&self) -> Option<bool> {
            self.0.lock().unwrap().initial_confirmed_torque()
        }
        fn set_torque(&mut self, on: bool) -> duck_control::io::Result<()> {
            self.0.lock().unwrap().set_torque(on)
        }
        fn reboot(&mut self, id: u8) -> duck_control::io::Result<()> {
            self.0.lock().unwrap().reboot(id)
        }
        fn slow_sensors(&mut self) -> duck_control::io::Result<duck_control::SlowSensors> {
            self.0.lock().unwrap().slow_sensors()
        }
        fn imu_ready(&self) -> bool {
            self.0.lock().unwrap().imu_ready()
        }
        fn last_transmitted_targets(&self) -> Option<[f64; NUM_JOINTS]> {
            self.0.lock().unwrap().last_transmitted_targets()
        }
        fn last_written_targets(&self) -> Option<[f64; NUM_JOINTS]> {
            self.0.lock().unwrap().last_written_targets()
        }
    }

    /// Models a partial bus: the torque-off broadcast reaches no servo, so nothing is
    /// confirmed and `Safety::confirmed_torque()` becomes `None` while the ramp
    /// bookkeeping still believes the robot is ready.
    struct TorqueOffFailIo {
        inner: FakeIo,
        fail: Arc<AtomicBool>,
    }
    impl RobotIo for TorqueOffFailIo {
        fn read(&mut self) -> duck_control::io::Result<duck_control::Sensors> {
            self.inner.read()
        }
        fn write(&mut self, targets: &duck_control::io::JointTargets) -> duck_control::io::Result<()> {
            self.inner.write(targets)
        }
        fn set_gain(&mut self, kp: u16) -> duck_control::io::Result<()> {
            self.inner.set_gain(kp)
        }
        fn set_torque(&mut self, on: bool) -> duck_control::io::Result<()> {
            if !on && self.fail.load(Ordering::SeqCst) {
                return Err(duck_control::io::IoError::Simulated);
            }
            self.inner.set_torque(on)
        }
        fn read_joint_gains(&mut self) -> duck_control::io::Result<[Gains; NUM_JOINTS]> {
            self.inner.read_joint_gains()
        }
        fn set_joint_gains(&mut self, gains: &[Gains; NUM_JOINTS]) -> duck_control::io::Result<()> {
            self.inner.set_joint_gains(gains)
        }
        fn restore_joint_gains(&mut self) -> duck_control::io::Result<()> {
            self.inner.restore_joint_gains()
        }
        fn confirmed_joint_gains(&self) -> Option<[Gains; NUM_JOINTS]> {
            self.inner.confirmed_joint_gains()
        }
        fn initial_confirmed_torque(&self) -> Option<bool> {
            self.inner.initial_confirmed_torque()
        }
        fn reboot(&mut self, id: u8) -> duck_control::io::Result<()> {
            self.inner.reboot(id)
        }
        fn slow_sensors(&mut self) -> duck_control::io::Result<duck_control::SlowSensors> {
            self.inner.slow_sensors()
        }
        fn imu_ready(&self) -> bool {
            self.inner.imu_ready()
        }
    }

    /// A backend with a 4096-count encoder: the goals it accepts are physical floats, the
    /// goals it reports are those rounded to counts. Every HD-1910 joint behaves this way.
    struct QuantizedIo {
        inner: FakeIo,
        written: Option<[f64; NUM_JOINTS]>,
        transmitted: Option<[f64; NUM_JOINTS]>,
    }
    const ENCODER_COUNT_RAD: f64 = std::f64::consts::TAU / 4096.0;
    impl QuantizedIo {
        fn at(positions: [f64; NUM_JOINTS]) -> Self {
            Self {
                inner: FakeIo::at(positions),
                written: None,
                transmitted: None,
            }
        }
    }
    impl RobotIo for QuantizedIo {
        fn read(&mut self) -> duck_control::io::Result<duck_control::Sensors> {
            self.inner.read()
        }
        fn write(&mut self, targets: &duck_control::io::JointTargets) -> duck_control::io::Result<()> {
            self.inner.write(targets)?;
            self.written = Some(targets.positions);
            self.transmitted = Some(
                targets
                    .positions
                    .map(|p| (p / ENCODER_COUNT_RAD).round() * ENCODER_COUNT_RAD),
            );
            Ok(())
        }
        fn last_transmitted_targets(&self) -> Option<[f64; NUM_JOINTS]> {
            self.transmitted
        }
        fn last_written_targets(&self) -> Option<[f64; NUM_JOINTS]> {
            self.written
        }
        fn set_gain(&mut self, kp: u16) -> duck_control::io::Result<()> {
            self.inner.set_gain(kp)
        }
        fn set_torque(&mut self, on: bool) -> duck_control::io::Result<()> {
            self.inner.set_torque(on)
        }
        fn read_joint_gains(&mut self) -> duck_control::io::Result<[Gains; NUM_JOINTS]> {
            self.inner.read_joint_gains()
        }
        fn set_joint_gains(&mut self, gains: &[Gains; NUM_JOINTS]) -> duck_control::io::Result<()> {
            self.inner.set_joint_gains(gains)
        }
        fn restore_joint_gains(&mut self) -> duck_control::io::Result<()> {
            self.inner.restore_joint_gains()
        }
        fn confirmed_joint_gains(&self) -> Option<[Gains; NUM_JOINTS]> {
            self.inner.confirmed_joint_gains()
        }
        fn initial_confirmed_torque(&self) -> Option<bool> {
            self.inner.initial_confirmed_torque()
        }
        fn reboot(&mut self, id: u8) -> duck_control::io::Result<()> {
            self.inner.reboot(id)
        }
        fn slow_sensors(&mut self) -> duck_control::io::Result<duck_control::SlowSensors> {
            self.inner.slow_sensors()
        }
        fn imu_ready(&self) -> bool {
            self.inner.imu_ready()
        }
    }

    struct FixedJointTarget {
        target: f64,
        mouth_target: f64,
        kp: u8,
    }

    impl CtrlTrait for FixedJointTarget {
        fn step(&mut self, state: &CtrlState) -> Result<CtrlCommand, String> {
            let mut cmd = CtrlCommand::measured(state).ok_or("bad state")?;
            cmd.joints[0].position_rad = self.target;
            cmd.joints[0].gains.kp = self.kp;
            cmd.joints[duck_control::model::MOUTH_INDEX].position_rad = self.mouth_target;
            cmd.joints[duck_control::model::MOUTH_INDEX].gains.kp = self.kp;
            Ok(cmd)
        }
    }

    #[tokio::test]
    async fn builtin_inference_is_50_hz_in_a_100_hz_fake_io_loop() {
        let mut params = Params::default();
        params.control.hz = 100;
        params.audio.enabled = false;
        params.policy.walk = Some(PathBuf::from(concat!(env!("CARGO_MANIFEST_DIR"), "/../policies/walk/policy.onnx")));
        params.policy.stand = Some("none".into());
        params.policy.sitstand = Some("none".into());
        params.policy.ground_pick = Some("none".into());
        params.policy.kick_left = Some("none".into());
        params.policy.kick_right = Some("none".into());
        params.policy.roulade = Some("none".into());
        params.policy.skills.clear();
        let state = Arc::new(RobotState::new(&params, Path::new("/test/robotd.toml"), false, false));
        let intents = Arc::new(Intents::new());
        let task = tokio::spawn(control_loop(FakeIo::at(DEFAULT_POSITION), state.clone(), intents.clone(),
            params, PathBuf::from("/nonexistent/robotd.toml"), Duration::from_millis(10), Arc::new(|| {})));
        intents.request_init();
        let deadline = Instant::now() + HOME_RAMP + Duration::from_secs(3);
        while !state.homed.load(Ordering::Relaxed) && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        assert!(state.homed.load(Ordering::Relaxed));
        assert!(state.policy_error.load().is_none(), "builtin policy failed to load: {:?}", state.policy_error.load());
        intents.set_enabled(true);
        tokio::time::sleep(Duration::from_millis(100)).await;
        let started = Instant::now();
        let before = state.policy_inferences.load(Ordering::Relaxed);
        tokio::time::sleep(Duration::from_secs(2)).await;
        let count = state.policy_inferences.load(Ordering::Relaxed) - before;
        let elapsed = started.elapsed().as_secs_f64();
        state.shutdown.store(true, Ordering::Relaxed);
        task.await.unwrap();
        let hz = count as f64 / elapsed;
        eprintln!("builtin inference cadence: {count} successes / {elapsed:.6}s = {hz:.4} Hz");
        assert!((hz - 50.0).abs() <= 1.0, "{count} successful builtin inferences in {elapsed}s: {hz} Hz");
    }

    struct GainFailureIo { io: FakeIo, failure: Arc<AtomicU64> }
    impl RobotIo for GainFailureIo {
        fn read(&mut self) -> duck_control::io::Result<duck_control::Sensors> { self.io.read() }
        fn write(&mut self, t: &duck_control::io::JointTargets) -> duck_control::io::Result<()> { self.io.write(t) }
        fn set_gain(&mut self, p: u16) -> duck_control::io::Result<()> { self.io.set_gain(p) }
        fn set_torque(&mut self, on: bool) -> duck_control::io::Result<()> { self.io.set_torque(on) }
        fn read_joint_gains(&mut self) -> duck_control::io::Result<[Gains; NUM_JOINTS]> { self.io.read_joint_gains() }
        fn set_joint_gains(&mut self, gains: &[Gains; NUM_JOINTS]) -> duck_control::io::Result<()> {
            if self.failure.load(Ordering::SeqCst) == 1 {
                self.failure.store(proto::clock::monotonic_ns(), Ordering::SeqCst);
                return Err(duck_control::io::IoError::Simulated);
            }
            self.io.set_joint_gains(gains)
        }
        fn restore_joint_gains(&mut self) -> duck_control::io::Result<()> { self.io.restore_joint_gains() }
        fn confirmed_joint_gains(&self) -> Option<[Gains; NUM_JOINTS]> { self.io.confirmed_joint_gains() }
        fn initial_confirmed_torque(&self) -> Option<bool> { self.io.initial_confirmed_torque() }
        fn imu_ready(&self) -> bool { self.io.imu_ready() }
        fn reboot(&mut self, id: u8) -> duck_control::io::Result<()> { self.io.reboot(id) }
        fn slow_sensors(&mut self) -> duck_control::io::Result<duck_control::SlowSensors> { self.io.slow_sensors() }
    }
    #[tokio::test]
    async fn failed_gain_confirmation_does_not_advance_applied_record() {
        let mut params = Params::default();
        params.policy.enabled = false;
        params.audio.enabled = false;
        let state = Arc::new(RobotState::new(&params, Path::new("/test/robotd.toml"), false, false));
        let intents = Arc::new(Intents::new());
        let failure = Arc::new(AtomicU64::new(0));
        let task = tokio::spawn(control_loop(GainFailureIo { io: FakeIo::at(DEFAULT_POSITION), failure: failure.clone() }, state.clone(), intents.clone(), params, PathBuf::from("/nonexistent"), Duration::from_millis(10), Arc::new(|| {})));
        intents.request_init();
        let deadline = Instant::now() + HOME_RAMP + Duration::from_secs(2);
        while !state.homed.load(Ordering::Relaxed) && Instant::now() < deadline { tokio::time::sleep(Duration::from_millis(10)).await; }
        assert!(state.homed.load(Ordering::Relaxed));
        state.controller_plane.set_mode(controller_host::ModeRequest::Custom {
            mode: CtrlMode::External, controller: Box::new(FixedJointTarget { target: 0.6, mouth_target: 0.0, kp: 8 }),
            owned_mask: controller_host::ALL_JOINTS_MASK, max_rate_rad_s: Some(5.0),
        }).await.unwrap();
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("failure.bin");
        assert!(state.controller_plane.recorder_start(proto::ControllerRecorderStartParams { path: path.to_string_lossy().into_owned(), capacity: Some(256) }).await.accepted);
        tokio::time::sleep(Duration::from_millis(40)).await;
        failure.store(1, Ordering::SeqCst);
        tokio::time::sleep(Duration::from_millis(80)).await;
        assert!(state.controller_plane.recorder_stop().await.accepted);
        let failed_at = failure.load(Ordering::SeqCst);
        state.shutdown.store(true, Ordering::Relaxed);
        task.await.unwrap();
        assert!(failed_at > 1);
        let bytes = std::fs::read(path).unwrap();
        let records: Vec<recorder::Record> = bytes[32..].chunks_exact(std::mem::size_of::<recorder::Record>())
            .map(|row| unsafe { std::ptr::read_unaligned(row.as_ptr().cast()) }).collect();
        let failed = records.iter().filter(|r| r.t_read_ns <= failed_at).last().unwrap();
        assert!(failed.command.t_apply_ns < failed_at, "failed gain tick advanced apply time");
        assert_ne!(failed.command.flags & command_outcome::FAILED, 0);
        assert_eq!(failed.command.flags & command_outcome::TRANSMITTED, 0);
        assert!(failed.command.applied_tick < failed.tick);
    }

    #[tokio::test]
    async fn rejected_replacement_preserves_external_controller_and_gains() {
        let mut params = Params::default();
        params.policy.enabled = false;
        params.audio.enabled = false;
        let state = Arc::new(RobotState::new(&params, Path::new("/test/robotd.toml"), false, false));
        let intents = Arc::new(Intents::new());
        let io = Arc::new(std::sync::Mutex::new(FakeIo::at(DEFAULT_POSITION)));
        let fail = Arc::new(AtomicBool::new(false));
        let handle = tokio::spawn(control_loop(SharedIo(Arc::clone(&io), Arc::clone(&fail), Arc::new(std::sync::Mutex::new(Vec::new()))), Arc::clone(&state), Arc::clone(&intents), params, PathBuf::from("/nonexistent/robotd.toml"), Duration::from_millis(5), Arc::new(|| {})));
        intents.request_init();
        let deadline = Instant::now() + HOME_RAMP + Duration::from_secs(2);
        while !state.homed.load(Ordering::Relaxed) && Instant::now() < deadline { tokio::time::sleep(Duration::from_millis(10)).await; }
        assert!(state.homed.load(Ordering::Relaxed));
        state.controller_plane.set_mode(controller_host::ModeRequest::Custom {
            mode: CtrlMode::External, controller: Box::new(FixedJointTarget { target: 0.6, mouth_target: 0.0, kp: 8 }),
            owned_mask: controller_host::ALL_JOINTS_MASK, max_rate_rad_s: Some(5.0),
        }).await.unwrap();
        tokio::time::sleep(Duration::from_millis(150)).await;
        assert!((io.lock().unwrap().last_written.unwrap().positions[0] - 0.6).abs() < 1e-6);
        fail.store(true, Ordering::SeqCst);
        let rejected = state.controller_plane.set_mode(controller_host::ModeRequest::External { max_rate_rad_s: Some(5.0), sync_mode: None }).await;
        assert!(rejected.is_err());
        tokio::time::sleep(Duration::from_millis(50)).await;
        assert_eq!(state.controller_plane.status().mode, CtrlMode::External);
        let guard = io.lock().unwrap();
        assert!((guard.last_written.unwrap().positions[0] - 0.6).abs() < 1e-6);
        assert_eq!(guard.last_joint_gains.unwrap()[0].kp, 8);
        drop(guard);
        state.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
    }

    #[tokio::test]
    async fn custom_controller_handoff_overlay_guard_stop_relax_and_gain_restore() {
        let mut params = Params::default();
        params.policy.enabled = false;
        params.audio.enabled = false;
        let state = Arc::new(RobotState::new(
            &params,
            Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        let io = Arc::new(std::sync::Mutex::new(FakeIo::at(DEFAULT_POSITION)));
        let handle = tokio::spawn(control_loop(
            SharedIo(Arc::clone(&io), Arc::new(AtomicBool::new(false)), Arc::new(std::sync::Mutex::new(Vec::new()))),
            Arc::clone(&state),
            Arc::clone(&intents),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(5),
            Arc::new(|| {}),
        ));

        // Wait for initial ticks.
        let deadline = Instant::now() + Duration::from_secs(2);
        while state.ticks.load(Ordering::Relaxed) < 3 && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }

        // Selecting Hold or External while Limp MUST fail and MUST NOT enable torque.
        assert!(state.controller_plane.set_mode(controller_host::ModeRequest::Hold).await.is_err());
        assert_eq!(io.lock().unwrap().torque, None, "mode selection must never enable torque");

        // Bring robot up via robot.init -> Ready.
        intents.request_init();
        let deadline = Instant::now() + HOME_RAMP + Duration::from_secs(2);
        while !state.homed.load(Ordering::Relaxed) && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        assert!(state.homed.load(Ordering::Relaxed));
        assert_eq!(io.lock().unwrap().torque, Some(true));

        // Request mouth overlay open=1.0; it must NOT overwrite externally owned mouth joint.
        intents.set_mouth(1.0);
        let custom_mouth = 0.22;
        let status = state
            .controller_plane
            .set_mode(controller_host::ModeRequest::Custom {
                mode: CtrlMode::External,
                controller: Box::new(FixedJointTarget {
                    target: 0.6,
                    mouth_target: custom_mouth,
                    kp: 12,
                }),
                owned_mask: controller_host::ALL_JOINTS_MASK,
                max_rate_rad_s: Some(5.0),
            })
            .await
            .expect("custom mode should enter when ready");
        assert_eq!(status.mode, CtrlMode::External);

        // Wait a few ticks for slew toward 0.6 and custom gain kp=12 to apply.
        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline {
            let cur = io.lock().unwrap().last_written.map(|t| t.positions);
            if let Some(pos) = cur
                && (pos[0] - 0.6).abs() < 1e-6
            {
                break;
            }
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        {
            let guard = io.lock().unwrap();
            let pos = guard.last_written.unwrap().positions;
            assert!((pos[0] - 0.6).abs() < 1e-6, "joint 0 reached custom target: {}", pos[0]);
            assert!(
                (pos[duck_control::model::MOUTH_INDEX] - custom_mouth).abs() < 1e-6,
                "mouth overlay must not overwrite externally owned joint: {}",
                pos[duck_control::model::MOUTH_INDEX]
            );
            assert_eq!(guard.last_joint_gains.unwrap()[0].kp, 12);
        }

        // robot.stop preempts External -> Hold.
        intents.stop();
        let deadline = Instant::now() + Duration::from_secs(1);
        while state.controller_plane.status().mode != CtrlMode::Hold && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        assert_eq!(state.controller_plane.status().mode, CtrlMode::Hold);

        // Returning to BuiltinPolicy restores normal gains.
        let status = state
            .controller_plane
            .set_mode(controller_host::ModeRequest::BuiltinPolicy)
            .await
            .expect("exit to builtin should restore gains");
        assert_eq!(status.mode, CtrlMode::BuiltinPolicy);
        assert_eq!(
            io.lock().unwrap().last_joint_gains.unwrap()[0].kp,
            duck_control::deployment::firmware_p()
        );

        // Re-enter External and verify robot.relax preempts -> Limp & torque off.
        state
            .controller_plane
            .set_mode(controller_host::ModeRequest::Custom {
                mode: CtrlMode::External,
                controller: Box::new(FixedJointTarget {
                    target: 0.4,
                    mouth_target: custom_mouth,
                    kp: 14,
                }),
                owned_mask: controller_host::ALL_JOINTS_MASK,
                max_rate_rad_s: None,
            })
            .await
            .unwrap();
        intents.request_relax();
        let deadline = Instant::now() + Duration::from_secs(1);
        while state.controller_plane.status().mode != CtrlMode::Limp && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(5)).await;
        }
        assert_eq!(state.controller_plane.status().mode, CtrlMode::Limp);
        assert_eq!(io.lock().unwrap().torque, Some(false));

        state.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
    }

    #[tokio::test]
    async fn custom_exit_ramps_from_last_written_goal() {
        let mut params = Params::default();
        params.policy.enabled = false;
        params.audio.enabled = false;
        let state = Arc::new(RobotState::new(&params, Path::new("/test/robotd.toml"), false, false));
        let intents = Arc::new(Intents::new());
        let io = Arc::new(std::sync::Mutex::new(FakeIo::at(DEFAULT_POSITION)));
        let writes = Arc::new(std::sync::Mutex::new(Vec::new()));
        let handle = tokio::spawn(control_loop(SharedIo(Arc::clone(&io), Arc::new(AtomicBool::new(false)), Arc::clone(&writes)), Arc::clone(&state), Arc::clone(&intents), params, PathBuf::from("/nonexistent/robotd.toml"), Duration::from_millis(5), Arc::new(|| {})));
        intents.request_init();
        let deadline = Instant::now() + HOME_RAMP + Duration::from_secs(2);
        while !state.homed.load(Ordering::Relaxed) && Instant::now() < deadline { tokio::time::sleep(Duration::from_millis(10)).await; }
        assert!(state.homed.load(Ordering::Relaxed));
        state.controller_plane.set_mode(controller_host::ModeRequest::Custom {
            mode: CtrlMode::External, controller: Box::new(FixedJointTarget { target: 0.6, mouth_target: 0.0, kp: 8 }),
            owned_mask: controller_host::ALL_JOINTS_MASK, max_rate_rad_s: Some(5.0),
        }).await.unwrap();
        tokio::time::sleep(Duration::from_millis(150)).await;
        let before = io.lock().unwrap().last_written.unwrap().positions[0];
        assert!((before - 0.6).abs() < 1e-6);
        let anchor = *writes.lock().unwrap().last().unwrap();
        writes.lock().unwrap().clear();
        state.controller_plane.set_mode(controller_host::ModeRequest::BuiltinPolicy).await.unwrap();
        tokio::time::sleep(Duration::from_millis(40)).await;
        let samples = writes.lock().unwrap().clone();
        assert!(!samples.is_empty());
        for ((ta, a), (tb, b)) in std::iter::once(anchor).chain(samples.iter().copied()).zip(samples.iter().copied()) {
            let dt = duck_control::controller::bounded_dt(tb.duration_since(ta)).as_secs_f64();
            // Timestamp at the write rather than tick entry: allow 0.1 mrad for
            // the read-to-write latency difference of this fake-IO tick.
            assert!((a[0]-b[0]).abs() <= 0.5 * dt + 0.0001, "unbounded handback: {} -> {} in {dt}s", a[0], b[0]);
        }
        state.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
    }

    #[tokio::test]
    async fn custom_fall_captures_measured_pose_and_restores_gains() {
        let mut params = Params::default();
        params.policy.enabled = false;
        params.audio.enabled = false;
        params.safety.fall_debounce_ms = 20;
        let state = Arc::new(RobotState::new(
            &params,
            Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let mut states = state.state_tx.subscribe();
        let intents = Arc::new(Intents::new());
        let io = Arc::new(std::sync::Mutex::new(FakeIo::at(DEFAULT_POSITION)));
        let handle = tokio::spawn(control_loop(
            SharedIo(Arc::clone(&io), Arc::new(AtomicBool::new(false)), Arc::new(std::sync::Mutex::new(Vec::new()))),
            Arc::clone(&state),
            Arc::clone(&intents),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(5),
            Arc::new(|| {}),
        ));

        intents.request_init();
        let deadline = Instant::now() + HOME_RAMP + Duration::from_secs(2);
        while !state.homed.load(Ordering::Relaxed) && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }

        state
            .controller_plane
            .set_mode(controller_host::ModeRequest::Custom {
                mode: CtrlMode::External,
                controller: Box::new(FixedJointTarget {
                    target: 0.5,
                    mouth_target: 0.0,
                    kp: 15,
                }),
                owned_mask: controller_host::ALL_JOINTS_MASK,
                max_rate_rad_s: Some(2.5),
            })
            .await
            .unwrap();

        // 0.5 rad at 2.5 rad/s needs 200 ms, independent of the 200 Hz test loop.
        tokio::time::sleep(Duration::from_millis(260)).await;
        let measured_before = io.lock().unwrap().last_written.unwrap().positions[0];
        assert!((measured_before - 0.5).abs() < 1e-6);
        assert_eq!(io.lock().unwrap().last_joint_gains.unwrap()[0].kp, 15);
        // Tip the IMU over to trigger fall detection.
        io.lock().unwrap().set_imu(duck_control::ImuData {
            gravity: [0.0, 0.0, 0.0],
            ..Default::default()
        });
        let mut saw_fall_limit = false;
        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline {
            if let Ok(Ok(frame)) =
                tokio::time::timeout(Duration::from_millis(100), states.recv()).await
                && frame.movement.limited_by.iter().any(|l| l == "fall")
            {
                saw_fall_limit = true;
                break;
            }
        }
        assert!(saw_fall_limit, "custom mode must report fall limit when robot falls");
        tokio::time::sleep(Duration::from_millis(50)).await;
        let guard = io.lock().unwrap();
        assert!((guard.last_written.unwrap().positions[0] - measured_before).abs() < 0.01, "fall must hold measured pose, not stale HOME");
        assert_eq!(guard.last_joint_gains.unwrap()[0].kp, duck_control::deployment::firmware_p());
        drop(guard);

        state.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
    }

    #[tokio::test]
    async fn shm_external_latest_wins_conflict_expiry_and_lockstep() {
        use std::os::fd::AsRawFd;

        let mut params = Params::default();
        params.policy.enabled = false;
        params.audio.enabled = false;
        let state = Arc::new(RobotState::new(
            &params,
            Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        let io = Arc::new(std::sync::Mutex::new(FakeIo::at(DEFAULT_POSITION)));
        let handle = tokio::spawn(control_loop(
            SharedIo(Arc::clone(&io), Arc::new(AtomicBool::new(false)), Arc::new(std::sync::Mutex::new(Vec::new()))),
            Arc::clone(&state),
            Arc::clone(&intents),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(5),
            Arc::new(|| {}),
        ));

        intents.request_init();
        let deadline = Instant::now() + HOME_RAMP + Duration::from_secs(2);
        while !state.homed.load(Ordering::Relaxed) && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }

        // Verify state SHM is publishing live ticks.
        let layout = state.controller_plane.layout();
        assert_eq!(layout.abi_version, shm::SHM_ABI_VERSION);
        assert_eq!(layout.state_size, std::mem::size_of::<shm::StateRegion>() as u32);
        assert_eq!(layout.cmd_size, std::mem::size_of::<shm::CmdRegion>() as u32);
        assert_eq!(layout.joint_count, NUM_JOINTS as u32);
        assert!(Path::new(&layout.state_path).exists());

        // Claim joint 0 (latest-wins, ttl=40 ticks, max_age=3 ticks).
        let claim = state
            .controller_plane
            .claim(proto::ControllerClaimParams {
                mask: 0b1,
                ttl_ms: 800,
                command_max_age_ms: Some(60),
                timestamp_max_age_ms: None,
                sync_mode: Some("latest".into()),
                lockstep_deadline_us: None,
            })
            .await;
        assert!(claim.result.accepted, "{:?}", claim.result);
        let tok_hex = claim.result.token.clone().unwrap();
        let tok = shm::decode_token(&tok_hex).unwrap();
        let lease_gen = claim.result.lease_generation.unwrap();
        let cmd_fd = claim.cmd_fd.expect("expected command memfd");

        // Overlapping claim must be denied.
        let conflict = state
            .controller_plane
            .claim(proto::ControllerClaimParams {
                mask: 0b11,
                ttl_ms: 800,
                command_max_age_ms: Some(60),
                timestamp_max_age_ms: None,
                sync_mode: None,
                lockstep_deadline_us: None,
            })
            .await;
        assert!(!conflict.result.accepted);
        assert!(conflict.cmd_fd.is_none());

        // Enter External mode.
        let mode_st = state
            .controller_plane
            .set_mode(controller_host::ModeRequest::External {
                max_rate_rad_s: Some(10.0),
                sync_mode: None,
            })
            .await
            .unwrap();
        assert_eq!(mode_st.mode, CtrlMode::External);
        assert_eq!(mode_st.owned_mask, 0b1);

        // Map command memfd and write target = 0.35, kp = 11 for joint 0.
        let len = std::mem::size_of::<shm::CmdRegion>();
        let mapped = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                len,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                cmd_fd.as_raw_fd(),
                0,
            )
        };
        assert_ne!(mapped, libc::MAP_FAILED);
        let region = mapped.cast::<shm::CmdRegion>();
        let write_cmd = |seq_num: u64, target_tick: u64, pos0: f64, kp0: u8| unsafe {
            let mut payload = shm::CmdPayload {
                command_seq: seq_num,
                lease_generation: lease_gen,
                target_tick,
                t_client_ns: proto::clock::monotonic_ns().max(1),
                mask: 0b1,
                flags: 0,
                token: tok,
                positions_rad: DEFAULT_POSITION,
                kp: [5; 16],
                kd: [0; 16],
                torque_limit: [1000; 16],
                reserved: [0; 1],
            };
            payload.positions_rad[0] = pos0;
            payload.kp[0] = kp0;
            let s = &*std::ptr::addr_of!((*region).slot.seq);
            let cur = s.load(Ordering::Relaxed);
            s.store(cur.wrapping_add(1), Ordering::Release);
            std::sync::atomic::fence(Ordering::Release);
            std::ptr::write_volatile(std::ptr::addr_of_mut!((*region).slot.payload), payload);
            std::sync::atomic::fence(Ordering::Release);
            s.store(cur.wrapping_add(2), Ordering::Release);
        };

        for seq in 1..=6u64 {
            write_cmd(seq, 0, 0.35, 11);
            tokio::time::sleep(Duration::from_millis(8)).await;
        }
        {
            let guard = io.lock().unwrap();
            assert!(
                (guard.last_written.unwrap().positions[0] - 0.35).abs() < 1e-6,
                "joint 0 should track external SHM target: {:?}",
                guard.last_written.unwrap().positions[0]
            );
            assert_eq!(guard.last_joint_gains.unwrap()[0].kp, 11);
        }

        // Let the lease expire (40 ticks * 5ms = 200ms) -> writing after expiry must be ignored,
        // and joint 0 stays held at measured pose 0.35.
        tokio::time::sleep(Duration::from_millis(320)).await;
        write_cmd(100, 0, -0.5, 15);
        tokio::time::sleep(Duration::from_millis(40)).await;
        {
            let guard = io.lock().unwrap();
            assert!(
                (guard.last_written.unwrap().positions[0] - 0.35).abs() < 1e-6,
                "expired lease must hold measured pose, not apply new write: {}",
                guard.last_written.unwrap().positions[0]
            );
        }
        unsafe { libc::munmap(mapped, len) };

        // Lockstep mode: claim with lockstep deadline=2000us, verify missing deadline never stalls loop.
        let lockstep_claim = state
            .controller_plane
            .claim(proto::ControllerClaimParams {
                mask: 0b10,
                ttl_ms: 800,
                command_max_age_ms: Some(40),
                timestamp_max_age_ms: None,
                sync_mode: Some("lockstep".into()),
                lockstep_deadline_us: Some(2000),
            })
            .await;
        assert!(lockstep_claim.result.accepted);
        let ticks_before = state.ticks.load(Ordering::Relaxed);
        tokio::time::sleep(Duration::from_millis(60)).await;
        let ticks_after = state.ticks.load(Ordering::Relaxed);
        assert!(
            ticks_after >= ticks_before + 5,
            "lockstep deadline miss must not stall safety loop ({ticks_before} -> {ticks_after})"
        );

        state.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
    }


    /// A lockstep client reads the published tick and writes the frame *for that tick*.
    /// The state for tick T must therefore be visible before the loop waits for T's
    /// command: publishing only after the apply advertised tick T-1 for the whole wait
    /// window, so every conforming frame was rejected forever.
    ///
    /// The client runs on its own OS thread, as a real external process does: a client
    /// sharing robotd's executor thread could never answer inside the tick at all.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn lockstep_applies_a_frame_written_for_the_published_tick() {
        use std::os::fd::AsRawFd;

        let mut params = Params::default();
        params.policy.enabled = false;
        params.audio.enabled = false;
        let state = Arc::new(RobotState::new(
            &params,
            Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        let io = Arc::new(std::sync::Mutex::new(FakeIo::at(DEFAULT_POSITION)));
        let handle = tokio::spawn(control_loop(
            SharedIo(
                Arc::clone(&io),
                Arc::new(AtomicBool::new(false)),
                Arc::new(std::sync::Mutex::new(Vec::new())),
            ),
            Arc::clone(&state),
            Arc::clone(&intents),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(5),
            Arc::new(|| {}),
        ));

        intents.request_init();
        let deadline = Instant::now() + HOME_RAMP + Duration::from_secs(2);
        while !state.homed.load(Ordering::Relaxed) && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        assert!(state.homed.load(Ordering::Relaxed));

        let layout = state.controller_plane.layout();
        let claim = state
            .controller_plane
            .claim(proto::ControllerClaimParams {
                mask: 0b1,
                ttl_ms: 8000,
                command_max_age_ms: Some(400),
                timestamp_max_age_ms: None,
                sync_mode: Some("lockstep".into()),
                lockstep_deadline_us: Some(4000),
            })
            .await;
        assert!(claim.result.accepted, "{:?}", claim.result);
        let tok = shm::decode_token(claim.result.token.as_deref().unwrap()).unwrap();
        let lease_gen = claim.result.lease_generation.unwrap();
        let cmd_fd = claim.cmd_fd.expect("expected command memfd");
        let mode = state
            .controller_plane
            .set_mode(controller_host::ModeRequest::External {
                max_rate_rad_s: Some(10.0),
                sync_mode: None,
            })
            .await
            .unwrap();
        assert_eq!(mode.mode, CtrlMode::External);

        struct Feed {
            attempts: u64,
            accepted: u64,
            sensor_first: u64,
            wait_deltas: Vec<u64>,
            ticks_before: u64,
            ticks_after: u64,
            missed_before: u64,
            missed_after: u64,
        }

        let ticks = Arc::clone(&state);
        let path = layout.state_path.clone();
        let feed = std::thread::spawn(move || {
            let len = std::mem::size_of::<shm::CmdRegion>();
            let mapped = unsafe {
                libc::mmap(
                    std::ptr::null_mut(),
                    len,
                    libc::PROT_READ | libc::PROT_WRITE,
                    libc::MAP_SHARED,
                    cmd_fd.as_raw_fd(),
                    0,
                )
            };
            assert_ne!(mapped, libc::MAP_FAILED);
            let region = mapped.cast::<shm::CmdRegion>();
            let write_cmd = |seq_num: u64, target_tick: u64| unsafe {
                let payload = shm::CmdPayload {
                    command_seq: seq_num,
                    lease_generation: lease_gen,
                    target_tick,
                    t_client_ns: proto::clock::monotonic_ns().max(1),
                    mask: 0b1,
                    flags: 0,
                    token: tok,
                    positions_rad: [0.35; NUM_JOINTS],
                    kp: [11; 16],
                    kd: [0; 16],
                    torque_limit: [1000; 16],
                    reserved: [0; 1],
                };
                let s = &*std::ptr::addr_of!((*region).slot.seq);
                let cur = s.load(Ordering::Relaxed);
                s.store(cur.wrapping_add(1), Ordering::Release);
                std::sync::atomic::fence(Ordering::Release);
                std::ptr::write_volatile(std::ptr::addr_of_mut!((*region).slot.payload), payload);
                std::sync::atomic::fence(Ordering::Release);
                s.store(cur.wrapping_add(2), Ordering::Release);
            };

            let probe = StateProbe::open(&path);
            let mut out = Feed {
                attempts: 0,
                accepted: 0,
                sensor_first: 0,
                wait_deltas: Vec::new(),
                ticks_before: ticks.ticks.load(Ordering::Relaxed),
                ticks_after: 0,
                missed_before: ticks.missed.load(Ordering::Relaxed),
                missed_after: 0,
            };
            let mut seq = 0u64;
            let mut fed_tick = 0u64;
            // The sensor-stage publication is the one whose carried outcome is NOT this
            // tick's: the loop cannot have applied a command for a tick before it waited
            // for it. Its twin with `applied_tick == tick` is the post-apply publication.
            let mut pre: Option<(u64, u64)> = None; // (tick, t_publish_ns)
            let mut applied_seen = 0u64;
            let until = Instant::now() + Duration::from_millis(250);
            while Instant::now() < until {
                let frame = probe.read();
                if frame.tick == 0 {
                    std::hint::spin_loop();
                    continue;
                }
                if frame.command.applied_tick == frame.tick {
                    if frame.tick != applied_seen {
                        applied_seen = frame.tick;
                        // A tick whose command was the lease's was applied at kp 11; a
                        // rejected tick falls back to the captured hold at firmware P.
                        if frame.confirmed_kp[0] == 11 {
                            out.accepted += 1;
                        }
                    }
                    if let Some((tick, pre_ns)) = pre.take() {
                        if tick == frame.tick {
                            out.wait_deltas.push(frame.t_publish_ns.saturating_sub(pre_ns));
                        }
                    }
                } else {
                    if pre.map(|(tick, _)| tick) != Some(frame.tick) {
                        out.sensor_first += 1;
                        pre = Some((frame.tick, frame.t_publish_ns));
                    }
                    if frame.tick != fed_tick {
                        fed_tick = frame.tick;
                        seq += 1;
                        write_cmd(seq, frame.tick);
                        out.attempts += 1;
                    }
                }
                std::hint::spin_loop();
            }
            unsafe { libc::munmap(mapped, len) };
            out.ticks_after = ticks.ticks.load(Ordering::Relaxed);
            out.missed_after = ticks.missed.load(Ordering::Relaxed);
            out
        });
        let feed = tokio::task::spawn_blocking(move || feed.join().expect("feed thread"))
            .await
            .unwrap();

        assert!(
            feed.attempts >= 20,
            "client never saw advancing ticks: {} attempts",
            feed.attempts
        );
        assert!(
            feed.sensor_first >= 10,
            "only {} sensor-stage publications were observed: the tick is not published before the lockstep wait",
            feed.sensor_first
        );
        assert!(
            feed.accepted * 10 >= feed.attempts * 8,
            "lockstep frames were rejected: {}/{} ticks carried the lease's command for the tick they targeted",
            feed.accepted,
            feed.attempts
        );
        assert!(
            feed.wait_deltas.len() >= 10,
            "too few complete publication pairs to measure the wait: {}",
            feed.wait_deltas.len()
        );
        let mut sorted = feed.wait_deltas.clone();
        sorted.sort_unstable();
        let median = sorted[sorted.len() / 2];
        assert!(
            median < 1_500_000,
            "median wait+apply {median} ns is most of the 4000 us lockstep budget: the wait is not returning when the frame arrives"
        );
        assert!(
            feed.ticks_after >= feed.ticks_before + 40,
            "lockstep wait stalled the motor loop: {} ticks in 250 ms at a 5 ms period",
            feed.ticks_after - feed.ticks_before
        );
        assert_eq!(
            feed.missed_after, feed.missed_before,
            "lockstep wait cost the loop a deadline"
        );
        {
            let guard = io.lock().unwrap();
            assert!(
                (guard.last_written.unwrap().positions[0] - 0.35).abs() < 1e-6,
                "joint 0 should track the lockstep target: {:?}",
                guard.last_written.unwrap().positions[0]
            );
            assert_eq!(guard.last_joint_gains.unwrap()[0].kp, 11);
        }

        state.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
    }



    /// `robot.relax` whose torque-off is not confirmed must cancel the ramp and publish
    /// unknown torque rather than finishing HOME to `Ready` with a servo still stiff, and
    /// the next `robot.init` must energise the robot instead of ramping with every write
    /// suppressed.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn relax_with_unconfirmed_torque_reports_unknown_and_init_re_enables() {
        let mut params = Params::default();
        params.policy.enabled = false;
        params.audio.enabled = false;
        let state = Arc::new(RobotState::new(
            &params,
            Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        let fail = Arc::new(AtomicBool::new(false));
        let io = Arc::new(std::sync::Mutex::new(TorqueOffFailIo {
            inner: FakeIo::at(DEFAULT_POSITION),
            fail: Arc::clone(&fail),
        }));
        let handle = tokio::spawn(control_loop(
            SharedIo(
                Arc::clone(&io),
                Arc::new(AtomicBool::new(false)),
                Arc::new(std::sync::Mutex::new(Vec::new())),
            ),
            Arc::clone(&state),
            Arc::clone(&intents),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(10),
            Arc::new(|| {}),
        ));

        intents.request_init();
        let deadline = Instant::now() + HOME_RAMP + Duration::from_secs(2);
        while !state.homed.load(Ordering::Relaxed) && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        assert!(state.homed.load(Ordering::Relaxed));

        let layout = state.controller_plane.layout();
        let probe = StateProbe::open(&layout.state_path);
        assert_ne!(probe.read().flags & shm::STATE_FLAG_TORQUE_ON, 0);

        // The bus drops: the torque-off is not confirmed.
        fail.store(true, Ordering::SeqCst);
        intents.request_relax();
        tokio::time::sleep(HOME_RAMP + Duration::from_millis(400)).await;
        let frame = probe.read();
        assert!(
            frame.flags & shm::STATE_FLAG_TORQUE_UNKNOWN != 0,
            "unconfirmed torque-off must be published as unknown: flags {:#x}",
            frame.flags
        );
        assert_eq!(frame.active_mode, 5 /* mode_to_u8(Mode::Unknown) */);
        assert!(
            frame.flags & shm::STATE_FLAG_READY == 0,
            "a ramp may not finish to Ready while torque is unconfirmed"
        );
        assert!(!state.homed.load(Ordering::Relaxed));

        // `robot.init` is the recovery: it must re-enable torque, not ramp behind a
        // suppressed write path for two seconds.
        fail.store(false, Ordering::SeqCst);
        intents.request_init();
        let deadline = Instant::now() + HOME_RAMP + Duration::from_secs(2);
        while !state.homed.load(Ordering::Relaxed) && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        assert!(
            state.homed.load(Ordering::Relaxed),
            "robot.init from unconfirmed torque never brought the robot up"
        );
        let frame = probe.read();
        assert_ne!(frame.flags & shm::STATE_FLAG_TORQUE_ON, 0);
        assert_eq!(frame.flags & shm::STATE_FLAG_TORQUE_UNKNOWN, 0);
        let guard = io.lock().unwrap();
        assert_eq!(guard.inner.torque, Some(true));
        assert!(
            guard.inner.torque_writes >= 2,
            "init must issue a real torque-on write, not only ramp"
        );
        drop(guard);

        state.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
    }



    /// A builtin handback whose per-tick step is smaller than one HD-1910 encoder count must
    /// still make progress. Anchored to the rounded wire goal it moves zero counts forever:
    /// at 100 Hz the default half-count reservation alone consumed the whole step.
    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn handback_accumulates_a_sub_count_step_to_the_builtin_target() {
        use std::os::fd::AsRawFd;

        let mut params = Params::default();
        params.policy.enabled = false;
        params.audio.enabled = false;
        params.safety.handback_rate_rad_s = 0.05;
        let state = Arc::new(RobotState::new(
            &params,
            Path::new("/test/robotd.toml"),
            false,
            false,
        ));
        let intents = Arc::new(Intents::new());
        let io = Arc::new(std::sync::Mutex::new(QuantizedIo::at(DEFAULT_POSITION)));
        let handle = tokio::spawn(control_loop(
            SharedIo(
                Arc::clone(&io),
                Arc::new(AtomicBool::new(false)),
                Arc::new(std::sync::Mutex::new(Vec::new())),
            ),
            Arc::clone(&state),
            Arc::clone(&intents),
            params,
            PathBuf::from("/nonexistent/robotd.toml"),
            Duration::from_millis(10),
            Arc::new(|| {}),
        ));

        intents.request_init();
        let deadline = Instant::now() + HOME_RAMP + Duration::from_secs(2);
        while !state.homed.load(Ordering::Relaxed) && Instant::now() < deadline {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        assert!(state.homed.load(Ordering::Relaxed));

        let layout = state.controller_plane.layout();
        let claim = state
            .controller_plane
            .claim(proto::ControllerClaimParams {
                mask: 1 << 7,
                ttl_ms: 8000,
                command_max_age_ms: Some(400),
                timestamp_max_age_ms: None,
                sync_mode: None,
                lockstep_deadline_us: None,
            })
            .await;
        assert!(claim.result.accepted, "{:?}", claim.result);
        let tok = shm::decode_token(claim.result.token.as_deref().unwrap()).unwrap();
        let lease_gen = claim.result.lease_generation.unwrap();
        let cmd_fd = claim.cmd_fd.expect("expected command memfd");
        assert!(
            state
                .controller_plane
                .set_mode(controller_host::ModeRequest::External {
                    max_rate_rad_s: Some(5.0),
                    sync_mode: None,
                })
                .await
                .unwrap()
                .custom_active
        );

        let probe = StateProbe::open(&layout.state_path);
        let offset = 0.05;
        let stop = Arc::new(AtomicBool::new(false));
        let feeder = {
            let stop_feeder = Arc::clone(&stop);
            let feeder = std::thread::spawn(move || {
                let len = std::mem::size_of::<shm::CmdRegion>();
                let mapped = unsafe {
                    libc::mmap(
                        std::ptr::null_mut(),
                        len,
                        libc::PROT_READ | libc::PROT_WRITE,
                        libc::MAP_SHARED,
                        cmd_fd.as_raw_fd(),
                        0,
                    )
                };
                assert_ne!(mapped, libc::MAP_FAILED);
                let region = mapped.cast::<shm::CmdRegion>();
                let mut seq = 0u64;
                while !stop_feeder.load(Ordering::Relaxed) {
                    seq += 1;
                    let mut payload = shm::CmdPayload {
                        command_seq: seq,
                        lease_generation: lease_gen,
                        target_tick: 0,
                        t_client_ns: proto::clock::monotonic_ns().max(1),
                        mask: 1 << 7,
                        flags: 0,
                        token: tok,
                        positions_rad: DEFAULT_POSITION,
                        kp: [8; 16],
                        kd: [0; 16],
                        torque_limit: [1000; 16],
                        reserved: [0; 1],
                    };
                    payload.positions_rad[7] = DEFAULT_POSITION[7] + offset;
                    unsafe {
                        let s = &*std::ptr::addr_of!((*region).slot.seq);
                        let cur = s.load(Ordering::Relaxed);
                        s.store(cur.wrapping_add(1), Ordering::Release);
                        std::sync::atomic::fence(Ordering::Release);
                        std::ptr::write_volatile(
                            std::ptr::addr_of_mut!((*region).slot.payload),
                            payload,
                        );
                        std::sync::atomic::fence(Ordering::Release);
                        s.store(cur.wrapping_add(2), Ordering::Release);
                    }
                    std::thread::sleep(Duration::from_millis(5));
                }
                unsafe { libc::munmap(mapped, len) };
            });
            feeder
        };

        // Hold the +0.05 rad offset until it has actually reached the wire.
        let until = Instant::now() + Duration::from_secs(2);
        while Instant::now() < until && probe.read().command.transmitted_targets_rad[7] < DEFAULT_POSITION[7] + offset {
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        let reached = probe.read().command.transmitted_targets_rad[7];
        assert!(
            reached >= DEFAULT_POSITION[7] + offset - ENCODER_COUNT_RAD,
            "external pose never reached the wire: {reached}"
        );

        // Now hand back: 0.05 rad/s at 10 ms is 0.5 rad/tick... one third of a count.
        assert!(
            state
                .controller_plane
                .set_mode(controller_host::ModeRequest::BuiltinPolicy)
                .await
                .is_ok()
        );
        stop.store(true, Ordering::Relaxed);
        feeder.join().unwrap();

        let mut observed: Vec<f64> = Vec::new();
        let until = Instant::now() + Duration::from_millis(2500);
        while Instant::now() < until {
            observed.push(probe.read().command.transmitted_targets_rad[7]);
            tokio::time::sleep(Duration::from_millis(20)).await;
        }
        let last = *observed.last().unwrap();
        eprintln!("DEBUG observed transmitted[7] first={} last={} n={}", observed[0], last, observed.len());
        eprintln!("DEBUG distinct counts: {:?}", observed.iter().map(|v| (v / ENCODER_COUNT_RAD).round() as i64).collect::<Vec<_>>());
        assert!(
            last <= DEFAULT_POSITION[7] + 2.0 * ENCODER_COUNT_RAD,
            "handback stalled: joint 7 stayed at {last} rad after 2.5 s at 0.05 rad/s from +{offset}"
        );
        let mut distinct: Vec<f64> = observed
            .iter()
            .copied()
            .map(|v| (v / ENCODER_COUNT_RAD).round())
            .collect();
        distinct.dedup();
        assert!(
            distinct.len() >= 10,
            "handback advanced in {} wire steps, not a sub-count accumulation",
            distinct.len()
        );

        state.shutdown.store(true, Ordering::Relaxed);
        handle.await.unwrap();
    }

}
