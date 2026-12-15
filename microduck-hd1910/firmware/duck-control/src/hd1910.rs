// Modified 2026-10 by fanhao375 (microduck-replica): optional servo P/D/torque-limit file (servo-test-parameters.json); see IMU-MODULE.md at the repository root.
//! HD1910 position payload, model-contract P, RAM D=0 and torque limit=1000.
//! An optional servo-test-parameters.json (hd1910_test) takes a separate arm path: one 4-byte
//! write at 48 (limit, P, D) with readback; relax leaves P restored, D=0 and limit=1000 as here.
//! Without the file nothing below changes.
//! Local joint calibration and FT6/SFLP body frame remain authoritative.
use crate::feetech::{Bus, Calibration};
use crate::io::{IoError, Result, Sensors};
use crate::model::NUM_JOINTS;
use serde::{Serialize, Serializer};
use std::collections::VecDeque;
use std::sync::Arc;
use std::time::{Duration, Instant};

/// HD1910/HLS present-speed contract used by HD1910 runtime a6dc9f98:
/// duck_config.h SERVO_SPEED_UNIT and scs_bus.h applyMotorFb.
/// Register 58..59 is signed magnitude (bit 15), 50 encoder steps/s per count.
/// The wire decoder removes bit 15; the installed joint direction is applied once
/// by FeetechIo. This is a feedback scale, not the goal-speed register's unit.
pub const SPEED_RAD_S_PER_COUNT: f64 = 50.0 * std::f64::consts::TAU / 4096.0;
pub const VELOCITY_SOURCE: &str = "hd1910_native_register_50_steps_per_second";

fn error(s: impl Into<String>) -> IoError {
    IoError::Bus(s.into())
}

#[derive(Clone, Debug, Serialize)]
pub struct RegisterSnapshot {
    pub id: u8,
    pub name: String,
    pub mode: u8,
    pub eeprom_pdi: [u8; 3],
    pub temporary_pdi: [u8; 3],
    pub acceleration_raw: u8,
    pub goal_current_raw: u16,
    pub goal_speed_raw: u16,
}

#[derive(Clone, Debug, Serialize)]
pub struct Diagnostics {
    pub profile: &'static str,
    pub goal_address: u8,
    pub goal_length: u8,
    pub goal_speed_raw: u16,
    pub acceleration_policy: &'static str,
    pub temporary_gains_applied: bool,
    pub restore_pending: bool,
    #[serde(serialize_with = "serialize_register_snapshots")]
    pub registers_before_arm: Arc<[RegisterSnapshot]>,
    /// The loaded servo-test-parameters.json; null without the file.
    pub servo_parameters: Option<crate::hd1910_test::Parameters>,
}

fn serialize_register_snapshots<S: Serializer>(
    snapshots: &[RegisterSnapshot],
    serializer: S,
) -> std::result::Result<S::Ok, S::Error> {
    snapshots.serialize(serializer)
}

#[derive(Default)]
pub struct State {
    // An inspection replaces the whole snapshot. Diagnostics can share it until
    // the next inspection without copying 15 joint names every control tick.
    snapshots: Arc<[RegisterSnapshot]>,
    restore: Option<Vec<(u8, Vec<u8>)>>,
    /// servo-test-parameters.json, loaded once before the bus opens; None = V167 path.
    pub(crate) test_parameters: Option<crate::hd1910_test::Parameters>,
    /// Pending final profile at 48 on relax ([E8 03, P before arm, D=0]).
    test_restore: Option<Vec<(u8, Vec<u8>)>>,
    applied: bool,
    velocity_history: VecDeque<(Instant, [f64; NUM_JOINTS])>,
}

/// How far in the past the reported joint speed comes from.
///
/// Training randomizes the observation over one 50 Hz frame, i.e. up to 20 ms, and the
/// hardware used to report exactly one buffered read. At 100 Hz that was 10 ms, so the
/// same policy saw a different robot from the one it trained on. Expressed in time, the
/// delay is the same at any control rate.
const VELOCITY_DELAY: Duration = Duration::from_millis(20);
/// Samples older than this are only kept to survive a stall; beyond it the honest answer
/// is the fresh measurement rather than a minute-old speed.
const VELOCITY_DELAY_MAX_AGE: Duration = Duration::from_millis(100);

impl State {
    pub fn inspect(&mut self, bus: &mut Bus, calibration: &Calibration) -> Result<()> {
        let ids: Vec<_> = calibration.joints.iter().map(|j| j.id).collect();
        let saved = bus.sync_read(21, 3, &ids)?;
        let modes = bus.sync_read(33, 1, &ids)?;
        let temporary = bus.sync_read(50, 3, &ids)?;
        let motion = bus.sync_read(41, 7, &ids)?;
        let mut snapshots = Vec::with_capacity(ids.len());
        for joint in &calibration.joints {
            let id = joint.id;
            let m = &motion[&id];
            snapshots.push(RegisterSnapshot {
                id,
                name: joint.name.clone(),
                mode: modes[&id][0],
                eeprom_pdi: saved[&id]
                    .as_slice()
                    .try_into()
                    .map_err(|_| error("EEPROM snapshot length"))?,
                temporary_pdi: temporary[&id]
                    .as_slice()
                    .try_into()
                    .map_err(|_| error("temporary gain snapshot length"))?,
                acceleration_raw: m[0],
                goal_current_raw: u16::from_le_bytes([m[3], m[4]]),
                goal_speed_raw: u16::from_le_bytes([m[5], m[6]]),
            });
        }
        self.snapshots = snapshots.into();
        Ok(())
    }

    pub fn arm(&mut self, bus: &mut Bus, calibration: &Calibration) -> Result<()> {
        if self.applied {
            return Ok(());
        }
        if self.restore.is_some() || self.test_restore.is_some() {
            return Err(error(
                "HD1910 temporary gain restoration pending; relax first",
            ));
        }
        let ids: Vec<_> = calibration.joints.iter().map(|j| j.id).collect();
        let off = bus.verify_torque(&ids, false).is_ok();
        if !off {
            bus.verify_torque(&ids, true)?;
        }
        self.inspect(bus, calibration)?;
        if let Some(parameters) = self.test_parameters {
            // Returns before write_fixed_settings: the file owns 48..51 on this path.
            return self.arm_with_file(bus, parameters, off);
        }
        let desired: Vec<_> = self
            .snapshots
            .iter()
            .map(|s| (s.id, vec![crate::deployment::firmware_p()]))
            .collect();
        if !off {
            verify_gains(bus, &desired)?;
            write_fixed_settings(bus, &ids)?;
            // Existing gains are already correct; do not interrupt torque to
            // reapply them, and do not invent restoration data from another run.
            self.applied = true;
            tracing::warn!(
                "HD1910 existing P verified; RAM D=0 and limit=1000 written; torque preserved"
            );
            return Ok(());
        }
        let restore: Vec<_> = self
            .snapshots
            .iter()
            .map(|s| (s.id, vec![s.temporary_pdi[0]]))
            .collect();
        // Retain the rollback data BEFORE the first write. A partial write or failed
        // readback cannot discard the information required by the relax path.
        self.restore = Some(restore);
        bus.sync_write(50, &desired)?;
        verify_gains(bus, &desired)?;
        write_fixed_settings(bus, &ids)?;
        self.applied = true;
        tracing::warn!(
            "HD1910 temporary P confirmed from model contract; RAM D=0 and limit=1000 written; acceleration preserved"
        );
        Ok(())
    }

    /// servo-test-parameters.json: one 4-byte write at 48 [limit lo, limit hi, P, D] to all
    /// joints, then a 48×4 readback. With torque already on, the file values are only
    /// verified: nothing is written and a mismatch refuses torque-on.
    fn arm_with_file(
        &mut self,
        bus: &mut Bus,
        parameters: crate::hd1910_test::Parameters,
        off: bool,
    ) -> Result<()> {
        let desired = crate::hd1910_test::rows(&self.snapshots, parameters);
        if !off {
            crate::hd1910_test::verify(bus, &desired).map_err(|e| match e {
                IoError::Bus(why) => error(format!("{why}; torque stays on; relax first")),
                other => other,
            })?;
            self.applied = true;
            tracing::warn!(
                ?parameters,
                "HD1910 servo parameters file verified on all joints; torque preserved"
            );
            return Ok(());
        }
        // Retain the relax rows BEFORE the first write, as on the P-only path.
        self.test_restore = Some(crate::hd1910_test::relax_rows(&self.snapshots));
        bus.sync_write(48, &desired)?;
        crate::hd1910_test::verify(bus, &desired)?;
        self.applied = true;
        tracing::warn!(
            ?parameters,
            "HD1910 servo parameters file (torque limit, P, D) confirmed on all joints"
        );
        Ok(())
    }

    /// Whether the pre-arm gain restoration is still owed. The arm path refuses
    /// torque-on while this is true, so callers that intend to re-arm must
    /// discharge it first (a torque-off while already limp does exactly that).
    pub fn restore_pending(&self) -> bool {
        self.restore.is_some() || self.test_restore.is_some()
    }

    pub fn disarm(&mut self, bus: &mut Bus, restore_custom: bool) -> Result<()> {
        self.applied = false;
        self.velocity_history.clear();
        if restore_custom && self.test_restore.is_none() {
            // Restore the FINAL pre-arm P/D/limit tuple directly. Restoring model
            // P first would overwrite an already-completed pre-arm restoration
            // on a retry after a lost confirmation. Retain the obligation before IO.
            self.test_restore = Some(self.snapshots.iter().map(|s| {
                let p = self.restore.as_ref().and_then(|rows| rows.iter()
                    .find(|(id, _)| *id == s.id)).map_or(s.temporary_pdi[0], |(_, data)| data[0]);
                (s.id, vec![0xe8, 0x03, p, 0])
            }).collect());
        }
        if let Some(rows) = &self.test_restore {
            bus.sync_write(48, rows)?;
            crate::hd1910_test::verify(bus, rows)?;
            // This full tuple subsumes the legacy P-only restoration. Consume
            // neither saved row set until all of it has been confirmed.
            self.test_restore = None;
            self.restore = None;
        } else if let Some(rows) = &self.restore {
            bus.sync_write(50, rows)?;
            verify_gains(bus, rows)?;
            self.restore = None;
        }
        Ok(())
    }

    pub fn delay_velocity(
        &mut self,
        now: Instant,
        sensors: &mut Sensors,
        fresh: &[bool; NUM_JOINTS],
    ) {
        let current = sensors.velocities;
        self.velocity_history.push_back((now, current));
        while let Some(&(at, _)) = self.velocity_history.front() {
            if now.saturating_duration_since(at) > VELOCITY_DELAY_MAX_AGE {
                self.velocity_history.pop_front();
            } else {
                break;
            }
        }
        // Pick the prior sample whose age is closest to `VELOCITY_DELAY` (20 ms), preferring
        // the newer sample on a tie. Using `>= 20 ms` directly would jump to two frames old
        // (~40 ms) on every 50 Hz tick that wakes 0.2 ms early.
        let chosen = self
            .velocity_history
            .iter()
            .rev()
            .filter(|(at, _)| *at != now)
            .min_by_key(|(at, _)| now.saturating_duration_since(*at).abs_diff(VELOCITY_DELAY));
        if let Some((_, velocity)) = chosen {
            for i in 0..NUM_JOINTS {
                if fresh[i] {
                    sensors.velocities[i] = velocity[i];
                }
            }
        }
    }

    pub fn diagnostics(&self) -> Diagnostics {
        Diagnostics {
            profile: "hd1910-selftrained",
            goal_address: 42,
            goal_length: 6,
            goal_speed_raw: 0,
            acceleration_policy: "preserve_register_41_never_written",
            temporary_gains_applied: self.applied,
            restore_pending: self.restore_pending(),
            registers_before_arm: self.snapshots.clone(),
            servo_parameters: self.test_parameters,
        }
    }
}

fn verify_gains(bus: &mut Bus, rows: &[(u8, Vec<u8>)]) -> Result<()> {
    let ids: Vec<_> = rows.iter().map(|(id, _)| *id).collect();
    let values = bus.sync_read(50, 1, &ids)?;
    for (id, expected) in rows {
        if values.get(id) != Some(expected) {
            return Err(error(format!(
                "ID {id}: temporary P readback mismatch; torque-on refused"
            )));
        }
    }
    Ok(())
}

fn write_fixed_settings(bus: &mut Bus, ids: &[u8]) -> Result<()> {
    // Separate register widths preserve model P at 50, I at 52 and speed at 46.
    // Use the existing broadcast writer, without adding a read transaction.
    let d = ids.iter().map(|id| (*id, vec![0])).collect::<Vec<_>>();
    let limit = ids
        .iter()
        .map(|id| (*id, 1000u16.to_le_bytes().to_vec()))
        .collect::<Vec<_>>();
    bus.sync_write(51, &d)?;
    bus.sync_write(48, &limit)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    #[test]
    fn native_velocity_uses_twenty_milliseconds_of_history_at_any_loop_rate() {
        // One 50 Hz frame of observation delay, expressed in time: the policy must see the
        // same robot whatever the motor loop runs at.
        for (hz, expected) in [(50u32, 9.0), (100u32, 8.0)] {
            let mut state = State::default();
            let now = Instant::now();
            let fresh = [true; NUM_JOINTS];
            let step = Duration::from_micros(1_000_000 / u64::from(hz));
            let mut sensors = Sensors::default();
            for tick in 0..=10u32 {
                sensors.velocities.fill(f64::from(tick));
                state.delay_velocity(now + step * tick, &mut sensors, &fresh);
            }
            // Tick 10 is the newest sample; the reported speed is the prior sample closest
            // to 20 ms old, i.e. tick 9 at 50 Hz and tick 8 at 100 Hz.
            assert_eq!(sensors.velocities[0], expected, "{hz} Hz");
        }
        // Negative wake jitter at 50 Hz (19 ms dt) must stay on the 1-frame-old sample
        // instead of jumping to 2 frames (~40 ms) old.
        let mut state = State::default();
        let now = Instant::now();
        let fresh = [true; NUM_JOINTS];
        let mut sensors = Sensors::default();
        for (ms, v) in [(0u64, 1.0), (20, 2.0), (39, 3.0)] {
            sensors.velocities.fill(v);
            state.delay_velocity(now + Duration::from_millis(ms), &mut sensors, &fresh);
        }
        assert_eq!(sensors.velocities[0], 2.0);
    }

    #[test]
    fn native_velocity_delay_survives_a_stall_then_falls_back_to_the_measurement() {
        let mut state = State::default();
        let now = Instant::now();
        let fresh = [true; NUM_JOINTS];
        let mut sensors = Sensors {
            velocities: [1.; NUM_JOINTS],
            ..Sensors::default()
        };
        state.delay_velocity(now, &mut sensors, &fresh);
        assert_eq!(sensors.velocities, [1.; NUM_JOINTS]);
        sensors.velocities.fill(3.);
        state.delay_velocity(now + Duration::from_millis(20), &mut sensors, &fresh);
        assert_eq!(sensors.velocities, [1.; NUM_JOINTS]);
        // Past the retention cap, reporting a minute-old speed would be worse than
        // reporting the fresh measurement.
        sensors.velocities.fill(5.);
        state.delay_velocity(now + Duration::from_millis(151), &mut sensors, &fresh);
        assert_eq!(sensors.velocities, [5.; NUM_JOINTS]);
    }

    #[test]
    fn missing_speed_is_not_refiltered_and_fresh_speed_resumes_independently() {
        let mut state = State::default();
        let now = Instant::now();
        let mut fresh = [true; NUM_JOINTS];
        let mut sensors = Sensors {
            velocities: [1.; NUM_JOINTS],
            ..Sensors::default()
        };
        state.delay_velocity(now, &mut sensors, &fresh);
        sensors.velocities.fill(3.);
        sensors.velocities[7] = 0.; // expired joint is held by the existing R3 path
        fresh[7] = false;
        state.delay_velocity(now + Duration::from_millis(20), &mut sensors, &fresh);
        assert_eq!(sensors.velocities[7], 0.);
        assert_eq!(sensors.velocities[0], 1.);
        sensors.velocities.fill(3.);
        fresh[7] = true;
        state.delay_velocity(now + Duration::from_millis(40), &mut sensors, &fresh);
        assert_eq!(sensors.velocities[7], 0.);
        assert_eq!(sensors.velocities[0], 3.);
    }
}
