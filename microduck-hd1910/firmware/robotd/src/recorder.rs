//! Non-blocking per-tick binary flight recorder for `robotd`.
//!
//! Control thread pushes fixed-size records into a bounded `sync_channel` via
//! `try_send` (never blocking on filesystem I/O); queue overruns are counted
//! explicitly. A dedicated writer thread emits a versioned little-endian binary
//! stream.

use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::mem::size_of;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc::{self, SyncSender, TrySendError};
use std::thread::JoinHandle;

use duck_control::controller::Gains;
use duck_control::io::Sensors;
use duck_control::model::NUM_JOINTS;

pub const RECORDER_MAGIC: [u8; 8] = *b"DUCKRC01";
pub const RECORDER_VERSION: u32 = 1;
pub const DEFAULT_RECORDER_CAPACITY: usize = 1024;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct FileHeader {
    pub magic: [u8; 8],
    pub version: u32,
    pub record_size: u32,
    pub joint_count: u32,
    pub reserved: [u32; 3],
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct Record {
    pub tick: u64,
    pub t_read_ns: u64,
    pub t_recv_ns: u64,
    pub t_apply_ns: u64,
    pub mode: u32,
    pub owned_mask: u32,
    pub flags: u32,
    pub _pad0: u32,
    pub positions_rad: [f64; NUM_JOINTS],
    pub velocities_rad_s: [f64; NUM_JOINTS],
    pub currents_ma: [f64; NUM_JOINTS],
    pub targets_rad: [f64; NUM_JOINTS],
    pub gyro_rad_s: [f64; 3],
    pub gravity: [f64; 3],
    pub quat_wxyz: [f64; 4],
    pub kp: [u8; 16],
    pub kd: [u8; 16],
    pub torque_limit: [u16; 16],
}

const _: () = {
    assert!(size_of::<FileHeader>() == 32);
    assert!(size_of::<Record>() == 672);
};

impl Record {
    #[allow(clippy::too_many_arguments)]
    pub fn build(
        tick: u64,
        t_read_ns: u64,
        t_recv_ns: u64,
        t_apply_ns: u64,
        mode: u32,
        owned_mask: u32,
        flags: u32,
        sensors: &Sensors,
        targets_rad: [f64; NUM_JOINTS],
        gains: Option<[Gains; NUM_JOINTS]>,
    ) -> Self {
        let mut kp = [0u8; 16];
        let mut kd = [0u8; 16];
        let mut torque_limit = [0u16; 16];
        if let Some(gains) = gains {
            for (i, g) in gains.iter().enumerate() {
                kp[i] = g.kp;
                kd[i] = g.kd;
                torque_limit[i] = g.torque_limit;
            }
        }
        Self {
            tick,
            t_read_ns,
            t_recv_ns,
            t_apply_ns,
            mode,
            owned_mask,
            flags,
            _pad0: 0,
            positions_rad: sensors.positions,
            velocities_rad_s: sensors.velocities,
            currents_ma: sensors.currents_ma,
            targets_rad,
            gyro_rad_s: sensors.imu.gyro,
            gravity: sensors.imu.gravity,
            quat_wxyz: sensors.imu.quat,
            kp,
            kd,
            torque_limit,
        }
    }
}

fn as_bytes<T: Copy>(value: &T) -> &[u8] {
    unsafe { std::slice::from_raw_parts((value as *const T).cast::<u8>(), size_of::<T>()) }
}

pub struct Recorder {
    path: PathBuf,
    tx: Option<SyncSender<Record>>,
    written: Arc<AtomicU64>,
    overruns: Arc<AtomicU64>,
    worker: Option<JoinHandle<()>>,
}

impl Recorder {
    pub fn start(path: PathBuf, capacity: usize) -> io::Result<Self> {
        let capacity = capacity.clamp(16, 65_536);
        if let Some(parent) = path.parent()
            && !parent.as_os_str().is_empty()
        {
            std::fs::create_dir_all(parent)?;
        }
        let mut writer = BufWriter::new(File::create(&path)?);
        let header = FileHeader {
            magic: RECORDER_MAGIC,
            version: RECORDER_VERSION,
            record_size: size_of::<Record>() as u32,
            joint_count: NUM_JOINTS as u32,
            reserved: [0; 3],
        };
        writer.write_all(as_bytes(&header))?;
        writer.flush()?;

        let (tx, rx) = mpsc::sync_channel::<Record>(capacity);
        let written = Arc::new(AtomicU64::new(0));
        let overruns = Arc::new(AtomicU64::new(0));
        let written_bg = Arc::clone(&written);
        let path_bg = path.clone();

        let worker = std::thread::Builder::new()
            .name("robotd-recorder".into())
            .spawn(move || {
                while let Ok(rec) = rx.recv() {
                    if let Err(e) = writer.write_all(as_bytes(&rec)) {
                        tracing::warn!(path = %path_bg.display(), error = %e, "recorder write failed");
                        break;
                    }
                    written_bg.fetch_add(1, Ordering::Relaxed);
                }
                let _ = writer.flush();
            })?;

        Ok(Self {
            path,
            tx: Some(tx),
            written,
            overruns,
            worker: Some(worker),
        })
    }

    /// Non-blocking enqueue from the control thread.
    pub fn record(&self, rec: Record) {
        if let Some(tx) = &self.tx {
            match tx.try_send(rec) {
                Ok(()) => {}
                Err(TrySendError::Full(_)) => {
                    self.overruns.fetch_add(1, Ordering::Relaxed);
                }
                Err(TrySendError::Disconnected(_)) => {
                    self.overruns.fetch_add(1, Ordering::Relaxed);
                }
            }
        }
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    pub fn written(&self) -> u64 {
        self.written.load(Ordering::Relaxed)
    }

    pub fn overruns(&self) -> u64 {
        self.overruns.load(Ordering::Relaxed)
    }

    pub fn stop(mut self) -> (PathBuf, u64, u64) {
        drop(self.tx.take());
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
        (
            self.path.clone(),
            self.written.load(Ordering::Relaxed),
            self.overruns.load(Ordering::Relaxed),
        )
    }
}

impl Drop for Recorder {
    fn drop(&mut self) {
        drop(self.tx.take());
        if let Some(worker) = self.worker.take() {
            let _ = worker.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recorder_emits_versioned_header_and_fixed_records() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("flight.bin");
        let rec = Recorder::start(path.clone(), 64).unwrap();
        for tick in 1..=5u64 {
            rec.record(Record::build(
                tick,
                tick * 1000,
                tick * 1000 + 50,
                tick * 1000 + 90,
                4,
                0x7fff,
                3,
                &Sensors::default(),
                [0.25; NUM_JOINTS],
                None,
            ));
        }
        let (_, written, overruns) = rec.stop();
        assert_eq!(written, 5);
        assert_eq!(overruns, 0);
        let bytes = std::fs::read(&path).unwrap();
        assert_eq!(bytes.len(), size_of::<FileHeader>() + 5 * size_of::<Record>());
        assert_eq!(&bytes[..8], &RECORDER_MAGIC);
    }
}
