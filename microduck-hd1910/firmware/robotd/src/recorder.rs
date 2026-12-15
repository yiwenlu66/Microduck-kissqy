//! Non-blocking per-tick binary flight recorder for `robotd`.
//!
//! Control thread pushes fixed-size records into a bounded `sync_channel` via
//! `try_send` (never blocking on filesystem I/O); queue overruns are counted
//! explicitly. A dedicated writer thread emits a versioned little-endian binary
//! stream.

use duck_ipc_proto as proto;
use std::fs::OpenOptions;
use std::io::{self, BufWriter, Write};
use std::mem::size_of;
use std::os::unix::fs::OpenOptionsExt;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{self, SyncSender, TrySendError};
use tokio::sync::oneshot;

use crate::command_outcome::CommandOutcome;
use duck_control::controller::Gains;
use duck_control::io::Sensors;
use duck_control::model::NUM_JOINTS;

pub const RECORDER_MAGIC: [u8; 8] = *b"DUCKRC02";
pub const RECORDER_VERSION: u32 = 2;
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
    pub mode: u32,
    pub owned_mask: u32,
    pub flags: u32,
    pub _pad0: u32,
    pub positions_rad: [f64; NUM_JOINTS],
    pub velocities_rad_s: [f64; NUM_JOINTS],
    pub currents_ma: [f64; NUM_JOINTS],
    pub command: CommandOutcome,
    pub gyro_rad_s: [f64; 3],
    pub gravity: [f64; 3],
    pub quat_wxyz: [f64; 4],
    pub kp: [u8; 16],
    pub kd: [u8; 16],
    pub torque_limit: [u16; 16],
}

const _: () = {
    assert!(size_of::<FileHeader>() == 32);
    assert!(size_of::<Record>() == 928);
};

impl Record {
    #[allow(clippy::too_many_arguments)]
    pub fn build(
        tick: u64,
        t_read_ns: u64,
        t_recv_ns: u64,
        mode: u32,
        owned_mask: u32,
        flags: u32,
        sensors: &Sensors,
        command: CommandOutcome,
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
            mode,
            owned_mask,
            flags,
            _pad0: 0,
            positions_rad: sensors.positions,
            velocities_rad_s: sensors.velocities,
            currents_ma: sensors.currents_ma,
            command,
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

type Reply = oneshot::Sender<proto::ControllerRecorderResult>;

pub struct Recorder {
    path: PathBuf,
    tx: Option<SyncSender<Record>>,
    stop_tx: mpsc::Sender<Reply>,
    written: Arc<AtomicU64>,
    overruns: Arc<AtomicU64>,
    finished: Arc<AtomicBool>,
}

fn result(
    path: &Path,
    accepted: bool,
    active: bool,
    written: u64,
    overruns: u64,
    reason: Option<String>,
) -> proto::ControllerRecorderResult {
    proto::ControllerRecorderResult {
        accepted,
        active,
        path: Some(path.to_string_lossy().into_owned()),
        written,
        overruns,
        reason,
    }
}

// Both the pre-check and the descriptor check are needed: O_NOFOLLOW prevents a
// symlink swap, O_NONBLOCK prevents FIFO open from wedging this worker, and the
// descriptor check precedes truncation even if the destination changed.
fn open_regular(path: &Path) -> io::Result<BufWriter<std::fs::File>> {
    if let Some(parent) = path.parent()
        && !parent.as_os_str().is_empty()
    {
        std::fs::create_dir_all(parent)?;
    }
    match std::fs::symlink_metadata(path) {
        Ok(meta) if !meta.file_type().is_file() => {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "recorder destination is not a regular file",
            ));
        }
        Err(e) if e.kind() != io::ErrorKind::NotFound => return Err(e),
        _ => {}
    }
    let file = OpenOptions::new()
        .write(true)
        .create(true)
        .custom_flags(libc::O_NOFOLLOW | libc::O_NONBLOCK | libc::O_NOCTTY)
        .open(path)?;
    if !file.metadata()?.file_type().is_file() {
        return Err(io::Error::new(
            io::ErrorKind::InvalidInput,
            "recorder destination is not a regular file",
        ));
    }
    file.set_len(0)?;
    let mut writer = BufWriter::new(file);
    let header = FileHeader {
        magic: RECORDER_MAGIC,
        version: RECORDER_VERSION,
        record_size: size_of::<Record>() as u32,
        joint_count: NUM_JOINTS as u32,
        reserved: [0; 3],
    };
    writer.write_all(as_bytes(&header))?;
    writer.flush()?;
    Ok(writer)
}

impl Recorder {
    /// Starts the writer without doing any filesystem work on the caller's thread.
    pub fn start(path: PathBuf, capacity: usize, reply: Reply) -> io::Result<Self> {
        let (tx, rx) = mpsc::sync_channel::<Record>(capacity.clamp(16, 65_536));
        let (stop_tx, stop_rx) = mpsc::channel::<Reply>();
        let written = Arc::new(AtomicU64::new(0));
        let overruns = Arc::new(AtomicU64::new(0));
        let finished = Arc::new(AtomicBool::new(false));
        let written_bg = Arc::clone(&written);
        let overruns_bg = Arc::clone(&overruns);
        let finished_bg = Arc::clone(&finished);
        let path_bg = path.clone();
        std::thread::Builder::new()
            .name("robotd-recorder".into())
            .spawn(move || {
                let mut writer = match open_regular(&path_bg) {
                    Ok(writer) => writer,
                    Err(e) => {
                        finished_bg.store(true, Ordering::Release);
                        let reason = format!("failed to start recorder: {e}");
                        let _ =
                            reply.send(result(&path_bg, false, false, 0, 0, Some(reason.clone())));
                        // A concurrent stop may already be queued while open was in progress.
                        if let Ok(stop_reply) = stop_rx.recv() {
                            let _ =
                                stop_reply.send(result(&path_bg, false, false, 0, 0, Some(reason)));
                        }
                        return;
                    }
                };
                let _ = reply.send(result(&path_bg, true, true, 0, 0, None));
                let mut error = None;
                while let Ok(rec) = rx.recv() {
                    if error.is_some() {
                        continue;
                    }
                    if let Err(e) = writer.write_all(as_bytes(&rec)) {
                        let message = format!("recorder write failed: {e}");
                        tracing::warn!(path = %path_bg.display(), %message);
                        error = Some(message);
                    } else {
                        written_bg.fetch_add(1, Ordering::Relaxed);
                    }
                }
                if let Err(e) = writer.flush() {
                    error = Some(format!("recorder flush failed: {e}"));
                }
                drop(writer);
                finished_bg.store(true, Ordering::Release);
                if let Ok(reply) = stop_rx.try_recv() {
                    let _ = reply.send(result(
                        &path_bg,
                        error.is_none(),
                        false,
                        written_bg.load(Ordering::Relaxed),
                        overruns_bg.load(Ordering::Relaxed),
                        error,
                    ));
                } else if let Some(error) = error {
                    tracing::warn!(path = %path_bg.display(), %error);
                }
            })?;
        Ok(Self {
            path,
            tx: Some(tx),
            stop_tx,
            written,
            overruns,
            finished,
        })
    }

    pub fn record(&self, rec: Record) {
        if let Some(tx) = &self.tx {
            if matches!(
                tx.try_send(rec),
                Err(TrySendError::Full(_) | TrySendError::Disconnected(_))
            ) {
                self.overruns.fetch_add(1, Ordering::Relaxed);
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
    pub fn finished(&self) -> bool {
        self.finished.load(Ordering::Acquire)
    }
    pub fn stopping(&self) -> bool {
        self.tx.is_none()
    }

    /// Request completion; the worker flushes, closes and replies, never this thread.
    pub fn stop(&mut self, reply: Reply) {
        if let Err(err) = self.stop_tx.send(reply) {
            let _ = err.0.send(result(
                &self.path,
                false,
                false,
                self.written(),
                self.overruns(),
                Some("recorder writer stopped unexpectedly".into()),
            ));
        }
        drop(self.tx.take());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recorder_emits_versioned_header_and_fixed_records() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("flight.bin");
        let (start_tx, start_rx) = oneshot::channel();
        let mut rec = Recorder::start(path.clone(), 64, start_tx).unwrap();
        assert!(start_rx.blocking_recv().unwrap().accepted);
        for tick in 1..=5u64 {
            rec.record(Record::build(
                tick,
                tick * 1000,
                tick * 1000 + 50,
                4,
                0x7fff,
                3,
                &Sensors::default(),
                CommandOutcome { transmitted_targets_rad: [0.25; NUM_JOINTS], t_apply_ns: tick*1000+90, applied_tick: tick, ..Default::default() },
                None,
            ));
        }
        let (stop_tx, stop_rx) = oneshot::channel();
        rec.stop(stop_tx);
        let stopped = stop_rx.blocking_recv().unwrap();
        assert!(stopped.accepted);
        assert_eq!(stopped.written, 5);
        assert_eq!(stopped.overruns, 0);
        let bytes = std::fs::read(&path).unwrap();
        assert_eq!(
            bytes.len(),
            size_of::<FileHeader>() + 5 * size_of::<Record>()
        );
        assert_eq!(&bytes[..8], &RECORDER_MAGIC);
    }
}
