//! Optional GREY ring fed from the existing raw tee, never from a second camera opener.
use duck_frame_ring::{Frame, Writer};
use serde::Deserialize;
use std::{
    path::PathBuf,
    sync::{
        Mutex,
        atomic::{AtomicBool, Ordering},
    },
    time::{Duration, Instant},
};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Config {
    pub enabled: bool,
    pub width: Option<u32>,
    pub height: Option<u32>,
    pub fps: Option<u32>,
    pub control_core: Option<usize>,
}

#[derive(Default)]
pub struct Ring {
    inner: Mutex<Inner>,
    allowed: AtomicBool,
    running: AtomicBool,
}
#[derive(Default)]
struct Inner {
    path: Option<PathBuf>,
    geometry: Option<(u32, u32)>,
    active: Option<Active>,
}
struct Active {
    writer: Writer,
    width: u32,
    height: u32,
    period: Duration,
    deadline: Option<Instant>,
    last_capture_ns: u64,
    priority_set: bool,
    control_core: Option<usize>,
    _lease: Option<crate::capture::Lease>,
}
impl Ring {
    pub fn allow(&self, path: PathBuf, geometry: (u32, u32)) {
        let mut inner = self.inner.lock().unwrap();
        inner.path = Some(path);
        inner.geometry = Some(geometry);
        self.allowed.store(true, Ordering::Release);
    }
    pub fn configure(
        &self,
        config: Config,
        capture: Option<&crate::capture::Capture>,
    ) -> anyhow::Result<serde_json::Value> {
        let mut inner = self.inner.lock().unwrap();
        let path = inner
            .path
            .clone()
            .ok_or_else(|| anyhow::anyhow!("ring disabled at startup; supply --frame-ring-path"))?;
        if !config.enabled {
            self.running.store(false, Ordering::Release);
            inner.active = None;
            match std::fs::remove_file(&path) {
                Ok(()) => (),
                Err(e) if e.kind() == std::io::ErrorKind::NotFound => (),
                Err(e) => return Err(e.into()),
            };
            return Ok(serde_json::json!({"enabled":false}));
        }
        if inner.active.is_some() {
            anyhow::bail!("ring already enabled; disable before changing its shared configuration");
        }
        let (w, h) = inner
            .geometry
            .ok_or_else(|| anyhow::anyhow!("pipeline geometry unavailable"))?;
        let width = config
            .width
            .ok_or_else(|| anyhow::anyhow!("width required"))?;
        let height = config
            .height
            .ok_or_else(|| anyhow::anyhow!("height required"))?;
        let fps = config.fps.ok_or_else(|| anyhow::anyhow!("fps required"))?;
        if width == 0 || height == 0 || width > w || height > h || fps == 0 || fps > 60 {
            anyhow::bail!("requested dimensions or fps out of range");
        }
        if config
            .control_core
            .is_some_and(|c| c >= libc::CPU_SETSIZE as usize)
        {
            anyhow::bail!("invalid control core");
        }
        let capacity = width
            .checked_mul(height)
            .ok_or_else(|| anyhow::anyhow!("dimensions overflow"))?;
        let writer = Writer::create(&path, 3, capacity)?;
        if let Err(error) = crate::frame::give_to_group(&path, "robot") {
            tracing::warn!(%error, "frame ring is not readable by robot group");
        }
        inner.active = Some(Active {
            writer,
            width,
            height,
            period: Duration::from_secs_f64(1.0 / f64::from(fps)),
            deadline: None,
            last_capture_ns: 0,
            priority_set: false,
            control_core: config.control_core,
            _lease: capture.map(|c| c.acquire()),
        });
        self.running.store(true, Ordering::Release);
        Ok(
            serde_json::json!({"enabled":true, "path":path, "width":width, "height":height, "fps":fps, "format":"GREY", "timestamp":"driver-when-validated"}),
        )
    }
    /// Called on the leaky raw-branch thread; leaves capture unblocked during configuration.
    pub fn feed(
        &self,
        source: &[u8],
        width: u32,
        height: u32,
        stride: usize,
        timestamp: (u64, u32),
    ) {
        let Ok(mut inner) = self.inner.try_lock() else {
            return;
        };
        let Some(active) = inner.active.as_mut() else {
            return;
        };
        let now = Instant::now();
        if active.deadline.is_some_and(|deadline| now < deadline) {
            return;
        }
        if !active.priority_set {
            // Linux setpriority with who=0 affects only this GStreamer raw-queue thread.
            if unsafe { libc::setpriority(libc::PRIO_PROCESS, 0, 10) } != 0 {
                tracing::warn!(error = %std::io::Error::last_os_error(), "could not nice frame ring thread");
            }
            if let Some(core) = active.control_core {
                unsafe {
                    let mut mask: libc::cpu_set_t = std::mem::zeroed();
                    if libc::sched_getaffinity(0, std::mem::size_of_val(&mask), &mut mask) != 0 {
                        tracing::warn!(error = %std::io::Error::last_os_error(), "could not get frame thread affinity");
                    } else {
                        libc::CPU_CLR(core, &mut mask);
                        if libc::CPU_COUNT(&mask) == 0
                            || libc::sched_setaffinity(0, std::mem::size_of_val(&mask), &mask) != 0
                        {
                            tracing::warn!(error = %std::io::Error::last_os_error(), "could not exclude control core from frame thread");
                        }
                    }
                }
            }
            active.priority_set = true;
        }
        if stride < width as usize * 2 || source.len() < stride.saturating_mul(height as usize) {
            tracing::warn!("invalid raw frame stride/length");
            return;
        }
        let mut data = vec![0; (active.width * active.height) as usize];
        for y in 0..active.height as usize {
            let row = y * height as usize / active.height as usize * stride;
            for x in 0..active.width as usize {
                data[y * active.width as usize + x] =
                    source[row + (x * width as usize / active.width as usize) * 2 + 1];
            }
        }
        let timestamp = if timestamp.1 == duck_frame_ring::TIMESTAMP_DRIVER
            && timestamp.0 <= active.last_capture_ns
        {
            (0, duck_frame_ring::TIMESTAMP_INVALID)
        } else {
            timestamp
        };
        let frame = Frame {
            sequence: 0,
            capture_ns: timestamp.0,
            exposure_start_ns: 0,
            exposure_end_ns: 0,
            width: active.width,
            height: active.height,
            stride: active.width,
            format: u32::from_le_bytes(*b"GREY"),
            exposure_lines: 0,
            gain: 0,
            timestamp_flags: timestamp.1,
            data,
        };
        match active.writer.write(&frame) {
            Ok(_) => {
                if timestamp.1 == duck_frame_ring::TIMESTAMP_DRIVER {
                    active.last_capture_ns = timestamp.0;
                }
                let deadline = active.deadline.unwrap_or(now);
                let next = deadline + active.period;
                active.deadline = Some(if next <= now {
                    now + active.period
                } else {
                    next
                });
            }
            Err(error) => tracing::error!(%error, "frame ring write failed"),
        }
    }
    pub fn enabled(&self) -> bool {
        self.running.load(Ordering::Acquire)
    }
    pub fn allowed(&self) -> bool {
        self.allowed.load(Ordering::Acquire)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn fake_uyvy_source_is_decimated_and_ring_can_be_disabled() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("frames");
        let ring = Ring::default();
        assert!(
            ring.configure(
                Config {
                    enabled: true,
                    width: Some(2),
                    height: Some(2),
                    fps: Some(15),
                    control_core: None
                },
                None
            )
            .is_err()
        );
        ring.allow(path.clone(), (4, 4));
        ring.configure(
            Config {
                enabled: true,
                width: Some(2),
                height: Some(2),
                fps: Some(15),
                control_core: None,
            },
            None,
        )
        .unwrap();
        let source: Vec<u8> = (0..16).flat_map(|y| [128, y]).collect();
        ring.feed(&source, 4, 4, 8, (0, duck_frame_ring::TIMESTAMP_UNKNOWN));
        let f = duck_frame_ring::Reader::open(&path)
            .unwrap()
            .latest()
            .unwrap();
        assert_eq!(f.data, [0, 2, 8, 10]);
        assert_eq!(f.capture_ns, 0);
        assert_eq!(f.format, u32::from_le_bytes(*b"GREY"));
        ring.configure(
            Config {
                enabled: false,
                width: None,
                height: None,
                fps: None,
                control_core: None,
            },
            None,
        )
        .unwrap();
        assert!(!path.exists());
    }
}
