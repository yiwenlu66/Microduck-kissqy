//! Optional GREY ring fed from the existing raw tee, never from a second camera opener.
use duck_frame_ring::{FrameMetadata, Writer};
use serde::Deserialize;
use std::{
    path::PathBuf,
    sync::{
        Mutex, MutexGuard,
        atomic::{AtomicBool, AtomicU8, Ordering},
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
    sampler: LumaSampler,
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
            sampler: LumaSampler::new(w, h, width, height),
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
    /// Reserve a due frame *before* mapping camera memory. The short-lived guard pins the
    /// configuration until feed completes; configuration never blocks the capture thread.
    pub fn frame_due(&self) -> Option<PendingFrame<'_>> {
        if !self.running.load(Ordering::Acquire) {
            return None;
        }
        let inner = self.inner.try_lock().ok()?;
        let active = inner.active.as_ref()?;
        let now = Instant::now();
        if active.deadline.is_some_and(|deadline| now < deadline) {
            return None;
        }
        Some(PendingFrame { inner, now })
    }
    pub fn allowed(&self) -> bool {
        self.allowed.load(Ordering::Acquire)
    }
}

pub struct PendingFrame<'a> {
    inner: MutexGuard<'a, Inner>,
    now: Instant,
}
impl PendingFrame<'_> {
    /// Called on the leaky raw-branch thread after its one read-only mapping succeeds.
    pub fn feed(
        mut self,
        source: &[u8],
        width: u32,
        height: u32,
        stride: usize,
        timestamp: (u64, u32),
    ) {
        let active = self.inner.active.as_mut().unwrap();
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
        if (width, height) != active.sampler.source_size
            || stride < width as usize * 2
            || source.len() < stride.saturating_mul(height as usize)
        {
            tracing::warn!("invalid raw frame stride/length");
            return;
        }
        let timestamp = if timestamp.1 == duck_frame_ring::TIMESTAMP_DRIVER
            && timestamp.0 <= active.last_capture_ns
        {
            (0, duck_frame_ring::TIMESTAMP_INVALID)
        } else {
            timestamp
        };
        let frame = FrameMetadata {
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
        };
        match active.writer.write_with(&frame, |pixels| {
            active.sampler.sample(source, stride, pixels);
        }) {
            Ok(_) => {
                if timestamp.1 == duck_frame_ring::TIMESTAMP_DRIVER {
                    active.last_capture_ns = timestamp.0;
                }
                let deadline = active.deadline.unwrap_or(self.now);
                let next = deadline + active.period;
                active.deadline = Some(if next <= self.now {
                    self.now + active.period
                } else {
                    next
                });
            }
            Err(error) => tracing::error!(%error, "frame ring write failed"),
        }
    }
}

/// Nearest-neighbour luma extraction, with divisions paid only on configuration. Rows not
/// selected by the output are never read. Pixels go straight to the byte-atomic ring payload.
struct LumaSampler {
    source_size: (u32, u32),
    columns: Vec<usize>,
    rows: Vec<usize>,
}
impl LumaSampler {
    fn new(width: u32, height: u32, out_width: u32, out_height: u32) -> Self {
        Self {
            source_size: (width, height),
            columns: (0..out_width as usize)
                .map(|x| x * width as usize / out_width as usize * 2 + 1)
                .collect(),
            rows: (0..out_height as usize)
                .map(|y| y * height as usize / out_height as usize)
                .collect(),
        }
    }
    fn sample(&self, source: &[u8], stride: usize, pixels: &[AtomicU8]) {
        let width = self.source_size.0 as usize;
        for (dst, &row) in pixels.chunks_exact(self.columns.len()).zip(&self.rows) {
            let src = &source[row * stride..row * stride + width * 2];
            if width * 3 == self.columns.len() * 4 {
                // 1280 -> 960: each four UYVY pixels contribute their first three Y bytes.
                // Fixed chunks remove per-pixel LUT loads and bounds checks at this common size.
                for (src, dst) in src.chunks_exact(8).zip(dst.chunks_exact(3)) {
                    // One unaligned-safe word load, rather than three byte transactions
                    // against DMA-backed camera memory. The destination remains byte-atomic.
                    let word = u64::from_le_bytes(src.try_into().unwrap());
                    dst[0].store((word >> 8) as u8, Ordering::Relaxed);
                    dst[1].store((word >> 24) as u8, Ordering::Relaxed);
                    dst[2].store((word >> 40) as u8, Ordering::Relaxed);
                }
            } else if width == self.columns.len() * 2 {
                // Exact 2:1: take one Y byte from each UYVY pair, including odd output widths.
                for (src, dst) in src.chunks_exact(4).zip(dst) {
                    dst.store(src[1], Ordering::Relaxed);
                }
            } else {
                for (pixel, &column) in dst.iter().zip(&self.columns) {
                    pixel.store(src[column], Ordering::Relaxed);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn luma_sampler_matches_reference_for_fractional_integer_and_padded_rows() {
        let mut cases = vec![(1280, 720, 960, 540), (1280, 720, 640, 360)];
        for width in [2, 4, 6, 10, 16] {
            for height in [1, 3, 8] {
                for out_width in 1..=width {
                    for out_height in 1..=height {
                        cases.push((width, height, out_width, out_height));
                    }
                }
            }
        }
        for (width, height, out_width, out_height) in cases {
            for padding in [0, 1, 16] {
                let stride = width as usize * 2 + padding;
                // Distinct chroma/luma and padding values expose wrong byte and row choices.
                let source: Vec<u8> = (0..stride * height as usize)
                    .map(|i| ((i * 73 + i / stride * 17) % 251) as u8)
                    .collect();
                let pixels: Vec<AtomicU8> = (0..out_width * out_height)
                    .map(|_| AtomicU8::new(0))
                    .collect();
                LumaSampler::new(width, height, out_width, out_height)
                    .sample(&source, stride, &pixels);
                for y in 0..out_height as usize {
                    for x in 0..out_width as usize {
                        let expected = source[y * height as usize / out_height as usize * stride
                            + (x * width as usize / out_width as usize) * 2
                            + 1];
                        assert_eq!(
                            pixels[y * out_width as usize + x].load(Ordering::Relaxed),
                            expected,
                            "{width}x{height}->{out_width}x{out_height}, padding={padding}, ({x},{y})"
                        );
                    }
                }
            }
        }
    }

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
        // A failed map (dropped reservation) must not consume the next publication deadline.
        drop(ring.frame_due().unwrap());
        let reader = duck_frame_ring::Reader::open(&path).unwrap();
        ring.frame_due().unwrap().feed(
            &source[..8],
            4,
            4,
            8,
            (0, duck_frame_ring::TIMESTAMP_UNKNOWN),
        );
        assert!(reader.latest().is_none(), "invalid source must not publish");
        ring.frame_due()
            .unwrap()
            .feed(&source, 4, 4, 8, (0, duck_frame_ring::TIMESTAMP_UNKNOWN));
        {
            let mut inner = ring.inner.lock().unwrap();
            let active = inner.active.as_mut().unwrap();
            assert!(active.deadline.is_some());
            // Keep the rate-gate assertion independent of test-thread preemption.
            active.deadline = Some(Instant::now() + Duration::from_secs(3600));
        }
        assert!(
            ring.frame_due().is_none(),
            "early frames must not even be mapped"
        );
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
        assert!(ring.frame_due().is_none());
    }
}
