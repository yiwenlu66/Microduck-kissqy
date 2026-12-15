//! Shared camera frames. Version 2 uses native little-endian, aligned 64-bit atomics.
//! Single writer; readers receive owned copies and never hold a slot hostage.
#![cfg(target_os = "linux")]
use std::{
    fs::{File, OpenOptions},
    io,
    os::{fd::AsRawFd, unix::fs::OpenOptionsExt},
    path::Path,
    ptr::NonNull,
    sync::atomic::{AtomicU8, AtomicU64, Ordering, fence},
};

const HEADER: usize = 64;
const SLOT_HEADER: usize = 72;
const MAGIC: &[u8; 8] = b"DUCKFRM2";
const PROT_READ: i32 = 1;
const PROT_WRITE: i32 = 2;
const MAP_SHARED: i32 = 1;
const LOCK_EX: i32 = 2;
const LOCK_NB: i32 = 4;
unsafe extern "C" {
    fn mmap(addr: *mut u8, len: usize, prot: i32, flags: i32, fd: i32, offset: i64) -> *mut u8;
    fn munmap(addr: *mut u8, len: usize) -> i32;
    fn flock(fd: i32, operation: i32) -> i32;
}

struct Mapping {
    p: NonNull<u8>,
    len: usize,
}
// All shared mutable bytes are accessed atomically. Each slot has one writer.
unsafe impl Send for Mapping {}
unsafe impl Sync for Mapping {}
impl Mapping {
    fn new(file: &File, len: usize, writable: bool) -> io::Result<Self> {
        let p = unsafe {
            mmap(
                std::ptr::null_mut(),
                len,
                PROT_READ | if writable { PROT_WRITE } else { 0 },
                MAP_SHARED,
                file.as_raw_fd(),
                0,
            )
        };
        if p as isize == -1 {
            return Err(io::Error::last_os_error());
        }
        Ok(Self {
            p: NonNull::new(p).ok_or_else(|| io::Error::other("null mmap"))?,
            len,
        })
    }
    fn seq(&self, offset: usize) -> &AtomicU64 {
        unsafe { &*self.p.as_ptr().add(offset).cast::<AtomicU64>() }
    }
    fn put(&self, offset: usize, data: &[u8]) {
        for (i, b) in data.iter().enumerate() {
            unsafe { &*self.p.as_ptr().add(offset + i).cast::<AtomicU8>() }
                .store(*b, Ordering::Relaxed);
        }
    }
    fn get(&self, offset: usize, data: &mut [u8]) {
        for (i, b) in data.iter_mut().enumerate() {
            *b = unsafe { &*self.p.as_ptr().add(offset + i).cast::<AtomicU8>() }
                .load(Ordering::Relaxed);
        }
    }
}
impl Drop for Mapping {
    fn drop(&mut self) {
        unsafe {
            munmap(self.p.as_ptr(), self.len);
        }
    }
}

/// Capture time provenance. Driver means reconstructed from a camera PTS; see mediad docs.
pub const TIMESTAMP_UNKNOWN: u32 = 0;
pub const TIMESTAMP_DRIVER: u32 = 1;
pub const TIMESTAMP_ESTIMATED: u32 = 2;
pub const TIMESTAMP_INVALID: u32 = 4;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Frame {
    pub sequence: u64,
    /// Capture timestamp if known, CLOCK_MONOTONIC nanoseconds; 0 means unknown.
    pub capture_ns: u64,
    /// 0 means unknown, not a measurement.
    pub exposure_start_ns: u64,
    pub exposure_end_ns: u64,
    pub width: u32,
    pub height: u32,
    pub stride: u32,
    /// V4L2 fourcc, e.g. u32::from_le_bytes(*b"GREY").
    pub format: u32,
    pub exposure_lines: u32,
    pub gain: u32,
    /// One of the TIMESTAMP_* provenance values.
    pub timestamp_flags: u32,
    pub data: Vec<u8>,
}

/// Metadata for a producer that generates pixels directly into a ring slot.
/// The writer assigns the sequence; payload length is `stride * height`.
#[derive(Debug, Clone, Copy)]
pub struct FrameMetadata {
    pub capture_ns: u64,
    pub exposure_start_ns: u64,
    pub exposure_end_ns: u64,
    pub width: u32,
    pub height: u32,
    pub stride: u32,
    pub format: u32,
    pub exposure_lines: u32,
    pub gain: u32,
    pub timestamp_flags: u32,
}
impl From<&Frame> for FrameMetadata {
    fn from(frame: &Frame) -> Self {
        Self {
            capture_ns: frame.capture_ns,
            exposure_start_ns: frame.exposure_start_ns,
            exposure_end_ns: frame.exposure_end_ns,
            width: frame.width,
            height: frame.height,
            stride: frame.stride,
            format: frame.format,
            exposure_lines: frame.exposure_lines,
            gain: frame.gain,
            timestamp_flags: frame.timestamp_flags,
        }
    }
}

fn u32_at(b: &[u8], off: usize) -> u32 {
    u32::from_le_bytes(b[off..off + 4].try_into().unwrap())
}
fn u64_at(b: &[u8], off: usize) -> u64 {
    u64::from_le_bytes(b[off..off + 8].try_into().unwrap())
}
fn invalid(s: &str) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidData, s)
}
fn dimensions(slots: u32, capacity: u32) -> io::Result<(usize, usize)> {
    if !(2..=64).contains(&slots) || capacity == 0 || capacity > 64 * 1024 * 1024 {
        return Err(invalid("invalid ring dimensions"));
    }
    let slot_size = (SLOT_HEADER + capacity as usize + 7) & !7;
    Ok((slot_size, HEADER + slots as usize * slot_size))
}

pub struct Writer {
    map: Mapping,
    _lock: File,
    slots: usize,
    capacity: usize,
    slot_size: usize,
    next: u64,
}
impl Writer {
    /// Publish by atomic rename. An old reader keeps its old mapping and must reopen on restart.
    pub fn create(path: &Path, slots: u32, capacity: u32) -> io::Result<Self> {
        let (slot_size, len) = dimensions(slots, capacity)?;
        let lock_path = path.with_extension("lock");
        let lock = OpenOptions::new()
            .create(true)
            .write(true)
            .mode(0o660)
            .open(lock_path)?;
        if unsafe { flock(lock.as_raw_fd(), LOCK_EX | LOCK_NB) } != 0 {
            return Err(io::Error::last_os_error());
        }
        let tmp = path.with_extension(format!("tmp.{}", std::process::id()));
        let result = (|| {
            let file = OpenOptions::new()
                .create_new(true)
                .read(true)
                .write(true)
                .mode(0o640)
                .open(&tmp)?;
            file.set_len(len as u64)?;
            let map = Mapping::new(&file, len, true)?;
            let mut header = [0u8; HEADER];
            header[..8].copy_from_slice(MAGIC);
            header[8..12].copy_from_slice(&2u32.to_le_bytes());
            header[12..16].copy_from_slice(&slots.to_le_bytes());
            header[16..20].copy_from_slice(&capacity.to_le_bytes());
            header[20..24].copy_from_slice(&(slot_size as u32).to_le_bytes());
            map.put(0, &header);
            std::fs::rename(&tmp, path)?;
            Ok(Self {
                map,
                _lock: lock,
                slots: slots as usize,
                capacity: capacity as usize,
                slot_size,
                next: 1,
            })
        })();
        if result.is_err() {
            let _ = std::fs::remove_file(tmp);
        }
        result
    }
    pub fn write(&mut self, frame: &Frame) -> io::Result<u64> {
        if frame.data.len() > self.capacity
            || frame.data.len() != frame.stride as usize * frame.height as usize
        {
            return Err(invalid(
                "frame length must equal stride * height and fit capacity",
            ));
        }
        self.write_with(&FrameMetadata::from(frame), |pixels| {
            for (dst, src) in pixels.iter().zip(&frame.data) {
                dst.store(*src, Ordering::Relaxed);
            }
        })
    }
    /// Fill all payload bytes while the slot is odd, then publish once. The callback must
    /// initialize every byte. Byte atomics preserve compatibility with concurrent v2 readers;
    /// a normal mutable byte slice or wider atomic stores would introduce data races.
    /// A panicking callback leaves the slot odd (unpublished) and does not advance sequence.
    pub fn write_with(
        &mut self,
        frame: &FrameMetadata,
        fill: impl FnOnce(&[AtomicU8]),
    ) -> io::Result<u64> {
        let len = (frame.stride as usize)
            .checked_mul(frame.height as usize)
            .filter(|len| *len <= self.capacity)
            .ok_or_else(|| invalid("frame must fit capacity"))?;
        if self.next > u64::MAX / 2 {
            return Err(invalid("sequence exhausted"));
        }
        let seq = self.next;
        let off = HEADER + (seq as usize % self.slots) * self.slot_size;
        self.map.seq(off).store(seq * 2 - 1, Ordering::SeqCst);
        // The seq-cst fence prevents pixels from becoming visible before the odd marker.
        fence(Ordering::SeqCst);
        let mut h = [0u8; SLOT_HEADER - 8];
        h[0..8].copy_from_slice(&seq.to_le_bytes());
        h[8..16].copy_from_slice(&frame.capture_ns.to_le_bytes());
        h[16..24].copy_from_slice(&frame.exposure_start_ns.to_le_bytes());
        h[24..32].copy_from_slice(&frame.exposure_end_ns.to_le_bytes());
        for (off, v) in [
            (32, frame.width),
            (36, frame.height),
            (40, frame.stride),
            (44, frame.format),
            (48, frame.exposure_lines),
            (52, frame.gain),
            (56, frame.timestamp_flags),
        ] {
            h[off..off + 4].copy_from_slice(&v.to_le_bytes());
        }
        self.map.put(off + 8, &h);
        let pixels = unsafe {
            std::slice::from_raw_parts(
                self.map
                    .p
                    .as_ptr()
                    .add(off + SLOT_HEADER)
                    .cast::<AtomicU8>(),
                len,
            )
        };
        fill(pixels);
        self.map.seq(off).store(seq * 2, Ordering::Release);
        self.next += 1;
        Ok(seq)
    }
}

pub struct Reader {
    map: Mapping,
    slots: usize,
    capacity: usize,
    slot_size: usize,
    seen: AtomicU64,
}
impl Reader {
    pub fn open(path: &Path) -> io::Result<Self> {
        let file = File::open(path)?;
        let len = usize::try_from(file.metadata()?.len()).map_err(|_| invalid("oversized file"))?;
        if len < HEADER {
            return Err(invalid("short ring"));
        }
        let map = Mapping::new(&file, len, false)?;
        let mut h = [0; HEADER];
        map.get(0, &mut h);
        if &h[..8] != MAGIC || u32_at(&h, 8) != 2 {
            return Err(invalid("unknown ring version"));
        }
        let slots = u32_at(&h, 12);
        let capacity = u32_at(&h, 16);
        let (slot_size, expected) = dimensions(slots, capacity)?;
        if expected != len || u32_at(&h, 20) as usize != slot_size {
            return Err(invalid("invalid ring size"));
        }
        Ok(Self {
            map,
            slots: slots as usize,
            capacity: capacity as usize,
            slot_size,
            seen: AtomicU64::new(0),
        })
    }
    /// A concurrent overwrite is discarded; None also means no frame published yet.
    pub fn latest(&self) -> Option<Frame> {
        let mut best = None;
        for slot in 0..self.slots {
            let off = HEADER + slot * self.slot_size;
            let first = self.map.seq(off).load(Ordering::Acquire);
            if first == 0 || first & 1 != 0 {
                continue;
            }
            let mut h = [0u8; SLOT_HEADER - 8];
            self.map.get(off + 8, &mut h);
            let id = u64_at(&h, 0);
            let height = u32_at(&h, 36);
            let stride = u32_at(&h, 40);
            let Some(len) = (height as usize)
                .checked_mul(stride as usize)
                .filter(|n| *n <= self.capacity)
            else {
                continue;
            };
            let mut data = vec![0; len];
            self.map.get(off + SLOT_HEADER, &mut data);
            fence(Ordering::Acquire);
            let second = self.map.seq(off).load(Ordering::Relaxed);
            if first != second || id != first / 2 {
                continue;
            }
            let f = Frame {
                sequence: id,
                capture_ns: u64_at(&h, 8),
                exposure_start_ns: u64_at(&h, 16),
                exposure_end_ns: u64_at(&h, 24),
                width: u32_at(&h, 32),
                height,
                stride,
                format: u32_at(&h, 44),
                exposure_lines: u32_at(&h, 48),
                gain: u32_at(&h, 52),
                timestamp_flags: u32_at(&h, 56),
                data,
            };
            if best.as_ref().is_none_or(|old: &Frame| old.sequence < id) {
                best = Some(f);
            }
        }
        best.filter(|f| f.sequence >= self.seen.fetch_max(f.sequence, Ordering::Relaxed))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn generated_payload_is_published_once_and_panic_stays_unpublished() {
        let path =
            std::env::temp_dir().join(format!("duck-frame-ring-fill-{}", std::process::id()));
        let mut writer = Writer::create(&path, 2, 4).unwrap();
        let reader = Reader::open(&path).unwrap();
        let metadata = FrameMetadata {
            capture_ns: 123,
            exposure_start_ns: 0,
            exposure_end_ns: 0,
            width: 4,
            height: 1,
            stride: 4,
            format: u32::from_le_bytes(*b"GREY"),
            exposure_lines: 0,
            gain: 0,
            timestamp_flags: TIMESTAMP_DRIVER,
        };
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            writer
                .write_with(&metadata, |pixels| {
                    pixels[0].store(99, Ordering::Relaxed);
                    panic!("partial producer");
                })
                .unwrap();
        }));
        assert!(result.is_err());
        assert!(reader.latest().is_none());
        assert_eq!(
            writer
                .write_with(&metadata, |pixels| {
                    assert!(reader.latest().is_none(), "in-progress slot must be odd");
                    for (i, pixel) in pixels.iter().enumerate() {
                        pixel.store(i as u8, Ordering::Relaxed);
                    }
                })
                .unwrap(),
            1
        );
        let frame = reader.latest().unwrap();
        assert_eq!(frame.sequence, 1);
        assert_eq!(frame.capture_ns, 123);
        assert_eq!(frame.timestamp_flags, TIMESTAMP_DRIVER);
        assert_eq!(frame.data, [0, 1, 2, 3]);
        assert!(
            writer
                .write_with(
                    &FrameMetadata {
                        height: 2,
                        ..metadata
                    },
                    |_| unreachable!()
                )
                .is_err()
        );
        drop(writer);
        let _ = std::fs::remove_file(&path);
        let _ = std::fs::remove_file(path.with_extension("lock"));
    }

    #[test]
    fn odd_and_mismatched_slots_are_rejected() {
        let path =
            std::env::temp_dir().join(format!("duck-frame-ring-torn-{}", std::process::id()));
        let mut writer = Writer::create(&path, 2, 4).unwrap();
        writer
            .write(&Frame {
                sequence: 0,
                capture_ns: 1,
                exposure_start_ns: 0,
                exposure_end_ns: 0,
                width: 4,
                height: 1,
                stride: 4,
                format: u32::from_le_bytes(*b"GREY"),
                exposure_lines: 0,
                gain: 0,
                timestamp_flags: TIMESTAMP_UNKNOWN,
                data: vec![1; 4],
            })
            .unwrap();
        let reader = Reader::open(&path).unwrap();
        let off = HEADER + writer.slot_size;
        assert_eq!(reader.latest().unwrap().sequence, 1);
        writer.map.seq(off).store(3, Ordering::SeqCst);
        assert!(reader.latest().is_none());
        writer.map.seq(off).store(4, Ordering::SeqCst);
        assert!(reader.latest().is_none()); // committed marker no longer matches metadata
        drop(writer);
        let _ = std::fs::remove_file(&path);
        let _ = std::fs::remove_file(path.with_extension("lock"));
    }
    #[test]
    fn concurrent_readers_never_accept_torn_frames() {
        let path =
            std::env::temp_dir().join(format!("duck-frame-ring-test-{}", std::process::id()));
        let mut writer = Writer::create(&path, 3, 8192).unwrap();
        assert!(Writer::create(&path, 3, 8192).is_err());
        let readers: Vec<_> = (0..4)
            .map(|_| {
                let reader = Reader::open(&path).unwrap();
                std::thread::spawn(move || {
                    let mut last = 0;
                    for _ in 0..3000 {
                        if let Some(f) = reader.latest() {
                            assert!(f.sequence >= last);
                            last = f.sequence;
                            assert_eq!(f.capture_ns, f.sequence * 1000);
                            assert_eq!(f.timestamp_flags, TIMESTAMP_DRIVER);
                            assert!(f.data.iter().all(|b| *b == f.sequence as u8));
                        }
                    }
                })
            })
            .collect();
        for i in 1..=500 {
            writer
                .write(&Frame {
                    sequence: 0,
                    capture_ns: i * 1000,
                    exposure_start_ns: 0,
                    exposure_end_ns: 0,
                    width: 128,
                    height: 64,
                    stride: 128,
                    format: u32::from_le_bytes(*b"GREY"),
                    exposure_lines: 0,
                    gain: 0,
                    timestamp_flags: TIMESTAMP_DRIVER,
                    data: vec![i as u8; 8192],
                })
                .unwrap();
        }
        for r in readers {
            r.join().unwrap();
        }
        drop(writer);
        let _ = std::fs::remove_file(&path);
        let _ = std::fs::remove_file(path.with_extension("lock"));
    }
}
