//! Fixed-layout little-endian shared-memory state and per-lease command regions,
//! plus Unix `SCM_RIGHTS` descriptor passing for `controller.claim`.
//!
//! All cross-process fields are naturally aligned with explicit padding so Rust
//! and Python (`ctypes` + `libatomic`) agree byte-for-byte on offsets and sizes.

use std::fs::{File, OpenOptions};
use std::io;
use std::mem::{offset_of, size_of};
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd, RawFd};
use std::os::unix::fs::OpenOptionsExt;
use std::path::{Path, PathBuf};
use std::ptr;
use std::sync::atomic::{AtomicU64, Ordering, fence};

use crate::command_outcome::CommandOutcome;
use duck_control::controller::{Command, Gains, JointCommand};
use duck_control::io::Sensors;
use duck_control::model::NUM_JOINTS;
use tokio::io::{AsyncWriteExt, Interest};
use tokio::net::unix::OwnedWriteHalf;

pub const SHM_ABI_VERSION: u32 = 2;
pub const SHM_STATE_MAGIC: [u8; 8] = *b"DUCKST02";
pub const SHM_CMD_MAGIC: [u8; 8] = *b"DUCKCM02";

pub const FEATURE_LOCKSTEP: u32 = 1 << 0;
pub const FEATURE_PER_JOINT_GAINS: u32 = 1 << 1;
pub const FEATURE_MEASURES_VELOCITY: u32 = 1 << 2;
pub const FEATURE_MEASURES_LOAD: u32 = 1 << 3;

pub const STATE_FLAG_TORQUE_ON: u32 = 1 << 0;
pub const STATE_FLAG_READY: u32 = 1 << 1;
pub const STATE_FLAG_FALLEN: u32 = 1 << 2;
pub const STATE_FLAG_IMU_READY: u32 = 1 << 3;
pub const STATE_FLAG_SENSORS_FRESH: u32 = 1 << 4;
pub const STATE_FLAG_CUSTOM_ACTIVE: u32 = 1 << 5;
pub const STATE_FLAG_LOCKSTEP_WAITING: u32 = 1 << 6;
/// Torque state is unconfirmed following a failed power transition.
pub const STATE_FLAG_TORQUE_UNKNOWN: u32 = 1 << 7;

const MAX_SEQLOCK_RETRIES: usize = 8;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct StateHeader {
    pub magic: [u8; 8],
    pub abi_version: u32,
    pub region_size: u32,
    pub joint_count: u32,
    pub feature_flags: u32,
    pub instance_id: u64,
    pub period_ns: u64,
    pub reserved: [u64; 3],
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct StatePayload {
    pub generation: u64,
    pub tick: u64,
    pub t_read_ns: u64,
    pub t_publish_ns: u64,
    pub owned_mask: u32,
    pub active_mode: u32,
    pub flags: u32,
    pub _pad0: u32,
    pub positions_rad: [f64; NUM_JOINTS],
    pub velocities_rad_s: [f64; NUM_JOINTS],
    pub currents_ma: [f64; NUM_JOINTS],
    pub command: CommandOutcome,
    pub gyro_rad_s: [f64; 3],
    pub gravity: [f64; 3],
    pub quat_wxyz: [f64; 4],
    pub confirmed_kp: [u8; 16],
    pub confirmed_kd: [u8; 16],
    pub confirmed_torque_limit: [u16; 16],
}

#[repr(C)]
pub struct StateSlot {
    pub seq: AtomicU64,
    pub payload: StatePayload,
}

#[repr(C)]
pub struct StateRegion {
    pub header: StateHeader,
    pub slot: StateSlot,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct CmdHeader {
    pub magic: [u8; 8],
    pub abi_version: u32,
    pub region_size: u32,
    pub joint_count: u32,
    pub leased_mask: u32,
    pub instance_id: u64,
    pub lease_generation: u64,
    pub token: [u8; 16],
    pub reserved: u64,
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct CmdPayload {
    pub command_seq: u64,
    pub lease_generation: u64,
    pub target_tick: u64,
    pub t_client_ns: u64,
    pub mask: u32,
    pub flags: u32,
    pub token: [u8; 16],
    pub positions_rad: [f64; NUM_JOINTS],
    pub kp: [u8; 16],
    pub kd: [u8; 16],
    pub torque_limit: [u16; 16],
    pub reserved: [u64; 1],
}

#[repr(C)]
pub struct CmdSlot {
    pub seq: AtomicU64,
    pub payload: CmdPayload,
}

#[repr(C)]
pub struct CmdRegion {
    pub header: CmdHeader,
    pub slot: CmdSlot,
}

const _: () = {
    assert!(size_of::<StateHeader>() == 64);
    assert!(offset_of!(StateRegion, slot) == 64);
    assert!(offset_of!(StateSlot, seq) == 0);
    assert!(offset_of!(StateSlot, payload) == 8);
    assert!(size_of::<StateRegion>() == 1008);

    assert!(size_of::<CmdHeader>() == 64);
    assert!(offset_of!(CmdRegion, slot) == 64);
    assert!(offset_of!(CmdSlot, seq) == 0);
    assert!(offset_of!(CmdSlot, payload) == 8);
    assert!(size_of::<CmdRegion>() == 320);
};

/// Daemon-owned shared-memory state region. Clients map `path` read-only.
pub struct StateShm {
    path: PathBuf,
    _file: File,
    ptr: *mut StateRegion,
    len: usize,
    instance_id: u64,
}

// SAFETY: `StateShm` owns its mmap allocation; the pointer is only written by the
// single control thread (protected by the seqlock protocol) and read-only metadata
// (`path`, `instance_id`) is immutable after construction.
unsafe impl Send for StateShm {}
unsafe impl Sync for StateShm {}

impl StateShm {
    pub fn create(
        path: PathBuf,
        instance_id: u64,
        period_ns: u64,
        feature_flags: u32,
    ) -> io::Result<Self> {
        let len = size_of::<StateRegion>();
        if let Some(parent) = path.parent() {
            let _ = std::fs::create_dir_all(parent);
        }
        let file = OpenOptions::new()
            .create(true)
            .truncate(true)
            .read(true)
            .write(true)
            .mode(0o644)
            .open(&path)?;
        file.set_len(len as u64)?;

        let mapped = unsafe {
            libc::mmap(
                ptr::null_mut(),
                len,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                file.as_raw_fd(),
                0,
            )
        };
        if mapped == libc::MAP_FAILED {
            return Err(io::Error::last_os_error());
        }
        let region_ptr = mapped.cast::<StateRegion>();
        let header = StateHeader {
            magic: SHM_STATE_MAGIC,
            abi_version: SHM_ABI_VERSION,
            region_size: len as u32,
            joint_count: NUM_JOINTS as u32,
            feature_flags,
            instance_id,
            period_ns,
            reserved: [0; 3],
        };
        unsafe {
            ptr::write_bytes(region_ptr.cast::<u8>(), 0, len);
            ptr::write_volatile(ptr::addr_of_mut!((*region_ptr).header), header);
            (*ptr::addr_of!((*region_ptr).slot.seq)).store(0, Ordering::Release);
        }
        Ok(Self {
            path,
            _file: file,
            ptr: region_ptr,
            len,
            instance_id,
        })
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    pub fn instance_id(&self) -> u64 {
        self.instance_id
    }

    pub fn region_size(&self) -> u32 {
        self.len as u32
    }

    #[allow(dead_code)]
    pub fn set_period_ns(&self, period_ns: u64) {
        unsafe {
            ptr::write_volatile(ptr::addr_of_mut!((*self.ptr).header.period_ns), period_ns);
        }
    }

    pub fn set_feature_flags(&self, feature_flags: u32) {
        unsafe {
            ptr::write_volatile(
                ptr::addr_of_mut!((*self.ptr).header.feature_flags),
                feature_flags,
            );
        }
    }

    pub fn feature_flags(&self) -> u32 {
        unsafe { ptr::read_volatile(ptr::addr_of!((*self.ptr).header.feature_flags)) }
    }

    pub fn period_ns(&self) -> u64 {
        unsafe { ptr::read_volatile(ptr::addr_of!((*self.ptr).header.period_ns)) }
    }

    /// Publish one state snapshot using the seqlock protocol.
    ///
    /// Builds the complete payload in a local staging buffer before opening the odd
    /// seqlock window so only odd-store, `memcpy`, and even-store execute while the slot
    /// is marked busy.
    ///
    /// # Safety / concurrency
    /// Must only be called from the single control-loop producer thread.
    pub fn publish(&self, payload: &StatePayload) {
        let staged = *payload;
        let len = size_of::<StatePayload>();
        unsafe {
            let seq = &*ptr::addr_of!((*self.ptr).slot.seq);
            let dst = ptr::addr_of_mut!((*self.ptr).slot.payload).cast::<libc::c_void>();
            let src = (&staged as *const StatePayload).cast::<libc::c_void>();
            let cur = seq.load(Ordering::Relaxed);
            // Odd = write in progress.
            seq.store(cur.wrapping_add(1), Ordering::Release);
            fence(Ordering::Release);
            libc::memcpy(dst, src, len);
            fence(Ordering::Release);
            // Even = stable.
            seq.store(cur.wrapping_add(2), Ordering::Release);
        }
    }

    #[cfg(test)]
    pub(crate) fn publish_with_window_delay(
        &self,
        payload: &StatePayload,
        delay: std::time::Duration,
    ) {
        let staged = *payload;
        let len = size_of::<StatePayload>();
        let half = len / 2;
        unsafe {
            let seq = &*ptr::addr_of!((*self.ptr).slot.seq);
            let dst = ptr::addr_of_mut!((*self.ptr).slot.payload).cast::<u8>();
            let src = (&staged as *const StatePayload).cast::<u8>();
            let cur = seq.load(Ordering::Relaxed);
            seq.store(cur.wrapping_add(1), Ordering::Release);
            fence(Ordering::Release);
            libc::memcpy(dst.cast(), src.cast(), half);
            std::thread::sleep(delay);
            libc::memcpy(dst.add(half).cast(), src.add(half).cast(), len - half);
            fence(Ordering::Release);
            seq.store(cur.wrapping_add(2), Ordering::Release);
        }
    }

    /// Build a `StatePayload` from control-loop quantities.
    #[allow(clippy::too_many_arguments)]
    pub fn build_payload(
        generation: u64,
        tick: u64,
        t_read_ns: u64,
        t_publish_ns: u64,
        owned_mask: u32,
        active_mode: u32,
        flags: u32,
        sensors: &Sensors,
        command: CommandOutcome,
        confirmed_gains: Option<[Gains; NUM_JOINTS]>,
    ) -> StatePayload {
        let mut confirmed_kp = [0u8; 16];
        let mut confirmed_kd = [0u8; 16];
        let mut confirmed_torque_limit = [0u16; 16];
        if let Some(gains) = confirmed_gains {
            for (i, g) in gains.iter().enumerate() {
                confirmed_kp[i] = g.kp;
                confirmed_kd[i] = g.kd;
                confirmed_torque_limit[i] = g.torque_limit;
            }
        }
        StatePayload {
            generation,
            tick,
            t_read_ns,
            t_publish_ns,
            owned_mask,
            active_mode,
            flags,
            _pad0: 0,
            positions_rad: sensors.positions,
            velocities_rad_s: sensors.velocities,
            currents_ma: sensors.currents_ma,
            command,
            gyro_rad_s: sensors.imu.gyro,
            gravity: sensors.imu.gravity,
            quat_wxyz: sensors.imu.quat,
            confirmed_kp,
            confirmed_kd,
            confirmed_torque_limit,
        }
    }
}

impl Drop for StateShm {
    fn drop(&mut self) {
        unsafe {
            libc::munmap(self.ptr.cast::<libc::c_void>(), self.len);
        }
        let _ = std::fs::remove_file(&self.path);
    }
}

/// Daemon-side mapping of one per-lease command memfd.
pub struct CmdShm {
    _fd: OwnedFd,
    ptr: *mut CmdRegion,
    len: usize,
}

// SAFETY: `CmdShm` exclusively owns its mmap handle on the daemon side and is only
// read from the single control thread (via seqlock Acquire reads).
unsafe impl Send for CmdShm {}

impl CmdShm {
    /// Create a fresh memfd sized for [`CmdRegion`], initialize its immutable header,
    /// mmap it for daemon reading, and return `(CmdShm, client_fd)` where `client_fd`
    /// is duplicated for `SCM_RIGHTS` transfer.
    pub fn create(
        instance_id: u64,
        lease_generation: u64,
        token: [u8; 16],
        leased_mask: u32,
    ) -> io::Result<(Self, OwnedFd)> {
        let len = size_of::<CmdRegion>();
        let raw_fd = unsafe { libc::memfd_create(c"duckctrl-cmd".as_ptr(), libc::MFD_CLOEXEC) };
        if raw_fd < 0 {
            return Err(io::Error::last_os_error());
        }
        let fd = unsafe { OwnedFd::from_raw_fd(raw_fd) };
        let rc = unsafe { libc::ftruncate(fd.as_raw_fd(), len as libc::off_t) };
        if rc != 0 {
            return Err(io::Error::last_os_error());
        }

        let mapped = unsafe {
            libc::mmap(
                ptr::null_mut(),
                len,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                fd.as_raw_fd(),
                0,
            )
        };
        if mapped == libc::MAP_FAILED {
            return Err(io::Error::last_os_error());
        }
        let region_ptr = mapped.cast::<CmdRegion>();
        let header = CmdHeader {
            magic: SHM_CMD_MAGIC,
            abi_version: SHM_ABI_VERSION,
            region_size: len as u32,
            joint_count: NUM_JOINTS as u32,
            leased_mask,
            instance_id,
            lease_generation,
            token,
            reserved: 0,
        };
        unsafe {
            ptr::write_bytes(region_ptr.cast::<u8>(), 0, len);
            ptr::write_volatile(ptr::addr_of_mut!((*region_ptr).header), header);
            (*ptr::addr_of!((*region_ptr).slot.seq)).store(0, Ordering::Release);
        }

        let dup_raw = unsafe { libc::fcntl(fd.as_raw_fd(), libc::F_DUPFD_CLOEXEC, 0) };
        if dup_raw < 0 {
            unsafe {
                libc::munmap(mapped, len);
            }
            return Err(io::Error::last_os_error());
        }
        let client_fd = unsafe { OwnedFd::from_raw_fd(dup_raw) };

        Ok((
            Self {
                _fd: fd,
                ptr: region_ptr,
                len,
            },
            client_fd,
        ))
    }

    /// Non-blocking bounded-retry seqlock read of the command slot.
    /// Returns `Ok(None)` if no frame has been written yet (`seq == 0`).
    pub fn try_read(&self) -> Result<Option<CmdPayload>, &'static str> {
        unsafe {
            let seq = &*ptr::addr_of!((*self.ptr).slot.seq);
            for _ in 0..MAX_SEQLOCK_RETRIES {
                let s1 = seq.load(Ordering::Acquire);
                if s1 == 0 {
                    return Ok(None);
                }
                if s1 & 1 != 0 {
                    std::hint::spin_loop();
                    continue;
                }
                fence(Ordering::Acquire);
                let mut payload = std::mem::MaybeUninit::<CmdPayload>::uninit();
                libc::memcpy(
                    payload.as_mut_ptr().cast::<libc::c_void>(),
                    ptr::addr_of!((*self.ptr).slot.payload).cast::<libc::c_void>(),
                    size_of::<CmdPayload>(),
                );
                fence(Ordering::Acquire);
                let s2 = seq.load(Ordering::Acquire);
                if s1 == s2 {
                    return Ok(Some(payload.assume_init()));
                }
            }
        }
        Err("command seqlock contention")
    }
}

impl Drop for CmdShm {
    fn drop(&mut self) {
        unsafe {
            libc::munmap(self.ptr.cast::<libc::c_void>(), self.len);
        }
    }
}

impl CmdPayload {
    pub fn to_command(&self) -> Command {
        Command {
            joints: std::array::from_fn(|i| JointCommand {
                position_rad: self.positions_rad[i],
                gains: Gains {
                    kp: self.kp[i],
                    kd: self.kd[i],
                    torque_limit: self.torque_limit[i],
                },
            }),
        }
    }
}

/// Fill `buf` from the kernel CSPRNG (`getrandom`).
pub fn fill_random(buf: &mut [u8]) -> io::Result<()> {
    let mut off = 0;
    while off < buf.len() {
        let rc = unsafe {
            libc::getrandom(
                buf[off..].as_mut_ptr().cast::<libc::c_void>(),
                buf.len() - off,
                0,
            )
        };
        if rc < 0 {
            let err = io::Error::last_os_error();
            if err.kind() == io::ErrorKind::Interrupted {
                continue;
            }
            return Err(err);
        }
        off += rc as usize;
    }
    Ok(())
}

pub fn random_u64() -> u64 {
    let mut b = [0u8; 8];
    if fill_random(&mut b).is_ok() {
        let v = u64::from_le_bytes(b);
        if v != 0 {
            return v;
        }
    }
    // Fallback if getrandom ever returned 0.
    (std::process::id() as u64) ^ 0x9e37_79b9_7f4a_7c15
}

pub fn random_token() -> io::Result<[u8; 16]> {
    let mut tok = [0u8; 16];
    loop {
        fill_random(&mut tok)?;
        if tok != [0u8; 16] {
            return Ok(tok);
        }
    }
}

pub fn encode_token(token: &[u8; 16]) -> String {
    const HEX: &[u8; 16] = b"0123456789abcdef";
    let mut out = String::with_capacity(32);
    for &b in token {
        out.push(HEX[(b >> 4) as usize] as char);
        out.push(HEX[(b & 0x0f) as usize] as char);
    }
    out
}

pub fn decode_token(hex: &str) -> Result<[u8; 16], &'static str> {
    if hex.len() != 32 {
        return Err("token must be 32 hex characters");
    }
    let bytes = hex.as_bytes();
    let mut out = [0u8; 16];
    for i in 0..16 {
        let hi = hex_nibble(bytes[2 * i])?;
        let lo = hex_nibble(bytes[2 * i + 1])?;
        out[i] = (hi << 4) | lo;
    }
    if out == [0u8; 16] {
        return Err("zero token is invalid");
    }
    Ok(out)
}

fn hex_nibble(b: u8) -> Result<u8, &'static str> {
    match b {
        b'0'..=b'9' => Ok(b - b'0'),
        b'a'..=b'f' => Ok(b - b'a' + 10),
        b'A'..=b'F' => Ok(b - b'A' + 10),
        _ => Err("invalid hex character in token"),
    }
}

/// Send a serialized JSON-RPC line on `write_half` with `fd` attached via `SCM_RIGHTS`.
pub async fn write_line_with_fd(
    write_half: &mut OwnedWriteHalf,
    line: &[u8],
    fd: RawFd,
) -> io::Result<()> {
    assert!(!line.is_empty(), "SCM_RIGHTS requires at least one payload byte");
    let stream = write_half.as_ref();
    let sent = loop {
        stream.writable().await?;
        match stream.try_io(Interest::WRITABLE, || sendmsg_with_fd(stream.as_raw_fd(), line, fd)) {
            Ok(n) => break n,
            Err(e) if e.kind() == io::ErrorKind::WouldBlock => continue,
            Err(e) => return Err(e),
        }
    };
    if sent < line.len() {
        write_half.write_all(&line[sent..]).await?;
    }
    write_half.flush().await
}

fn sendmsg_with_fd(sock_fd: RawFd, data: &[u8], attach_fd: RawFd) -> io::Result<usize> {
    let mut iov = libc::iovec {
        iov_base: data.as_ptr() as *mut libc::c_void,
        iov_len: data.len(),
    };
    let cmsg_space = unsafe { libc::CMSG_SPACE(size_of::<RawFd>() as u32) as usize };
    let mut cmsg_buf = vec![0u64; cmsg_space.div_ceil(size_of::<u64>())];
    let mut msg: libc::msghdr = unsafe { std::mem::zeroed() };
    msg.msg_iov = &mut iov;
    msg.msg_iovlen = 1;
    msg.msg_control = cmsg_buf.as_mut_ptr().cast::<libc::c_void>();
    msg.msg_controllen = cmsg_space as _;

    unsafe {
        let cmsg = libc::CMSG_FIRSTHDR(&msg);
        assert!(!cmsg.is_null(), "CMSG_FIRSTHDR returned null");
        (*cmsg).cmsg_level = libc::SOL_SOCKET;
        (*cmsg).cmsg_type = libc::SCM_RIGHTS;
        (*cmsg).cmsg_len = libc::CMSG_LEN(size_of::<RawFd>() as u32) as _;
        ptr::copy_nonoverlapping(
            (&attach_fd as *const RawFd).cast::<u8>(),
            libc::CMSG_DATA(cmsg),
            size_of::<RawFd>(),
        );
    }

    let rc = unsafe { libc::sendmsg(sock_fd, &msg, libc::MSG_NOSIGNAL) };
    if rc < 0 {
        Err(io::Error::last_os_error())
    } else {
        Ok(rc as usize)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use tokio::net::UnixStream;

    fn recvmsg_with_fd(sock_fd: RawFd, buf: &mut [u8]) -> io::Result<(usize, Option<OwnedFd>)> {
        let mut iov = libc::iovec {
            iov_base: buf.as_mut_ptr().cast::<libc::c_void>(),
            iov_len: buf.len(),
        };
        let cmsg_space = unsafe { libc::CMSG_SPACE(size_of::<RawFd>() as u32) as usize };
        let mut cmsg_buf = vec![0u64; cmsg_space.div_ceil(size_of::<u64>())];
        let mut msg: libc::msghdr = unsafe { std::mem::zeroed() };
        msg.msg_iov = &mut iov;
        msg.msg_iovlen = 1;
        msg.msg_control = cmsg_buf.as_mut_ptr().cast::<libc::c_void>();
        msg.msg_controllen = cmsg_space as _;

        let rc = unsafe { libc::recvmsg(sock_fd, &mut msg, 0) };
        if rc < 0 {
            return Err(io::Error::last_os_error());
        }
        let mut received_fd = None;
        unsafe {
            let mut cmsg = libc::CMSG_FIRSTHDR(&msg);
            while !cmsg.is_null() {
                if (*cmsg).cmsg_level == libc::SOL_SOCKET && (*cmsg).cmsg_type == libc::SCM_RIGHTS {
                    let mut raw: RawFd = -1;
                    ptr::copy_nonoverlapping(
                        libc::CMSG_DATA(cmsg),
                        (&mut raw as *mut RawFd).cast::<u8>(),
                        size_of::<RawFd>(),
                    );
                    received_fd = Some(OwnedFd::from_raw_fd(raw));
                    break;
                }
                cmsg = libc::CMSG_NXTHDR(&msg, cmsg);
            }
        }
        Ok((rc as usize, received_fd))
    }

    #[tokio::test]
    async fn scm_rights_passes_cmd_memfd_and_seqlock_reads_payload() {
        let token = random_token().unwrap();
        assert_eq!(decode_token(&encode_token(&token)).unwrap(), token);

        let (daemon_cmd, client_fd) = CmdShm::create(42, 7, token, 0b101).unwrap();
        assert!(daemon_cmd.try_read().unwrap().is_none());

        let (server, client) = UnixStream::pair().unwrap();
        let (_, mut write_half) = server.into_split();
        let line = b"{\"ok\":true}\n";
        let send_task = tokio::spawn(async move {
            write_line_with_fd(&mut write_half, line, client_fd.as_raw_fd())
                .await
                .unwrap();
        });

        client.readable().await.unwrap();
        let mut buf = [0u8; 128];
        let (n, received_fd) = client
            .try_io(Interest::READABLE, || recvmsg_with_fd(client.as_raw_fd(), &mut buf))
            .unwrap();
        send_task.await.unwrap();
        assert_eq!(&buf[..n], line);
        let received_fd = received_fd.expect("expected memfd via SCM_RIGHTS");

        // Client mmaps received memfd and writes a command frame with seqlock.
        let len = size_of::<CmdRegion>();
        let mapped = unsafe {
            libc::mmap(
                ptr::null_mut(),
                len,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                received_fd.as_raw_fd(),
                0,
            )
        };
        assert_ne!(mapped, libc::MAP_FAILED);
        let region = mapped.cast::<CmdRegion>();
        unsafe {
            let hdr = ptr::read_volatile(ptr::addr_of!((*region).header));
            assert_eq!(hdr.magic, SHM_CMD_MAGIC);
            assert_eq!(hdr.instance_id, 42);
            assert_eq!(hdr.lease_generation, 7);
            assert_eq!(hdr.leased_mask, 0b101);
            assert_eq!(hdr.token, token);

            let mut payload = CmdPayload {
                command_seq: 1,
                lease_generation: 7,
                target_tick: 100,
                t_client_ns: 123456,
                mask: 0b101,
                flags: 0,
                token,
                positions_rad: [0.0; NUM_JOINTS],
                kp: [5; 16],
                kd: [0; 16],
                torque_limit: [1000; 16],
                reserved: [0; 1],
            };
            payload.positions_rad[0] = 0.25;
            payload.positions_rad[2] = -0.35;
            payload.kp[2] = 11;

            let seq = &*ptr::addr_of!((*region).slot.seq);
            seq.store(1, Ordering::Release);
            fence(Ordering::Release);
            ptr::write_volatile(ptr::addr_of_mut!((*region).slot.payload), payload);
            fence(Ordering::Release);
            seq.store(2, Ordering::Release);
            libc::munmap(mapped, len);
        }

        let read = daemon_cmd.try_read().unwrap().expect("expected payload");
        assert_eq!(read.command_seq, 1);
        assert_eq!(read.lease_generation, 7);
        assert_eq!(read.positions_rad[0], 0.25);
        assert_eq!(read.positions_rad[2], -0.35);
        assert_eq!(read.kp[2], 11);
    }

    #[test]
    fn state_shm_publishes_and_cleans_up_file() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("state.shm");
        {
            let shm = StateShm::create(path.clone(), 999, 20_000_000, FEATURE_LOCKSTEP).unwrap();
            assert!(path.exists());
            let payload = StateShm::build_payload(
                3,
                10,
                1000,
                1050,
                0b11,
                4,
                STATE_FLAG_READY | STATE_FLAG_TORQUE_ON,
                &Sensors::default(),
                CommandOutcome { transmitted_targets_rad: [0.1; NUM_JOINTS], ..Default::default() },
                None,
            );
            shm.publish(&payload);
            let mapped = unsafe {
                let f = File::open(&path).unwrap();
                libc::mmap(
                    ptr::null_mut(),
                    size_of::<StateRegion>(),
                    libc::PROT_READ,
                    libc::MAP_SHARED,
                    f.as_raw_fd(),
                    0,
                )
            };
            assert_ne!(mapped, libc::MAP_FAILED);
            unsafe {
                let reg = mapped.cast::<StateRegion>();
                let seq = (*ptr::addr_of!((*reg).slot.seq)).load(Ordering::Acquire);
                assert_eq!(seq, 2);
                let hdr = ptr::read_volatile(ptr::addr_of!((*reg).header));
                assert_eq!(hdr.magic, SHM_STATE_MAGIC);
                assert_eq!(hdr.instance_id, 999);
                let p = ptr::read_volatile(ptr::addr_of!((*reg).slot.payload));
                assert_eq!(p.tick, 10);
                assert_eq!(p.owned_mask, 0b11);
                assert_eq!(p.command.transmitted_targets_rad[0], 0.1);
                libc::munmap(mapped, size_of::<StateRegion>());
            }
        }
        assert!(!path.exists(), "state shm file removed on drop");
    }

    #[test]
    fn delayed_publish_window_never_exposes_a_torn_state_payload() {
        use std::sync::{
            Arc,
            atomic::{AtomicBool, Ordering as AO},
        };
        use std::time::{Duration, Instant};

        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("state-delay.shm");
        let shm = Arc::new(StateShm::create(path.clone(), 77, 20_000_000, 0).unwrap());
        let done = Arc::new(AtomicBool::new(false));
        let done_reader = Arc::clone(&done);
        let reader_path = path.clone();

        let reader = std::thread::spawn(move || {
            let f = File::open(&reader_path).unwrap();
            let mapped = unsafe {
                libc::mmap(
                    ptr::null_mut(),
                    size_of::<StateRegion>(),
                    libc::PROT_READ,
                    libc::MAP_SHARED,
                    f.as_raw_fd(),
                    0,
                )
            };
            assert_ne!(mapped, libc::MAP_FAILED);
            let reg = mapped.cast::<StateRegion>();
            let mut ok_reads = 0usize;
            let mut busy_hits = 0usize;
            while !done_reader.load(AO::Acquire) {
                let start = Instant::now();
                let mut spins = 0u32;
                let mut got = None;
                loop {
                    let s1 = unsafe { (*ptr::addr_of!((*reg).slot.seq)).load(Ordering::Acquire) };
                    if s1 == 0 {
                        break;
                    }
                    if s1 & 1 == 0 {
                        fence(Ordering::Acquire);
                        let mut p = std::mem::MaybeUninit::<StatePayload>::uninit();
                        unsafe {
                            libc::memcpy(
                                p.as_mut_ptr().cast(),
                                ptr::addr_of!((*reg).slot.payload).cast(),
                                size_of::<StatePayload>(),
                            );
                        }
                        fence(Ordering::Acquire);
                        let s2 =
                            unsafe { (*ptr::addr_of!((*reg).slot.seq)).load(Ordering::Acquire) };
                        if s1 == s2 {
                            got = Some(unsafe { p.assume_init() });
                            break;
                        }
                    }
                    if spins < 32 {
                        std::hint::spin_loop();
                        spins += 1;
                    } else {
                        std::thread::yield_now();
                    }
                    if start.elapsed() >= Duration::from_millis(2) {
                        busy_hits += 1;
                        break;
                    }
                }
                if let Some(p) = got {
                    let n = p.tick;
                    assert_eq!(p.generation, n);
                    assert_eq!(p.t_read_ns, n);
                    assert_eq!(p.t_publish_ns, n);
                    assert!(p.positions_rad.iter().all(|&v| v == n as f64));
                    assert!(p.command.transmitted_targets_rad.iter().all(|&v| v == n as f64));
                    assert_eq!(p.command.applied_tick, n);
                    ok_reads += 1;
                }
            }
            unsafe {
                libc::munmap(mapped, size_of::<StateRegion>());
            }
            (ok_reads, busy_hits)
        });

        for n in 1..=20u64 {
            let mut sensors = Sensors::default();
            sensors.positions.fill(n as f64);
            let payload = StateShm::build_payload(
                n,
                n,
                n,
                n,
                0,
                2,
                0,
                &sensors,
                CommandOutcome {
                    transmitted_targets_rad: [n as f64; NUM_JOINTS],
                    applied_tick: n,
                    ..Default::default()
                },
                None,
            );
            let delay = if n % 5 == 0 {
                Duration::from_millis(4)
            } else {
                Duration::from_micros(600)
            };
            shm.publish_with_window_delay(&payload, delay);
            std::thread::sleep(Duration::from_millis(1));
        }
        done.store(true, AO::Release);
        let (ok_reads, busy_hits) = reader.join().unwrap();
        assert!(ok_reads > 0, "expected successful reads");
        assert!(busy_hits > 0, "expected busy timeout on 4 ms sleep window");
    }
}
