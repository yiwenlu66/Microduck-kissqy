//! Deterministic fake camera used to exercise independent processes.
use duck_frame_ring::{Frame, Writer};
use std::{path::Path, time::Duration};
fn main() {
    let path = std::env::args().nth(1).expect("ring path");
    let mut writer = Writer::create(Path::new(&path), 3, 8192).unwrap();
    for i in 1..=3000u64 {
        writer
            .write(&Frame {
                sequence: 0,
                capture_ns: i * 1_000_000,
                exposure_start_ns: 0,
                exposure_end_ns: 0,
                width: 128,
                height: 64,
                stride: 128,
                format: u32::from_le_bytes(*b"GREY"),
                exposure_lines: 0,
                gain: 0,
                timestamp_flags: duck_frame_ring::TIMESTAMP_DRIVER,
                data: vec![i as u8; 8192],
            })
            .unwrap();
        std::thread::sleep(Duration::from_micros(500));
    }
}
