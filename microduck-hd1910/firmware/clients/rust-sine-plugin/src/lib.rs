//! Build with cargo build --release. This native example is not fault-isolated.
use std::ffi::c_void;
const N: usize = 15;
#[repr(C)]
#[derive(Clone, Copy)]
pub struct Joint {
    position_rad: f64,
    kp: u8,
    kd: u8,
    torque_limit: u16,
}
#[repr(C)]
pub struct State {
    struct_size: u32,
    abi_version: u32,
    tick: u64,
    dt_ns: u64,
    position: [f64; N],
    velocity: [f64; N],
    current: [f64; N],
    gyro: [f64; 3],
    gravity: [f64; 3],
    quat: [f64; 4],
    measured: [Joint; N],
}
#[repr(C)]
pub struct Command {
    struct_size: u32,
    abi_version: u32,
    joints: [Joint; N],
}
#[repr(C)]
pub struct Descriptor {
    struct_size: u32,
    abi_version: u32,
    state_size: u32,
    command_size: u32,
    create: unsafe extern "C" fn(*mut *mut c_void, *const State) -> i32,
    step: unsafe extern "C" fn(*mut c_void, *const State, *mut Command) -> i32,
    destroy: unsafe extern "C" fn(*mut c_void),
}
struct Context {
    home: [Joint; N],
    start_tick: u64,
}
unsafe extern "C" fn create(ctx: *mut *mut c_void, s: *const State) -> i32 {
    let s = unsafe { &*s };
    unsafe {
        *ctx = Box::into_raw(Box::new(Context {
            home: s.measured,
            start_tick: s.tick,
        }))
        .cast()
    };
    0
}
unsafe extern "C" fn step(ctx: *mut c_void, s: *const State, out: *mut Command) -> i32 {
    let (ctx, s, out) = unsafe { (&*ctx.cast::<Context>(), &*s, &mut *out) };
    out.joints = ctx.home;
    // 0.05 rad amplitude, 0.5 Hz; starts exactly at the measured pose.
    let seconds = s.tick.saturating_sub(ctx.start_tick) as f64 * s.dt_ns as f64 * 1e-9;
    out.joints[0].position_rad += 0.05 * (std::f64::consts::PI * seconds).sin();
    0
}
unsafe extern "C" fn destroy(ctx: *mut c_void) {
    if !ctx.is_null() {
        drop(unsafe { Box::from_raw(ctx.cast::<Context>()) });
    }
}
static DESCRIPTOR: Descriptor = Descriptor {
    struct_size: size_of::<Descriptor>() as u32,
    abi_version: 1,
    state_size: size_of::<State>() as u32,
    command_size: size_of::<Command>() as u32,
    create,
    step,
    destroy,
};
#[unsafe(no_mangle)]
pub extern "C" fn duckctrl_plugin_v1() -> *const Descriptor {
    &DESCRIPTOR
}
