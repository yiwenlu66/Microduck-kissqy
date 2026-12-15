//! In-process C ABI controller loader. This is not an isolation boundary:
//! native faults, aborts and callbacks that do not return terminate or hang robotd.
use crate::controller::{Command, Controller, Gains, JointCommand, State};
use crate::model::NUM_JOINTS;
use std::ffi::c_void;
use std::path::Path;
use std::time::{Duration, Instant};

const VERSION: u32 = 1;
#[repr(C)]
#[derive(Clone, Copy)]
struct Joint {
    position_rad: f64,
    kp: u8,
    kd: u8,
    torque_limit: u16,
}
impl From<JointCommand> for Joint {
    fn from(j: JointCommand) -> Self {
        Self {
            position_rad: j.position_rad,
            kp: j.gains.kp,
            kd: j.gains.kd,
            torque_limit: j.gains.torque_limit,
        }
    }
}
impl From<Joint> for JointCommand {
    fn from(j: Joint) -> Self {
        Self {
            position_rad: j.position_rad,
            gains: Gains {
                kp: j.kp,
                kd: j.kd,
                torque_limit: j.torque_limit,
            },
        }
    }
}
#[repr(C)]
struct CState {
    struct_size: u32,
    abi_version: u32,
    tick: u64,
    dt_ns: u64,
    position_rad: [f64; NUM_JOINTS],
    velocity_rad_s: [f64; NUM_JOINTS],
    current_ma: [f64; NUM_JOINTS],
    gyro_rad_s: [f64; 3],
    gravity: [f64; 3],
    quat_wxyz: [f64; 4],
    measured: [Joint; NUM_JOINTS],
}
impl CState {
    fn new(s: &State) -> Result<Self, String> {
        let measured = Command::measured(s).ok_or("invalid measured state")?;
        Ok(Self {
            struct_size: std::mem::size_of::<Self>() as u32,
            abi_version: VERSION,
            tick: s.tick,
            dt_ns: s.dt.as_nanos().min(u64::MAX as u128) as u64,
            position_rad: s.sensors.positions,
            velocity_rad_s: s.sensors.velocities,
            current_ma: s.sensors.currents_ma,
            gyro_rad_s: s.sensors.imu.gyro,
            gravity: s.sensors.imu.gravity,
            quat_wxyz: s.sensors.imu.quat,
            measured: measured.joints.map(Into::into),
        })
    }
}
#[repr(C)]
struct CCommand {
    struct_size: u32,
    abi_version: u32,
    joints: [Joint; NUM_JOINTS],
}
type Create = unsafe extern "C" fn(*mut *mut c_void, *const CState) -> i32;
type Step = unsafe extern "C" fn(*mut c_void, *const CState, *mut CCommand) -> i32;
type Destroy = unsafe extern "C" fn(*mut c_void);
#[repr(C)]
#[derive(Clone, Copy)]
struct Descriptor {
    struct_size: u32,
    abi_version: u32,
    state_size: u32,
    command_size: u32,
    create: Option<Create>,
    step: Option<Step>,
    destroy: Option<Destroy>,
}

pub struct Plugin {
    // This field keeps callback code mapped until after destroy.
    _library: libloading::Library,
    descriptor: Descriptor,
    context: *mut c_void,
    initialized: bool,
    budget: Option<Duration>,
}

// SAFETY: `Plugin` has exclusive ownership of its opaque `context` pointer and
// mapped `Library`, never exposes concurrent `&self` access to `context` (`!Sync`),
// and is only moved into the single control-loop owner that calls `init`/`step`/`destroy`.
unsafe impl Send for Plugin {}
impl Plugin {
    /// Load and validate a trusted native library. Loading executes native code.
    ///
    /// # Safety
    /// The caller must trust the library to obey the ABI and pointer lifetimes.
    pub unsafe fn load(path: &Path, budget: Option<Duration>) -> Result<Self, String> {
        let library = unsafe { libloading::Library::new(path) }.map_err(|e| e.to_string())?;
        let descriptor = {
            let entry: libloading::Symbol<unsafe extern "C" fn() -> *const Descriptor> =
                unsafe { library.get(b"duckctrl_plugin_v1\0") }.map_err(|e| e.to_string())?;
            let p = unsafe { entry() };
            if p.is_null() {
                return Err("null plugin descriptor".into());
            }
            // Read only the required prefix until its size has been validated.
            let size = unsafe { std::ptr::read_unaligned(p.cast::<u32>()) };
            if (size as usize) < std::mem::size_of::<Descriptor>() {
                return Err("plugin descriptor too small".into());
            }
            let descriptor = unsafe { std::ptr::read_unaligned(p) };
            if descriptor.abi_version != VERSION
                || descriptor.state_size as usize != std::mem::size_of::<CState>()
                || descriptor.command_size as usize != std::mem::size_of::<CCommand>()
            {
                return Err("plugin ABI version or structure size mismatch".into());
            }
            if descriptor.create.is_none()
                || descriptor.step.is_none()
                || descriptor.destroy.is_none()
            {
                return Err("plugin descriptor has null callback".into());
            }
            descriptor
        };
        Ok(Self {
            _library: library,
            descriptor,
            context: std::ptr::null_mut(),
            initialized: false,
            budget,
        })
    }
}
impl Controller for Plugin {
    fn init(&mut self, state: &State) -> Result<(), String> {
        if self.initialized {
            return Err("plugin already initialized".into());
        }
        let state = CState::new(state)?;
        let mut context = std::ptr::null_mut();
        let rc = unsafe { self.descriptor.create.unwrap()(&mut context, &state) };
        if rc != 0 {
            return Err(format!("plugin create failed: {rc}"));
        }
        self.context = context;
        self.initialized = true;
        Ok(())
    }
    fn step(&mut self, state: &State) -> Result<Command, String> {
        if !self.initialized {
            return Err("plugin not initialized".into());
        }
        let state = CState::new(state)?;
        let mut output = CCommand {
            struct_size: std::mem::size_of::<CCommand>() as u32,
            abi_version: VERSION,
            joints: state.measured,
        };
        let start = Instant::now();
        let rc = unsafe { self.descriptor.step.unwrap()(self.context, &state, &mut output) };
        if self.budget.is_some_and(|budget| start.elapsed() > budget) {
            return Err("plugin step exceeded time budget".into());
        }
        if rc != 0 {
            return Err(format!("plugin step failed: {rc}"));
        }
        if output.struct_size as usize != std::mem::size_of::<CCommand>()
            || output.abi_version != VERSION
        {
            return Err("plugin changed output ABI header".into());
        }
        Ok(Command {
            joints: output.joints.map(Into::into),
        })
    }
    fn stop(&mut self) {
        if self.initialized {
            unsafe { self.descriptor.destroy.unwrap()(self.context) };
            self.initialized = false;
            self.context = std::ptr::null_mut();
        }
    }
}
impl Drop for Plugin {
    fn drop(&mut self) {
        self.stop();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::controller::{Manager, Mode};
    use crate::io::Sensors;
    use std::process::Command as Process;
    #[test]
    fn c_plugin_loads_and_rejects_wrong_version() {
        let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let dir = std::env::temp_dir().join(format!(
            "duckctrl-plugin-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        ));
        std::fs::create_dir(&dir).unwrap();
        let original =
            std::fs::read_to_string(root.join("../clients/examples/hold_plugin.c")).unwrap();
        for (name, source) in [
            ("ok", original.clone()),
            (
                "bad",
                original.replace("DUCKCTRL_ABI_VERSION, sizeof", "99, sizeof"),
            ),
        ] {
            let c = dir.join(format!("{name}.c"));
            let so = dir.join(format!("{name}.so"));
            std::fs::write(&c, source).unwrap();
            let status = Process::new("cc")
                .args(["-shared", "-fPIC", "-I"])
                .arg(root.join("include"))
                .arg(&c)
                .arg("-o")
                .arg(&so)
                .status()
                .unwrap();
            assert!(status.success());
        }
        assert!(unsafe { Plugin::load(&dir.join("bad.so"), None) }.is_err());
        let rust_so = dir.join("sine.so");
        let status = Process::new("rustc")
            .args(["--edition=2024", "--crate-type=cdylib"])
            .arg(root.join("../clients/rust-sine-plugin/src/lib.rs"))
            .arg("-o")
            .arg(&rust_so)
            .status()
            .unwrap();
        assert!(status.success());
        let mut sine = unsafe { Plugin::load(&rust_so, None) }.unwrap();
        let gains = Gains {
            kp: 5,
            kd: 0,
            torque_limit: 1000,
        };
        let initial = State {
            sensors: Sensors::default(),
            confirmed_gains: [gains; NUM_JOINTS],
            tick: 0,
            dt: Duration::from_millis(20),
        };
        sine.init(&initial).unwrap();
        let mut later = initial;
        later.tick = 25;
        assert!((sine.step(&later).unwrap().joints[0].position_rad - 0.05).abs() < 1e-12);
        sine.stop();
        let mut timed = unsafe { Plugin::load(&dir.join("ok.so"), Some(Duration::ZERO)) }.unwrap();
        timed.init(&initial).unwrap();
        assert!(timed.step(&initial).unwrap_err().contains("time budget"));
        timed.stop();
        let plugin = unsafe { Plugin::load(&dir.join("ok.so"), None) }.unwrap();
        let mut state = State {
            sensors: Sensors::default(),
            confirmed_gains: [gains; NUM_JOINTS],
            tick: 0,
            dt: Duration::from_millis(20),
        };
        state.sensors.positions = [0.2; NUM_JOINTS];
        let mut manager = Manager::new(0.1).unwrap();
        manager
            .select(Mode::Plugin, Box::new(plugin), &state)
            .unwrap();
        manager.step(&state).unwrap();
        state.sensors.positions = [0.4; NUM_JOINTS];
        assert_eq!(
            manager.step(&state).unwrap().unwrap().joints[0].position_rad,
            0.2
        );
        manager.limp();
        std::fs::remove_dir_all(dir).unwrap();
    }
}
