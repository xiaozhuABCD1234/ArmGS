use piper_sdk::{ConnectedPiper, PiperBuilder};
use std::ffi::{CStr, c_char};

#[derive(Default)]
#[repr(C)]
pub struct Pose {
    values: [f64; 6],
    can_us: u64,
    host_us: u64,
}

fn read_pose(iface: &str) -> Result<Pose, i32> {
    if iface.is_empty() || iface.len() >= 16 {
        return Err(1);
    }
    let arm = PiperBuilder::new().socketcan(iface).build().map_err(|_| 2)?;
    let state = match &arm {
        ConnectedPiper::Strict(p) => p.observer().end_pose(),
        ConnectedPiper::Soft(p) => p.observer().end_pose(),
        ConnectedPiper::Monitor(p) => p.observer().end_pose(),
    }.map_err(|_| 3)?;
    if !state.is_fully_valid() || !state.end_pose.iter().all(|v| v.is_finite()) {
        return Err(3);
    }
    Ok(Pose {
        values: state.end_pose,
        can_us: state.hardware_timestamp_us,
        host_us: state.host_rx_mono_us,
    })
}

/// # Safety
/// iface must point to a NUL-terminated name, out to a writable Pose.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn armgs_read_pose(iface: *const c_char, out: *mut Pose) -> i32 {
    if iface.is_null() || out.is_null() {
        return 1;
    }
    std::panic::catch_unwind(|| {
        let Ok(name) = unsafe { CStr::from_ptr(iface) }.to_str() else { return 1 };
        match read_pose(name) {
            Ok(pose) => {
                unsafe { out.write(pose) };
                0
            }
            Err(code) => code,
        }
    }).unwrap_or(4)
}
