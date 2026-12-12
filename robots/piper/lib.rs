// Read-only PiPER feedback through the driver layer.
//
// Do not use the client layer (`PiperBuilder` in `piper_sdk`, `ConnectedPiper`)
// for passive reads. When the arm is already enabled (for example held by its
// own teach-mode button) the client classifies it as "maintenance", sets
// `DropPolicy::DisableAll`, and sends `MotorEnableCommand::disable_all()` when
// the connection is dropped. A one-shot pose read would then drop the arm.
// The driver layer never sends control frames on drop.
use piper_sdk::driver::{ConnectionTarget, PiperBuilder, heartbeat};
use std::ffi::{CStr, c_char};
use std::time::Duration;

const FEEDBACK_TIMEOUT: Duration = Duration::from_secs(5);
const MAX_FEEDBACK_AGE_US: u64 = 50_000;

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
    let driver = PiperBuilder::new()
        .target(ConnectionTarget::SocketCan {
            iface: iface.to_owned(),
        })
        .baud_rate(1_000_000)
        .build()
        .map_err(|_| 2)?;
    // Wait for a complete end-pose frame group: wait_for_feedback may return
    // after the first status frame, before any pose has arrived.
    driver.wait_for_complete_end_pose(FEEDBACK_TIMEOUT).map_err(|_| 3)?;
    let state = driver
        .get_end_pose_monitor_snapshot()
        .latest_complete_cloned()
        .ok_or(3)?;
    let now = heartbeat::monotonic_micros();
    if state.host_rx_mono_us == 0 || now.saturating_sub(state.host_rx_mono_us) > MAX_FEEDBACK_AGE_US {
        return Err(3);
    }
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
        let Ok(name) = unsafe { CStr::from_ptr(iface) }.to_str() else {
            return 1;
        };
        match read_pose(name) {
            Ok(pose) => {
                unsafe { out.write(pose) };
                0
            }
            Err(code) => code,
        }
    })
    .unwrap_or(4)
}
