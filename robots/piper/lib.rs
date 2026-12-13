// PiPER feedback and explicit MoveL commands through the driver layer.
//
// Do not use the client layer (`PiperBuilder` in `piper_sdk`, `ConnectedPiper`)
// for passive reads. When the arm is already enabled (for example held by its
// own teach-mode button) the client classifies it as "maintenance", sets
// `DropPolicy::DisableAll`, and sends `MotorEnableCommand::disable_all()` when
// the connection is dropped. A one-shot pose read would then drop the arm.
// The driver layer never sends control frames on drop.
use piper_sdk::driver::{ConnectionTarget, Piper, PiperBuilder, heartbeat};
use piper_sdk::protocol::control::{EndPoseControl1, EndPoseControl2, EndPoseControl3};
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

fn open_feedback(iface: &str) -> Result<Piper, i32> {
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
    Ok(driver)
}

fn latest_pose(driver: &Piper) -> Result<Pose, i32> {
    let state = driver
        .get_end_pose_monitor_snapshot()
        .latest_complete_cloned()
        .ok_or(3)?;
    let now = heartbeat::monotonic_micros();
    if state.host_rx_mono_us == 0
        || now.saturating_sub(state.host_rx_mono_us) > MAX_FEEDBACK_AGE_US
    {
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
        match open_feedback(name).and_then(|driver| latest_pose(&driver)) {
            Ok(pose) => {
                unsafe { out.write(pose) };
                0
            }
            Err(code) => code,
        }
    })
    .unwrap_or(4)
}

/// # Safety
/// Name must point to a live NUL-terminated interface name.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn armgs_feedback_open(name: *const c_char) -> *mut Piper {
    std::panic::catch_unwind(|| {
        if name.is_null() {
            return None;
        }
        let iface = unsafe { CStr::from_ptr(name) }.to_str().ok()?;
        Some(Box::into_raw(Box::new(open_feedback(iface).ok()?)))
    })
    .ok()
    .flatten()
    .unwrap_or(std::ptr::null_mut())
}

/// # Safety
/// The feedback handle must be live and out must point to writable memory.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn armgs_feedback_pose(handle: *const Piper, out: *mut Pose) -> i32 {
    if handle.is_null() || out.is_null() {
        return 1;
    }
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        match latest_pose(unsafe { &*handle }) {
            Ok(pose) => {
                unsafe { out.write(pose) };
                0
            }
            Err(code) => code,
        }
    }))
    .unwrap_or(4)
}

/// # Safety
/// Pass the owned handle from armgs_feedback_open exactly once.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn armgs_feedback_close(handle: *mut Piper) {
    if !handle.is_null() {
        drop(unsafe { Box::from_raw(handle) });
    }
}

/// # Safety
/// Name must point to a live NUL-terminated interface name.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn armgs_motion_open(name: *const c_char) -> *mut Piper {
    std::panic::catch_unwind(|| {
        if name.is_null() {
            return None;
        }
        let iface = unsafe { CStr::from_ptr(name) }.to_str().ok()?.to_owned();
        let driver = PiperBuilder::new()
            .target(ConnectionTarget::SocketCan { iface })
            .baud_rate(1_000_000)
            .build()
            .ok()?;
        driver.wait_for_complete_end_pose(FEEDBACK_TIMEOUT).ok()?;
        Some(Box::into_raw(Box::new(driver)))
    })
    .ok()
    .flatten()
    .unwrap_or(std::ptr::null_mut())
}

/// # Safety
/// Pass the owned handle from armgs_motion_open exactly once.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn armgs_motion_close(handle: *mut Piper) {
    if !handle.is_null() {
        drop(unsafe { Box::from_raw(handle) });
    }
}

fn motion_state(driver: &Piper) -> Option<(Pose, u8)> {
    let s = driver.get_robot_control();
    let p = driver.get_end_pose_monitor_snapshot().latest_complete_cloned()?;
    let now = heartbeat::monotonic_micros();
    let fresh = |t: u64| t != 0 && now.abs_diff(t) <= MAX_FEEDBACK_AGE_US;
    if s.control_mode != 1
        || s.move_mode != 2
        || s.teach_status != 0
        || s.robot_status != 0
        || s.fault_angle_limit_mask != 0
        || s.fault_comm_error_mask != 0
        || s.confirmed_driver_enabled_mask != Some(0x3f)
        || s.motion_status > 1
        || !p.is_fully_valid()
        || !p.end_pose.iter().all(|v| v.is_finite())
        || !fresh(s.host_rx_mono_us)
        || !fresh(p.host_rx_mono_us)
    {
        return None;
    }
    Some((
        Pose {
            values: p.end_pose,
            can_us: p.hardware_timestamp_us,
            host_us: p.host_rx_mono_us,
        },
        s.motion_status,
    ))
}

/// # Safety
/// Handle must be live and out writable.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn armgs_motion_state(handle: *mut Piper, out: *mut Pose) -> i32 {
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let (pose, status) = motion_state(unsafe { handle.as_ref() }?)?;
        *unsafe { out.as_mut() }? = pose;
        Some(status as i32)
    }))
    .ok()
    .flatten()
    .unwrap_or(-1)
}

/// # Safety
/// Handle and target must be live. Caller validates the path before execution.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn armgs_move_linear(handle: *mut Piper, target: *const Pose) -> i32 {
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let driver = unsafe { handle.as_ref() }?;
        let (current, 0) = motion_state(driver)? else {
            return None;
        };
        let v = unsafe { target.as_ref() }?.values;
        if !v.iter().all(|x| x.is_finite())
            || (0..3)
                .map(|i| (v[i] - current.values[i]).powi(2))
                .sum::<f64>()
                > 0.025_f64.powi(2)
            || (3..6).any(|i| (v[i] - current.values[i]).abs() > 0.15)
        {
            return None;
        }
        let frames = [
            EndPoseControl1::new(v[0] * 1000., v[1] * 1000.).to_frame(),
            EndPoseControl2::new(v[2] * 1000., v[3].to_degrees()).to_frame(),
            EndPoseControl3::new(v[4].to_degrees(), v[5].to_degrees()).to_frame(),
        ];
        driver
            .send_reliable_package_confirmed(frames, Duration::from_millis(100))
            .ok()?;
        Some(0)
    }))
    .ok()
    .flatten()
    .unwrap_or(-1)
}

/// # Safety
/// Handle must be live and out must hold six doubles.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn armgs_motion_joints(handle: *mut Piper, out: *mut [f64; 6]) -> i32 {
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let driver = unsafe { handle.as_ref() }?;
        let state = driver.get_joint_position();
        if !state.is_fully_valid()
            || !state.joint_pos.iter().all(|v| v.is_finite())
            || state.host_rx_mono_us == 0
            || heartbeat::monotonic_micros().abs_diff(state.host_rx_mono_us) > MAX_FEEDBACK_AGE_US
        {
            return None;
        }
        *unsafe { out.as_mut() }? = state.joint_pos;
        Some(0)
    }))
    .ok()
    .flatten()
    .unwrap_or(-1)
}
