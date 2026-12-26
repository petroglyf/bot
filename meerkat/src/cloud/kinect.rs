//! Azure Kinect DK through libk4a (the Sensor SDK's C API, or the Orbbec K4A wrapper,
//! which implements the same API). Built only with `--features kinect`.
//!
//! Depth runs in NFOV-unbinned mode (640 × 576) at 30 fps; each capture's depth image is
//! turned into a point cloud by the SDK (`k4a_transformation_depth_image_to_point_cloud`),
//! whose output is already `i16` millimetres, the wire format.
//!
//! The declarations below follow `k4a/k4a.h` and `k4a/k4atypes.h` of Sensor SDK 1.4.
//! **Unverified without hardware**: check the enum values against your headers.

// The SDK's native-endian i16s are copied straight into the little-endian wire format.
#[cfg(target_endian = "big")]
compile_error!("the kinect source assumes a little-endian target");

use std::ffi::{c_int, c_void};
use std::ptr::null_mut;

use super::{PointSource, SourceError};

type Handle = *mut c_void;

// k4a_result_t / k4a_wait_result_t
const K4A_RESULT_SUCCEEDED: c_int = 0;
const K4A_WAIT_RESULT_SUCCEEDED: c_int = 0;
// k4a_depth_mode_t
const K4A_DEPTH_MODE_NFOV_UNBINNED: c_int = 2;
// k4a_color_resolution_t
const K4A_COLOR_RESOLUTION_OFF: c_int = 0;
// k4a_fps_t
const K4A_FRAMES_PER_SECOND_30: c_int = 2;
// k4a_image_format_t
const K4A_IMAGE_FORMAT_COLOR_MJPG: c_int = 0;
const K4A_IMAGE_FORMAT_CUSTOM: c_int = 8;
// k4a_wired_sync_mode_t
const K4A_WIRED_SYNC_MODE_STANDALONE: c_int = 0;
// k4a_calibration_type_t
const K4A_CALIBRATION_TYPE_DEPTH: c_int = 0;

/// `k4a_device_configuration_t`.
#[repr(C)]
struct DeviceConfiguration {
    color_format: c_int,
    color_resolution: c_int,
    depth_mode: c_int,
    camera_fps: c_int,
    synchronized_images_only: bool,
    depth_delay_off_color_usec: i32,
    wired_sync_mode: c_int,
    subordinate_delay_off_master_usec: u32,
    disable_streaming_indicator: bool,
}

/// Storage for `k4a_calibration_t` (about 1 KB in SDK 1.4). Only the SDK reads and
/// writes it, so a larger, aligned buffer stands in for the exact struct.
#[repr(C, align(8))]
struct Calibration([u8; 4096]);

#[link(name = "k4a")]
extern "C" {
    fn k4a_device_open(index: u32, device: *mut Handle) -> c_int;
    fn k4a_device_close(device: Handle);
    fn k4a_device_get_calibration(
        device: Handle,
        depth_mode: c_int,
        color_resolution: c_int,
        calibration: *mut Calibration,
    ) -> c_int;
    fn k4a_device_start_cameras(device: Handle, config: *const DeviceConfiguration) -> c_int;
    fn k4a_device_stop_cameras(device: Handle);
    fn k4a_device_get_capture(device: Handle, capture: *mut Handle, timeout_ms: i32) -> c_int;
    fn k4a_capture_get_depth_image(capture: Handle) -> Handle;
    fn k4a_capture_release(capture: Handle);
    fn k4a_image_create(
        format: c_int,
        width: c_int,
        height: c_int,
        stride_bytes: c_int,
        image: *mut Handle,
    ) -> c_int;
    fn k4a_image_get_buffer(image: Handle) -> *mut u8;
    fn k4a_image_get_width_pixels(image: Handle) -> c_int;
    fn k4a_image_get_height_pixels(image: Handle) -> c_int;
    fn k4a_image_release(image: Handle);
    fn k4a_transformation_create(calibration: *const Calibration) -> Handle;
    fn k4a_transformation_destroy(transformation: Handle);
    fn k4a_transformation_depth_image_to_point_cloud(
        transformation: Handle,
        depth_image: Handle,
        camera: c_int,
        xyz_image: Handle,
    ) -> c_int;
}

/// An open, streaming Azure Kinect.
pub struct Kinect {
    device: Handle,
    transformation: Handle,
    /// Reused point-cloud image (`width * height * 3` `i16`s).
    xyz: Handle,
}

// SAFETY: the handles are only used from the thread that owns the `Kinect`; libk4a
// handles may be used from any thread, one at a time.
unsafe impl Send for Kinect {}

impl Kinect {
    /// Open device 0 and start depth streaming.
    pub fn open() -> Result<Self, SourceError> {
        // SAFETY: plain FFI calls with valid out-pointers; every handle obtained is
        // released in `Drop` (or here on failure).
        unsafe {
            let mut device: Handle = null_mut();
            if k4a_device_open(0, &raw mut device) != K4A_RESULT_SUCCEEDED {
                return Err(SourceError::Kinect(
                    "no device (is it plugged in, with udev rules?)",
                ));
            }
            let mut calibration = Calibration([0; 4096]);
            if k4a_device_get_calibration(
                device,
                K4A_DEPTH_MODE_NFOV_UNBINNED,
                K4A_COLOR_RESOLUTION_OFF,
                &raw mut calibration,
            ) != K4A_RESULT_SUCCEEDED
            {
                k4a_device_close(device);
                return Err(SourceError::Kinect("could not read the calibration"));
            }
            let config = DeviceConfiguration {
                color_format: K4A_IMAGE_FORMAT_COLOR_MJPG,
                color_resolution: K4A_COLOR_RESOLUTION_OFF,
                depth_mode: K4A_DEPTH_MODE_NFOV_UNBINNED,
                camera_fps: K4A_FRAMES_PER_SECOND_30,
                synchronized_images_only: false,
                depth_delay_off_color_usec: 0,
                wired_sync_mode: K4A_WIRED_SYNC_MODE_STANDALONE,
                subordinate_delay_off_master_usec: 0,
                disable_streaming_indicator: false,
            };
            if k4a_device_start_cameras(device, &raw const config) != K4A_RESULT_SUCCEEDED {
                k4a_device_close(device);
                return Err(SourceError::Kinect(
                    "could not start the depth camera (is the depth engine installed?)",
                ));
            }
            let transformation = k4a_transformation_create(&raw const calibration);
            if transformation.is_null() {
                k4a_device_stop_cameras(device);
                k4a_device_close(device);
                return Err(SourceError::Kinect("could not create the transformation"));
            }
            Ok(Self {
                device,
                transformation,
                xyz: null_mut(),
            })
        }
    }
}

impl PointSource for Kinect {
    fn capture(&mut self, stride: u32, out: &mut Vec<u8>) -> Result<u32, SourceError> {
        // SAFETY: handles are valid while `self` lives; every capture and image obtained
        // here is released before returning. The xyz buffer is `width * height * 3`
        // `i16`s, as created below.
        unsafe {
            let mut capture: Handle = null_mut();
            if k4a_device_get_capture(self.device, &raw mut capture, 1000)
                != K4A_WAIT_RESULT_SUCCEEDED
            {
                return Err(SourceError::Kinect("no capture within 1 s"));
            }
            let depth = k4a_capture_get_depth_image(capture);
            if depth.is_null() {
                k4a_capture_release(capture);
                return Err(SourceError::Kinect("capture had no depth image"));
            }
            let (width, height) = (
                k4a_image_get_width_pixels(depth),
                k4a_image_get_height_pixels(depth),
            );
            if self.xyz.is_null()
                && k4a_image_create(
                    K4A_IMAGE_FORMAT_CUSTOM,
                    width,
                    height,
                    width * 6,
                    &raw mut self.xyz,
                ) != K4A_RESULT_SUCCEEDED
            {
                self.xyz = null_mut();
                k4a_image_release(depth);
                k4a_capture_release(capture);
                return Err(SourceError::Kinect(
                    "could not allocate the point-cloud image",
                ));
            }
            let ok = k4a_transformation_depth_image_to_point_cloud(
                self.transformation,
                depth,
                K4A_CALIBRATION_TYPE_DEPTH,
                self.xyz,
            ) == K4A_RESULT_SUCCEEDED;
            k4a_image_release(depth);
            k4a_capture_release(capture);
            if !ok {
                return Err(SourceError::Kinect("depth to point cloud failed"));
            }

            let (w, h) = (
                usize::try_from(width).unwrap_or(0),
                usize::try_from(height).unwrap_or(0),
            );
            // Read as bytes: the SDK doesn't promise 2-byte alignment, and its native-endian
            // i16s are already the little-endian wire format on the Jetson (and x86).
            let xyz = std::slice::from_raw_parts(k4a_image_get_buffer(self.xyz), w * h * 6);
            let step = stride.max(1) as usize;
            out.clear();
            let mut count = 0;
            for v in (0..h).step_by(step) {
                for u in (0..w).step_by(step) {
                    let point = &xyz[(v * w + u) * 6..][..6];
                    if point[4] == 0 && point[5] == 0 {
                        continue; // z = 0: no depth at this pixel
                    }
                    out.extend_from_slice(point);
                    count += 1;
                }
            }
            Ok(count)
        }
    }
}

impl Drop for Kinect {
    fn drop(&mut self) {
        // SAFETY: each handle was created in `open`/`capture` and is released once.
        unsafe {
            if !self.xyz.is_null() {
                k4a_image_release(self.xyz);
            }
            k4a_transformation_destroy(self.transformation);
            k4a_device_stop_cameras(self.device);
            k4a_device_close(self.device);
        }
    }
}
