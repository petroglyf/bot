//! A synthetic depth camera: a rippling surface about 1.5 m away, seen through the
//! Azure Kinect's NFOV-unbinned geometry (640 × 576 pixels), so the whole pipeline can be
//! exercised without hardware.

use std::f64::consts::TAU;
use std::time::Instant;

use super::{PointSource, SourceError};

const WIDTH: u32 = 640;
const HEIGHT: u32 = 576;
/// Focal length and principal point in pixels (close to a real NFOV-unbinned camera).
const FOCAL: f64 = 504.0;
const CX: f64 = 320.0;
const CY: f64 = 288.0;

/// The synthetic source. The surface moves with wall-clock time.
pub struct Synthetic {
    start: Instant,
}

impl Synthetic {
    #[must_use]
    pub fn new() -> Self {
        Self {
            start: Instant::now(),
        }
    }
}

impl Default for Synthetic {
    fn default() -> Self {
        Self::new()
    }
}

impl PointSource for Synthetic {
    fn capture(&mut self, stride: u32, out: &mut Vec<u8>) -> Result<u32, SourceError> {
        let t = self.start.elapsed().as_secs_f64();
        let stride = stride.max(1);
        out.clear();
        let mut count = 0;
        for v in (0..HEIGHT).step_by(stride as usize) {
            for u in (0..WIDTH).step_by(stride as usize) {
                let (fu, fv) = (f64::from(u), f64::from(v));
                let z = 1500.0
                    + 150.0
                        * (TAU * (fu / f64::from(WIDTH) + 0.2 * t)).sin()
                        * (TAU * fv / f64::from(HEIGHT)).cos();
                let x = (fu - CX) * z / FOCAL;
                let y = (fv - CY) * z / FOCAL;
                for coord in [x, y, z] {
                    // Every value is well inside ±32767 mm.
                    #[allow(clippy::cast_possible_truncation)]
                    let mm = coord.round() as i16;
                    out.extend_from_slice(&mm.to_le_bytes());
                }
                count += 1;
            }
        }
        Ok(count)
    }
}
