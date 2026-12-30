//! Keypoint smoothing with the One Euro filter (Casiez et al., CHI 2012).
//!
//! Pose models jitter by a few pixels per frame. A plain low-pass filter removes
//! jitter but adds lag to fast movements. The One Euro filter adapts: it smooths hard
//! while a joint is (nearly) still and lets fast motion through with little lag.

use std::f32::consts::TAU;

use crate::pose::{MIN_SCORE, NUM_JOINTS, Pose};

/// Tuning for the One Euro filter. Positions are filtered in units of
/// frame heights, so the values don't depend on the camera resolution.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SmoothingConfig {
    /// Cutoff frequency (Hz) when still. Lower = smoother but laggier at rest.
    pub min_cutoff: f32,
    /// How fast the cutoff rises with speed. Higher = less lag on fast moves
    /// (but more jitter during them).
    pub beta: f32,
}

impl Default for SmoothingConfig {
    fn default() -> Self {
        Self {
            min_cutoff: 1.0,
            beta: 5.0,
        }
    }
}

/// Cutoff for the speed estimate itself, as recommended by the paper.
pub const D_CUTOFF: f32 = 1.0;

/// Share of the new value for a low-pass with `cutoff` Hz at time step `dt`.
pub fn alpha(cutoff: f32, dt: f32) -> f32 {
    let tau = 1.0 / (TAU * cutoff);
    1.0 / (1.0 + tau / dt)
}

#[derive(Clone, Copy, Debug, Default)]
pub struct OneEuro {
    /// (filtered value, filtered speed, last raw value), once initialized.
    state: Option<(f32, f32, f32)>,
}

impl OneEuro {
    pub fn filter(&mut self, x: f32, dt: f32, cfg: SmoothingConfig) -> f32 {
        let Some((prev, prev_speed, prev_raw)) = self.state else {
            self.state = Some((x, 0.0, x));
            return x;
        };
        let speed = (x - prev_raw) / dt;
        let speed = prev_speed + alpha(D_CUTOFF, dt) * (speed - prev_speed);
        let cutoff = cfg.min_cutoff + cfg.beta * speed.abs();
        let value = prev + alpha(cutoff, dt) * (x - prev);
        self.state = Some((value, speed, x));
        value
    }

    pub fn reset(&mut self) {
        self.state = None;
    }
}

/// Smooths every joint of successive poses independently.
#[derive(Default)]
pub struct PoseSmoother {
    filters: [[OneEuro; 2]; NUM_JOINTS],
}

impl PoseSmoother {
    /// Returns a smoothed copy of `pose`. `dt` is the time since the previous
    /// frame in seconds, `scale` the frame height in pixels.
    pub fn smooth(&mut self, pose: &Pose, dt: f32, scale: f32, cfg: SmoothingConfig) -> Pose {
        let mut out = pose.clone();
        // Guard against a zero or huge dt (first frame, stalls): restart filters.
        let restart = !(0.001..0.5).contains(&dt);
        for (kp, [fx, fy]) in out.keypoints.iter_mut().zip(&mut self.filters) {
            if restart || kp.score < MIN_SCORE {
                // A lost joint would otherwise be dragged towards garbage positions.
                fx.reset();
                fy.reset();
                if kp.score < MIN_SCORE {
                    continue;
                }
            }
            kp.x = fx.filter(kp.x / scale, dt, cfg) * scale;
            kp.y = fy.filter(kp.y / scale, dt, cfg) * scale;
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f32 = 1.0 / 30.0;

    #[test]
    fn constant_input_stays_constant() {
        let mut f = OneEuro::default();
        for _ in 0..50 {
            assert!((f.filter(0.5, DT, SmoothingConfig::default()) - 0.5).abs() < 1e-6);
        }
    }

    #[test]
    fn reduces_jitter_around_a_still_point() {
        let mut f = OneEuro::default();
        let cfg = SmoothingConfig::default();
        // Alternating ±1% of frame height noise around 0.5.
        let mut max_dev: f32 = 0.0;
        for i in 0..100 {
            let x = 0.5 + if i % 2 == 0 { 0.01 } else { -0.01 };
            let y = f.filter(x, DT, cfg);
            if i > 10 {
                max_dev = max_dev.max((y - 0.5).abs());
            }
        }
        assert!(max_dev < 0.005, "jitter not reduced enough: {max_dev}");
    }

    #[test]
    fn follows_fast_movement_closely() {
        let mut f = OneEuro::default();
        let cfg = SmoothingConfig::default();
        // Move at 1 frame-height per second (a fast arm swing).
        let mut y = 0.0;
        for i in 0..30 {
            y = f.filter(i as f32 * DT, DT, cfg);
        }
        let lag = 29.0 * DT - y;
        assert!(lag < 0.05, "too much lag: {lag}");
    }
}
