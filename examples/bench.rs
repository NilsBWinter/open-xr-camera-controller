//! Headless pipeline benchmark: per-stage timings and process CPU use.
//! `cargo run --release --example bench` (env: CAM=camera index [2], T=ort threads [2], SPIN=1|0 [0])
#[path = "../src/pose.rs"]
#[allow(dead_code)]
mod pose;
use nokhwa::{Camera, pixel_format::RgbFormat, utils::*};
use std::time::Instant;
fn cpu_secs() -> f64 {
    // utime+stime of this process
    let s = std::fs::read_to_string("/proc/self/stat").unwrap();
    let f: Vec<&str> = s.rsplit(')').next().unwrap().split_whitespace().collect();
    (f[11].parse::<f64>().unwrap() + f[12].parse::<f64>().unwrap()) / 100.0
}
fn main() -> anyhow::Result<()> {
    let mut est = pose::PoseEstimator::load(
        pose::MODEL_PATH,
        pose::PoseConfig {
            threads: std::env::var("T").map(|v| v.parse().unwrap()).unwrap_or(2),
            spinning: std::env::var("SPIN").map(|v| v == "1").unwrap_or(false),
        },
    )?;
    let f = CameraFormat::new(Resolution::new(640, 480), FrameFormat::MJPEG, 30);
    let mut cam = Camera::new(
        CameraIndex::Index(
            std::env::var("CAM")
                .map(|v| v.parse().unwrap())
                .unwrap_or(2),
        ),
        RequestedFormat::new::<RgbFormat>(RequestedFormatType::Closest(f)),
    )?;
    cam.open_stream()?;
    for _ in 0..10 {
        let i = cam.frame()?.decode_image::<RgbFormat>()?;
        est.estimate(i.width(), i.height(), i.as_raw())?;
    }
    let (mut wait, mut dec, mut pose) = (0.0, 0.0, 0.0);
    let n = 150;
    let t0 = Instant::now();
    let c0 = cpu_secs();
    for _ in 0..n {
        let t = Instant::now();
        let fr = cam.frame()?;
        wait += t.elapsed().as_secs_f64();
        let t = Instant::now();
        let i = fr.decode_image::<RgbFormat>()?;
        dec += t.elapsed().as_secs_f64();
        let t = Instant::now();
        est.estimate(i.width(), i.height(), i.as_raw())?;
        pose += t.elapsed().as_secs_f64();
    }
    let wall = t0.elapsed().as_secs_f64();
    let cpu = cpu_secs() - c0;
    let ms = |x: f64| x / n as f64 * 1000.0;
    println!(
        "fps {:.1} | wait {:.2} ms | decode {:.2} ms | pose {:.2} ms | CPU {:.0}% of one core",
        n as f64 / wall,
        ms(wait),
        ms(dec),
        ms(pose),
        cpu / wall * 100.0
    );
    Ok(())
}
