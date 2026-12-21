//! VR controller output: sends both hand positions to the SteamVR driver in
//! `vr-driver/` over UDP on localhost. The driver turns them into the poses
//! of two virtual controllers (roadmap 5).
//!
//! Hands are sent relative to the head, in meters, in a body frame:
//! x = the person's right, y = up, z = forward. The driver places that frame
//! at the headset (or a fixed head without one). From the 2D camera image:
//! - x/y come from the wrist's offset to the shoulder center, scaled from
//!   body units (torso length, see [`body_unit`]) to meters with the
//!   person's body height,
//! - z (toward the camera) can't be measured in 2D; for now it is a fixed
//!   distance in front of the body.

use std::net::UdpSocket;

use anyhow::{Context, Result};

use crate::angles::Side;
use crate::pose::{Joint, MIN_SCORE, Pose};
use crate::signals::body_unit;

/// Must match `vr-driver/src/driver.cpp`.
pub const PORT: u16 = 41700;
const MAGIC: &[u8; 4] = b"OXRC";
const VERSION: u8 = 1;
const FLAG_CALIBRATE_FACING: u8 = 1;

/// Torso length (shoulder center to hip center) per body height. Average
/// adult proportions: shoulders at ~0.82, hip joints at ~0.53 of the height.
const TORSO_PER_HEIGHT: f32 = 0.29;
/// Eye height (where the headset sits) above the shoulder line, per body
/// height: eyes at ~0.93, shoulders at ~0.82.
const HEAD_ABOVE_SHOULDERS_PER_HEIGHT: f32 = 0.11;
/// How far in front of the body the hands are placed until depth is
/// estimated (step 5b, part 2), in meters.
const FIXED_FORWARD: f32 = 0.3;
/// Smoothing of the sent velocity (0..1, share of the newest sample).
const VELOCITY_SMOOTHING: f32 = 0.5;

/// Both hands relative to the head, meters, body frame; index `Side as usize`.
pub type HandPositions = [Option<[f32; 3]>; 2];

/// The hand positions in `pose` for a person `height` meters tall, with the
/// sideways distance scaled by `width_scale` (1.0 = as measured; the camera
/// sees hands in front of the body larger, so they overshoot sideways until
/// depth is estimated). A hand is missing when its wrist isn't visible.
pub fn hand_positions(pose: &Pose, height: f32, width_scale: f32) -> HandPositions {
    let mut out = [None; 2];
    let Some(unit) = body_unit(pose) else {
        return out;
    };
    let (l, r) = (
        pose.joint(Joint::LeftShoulder),
        pose.joint(Joint::RightShoulder),
    );
    if l.score < MIN_SCORE || r.score < MIN_SCORE {
        return out;
    }
    let shoulders = ((l.x + r.x) / 2.0, (l.y + r.y) / 2.0);
    let meters_per_px = TORSO_PER_HEIGHT * height / unit;
    let head_above = HEAD_ABOVE_SHOULDERS_PER_HEIGHT * height;
    for side in [Side::Left, Side::Right] {
        let wrist = pose.joint(match side {
            Side::Left => Joint::LeftWrist,
            Side::Right => Joint::RightWrist,
        });
        if wrist.score < MIN_SCORE {
            continue;
        }
        // The camera faces the person: their right is the image's left.
        let x = (shoulders.0 - wrist.x) * meters_per_px * width_scale;
        let y = (shoulders.1 - wrist.y) * meters_per_px - head_above;
        out[side as usize] = Some([x, y, FIXED_FORWARD]);
    }
    out
}

/// Sends hand positions to the driver.
pub struct VrSender {
    socket: UdpSocket,
    seq: u32,
    last: HandPositions,
    velocity: [[f32; 3]; 2],
}

impl VrSender {
    pub fn new() -> Result<Self> {
        let socket = UdpSocket::bind("127.0.0.1:0").context("opening a UDP socket")?;
        socket
            .connect(("127.0.0.1", PORT))
            .context("addressing the SteamVR driver")?;
        Ok(Self {
            socket,
            seq: 0,
            last: [None; 2],
            velocity: [[0.0; 3]; 2],
        })
    }

    /// Sends the current hands. `calibrate` asks the driver to save the
    /// headset's current direction as "facing the camera". `dt` is the time
    /// since the previous call, for the velocity.
    pub fn send(&mut self, hands: HandPositions, calibrate: bool, dt: f32) -> Result<()> {
        for i in 0..2 {
            self.velocity[i] = match (hands[i], self.last[i]) {
                (Some(now), Some(before)) if dt > 0.0 => {
                    let mut v = self.velocity[i];
                    for k in 0..3 {
                        let sample = (now[k] - before[k]) / dt;
                        v[k] += (sample - v[k]) * VELOCITY_SMOOTHING;
                    }
                    v
                }
                _ => [0.0; 3], // just appeared or lost: no motion to extrapolate
            };
        }
        self.last = hands;
        self.seq = self.seq.wrapping_add(1);
        let flags = if calibrate { FLAG_CALIBRATE_FACING } else { 0 };
        let packet = encode(self.seq, flags, &hands, &self.velocity);
        // Nobody listening (SteamVR closed) is fine for UDP on localhost,
        // except that Linux may report the refusal on the next send.
        match self.socket.send(&packet) {
            Ok(_) => Ok(()),
            Err(e) if e.kind() == std::io::ErrorKind::ConnectionRefused => Ok(()),
            Err(e) => Err(e).context("sending to the SteamVR driver"),
        }
    }
}

/// The wire format: little-endian, packed (see `Packet` in driver.cpp).
fn encode(seq: u32, flags: u8, hands: &HandPositions, velocity: &[[f32; 3]; 2]) -> Vec<u8> {
    let mut out = Vec::with_capacity(PACKET_SIZE);
    out.extend_from_slice(MAGIC);
    out.push(VERSION);
    out.push(flags);
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&seq.to_le_bytes());
    for (hand, vel) in hands.iter().zip(velocity) {
        out.push(hand.is_some() as u8);
        out.extend_from_slice(&[0; 3]);
        for v in hand.unwrap_or_default().iter().chain(vel) {
            out.extend_from_slice(&v.to_le_bytes());
        }
    }
    out
}

const PACKET_SIZE: usize = 12 + 2 * 28;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::signals::tests::{set, standing};

    #[test]
    fn packet_matches_the_driver_layout() {
        let p = encode(
            7,
            1,
            &[None, Some([1.0, 2.0, 3.0])],
            &[[0.0; 3], [4.0, 5.0, 6.0]],
        );
        assert_eq!(p.len(), PACKET_SIZE);
        assert_eq!(&p[..4], b"OXRC");
        assert_eq!((p[4], p[5]), (VERSION, 1));
        assert_eq!(u32::from_le_bytes(p[8..12].try_into().unwrap()), 7);
        assert_eq!(p[12], 0, "left missing");
        assert_eq!(p[40], 1, "right valid");
        let f = |at: usize| f32::from_le_bytes(p[at..at + 4].try_into().unwrap());
        assert_eq!([f(44), f(48), f(52)], [1.0, 2.0, 3.0]);
        assert_eq!([f(56), f(60), f(64)], [4.0, 5.0, 6.0]);
    }

    #[test]
    fn hands_are_placed_in_meters_around_the_body() {
        // Test pose: torso 100 px; a 1.75 m person has a ~0.51 m torso.
        let mut p = standing();
        let hands = hand_positions(&p, 1.75, 1.0);
        let [l, r] = hands.map(Option::unwrap);
        // Hanging arms: wrists 45 px beside the shoulder center.
        assert!(
            r[0] > 0.0 && l[0] < 0.0,
            "right hand on the person's right: {r:?} {l:?}"
        );
        let m_per_px = TORSO_PER_HEIGHT * 1.75 / 100.0;
        assert!((r[0] - 45.0 * m_per_px).abs() < 1e-4);
        // Wrists 100 px below the shoulders, head 0.19 m above them.
        assert!((r[1] - (-100.0 * m_per_px - 0.11 * 1.75)).abs() < 1e-4);
        assert_eq!(r[2], FIXED_FORWARD);
        // Right arm raised straight up: the hand is above the head.
        set(&mut p, Joint::RightWrist, 260.0, 0.0);
        let r = hand_positions(&p, 1.75, 1.0)[Side::Right as usize].unwrap();
        assert!(r[1] > 0.0, "{r:?}");
        // A hidden wrist is left out.
        p.keypoints[Joint::LeftWrist as usize].score = 0.0;
        assert!(hand_positions(&p, 1.75, 1.0)[Side::Left as usize].is_none());
    }

    #[test]
    fn width_scale_only_changes_the_sideways_distance() {
        let p = standing();
        let full = hand_positions(&p, 1.75, 1.0)[Side::Right as usize].unwrap();
        let half = hand_positions(&p, 1.75, 0.5)[Side::Right as usize].unwrap();
        assert!((half[0] - full[0] / 2.0).abs() < 1e-6);
        assert_eq!((half[1], half[2]), (full[1], full[2]));
    }

    #[test]
    fn velocity_starts_at_zero_and_follows_movement() {
        let mut s = VrSender::new().unwrap();
        s.send([Some([0.0; 3]), None], false, 0.033).unwrap();
        assert_eq!(s.velocity[0], [0.0; 3]);
        s.send([Some([0.1, 0.0, 0.0]), None], false, 0.1).unwrap();
        assert!((s.velocity[0][0] - 0.5).abs() < 1e-4, "{:?}", s.velocity[0]);
    }
}
