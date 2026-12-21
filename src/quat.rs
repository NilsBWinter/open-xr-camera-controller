//! Minimal 3D vector and quaternion helpers for the VR hand rotation.
//! Quaternions are `[w, x, y, z]`, unit length, rotating column vectors.

pub type Vec3 = [f32; 3];
pub type Quat = [f32; 4];

pub fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub fn dot(a: Vec3, b: Vec3) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// `v` scaled to length 1; None when it is (nearly) zero.
pub fn normalize(v: Vec3) -> Option<Vec3> {
    let len = dot(v, v).sqrt();
    (len > 1e-6).then(|| [v[0] / len, v[1] / len, v[2] / len])
}

/// The palm frame: origin at the wrist, `y` toward the middle knuckle,
/// `z = (index − little knuckle) × y` (out of the back of a left hand, out of
/// the palm of a right hand), `x = y × z`. The driver builds the same
/// frame from SteamVR's hand skeleton, so only this construction has to
/// match, not any bone axis convention. Returns its columns `[x, y, z]`.
pub fn palm_frame(wrist: Vec3, index: Vec3, middle: Vec3, little: Vec3) -> Option<[Vec3; 3]> {
    let y = normalize(sub(middle, wrist))?;
    let z = normalize(cross(sub(index, little), y))?;
    let x = cross(y, z);
    Some([x, y, z])
}

/// The rotation whose matrix has the orthonormal columns `c`.
pub fn from_columns(c: [Vec3; 3]) -> Quat {
    // m[row][col]
    let m = |r: usize, k: usize| c[k][r];
    let trace = m(0, 0) + m(1, 1) + m(2, 2);
    let q = if trace > 0.0 {
        let s = (trace + 1.0).sqrt() * 2.0;
        [
            s / 4.0,
            (m(2, 1) - m(1, 2)) / s,
            (m(0, 2) - m(2, 0)) / s,
            (m(1, 0) - m(0, 1)) / s,
        ]
    } else if m(0, 0) > m(1, 1) && m(0, 0) > m(2, 2) {
        let s = (1.0 + m(0, 0) - m(1, 1) - m(2, 2)).sqrt() * 2.0;
        [
            (m(2, 1) - m(1, 2)) / s,
            s / 4.0,
            (m(0, 1) + m(1, 0)) / s,
            (m(0, 2) + m(2, 0)) / s,
        ]
    } else if m(1, 1) > m(2, 2) {
        let s = (1.0 + m(1, 1) - m(0, 0) - m(2, 2)).sqrt() * 2.0;
        [
            (m(0, 2) - m(2, 0)) / s,
            (m(0, 1) + m(1, 0)) / s,
            s / 4.0,
            (m(1, 2) + m(2, 1)) / s,
        ]
    } else {
        let s = (1.0 + m(2, 2) - m(0, 0) - m(1, 1)).sqrt() * 2.0;
        [
            (m(1, 0) - m(0, 1)) / s,
            (m(0, 2) + m(2, 0)) / s,
            (m(1, 2) + m(2, 1)) / s,
            s / 4.0,
        ]
    };
    normalize_quat(q)
}

fn normalize_quat(q: Quat) -> Quat {
    let len = q.iter().map(|v| v * v).sum::<f32>().sqrt();
    q.map(|v| v / len)
}

/// Moves `from` toward `to` by `t` (0..1), along the shorter way.
pub fn nlerp(from: Quat, to: Quat, t: f32) -> Quat {
    let same_side = from.iter().zip(&to).map(|(a, b)| a * b).sum::<f32>() >= 0.0;
    let to = if same_side { to } else { to.map(|v| -v) };
    normalize_quat(std::array::from_fn(|i| from[i] + (to[i] - from[i]) * t))
}

/// `v` rotated by `q`.
#[cfg(test)]
pub fn rotate(q: Quat, v: Vec3) -> Vec3 {
    let u = [q[1], q[2], q[3]];
    let t = cross(u, v).map(|c| 2.0 * c);
    let ut = cross(u, t);
    [
        v[0] + q[0] * t[0] + ut[0],
        v[1] + q[0] * t[1] + ut[1],
        v[2] + q[0] * t[2] + ut[2],
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: Vec3, b: Vec3) -> bool {
        a.iter().zip(&b).all(|(x, y)| (x - y).abs() < 1e-4)
    }

    #[test]
    fn quaternion_from_columns_reproduces_the_matrix() {
        // Several frames, including ones that hit each branch.
        let frames = [
            [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            [[-1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]],
            [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]],
            [[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]],
            [[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]],
        ];
        for c in frames {
            let q = from_columns(c);
            for (axis, col) in [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
                .into_iter()
                .zip(c)
            {
                assert!(close(rotate(q, axis), col), "{c:?}: {q:?}");
            }
        }
    }

    #[test]
    fn palm_frame_is_right_handed_and_points_at_the_fingers() {
        // A right hand, palm toward +z, fingers up (+y): index knuckle on the
        // +x side.
        let [x, y, z] = palm_frame(
            [0.0, 0.0, 0.0],
            [0.02, 0.08, 0.0],
            [0.0, 0.09, 0.0],
            [-0.03, 0.07, 0.0],
        )
        .unwrap();
        assert!(close(y, [0.0, 1.0, 0.0]));
        assert!(close(z, [0.0, 0.0, 1.0]), "out of the palm: {z:?}");
        assert!(close(cross(x, y), z), "right-handed");
    }

    #[test]
    fn nlerp_takes_the_short_way() {
        let a = [1.0, 0.0, 0.0, 0.0];
        let b = [-1.0, 0.0, 0.0, 0.0]; // the same rotation
        assert_eq!(nlerp(a, b, 0.5), a);
    }
}
