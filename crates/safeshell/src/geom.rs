//! Small pose helpers (the reference's frames.py formulas).
//! Poses are 4x4 row-major arrays; angles in radians, lengths in metres.

pub type M4 = [[f64; 4]; 4];
pub type M3 = [[f64; 3]; 3];
pub type V3 = [f64; 3];

pub const I3: M3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

pub fn mm4(a: &M4, b: &M4) -> M4 {
    let mut o = [[0.0; 4]; 4];
    for i in 0..4 {
        for j in 0..4 {
            o[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j] + a[i][3] * b[3][j];
        }
    }
    o
}

pub fn mm3(a: &M3, b: &M3) -> M3 {
    let mut o = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            o[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
        }
    }
    o
}

pub fn mv3(a: &M3, v: &V3) -> V3 {
    [
        a[0][0] * v[0] + a[0][1] * v[1] + a[0][2] * v[2],
        a[1][0] * v[0] + a[1][1] * v[1] + a[1][2] * v[2],
        a[2][0] * v[0] + a[2][1] * v[1] + a[2][2] * v[2],
    ]
}

pub fn tr3(a: &M3) -> M3 {
    [[a[0][0], a[1][0], a[2][0]], [a[0][1], a[1][1], a[2][1]], [a[0][2], a[1][2], a[2][2]]]
}

pub fn rot(t: &M4) -> M3 {
    [[t[0][0], t[0][1], t[0][2]], [t[1][0], t[1][1], t[1][2]], [t[2][0], t[2][1], t[2][2]]]
}

pub fn pos(t: &M4) -> V3 {
    [t[0][3], t[1][3], t[2][3]]
}

pub fn make(r: &M3, p: &V3) -> M4 {
    [
        [r[0][0], r[0][1], r[0][2], p[0]],
        [r[1][0], r[1][1], r[1][2], p[1]],
        [r[2][0], r[2][1], r[2][2], p[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

pub fn norm(v: &V3) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

pub fn dot(a: &V3, b: &V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub fn cross(a: &V3, b: &V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

pub fn add(a: &V3, b: &V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

pub fn sub(a: &V3, b: &V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub fn scale(a: &V3, s: f64) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

pub fn finite4(t: &M4) -> bool {
    t.iter().all(|r| r.iter().all(|x| x.is_finite()))
}

fn rot_z(a: f64) -> M3 {
    let (s, c) = a.sin_cos();
    [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
}

/// An angle [rad] in [-pi, pi).
pub fn wrap_pi(a: f64) -> f64 {
    (a + std::f64::consts::PI).rem_euclid(2.0 * std::f64::consts::PI) - std::f64::consts::PI
}

/// Head pose in the world frame -> head pose in the rotating body frame.
pub fn world_to_body(t: &M4, body_yaw: f64) -> M4 {
    let rz = rot_z(-body_yaw);
    make(&mm3(&rz, &rot(t)), &mv3(&rz, &pos(t)))
}

pub fn body_to_world(t: &M4, body_yaw: f64) -> M4 {
    world_to_body(t, -body_yaw)
}

pub fn so3_exp(w: &V3) -> M3 {
    let th = norm(w);
    if th < 1e-12 {
        return I3;
    }
    let k = scale(w, 1.0 / th);
    let kk: M3 = [[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]];
    let k2 = mm3(&kk, &kk);
    let (s, c) = th.sin_cos();
    let mut o = I3;
    for i in 0..3 {
        for j in 0..3 {
            o[i][j] += s * kk[i][j] + (1.0 - c) * k2[i][j];
        }
    }
    o
}

pub fn so3_log(r: &M3) -> V3 {
    let c = ((r[0][0] + r[1][1] + r[2][2] - 1.0) / 2.0).clamp(-1.0, 1.0);
    let th = c.acos();
    let v = [r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1]];
    if th < 1e-9 {
        return scale(&v, 0.5);
    }
    if th > std::f64::consts::PI - 1e-6 {
        // near pi: use the diagonal
        let mut a = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                a[i][j] = (r[i][j] + I3[i][j]) / 2.0;
            }
        }
        let mut i = 0;
        for k in 1..3 {
            if a[k][k] > a[i][i] {
                i = k;
            }
        }
        let d = a[i][i].max(1e-15).sqrt();
        let k = [a[0][i] / d, a[1][i] / d, a[2][i] / d];
        return scale(&k, th / norm(&k));
    }
    scale(&v, th / (2.0 * th.sin()))
}

/// Linear translation, geodesic rotation (rotation about the pose origin).
pub fn interpolate(ta: &M4, tb: &M4, u: f64) -> M4 {
    let (pa, pb) = (pos(ta), pos(tb));
    let p = add(&pa, &scale(&sub(&pb, &pa), u));
    let ra = rot(ta);
    let w = so3_log(&mm3(&rot(tb), &tr3(&ra)));
    make(&mm3(&so3_exp(&scale(&w, u)), &ra), &p)
}

/// (translation [m], rotation angle [rad]) between two poses.
pub fn pose_delta(ta: &M4, tb: &M4) -> (f64, f64) {
    let dt = norm(&sub(&pos(tb), &pos(ta)));
    let r = mm3(&rot(tb), &tr3(&rot(ta)));
    let v = [r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1]];
    (dt, (0.5 * norm(&v)).atan2(0.5 * (r[0][0] + r[1][1] + r[2][2] - 1.0)))
}

/// Closest rotation (polar factor U V^T of the SVD), as the reference filter does for rounded inputs.
pub fn orthonormalize(t: &M4) -> M4 {
    let r = rot(t);
    let m = nalgebra::Matrix3::from_fn(|i, j| r[i][j]);
    let svd = m.svd(true, true);
    let (Some(u), Some(vt)) = (svd.u, svd.v_t) else { return *t };
    let q = u * vt;
    let rq: M3 = [[q[(0, 0)], q[(0, 1)], q[(0, 2)]], [q[(1, 0)], q[(1, 1)], q[(1, 2)]], [q[(2, 0)], q[(2, 1)], q[(2, 2)]]];
    let mut o = make(&rq, &pos(t));
    o[3] = t[3];
    o
}
