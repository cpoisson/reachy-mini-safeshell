//! The measured head pose, checked against the platform and the motors (#101).
//!
//! The same motor angles fit several assemblies of the platform. The daemon's forward kinematics continues from its
//! last solution: once it has taken a wrong assembly, or has stopped short of a solution, it reports a wrong pose until
//! the daemon restarts. `Kin::measured_pose` refuses such a pose, and solves the motor angles again from neutral.

use crate::geom::*;
use crate::target::Kin;
use crate::tracking::Q6;

/// The head's yaw relative to the body: 65 degrees sent at most, and a head measured up to 11 degrees too far.
const YAW_LIMIT_DEG: f64 = 80.0;
/// Roll and pitch: the head is upright.
const TILT_LIMIT_DEG: f64 = 90.0;
/// Between the motors' angles and those of the reported pose [rad]: more than one 50 Hz tick at 4 rad/s.
const JOINT_TOL: f64 = 0.1;
/// Motor angles past their limits [rad]: measured, or a head pushed by hand.
const LIMIT_TOL: f64 = 0.2;
/// The reported pose and the one of the motors are the same pose [m, rad]: they are read one after the other.
const SAME_POSE: (f64, f64) = (0.005, 0.1);

fn joints7(q: &Q6) -> [f64; 7] {
    [0.0, q[0], q[1], q[2], q[3], q[4], q[5]]
}

fn pose(z: f64, yaw: f64) -> M4 {
    let (s, c) = yaw.sin_cos();
    make(&[[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], &[0.0, 0.0, z])
}

impl Kin {
    /// The six rods' lines as a determinant (Plucker coordinates, lengths over 40 mm). It is zero where two assemblies
    /// meet: neutral's assembly keeps neutral's sign, and the wrong ones next to it have the other sign.
    fn assembly(&self, t_body: &M4, q: &Q6) -> f64 {
        let (r, mut p) = (rot(t_body), pos(t_body));
        p[2] += self.p.head_z_offset;
        let mut m = nalgebra::Matrix6::<f64>::zeros();
        for (k, (ball, t_world_motor, _)) in self.p.branches.iter().enumerate() {
            let (s, c) = q[k].sin_cos();
            let arm = scale(&[c, s, 0.0], self.p.motor_arm_length);
            let tip = add(&mv3(&rot(t_world_motor), &arm), &pos(t_world_motor));
            let b = mv3(&r, ball);
            let u = sub(&add(&p, &b), &tip);
            let u = scale(&u, 1.0 / norm(&u));
            let v = scale(&cross(&b, &u), 1.0 / 0.04);
            for i in 0..3 {
                m[(k, i)] = u[i];
                m[(k, i + 3)] = v[i];
            }
        }
        m.determinant()
    }

    /// The six motor angles of a body pose the head can have, else None: in reach, within the limits, and in neutral's
    /// assembly.
    fn possible(&mut self, t_body: &M4) -> Option<Q6> {
        if !finite4(t_body) {
            return None;
        }
        let r = rot(t_body);
        let yaw = r[1][0].atan2(r[0][0]).to_degrees();
        let pitch = -r[2][0].clamp(-1.0, 1.0).asin().to_degrees();
        let roll = r[2][1].atan2(r[2][2]).to_degrees();
        if yaw.abs() > YAW_LIMIT_DEG || roll.abs() > TILT_LIMIT_DEG || pitch.abs() > TILT_LIMIT_DEG {
            return None;
        }
        let j = self.ik_fixed(t_body, 0.0);
        if !self.within_limits(&j, LIMIT_TOL) {
            return None;
        }
        let q: Q6 = std::array::from_fn(|i| j[i + 1]);
        let neutral = pose(0.0, 0.0);
        let j0 = self.ik_fixed(&neutral, 0.0);
        let q0: Q6 = std::array::from_fn(|i| j0[i + 1]);
        (self.assembly(t_body, &q) * self.assembly(&neutral, &q0) > 0.0).then_some(q)
    }

    /// The body pose of six motor angles in neutral's assembly. One solve from neutral takes a wrong assembly for one
    /// pose in five of the head's range, large turns among them, so the angles go from neutral's to `q` in steps.
    fn solve_from_neutral(&mut self, q: &Q6) -> Option<M4> {
        let neutral = pose(0.0, 0.0);
        let j0 = self.ik_fixed(&neutral, 0.0);
        for steps in [12usize, 60] {
            let mut f = neutral;
            for k in 1..=steps {
                let u = k as f64 / steps as f64;
                f = self.fk_n(&joints7(&std::array::from_fn(|i| j0[i + 1] + (q[i] - j0[i + 1]) * u)), &f, 6);
            }
            if self.solves(&f, q) {
                return Some(f);
            }
        }
        for yaw in [30.0f64, -30.0, 60.0, -60.0] {
            for z in [0.0, -0.02] {
                let f = self.fk_n(&joints7(q), &pose(z, yaw.to_radians()), 20);
                if self.solves(&f, q) {
                    return Some(f);
                }
            }
        }
        None
    }

    fn solves(&mut self, f: &M4, q: &Q6) -> bool {
        self.possible(f).is_some_and(|x| (0..6).all(|i| (x[i] - q[i]).abs() < 1e-3))
    }

    /// The measured head pose (world frame) to start from, or None. With the `motors`' six angles: the pose of these
    /// angles solved from neutral, or `reported` itself if it is that pose. If they give none, or without them: `reported`
    /// if the head can have it, and if it matches the motors.
    pub fn measured_pose(&mut self, reported: &M4, body_yaw: f64, motors: Option<&Q6>) -> Option<M4> {
        if !body_yaw.is_finite() {
            return None;
        }
        let motors = motors.filter(|q| q.iter().all(|x| x.is_finite()));
        if let Some(f) = motors.and_then(|q| self.solve_from_neutral(q)) {
            let solved = body_to_world(&f, body_yaw);
            let (m, rad) = pose_delta(&solved, reported);
            return Some(if m < SAME_POSE.0 && rad < SAME_POSE.1 { *reported } else { solved });
        }
        let x = self.possible(&world_to_body(reported, body_yaw))?;
        motors.is_none_or(|q| (0..6).all(|i| (x[i] - q[i]).abs() < JOINT_TOL)).then_some(*reported)
    }
}
