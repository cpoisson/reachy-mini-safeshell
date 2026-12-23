//! The move checker's geometry (`safeshell-check`): per-frame clearance of a move's commanded targets, the
//! worst-case speech wobble, and the proposed fix (Target clearance then smoothing).
//!
//! The checker works on commanded targets: it cannot see the overshoot, lag or tracking the robot adds at run
//! time. The report (ranges, verdicts, text) is formatted by the Python CLI.

use crate::assets::{Profile, JOINT_LIMITS};
use crate::geom::*;
use crate::target::{flag, Kin, KinParams, TargetFilter};
use crate::Core;

/// Worst-case wobble: every axis at once at the corner of this box, in the world frame (the full speech-wobble
/// amplitudes): x, y, z [mm], roll, pitch, yaw [deg].
pub const WOBBLE_MM: [f64; 3] = [6.75, 5.625, 3.375];
pub const WOBBLE_DEG: [f64; 3] = [3.375, 6.75, 11.25];

/// SDK head pose from position [mm] and extrinsic xyz Euler angles [deg] (as `create_head_pose(..., mm=True)`).
pub fn head_offset(x: &[f64; 6]) -> M4 {
    let r: [f64; 3] = std::array::from_fn(|i| x[3 + i].to_radians());
    let (sr, cr) = r[0].sin_cos();
    let (sp, cp) = r[1].sin_cos();
    let (sy, cy) = r[2].sin_cos();
    [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x[0] * 1e-3],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, x[1] * 1e-3],
        [-sp, cp * sr, cp * cr, x[2] * 1e-3],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

/// Translations add, rotations multiply in the world frame (R = R_off R_move), as the daemon does.
pub fn compose(t: &M4, off: &M4) -> M4 {
    make(&mm3(&rot(off), &rot(t)), &add(&pos(t), &pos(off)))
}

/// Largest displacement of any head point under the wobble box: the translation corner plus the rotation corner
/// times the head radius. Clearance is 1-Lipschitz in point displacement, so a frame whose clearance exceeds
/// margin + this bound cannot be pushed below the margin.
pub fn wobble_bound_mm(head_radius_mm: f64) -> f64 {
    norm(&WOBBLE_MM) + norm(&WOBBLE_DEG).to_radians() * head_radius_mm
}

/// Per-frame results of one scenario.
#[derive(Clone, Debug, Default)]
pub struct Frames {
    pub clearance: Vec<f64>,
    /// shell piece of the minimum (index into the profile's pieces; -1 none)
    pub piece: Vec<i64>,
    /// body-frame pose: x, y, z [mm], roll, pitch, yaw [deg]
    pub pose: Vec<[f64; 6]>,
    /// resolved body yaw [rad]
    pub body_yaw: Vec<f64>,
}

/// Information about a proposed fix.
#[derive(Clone, Debug, Default)]
pub struct FixInfo {
    pub frames: usize,
    pub frames_touched: usize,
    pub max_dev_mm: f64,
    pub max_dev_deg: f64,
    pub max_body_yaw_dev_deg: f64,
    pub filter_modified: usize,
    pub joint_limit_frames: usize,
    pub frames_smoothed: usize,
    /// frame indices touched (deviating from the original)
    pub touched: Vec<usize>,
}

pub struct Checker {
    pub core: Core,
    kin: Kin,
    pub head_radius_mm: f64,
}

impl Checker {
    pub fn new(profile: &Profile, kin: KinParams) -> Result<Checker, String> {
        Ok(Checker { core: profile.core()?, kin: Kin::new(kin), head_radius_mm: profile.head_radius_mm })
    }

    /// The body yaw the daemon's IK resolves for a world pose (automatic body yaw), the requested one when out of
    /// reach.
    fn resolved_yaw(&mut self, t: &M4, by: f64) -> f64 {
        let j = self.kin.ik(t, by);
        if j[0].is_finite() { j[0] } else { by }
    }

    /// Clearance of each commanded frame (world poses, requested body yaws) at the body yaw the daemon resolves.
    pub fn resolve(&mut self, poses: &[M4], by_req: &[f64]) -> Frames {
        let mut out = Frames::default();
        for (t, b) in poses.iter().zip(by_req) {
            let by = self.resolved_yaw(t, *b);
            let tb = world_to_body(t, by);
            let c = self.core.contact_body(&tb);
            out.clearance.push(c.signed_mm);
            out.piece.push(c.piece);
            let x = crate::predictive::xyzrpy(&tb);
            out.pose.push([x[0] * 1e3, x[1] * 1e3, x[2] * 1e3, x[3].to_degrees(), x[4].to_degrees(), x[5].to_degrees()]);
            out.body_yaw.push(by);
        }
        out
    }

    /// Worst-case clearance over the 64 corners of the wobble box for each frame; frames that provably stay above
    /// the margin keep their plain clearance (and no piece: -2).
    pub fn wobble_worst(&mut self, poses: &[M4], by_req: &[f64], margin: f64, plain: &[f64]) -> (Vec<f64>, Vec<i64>) {
        let bound = wobble_bound_mm(self.head_radius_mm);
        let amp = [WOBBLE_MM[0], WOBBLE_MM[1], WOBBLE_MM[2], WOBBLE_DEG[0], WOBBLE_DEG[1], WOBBLE_DEG[2]];
        // itertools.product((-1, 1), repeat=6): the first axis varies slowest
        let corners: Vec<M4> = (0..64u32).map(|c| head_offset(&std::array::from_fn(|i| if (c >> (5 - i)) & 1 == 1 { amp[i] } else { -amp[i] }))).collect();
        let mut out = plain.to_vec();
        let mut pieces = vec![-2i64; poses.len()];
        for k in 0..poses.len() {
            if !(plain[k] < margin + bound) {
                continue;
            }
            for off in &corners {
                let t = compose(&poses[k], off);
                let by = self.resolved_yaw(&t, by_req[k]);
                let c = self.core.contact_body(&world_to_body(&t, by));
                if c.signed_mm < out[k] {
                    out[k] = c.signed_mm;
                    pieces[k] = c.piece;
                }
            }
        }
        (out, pieces)
    }

    fn within(&mut self, t: &M4, by: f64) -> Option<f64> {
        let j = self.kin.ik(t, by);
        if !j.iter().all(|x| x.is_finite()) || (0..7).any(|i| j[i] < JOINT_LIMITS[i][0] - 1e-3 || j[i] > JOINT_LIMITS[i][1] + 1e-3) {
            return None;
        }
        Some(j[0])
    }

    /// A corrected move: Target clearance (`filter`, its margin), then a centred moving average (`window` frames, on
    /// translation and rotation vector) of the filter output over the frames it changed and their neighbours. A
    /// smoothed frame is kept only if it stays above the margin (or the filter's own clearance when the move starts
    /// inside it), has finite IK within the joint limits, and no step is faster than the original move or the
    /// filter output at the same tick, except the filter's release floor; frames that fail go back to the filter
    /// output until the whole stretch passes. Returns (poses, body yaws, info).
    #[allow(clippy::too_many_arguments)]
    pub fn propose_fix(&mut self, filter: &mut TargetFilter, heads: &[M4], body_yaws: &[f64], t: &[f64], tag: Option<&str>, margin: f64, window: usize) -> (Vec<M4>, Vec<f64>, FixInfo) {
        let res = filter.run_move(heads, body_yaws, t, None, tag);
        let n = heads.len();
        let res: Vec<_> = res.into_iter().map(|r| r.expect("no missing frame")).collect();
        let p: Vec<M4> = res.iter().map(|r| r.pose).collect();
        let b: Vec<f64> = res.iter().map(|r| r.body_yaw).collect();
        let clr: Vec<f64> = res.iter().map(|r| r.clearance_mm).collect();
        let allowed: Vec<bool> = res.iter().map(|r| r.flags & flag::ALLOWED != 0).collect();
        let changed: Vec<bool> = (0..n)
            .map(|k| {
                let (l, a) = pose_delta(&p[k], &heads[k]);
                l > 1e-6 || a > 1e-5 || (b[k] - body_yaws[k]).abs() > 1e-9
            })
            .collect();
        let half = window / 2;
        let mut zone = vec![false; n];
        for k in (0..n).filter(|&k| changed[k]) {
            for z in zone.iter_mut().take((k + half + 1).min(n)).skip(k.saturating_sub(half)) {
                *z = true;
            }
        }
        let (mut s, mut sb) = (p.clone(), b.clone());
        for k in (0..n).filter(|&k| zone[k]) {
            let (a, e) = (k.saturating_sub(half), (k + half + 1).min(n));
            let r0 = rot(&p[k]);
            let m = (e - a) as f64;
            let mut w = [0.0; 3];
            let mut c = [0.0; 3];
            for pi in &p[a..e] {
                w = add(&w, &so3_log(&mm3(&rot(pi), &tr3(&r0))));
                c = add(&c, &pos(pi));
            }
            s[k] = make(&mm3(&so3_exp(&scale(&w, 1.0 / m)), &r0), &scale(&c, 1.0 / m));
            sb[k] = b[a..e].iter().sum::<f64>() / m;
        }
        let dt = 1.0 / filter.cfg.rate_hz;
        let (floor_mm, floor_deg) = (filter.cfg.release_mm_s * dt, filter.cfg.release_deg_s * dt);
        let mut smoothed: Vec<usize> = (0..n).filter(|&k| zone[k]).collect();
        loop {
            let mut bad = vec![];
            for &k in &smoothed {
                let frame_ok = match self.within(&s[k], sb[k]) {
                    None => false,
                    Some(by) => {
                        let c = self.core.distance_body(&world_to_body(&s[k], by));
                        c >= margin.min(clr[k]) - 1e-6 || (allowed[k] && c >= clr[k] - 1e-6)
                    }
                };
                let step_ok = |k: usize| {
                    if k == 0 {
                        return true;
                    }
                    let (lin, ang) = pose_delta(&s[k - 1], &s[k]);
                    let (fl, fa) = pose_delta(&p[k - 1], &p[k]);
                    let (rl, ra) = pose_delta(&heads[k - 1], &heads[k]);
                    let by = (sb[k] - sb[k - 1]).abs().to_degrees();
                    let fby = (b[k] - b[k - 1]).abs().to_degrees();
                    let rby = (body_yaws[k] - body_yaws[k - 1]).abs().to_degrees();
                    lin * 1e3 <= (rl.max(fl) * 1e3).max(floor_mm) + 1e-9
                        && ang.to_degrees() <= ra.max(fa).to_degrees().max(floor_deg) + 1e-9
                        && by <= rby.max(fby).max(floor_deg) + 1e-9
                };
                let seg_ok = |me: &mut Self, k: usize| {
                    if k == 0 {
                        return true;
                    }
                    let (ta, tb) = (world_to_body(&s[k - 1], sb[k - 1]), world_to_body(&s[k], sb[k]));
                    let c = me.core.distance_body(&interpolate(&ta, &tb, 0.5));
                    c >= margin.min(clr[k]).min(clr[k - 1]) - 1e-6
                };
                if !(frame_ok && step_ok(k) && seg_ok(self, k) && (k + 1 >= n || step_ok(k + 1))) {
                    bad.push(k);
                }
            }
            if bad.is_empty() {
                break;
            }
            for &k in &bad {
                s[k] = p[k];
                sb[k] = b[k];
            }
            smoothed.retain(|k| !bad.contains(k));
        }
        let dev: Vec<(f64, f64)> = (0..n).map(|k| pose_delta(&s[k], &heads[k])).collect();
        let touched: Vec<usize> = (0..n).filter(|&k| dev[k].0 > 1e-6 || dev[k].1 > 1e-5 || (sb[k] - body_yaws[k]).abs() > 1e-9).collect();
        let info = FixInfo {
            frames: n,
            frames_touched: touched.len(),
            max_dev_mm: dev.iter().map(|d| d.0).fold(0.0, f64::max) * 1e3,
            max_dev_deg: dev.iter().map(|d| d.1).fold(0.0, f64::max).to_degrees(),
            max_body_yaw_dev_deg: (0..n).map(|k| (sb[k] - body_yaws[k]).abs()).fold(0.0, f64::max).to_degrees(),
            filter_modified: changed.iter().filter(|c| **c).count(),
            joint_limit_frames: res.iter().filter(|r| r.flags & flag::LIMIT_CLAMPED != 0).count(),
            frames_smoothed: smoothed.len(),
            touched,
        };
        (s, sb, info)
    }
}
