//! Native port of filter v2 (`reachy_mini_safeshell/_core/filter_v2.py`, docs/filter_v2.md "Native port").
//!
//! One core, two modes:
//!
//! * **full** (`FilterV2::run`): the whole requested move is known (a recorded move). Same steps and the same
//!   arithmetic as the Python filter: effective request, look-ahead shaping (targets, then the predicted
//!   measured poses of the shaped sequence, 3 rounds), per-tick gate on the predicted poses (head with
//!   regional margins, rods with the approach-speed rule), projection, bisection, hold, G6 for retract poses.
//! * **causal** (`FilterV2::step`): one call per daemon tick, live targets only. The lag model runs on the
//!   history of the outputs already sent, the request is extrapolated over the horizon instead of read
//!   ahead, and the shaping corrections are kept per tick (a correction found for a future tick is added
//!   to that tick's entry, so repeated detections play the role of the full mode's rounds). The gate is the
//!   full mode's gate. Bounded work: a query budget (GJK calls + FK solves) split between shaping and the
//!   gate, and a deadline; on overrun the tick fails safe (the last accepted output is held, three in a row
//!   latch), as in the native v1 filter.
//!
//! All tunable values come from the shared parameter file (reachy_mini_safeshell/_core/filter_v2_config.json) through
//! `V2Config`; nothing tunable is a constant here.

use crate::filter::{flag, Kin, KinParams};
use crate::geom::*;
use crate::Core;
use std::f64::consts::PI;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::time::Instant;

pub type Q6 = [f64; 6];
pub const ROWS: usize = 26;
const GROUP: usize = 4;
const WINDOW: i64 = 8;
const BALL_IN_HORN: V3 = [0.04, 0.0, 0.007];
const SCALE: Q6 = [1e3, 1e3, 1e3, 180.0 / PI, 180.0 / PI, 180.0 / PI];
const ROD_SPEED_BAND_MM: f64 = 12.0;
/// rod stage 1: subtracted from every bound [mm] (floating-point round-off of the segment distances)
const ROD_LB_SLACK_MM: f64 = 1e-4;
const BLEND_DEG: f64 = 7.5;
const LEAD: i64 = 2; // ticks: dead time and lag between a command and the pose it produces

// ------------------------------------------------------------------------------------------ helpers
/// Python's builtin min(a, b): a unless b < a (NaN handling as in Python).
fn pymin(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

fn pymax(a: f64, b: f64) -> f64 {
    if b > a {
        b
    } else {
        a
    }
}

/// numpy min: NaN-propagating.
fn npmin(v: impl IntoIterator<Item = f64>) -> f64 {
    let mut m = f64::INFINITY;
    for x in v {
        if x.is_nan() {
            return f64::NAN;
        }
        if x < m {
            m = x;
        }
    }
    m
}

fn pymod360(x: f64) -> f64 {
    let m = x % 360.0;
    if m != 0.0 && m < 0.0 {
        m + 360.0
    } else {
        m
    }
}

pub fn pose6(x: &Q6) -> M4 {
    let (sr, cr) = x[3].sin_cos();
    let (sp, cp) = x[4].sin_cos();
    let (sy, cy) = x[5].sin_cos();
    [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x[0]],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, x[1]],
        [-sp, cp * sr, cp * cr, x[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

pub fn xyzrpy(t: &M4) -> Q6 {
    let pitch = -(t[2][0].clamp(-1.0, 1.0)).asin();
    let roll = t[2][1].atan2(t[2][2]);
    let yaw = t[1][0].atan2(t[0][0]);
    [t[0][3], t[1][3], t[2][3], roll, pitch, yaw]
}

fn scaled(t: &M4) -> Q6 {
    let x = xyzrpy(t);
    std::array::from_fn(|i| x[i] * SCALE[i])
}

fn unscale(x: &Q6) -> M4 {
    pose6(&std::array::from_fn(|i| x[i] / SCALE[i]))
}

fn add6(a: &Q6, b: &Q6) -> Q6 {
    std::array::from_fn(|i| a[i] + b[i])
}

fn rz4(a: f64) -> M4 {
    let (s, c) = a.sin_cos();
    [[c, -s, 0.0, 0.0], [s, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]
}

fn sign(x: f64) -> f64 {
    if x > 0.0 {
        1.0
    } else if x < 0.0 {
        -1.0
    } else {
        x // 0 (or NaN), as np.sign
    }
}

/// numpy.interp (xp increasing, constant beyond the ends).
fn interp(x: f64, xp: &[f64], fp: &[f64]) -> f64 {
    let n = xp.len();
    if x <= xp[0] {
        return fp[0];
    }
    if x >= xp[n - 1] {
        return fp[n - 1];
    }
    let mut j = 0;
    while j + 1 < n && xp[j + 1] <= x {
        j += 1;
    }
    if xp[j] == x {
        return fp[j];
    }
    let slope = (fp[j + 1] - fp[j]) / (xp[j + 1] - xp[j]);
    slope * (x - xp[j]) + fp[j]
}

// ------------------------------------------------------------------------------------------ config
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Extrap {
    Hold,
    Velocity,
    Accel,
}

/// Same fields as `reachy_mini_safeshell._core.filter_v2.V2Config`, plus the causal mode's budget and extrapolation.
/// The per-rod and per-region values are filled from the shared parameter file by reachy_mini_safeshell._core._native.
#[derive(Clone, Debug)]
pub struct V2Config {
    pub rate_hz: f64,
    pub head_target_mm: f64,
    /// (azimuth [deg], bias [mm]) per region
    pub head_bias_mm: Vec<(f64, f64)>,
    pub rod_static_mm: Q6,
    pub rod_vcap_mm_s: Q6,
    pub rod_tau_s: Q6,
    pub rod_cap_mm: Q6,
    pub rod_margin_mm: Q6,
    pub rod_window_s: f64,
    pub rods: bool,
    pub predict: bool,
    pub horizon_s: f64,
    pub preview_s: f64,
    pub release_s: f64,
    pub weights: Q6,
    pub exaggerate_weight: f64,
    pub proj_iters: usize,
    pub overshoot_mm: f64,
    pub speed_factor: f64,
    pub release_mm_s: f64,
    pub release_deg_s: f64,
    pub bisect_iters: usize,
    pub seg_step_mm: f64,
    pub seg_max_samples: usize,
    pub allow_tags: Vec<String>,
    pub g6_ref_mm: f64,
    pub g6_rate_per_s: f64,
    pub g6_creep_mm_s: f64,
    pub g6_band_mm: f64,
    pub g6_tangential_mm_s: f64,
    pub floor_tol_mm: f64,
    pub library_caps: (f64, f64),
    pub shape_rounds: usize,
    pub limit_tol_rad: f64,
    /// rim-lip effective radii (reported rod clearance only): back, side, back sector [deg]
    pub lip_back_mm: f64,
    pub lip_side_mm: f64,
    pub lip_back_sector_deg: (f64, f64),
    // ---- causal mode
    pub extrapolate: Extrap,
    /// window [s] of the request's own peak step for the speed rule (full mode: the whole move)
    pub speed_window_s: f64,
    /// per-tick budget: GJK calls + FK solves (None: unbounded)
    pub max_queries: Option<u64>,
    /// share of the budget the shaping may use; the rest is the gate's
    pub shape_share: f64,
    pub deadline_s: Option<f64>,
    pub enforce: bool,
    pub latch_after: u32,
    /// predicted head poses within a displacement bound of a clearance known to be large are not queried
    /// (exact lower bound; causal mode only, the full mode keeps the Python arithmetic)
    pub skip_bound: bool,
    /// head channel: predicted poses past the horizon every tail_step_s up to tail_s (0: none)
    pub tail_s: f64,
    pub tail_step_s: f64,
    /// two-stage head queries (causal mode): stage 1 is a cheap exact lower bound of the slack (bounding
    /// spheres and separating axes per shell piece, the regional bias bounded per piece, no narrow phase);
    /// stage 2, the GJK/EPA query, runs only when that bound is below cascade_band_mm (slack units, so a value
    /// settled by stage 1 is always >= cascade_band_mm >= 0 and never sets a negative floor)
    pub cascade: bool,
    pub cascade_band_mm: f64,
    /// rod stage 1 (causal mode): a lower bound of each rod's value (one segment-segment distance to a capsule
    /// around the rod's band window); the exact rod search runs only on rods whose value can still change a
    /// decision or a reported value (bit-identical outputs)
    pub rod_cascade: bool,
}

impl Default for V2Config {
    fn default() -> Self {
        V2Config {
            rate_hz: 50.0,
            head_target_mm: 3.0,
            head_bias_mm: vec![(0.0, 2.6), (45.0, 4.9), (90.0, 3.0), (135.0, 6.7), (180.0, 5.6), (225.0, 5.6), (270.0, 3.0), (315.0, 3.0)],
            rod_static_mm: [0.0; 6],
            rod_vcap_mm_s: [20.0; 6],
            rod_tau_s: [0.15; 6],
            rod_cap_mm: [8.0; 6],
            rod_margin_mm: [0.3; 6],
            rod_window_s: 0.1,
            rods: true,
            predict: true,
            horizon_s: 0.14,
            preview_s: 0.14,
            release_s: 0.14,
            weights: [1.0, 4.0, 1.0, 1.0, 1.0, 10.0],
            exaggerate_weight: 10.0,
            proj_iters: 8,
            overshoot_mm: 0.3,
            speed_factor: 1.2,
            release_mm_s: 25.0,
            release_deg_s: 30.0,
            bisect_iters: 6,
            seg_step_mm: 0.5,
            seg_max_samples: 32,
            allow_tags: vec![],
            g6_ref_mm: 5.0,
            g6_rate_per_s: 4.0,
            g6_creep_mm_s: 3.0,
            g6_band_mm: 2.0,
            g6_tangential_mm_s: 10.0,
            floor_tol_mm: 0.05,
            library_caps: (1.578940 * 1.1, 34.906585 * 1.1),
            shape_rounds: 3,
            limit_tol_rad: 1e-3,
            lip_back_mm: 4.4,
            lip_side_mm: 4.4,
            lip_back_sector_deg: (225.0, 315.0),
            extrapolate: Extrap::Velocity,
            speed_window_s: 0.5,
            max_queries: Some(400),
            shape_share: 0.4,
            deadline_s: None,
            enforce: true,
            latch_after: 3,
            skip_bound: true,
            cascade: true,
            cascade_band_mm: 10.0,
            rod_cascade: true,
            tail_s: 0.32,
            tail_step_s: 0.06,
        }
    }
}

// ------------------------------------------------------------------------------------------ tracking model
#[derive(Clone, Copy, Debug)]
pub struct Lag {
    pub d: f64,
    pub w: f64,
    pub z: f64,
}

/// Lag model: per Stewart motor a dead time then a second-order lag, then a static affine offset.
#[derive(Clone, Debug)]
pub struct TrackModel {
    pub lags: [Lag; 6],
    pub k: [[f64; 6]; 6],
    pub b: Q6,
}

pub fn step_response(l: &Lag, tau: f64) -> f64 {
    if !(tau > l.d) {
        return 0.0;
    }
    let t = (tau - l.d).max(0.0);
    let (w, z) = (l.w, l.z);
    if (z - 1.0).abs() < 1e-6 {
        1.0 - (-w * t).exp() * (1.0 + w * t)
    } else if z < 1.0 {
        let wd = w * (1.0 - z * z).sqrt();
        1.0 - (-z * w * t).exp() * ((wd * t).cos() + z / (1.0 - z * z).sqrt() * (wd * t).sin())
    } else {
        let r = (z * z - 1.0).sqrt();
        let (s1, s2) = (-w * (z - r), -w * (z + r));
        1.0 - (s2 * (s1 * t).exp() - s1 * (s2 * t).exp()) / (s2 - s1)
    }
}

pub struct Tracking {
    pub model: TrackModel,
    pub m: usize,
    pub h: usize,
    /// sparse ticks past the horizon where `predict` also predicts (head channel)
    pub tail: Vec<usize>,
    g: Vec<Q6>,
}

impl Tracking {
    pub fn new(model: TrackModel, dt: f64, memory_s: f64, h: usize, tail: Vec<usize>) -> Self {
        let m = (memory_s / dt).round_ties_even() as usize;
        let tail: Vec<usize> = tail.into_iter().filter(|j| *j > h).collect();
        let last = tail.iter().copied().fold(h, usize::max);
        let g = (0..m + last + 1).map(|n| std::array::from_fn(|j| step_response(&model.lags[j], n as f64 * dt))).collect();
        Tracking { model, m, h, tail, g }
    }

    pub fn statik(&self, y: &Q6) -> Q6 {
        std::array::from_fn(|i| {
            let mut s = 0.0;
            for j in 0..6 {
                s += y[j] * self.model.k[i][j];
            }
            (y[i] + s) + self.model.b[i]
        })
    }

    /// Predicted joints at tick `idx` of a joint-target sequence `q` (index 0 is the base): q[0] + sum of the
    /// steps weighted by the step response at their age (the step at `idx` itself has not started; `q` may
    /// end before `idx`: the last target is held).
    fn at(&self, q: &[Q6], idx: usize) -> Q6 {
        let mut out = q[0];
        for c in 0..6 {
            let mut s = 0.0;
            for i in 1..=idx.min(q.len() - 1) {
                s += (q[i][c] - q[i - 1][c]) * self.g[idx - i][c];
            }
            out[c] = q[0][c] + s;
        }
        out
    }

    /// Python Tracking.predict: ticks k+1..k+H after sending q_new at tick k and holding it, then the tail
    /// ticks, then steady state.
    pub fn predict(&self, hist: &[Q6], q_new: &Q6) -> Vec<Q6> {
        let mut qs: Vec<Q6> = hist.to_vec();
        qs.push(*q_new);
        let m = self.m;
        let mut out = Vec::with_capacity(self.h + self.tail.len() + 1);
        for j in (1..=self.h).chain(self.tail.iter().copied()) {
            let mut o = qs[0];
            for c in 0..6 {
                let mut s = 0.0;
                for i in 0..m {
                    s += (qs[i + 1][c] - qs[i][c]) * self.g[(m - 1 - i) + j][c];
                }
                o[c] = qs[0][c] + s;
            }
            out.push(self.statik(&o));
        }
        out.push(self.statik(q_new));
        out
    }

    /// Python Tracking.predict_seq: ticks k..k+H (k independent of q_new), then the steady state.
    pub fn predict_seq(&self, hist: &[Q6], q_new: &Q6) -> Vec<Q6> {
        let mut qs: Vec<Q6> = hist.to_vec();
        qs.push(*q_new);
        let m = self.m;
        let mut out = Vec::with_capacity(self.h + 2);
        for j in 0..=self.h {
            let mut o = qs[0];
            for c in 0..6 {
                let mut s = 0.0;
                for i in 0..m {
                    s += (qs[i + 1][c] - qs[i][c]) * self.g[(m - 1 - i) + j][c];
                }
                o[c] = qs[0][c] + s;
            }
            out.push(self.statik(&o));
        }
        out.push(self.statik(q_new));
        out
    }

    /// Whole-move prediction (Python _lagged): the step response over the whole move, no memory cut.
    pub fn lagged(&self, q: &[Q6], rate: f64) -> Vec<Q6> {
        let n = q.len();
        let g: Vec<Q6> = (0..n).map(|t| std::array::from_fn(|j| step_response(&self.model.lags[j], t as f64 / rate))).collect();
        (0..n)
            .map(|k| {
                let mut o = [0.0; 6];
                for c in 0..6 {
                    let mut s = 0.0;
                    for i in 1..=k {
                        s += (q[i][c] - q[i - 1][c]) * g[k - i][c];
                    }
                    o[c] = q[0][c] + s;
                }
                self.statik(&o)
            })
            .collect()
    }
}

// ------------------------------------------------------------------------------------------ fast kinematics
/// The daemon's analytic IK (same formula as `reachy_mini_rust_kinematics::inverse_kinematics` at body yaw 0),
/// without allocations, with the motor frames inverted once. Used by the causal mode only (the full mode calls
/// the crate, as the Python filter does).
pub struct FastIk {
    inv: [M4; 6],
    bp: [V3; 6],
    sol: Q6,
    rs: f64,
    rp: f64,
    z: f64,
}

impl FastIk {
    fn new(p: &KinParams) -> Self {
        let inv = std::array::from_fn(|i| {
            let m = nalgebra::Matrix4::from_fn(|r, c| p.branches[i].1[r][c]);
            let v = m.try_inverse().unwrap_or(m);
            std::array::from_fn(|r| std::array::from_fn(|c| v[(r, c)]))
        });
        FastIk { inv, bp: std::array::from_fn(|i| p.branches[i].0), sol: std::array::from_fn(|i| p.branches[i].2), rs: p.motor_arm_length, rp: p.rod_length, z: p.head_z_offset }
    }

    fn wrap(a: f64) -> f64 {
        a - (2.0 * PI) * ((a + PI) * (1.0 / (2.0 * PI))).floor()
    }

    pub fn ik(&self, t_body: &M4) -> Option<Q6> {
        let mut t = *t_body;
        t[2][3] += self.z;
        let (r, p0) = (rot(&t), pos(&t));
        let (rs, rp) = (self.rs, self.rp);
        let mut q = [0.0; 6];
        for k in 0..6 {
            let w = add(&mv3(&r, &self.bp[k]), &p0);
            let m = &self.inv[k];
            let px = m[0][0] * w[0] + m[0][1] * w[1] + m[0][2] * w[2] + m[0][3];
            let py = m[1][0] * w[0] + m[1][1] * w[1] + m[1][2] * w[2] + m[1][3];
            let pz = m[2][0] * w[0] + m[2][1] * w[1] + m[2][2] * w[2] + m[2][3];
            let x = px * px + 2.0 * px * rs + py * py + pz * pz - rp * rp + rs * rs;
            let (px2, py2, pz2, rp2, rs2) = (px * px, py * py, pz * pz, rp * rp, rs * rs);
            let disc = -(px2 * px2) - 2.0 * px2 * py2 - 2.0 * px2 * pz2 + 2.0 * px2 * rp2 + 2.0 * px2 * rs2 - py2 * py2 - 2.0 * py2 * pz2
                + 2.0 * py2 * rp2
                + 2.0 * py2 * rs2
                - pz2 * pz2
                + 2.0 * pz2 * rp2
                - 2.0 * pz2 * rs2
                - rp2 * rp2
                + 2.0 * rp2 * rs2
                - rs2 * rs2;
            let y = 2.0 * py * rs + self.sol[k] * disc.sqrt();
            q[k] = Self::wrap(2.0 * y.atan2(x));
            if !q[k].is_finite() {
                return None;
            }
        }
        Some(q)
    }
}

// ------------------------------------------------------------------------------------------ rods
/// Rim-lip rod test (reachy_mini_safeshell._core.rod_lip): per rod, centre-line distance to the rim band.
pub struct RodLip {
    pub band: Vec<[[f64; 3]; ROWS]>,
    /// per azimuth, bounding spheres of groups of GROUP rows (centre, radius), for the exact pruning
    pub groups: Vec<[(V3, f64); ROWS.div_ceil(GROUP)]>,
    pub t_motor: [M4; 6],
    pub head_ball: [V3; 6],
    pub t_bd0_inv: M4,
    pub z_offset: f64,
    /// per rod, the row group (azimuth * 8 + group) that held the closest point last time: scanned first, so
    /// the bound that prunes the other groups is tight from the start (same minimum, fewer groups scanned)
    warm: [std::sync::atomic::AtomicU32; 6],
    /// rod stage 1, per window centre azimuth: a capsule (axis ends, radius [m]) holding the bounding sphere of
    /// every azimuth of the window (`spheres`). Its axis is the chord between the window's end spheres.
    pub capsules: Vec<(V3, V3, f64)>,
    /// per azimuth, a capsule around the line of its rows (exact search: azimuths pruned as a whole)
    pub az_caps: Vec<(V3, V3, f64)>,
    /// per azimuth c, a capsule holding the rows of azimuths c-1, c, c+1 (rod stage 1: the exact distance)
    pub tri_caps: Vec<(V3, V3, f64)>,
}

/// rod stage 1: centres of the three-azimuth capsules covering a window (base - 8 ..= base + 9)
const TRI_CENTRES: [i64; 6] = [-7, -4, -1, 2, 5, 8];

/// A capsule (axis ends, radius [m]) holding the finite points of some azimuths' rows: axis from the mean of
/// their first three rows to the mean of their last three; radius -inf when no point is finite (never closer).
fn capsule_of(rows: &[&[[f64; 3]; ROWS]]) -> (V3, V3, f64) {
    let mean = |sel: &mut dyn Iterator<Item = &[f64; 3]>| {
        let pts: Vec<&[f64; 3]> = sel.filter(|p| p.iter().all(|x| x.is_finite())).collect();
        (!pts.is_empty()).then(|| scale(&pts.iter().fold([0.0; 3], |a, p| add(&a, p)), 1.0 / pts.len() as f64))
    };
    let a = mean(&mut rows.iter().flat_map(|r| r[..3].iter()));
    let e = mean(&mut rows.iter().flat_map(|r| r[ROWS - 3..].iter()));
    let (Some(a), Some(e)) = (a, e) else { return ([0.0; 3], [0.0; 3], f64::NEG_INFINITY) };
    let rad = rows.iter().flat_map(|r| r.iter()).filter(|p| p.iter().all(|x| x.is_finite())).map(|p| point_seg(p, &a, &e)).fold(0.0, f64::max);
    (a, e, rad * (1.0 + 1e-12) + 1e-12)
}

/// A pose prepared for the rod test (`RodLip::prepare`): rod ends, window centres, stage-1 bounds [mm], and the
/// rod values resolved so far (`RodLip::resolve`).
#[derive(Clone, Copy, Debug)]
pub struct RodQ {
    low: [V3; 6],
    top: [V3; 6],
    base: [i64; 6],
    pub lb: Q6,
    pub cen: Q6,
    pub az: Q6,
    pub done: [bool; 6],
}

fn point_seg(p: &V3, a: &V3, b: &V3) -> f64 {
    let d = sub(b, a);
    let dd = dot(&d, &d);
    let t = if dd > 0.0 { (dot(&sub(p, a), &d) / dd).clamp(0.0, 1.0) } else { 0.0 };
    norm(&sub(p, &add(a, &scale(&d, t))))
}

/// Distance between the segments p1-q1 and p2-q2 (Ericson, Real-Time Collision Detection 5.1.9; the
/// denominator as a squared cross product, without cancellation).
fn seg_seg(p1: &V3, q1: &V3, p2: &V3, q2: &V3) -> f64 {
    let (d1, d2, r) = (sub(q1, p1), sub(q2, p2), sub(p1, p2));
    let (a, e, f) = (dot(&d1, &d1), dot(&d2, &d2), dot(&d2, &r));
    const EPS: f64 = 1e-18;
    let (s, t) = if a <= EPS && e <= EPS {
        (0.0, 0.0)
    } else if a <= EPS {
        (0.0, (f / e).clamp(0.0, 1.0))
    } else {
        let c = dot(&d1, &r);
        if e <= EPS {
            ((-c / a).clamp(0.0, 1.0), 0.0)
        } else {
            let b = dot(&d1, &d2);
            let x = cross(&d1, &d2);
            let den = dot(&x, &x);
            let mut s = if den > 0.0 { ((b * f - c * e) / den).clamp(0.0, 1.0) } else { 0.0 };
            let mut t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            }
            (s, t)
        }
    };
    norm(&sub(&add(p1, &scale(&d1, s)), &add(p2, &scale(&d2, t))))
}

fn sphere_of(pts: &[[f64; 3]]) -> (V3, f64) {
    let pts: Vec<&[f64; 3]> = pts.iter().filter(|p| p.iter().all(|x| x.is_finite())).collect();
    if pts.is_empty() {
        return ([0.0; 3], f64::NEG_INFINITY); // no point: never pruned... and never closer (skipped below)
    }
    let c = scale(&pts.iter().fold([0.0; 3], |a, p| add(&a, p)), 1.0 / pts.len() as f64);
    (c, pts.iter().map(|p| norm(&sub(p, &c))).fold(0.0, f64::max))
}

impl RodLip {
    pub fn new(band: Vec<[[f64; 3]; ROWS]>, t_motor: [M4; 6], head_ball: [V3; 6], t_bd0_inv: M4, z_offset: f64) -> Self {
        let groups = band.iter().map(|rows| std::array::from_fn(|g| sphere_of(&rows[g * GROUP..((g + 1) * GROUP).min(ROWS)]))).collect();
        let mut l = RodLip { band, groups, t_motor, head_ball, t_bd0_inv, z_offset, warm: std::array::from_fn(|_| std::sync::atomic::AtomicU32::new(u32::MAX)), capsules: vec![], az_caps: vec![], tri_caps: vec![] };
        let nb = l.band.len() as i64;
        l.az_caps = (0..nb).map(|k| capsule_of(&[&l.band[k as usize]])).collect();
        l.tri_caps = (0..nb).map(|k| capsule_of(&[-1, 0, 1].map(|i| &l.band[(k + i).rem_euclid(nb) as usize]))).collect();
        let sph = l.spheres();
        let n = sph.len() as i64;
        l.capsules = (0..n)
            .map(|b| {
                let at = |i: i64| sph[(b + i).rem_euclid(n) as usize];
                let (a, e) = (at(-WINDOW).0, at(WINDOW).0);
                // every sphere of the window inside the capsule: distance of its centre to the axis plus its radius
                let rad = (-WINDOW..=WINDOW).map(|i| point_seg(&at(i).0, &a, &e) + at(i).1).fold(0.0, f64::max);
                (a, e, rad * (1.0 + 1e-12) + 1e-12)
            })
            .collect();
        l
    }

    /// Bounding sphere (centre, radius) of each azimuth's band points, for the far-rod bound.
    pub fn spheres(&self) -> Vec<(V3, f64)> {
        self.band
            .iter()
            .map(|rows| {
                let pts: Vec<&[f64; 3]> = rows.iter().filter(|p| p.iter().all(|x| x.is_finite())).collect();
                let n = pts.len().max(1) as f64;
                let c = pts.iter().fold([0.0; 3], |a, p| add(&a, p));
                let c = scale(&c, 1.0 / n);
                let r = pts.iter().map(|p| norm(&sub(p, &c))).fold(0.0, f64::max);
                (c, r)
            })
            .collect()
    }

    pub fn ends(&self, tb: &M4, q6: &Q6) -> ([V3; 6], [V3; 6]) {
        let mut t = *tb;
        t[2][3] += self.z_offset;
        let x = mm4(&self.t_bd0_inv, &t);
        let (r, p) = (rot(&x), pos(&x));
        let top = std::array::from_fn(|i| add(&mv3(&r, &self.head_ball[i]), &p));
        let low = std::array::from_fn(|i| {
            let f = mm4(&self.t_motor[i], &rz4(q6[i]));
            add(&mv3(&rot(&f), &BALL_IN_HORN), &pos(&f))
        });
        (low, top)
    }

    /// (centre-line distance [mm], azimuth [deg] of the closest band point) per rod.
    pub fn per_rod(&self, tb: &M4, q6: &Q6) -> (Q6, Q6) {
        self.per_rod_bounded(tb, q6, None)
    }

    /// As per_rod; with `far = Some((spheres, mm))`, a rod whose window is farther than `mm` (sphere lower bound)
    /// gets that lower bound instead of the exact distance (only ever above `mm`).
    pub fn per_rod_bounded(&self, tb: &M4, q6: &Q6, far: Option<(&[(V3, f64)], f64)>) -> (Q6, Q6) {
        let (low, top) = self.ends(tb, q6);
        let mut cen = [0.0; 6];
        let mut azo = [0.0; 6];
        for r in 0..6 {
            let base = self.base_of(&low[r], &top[r]);
            (cen[r], azo[r]) = self.one(r, &low[r], &top[r], base, far);
        }
        (cen, azo)
    }

    /// Centre azimuth [deg, integer] of the band window searched for a rod (lower and upper ball centres).
    fn base_of(&self, lo: &V3, tp: &V3) -> i64 {
        let d = sub(tp, lo);
        let mid = scale(&add(lo, tp), 0.5);
        let mut az = pymod360(mid[1].atan2(mid[0]).to_degrees());
        for _ in 0..2 {
            let zl = self.band[(az.round_ties_even() as i64).rem_euclid(360) as usize][0][2];
            let den = if d[2].abs() > 1e-9 { d[2] } else { 1e-9 };
            let t = ((zl - lo[2]) / den).clamp(0.0, 1.0);
            let x = add(lo, &scale(&d, t));
            az = pymod360(x[1].atan2(x[0]).to_degrees());
        }
        az.round_ties_even() as i64
    }

    /// Rod stage 1 (causal mode): the rod ends, the window of each rod and a lower bound [mm] of the value the
    /// rod test returns for it (`resolve`), one segment-segment distance per rod (see `capsules`).
    ///
    /// The value is the window's sphere bound when that is above `far_mm`, else the exact window distance; so it
    /// is at least both the sphere bound (>= the window capsule's bound) and min(far_mm, exact distance) (>= the
    /// bound of the capsules around each three azimuths).
    pub fn prepare(&self, tb: &M4, q6: &Q6, far_mm: f64) -> RodQ {
        let (low, top) = self.ends(tb, q6);
        let mut q = RodQ { low, top, base: [0; 6], lb: [0.0; 6], cen: [f64::NAN; 6], az: [f64::NAN; 6], done: [false; 6] };
        for r in 0..6 {
            let (lo, tp) = (&low[r], &top[r]);
            let b = self.base_of(lo, tp);
            q.base[r] = b;
            let (a, e, rad) = self.capsules[b.rem_euclid(360) as usize];
            let sphere = seg_seg(lo, tp, &a, &e) - rad;
            let mut exact = f64::INFINITY;
            for c in TRI_CENTRES {
                let (a, e, rad) = self.tri_caps[(b + c).rem_euclid(360) as usize];
                exact = exact.min(seg_seg(lo, tp, &a, &e) - rad);
            }
            q.lb[r] = (sphere * 1e3).max((exact * 1e3).min(far_mm)) - ROD_LB_SLACK_MM;
        }
        q
    }

    /// The rod test's value for rod `r` of a prepared pose (same value as `per_rod_bounded`).
    pub fn resolve(&self, q: &mut RodQ, r: usize, far: Option<(&[(V3, f64)], f64)>) -> f64 {
        if !q.done[r] {
            (q.cen[r], q.az[r]) = self.one(r, &q.low[r], &q.top[r], q.base[r], far);
            q.done[r] = true;
        }
        q.cen[r]
    }

    /// (centre-line distance [mm], azimuth [deg] of the closest band point) of one rod, window centred on `base`.
    fn one(&self, r: usize, lo: &V3, tp: &V3, base: i64, far: Option<(&[(V3, f64)], f64)>) -> (f64, f64) {
        let (lo, tp) = (*lo, *tp);
        let d = sub(&tp, &lo);
        let dd = dot(&d, &d);
        let mut order: [(f64, i64); 2 * WINDOW as usize + 1] = std::array::from_fn(|i| (f64::NEG_INFINITY, (base + i as i64 - WINDOW).rem_euclid(360)));
        if let Some((sph, mm)) = far {
            // sphere lower bound per azimuth: skip the far rod, and visit the window nearest first
            let mut lb = f64::INFINITY;
            for o in order.iter_mut() {
                let (c, rad) = sph[o.1 as usize];
                let el = sub(&c, &lo);
                let tt = (dot(&el, &d) / dd).clamp(0.0, 1.0);
                o.0 = norm(&sub(&c, &add(&lo, &scale(&d, tt)))) - rad;
                lb = lb.min(o.0);
            }
            if lb * 1e3 > mm {
                return (lb * 1e3, base.rem_euclid(360) as f64);
            }
            // exact search: the rows at the base azimuth give an upper bound, then every row group whose
            // sphere bound is below the best distance so far is scanned (no sort, no allocation)
            // squared distances for the point scan (sqrt is monotonic: the same minimum), the best distance
            // itself for the sphere bounds
            let dist2 = |e: &[f64; 3]| {
                let el = sub(e, &lo);
                let tt = (dot(&el, &d) / dd).clamp(0.0, 1.0);
                let v = sub(e, &add(&lo, &scale(&d, tt)));
                v[0] * v[0] + v[1] * v[1] + v[2] * v[2]
            };
            let kb = base.rem_euclid(360);
            let mut best2 = f64::INFINITY;
            let mut best_k = kb;
            let mut best_g = (kb, 0usize);
            let w = self.warm[r].load(std::sync::atomic::Ordering::Relaxed);
            if w != u32::MAX {
                let (wk, wg) = ((w / 8) as i64, (w % 8) as usize);
                if order.iter().any(|o| o.1 == wk) && wk != kb {
                    for e in &self.band[wk as usize][wg * GROUP..((wg + 1) * GROUP).min(ROWS)] {
                        let x = dist2(e);
                        if x < best2 {
                            best2 = x;
                            best_k = wk;
                            best_g = (wk, wg);
                        }
                    }
                }
            }
            for (i, e) in self.band[kb as usize].iter().enumerate() {
                let x = dist2(e);
                if x < best2 || (x == best2 && best_k != kb) {
                    best2 = x;
                    best_k = kb;
                    best_g = (kb, i / GROUP);
                }
            }
            let mut best = best2.sqrt();
            for &(lbk, k) in &order {
                if !(lbk < best) || k == kb {
                    continue; // the whole azimuth's band is farther than the best distance
                }
                // the azimuth's rows lie in a thin capsule around their line: farther than the best distance
                // as a whole (strictly closer points only replace the best)
                let (a, e, rad) = self.az_caps[k as usize];
                if !(seg_seg(&lo, &tp, &a, &e) - rad - ROD_LB_SLACK_MM * 1e-3 < best) {
                    continue;
                }
                for (g, (c, rad)) in self.groups[k as usize].iter().enumerate() {
                    if *rad == f64::NEG_INFINITY || k == kb {
                        continue;
                    }
                    let el = sub(c, &lo);
                    let tt = (dot(&el, &d) / dd).clamp(0.0, 1.0);
                    if !(norm(&sub(c, &add(&lo, &scale(&d, tt)))) - rad < best) {
                        continue;
                    }
                    for e in &self.band[k as usize][g * GROUP..((g + 1) * GROUP).min(ROWS)] {
                        let x = dist2(e);
                        if x < best2 {
                            best2 = x;
                            best = x.sqrt();
                            best_k = k;
                            best_g = (k, g);
                        }
                    }
                }
            }
            self.warm[r].store((best_g.0 * 8 + best_g.1 as i64) as u32, std::sync::atomic::Ordering::Relaxed);
            return (best * 1e3, best_k as f64);
        }
        let mut best = f64::INFINITY;
        let mut best_k = 0i64;
        for (lbk, k) in order {
            if lbk >= best {
                break;
            }
            for e in &self.band[k as usize] {
                let el = sub(e, &lo);
                let tt = (dot(&el, &d) / dd).clamp(0.0, 1.0);
                let c = add(&lo, &scale(&d, tt));
                let v = sub(e, &c);
                let mut dist = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
                if dist.is_nan() {
                    dist = f64::INFINITY;
                }
                if dist < best {
                    best = dist;
                    best_k = k;
                }
            }
        }
        (best * 1e3, best_k as f64)
    }
}

// ------------------------------------------------------------------------------------------ the filter
#[derive(Debug)]
pub enum Abort {
    Deadline,
    Budget,
    Error(String),
    /// enforce, first tick: the request is out of reach and no output was accepted yet (nothing to send; the
    /// daemon's own IK would fail on it too). Not a failure: the next checkable request seeds.
    Unreachable,
}

type R<T> = Result<T, Abort>;

#[derive(Clone, Copy, Debug)]
pub struct Ev {
    pub t: M4,
    pub q: Q6,
    pub head: f64,
    pub head_w: V3,
    pub head_n: V3,
    pub rod: f64,
    pub pred_head: f64,
    pub pred_rod: f64,
    pub slack: f64,
    pub rod_c0: Option<Q6>,
    /// causal mode: the predicted pose with the lowest head slack, and the rod-model pose (with its approach
    /// speeds) with the lowest rod slack, for the slide on the binding constraint
    pub worst_pred: Option<(f64, M4)>,
    pub worst_rod: Option<(f64, M4, Q6)>,
}

#[derive(Clone, Copy)]
enum SK {
    Target,
    Predicted,
    Rod(Q6),
    Gate(f64),
}

#[derive(Clone, Copy)]
pub struct Caps {
    pub mm: f64,
    pub deg: f64,
    pub w: (f64, f64),
    pub prev_world: M4,
    pub by: f64,
}

#[derive(Clone, Debug)]
pub struct TickV2 {
    pub pose: M4,
    pub body_yaw: f64,
    pub body_pose: M4,
    pub request_body_pose: M4,
    pub cls: &'static str,
    pub modified: bool,
    pub target_head: f64,
    pub target_rod: f64,
    pub pred_head: f64,
    pub pred_rod: f64,
    pub slack: f64,
    pub request_head: f64,
    pub request_rod: f64,
    pub unreachable: bool,
    pub clamped: bool,
    pub cost_s: f64,
    pub shape_s: f64,
    pub shape_queries: u64,
    pub queries: u64,
    pub flags: u32,
    pub error: Option<String>,
}

pub struct PredMove {
    pub head: Vec<f64>,
    pub azimuth: Vec<f64>,
    pub head_slack: Vec<f64>,
    pub rod_c: Vec<Q6>,
    pub rod_v: Vec<Q6>,
    pub rod_slack: Vec<f64>,
    pub rod_gate: Vec<f64>,
    pub poses: Vec<Option<M4>>,
    pub rod_poses: Vec<Option<M4>>,
}

/// State of the causal mode between ticks.
#[derive(Clone, Default)]
pub struct CausalState {
    pub tick: i64,
    prev: Option<Ev>,
    prev_by: f64,
    last_out: Option<(M4, f64)>,
    hist: Vec<Q6>,
    last: Option<(M4, f64, [f64; 7])>,
    last_tr: Option<M4>,
    last_h: Option<M4>,
    last_by: f64,
    steps: Vec<(f64, f64)>,
    wsteps: Vec<(f64, f64)>,
    req: Vec<Q6>,
    tgt: Vec<(i64, Q6)>,
    pred: Vec<(i64, Q6)>,
    /// allowlist status (retract tag) of the last tick
    last_allowed: bool,
}

pub struct FilterV2 {
    pub core: Core,
    kin: Kin,
    pub lip: RodLip,
    pub track: Tracking,
    pub track_rods: Tracking,
    pub cfg: V2Config,
    pub head_r_mm: f64,
    rod_w: usize,
    blend_az: Vec<f64>,
    blend: Vec<f64>,
    spread: f64,
    max_bias: f64,
    rod_hist: Vec<Q6>,
    pub fk_failures: u64,
    pub fk_calls: u64,
    /// head distance requests answered by the narrow phase (contact, regional), memo hits excluded
    pub exact_requests: u64,
    /// early-exit order of the gate (causal mode): the rods before the predicted head poses
    rods_first: bool,
    /// the last seed (first tick) found no candidate within reach and limits and fell back to the request
    seed_unchecked: bool,
    /// stage-1 bounds computed / settled (no narrow phase) since creation
    pub stage1_calls: u64,
    pub stage1_accepts: u64,
    /// rod stage 1: rod values bounded / settled by the bound alone (exact search skipped) since creation
    pub rod_s1_calls: u64,
    pub rod_s1_settled: u64,
    /// the regional bias and its per-piece bounds (cascade)
    bm: BiasMap,
    fik: FastIk,
    early_floor: Option<f64>,
    spheres: Vec<(V3, f64)>,
    far_mm: f64,
    jac: Option<(Q6, [[f64; 6]; 6])>,
    memo: Vec<(M4, crate::Contact)>,
    // budget
    armed: bool,
    t0: Instant,
    limit: Option<u64>,
    budget_hit: bool,
    fast: bool,
    pub cs: CausalState,
    pub latched: bool,
    pub failures: u64,
    consecutive: u32,
    pub last: Option<TickV2>,
    /// full mode: the shaped request (scaled axes: mm, deg) and the flagged ticks (head, rods) of each round
    pub shaped: Vec<Q6>,
    pub shape_log: Vec<(Vec<usize>, Vec<usize>)>,
}

/// The regional bias of a head witness (piecewise linear in its azimuth), with per-piece upper bounds for the
/// cascade's stage 1.
pub struct BiasMap {
    blend_az: Vec<f64>,
    blend: Vec<f64>,
    max_bias: f64,
    /// per shell piece: (azimuth interval [deg] of its points in the body frame, distance [mm] from the body
    /// z axis), None when it surrounds the axis
    piece_az: Vec<Option<(f64, f64, f64)>>,
    /// per piece, the bound for |d| up to each of DABS_STEPS (precomputed; larger |d|: max_bias)
    table: Vec<[f64; DABS_STEPS.len()]>,
}

/// |d| steps [mm] of the per-piece bias bound table (a bound is taken at the next step up: conservative)
const DABS_STEPS: [f64; 12] = [0.25, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 6.0, 8.0, 12.0, 16.0, 24.0];

impl BiasMap {
    fn new(blend_az: Vec<f64>, blend: Vec<f64>, max_bias: f64, piece_az: Vec<Option<(f64, f64, f64)>>) -> Self {
        let mut b = BiasMap { blend_az, blend, max_bias, piece_az, table: vec![] };
        b.table = (0..b.piece_az.len()).map(|i| DABS_STEPS.map(|d| b.piece_bias_exact(i, d))).collect();
        b
    }

    pub fn bias(&self, w: &V3) -> f64 {
        interp(pymod360(w[1].atan2(w[0]).to_degrees()), &self.blend_az, &self.blend)
    }

    /// Largest bias over the azimuth interval [lo, hi] [deg] (piecewise linear: the maximum is at an end or
    /// at a breakpoint).
    fn bias_max_over(&self, lo: f64, hi: f64) -> f64 {
        if hi - lo >= 360.0 {
            return self.max_bias;
        }
        let at = |a: f64| interp(pymod360(a), &self.blend_az, &self.blend);
        let mut m = at(lo).max(at(hi));
        let base = pymod360(lo);
        for &x in &self.blend_az {
            for k in [-360.0, 0.0, 360.0] {
                let d = x + k - base;
                if d > 0.0 && d < hi - lo {
                    m = m.max(at(x + k));
                }
            }
        }
        m
    }

    /// Upper bound of the bias of the head witness against piece `i` when the signed distance is at most
    /// `dabs_mm` in size (None: unknown): the witness is within |d| of the piece, so its azimuth is within
    /// asin(|d| / r) of the piece's interval (r its distance from the z axis).
    pub fn piece_bias_max(&self, i: usize, dabs_mm: Option<f64>) -> f64 {
        match (self.table.get(i), dabs_mm) {
            (Some(t), Some(dabs)) => match DABS_STEPS.iter().position(|s| dabs <= *s) {
                Some(k) => t[k],
                None => self.max_bias,
            },
            _ => self.max_bias,
        }
    }

    fn piece_bias_exact(&self, i: usize, dabs: f64) -> f64 {
        match self.piece_az.get(i).copied().flatten() {
            Some((lo, hi, r)) if dabs < r => {
                let d = (dabs / r).asin().to_degrees() + 1e-6;
                self.bias_max_over(lo - d, hi + d)
            }
            _ => self.max_bias,
        }
    }
}

/// Ticks past the horizon `h` where the head channel is also predicted (Python tail_ticks).
pub fn tail_ticks(cfg: &V2Config, h: usize) -> Vec<usize> {
    if !(cfg.tail_step_s > 0.0) {
        return vec![];
    }
    let step = ((cfg.tail_step_s * cfg.rate_hz).round_ties_even() as usize).max(1);
    let end = (cfg.tail_s * cfg.rate_hz).round_ties_even() as usize;
    (h + step..=end).step_by(step).collect()
}

/// (azimuth interval [deg], distance [mm] from the z axis) of a convex piece given by its vertices in the
/// body frame [m], None when its xy projection contains (or nearly touches) the z axis.
fn piece_azimuths(v: &[[f64; 3]]) -> Option<(f64, f64, f64)> {
    if v.is_empty() {
        return None;
    }
    let mut ang: Vec<f64> = v.iter().map(|p| p[1].atan2(p[0]).to_degrees()).collect();
    ang.sort_by(f64::total_cmp);
    // the largest angular gap between consecutive points; the axis is outside the hull iff it exceeds 180
    let (mut gap, mut end) = (ang[0] + 360.0 - ang[ang.len() - 1], 0usize);
    for k in 1..ang.len() {
        if ang[k] - ang[k - 1] > gap {
            (gap, end) = (ang[k] - ang[k - 1], k);
        }
    }
    if gap <= 180.0 + 1e-9 {
        return None;
    }
    // the interval starts after the gap
    let lo = ang[end];
    let hi = if end == 0 { ang[ang.len() - 1] } else { ang[end - 1] + 360.0 };
    // distance from the axis to the convex hull of the xy projections: the closest of the segments between
    // vertex pairs (hull edges among them; any other segment lies inside the hull)
    let seg = |a: &[f64; 3], b: &[f64; 3]| {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        let l2 = dx * dx + dy * dy;
        let t = if l2 > 0.0 { (-(a[0] * dx + a[1] * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
        (a[0] + t * dx).hypot(a[1] + t * dy)
    };
    let mut r = f64::INFINITY;
    for i in 0..v.len() {
        for j in i..v.len() {
            r = r.min(seg(&v[i], &v[j]));
        }
    }
    if r * 1e3 < 1.0 {
        return None;
    }
    Some((lo, hi, r * 1e3))
}

impl FilterV2 {
    pub fn new(core: Core, kin: KinParams, lip: RodLip, head: TrackModel, rods: TrackModel, cfg: V2Config, head_r_mm: f64) -> Self {
        let dt = 1.0 / cfg.rate_hz;
        let h = ((cfg.horizon_s * cfg.rate_hz).round_ties_even() as usize).max(1);
        let rod_w = ((cfg.rod_window_s * cfg.rate_hz).round_ties_even() as usize).max(1);
        let mut az: Vec<(f64, f64)> = cfg.head_bias_mm.clone();
        az.sort_by(|a, b| a.0.total_cmp(&b.0));
        let (mut xs, mut ys) = (vec![], vec![]);
        for (c, v) in &az {
            xs.push(c - 22.5 + BLEND_DEG);
            xs.push(c + 22.5 - BLEND_DEG);
            ys.push(*v);
            ys.push(*v);
        }
        let mut blend_az = vec![xs[xs.len() - 1] - 360.0];
        blend_az.extend(&xs);
        blend_az.push(xs[0] + 360.0);
        let mut blend = vec![ys[ys.len() - 1]];
        blend.extend(&ys);
        blend.push(ys[0]);
        let bmax = az.iter().map(|a| a.1).fold(f64::NEG_INFINITY, f64::max);
        let bmin = az.iter().map(|a| a.1).fold(f64::INFINITY, f64::min);
        let fik = FastIk::new(&kin);
        let spheres = lip.spheres();
        let need_max = (0..6).map(|i| cfg.rod_static_mm[i] + cfg.rod_cap_mm[i] + cfg.rod_margin_mm[i]).fold(0.0, f64::max);
        let far_mm = need_max.max(ROD_SPEED_BAND_MM) + 3.0;
        let piece_az = core.pieces_body().iter().map(|v| piece_azimuths(v)).collect();
        let mut f = FilterV2 {
            core,
            fik,
            early_floor: None,
            spheres,
            far_mm,
            jac: None,
            memo: vec![],
            kin: Kin::new(kin),
            lip,
            track: Tracking::new(head, dt, 0.6, h, tail_ticks(&cfg, h)),
            track_rods: Tracking::new(rods, dt, 0.6, h, vec![]),
            cfg,
            head_r_mm,
            rod_w,
            blend_az,
            blend,
            spread: bmax - bmin + 0.1,
            max_bias: bmax,
            rod_hist: vec![],
            fk_failures: 0,
            fk_calls: 0,
            exact_requests: 0,
            rods_first: true,
            seed_unchecked: false,
            stage1_calls: 0,
            stage1_accepts: 0,
            rod_s1_calls: 0,
            rod_s1_settled: 0,
            bm: BiasMap { blend_az: vec![], blend: vec![], max_bias: 0.0, piece_az: vec![], table: vec![] },
            armed: false,
            t0: Instant::now(),
            limit: None,
            budget_hit: false,
            fast: false,
            cs: CausalState::default(),
            latched: false,
            failures: 0,
            consecutive: 0,
            last: None,
            shaped: vec![],
            shape_log: vec![],
        };
        f.bm = BiasMap::new(f.blend_az.clone(), f.blend.clone(), f.max_bias, piece_az);
        f
    }

    fn dt(&self) -> f64 {
        1.0 / self.cfg.rate_hz
    }

    /// Narrow-phase (GJK/EPA) calls: the unit of the per-tick budget.
    /// Rod stage-1 counters: (rod values bounded, rod values settled by the bound alone).
    pub fn rod_stats(&self) -> (u64, u64) {
        (self.rod_s1_calls, self.rod_s1_settled)
    }

    pub fn queries(&self) -> u64 {
        self.core.calls
    }

    fn check(&self) -> R<()> {
        if !self.armed {
            return Ok(());
        }
        if let Some(d) = self.cfg.deadline_s {
            if self.t0.elapsed().as_secs_f64() > d {
                return Err(Abort::Deadline);
            }
        }
        if let Some(l) = self.limit {
            if self.queries() >= l {
                return Err(Abort::Budget);
            }
        }
        Ok(())
    }

    // ---------------------------------------------------------------- geometry
    pub fn contact(&mut self, t: &M4) -> R<crate::Contact> {
        if self.fast {
            if let Some((_, c)) = self.memo.iter().find(|(m, _)| m == t) {
                return Ok(*c);
            }
        }
        self.check()?;
        self.exact_requests += 1;
        let c = if self.fast && self.cfg.cascade {
            // best-first narrow phase on the stage-1 bounds
            match self.core.best_contact(t, |_, lb, _| lb, |c| c.signed_mm) {
                Some((_, c)) => c,
                None => crate::Contact { signed_mm: f64::NAN, witness_head: [f64::NAN; 3], normal: [f64::NAN; 3] },
            }
        } else {
            self.core.contact_body(t)
        };
        if self.fast {
            if self.memo.len() >= 4 {
                self.memo.remove(0);
            }
            self.memo.push((*t, c));
        }
        Ok(c)
    }

    /// Stage 1 of the cascade (causal mode only): `Some(lower bound [mm] of the distance)` when it reaches
    /// `need_mm`.
    fn head_bound(&mut self, t: &M4, need_mm: f64) -> R<Option<f64>> {
        if !(self.fast && self.cfg.cascade) {
            return Ok(None);
        }
        self.check()?;
        self.stage1_calls += 1;
        let lb = self.core.lower_bound_body(t, need_mm);
        if lb >= need_mm {
            self.stage1_accepts += 1;
            return Ok(Some(lb));
        }
        Ok(None)
    }

    fn piece_bias_max(&self, i: usize, dabs_mm: f64) -> f64 {
        self.bm.piece_bias_max(i, Some(dabs_mm))
    }

    /// Regional slack and its active contact, exact, best-first on the per-piece stage-1 bounds (causal mode
    /// with the cascade): the narrow phase runs only on pieces whose bound (distance bound minus head_target_mm
    /// minus the largest bias their witness can have) is below the best slack found. Same value as `regional`.
    fn regional_fast(&mut self, t: &M4) -> R<(f64, Option<crate::Contact>)> {
        self.check()?;
        self.exact_requests += 1;
        let tgt = self.cfg.head_target_mm;
        let bm = &self.bm;
        let r = self.core.best_contact(t, |i, lb, dabs| lb - tgt - bm.piece_bias_max(i, dabs), |c| c.signed_mm - tgt - bm.bias(&c.witness_head));
        Ok(match r {
            Some((s, c)) => (s, Some(c)),
            None => (f64::INFINITY, None),
        })
    }

    /// The tightest stage-1 bound of the regional slack of a body pose (every piece; conservativeness checks).
    pub fn regional_lower_bound(&self, t: &M4) -> f64 {
        let tgt = self.cfg.head_target_mm;
        let mut lb = f64::INFINITY;
        self.core.for_each_piece_bound(t, f64::INFINITY, |i, l, dabs| {
            lb = lb.min(l - tgt - self.piece_bias_max(i, dabs));
            true
        });
        lb
    }

    /// Stage 1 for the regional slack (causal mode only): `Some(lower bound)` of the regional slack when it
    /// reaches `need` [mm, slack units]. Per piece: its distance bound minus head_target_mm minus the largest
    /// bias its witness can have.
    fn regional_bound(&mut self, t: &M4, need: f64) -> R<Option<f64>> {
        if !(self.fast && self.cfg.cascade) {
            return Ok(None);
        }
        self.check()?;
        self.stage1_calls += 1;
        let tgt = self.cfg.head_target_mm;
        let far = need + tgt + self.max_bias; // a piece at least this far has a slack >= need
        let mut lb = far - tgt - self.max_bias;
        let mut ok = true;
        let this = &*self;
        this.core.for_each_piece_bound(t, far, |i, l, dabs| {
            let s = l - tgt - this.piece_bias_max(i, dabs);
            lb = lb.min(s);
            ok = s >= need;
            ok
        });
        if ok {
            self.stage1_accepts += 1;
            return Ok(Some(lb));
        }
        Ok(None)
    }

    /// The contact, or (causal mode) a lower bound of its distance with no witness when the bound reaches
    /// `need_mm`: the callers compare the distance with thresholds at or below `need_mm` only.
    fn contact_or_bound(&mut self, t: &M4, need_mm: f64) -> R<crate::Contact> {
        if let Some(lb) = self.head_bound(t, need_mm)? {
            return Ok(crate::Contact { signed_mm: lb, witness_head: [f64::NAN; 3], normal: [f64::NAN; 3] });
        }
        self.contact(t)
    }

    /// Head distance [mm] from which stage 1 settles a target query (slack cascade_band_mm).
    fn report_mm(&self) -> f64 {
        self.cfg.head_target_mm + self.cfg.cascade_band_mm.max(0.0)
    }

    pub fn bias(&self, w: &V3) -> f64 {
        let a = pymod360(w[1].atan2(w[0]).to_degrees());
        interp(a, &self.blend_az, &self.blend)
    }

    /// (min head clearance, regional slack, azimuth) of a body pose (Python FilterV2.regional).
    pub fn regional(&mut self, t: &M4) -> R<(f64, f64, f64)> {
        if self.fast && self.cfg.cascade {
            let (s, c) = self.regional_fast(t)?;
            let az = c.map_or(f64::NAN, |c| pymod360(c.witness_head[1].atan2(c.witness_head[0]).to_degrees()));
            return Ok((f64::NAN, s, az));
        }
        self.check()?;
        self.exact_requests += 1;
        let cs = self.core.contacts_body(t, self.spread);
        let mut best = (f64::INFINITY, f64::INFINITY, f64::NAN);
        for c in cs {
            let s = c.signed_mm - self.cfg.head_target_mm - self.bias(&c.witness_head);
            if s < best.1 {
                best = (pymin(best.0, c.signed_mm), s, pymod360(c.witness_head[1].atan2(c.witness_head[0]).to_degrees()));
            } else {
                best.0 = pymin(best.0, c.signed_mm);
            }
        }
        Ok(best)
    }

    pub fn ik6(&mut self, t: &M4) -> Option<Q6> {
        if self.fast {
            return self.fik.ik(t);
        }
        let j = self.kin.ik_fixed(t, 0.0);
        if j.iter().all(|x| x.is_finite()) {
            Some([j[1], j[2], j[3], j[4], j[5], j[6]])
        } else {
            None
        }
    }

    fn within6(&self, q: &Q6, tol: f64) -> bool {
        self.kin.within_limits(&[0.0, q[0], q[1], q[2], q[3], q[4], q[5]], tol)
    }

    /// Body pose of six Stewart joints (Newton from each seed, IK round trip), Python fk6.
    pub fn fk6(&mut self, q6: &Q6, seeds: &[Option<M4>]) -> R<Option<M4>> {
        if self.fast {
            for s in seeds.iter().flatten() {
                self.check()?;
                if let Some(f) = self.fk_fast(q6, s) {
                    return Ok(Some(f));
                }
            }
        }
        let j = [0.0, q6[0], q6[1], q6[2], q6[3], q6[4], q6[5]];
        for s in seeds.iter().flatten() {
            for iters in [6usize, 20] {
                self.check()?;
                self.fk_calls += 1;
                let f = self.kin.fk_n(&j, s, iters);
                if finite4(&f) {
                    if let Some(q) = self.ik6(&f) {
                        if (0..6).map(|i| (q[i] - q6[i]).abs()).fold(0.0, f64::max) < 5e-3 {
                            return Ok(Some(f));
                        }
                    }
                }
            }
        }
        self.fk_failures += 1;
        Ok(None)
    }

    /// Chord Newton on the analytic IK, Jacobian (finite differences in xyz/rpy) cached between calls of a
    /// tick; None when it does not converge (the caller falls back to the daemon's FK iteration).
    fn fk_fast(&mut self, q: &Q6, seed: &M4) -> Option<M4> {
        let mut x = xyzrpy(seed);
        // the IK at the current x when already computed (the Jacobian's base point is the first iterate, and the
        // second attempt starts where the first one's last check stopped): the same value, not recomputed
        let mut at_x: Option<Q6> = None;
        for attempt in 0..2 {
            let reuse = matches!(&self.jac, Some((xr, _)) if attempt == 0
                && (0..3).all(|i| (x[i] - xr[i]).abs() < 3e-3) && (3..6).all(|i| (x[i] - xr[i]).abs() < 0.05));
            if !reuse {
                let q0 = match at_x {
                    Some(q0) => q0,
                    None => self.fik.ik(&pose6(&x))?,
                };
                at_x = Some(q0);
                let h = 1e-7;
                let mut j = nalgebra::Matrix6::<f64>::zeros();
                for c in 0..6 {
                    let mut xe = x;
                    xe[c] += h;
                    let qe = self.fik.ik(&pose6(&xe))?;
                    for r in 0..6 {
                        j[(r, c)] = (qe[r] - q0[r]) / h;
                    }
                }
                let ji = j.try_inverse()?;
                self.jac = Some((x, std::array::from_fn(|r| std::array::from_fn(|c| ji[(r, c)]))));
            }
            let ji = self.jac.as_ref().unwrap().1;
            for _ in 0..8 {
                let qx = match at_x.take() {
                    Some(qx) => qx,
                    None => self.fik.ik(&pose6(&x))?,
                };
                let r: Q6 = std::array::from_fn(|i| qx[i] - q[i]);
                let e = r.iter().fold(0.0f64, |a, v| a.max(v.abs()));
                if e < 1e-10 {
                    return Some(pose6(&x));
                }
                for i in 0..6 {
                    x[i] -= (0..6).map(|c| ji[i][c] * r[c]).sum::<f64>();
                }
            }
            let qx = self.fik.ik(&pose6(&x))?;
            if (0..6).all(|i| (qx[i] - q[i]).abs() < 1e-8) {
                return Some(pose6(&x));
            }
            at_x = Some(qx);
        }
        None
    }

    pub fn rod_centres(&mut self, t: &M4, q6: Option<Q6>) -> Option<Q6> {
        let q = match q6 {
            Some(q) => q,
            None => self.ik6(t)?,
        };
        if self.fast {
            return Some(self.lip.per_rod_bounded(t, &q, Some((&self.spheres, self.far_mm))).0);
        }
        Some(self.lip.per_rod(t, &q).0)
    }

    /// (stage-1 bound, causal rod-test value, exact window distance) per rod [mm], for the conservativeness check.
    pub fn rod_stage1_check(&mut self, t: &M4, q6: Option<Q6>) -> Option<(Q6, Q6, Q6)> {
        let q = match q6 {
            Some(q) => q,
            None => self.fik.ik(t)?,
        };
        let lb = self.lip.prepare(t, &q, self.far_mm).lb;
        let causal = self.lip.per_rod_bounded(t, &q, Some((&self.spheres, self.far_mm))).0;
        Some((lb, causal, self.lip.per_rod(t, &q).0))
    }

    /// Rod stage 1 in use: causal mode with `rod_cascade`.
    fn rod_s1(&self) -> bool {
        self.fast && self.cfg.rod_cascade
    }

    fn rod_prepare(&mut self, t: &M4, q: &Q6) -> RodQ {
        self.rod_s1_calls += 6;
        self.lip.prepare(t, q, self.far_mm)
    }

    /// The rod test's value of rod `r` (as `rod_centres`).
    fn rod_resolve(&self, rq: &mut RodQ, r: usize) -> f64 {
        self.lip.resolve(rq, r, Some((&self.spheres, self.far_mm)))
    }

    /// Per-rod values of a prepared pose: the rod test's value where resolved, else the stage-1 lower bound.
    fn rod_values(&mut self, rq: &RodQ) -> Q6 {
        self.rod_s1_settled += rq.done.iter().filter(|d| !**d).count() as u64;
        std::array::from_fn(|r| if rq.done[r] { rq.cen[r] } else { rq.lb[r] })
    }

    /// Branch and bound on rod values: `comps` lists (pose, rod, offset) components whose value is the rod value
    /// minus the offset. Resolves, lowest bound first, every component whose bound is not above the lowest
    /// resolved value, so that every component that reaches the minimum is resolved and every other one is
    /// strictly above it (with its bound). Returns that minimum.
    fn rod_min(&self, rqs: &mut [RodQ], comps: &[(usize, usize, f64)]) -> f64 {
        let mut best = f64::INFINITY;
        for &(j, r, off) in comps {
            if rqs[j].done[r] {
                best = pymin(best, rqs[j].cen[r] - off);
            }
        }
        loop {
            let mut pick: Option<(f64, usize, usize, f64)> = None;
            for &(j, r, off) in comps {
                if rqs[j].done[r] {
                    continue;
                }
                let b = rqs[j].lb[r] - off;
                if !(b > best) && pick.is_none_or(|p| !(b >= p.0)) {
                    pick = Some((b, j, r, off));
                }
            }
            let Some((_, j, r, off)) = pick else { return best };
            let c = self.rod_resolve(&mut rqs[j], r);
            best = pymin(best, c - off);
        }
    }

    pub fn rod_requirement(&self, v: &Q6) -> Q6 {
        let c = &self.cfg;
        std::array::from_fn(|i| c.rod_static_mm[i] + (c.rod_tau_s[i] * (v[i] - c.rod_vcap_mm_s[i]).max(0.0)).min(c.rod_cap_mm[i]))
    }

    pub fn approach_speeds(&self, c: &[Q6]) -> Vec<Q6> {
        let rate = self.cfg.rate_hz;
        let n = c.len();
        let mut v = vec![[0.0; 6]; n];
        for i in 1..n {
            for r in 0..6 {
                let near = c[i][r] < ROD_SPEED_BAND_MM && c[i - 1][r] < ROD_SPEED_BAND_MM;
                v[i][r] = if near { -(c[i][r] - c[i - 1][r]) * rate } else { 0.0 };
            }
        }
        (0..n)
            .map(|i| {
                let lo = (i + 1).saturating_sub(self.rod_w);
                std::array::from_fn(|r| {
                    let mut m = f64::NEG_INFINITY;
                    for row in &v[lo..=i] {
                        let x = row[r];
                        if x.is_nan() || x > m {
                            m = x;
                        }
                    }
                    m.max(0.0)
                })
            })
            .collect()
    }

    pub fn rod_mm(&mut self, t: &M4, q6: &Q6) -> f64 {
        if !self.cfg.rods {
            return f64::INFINITY;
        }
        let (cen, az) = if self.rod_s1() {
            // stage 1, lowest bound first: a rod whose bound minus the largest lip radius is above the lowest
            // value found cannot set the minimum
            let mut rq = self.rod_prepare(t, q6);
            let (back, side, sec) = (self.cfg.lip_back_mm, self.cfg.lip_side_mm, self.cfg.lip_back_sector_deg);
            let rmax = pymax(back, side);
            let mut best = f64::INFINITY;
            loop {
                let mut pick: Option<usize> = None;
                for i in 0..6 {
                    if !rq.done[i] && !(rq.lb[i] - rmax > best) && pick.is_none_or(|p| !(rq.lb[i] >= rq.lb[p])) {
                        pick = Some(i);
                    }
                }
                let Some(i) = pick else { break };
                let cen = self.rod_resolve(&mut rq, i);
                let r = if rq.az[i] >= sec.0 && rq.az[i] <= sec.1 { back } else { side };
                best = pymin(best, cen - r);
            }
            self.rod_values(&rq);
            return best;
        } else if self.fast {
            self.lip.per_rod_bounded(t, q6, Some((&self.spheres, self.far_mm)))
        } else {
            self.lip.per_rod(t, q6)
        };
        let c = &self.cfg;
        npmin((0..6).map(|i| {
            let r = if az[i] >= c.lip_back_sector_deg.0 && az[i] <= c.lip_back_sector_deg.1 { c.lip_back_mm } else { c.lip_side_mm };
            cen[i] - r
        }))
    }

    // ---------------------------------------------------------------- slack functions and the projection
    fn slack_of(&mut self, kind: SK, x: &Q6, hist: Option<&[Q6]>) -> R<f64> {
        let t = unscale(x);
        match kind {
            SK::Target => {
                if self.ik6(&t).is_none() {
                    return Ok(f64::NAN);
                }
                let need = self.report_mm();
                Ok(self.contact_or_bound(&t, need)?.signed_mm - self.cfg.head_target_mm)
            }
            SK::Predicted => {
                if self.ik6(&t).is_none() {
                    return Ok(f64::NAN);
                }
                Ok(self.regional(&t)?.1)
            }
            SK::Rod(v) => {
                let req = self.rod_requirement(&v);
                if self.rod_s1() {
                    let Some(q) = self.ik6(&t) else { return Ok(f64::NAN) };
                    let mut rq = [self.rod_prepare(&t, &q)];
                    let comps: Vec<(usize, usize, f64)> = (0..6).map(|i| (0, i, req[i] + self.cfg.rod_margin_mm[i])).collect();
                    let m = self.rod_min(&mut rq, &comps);
                    self.rod_values(&rq[0]);
                    return Ok(m);
                }
                let Some(c) = self.rod_centres(&t, None) else { return Ok(f64::NAN) };
                Ok(npmin((0..6).map(|i| c[i] - (req[i] + self.cfg.rod_margin_mm[i]))))
            }
            SK::Gate(floor) => match self.evaluate(&t, hist, false)? {
                Some(e) => Ok(e.slack - pymax(floor, 0.0)),
                None => Ok(f64::NAN),
            },
        }
    }

    /// Weighted projection (Python FilterV2.correction).
    fn correction(&mut self, a: &Q6, kind: SK, hist: Option<&[Q6]>) -> R<Q6> {
        if self.fast && matches!(kind, SK::Target | SK::Predicted) {
            return self.correction_analytic(a, kind);
        }
        let cfg = self.cfg.clone();
        let mut s = self.slack_of(kind, a, hist)?;
        if !s.is_finite() || s >= 0.0 {
            return Ok([0.0; 6]);
        }
        let mut d = [0.0; 6];
        let eps = 0.05;
        for _ in 0..cfg.proj_iters {
            let x = add6(a, &d);
            let mut g = [0.0; 6];
            for i in 0..6 {
                let mut xe = x;
                xe[i] += eps;
                g[i] = (self.slack_of(kind, &xe, hist)? - s) / eps;
            }
            let gn = g.iter().map(|v| v * v).sum::<f64>().sqrt();
            if !g.iter().all(|v| v.is_finite()) || gn < 1e-6 {
                break;
            }
            let mut w = cfg.weights;
            for i in 0..6 {
                if sign(g[i]) == sign(x[i]) && x[i].abs() > 1e-3 {
                    w[i] *= cfg.exaggerate_weight;
                }
            }
            let step: Q6 = std::array::from_fn(|i| g[i] / w[i]);
            let gs: f64 = (0..6).map(|i| g[i] * step[i]).sum();
            let k = -s + cfg.overshoot_mm;
            for i in 0..6 {
                d[i] += k * step[i] / gs;
            }
            s = self.slack_of(kind, &add6(a, &d), hist)?;
            if !s.is_finite() {
                for v in d.iter_mut() {
                    *v *= 0.5;
                }
                s = self.slack_of(kind, &add6(a, &d), hist)?;
            }
            if s >= 0.0 {
                break;
            }
        }
        Ok(d)
    }

    /// The weighted projection for a pose in scaled axes (mm, deg): kind "target", "predicted" or "rod" (with
    /// the approach speeds `v`). Exposed for tests and diagnostics.
    pub fn correction_of(&mut self, x: &Q6, kind: &str, v: Q6) -> R<Q6> {
        let k = match kind {
            "target" => SK::Target,
            "predicted" => SK::Predicted,
            "rod" => SK::Rod(v),
            _ => return Err(Abort::Error(format!("unknown kind {kind}"))),
        };
        self.correction(x, k, None)
    }

    fn ticks_of(&self, s: f64) -> i64 {
        (s * self.cfg.rate_hz).round_ties_even() as i64
    }

    /// Python _taper.
    fn taper(&self, corr: &[Q6], lead: i64) -> Vec<Q6> {
        let n = corr.len() as i64;
        let (pf, pb) = (self.ticks_of(self.cfg.preview_s), self.ticks_of(self.cfg.release_s));
        let mut env: Vec<Q6> = vec![[0.0; 6]; corr.len()];
        for (i, c6) in corr.iter().enumerate() {
            if c6.iter().all(|v| *v == 0.0) {
                continue;
            }
            let c = (i as i64 - lead).max(0);
            for j in (c - pf).max(0)..(n.min(c + pb + 1)) {
                let wgt = 1.0 - ((c - j).abs() as f64) / (((if j < c { pf } else { pb }) + 1) as f64);
                for a in 0..6 {
                    let v = wgt * c6[a];
                    if v.abs() > env[j as usize][a].abs() {
                        env[j as usize][a] = v;
                    }
                }
            }
        }
        env
    }

    // ---------------------------------------------------------------- candidate evaluation
    fn evaluate(&mut self, t: &M4, hist: Option<&[Q6]>, allowed: bool) -> R<Option<Ev>> {
        let Some(q) = self.ik6(t) else { return Ok(None) };
        if !self.within6(&q, self.cfg.limit_tol_rad) {
            return Ok(None);
        }
        let c = if allowed { self.contact(t)? } else { self.contact_or_bound(t, self.report_mm())? };
        let rod = self.rod_mm(t, &q);
        let (mut ph, mut pr, mut c0) = (f64::INFINITY, f64::INFINITY, None);
        let (mut worst_pred, mut worst_rod) = (None, None);
        // causal mode: stop at the first component below the gate's floor (the candidate is rejected anyway);
        // the target, then the rods (no GJK), then the predicted head poses
        let early = if self.fast { self.early_floor } else { None };
        let st = c.signed_mm - self.cfg.head_target_mm;
        let partial = |ph: f64, pr: f64, worst_pred, worst_rod, c0| {
            let slack = pymin(pymin(st, ph), pr);
            Some(Ev { t: *t, q, head: c.signed_mm, head_w: c.witness_head, head_n: c.normal, rod, pred_head: ph, pred_rod: pr, slack, rod_c0: c0, worst_pred, worst_rod })
        };
        if early.is_some_and(|f| st < f) {
            return Ok(partial(ph, pr, None, None, None));
        }
        // early mode: the rods first when they were the last component to reject a candidate, else after the
        // head poses; computed once either way
        let mut rods_done = None;
        if early.is_some() && self.rods_first && self.cfg.predict && !allowed && self.cfg.rods {
            if let Some(hist) = hist {
                let r = self.rod_predicted(hist, &q, t)?;
                if early.is_some_and(|f| r.0 < f) {
                    return Ok(partial(ph, r.0, None, r.2, Some(r.1)));
                }
                rods_done = Some(r);
            }
        }
        if self.cfg.predict && !allowed {
            if let Some(hist) = hist {
                let mut p: Option<M4> = None;
                let mut rf = (c.signed_mm, *t);
                for qp in self.track.predict(hist, &q) {
                    p = self.fk6(&qp, &[p, Some(*t)])?;
                    match p {
                        Some(pp) => {
                            let s = if self.fast { self.bound_or_regional(&mut rf, &pp)? } else { self.regional(&pp)?.1 };
                            if s < ph {
                                worst_pred = Some((s, pp));
                            }
                            ph = pymin(ph, s);
                        }
                        // a prediction that cannot be solved is unknown, not clear: the candidate is rejected
                        None => ph = f64::NEG_INFINITY,
                    }
                    if early.is_some_and(|f| ph < f) {
                        self.rods_first = false;
                        return Ok(partial(ph, pr, worst_pred, None, None));
                    }
                }
                if self.cfg.rods {
                    let (s, cc, w) = match rods_done {
                        Some(r) => r,
                        None => self.rod_predicted(hist, &q, t)?,
                    };
                    if early.is_some_and(|f| s < f) {
                        self.rods_first = true;
                    }
                    pr = s;
                    c0 = Some(cc);
                    worst_rod = w;
                }
            }
        }
        let slack = pymin(pymin(c.signed_mm - self.cfg.head_target_mm, ph), pr);
        Ok(Some(Ev { t: *t, q, head: c.signed_mm, head_w: c.witness_head, head_n: c.normal, rod, pred_head: ph, pred_rod: pr, slack, rod_c0: c0, worst_pred, worst_rod }))
    }

    /// Regional slack and the contact of the piece that sets it (Python regional, plus the active contact).
    fn regional_active(&mut self, t: &M4) -> R<(f64, Option<crate::Contact>)> {
        if self.fast && self.cfg.cascade {
            return self.regional_fast(t);
        }
        self.check()?;
        self.exact_requests += 1;
        let cs = self.core.contacts_body(t, self.spread);
        let mut best = (f64::INFINITY, None);
        for c in cs {
            let s = c.signed_mm - self.cfg.head_target_mm - self.bias(&c.witness_head);
            if s < best.0 {
                best = (s, Some(c));
            }
        }
        Ok(best)
    }

    /// Slack and its analytic gradient in scaled axes (mm, deg; extrinsic xyz Euler angles) for the head
    /// kinds: translating along the contact normal, rotating about the pose origin (causal mode).
    fn slack_grad(&mut self, kind: SK, x: &Q6) -> R<(f64, Option<Q6>)> {
        let t = unscale(x);
        if self.ik6(&t).is_none() {
            return Ok((f64::NAN, None));
        }
        let (s, c) = match kind {
            SK::Target => {
                let c = self.contact(&t)?;
                (c.signed_mm - self.cfg.head_target_mm, Some(c))
            }
            _ => self.regional_active(&t)?,
        };
        let Some(c) = c else { return Ok((s, None)) };
        let r = scale(&sub(&c.witness_head, &pos(&t)), 1e3);
        let m = cross(&r, &c.normal);
        let (sy, cy) = x[5].to_radians().sin_cos();
        let (sp, cp) = x[4].to_radians().sin_cos();
        // angular velocity per unit rate of roll, pitch, yaw (R = Rz(yaw) Ry(pitch) Rx(roll))
        let ax_roll = [cy * cp, sy * cp, -sp];
        let ax_pitch = [-sy, cy, 0.0];
        let ax_yaw = [0.0, 0.0, 1.0];
        let k = PI / 180.0;
        Ok((s, Some([c.normal[0], c.normal[1], c.normal[2], dot(&m, &ax_roll) * k, dot(&m, &ax_pitch) * k, dot(&m, &ax_yaw) * k])))
    }

    /// The weighted projection with the analytic gradient (causal mode, head kinds): one query per iteration,
    /// optionally warm-started from `d0` (the previous tick's correction of the request).
    fn correction_analytic(&mut self, a: &Q6, kind: SK) -> R<Q6> {
        self.correction_from(a, kind, [0.0; 6])
    }

    fn correction_from(&mut self, a: &Q6, kind: SK, d0: Q6) -> R<Q6> {
        let cfg = self.cfg.clone();
        let mut d = d0;
        for _ in 0..cfg.proj_iters {
            let x = add6(a, &d);
            let (s, g) = self.slack_grad(kind, &x)?;
            if !s.is_finite() || s >= 0.0 {
                break;
            }
            let Some(g) = g else { break };
            let gn = g.iter().map(|v| v * v).sum::<f64>().sqrt();
            if !g.iter().all(|v| v.is_finite()) || gn < 1e-6 {
                break;
            }
            let mut w = cfg.weights;
            for i in 0..6 {
                if sign(g[i]) == sign(x[i]) && x[i].abs() > 1e-3 {
                    w[i] *= cfg.exaggerate_weight;
                }
            }
            let step: Q6 = std::array::from_fn(|i| g[i] / w[i]);
            let gs: f64 = (0..6).map(|i| g[i] * step[i]).sum();
            for i in 0..6 {
                d[i] += (-s + cfg.overshoot_mm) * step[i] / gs;
            }
        }
        Ok(d)
    }

    /// Regional slack of a predicted pose p, or an exact lower bound when the clearance of a reference pose
    /// already guarantees it is >= 0 (every head point moves at most dl + r * da). `rf` = (clearance [mm], pose)
    /// of the last pose queried exactly; it is moved to p when p is queried, so a sequence of nearby predicted
    /// poses chains the bound.
    fn bound_or_regional(&mut self, rf: &mut (f64, M4), p: &M4) -> R<f64> {
        let (dl, da) = pose_delta(&rf.1, p);
        let lb = rf.0 - (dl * 1e3 + self.head_r_mm * da) - self.cfg.head_target_mm - self.max_bias;
        if lb.is_finite() && lb >= 0.0 {
            return Ok(lb);
        }
        if self.fast && self.cfg.cascade {
            // stage 1, a lower bound of the regional slack without narrow phase; else stage 2, the exact
            // regional slack (best-first narrow phase). Either way every piece's distance is at least
            // slack + head_target_mm + the smallest bias: the reference of the displacement bound moves to p.
            let bmin = self.max_bias - self.spread + 0.1;
            let s = match self.regional_bound(p, self.cfg.cascade_band_mm.max(0.0))? {
                Some(s) => s,
                None => self.regional_fast(p)?.0,
            };
            if s.is_finite() {
                *rf = (s + self.cfg.head_target_mm + bmin, *p);
            }
            return Ok(s);
        }
        // the minimum alone (one or two GJK calls) before the regional query (every piece within the spread)
        let c = self.contact(p)?.signed_mm;
        if c.is_finite() {
            *rf = (c, *p);
            let lb = c - self.cfg.head_target_mm - self.max_bias;
            if lb >= 0.0 {
                return Ok(lb);
            }
        }
        Ok(self.regional(p)?.1)
    }

    /// (min over the horizon and the rods of c - requirement(v) - margin, per-rod c now), Python _rod_predicted.
    #[allow(clippy::type_complexity)]
    fn rod_predicted(&mut self, hist: &[Q6], q: &Q6, t: &M4) -> R<(f64, Q6, Option<(f64, M4, Q6)>)> {
        let seq = self.track_rods.predict_seq(hist, q);
        let h = self.track_rods.h;
        let mut cs: Vec<Q6> = vec![];
        let mut ps: Vec<Option<M4>> = vec![];
        let mut p: Option<M4> = None;
        let mut missing = false;
        let s1 = self.rod_s1();
        let mut rqs: Vec<Option<RodQ>> = vec![];
        for qp in &seq[..=h] {
            p = self.fk6(qp, &[p, Some(*t)])?;
            ps.push(p);
            if s1 {
                rqs.push(p.map(|pp| self.rod_prepare(&pp, qp)));
                missing |= p.is_none();
                continue;
            }
            let c = match p {
                Some(pp) => self.rod_centres(&pp, Some(*qp)),
                None => None,
            };
            missing |= c.is_none();
            cs.push(c.unwrap_or([f64::INFINITY; 6]));
        }
        let past: Vec<Q6> = self.rod_hist[self.rod_hist.len().saturating_sub(self.rod_w)..].to_vec();
        let m = self.cfg.rod_margin_mm;
        let mut steady: Option<(M4, RodQ)> = None;
        let mut pss_s1 = None;
        let v = if s1 {
            // rod stage 1. Resolved: every rod of the current tick's pose (kept in the rod history), every rod
            // that may be within the speed band (approach speeds), then, lowest bound first, every rod that may
            // reach the minimum slack. The others are strictly above it and outside the speed band: their bound
            // stands in for their value, the slack, the worst pose and the speeds are unchanged.
            let pss = self.fk6(&seq[h + 1], &[p, Some(*t)])?;
            pss_s1 = Some(pss);
            for (j, rq) in rqs.iter_mut().enumerate() {
                if let Some(rq) = rq.as_mut() {
                    for r in 0..6 {
                        if j == 0 || !(rq.lb[r] >= ROD_SPEED_BAND_MM) {
                            self.lip.resolve(rq, r, Some((&self.spheres, self.far_mm)));
                        }
                    }
                }
            }
            let fill: Vec<Q6> = rqs.iter().map(|rq| rq.map_or([f64::INFINITY; 6], |rq| std::array::from_fn(|r| if rq.done[r] { rq.cen[r] } else { rq.lb[r] }))).collect();
            let v = self.speeds_after(&past, &fill);
            let mut all: Vec<RodQ> = vec![];
            let mut comps: Vec<(usize, usize, f64)> = vec![];
            for (j, rq) in rqs.iter().enumerate() {
                if let Some(rq) = rq {
                    let req = self.rod_requirement(&v[j]);
                    let k = all.len();
                    all.push(*rq);
                    comps.extend((0..6).map(|i| (k, i, req[i] + m[i])));
                }
            }
            if let Some(pp) = pss {
                let k = all.len();
                all.push(self.rod_prepare(&pp, &seq[h + 1]));
                comps.extend((0..6).map(|i| (k, i, self.cfg.rod_static_mm[i] + m[i])));
            }
            self.rod_min(&mut all, &comps);
            let mut it = all.into_iter();
            for rq in rqs.iter_mut().flatten() {
                *rq = it.next().unwrap();
            }
            if let Some(pp) = pss {
                steady = Some((pp, it.next().unwrap()));
            }
            for rq in &rqs {
                cs.push(match rq {
                    Some(rq) => self.rod_values(rq),
                    None => [f64::INFINITY; 6],
                });
            }
            v
        } else {
            self.speeds_after(&past, &cs)
        };
        let mut slack = npmin(cs.iter().zip(&v).flat_map(|(c, vv)| {
            let req = self.rod_requirement(vv);
            (0..6).map(move |i| c[i] - req[i] - m[i]).collect::<Vec<_>>()
        }));
        let mut worst = None;
        if self.fast {
            for (j, (c, vv)) in cs.iter().zip(&v).enumerate() {
                let req = self.rod_requirement(vv);
                let g = npmin((0..6).map(|i| c[i] - req[i] - m[i]));
                if let Some(pp) = ps[j] {
                    if worst.as_ref().is_none_or(|w: &(f64, M4, Q6)| g < w.0) {
                        worst = Some((g, pp, *vv));
                    }
                }
            }
        }
        let pss = match pss_s1 {
            Some(pss) => pss,
            None => self.fk6(&seq[h + 1], &[p, Some(*t)])?,
        };
        let mut steady_ok = false;
        if let Some(pp) = pss {
            let css = match steady {
                Some((_, rq)) => Some(self.rod_values(&rq)),
                None => self.rod_centres(&pp, Some(seq[h + 1])),
            };
            if let Some(css) = css {
                steady_ok = true;
                let g = npmin((0..6).map(|i| css[i] - self.cfg.rod_static_mm[i] - m[i]));
                if self.fast && worst.as_ref().is_none_or(|w: &(f64, M4, Q6)| g < w.0) {
                    worst = Some((g, pp, [0.0; 6]));
                }
                slack = pymin(slack, g);
            }
        }
        if missing || !steady_ok {
            slack = f64::NEG_INFINITY; // an unsolved prediction is unknown, not clear: reject
        }
        Ok((slack, cs[0], worst))
    }

    /// Approach speeds of the rows `cs` following `past` (non-finite distances filled as in Python).
    fn speeds_after(&self, past: &[Q6], cs: &[Q6]) -> Vec<Q6> {
        let mut s: Vec<Q6> = past.iter().chain(cs.iter()).copied().collect();
        let mut fill = 1e3f64;
        for row in &s {
            for x in row {
                if x.is_finite() && *x > fill {
                    fill = *x;
                }
            }
        }
        for row in s.iter_mut() {
            for x in row.iter_mut() {
                if !x.is_finite() {
                    *x = fill;
                }
            }
        }
        self.approach_speeds(&s)[past.len()..].to_vec()
    }

    fn within_caps(&self, ta: &M4, t: &M4, caps: &Caps) -> bool {
        let (dl, da) = pose_delta(ta, t);
        if dl * 1e3 > caps.mm * (1.0 + 1e-9) || da.to_degrees() > caps.deg * (1.0 + 1e-9) {
            return false;
        }
        let (wl, wa) = pose_delta(&caps.prev_world, &body_to_world(t, caps.by));
        wl <= caps.w.0 * (1.0 + 1e-9) && wa <= caps.w.1 * (1.0 + 1e-9)
    }

    fn rate_limit(&self, ta: &M4, tb: &M4, caps: &Caps) -> (M4, bool) {
        if self.within_caps(ta, tb, caps) {
            return (*tb, false);
        }
        let (mut lo, mut hi) = (0.0, 1.0);
        for _ in 0..12 {
            let mid = 0.5 * (lo + hi);
            if self.within_caps(ta, &interpolate(ta, tb, mid), caps) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        (interpolate(ta, tb, lo), true)
    }

    fn segment_ok(&mut self, prev: &Ev, cand: &Ev, floor: f64) -> R<bool> {
        let cfg = &self.cfg;
        let (dl, da) = pose_delta(&prev.t, &cand.t);
        let dd = dl * 1e3 + self.head_r_mm * da;
        let sa = prev.head - cfg.head_target_mm;
        let sb = cand.head - cfg.head_target_mm;
        if 0.5 * (sa + sb - dd) >= floor || dd < 1e-9 {
            return Ok(true);
        }
        let m = cfg.seg_max_samples.min(2usize.max((dd / cfg.seg_step_mm).ceil() as usize));
        let tol = if floor < 0.0 { cfg.floor_tol_mm } else { 0.0 };
        let target = cfg.head_target_mm;
        for i in 1..m {
            let ti = interpolate(&prev.t, &cand.t, i as f64 / m as f64);
            let s = self.contact_or_bound(&ti, target + floor - tol)?.signed_mm - target;
            if s < floor - tol {
                return Ok(false);
            }
        }
        Ok(true)
    }

    fn gate_ok(&mut self, t: &M4, hist: &[Q6], prev: &Ev, floor: f64) -> R<Option<Ev>> {
        self.early_floor = Some(floor);
        let e = self.evaluate(t, Some(hist), false);
        self.early_floor = None;
        let Some(e) = e? else { return Ok(None) };
        // slack -inf: an unsolved prediction (unknown), rejected whatever the floor
        if e.slack < floor || e.slack == f64::NEG_INFINITY || !self.segment_ok(prev, &e, floor)? {
            return Ok(None);
        }
        Ok(Some(e))
    }

    /// The per-tick gate (Python _tick). In the causal mode the projection gets part of the remaining
    /// budget, the bisection the rest; out of budget, the best accepted candidate or the last output is kept.
    fn tick(&mut self, prev: &Ev, td: &M4, hist: &[Q6], allowed: bool, caps: &Caps, tr: &M4) -> R<(Ev, &'static str)> {
        let (tc, limited) = self.rate_limit(&prev.t, td, caps);
        if allowed {
            return match self.g6(prev, &tc, tr) {
                Ok(e) => Ok((e, "allowed")),
                Err(Abort::Budget) => {
                    self.budget_hit = true;
                    Ok((*prev, "held"))
                }
                Err(e) => Err(e),
            };
        }
        let floor = if prev.slack >= 0.0 { 0.0 } else { prev.slack };
        if self.fast {
            // one full evaluation: the gate's decision, and the binding constraint for the slide when it fails
            let ev = match self.evaluate(&tc, Some(hist), false) {
                Ok(e) => e,
                Err(Abort::Budget) => {
                    self.budget_hit = true;
                    return Ok((*prev, "held"));
                }
                Err(e) => return Err(e),
            };
            if let Some(e) = ev {
                match self.segment_ok(prev, &e, floor) {
                    Ok(true) if e.slack >= floor && e.slack > f64::NEG_INFINITY => return Ok((e, if !limited { "ordinary" } else { "shaped" })),
                    Ok(_) => {}
                    Err(Abort::Budget) => {
                        self.budget_hit = true;
                        return Ok((*prev, "held"));
                    }
                    Err(e) => return Err(e),
                }
            }
            return self.tick_fast_slide(prev, &tc, ev, hist, caps, floor);
        }
        match self.gate_ok(&tc, hist, prev, floor) {
            Ok(Some(e)) => return Ok((e, if !limited { "ordinary" } else { "shaped" })),
            Ok(None) => {}
            Err(Abort::Budget) => {
                self.budget_hit = true;
                return Ok((*prev, "held"));
            }
            Err(e) => return Err(e),
        }
        // slide: project onto the gate's own constraint
        let outer = self.limit;
        if let Some(l) = outer {
            let q = self.queries();
            self.limit = Some(q + (l.saturating_sub(q)) / 2);
        }
        let d = match self.correction(&scaled(&tc), SK::Gate(floor), Some(hist)) {
            Ok(d) => d,
            Err(Abort::Budget) => {
                self.budget_hit = true;
                [0.0; 6]
            }
            Err(e) => {
                self.limit = outer;
                return Err(e);
            }
        };
        self.limit = outer;
        let mut target = tc;
        if d.iter().any(|v| *v != 0.0) {
            let x = xyzrpy(&tc);
            let tp0 = pose6(&std::array::from_fn(|i| x[i] + d[i] / SCALE[i]));
            let (tp, _) = self.rate_limit(&prev.t, &tp0, caps);
            match self.gate_ok(&tp, hist, prev, floor) {
                Ok(Some(e)) => return Ok((e, "projected")),
                Ok(None) => {}
                Err(Abort::Budget) => {
                    self.budget_hit = true;
                    return Ok((*prev, "held"));
                }
                Err(e) => return Err(e),
            }
            target = tp;
        }
        let (mut lo, mut hi) = (0.0, 1.0);
        let mut best = None;
        for _ in 0..self.cfg.bisect_iters {
            let mid = 0.5 * (lo + hi);
            match self.gate_ok(&interpolate(&prev.t, &target, mid), hist, prev, floor) {
                Ok(Some(e)) => {
                    lo = mid;
                    best = Some(e);
                }
                Ok(None) => hi = mid,
                Err(Abort::Budget) => {
                    self.budget_hit = true;
                    break;
                }
                Err(e) => return Err(e),
            }
        }
        if let Some(b) = best {
            return Ok((b, "bisected"));
        }
        let held = match self.evaluate(&prev.t, Some(hist), false) {
            Ok(Some(e)) => e,
            Ok(None) => *prev,
            Err(Abort::Budget) => {
                self.budget_hit = true;
                *prev
            }
            Err(e) => return Err(e),
        };
        Ok((held, "held"))
    }

    /// Causal mode: slide on the binding constraint only (the target, the worst predicted head pose or the worst
    /// predicted rod pose, whichever has the lowest slack), then bisection, then hold. The full mode's slide
    /// projects onto the whole gate by finite differences, about 50 gate evaluations: too slow for a tick.
    fn tick_fast_slide(&mut self, prev: &Ev, tc: &M4, ev: Option<Ev>, hist: &[Q6], caps: &Caps, floor: f64) -> R<(Ev, &'static str)> {
        macro_rules! budget {
            ($e:expr, $on:expr) => {
                match $e {
                    Ok(x) => x,
                    Err(Abort::Budget) => {
                        self.budget_hit = true;
                        $on
                    }
                    Err(e) => return Err(e),
                }
            };
        }
        let mut target = *tc;
        if let Some(e) = ev {
            let st = e.head - self.cfg.head_target_mm;
            let ph = e.worst_pred.map_or(f64::INFINITY, |w| w.0);
            let pr = e.worst_rod.map_or(f64::INFINITY, |w| w.0);
            let d = if st <= ph && st <= pr {
                budget!(self.correction(&scaled(tc), SK::Target, None), [0.0; 6])
            } else if ph <= pr {
                budget!(self.correction(&scaled(&e.worst_pred.unwrap().1), SK::Predicted, None), [0.0; 6])
            } else {
                let (_, p, v) = e.worst_rod.unwrap();
                budget!(self.correction(&scaled(&p), SK::Rod(v), None), [0.0; 6])
            };
            if d.iter().any(|v| *v != 0.0) {
                let x = xyzrpy(tc);
                let (tp, _) = self.rate_limit(&prev.t, &pose6(&std::array::from_fn(|i| x[i] + d[i] / SCALE[i])), caps);
                if let Some(e) = budget!(self.gate_ok(&tp, hist, prev, floor), return Ok((*prev, "held"))) {
                    return Ok((e, "projected"));
                }
                target = tp;
            }
        }
        let (mut lo, mut hi) = (0.0, 1.0);
        let mut best = None;
        for _ in 0..self.cfg.bisect_iters {
            let mid = 0.5 * (lo + hi);
            match budget!(self.gate_ok(&interpolate(&prev.t, &target, mid), hist, prev, floor), break) {
                Some(e) => {
                    lo = mid;
                    best = Some(e);
                }
                None => hi = mid,
            }
        }
        if let Some(b) = best {
            return Ok((b, "bisected"));
        }
        let held = budget!(self.evaluate(&prev.t, Some(hist), false), None).unwrap_or(*prev);
        Ok((held, "held"))
    }

    /// Retract poses: the gentle-approach rule (Python _g6).
    fn g6(&mut self, prev: &Ev, tc: &M4, tr: &M4) -> R<Ev> {
        let mut prev = *prev;
        if !prev.head_w.iter().all(|v| v.is_finite()) {
            // the previous output only has its cascade bound: the rule needs its exact distance and witness
            let c = self.contact(&prev.t)?;
            (prev.head, prev.head_w, prev.head_n) = (c.signed_mm, c.witness_head, c.normal);
        }
        let prev = &prev;
        let cfg = self.cfg.clone();
        let dt = self.dt();
        let c_goal = self.contact(tr)?.signed_mm;
        let fine = |s: &mut Self, t: &M4| -> R<Option<Ev>> {
            let Some(e) = s.evaluate(t, None, true)? else { return Ok(None) };
            let (c0, c1) = (pymin(prev.head, prev.rod), pymin(e.head, e.rod));
            if c1 < c0 && c1 < cfg.g6_ref_mm {
                let v = pymax(cfg.g6_creep_mm_s, cfg.g6_rate_per_s * pymax(c0 - c_goal, 0.0));
                if c0 - c1 > v * dt + 1e-9 {
                    return Ok(None);
                }
            }
            if pymin(c0, c1) < cfg.g6_band_mm {
                let (p, n) = (prev.head_w, prev.head_n);
                let r = mm3(&rot(t), &tr3(&rot(&prev.t)));
                let dp = sub(&add(&mv3(&r, &sub(&p, &pos(&prev.t))), &pos(t)), &p);
                let tang = scale(&sub(&dp, &scale(&n, dot(&dp, &n))), 1e3);
                if norm(&tang) > cfg.g6_tangential_mm_s * dt + 1e-9 {
                    return Ok(None);
                }
            }
            Ok(Some(e))
        };
        if let Some(e) = fine(self, tc)? {
            return Ok(e);
        }
        let (mut lo, mut hi) = (0.0, 1.0);
        let mut best = None;
        for _ in 0..cfg.bisect_iters + 2 {
            let mid = 0.5 * (lo + hi);
            match fine(self, &interpolate(&prev.t, tc, mid))? {
                Some(e) => {
                    lo = mid;
                    best = Some(e);
                }
                None => hi = mid,
            }
        }
        if let Some(b) = best {
            return Ok(b);
        }
        let t = interpolate(&prev.t, tc, 2f64.powi(-((cfg.bisect_iters + 2) as i32)));
        Ok(self.evaluate(&t, None, true)?.unwrap_or(*prev))
    }

    // ---------------------------------------------------------------- effective request
    /// (body pose, resolved body yaw, body yaw to send, unreachable, clamped); `last` is the last reachable
    /// (world pose, yaw, joints).
    #[allow(clippy::type_complexity)]
    fn effective(&mut self, h: &M4, by: f64, last: &mut Option<(M4, f64, [f64; 7])>) -> (M4, f64, f64, bool, bool) {
        let (mut h, mut by) = (*h, by);
        let mut j = self.kin.ik(&h, by);
        let fin = |j: &[f64; 7]| j.iter().all(|x| x.is_finite());
        let (mut clamped, mut unreachable) = (false, false);
        if !fin(&j) {
            unreachable = true;
            if let Some((lh, lby, lj)) = *last {
                let tb_last = world_to_body(&lh, lj[0]);
                let h2 = body_to_world(&tb_last, by);
                let j2 = self.kin.ik(&h2, by);
                if fin(&j2) {
                    h = h2;
                    j = j2;
                } else {
                    h = lh;
                    j = lj;
                    by = lby;
                }
            }
        } else if !self.kin.within_limits(&j, 0.0) {
            let f = self.kin.fk(&self.kin.clamp(&j), &h);
            if finite4(&f) {
                h = f;
                clamped = true;
                j = self.kin.ik(&h, by);
            }
        }
        if fin(&j) {
            *last = Some((h, by, j));
        }
        let byr = if fin(&j) { j[0] } else { by };
        (world_to_body(&h, byr), byr, by, unreachable, clamped)
    }

    fn world_caps(&self, wsteps: &[(f64, f64)]) -> (f64, f64) {
        let c = &self.cfg;
        let dt = self.dt();
        let mt = wsteps.iter().map(|s| s.0).fold(f64::NEG_INFINITY, pymax);
        let mr = wsteps.iter().map(|s| s.1).fold(f64::NEG_INFINITY, pymax);
        let t = pymax(mt * c.speed_factor, c.release_mm_s * 1e-3 * dt);
        let r = pymax(mr * c.speed_factor, c.release_deg_s.to_radians() * dt);
        (pymin(t, c.library_caps.0 * dt * 0.98), pymin(r, c.library_caps.1 * dt * 0.98))
    }

    fn body_caps(&self, steps: &[(f64, f64)]) -> (f64, f64) {
        let c = &self.cfg;
        let dt = self.dt();
        let mt = steps.iter().map(|s| s.0).fold(f64::NEG_INFINITY, pymax);
        let mr = steps.iter().map(|s| s.1.to_degrees()).fold(f64::NEG_INFINITY, pymax);
        (pymax(mt * 1e3 * c.speed_factor, c.release_mm_s * dt), pymax(mr * c.speed_factor, c.release_deg_s * dt))
    }

    fn final_tick(&mut self, acc: &Ev, cls: &'static str, tr: &M4, by: f64, by_send: f64, un: bool, cl: bool) -> R<TickV2> {
        let wp = body_to_world(&acc.t, by);
        let (dl, da) = pose_delta(&acc.t, tr);
        let modified = dl > 1e-7 || da > 1e-7;
        let cls = if cls == "ordinary" && modified { "shaped" } else { cls };
        let rh = self.contact_or_bound(tr, self.report_mm())?.signed_mm;
        let rr = match self.ik6(tr) {
            Some(q) => self.rod_mm(tr, &q),
            None => f64::NAN,
        };
        let mut flags = 0;
        if modified {
            flags |= flag::MODIFIED;
        }
        if un {
            flags |= flag::UNREACHABLE;
        }
        if cl {
            flags |= flag::LIMIT_CLAMPED;
        }
        Ok(TickV2 {
            pose: wp,
            body_yaw: by_send,
            body_pose: acc.t,
            request_body_pose: *tr,
            cls,
            modified,
            target_head: acc.head,
            target_rod: acc.rod,
            pred_head: acc.pred_head,
            pred_rod: acc.pred_rod,
            slack: acc.slack,
            request_head: rh,
            request_rod: rr,
            unreachable: un,
            clamped: cl,
            cost_s: 0.0,
            shape_s: 0.0,
            shape_queries: 0,
            queries: 0,
            flags,
            error: None,
        })
    }

    fn fallback_ev(&mut self, tr: &M4) -> R<Ev> {
        let c = self.contact(tr)?;
        let q = self.ik6(tr).unwrap_or([f64::NAN; 6]);
        Ok(Ev { t: *tr, q, head: c.signed_mm, head_w: c.witness_head, head_n: c.normal, rod: f64::INFINITY, pred_head: f64::INFINITY, pred_rod: f64::INFINITY, slack: f64::INFINITY, rod_c0: None, worst_pred: None, worst_rod: None })
    }

    /// First tick: no history yet (Python run, k = 0).
    fn first(&mut self, td: &M4, tr: &M4, allowed: bool) -> R<(Ev, Vec<Q6>)> {
        let ev = match self.evaluate(td, None, allowed)? {
            Some(e) => Some(e),
            None => self.evaluate(tr, None, allowed)?,
        };
        // out of reach (Python: q0 = None): the request is sent and the history has no joints yet
        let q0 = match &ev {
            Some(e) => e.q,
            None => self.ik6(tr).unwrap_or([f64::NAN; 6]),
        };
        let hist = vec![q0; self.track.m];
        let ev = match ev {
            Some(e) => self.evaluate(&e.t, Some(&hist), allowed)?,
            None => None,
        };
        self.seed_unchecked = ev.is_none();
        let acc = match ev {
            Some(e) => e,
            None => self.fallback_ev(tr)?,
        };
        Ok((acc, hist))
    }

    // ---------------------------------------------------------------- full mode
    /// Predicted measured poses of a commanded sequence of body poses (Python predict_move).
    pub fn predict_move(&mut self, body_poses: &[M4]) -> R<PredMove> {
        let n = body_poses.len();
        let mut out = PredMove {
            head: vec![f64::NAN; n],
            azimuth: vec![f64::NAN; n],
            head_slack: vec![f64::NAN; n],
            rod_c: vec![[f64::NAN; 6]; n],
            rod_v: vec![[0.0; 6]; n],
            rod_slack: vec![f64::NAN; n],
            rod_gate: vec![f64::NAN; n],
            poses: vec![None; n],
            rod_poses: vec![None; n],
        };
        let mut q: Vec<Option<Q6>> = body_poses.iter().map(|t| self.ik6(t)).collect();
        let Some(first_ok) = q.iter().position(|x| x.is_some()) else { return Ok(out) };
        for k in 0..n {
            if q[k].is_none() {
                q[k] = if k > 0 { q[k - 1] } else { q[first_ok] };
            }
        }
        let qs: Vec<Q6> = q.into_iter().map(|x| x.unwrap()).collect();
        let rate = self.cfg.rate_hz;
        let y = self.track.lagged(&qs, rate);
        let yr = self.track_rods.lagged(&qs, rate);
        for k in 0..n {
            let seed = if k > 0 { out.poses[k - 1] } else { None };
            let f = self.fk6(&y[k], &[seed, Some(body_poses[k])])?;
            out.poses[k] = f;
            if let Some(ff) = f {
                let (h, s, az) = self.regional(&ff)?;
                out.head[k] = h;
                out.head_slack[k] = s;
                out.azimuth[k] = az;
            }
            if self.cfg.rods {
                let seed = if k > 0 { out.rod_poses[k - 1] } else { None };
                let fr = self.fk6(&yr[k], &[seed, Some(body_poses[k])])?;
                out.rod_poses[k] = fr;
                if let Some(ff) = fr {
                    if let Some(c) = self.rod_centres(&ff, Some(yr[k])) {
                        out.rod_c[k] = c;
                    }
                }
            }
        }
        if self.cfg.rods {
            let mut fill = 1e3f64;
            for row in &out.rod_c {
                for x in row {
                    if !x.is_nan() && *x > fill {
                        fill = *x;
                    }
                }
            }
            let filled: Vec<Q6> = out.rod_c.iter().map(|r| std::array::from_fn(|i| if r[i].is_nan() { fill } else { r[i] })).collect();
            out.rod_v = self.approach_speeds(&filled);
            let m = self.cfg.rod_margin_mm;
            for k in 0..n {
                let req = self.rod_requirement(&out.rod_v[k]);
                out.rod_slack[k] = npmin((0..6).map(|i| out.rod_c[k][i] - req[i]));
                out.rod_gate[k] = npmin((0..6).map(|i| out.rod_c[k][i] - req[i] - m[i]));
            }
        }
        Ok(out)
    }

    /// Full v2 on a whole requested move (Python FilterV2.run). Returns the ticks and the shaping time [s].
    pub fn run(&mut self, heads: &[M4], body_yaws: &[f64], tag: Option<&str>) -> R<(Vec<TickV2>, f64)> {
        self.shape_log.clear();
        self.armed = false;
        self.fast = false;
        self.limit = None;
        let cfg = self.cfg.clone();
        let n = heads.len();
        let allowed = tag.is_some_and(|t| cfg.allow_tags.iter().any(|a| a == t));
        let t_shape = Instant::now();
        let mut last = None;
        let (mut req_t, mut req_by, mut req_send, mut flags) = (vec![], vec![], vec![], vec![]);
        let wr: Vec<M4> = heads.iter().map(orthonormalize).collect();
        for k in 0..n {
            let (tr, byr, bys, un, cl) = self.effective(&wr[k], body_yaws[k], &mut last);
            req_t.push(tr);
            req_by.push(byr);
            req_send.push(bys);
            flags.push((un, cl));
        }
        let a: Vec<Q6> = req_t.iter().map(scaled).collect();
        let mut steps: Vec<(f64, f64)> = req_t.windows(2).map(|w| pose_delta(&w[0], &w[1])).collect();
        if steps.is_empty() {
            steps.push((0.0, 0.0));
        }
        let (cap_mm, cap_deg) = self.body_caps(&steps);
        let mut wsteps: Vec<(f64, f64)> = wr.windows(2).map(|w| pose_delta(&w[0], &w[1])).collect();
        if wsteps.is_empty() {
            wsteps.push((0.0, 0.0));
        }
        let wcaps = self.world_caps(&wsteps);
        // shaping
        let mut d = a.clone();
        if !allowed {
            let mut ct = vec![];
            for x in &a {
                ct.push(self.correction(x, SK::Target, None)?);
            }
            let env = self.taper(&ct, 0);
            for k in 0..n {
                d[k] = add6(&a[k], &env[k]);
            }
            if cfg.predict {
                for _ in 0..cfg.shape_rounds {
                    let poses: Vec<M4> = d.iter().map(unscale).collect();
                    let pred = self.predict_move(&poses)?;
                    let bad_h: Vec<usize> = (0..n).filter(|&k| pred.poses[k].is_some() && !(pred.head_slack[k] >= 0.0)).collect();
                    let bad_r: Vec<usize> = (0..n).filter(|&k| cfg.rods && pred.rod_poses[k].is_some() && !(pred.rod_gate[k] >= 0.0)).collect();
                    self.shape_log.push((bad_h.clone(), bad_r.clone()));
                    if bad_h.is_empty() && bad_r.is_empty() {
                        break;
                    }
                    let mut corr = vec![[0.0; 6]; n];
                    for &k in &bad_h {
                        let c = self.correction(&scaled(&pred.poses[k].unwrap()), SK::Predicted, None)?;
                        corr[k] = add6(&corr[k], &c);
                    }
                    for &k in &bad_r {
                        let c = self.correction(&scaled(&pred.rod_poses[k].unwrap()), SK::Rod(pred.rod_v[k]), None)?;
                        corr[k] = add6(&corr[k], &c);
                    }
                    let env = self.taper(&corr, LEAD);
                    for k in 0..n {
                        d[k] = add6(&d[k], &env[k]);
                    }
                }
            }
            for k in 0..n {
                if (0..6).any(|i| d[k][i] != a[k][i]) {
                    let c = self.correction(&d[k], SK::Target, None)?;
                    d[k] = add6(&d[k], &c);
                }
            }
        }
        let shape_s = t_shape.elapsed().as_secs_f64();
        self.shaped = d.clone();
        // per-tick gate
        self.rod_hist.clear();
        let mut out = vec![];
        let mut hist: Vec<Q6> = vec![];
        let mut prev: Option<(Ev, f64)> = None;
        for k in 0..n {
            let t0 = Instant::now();
            let q0 = self.queries();
            let (by, by_send, tr) = (req_by[k], req_send[k], req_t[k]);
            let td = unscale(&d[k]);
            let (acc, cls) = match prev {
                None => {
                    let (acc, h) = self.first(&td, &tr, allowed)?;
                    hist = h;
                    (acc, "ordinary")
                }
                Some((p, pby)) => {
                    let caps = Caps { mm: cap_mm, deg: cap_deg, w: wcaps, prev_world: body_to_world(&p.t, pby), by };
                    self.tick(&p, &td, &hist, allowed, &caps, &tr)?
                }
            };
            hist.remove(0);
            hist.push(acc.q);
            if let Some(c0) = acc.rod_c0 {
                self.rod_hist.push(c0);
                let l = self.rod_hist.len();
                if l > self.rod_w {
                    self.rod_hist.drain(..l - self.rod_w);
                }
            }
            prev = Some((acc, by));
            let mut t = self.final_tick(&acc, cls, &tr, by, by_send, flags[k].0, flags[k].1)?;
            t.cost_s = t0.elapsed().as_secs_f64();
            t.queries = self.queries() - q0;
            out.push(t);
        }
        Ok((out, shape_s))
    }

    // ---------------------------------------------------------------- causal mode
    pub fn reset(&mut self) {
        self.cs = CausalState::default();
        self.rod_hist.clear();
        self.latched = false;
        self.consecutive = 0;
    }

    fn extrapolate(&self, j: usize) -> Q6 {
        let r = &self.cs.req;
        let a = r[r.len() - 1];
        if r.len() < 2 || self.cfg.extrapolate == Extrap::Hold || j == 0 {
            return a;
        }
        let b = r[r.len() - 2];
        let v: Q6 = std::array::from_fn(|i| a[i] - b[i]);
        match self.cfg.extrapolate {
            Extrap::Velocity => std::array::from_fn(|i| a[i] + j as f64 * v[i]),
            _ => {
                // constant acceleration, clamped: no reversal, at most speed_factor x the faster of the last two steps
                let acc: Q6 = if r.len() >= 3 {
                    let c = r[r.len() - 3];
                    std::array::from_fn(|i| v[i] - (b[i] - c[i]))
                } else {
                    [0.0; 6]
                };
                let vmax: Q6 = if r.len() >= 3 {
                    let c = r[r.len() - 3];
                    std::array::from_fn(|i| v[i].abs().max((b[i] - c[i]).abs()) * self.cfg.speed_factor)
                } else {
                    std::array::from_fn(|i| v[i].abs())
                };
                std::array::from_fn(|i| {
                    let mut x = a[i];
                    for s in 1..=j {
                        let mut vs = v[i] + s as f64 * acc[i];
                        if vs * v[i] < 0.0 {
                            vs = 0.0;
                        }
                        x += vs.clamp(-vmax[i], vmax[i]);
                    }
                    x
                })
            }
        }
    }

    /// Correction at absolute tick t from per-tick entries (max |.| per axis of the tapered entries).
    fn env_at(&self, entries: &[(i64, Q6)], t: i64) -> Q6 {
        let (pf, pb) = (self.ticks_of(self.cfg.preview_s), self.ticks_of(self.cfg.release_s));
        let mut env: Q6 = [0.0; 6];
        for (c, v6) in entries {
            let w = if t < *c {
                if c - t > pf {
                    continue;
                }
                1.0 - (c - t) as f64 / (pf + 1) as f64
            } else {
                if t - c > pb {
                    continue;
                }
                1.0 - (t - c) as f64 / (pb + 1) as f64
            };
            for a in 0..6 {
                let v = w * v6[a];
                if v.abs() > env[a].abs() {
                    env[a] = v;
                }
            }
        }
        env
    }

    fn env_total(&self, preview: &Option<(i64, Q6)>, t: i64) -> Q6 {
        let mut tg = self.cs.tgt.clone();
        if let Some(p) = preview {
            tg.push(*p);
        }
        add6(&self.env_at(&tg, t), &self.env_at(&self.cs.pred, t))
    }

    /// Causal shaping: the shaped target for this tick from the request and its extrapolation.
    fn shape_causal(&mut self, a: &Q6, tr: &M4) -> R<Q6> {
        let k = self.cs.tick;
        let pf = self.ticks_of(self.cfg.preview_s) as usize;
        let hn = self.track.h;
        let mut preview: Option<(i64, Q6)> = None;
        let r = self.shape_inner(a, tr, k, pf, hn, &mut preview);
        match r {
            Ok(()) | Err(Abort::Budget) => {
                if r.is_err() {
                    self.budget_hit = true;
                }
            }
            Err(e) => return Err(e),
        }
        let mut d0 = add6(a, &self.env_total(&preview, k));
        if (0..6).any(|i| d0[i] != a[i]) {
            match self.correction(&d0, SK::Target, None) {
                Ok(c) => d0 = add6(&d0, &c),
                Err(Abort::Budget) => self.budget_hit = true,
                Err(e) => return Err(e),
            }
        }
        Ok(d0)
    }

    fn shape_inner(&mut self, a: &Q6, tr: &M4, k: i64, pf: usize, hn: usize, preview: &mut Option<(i64, Q6)>) -> R<()> {
        // 1. targets: the request now (kept for the release), then the first unsafe extrapolated one (this tick only)
        let s_a = match self.ik6(tr) {
            Some(_) => self.contact_or_bound(tr, self.report_mm())?.signed_mm - self.cfg.head_target_mm,
            None => f64::NAN,
        };
        if s_a < 0.0 {
            // warm start from the last tick's correction when it still leaves the request inside the margin
            let d0 = self.cs.tgt.iter().rev().find(|e| e.0 == k - 1).map(|e| e.1);
            let c = match d0 {
                Some(d0) if self.slack_of(SK::Target, &add6(a, &d0), None)? < self.cfg.overshoot_mm => self.correction_from(a, SK::Target, d0)?,
                _ => self.correction(a, SK::Target, None)?,
            };
            self.cs.tgt.push((k, c));
        }
        let x: Vec<Q6> = (0..=pf.max(hn)).map(|j| self.extrapolate(j)).collect();
        let mut rf = (s_a, *tr); // (target slack, pose) of the last pose queried: chained displacement bound
        for (j, xj) in x.iter().enumerate().take(pf + 1).skip(1) {
            let tj = unscale(xj);
            if rf.0.is_finite() {
                let (dl, da) = pose_delta(&rf.1, &tj);
                if rf.0 - (dl * 1e3 + self.head_r_mm * da) >= 0.0 {
                    continue;
                }
            }
            let s = self.slack_of(SK::Target, xj, None)?;
            if s.is_finite() {
                rf = (s, tj);
            }
            if s < 0.0 {
                *preview = Some((k + j as i64, self.correction(xj, SK::Target, None)?));
                break;
            }
        }
        if !self.cfg.predict {
            return Ok(());
        }
        // 2. predicted measured poses of the shaped, extrapolated sequence
        let d: Vec<Q6> = (0..=hn).map(|j| add6(&x[j], &self.env_total(preview, k + j as i64))).collect();
        let dposes: Vec<M4> = d.iter().map(unscale).collect();
        let mut qall: Vec<Q6> = self.cs.hist.clone();
        for p in dposes.iter().take(hn) {
            let q = self.ik6(p).unwrap_or(*qall.last().unwrap());
            qall.push(q);
        }
        let m = self.track.m;
        let mut rf = (s_a + self.cfg.head_target_mm, *tr);
        let (mut p, mut pr): (Option<M4>, Option<M4>) = (None, None);
        let mut cs: Vec<Q6> = vec![];
        let mut heads: Vec<(f64, Option<M4>)> = vec![];
        let mut rposes: Vec<Option<M4>> = vec![];
        let s1 = self.rod_s1();
        let mut rqs: Vec<Option<RodQ>> = vec![];
        for j in 1..=hn {
            let y = self.track.statik(&self.track.at(&qall, m + j));
            p = self.fk6(&y, &[p, Some(dposes[j])])?;
            let s = match p {
                Some(pp) => self.bound_or_regional(&mut rf, &pp)?,
                None => f64::INFINITY,
            };
            heads.push((s, p));
            if self.cfg.rods {
                let yr = self.track_rods.statik(&self.track_rods.at(&qall, m + j));
                pr = self.fk6(&yr, &[pr, Some(dposes[j])])?;
                if s1 {
                    rqs.push(pr.map(|pp| self.rod_prepare(&pp, &yr)));
                } else {
                    cs.push(pr.and_then(|pp| self.rod_centres(&pp, Some(yr))).unwrap_or([f64::INFINITY; 6]));
                }
                rposes.push(pr);
            }
        }
        let past: Vec<Q6> = self.rod_hist[self.rod_hist.len().saturating_sub(self.rod_w)..].to_vec();
        let v = if !self.cfg.rods {
            vec![]
        } else if s1 {
            // rod stage 1: only the sign of each pose's rod slack is used, and the speeds. Resolved: every rod
            // that may be within the speed band, then every rod whose bound does not clear its requirement.
            for rq in rqs.iter_mut().flatten() {
                for r in 0..6 {
                    if !(rq.lb[r] >= ROD_SPEED_BAND_MM) {
                        self.lip.resolve(rq, r, Some((&self.spheres, self.far_mm)));
                    }
                }
            }
            let fill: Vec<Q6> = rqs.iter().map(|rq| rq.map_or([f64::INFINITY; 6], |rq| std::array::from_fn(|r| if rq.done[r] { rq.cen[r] } else { rq.lb[r] }))).collect();
            let v = self.speeds_after(&past, &fill);
            let m = self.cfg.rod_margin_mm;
            for (j, rq) in rqs.iter_mut().enumerate() {
                if let Some(rq) = rq.as_mut() {
                    let req = self.rod_requirement(&v[j]);
                    for r in 0..6 {
                        if !(rq.lb[r] - req[r] - m[r] >= 0.0) {
                            self.lip.resolve(rq, r, Some((&self.spheres, self.far_mm)));
                        }
                    }
                }
            }
            for rq in &rqs {
                cs.push(match rq {
                    Some(rq) => self.rod_values(rq),
                    None => [f64::INFINITY; 6],
                });
            }
            v
        } else {
            self.speeds_after(&past, &cs)
        };
        for j in 1..=hn {
            let centre = k + j as i64 - LEAD;
            let (hs, hp) = heads[j - 1];
            let corr = if hs < 0.0 {
                Some(self.correction(&scaled(&hp.unwrap()), SK::Predicted, None)?)
            } else if self.cfg.rods {
                let req = self.rod_requirement(&v[j - 1]);
                let g = npmin((0..6).map(|i| cs[j - 1][i] - req[i] - self.cfg.rod_margin_mm[i]));
                match rposes[j - 1] {
                    Some(rp) if g < 0.0 => Some(self.correction(&scaled(&rp), SK::Rod(v[j - 1]), None)?),
                    _ => None,
                }
            } else {
                None
            };
            if let Some(c) = corr {
                match self.cs.pred.iter_mut().find(|e| e.0 == centre) {
                    Some(e) => e.1 = add6(&e.1, &c),
                    None => self.cs.pred.push((centre, c)),
                }
                break; // one predicted correction per tick: the next ticks refine it (the rounds of the full mode)
            }
        }
        Ok(())
    }

    /// Steady state: the same request as the last ticks, the output on it, the history and the rod history
    /// settled, no correction pending. The tick would recompute exactly the last one.
    fn steady(&self, h: &M4, body_yaw: f64, allowed: bool) -> bool {
        let cs = &self.cs;
        let (Some(p), Some(lh), Some(lt)) = (cs.prev, cs.last_h, cs.last_tr) else { return false };
        let Some(last) = &self.last else { return false };
        lh == *h
            && cs.last_by == body_yaw
            && cs.last_allowed == allowed
            && p.t == lt
            && cs.req.len() == 3
            && cs.req.iter().all(|r| *r == cs.req[0])
            && cs.hist.iter().all(|q| *q == p.q)
            && cs.tgt.is_empty()
            && cs.pred.is_empty()
            && p.rod_c0.is_none_or(|c| self.rod_hist.iter().all(|r| *r == c))
            && last.error.is_none()
            && last.flags & flag::BUDGET == 0
    }

    fn step_inner(&mut self, h: &M4, body_yaw: f64, tag: Option<&str>) -> R<TickV2> {
        let allowed = tag.is_some_and(|t| self.cfg.allow_tags.iter().any(|x| x == t));
        if self.steady(h, body_yaw, allowed) {
            let mut t = self.last.clone().unwrap();
            t.flags &= !(flag::RATE_LIMITED);
            self.cs.tick += 1;
            return Ok(t);
        }
        self.cs.last_by = body_yaw;
        self.cs.last_allowed = allowed;
        let mut last = self.cs.last;
        let (tr, by, by_send, un, cl) = self.effective(h, body_yaw, &mut last);
        self.cs.last = last;
        let a = scaled(&tr);
        let wn = ((self.cfg.speed_window_s * self.cfg.rate_hz).round() as usize).max(1);
        if let Some(lt) = self.cs.last_tr {
            self.cs.steps.push(pose_delta(&lt, &tr));
        }
        if let Some(lh) = self.cs.last_h {
            self.cs.wsteps.push(pose_delta(&lh, h));
        }
        for s in [&mut self.cs.steps, &mut self.cs.wsteps] {
            let l = s.len();
            if l > wn {
                s.drain(..l - wn);
            }
        }
        self.cs.last_tr = Some(tr);
        self.cs.last_h = Some(*h);
        self.cs.req.push(a);
        if self.cs.req.len() > 3 {
            self.cs.req.remove(0);
        }
        let steps = if self.cs.steps.is_empty() { vec![(0.0, 0.0)] } else { self.cs.steps.clone() };
        let wsteps = if self.cs.wsteps.is_empty() { vec![(0.0, 0.0)] } else { self.cs.wsteps.clone() };
        let (cap_mm, cap_deg) = self.body_caps(&steps);
        let wcaps = self.world_caps(&wsteps);
        let ts = Instant::now();
        let qs0 = self.queries();
        // shaping, within its share of the budget
        let outer = self.limit;
        if let Some(l) = outer {
            let q = self.queries();
            self.limit = Some(q + ((l.saturating_sub(q)) as f64 * self.cfg.shape_share) as u64);
        }
        let d0 = if allowed {
            a
        } else if self.cs.prev.is_none() {
            match self.correction(&a, SK::Target, None) {
                Ok(c) => add6(&a, &c),
                Err(Abort::Budget) => a,
                Err(e) => return Err(e),
            }
        } else {
            self.shape_causal(&a, &tr)?
        };
        self.limit = outer;
        let shape_s = ts.elapsed().as_secs_f64();
        let shape_q = self.queries() - qs0;
        let td = unscale(&d0);
        let (acc, cls) = match (self.cs.prev, self.cs.hist.is_empty()) {
            (Some(p), false) => {
                let caps = Caps { mm: cap_mm, deg: cap_deg, w: wcaps, prev_world: body_to_world(&p.t, self.cs.prev_by), by };
                let hist = self.cs.hist.clone();
                self.tick(&p, &td, &hist, allowed, &caps, &tr)?
            }
            _ => {
                let (mut acc, mut h) = self.first(&td, &tr, allowed)?;
                if self.cfg.enforce && self.seed_unchecked {
                    // no seed candidate passed IK and the joint limits: nothing checked to send
                    return Err(if un { Abort::Unreachable } else { Abort::Error("seed: no candidate within joint limits".into()) });
                }
                // causal seed: also bring the predicted poses (the robot assumed at rest on the seed) outside the
                // margins, on the binding constraint, as the full mode's shaping does for frame 0
                for _ in 0..self.cfg.proj_iters {
                    if allowed || !(acc.slack < 0.0) {
                        break;
                    }
                    let ph = acc.worst_pred.map_or(f64::INFINITY, |w| w.0);
                    let pr = acc.worst_rod.map_or(f64::INFINITY, |w| w.0);
                    let d = if acc.head - self.cfg.head_target_mm <= ph.min(pr) {
                        self.correction(&scaled(&acc.t), SK::Target, None)?
                    } else if ph <= pr {
                        self.correction(&scaled(&acc.worst_pred.unwrap().1), SK::Predicted, None)?
                    } else {
                        let (_, p, v) = acc.worst_rod.unwrap();
                        self.correction(&scaled(&p), SK::Rod(v), None)?
                    };
                    if d.iter().all(|v| *v == 0.0) {
                        break;
                    }
                    let x = xyzrpy(&acc.t);
                    let t2 = pose6(&std::array::from_fn(|i| x[i] + d[i] / SCALE[i]));
                    let (a2, h2) = self.first(&t2, &tr, allowed)?;
                    if !(a2.slack > acc.slack) {
                        break;
                    }
                    (acc, h) = (a2, h2);
                }
                self.cs.hist = h;
                (acc, "ordinary")
            }
        };
        // a hold forced by the budget keeps the last output as a whole: its pose and its yaw (the new request's
        // yaw has not been through a completed gate check)
        let (by, by_send) = match (cls == "held" && self.budget_hit, self.cs.prev.is_some(), self.cs.last_out) {
            (true, true, Some((_, sent))) => (self.cs.prev_by, sent),
            _ => (by, by_send),
        };
        self.cs.hist.remove(0);
        self.cs.hist.push(acc.q);
        if let Some(c0) = acc.rod_c0 {
            self.rod_hist.push(c0);
            let l = self.rod_hist.len();
            if l > self.rod_w {
                self.rod_hist.drain(..l - self.rod_w);
            }
        }
        self.cs.prev = Some(acc);
        self.cs.prev_by = by;
        self.limit = None; // the report below (request clearances) is not part of the filtering work
        let pb = self.ticks_of(self.cfg.release_s);
        let k = self.cs.tick;
        self.cs.tgt.retain(|e| e.0 + pb >= k);
        self.cs.pred.retain(|e| e.0 + pb >= k);
        let mut t = self.final_tick(&acc, cls, &tr, by, by_send, un, cl)?;
        t.shape_s = shape_s;
        t.shape_queries = shape_q;
        if allowed {
            t.flags |= flag::ALLOWED;
        }
        self.cs.last_out = Some((t.pose, t.body_yaw));
        self.cs.tick += 1;
        Ok(t)
    }

    fn hold_tick(&self, flags: u32, err: String, h: &M4, body_yaw: f64) -> TickV2 {
        // enforce: hold the last accepted output; with none (failed seed, or a failure right after a reset) the
        // request is never passed: the pose is NaN and flagged, and the caller keeps its previous command
        let (pose, by, ev, none) = match (self.cs.last_out, self.cs.prev) {
            (Some((p, b)), Some(e)) if self.cfg.enforce => (p, b, Some(e), false),
            _ if self.cfg.enforce => ([[f64::NAN; 4]; 4], f64::NAN, None, true),
            _ => (*h, body_yaw, None, false),
        };
        let nan = f64::NAN;
        TickV2 {
            pose,
            body_yaw: by,
            body_pose: if none { [[nan; 4]; 4] } else { ev.map_or(*h, |e| e.t) },
            request_body_pose: *h,
            cls: "fallback",
            modified: true,
            target_head: ev.map_or(nan, |e| e.head),
            target_rod: ev.map_or(nan, |e| e.rod),
            pred_head: ev.map_or(nan, |e| e.pred_head),
            pred_rod: ev.map_or(nan, |e| e.pred_rod),
            slack: ev.map_or(nan, |e| e.slack),
            request_head: nan,
            request_rod: nan,
            unreachable: false,
            clamped: false,
            cost_s: 0.0,
            shape_s: 0.0,
            shape_queries: 0,
            queries: 0,
            flags: flags | flag::MODIFIED | if self.cfg.enforce { 0 } else { flag::LOG } | if none { flag::NO_SAFE_OUTPUT } else { 0 },
            error: Some(err),
        }
    }

    /// One causal tick: `(request world pose, body yaw, now) -> output`. Fail-safe: a deadline overrun, an
    /// error or a panic restores the state and holds the last accepted output (enforce) or passes the request
    /// through (log); `latch_after` failures in a row latch (hold until `reset`).
    pub fn step(&mut self, request: &M4, body_yaw: f64, _now: f64, tag: Option<&str>) -> TickV2 {
        self.t0 = Instant::now();
        let q0 = self.queries();
        let h = if finite4(request) { orthonormalize(request) } else { *request };
        let mut out = if self.latched && self.cfg.enforce && self.cs.prev.is_some() {
            self.hold_tick(flag::LATCHED, "latched".into(), &h, body_yaw)
        } else if !finite4(&h) || !body_yaw.is_finite() {
            self.fail(flag::ERROR, "non-finite request".into(), &h, body_yaw)
        } else {
            let saved = (self.cs.clone(), self.rod_hist.clone());
            self.armed = true;
            self.fast = self.cfg.skip_bound;
            // seeding (first tick after a reset) is not budgeted, as the v1 filter's reset
            self.limit = if self.cs.prev.is_some() { self.cfg.max_queries.map(|m| q0 + m) } else { None };
            self.budget_hit = false;
            let r = catch_unwind(AssertUnwindSafe(|| self.step_inner(&h, body_yaw, tag)));
            self.armed = false;
            self.fast = false;
            self.limit = None;
            let late = self.cfg.deadline_s.is_some_and(|d| self.t0.elapsed().as_secs_f64() > d);
            match r {
                Ok(Ok(mut t)) if !late => {
                    self.consecutive = 0;
                    if self.budget_hit {
                        t.flags |= flag::BUDGET;
                    }
                    if !self.cfg.enforce {
                        t.pose = h;
                        t.body_yaw = body_yaw;
                        t.flags |= flag::LOG;
                    }
                    t
                }
                Ok(Err(Abort::Budget)) if !late => {
                    // out of budget outside the guarded stages (first tick): hold, not a failure
                    (self.cs, self.rod_hist) = saved;
                    self.consecutive = 0;
                    let mut t = self.hold_tick(flag::BUDGET, "budget".into(), &h, body_yaw);
                    t.error = None;
                    t
                }
                Ok(Err(Abort::Unreachable)) if !late => {
                    // unreachable request before any accepted output: nothing to send, not a failure (no
                    // latch); every tick seeds again until a request is checkable
                    (self.cs, self.rod_hist) = saved;
                    self.consecutive = 0;
                    let mut t = self.hold_tick(flag::UNREACHABLE, "unreachable".into(), &h, body_yaw);
                    t.error = None;
                    t
                }
                other => {
                    let (f, e) = match other {
                        Ok(Ok(_)) | Ok(Err(Abort::Deadline)) => (flag::DEADLINE, "deadline overrun".to_string()),
                        Ok(Err(Abort::Budget)) => (flag::BUDGET, "budget".to_string()),
                        Ok(Err(Abort::Unreachable)) => (flag::UNREACHABLE, "unreachable".to_string()),
                        Ok(Err(Abort::Error(e))) => (flag::ERROR, e),
                        Err(_) => (flag::ERROR, "panic".to_string()),
                    };
                    (self.cs, self.rod_hist) = saved;
                    self.fail(f, e, &h, body_yaw)
                }
            }
        };
        out.cost_s = self.t0.elapsed().as_secs_f64();
        out.queries = self.queries() - q0;
        self.last = Some(out.clone());
        out
    }

    fn fail(&mut self, f: u32, e: String, h: &M4, body_yaw: f64) -> TickV2 {
        self.failures += 1;
        self.consecutive += 1;
        if self.consecutive >= self.cfg.latch_after {
            self.latched = true;
        }
        self.hold_tick(f, e, h, body_yaw)
    }
}
