//! Predictive clearance: head/shell and Stewart rods, on the PREDICTED measured pose (the study's
//! `reachy_collision/filter_v2.py` is the reference; docs/filter_v2.md there).
//!
//! One core, two modes:
//!
//! * **whole move known**, the full mode (`PredictiveFilter::run`): a recorded move. Same steps and the same
//!   arithmetic as the reference: effective request, look-ahead shaping (targets, then the predicted measured
//!   poses of the shaped sequence, 3 rounds, the head envelope smoothed over `shape_smooth_ticks`), per-tick gate
//!   on the predicted poses (head with the per-region approach-speed rule, rods with their own rule each),
//!   projection, bisection, hold, G6 for a slow contact (`slow_contact`, #44).
//! * **live**, the causal mode (`PredictiveFilter::step`): one call per daemon tick, live targets only. The tracking model runs on the
//!   history of the outputs already sent, the request is extrapolated over the horizon instead of read ahead,
//!   and the shaping corrections are kept per tick (a correction found for a future tick is added to that tick's
//!   entry, so repeated detections play the role of the full mode's rounds). The gate is the full mode's gate,
//!   with exact two-stage queries (cascades) for the head and the rods. Bounded work: a query budget split
//!   between shaping and the gate, and a deadline; on overrun the tick fails safe (the last accepted output is
//!   held, `latch_after` failures in a row latch until `reset`).
//!
//! All tunable values come from the shared parameter file through `PredictiveConfig`; nothing tunable is a constant here.

use crate::assets::{Assets, Profile, RodEnds, RodGeometry, BALL_IN_HORN, ROWS};
pub use crate::config::{Extrap, PredictiveConfig};
use crate::geom::*;
use crate::target::{daemon_yaw, flag, Kin, KinParams};
pub use crate::tracking::{Lag, TrackModel, Tracking, Q6};
use crate::Core;
use std::f64::consts::PI;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::time::Instant;

const GROUP: usize = 4;
const WINDOW: i64 = 8;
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

/// Azimuth [deg, 0..360) of a point in the body frame (0 = front, 90 = left).
fn azimuth(w: &V3) -> f64 {
    pymod360(w[1].atan2(w[0]).to_degrees())
}

/// A minimum head distance: exact, or a lower bound known to be at least the speed band (only its being above the
/// band matters for the approach speeds).
#[derive(Clone, Copy, Debug)]
enum HeadMin {
    Exact(f64),
    Far(f64),
}

impl HeadMin {
    fn value(self) -> f64 {
        match self {
            HeadMin::Exact(x) | HeadMin::Far(x) => x,
        }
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

// ------------------------------------------------------------------------------------------ fast kinematics
/// The daemon's analytic IK (same formula as `reachy_mini_rust_kinematics::inverse_kinematics` at body yaw 0),
/// without allocations, with the motor frames inverted once. Used by the causal mode only (the full mode calls
/// the crate, as the reference filter does).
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
/// A value for each part of the rods: the centre lines of rods 1..6 (0..6), then the head ends of rods 1..6 (6..12). The
/// distance of a head end is the one of a centre line with the same surface: from its surface, plus the radius of the shaft.
/// Thus the speed rule is the same for all the parts.
pub type RodV = [f64; 12];

/// Rim-lip rod test (the reference's rod_lip): per rod, the distance to the rim band of its centre line, and of the surface of
/// its head end (`ends`, #117).
pub struct RodLip {
    pub band: Vec<[[f64; 3]; ROWS]>,
    /// per azimuth, bounding spheres of groups of GROUP rows (centre, radius), for the exact pruning
    pub groups: Vec<[(V3, f64); ROWS.div_ceil(GROUP)]>,
    pub t_motor: [M4; 6],
    pub head_ball: [V3; 6],
    /// the stud and the socket at the head end of each rod
    pub ends: RodEnds,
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
    /// distance from the shell axis to the closest band point [m]
    inner_r: f64,
}

/// rod stage 1: centres of the three-azimuth capsules covering a window (base - 8 ..= base + 9)
const TRI_CENTRES: [i64; 6] = [-7, -4, -1, 2, 5, 8];
/// azimuths searched on each side of a rod's head end: its closest rim point is within 10 degrees when it is near the rim
const END_WINDOW: i64 = 12;
/// stage 1 of the head ends: centres of the three-azimuth capsules covering that window
const END_CENTRES: [i64; 9] = [-11, -8, -5, -2, 1, 4, 7, 10, 13];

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
    /// rotation of the head in the shell frame
    turn: M3,
    base: [i64; 6],
    pub lb: RodV,
    pub cen: RodV,
    pub az: Q6,
    pub done: [bool; 12],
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

impl RodEnds {
    /// Largest distance from the ball centre to the surface.
    fn reach(&self) -> f64 {
        self.ball_r.max(self.disc_r.hypot(self.disc_h))
    }

    /// Distance from the surface to the point `p`, negative inside; `c`: the ball centre, `n`: the disc's axis. It changes by no
    /// more than the point moves: less a sphere's radius, the distance of its centre is a bound for its points.
    fn distance(&self, c: &V3, n: &V3, p: &V3) -> f64 {
        let e = sub(p, c);
        let (h, l2) = (dot(&e, n), dot(&e, &e));
        let (a, b) = (h.abs() - self.disc_h, (l2 - h * h).max(0.0).sqrt() - self.disc_r);
        let (ao, bo) = (a.max(0.0), b.max(0.0));
        let disc = (ao * ao + bo * bo).sqrt() + a.max(b).min(0.0);
        disc.min(l2.sqrt() - self.ball_r)
    }
}

/// Azimuth [deg, integer] of a point about the shell axis.
fn az_of(p: &V3) -> i64 {
    p[1].atan2(p[0]).to_degrees().round_ties_even() as i64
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
    pub fn new(band: Vec<[[f64; 3]; ROWS]>, rods: RodGeometry, t_bd0_inv: M4, z_offset: f64) -> Self {
        let groups = band.iter().map(|rows| std::array::from_fn(|g| sphere_of(&rows[g * GROUP..((g + 1) * GROUP).min(ROWS)]))).collect();
        let inner_r = band.iter().flatten().map(|p| p[0].hypot(p[1])).fold(f64::INFINITY, f64::min);
        let mut l = RodLip { inner_r, band, groups, t_motor: rods.t_motor, head_ball: rods.head_ball, ends: rods.ends, t_bd0_inv, z_offset, warm: std::array::from_fn(|_| std::sync::atomic::AtomicU32::new(u32::MAX)), capsules: vec![], az_caps: vec![], tri_caps: vec![] };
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

    /// Per rod, its two ball centres (motor end, head end), and the rotation of the head, shell frame.
    pub fn frame(&self, tb: &M4, q6: &Q6) -> ([V3; 6], [V3; 6], M3) {
        let mut t = *tb;
        t[2][3] += self.z_offset;
        let x = mm4(&self.t_bd0_inv, &t);
        let (r, p) = (rot(&x), pos(&x));
        let top = std::array::from_fn(|i| add(&mv3(&r, &self.head_ball[i]), &p));
        let low = std::array::from_fn(|i| {
            let f = mm4(&self.t_motor[i], &rz4(q6[i]));
            add(&mv3(&rot(&f), &BALL_IN_HORN), &pos(&f))
        });
        (low, top, r)
    }

    /// (distance [mm] of each part (`RodV`), azimuth [deg] of the band point closest to each centre line).
    pub fn per_rod(&self, tb: &M4, q6: &Q6) -> (RodV, Q6) {
        self.per_rod_bounded(tb, q6, None)
    }

    /// As per_rod; with `far = Some((spheres, mm))`, a rod whose window is farther than `mm` (sphere lower bound)
    /// gets that lower bound instead of the exact distance (only ever above `mm`).
    pub fn per_rod_bounded(&self, tb: &M4, q6: &Q6, far: Option<(&[(V3, f64)], f64)>) -> (RodV, Q6) {
        let (low, top, turn) = self.frame(tb, q6);
        let mut cen = [0.0; 12];
        let mut azo = [0.0; 6];
        for r in 0..6 {
            let base = self.base_of(&low[r], &top[r]);
            (cen[r], azo[r]) = self.one(r, &low[r], &top[r], base, far);
            cen[r + 6] = self.one_end(r, &low[r], &top[r], &turn, far);
        }
        (cen, azo)
    }

    /// Distance [mm] of the head end of rod `r` (ball centres `lo` and `c`, the head turned by `turn`) to the rim band, from its
    /// surface plus the radius of the shaft (`RodV`). `far`: as `per_rod_bounded`.
    fn one_end(&self, r: usize, lo: &V3, c: &V3, turn: &M3, far: Option<(&[(V3, f64)], f64)>) -> f64 {
        let base = az_of(c);
        if let Some((_, mm)) = far {
            let mut lb = self.end_bound(c);
            if lb * 1e3 <= mm {
                lb = self.end_near(c, base);
            }
            if lb * 1e3 > mm {
                return lb * 1e3;
            }
        }
        // the axis of the socket's disc: the stud's, made square to the rod
        let (s, d) = (mv3(turn, &self.ends.stud[r]), sub(c, lo));
        let n = sub(&s, &scale(&d, dot(&s, &d) / dot(&d, &d)));
        let l = norm(&n);
        let n = if l > 1e-6 { scale(&n, 1.0 / l) } else { s };
        let dist = |p: &V3| self.ends.distance(c, &n, p) + self.ends.shaft_r;
        let reach = self.end_reach() + ROD_LB_SLACK_MM * 1e-3;
        // from the ball's own azimuth outwards: the closest point is near it, and prunes the others
        let mut best = f64::INFINITY;
        for i in 0..2 * END_WINDOW + 1 {
            let k = (base + if i % 2 == 0 { i / 2 } else { -(i + 1) / 2 }).rem_euclid(360) as usize;
            let (a, e, rad) = &self.az_caps[k];
            if point_seg(c, a, e) - rad - reach >= best {
                continue;
            }
            for (g, (s, rad)) in self.groups[k].iter().enumerate() {
                // cheap first: the ball around the whole end, without a square root
                let (v, far) = (sub(s, c), best + reach + rad);
                if *rad == f64::NEG_INFINITY || dot(&v, &v) >= far * far || dist(s) - rad >= best {
                    continue;
                }
                for p in &self.band[k][g * GROUP..((g + 1) * GROUP).min(ROWS)] {
                    let d = dist(p);
                    if d < best {
                        best = d; // never a NaN (no wall at this depth)
                    }
                }
            }
        }
        best * 1e3
    }

    /// From the ball centre to the farthest point of a head end, less the shaft's radius [m].
    fn end_reach(&self) -> f64 {
        self.ends.reach() - self.ends.shaft_r
    }

    /// A lower bound [m] of `one_end` for a ball centre: most often it is far inside the narrowest circle of the rim.
    fn end_bound(&self, c: &V3) -> f64 {
        self.inner_r - (c[0] * c[0] + c[1] * c[1]).sqrt() - self.end_reach()
    }

    /// A closer bound [m], from the capsules of its window around the azimuth `base`.
    fn end_near(&self, c: &V3, base: i64) -> f64 {
        let near = END_CENTRES.iter().map(|k| self.tri_caps[(base + k).rem_euclid(360) as usize]).map(|(a, e, rad)| point_seg(c, &a, &e) - rad);
        near.fold(f64::INFINITY, f64::min) - self.end_reach()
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
        let (low, top, turn) = self.frame(tb, q6);
        let mut q = RodQ { low, top, turn, base: [0; 6], lb: [0.0; 12], cen: [f64::NAN; 12], az: [f64::NAN; 6], done: [false; 12] };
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
            let mut end = self.end_bound(tp);
            if end * 1e3 < far_mm {
                end = self.end_near(tp, az_of(tp));
            }
            q.lb[r + 6] = (end * 1e3).min(far_mm) - ROD_LB_SLACK_MM;
        }
        q
    }

    /// The rod test's value for part `r` of the rods of a prepared pose (same value as `per_rod_bounded`).
    pub fn resolve(&self, q: &mut RodQ, r: usize, far: Option<(&[(V3, f64)], f64)>) -> f64 {
        if !q.done[r] {
            if r < 6 {
                (q.cen[r], q.az[r]) = self.one(r, &q.low[r], &q.top[r], q.base[r], far);
            } else {
                q.cen[r] = self.one_end(r - 6, &q.low[r - 6], &q.top[r - 6], &q.turn, far);
            }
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
    /// enforce, first tick: the seed (the request, projected) is still inside the margins: nothing checked to send.
    /// Not a failure: the next request seeds again.
    UnsafeSeed,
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
    pub rod_c0: Option<RodV>,
    /// predicted minimum head clearance at tick k+1 (or a value >= head_speed_band_mm when only a bound above the
    /// band is known: the same approach speeds), for the head's speed history
    pub head_c1: Option<f64>,
    /// causal mode: the predicted pose with the lowest head slack (with its approach speed), and the rod-model pose
    /// (with its approach speeds) with the lowest rod slack, for the slide on the binding constraint
    pub worst_pred: Option<(f64, M4, f64)>,
    pub worst_rod: Option<(f64, M4, RodV)>,
}

impl Ev {
    /// The prediction has no solution (`pred_head` or `pred_rod` is NaN, and so is `slack`): a state of its own, neither
    /// clear nor a depth (#95). Infinite terms are not unknown: they were not asked for (slow contact, `predict` off).
    pub fn unknown(&self) -> bool {
        self.pred_head.is_nan() || self.pred_rod.is_nan()
    }
}

#[derive(Clone, Copy)]
enum SK {
    Target,
    /// a predicted pose, the head's approach speed [mm/s] held
    Predicted(f64),
    Rod(RodV),
    Gate(f64),
    /// a slow contact's depth
    Depth,
}

#[derive(Clone, Copy)]
pub struct Caps {
    pub mm: f64,
    pub deg: f64,
    pub w: (f64, f64),
    pub prev_world: M4,
    pub by: f64,
    /// the detour: the request, and how much longer [m, rad] than the way from the last output to it a step and the rest of
    /// the way may be (#105)
    pub detour: Option<(M4, f64, f64)>,
}

#[derive(Clone, Debug)]
pub struct PredictiveTick {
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
    /// live: why the head does not come to the request: on every tick of a failure, and once the head has stayed in place
    /// for `HOLD_REPORT_S`. None: it moves, or it is there. "no_slow_approach": the request is on the shell, and it did not
    /// come there slowly (#92); "depth_limit": a slow contact at the depth limit, the request is deeper; "request_unsafe":
    /// the filter would not let the head rest on the request for another reason, or it is out of reach; "blocked": the
    /// request is clear, the way to it is not; "unknown_prediction"; "budget"; "latched"; "error"
    pub hold: Option<&'static str>,
}

/// Predicted measured poses of a commanded sequence (reference predict_move).
pub struct PredMove {
    pub head: Vec<f64>,
    pub azimuth: Vec<f64>,
    /// the head's approach speed [mm/s]
    pub head_v: Vec<f64>,
    /// min over the pieces of clearance - need(azimuth, v) (< 0: a predicted head contact)
    pub head_rule: Vec<f64>,
    /// head_rule - head_margin_mm (the filter's gate)
    pub head_slack: Vec<f64>,
    pub rod_c: Vec<RodV>,
    pub rod_v: Vec<RodV>,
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
    /// the yaw of the last output less that of its request, as the daemon reads them (`daemon_yaw`)
    yaw_off: f64,
    last_out: Option<(M4, f64)>,
    hist: Vec<Q6>,
    last: Option<(M4, f64, [f64; 7])>,
    last_tr: Option<M4>,
    last_h: Option<M4>,
    last_by: f64,
    steps: Vec<(f64, f64)>,
    wsteps: Vec<(f64, f64)>,
    req: Vec<Q6>,
    /// shaping corrections per tick: targets, predicted head poses, predicted rod poses
    tgt: Vec<(i64, Q6)>,
    pred: Vec<(i64, Q6)>,
    pred_rod: Vec<(i64, Q6)>,
    /// whether the last tick followed the gentle-approach rule
    last_allowed: bool,
    /// slow contact (#44): the request's head gaps of the last ticks (the window and one), whether it came into the band
    /// slowly and has stayed slow there (false until it is seen outside the band, or the head measured, #92), whether it
    /// came within the target margin, and the gap of `last_h` at `last_by`
    gaps: Vec<f64>,
    slow: bool,
    near: bool,
    req_gap: Option<f64>,
    /// the request touches at the front, where there is no slow contact
    req_front: bool,
    /// ticks held in a row, and the way out of a hold (#99)
    held: usize,
    way_out: Option<WayOut>,
    /// leaving a hold or an unknown prediction: the head gap and rod distance, commanded then predicted [mm], to keep, less the
    /// tolerance
    leave: Option<[f64; 4]>,
    /// the ticks in a row where `leave_step` found no step
    leave_failed: usize,
    /// the pose where the head stopped short of the request, and the ticks since
    still: Option<(M4, i64)>,
    /// the last long hold's request, and whether the head could rest on it
    rests: Option<(M4, bool)>,
}

/// The way out of a hold for one request.
#[derive(Clone, Copy)]
struct WayOut {
    tr: M4,
    /// the request is clear, and so is the straight way from neutral to it
    clear: bool,
    /// the head gap and the rod distance [mm] at the first hold, the target margin at most: the tolerance of `leave_step` is given once
    /// from there, also when the way out starts again
    was: (f64, f64),
    on: bool,
    /// it was used for this request: not again
    spent: bool,
}

pub struct PredictiveFilter {
    pub core: Core,
    kin: Kin,
    pub lip: RodLip,
    pub track: Tracking,
    pub track_rods: Tracking,
    pub cfg: PredictiveConfig,
    pub head_r_mm: f64,
    rod_w: usize,
    head_w: usize,
    /// the head rule and its per-piece bounds (cascade)
    pub rule: HeadRule,
    nm: NeedMap,
    pub depth: DepthRule,
    rod_hist: Vec<RodV>,
    /// predicted minimum head clearance at k+1 of the last accepted outputs (approach speeds)
    head_hist: Vec<f64>,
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
    fik: FastIk,
    early_floor: Option<Floor>,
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
    /// `hold_unknown`: an evaluation ends at the first predicted pose without a solution (looking for one costs the most)
    unknown_ends: bool,
    /// live: the smallest `Kin::side` of a candidate: `SIDE_MIN`, or the last output's own when it is lower
    side_min: f64,
    pub cs: CausalState,
    pub latched: bool,
    pub failures: u64,
    consecutive: u32,
    pub last: Option<PredictiveTick>,
    /// full mode: the shaped request (scaled axes: mm, deg) and the flagged ticks (head, rods) of each round
    pub shaped: Vec<Q6>,
    pub shape_log: Vec<(Vec<usize>, Vec<usize>)>,
}

/// Reference _blend_table: per-sector values -> (azimuths, values) for `interp`: flat over each 45-degree sector,
/// linear to the neighbour within BLEND_DEG of a border, periodic.
fn blend_table(values: &[(f64, f64)]) -> (Vec<f64>, Vec<f64>) {
    let mut az: Vec<(f64, f64)> = values.to_vec();
    az.sort_by(|a, b| a.0.total_cmp(&b.0));
    let (mut xs, mut ys) = (vec![], vec![]);
    for (c, v) in &az {
        xs.push(c - 22.5 + BLEND_DEG);
        xs.push(c + 22.5 - BLEND_DEG);
        ys.push(*v);
        ys.push(*v);
    }
    let mut bx = vec![xs[xs.len() - 1] - 360.0];
    bx.extend(&xs);
    bx.push(xs[0] + 360.0);
    let mut by = vec![ys[ys.len() - 1]];
    by.extend(&ys);
    by.push(ys[0]);
    (bx, by)
}

/// How deep a slow contact goes (#92): the head gap [mm] that each contact keeps at its azimuth, `slow_depth_mm` blended
/// between the regions as the head rule.
#[derive(Clone, Debug)]
pub struct DepthRule {
    az: Vec<f64>,
    mm: Vec<f64>,
    /// the shallowest level: a head above it is above every level
    top: f64,
}

impl DepthRule {
    pub fn new(cfg: &PredictiveConfig) -> DepthRule {
        let (az, mm) = blend_table(&cfg.slow_depth_mm);
        let top = mm.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        DepthRule { az, mm, top }
    }

    /// The deepest head gap [mm] of a contact at azimuth `a` [deg].
    pub fn level(&self, a: f64) -> f64 {
        interp(pymod360(a), &self.az, &self.mm)
    }
}

/// The head rule on predicted poses: at a head witness of azimuth a [deg, body frame] and an approach speed v
/// [mm/s], the clearance needed is static(a) + min(cap(a), tau(a) * max(v - vfloor, 0)) (then + head_margin_mm
/// in the gate). The three per-region tables share their breakpoints.
#[derive(Clone, Debug)]
pub struct HeadRule {
    az: Vec<f64>,
    st: Vec<f64>,
    ta: Vec<f64>,
    ca: Vec<f64>,
    pub vfloor: f64,
    pub margin: f64,
    pub window_s: f64,
    pub band: f64,
}

impl HeadRule {
    pub fn new(cfg: &PredictiveConfig) -> HeadRule {
        let (az, st) = blend_table(&cfg.head_static_mm);
        HeadRule {
            az,
            st,
            ta: blend_table(&cfg.head_tau_s).1,
            ca: blend_table(&cfg.head_cap_mm).1,
            vfloor: cfg.head_vfloor_mm_s,
            margin: cfg.head_margin_mm,
            window_s: cfg.head_window_s,
            band: cfg.head_speed_band_mm,
        }
    }

    /// Clearance needed [mm] at azimuth `a` [deg] for an approach speed `v` [mm/s], before the margin.
    pub fn need(&self, a: f64, v: f64) -> f64 {
        let a = pymod360(a);
        let u = pymax(v - self.vfloor, 0.0);
        interp(a, &self.az, &self.st) + interp(a, &self.az, &self.ca).min(interp(a, &self.az, &self.ta) * u)
    }

    /// Range of the requirement across the regions at speed v, + 0.1 mm (reference _head_spread): the head pieces
    /// within this of the minimum clearance are the ones that can bind.
    pub fn spread(&self, v: f64) -> f64 {
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for k in 0..48 {
            let n = self.need(k as f64 * 7.5, v);
            lo = lo.min(n);
            hi = hi.max(n);
        }
        hi - lo + 0.1
    }

    /// Largest requirement over the azimuth interval [lo, hi] [deg] at speed v, exact: on each segment between
    /// breakpoints the three tables are linear, so static + min(cap, tau u) is concave there and its maximum is
    /// at an end or where cap = tau u.
    pub fn need_max_over(&self, lo: f64, hi: f64, v: f64) -> f64 {
        let full = hi - lo >= 360.0;
        let u = pymax(v - self.vfloor, 0.0);
        if u.is_infinite() {
            // any speed: need <= static + cap, linear between breakpoints (max at an end or a breakpoint)
            let at = |a: f64| interp(pymod360(a), &self.az, &self.st) + interp(pymod360(a), &self.az, &self.ca);
            let mut m = if full { f64::NEG_INFINITY } else { at(lo).max(at(hi)) };
            for &x in &self.az {
                for k in [-720.0, -360.0, 0.0, 360.0, 720.0] {
                    if full || (x + k > lo && x + k < hi) {
                        m = m.max(at(x + k));
                    }
                }
            }
            return m + 1e-9;
        }
        let mut m = if full { f64::NEG_INFINITY } else { self.need(lo, v).max(self.need(hi, v)) };
        let inside = |x: f64| -> Option<f64> {
            if full {
                return Some(x);
            }
            for k in [-720.0, -360.0, 0.0, 360.0, 720.0] {
                if x + k > lo && x + k < hi {
                    return Some(x + k);
                }
            }
            None
        };
        let n = self.az.len();
        for i in 0..n {
            if let Some(x) = inside(self.az[i]) {
                m = m.max(self.need(x, v));
            }
            if i + 1 < n {
                let (x0, x1) = (self.az[i], self.az[i + 1]);
                let dc = (self.ca[i + 1] - self.ca[i]) - (self.ta[i + 1] - self.ta[i]) * u;
                if dc != 0.0 {
                    let s = (self.ta[i] * u - self.ca[i]) / dc;
                    if s > 0.0 && s < 1.0 {
                        if let Some(x) = inside(x0 + s * (x1 - x0)) {
                            m = m.max(self.need(x, v));
                        }
                    }
                }
            }
        }
        m + 1e-9
    }

    /// Speed beyond which the requirement no longer grows at the sector centres (cap / tau) [mm/s above vfloor].
    /// Where the blend takes tau toward 0 it keeps growing: the bounds beyond use static + cap.
    fn u_sat(&self) -> f64 {
        let mut u: f64 = 0.0;
        for i in 0..self.az.len() {
            if self.ta[i] > 0.0 {
                u = u.max(self.ca[i] / self.ta[i]);
            }
        }
        u
    }
}

/// Reference head_speeds, incrementally: the approach speed at each sample of a series of predicted minimum
/// clearances (time [s], clearance [mm]): the largest closing speed over the last `window_s`, counted where the
/// clearance is below `band` at both ends of the step.
#[derive(Clone, Debug, Default)]
pub struct Speeds {
    t: Vec<f64>,
    c: Vec<f64>,
    v: Vec<f64>,
}

impl Speeds {
    pub fn push(&mut self, t: f64, c: f64, band: f64) {
        let v = match (self.t.last(), self.c.last()) {
            (Some(t0), Some(c0)) if c < band && *c0 < band => -(c - c0) / pymax(t - t0, 1e-9),
            _ => 0.0,
        };
        self.t.push(t);
        self.c.push(c);
        self.v.push(v);
    }

    /// The approach speed at the last sample.
    pub fn last(&self, window_s: f64) -> f64 {
        let k = self.t.len() - 1;
        let tk = self.t[k];
        let lo = tk - window_s - 1e-9;
        let mut m = f64::NEG_INFINITY;
        for i in 0..=k {
            if self.t[i] > lo && self.t[i] <= tk {
                let x = self.v[i];
                if x.is_nan() || x > m {
                    m = x;
                }
            }
        }
        pymax(m, 0.0)
    }
}

/// Per shell piece, upper bounds of the requirement its head witness can have (cascade, stage 1): the witness
/// is within |d| of the piece, so its azimuth is within asin(|d| / r) of the piece's interval (r its distance from
/// the z axis); tabulated over |d| steps and a grid of approach speeds (the requirement grows with the speed: a
/// bound is taken at the next step up).
struct NeedMap {
    /// grid of u = v - vfloor [mm/s], up to 3 u_sat, then infinity (any speed)
    ugrid: Vec<f64>,
    /// [u index][piece][dabs step]
    table: Vec<Vec<[f64; DABS_STEPS.len()]>>,
    /// [u index]: the largest requirement over all azimuths
    gmax: Vec<f64>,
    vfloor: f64,
}

/// |d| steps [mm] of the per-piece bound table (a bound is taken at the next step up: conservative)
const DABS_STEPS: [f64; 12] = [0.25, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 6.0, 8.0, 12.0, 16.0, 24.0];
const U_STEPS: usize = 32;

impl NeedMap {
    /// `piece_az`: per shell piece, (azimuth interval [deg] of its points in the body frame, distance [mm] from the
    /// body z axis), None when it surrounds the axis.
    fn new(rule: &HeadRule, piece_az: &[Option<(f64, f64, f64)>]) -> NeedMap {
        let us = 3.0 * rule.u_sat();
        let mut ugrid: Vec<f64> = if us > 0.0 { (0..=U_STEPS).map(|k| us * k as f64 / U_STEPS as f64).collect() } else { vec![0.0] };
        ugrid.push(f64::INFINITY);
        let mut table = vec![];
        let mut gmax = vec![];
        for (k, &u) in ugrid.iter().enumerate() {
            // the last grid value: any speed beyond saturates (a value at least that large)
            let _ = k;
            let v = rule.vfloor + u;
            let g = rule.need_max_over(0.0, 360.0, v);
            gmax.push(g);
            table.push(
                piece_az
                    .iter()
                    .map(|pa| {
                        DABS_STEPS.map(|d| match pa {
                            Some((lo, hi, r)) if d < *r => {
                                let w = (d / r).asin().to_degrees() + 1e-6;
                                rule.need_max_over(lo - w, hi + w, v)
                            }
                            _ => g,
                        })
                    })
                    .collect(),
            );
        }
        NeedMap { ugrid, table, gmax, vfloor: rule.vfloor }
    }

    fn u_index(&self, v: f64) -> usize {
        let u = pymax(v - self.vfloor, 0.0);
        self.ugrid.iter().position(|g| u <= *g).unwrap_or(self.ugrid.len() - 1)
    }

    /// Upper bound of the requirement at any azimuth for speed v.
    fn global(&self, v: f64) -> f64 {
        self.gmax[self.u_index(v)]
    }

    /// Upper bound of the requirement of the witness against piece `i` when |d| <= dabs (None: unknown).
    fn piece(&self, i: usize, dabs_mm: Option<f64>, v: f64) -> f64 {
        let k = self.u_index(v);
        match (self.table[k].get(i), dabs_mm) {
            (Some(t), Some(dabs)) => match DABS_STEPS.iter().position(|s| dabs <= *s) {
                Some(j) => t[j],
                None => self.gmax[k],
            },
            _ => self.gmax[k],
        }
    }
}

/// Reference _smooth: a smooth upper bound of a correction envelope (n, 6), per axis and sign: the largest
/// magnitude within `w` ticks on each side, then its mean over the same window. The identity when `w` is 0.
pub fn smooth_envelope(env: &[Q6], w: usize) -> Vec<Q6> {
    if w == 0 || env.iter().all(|r| r.iter().all(|x| *x == 0.0)) {
        return env.to_vec();
    }
    let n = env.len();
    let upper = |e: &Vec<Q6>| -> Vec<Q6> {
        let dil: Vec<Q6> = (0..n)
            .map(|j| {
                let rows = &e[j.saturating_sub(w)..(j + w + 1).min(n)];
                std::array::from_fn(|a| rows.iter().map(|r| r[a]).fold(f64::NEG_INFINITY, |m, x| if x > m || x.is_nan() { x } else { m }))
            })
            .collect();
        (0..n)
            .map(|j| {
                let rows = &dil[j.saturating_sub(w)..(j + w + 1).min(n)];
                std::array::from_fn(|a| {
                    let mut s = 0.0;
                    for r in rows {
                        s += r[a];
                    }
                    s / rows.len() as f64
                })
            })
            .collect()
    };
    let pos: Vec<Q6> = env.iter().map(|r| r.map(|x| x.max(0.0))).collect();
    let neg: Vec<Q6> = env.iter().map(|r| r.map(|x| (-x).max(0.0))).collect();
    let (p, m) = (upper(&pos), upper(&neg));
    p.iter().zip(&m).map(|(p, m)| std::array::from_fn(|a| if p[a] >= m[a] { p[a] } else { -m[a] })).collect()
}

/// The rod rule: the centre-line distance [mm] each rod approaching the lip at v [mm/s] must keep (before its
/// margin): static + min(tau (v - vcap), cap), per rod (rod 5 has its own values in the shipped file).
pub fn rod_requirement(cfg: &PredictiveConfig, v: &Q6) -> Q6 {
    std::array::from_fn(|i| cfg.rod_static_mm[i] + (cfg.rod_tau_s[i] * (v[i] - cfg.rod_vcap_mm_s[i]).max(0.0)).min(cfg.rod_cap_mm[i]))
}

/// The gate's slack of a candidate: the smallest of its target, predicted head and predicted rod terms. NaN (unknown)
/// when one of them is.
pub fn gate_slack(target: f64, head: f64, rod: f64) -> f64 {
    npmin([target, head, rod])
}

/// Ticks of the slow-contact window (`slow_window_s` at `rate_hz`, at least one).
pub fn slow_ticks(cfg: &PredictiveConfig) -> usize {
    ((cfg.slow_window_s * cfg.rate_hz).round() as usize).max(1)
}

/// Closing speed [mm/s] of a sequence of request head gaps at sample k, over the `n` ticks of `dt` before it; None
/// before a whole window (one tick alone is too noisy: mini-deep-sleep's first one reads 25 mm/s, its windows 12 at
/// most). A NaN gap gives a NaN speed (counted as fast).
fn closing_speed(g: &[f64], k: usize, n: usize, dt: f64) -> Option<f64> {
    (k >= n).then(|| (g[k - n] - g[k]) / (n as f64 * dt))
}

/// Whether sample k of a request's head gaps is a slow one: outside the band, or closing at `slow_mm_s` or less.
fn slow_sample(cfg: &PredictiveConfig, g: &[f64], k: usize) -> bool {
    !(g[k] < cfg.slow_band_mm) || closing_speed(g, k, slow_ticks(cfg), 1.0 / cfg.rate_hz).is_none_or(|v| v <= cfg.slow_mm_s)
}

/// Slow contact, whole move known (#44): the request's head gap [mm, one per tick at `rate_hz`] comes within the
/// target margin, and closes at `slow_mm_s` or less over every window of `slow_window_s` that ends below
/// `slow_band_mm`, entry into the band included (the first frames, before a whole window, are not judged). Such a
/// move rests on the shell (the gentle-approach rule) instead of being held at the margins.
pub fn slow_contact(cfg: &PredictiveConfig, gaps: &[f64]) -> bool {
    gaps.iter().any(|g| *g < cfg.head_target_mm) && (0..gaps.len()).all(|k| slow_sample(cfg, gaps, k))
}

/// The way out of a hold (#99) and of an unknown prediction (#95): after this time held, at these speeds.
const WAY_OUT_AFTER_S: f64 = 0.2;
const WAY_OUT_MM_S: f64 = 50.0;
const WAY_OUT_DEG_S: f64 = 50.0;
/// The shares of a full step tried in turn.
const WAY_OUT_PARTS: [f64; 2] = [1.0, 0.25];
/// The axes (x, y, z, roll, pitch, yaw) that a step brings nearer to neutral: all of them, then a set that can go round what stops the
/// head.
const WAY_OUT_AXES: [&[usize]; 10] = [&[0, 1, 2, 3, 4, 5], &[0, 1], &[3, 4, 5], &[2], &[0, 1, 2], &[0], &[1], &[3], &[4], &[5]];
/// How much lower than at its best the predicted rod distance may go: the distance to the rim has bumps of 0.1 to 0.2 mm.
const WAY_OUT_DIP_MM: f64 = 0.3;
/// Rod distance [mm] that a request keeps, itself and on the straight way to neutral, for the head to leave a hold.
const WAY_OUT_CLEAR_MM: f64 = 3.0;

/// Live: the smallest `Kin::side` of a pose sent. At 0, two poses of the head fit the same motor angles, and past it a start
/// from the motors can take the other one (#104). The library moves go down to 0.04.
const SIDE_MIN: f64 = 0.02;

/// Steps of the projection of a request on the depth limit.
const DEPTH_ITERS: usize = 8;

const NEUTRAL: M4 = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]];

/// A live hold is reported with its reason once the head has stayed this long within this much [mm, degrees], short of the
/// request.
const HOLD_REPORT_S: f64 = 0.5;
const STILL: f64 = 1.0;

/// The largest difference [rad] of `CausalState::yaw_off`: a change of the tilt gives up to 4 degrees. A larger one is an output that
/// has not yet followed its request, and the body must not turn for it.
const YAW_OFF: f64 = 5.0 * PI / 180.0;

/// Whether two poses are within `d` mm and degrees.
fn within(a: &M4, b: &M4, d: f64) -> bool {
    let (dl, da) = pose_delta(a, b);
    dl * 1e3 <= d && da.to_degrees() <= d
}

/// Whether the gate accepts a candidate's slack against the floor: an unknown one (NaN) never, whatever the floor.
pub fn gate_accepts(slack: f64, floor: f64) -> bool {
    slack >= floor
}

/// The floor from the previous output's slack: that slack when it is negative, else 0. An unknown one (NaN) is no floor.
fn floor_of(prev: f64) -> f64 {
    if prev < 0.0 {
        prev
    } else {
        0.0
    }
}

/// The slack each check of a candidate must reach: 0, or the previous output's own value when that is negative.
#[derive(Clone, Copy)]
struct Floor {
    target: f64,
    head: f64,
    rod: f64,
}

impl Floor {
    /// One floor for the three checks (the reference).
    fn single(prev: &Ev) -> Floor {
        let f = floor_of(prev.slack);
        Floor { target: f, head: f, rod: f }
    }

    /// One floor per check: a rod inside its margin does not let the head into its own (#20).
    fn per_check(prev: &Ev, head_target_mm: f64) -> Floor {
        Floor { target: floor_of(prev.head - head_target_mm), head: floor_of(prev.pred_head), rod: floor_of(prev.pred_rod) }
    }

    fn min(&self) -> f64 {
        pymin(pymin(self.target, self.head), self.rod)
    }

    fn accepts(&self, e: &Ev, head_target_mm: f64) -> bool {
        gate_accepts(e.slack, self.min())
            && gate_accepts(e.head - head_target_mm, self.target)
            && gate_accepts(e.pred_head, self.head)
            && gate_accepts(e.pred_rod, self.rod)
    }
}

/// Ticks past the horizon `h` where the head channel is also predicted (reference tail_ticks).
pub fn tail_ticks(cfg: &PredictiveConfig, h: usize) -> Vec<usize> {
    if !(cfg.tail_step_s > 0.0) {
        return vec![];
    }
    let step = ((cfg.tail_step_s * cfg.rate_hz).round_ties_even() as usize).max(1);
    let end = (cfg.tail_s * cfg.rate_hz).round_ties_even() as usize;
    (h + step..=end).step_by(step).collect()
}

impl PredictiveFilter {
    /// Predictive clearance on a geometry profile (`pollen-fine` in the package) and Pollen's data.
    pub fn build(assets: &Assets, profile: &Profile, cfg: PredictiveConfig) -> Result<PredictiveFilter, String> {
        cfg.validate()?;
        Self::from_core(assets, profile.core()?, cfg, profile.head_radius_mm)
    }

    /// Build a filter with fresh query state from a core and head radius of the same profile.
    pub fn build_from_core(assets: &Assets, core: &Core, cfg: PredictiveConfig, head_radius_mm: f64) -> Result<Self, String> {
        cfg.validate()?;
        Self::from_core(assets, core.clone(), cfg, head_radius_mm)
    }

    fn from_core(assets: &Assets, core: Core, cfg: PredictiveConfig, head_radius_mm: f64) -> Result<Self, String> {
        let band = assets.lip_table()?;
        let lip = RodLip::new((*band).clone(), assets.rod_geometry()?, crate::assets::inv4(&crate::assets::T_BD0), crate::assets::HEAD_Z_OFFSET);
        Ok(Self::new(core, assets.kinematics()?, lip, cfg, head_radius_mm))
    }

    pub fn new(core: Core, kin: KinParams, lip: RodLip, cfg: PredictiveConfig, head_r_mm: f64) -> Self {
        let dt = 1.0 / cfg.rate_hz;
        let h = ((cfg.horizon_s * cfg.rate_hz).round_ties_even() as usize).max(1);
        let rod_w = ((cfg.rod_window_s * cfg.rate_hz).round_ties_even() as usize).max(1);
        let head_w = ((cfg.head_window_s * cfg.rate_hz).round_ties_even() as usize).max(1);
        let fik = FastIk::new(&kin);
        let spheres = lip.spheres();
        let need_max = (0..6).map(|i| cfg.rod_static_mm[i] + pymax(cfg.rod_cap_mm[i], lip.ends.shaft_r * 1e3) + cfg.rod_margin_mm[i]).fold(0.0, f64::max);
        let far_mm = need_max.max(ROD_SPEED_BAND_MM) + 3.0;
        let rule = HeadRule::new(&cfg);
        let nm = NeedMap::new(&rule, core.piece_azimuths());
        let depth = DepthRule::new(&cfg);
        let sat = cfg.saturate_targets;
        PredictiveFilter {
            core,
            fik,
            early_floor: None,
            spheres,
            far_mm,
            jac: None,
            memo: vec![],
            kin: Kin::new(kin),
            lip,
            track: Tracking::new(cfg.track_model.clone(), dt, cfg.memory_s, h, tail_ticks(&cfg, h), sat),
            track_rods: Tracking::new(cfg.track_model_rods.clone(), dt, cfg.memory_s, h, vec![], sat),
            cfg,
            head_r_mm,
            rod_w,
            head_w,
            rule,
            nm,
            depth,
            rod_hist: vec![],
            head_hist: vec![],
            fk_failures: 0,
            fk_calls: 0,
            exact_requests: 0,
            rods_first: true,
            seed_unchecked: false,
            stage1_calls: 0,
            stage1_accepts: 0,
            rod_s1_calls: 0,
            rod_s1_settled: 0,
            armed: false,
            t0: Instant::now(),
            limit: None,
            budget_hit: false,
            fast: false,
            unknown_ends: false,
            side_min: SIDE_MIN,
            cs: CausalState::default(),
            latched: false,
            failures: 0,
            consecutive: 0,
            last: None,
            shaped: vec![],
            shape_log: vec![],
        }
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
                None => crate::Contact::bound(f64::NAN),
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

    /// Regional slack at speed v and its active contact, exact, best-first on the per-piece stage-1 bounds
    /// (causal mode with the cascade): the narrow phase runs only on pieces whose bound (distance bound minus the
    /// largest requirement their witness can have minus the margin) is below the best slack found. Same value as
    /// `regional`.
    fn regional_fast(&mut self, t: &M4, v: f64) -> R<(f64, Option<crate::Contact>)> {
        self.check()?;
        self.exact_requests += 1;
        let (nm, rule) = (&self.nm, &self.rule);
        let mg = rule.margin;
        let r = self.core.best_contact(t, |i, lb, dabs| lb - nm.piece(i, dabs, v) - mg, |c| (c.signed_mm - rule.need(azimuth(&c.witness_head), v)) - mg);
        Ok(match r {
            Some((s, c)) => (s, Some(c)),
            None => (f64::INFINITY, None),
        })
    }

    /// The tightest stage-1 bound of the regional slack of a body pose at speed v (every piece; conservativeness
    /// checks).
    pub fn regional_lower_bound(&self, t: &M4, v: f64) -> f64 {
        let mut lb = f64::INFINITY;
        self.core.for_each_piece_bound(t, f64::INFINITY, |i, l, dabs| {
            lb = lb.min(l - self.nm.piece(i, Some(dabs), v) - self.rule.margin);
            true
        });
        lb
    }

    #[doc(hidden)]
    pub fn debug_piece_bounds(&self, t: &M4, v: f64) -> Vec<(usize, f64, f64, f64)> {
        let mut out = vec![];
        self.core.for_each_piece_bound(t, f64::INFINITY, |i, l, dabs| {
            out.push((i, l, dabs, self.nm.piece(i, Some(dabs), v)));
            true
        });
        out
    }

    /// Stage 1 for the regional slack at speed v (causal mode only): `Some(lower bound)` of the regional slack
    /// when it reaches `need` [mm, slack units].
    fn regional_bound(&mut self, t: &M4, v: f64, need: f64) -> R<Option<f64>> {
        if !(self.fast && self.cfg.cascade) {
            return Ok(None);
        }
        self.check()?;
        self.stage1_calls += 1;
        let (g, mg) = (self.nm.global(v), self.rule.margin);
        let far = need + g + mg; // a piece at least this far has a slack >= need
        let mut lb = far - g - mg;
        let mut ok = true;
        let this = &*self;
        this.core.for_each_piece_bound(t, far, |i, l, dabs| {
            let s = l - this.nm.piece(i, Some(dabs), v) - mg;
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

    /// Minimum head distance, exact (best-first narrow phase), or (causal mode) `far` with a lower bound >= `far_mm`
    /// when stage 1 shows the distance is at least `far_mm`.
    fn head_min(&mut self, t: &M4, far_mm: f64) -> R<HeadMin> {
        if let Some(lb) = self.head_bound(t, far_mm)? {
            return Ok(HeadMin::Far(lb));
        }
        Ok(HeadMin::Exact(self.contact(t)?.signed_mm))
    }

    /// The contact, or (causal mode) a lower bound of its distance with no witness when the bound reaches
    /// `need_mm`: the callers compare the distance with thresholds at or below `need_mm` only.
    fn contact_or_bound(&mut self, t: &M4, need_mm: f64) -> R<crate::Contact> {
        if let Some(lb) = self.head_bound(t, need_mm)? {
            return Ok(crate::Contact::bound(lb));
        }
        self.contact(t)
    }

    /// Head distance [mm] from which stage 1 settles a target query (slack cascade_band_mm).
    fn report_mm(&self) -> f64 {
        self.cfg.head_target_mm + self.cfg.cascade_band_mm.max(0.0)
    }

    /// (clearance [mm], witness azimuth [deg]) of the head pieces within the requirement's spread at speed v of
    /// the minimum (reference head_pieces; full mode).
    fn head_pieces(&mut self, t: &M4, v: f64) -> R<Vec<(f64, f64)>> {
        self.check()?;
        self.exact_requests += 1;
        let spread = self.rule.spread(v);
        Ok(self.core.contacts_body(t, spread).iter().map(|c| (c.signed_mm, azimuth(&c.witness_head))).collect())
    }

    /// (min clearance, slack = min over the pieces of clearance - need [- head_margin_mm], azimuth of the worst
    /// piece) (reference head_slack).
    pub fn head_slack(&self, pieces: &[(f64, f64)], v: f64, margin: bool) -> (f64, f64, f64) {
        if pieces.is_empty() {
            return (f64::INFINITY, f64::INFINITY, f64::NAN);
        }
        let mg = if margin { self.rule.margin } else { 0.0 };
        let mut mm = f64::INFINITY;
        let (mut best, mut az) = (f64::INFINITY, f64::NAN);
        for (k, (c, a)) in pieces.iter().enumerate() {
            let s = (c - self.rule.need(*a, v)) - mg;
            if k == 0 || s < best {
                best = s;
                az = *a;
            }
            mm = npmin([mm, *c]);
        }
        (mm, best, az)
    }

    /// (min head clearance, regional slack, azimuth) of a body pose for an approach speed v (reference regional).
    pub fn regional(&mut self, t: &M4, v: f64) -> R<(f64, f64, f64)> {
        if self.fast && self.cfg.cascade {
            let (s, c) = self.regional_fast(t, v)?;
            let az = c.map_or(f64::NAN, |c| azimuth(&c.witness_head));
            return Ok((f64::NAN, s, az));
        }
        let p = self.head_pieces(t, v)?;
        Ok(self.head_slack(&p, v, true))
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

    /// Whether the head can go to a pose with the motor angles `q`: within their limits and, live, short of the point where two
    /// assemblies of the platform meet, or no nearer to it than the last output (#104).
    fn can_have(&self, t: &M4, q: &Q6) -> bool {
        self.within6(q, self.cfg.limit_tol_rad) && (!self.fast || self.kin.side(t, q) >= self.side_min)
    }

    /// Body pose of six Stewart joints (Newton from each seed, IK round trip), reference fk6.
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

    /// The distance of each part of the rods (`RodV`).
    pub fn rod_centres(&mut self, t: &M4, q6: Option<Q6>) -> Option<RodV> {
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
    pub fn rod_stage1_check(&mut self, t: &M4, q6: Option<Q6>) -> Option<(RodV, RodV, RodV)> {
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
        self.rod_s1_calls += 12;
        self.lip.prepare(t, q, self.far_mm)
    }

    /// The rod test's value of rod `r` (as `rod_centres`).
    fn rod_resolve(&self, rq: &mut RodQ, r: usize) -> f64 {
        self.lip.resolve(rq, r, Some((&self.spheres, self.far_mm)))
    }

    /// Values of the parts of a prepared pose: the rod test's value where resolved, else the stage-1 lower bound.
    fn rod_values(&mut self, rq: &RodQ) -> RodV {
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

    /// The clearance each part needs at its approach speed, without `rod_margin_mm`: one rule for all the parts, and for the
    /// surface of a head end at least `rod_static_mm`, as it is metal and the rim is plastic (#117).
    pub fn rod_requirement(&self, v: &RodV) -> RodV {
        let at = |o: usize| rod_requirement(&self.cfg, &std::array::from_fn(|i| v[o + i]));
        let (line, end) = (at(0), at(6));
        std::array::from_fn(|i| if i < 6 { line[i] } else { pymax(end[i - 6], self.rod_static(i)) })
    }

    /// `rod_static_mm` for a part, whose distance counts one shaft radius more for a head end.
    fn rod_static(&self, i: usize) -> f64 {
        self.cfg.rod_static_mm[i % 6] + if i < 6 { 0.0 } else { self.shaft_mm() }
    }

    fn shaft_mm(&self) -> f64 {
        self.lip.ends.shaft_r * 1e3
    }

    fn rod_margin(&self) -> RodV {
        std::array::from_fn(|i| self.cfg.rod_margin_mm[i % 6])
    }

    /// The clearance each part needs at rest.
    fn rod_rest(&self) -> RodV {
        std::array::from_fn(|i| self.rod_static(i) + self.cfg.rod_margin_mm[i % 6])
    }

    /// The causal mode's regional slack at speed v (best-first on the stage-1 bounds), for the conservativeness and
    /// exactness checks: the same value as the reference `regional`.
    pub fn regional_cascade(&mut self, t: &M4, v: f64) -> f64 {
        let (fast, cascade) = (self.fast, self.cfg.cascade);
        (self.fast, self.cfg.cascade) = (true, true);
        let r = self.regional_fast(t, v).map(|x| x.0).unwrap_or(f64::NAN);
        (self.fast, self.cfg.cascade) = (fast, cascade);
        r
    }

    pub fn approach_speeds(&self, c: &[RodV]) -> Vec<RodV> {
        let rate = self.cfg.rate_hz;
        let n = c.len();
        let mut v = vec![[0.0; 12]; n];
        for i in 1..n {
            for r in 0..12 {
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
        // what the report takes off each distance: the effective radius for a centre line; for a head end, down to its surface
        let c = &self.cfg;
        let (back, side, sec, shaft) = (c.lip_back_mm, c.lip_side_mm, c.lip_back_sector_deg, self.shaft_mm());
        let radius = |i: usize, az: &Q6| if i >= 6 { shaft } else if az[i] >= sec.0 && az[i] <= sec.1 { back } else { side };
        if self.rod_s1() {
            // stage 1, lowest bound first: a part whose bound minus the largest lip radius is above the lowest
            // value found cannot set the minimum
            let mut rq = self.rod_prepare(t, q6);
            let low = |rq: &RodQ, i: usize| rq.lb[i] - if i < 6 { pymax(back, side) } else { shaft };
            let mut best = f64::INFINITY;
            loop {
                let mut pick: Option<usize> = None;
                for i in 0..12 {
                    if !rq.done[i] && !(low(&rq, i) > best) && pick.is_none_or(|p| !(low(&rq, i) >= low(&rq, p))) {
                        pick = Some(i);
                    }
                }
                let Some(i) = pick else { break };
                let cen = self.rod_resolve(&mut rq, i);
                best = pymin(best, cen - radius(i, &rq.az));
            }
            self.rod_values(&rq);
            return best;
        }
        let far = self.fast.then_some((&self.spheres[..], self.far_mm));
        let (cen, az) = self.lip.per_rod_bounded(t, q6, far);
        npmin((0..12).map(|i| cen[i] - radius(i, &az)))
    }

    /// Per rod, the distance [mm] from the surface of its head end (the stud and the socket) to the rim band.
    pub fn rod_ends(&mut self, t: &M4) -> Option<Q6> {
        let shaft = self.shaft_mm();
        self.rod_centres(t, None).map(|c| std::array::from_fn(|i| c[i + 6] - shaft))
    }

    /// How far the head ends of the rods are from the clearance they need at rest [mm], the lowest of the six: less than 0 is too
    /// close. For a slow contact, which makes no prediction: the head may rest on the shell, a rod's end may not (#117).
    fn end_room(&self, t: &M4, q6: &Q6) -> f64 {
        if !self.cfg.rods {
            return f64::INFINITY;
        }
        let (low, top, turn) = self.lip.frame(t, q6);
        let need = self.rod_rest();
        npmin((0..6).map(|r| {
            self.lip.one_end(r, &low[r], &top[r], &turn, Some((&self.spheres, self.far_mm))) - need[r + 6]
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
            SK::Predicted(v) => {
                if self.ik6(&t).is_none() {
                    return Ok(f64::NAN);
                }
                Ok(self.regional(&t, v)?.1)
            }
            SK::Rod(v) => {
                let (req, margin) = (self.rod_requirement(&v), self.rod_margin());
                if self.rod_s1() {
                    let Some(q) = self.ik6(&t) else { return Ok(f64::NAN) };
                    let mut rq = [self.rod_prepare(&t, &q)];
                    let comps: Vec<(usize, usize, f64)> = (0..12).map(|i| (0, i, req[i] + margin[i])).collect();
                    let m = self.rod_min(&mut rq, &comps);
                    self.rod_values(&rq[0]);
                    return Ok(m);
                }
                let Some(c) = self.rod_centres(&t, None) else { return Ok(f64::NAN) };
                Ok(npmin((0..12).map(|i| c[i] - (req[i] + margin[i]))))
            }
            SK::Depth => Ok(self.depth_slack(&t)?.0),
            SK::Gate(floor) => match self.evaluate(&t, hist, false)? {
                Some(e) => Ok(e.slack - pymax(floor, 0.0)),
                None => Ok(f64::NAN),
            },
        }
    }

    /// Weighted projection (reference FilterV2.correction).
    fn correction(&mut self, a: &Q6, kind: SK, hist: Option<&[Q6]>) -> R<Q6> {
        if self.fast && matches!(kind, SK::Target | SK::Predicted(_)) {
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

    /// The weighted projection for a pose in scaled axes (mm, deg): kind "target", "predicted" (the head's
    /// approach speed v[0]) or "rod" (the approach speeds `v`). Exposed for tests and diagnostics.
    pub fn correction_of(&mut self, x: &Q6, kind: &str, v: Q6) -> R<Q6> {
        let k = match kind {
            "target" => SK::Target,
            "predicted" => SK::Predicted(v[0]),
            "rod" => SK::Rod(std::array::from_fn(|i| v[i % 6])),
            _ => return Err(Abort::Error(format!("unknown kind {kind}"))),
        };
        self.correction(x, k, None)
    }

    fn ticks_of(&self, s: f64) -> i64 {
        (s * self.cfg.rate_hz).round_ties_even() as i64
    }

    /// Reference _taper.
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

    fn smooth(&self, env: &[Q6]) -> Vec<Q6> {
        smooth_envelope(env, self.cfg.shape_smooth_ticks)
    }

    // ---------------------------------------------------------------- candidate evaluation
    fn evaluate(&mut self, t: &M4, hist: Option<&[Q6]>, allowed: bool) -> R<Option<Ev>> {
        let Some(q) = self.ik6(t) else { return Ok(None) };
        if !self.can_have(t, &q) {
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
        let partial = |ph: f64, pr: f64, worst_pred, worst_rod, c0, head_c1| {
            let slack = gate_slack(st, ph, pr);
            Some(Ev { t: *t, q, head: c.signed_mm, head_w: c.witness_head, head_n: c.normal, rod, pred_head: ph, pred_rod: pr, slack, rod_c0: c0, head_c1, worst_pred, worst_rod })
        };
        if early.is_some_and(|f| st < f.target) {
            return Ok(partial(ph, pr, None, None, None, None));
        }
        // early mode: the rods first when they were the last component to reject a candidate, else after the
        // head poses; computed once either way
        let mut rods_done = None;
        if early.is_some() && self.rods_first && self.cfg.predict && !allowed && self.cfg.rods {
            if let Some(hist) = hist {
                let r = self.rod_predicted(hist, &q, t)?;
                if early.is_some_and(|f| !gate_accepts(r.0, f.rod)) {
                    return Ok(partial(ph, r.0, None, r.2, Some(r.1), None));
                }
                rods_done = Some(r);
            }
        }
        let mut h1 = None;
        if self.cfg.predict && !allowed {
            if let Some(hist) = hist {
                let (s, c1, w) = self.head_predicted(hist, &q, t, c.signed_mm, early.map(|f| f.head))?;
                (ph, h1, worst_pred) = (s, c1, w);
                if self.unknown_ends && ph.is_nan() {
                    return Ok(partial(ph, f64::NAN, worst_pred, None, Some([f64::INFINITY; 12]), h1));
                }
                if early.is_some_and(|f| !gate_accepts(ph, f.head)) {
                    self.rods_first = false;
                    return Ok(partial(ph, pr, worst_pred, None, None, h1));
                }
                if self.cfg.rods {
                    let (s, cc, w) = match rods_done {
                        Some(r) => r,
                        None => self.rod_predicted(hist, &q, t)?,
                    };
                    if early.is_some_and(|f| !gate_accepts(s, f.rod)) {
                        self.rods_first = true;
                    }
                    pr = s;
                    c0 = Some(cc);
                    worst_rod = w;
                }
            }
        }
        let slack = gate_slack(c.signed_mm - self.cfg.head_target_mm, ph, pr);
        Ok(Some(Ev { t: *t, q, head: c.signed_mm, head_w: c.witness_head, head_n: c.normal, rod, pred_head: ph, pred_rod: pr, slack, rod_c0: c0, head_c1: h1, worst_pred, worst_rod }))
    }

    /// Regional slack at speed v and the contact of the piece that sets it (reference regional, plus the active
    /// contact).
    fn regional_active(&mut self, t: &M4, v: f64) -> R<(f64, Option<crate::Contact>)> {
        if self.fast && self.cfg.cascade {
            return self.regional_fast(t, v);
        }
        self.check()?;
        self.exact_requests += 1;
        let cs = self.core.contacts_body(t, self.rule.spread(v));
        let mut best = (f64::INFINITY, None);
        for c in cs {
            let s = (c.signed_mm - self.rule.need(azimuth(&c.witness_head), v)) - self.rule.margin;
            if s < best.0 {
                best = (s, Some(c));
            }
        }
        Ok(best)
    }

    /// How far above the depth limit of a slow contact a pose is [mm], and the contact that sets it: the smallest over the
    /// pieces of gap - level(azimuth).
    fn depth_slack(&mut self, t: &M4) -> R<(f64, Option<crate::Contact>)> {
        self.check()?;
        let d = &self.depth;
        let r = self.core.best_contact(t, |_, lb, _| lb - d.top, |c| c.signed_mm - d.level(azimuth(&c.witness_head)));
        Ok(r.map_or((f64::INFINITY, None), |(s, c)| (s, Some(c))))
    }

    /// Whether the nearest contact of a request with the head gap `gap`, in the slow-contact band, is where there is no slow
    /// contact (`slow_none_deg`).
    fn at_front(&mut self, t: &M4, gap: f64) -> R<bool> {
        if !(gap < self.cfg.slow_band_mm) {
            return Ok(false);
        }
        let a = azimuth(&self.contact(t)?.witness_head);
        Ok(self.front(a))
    }

    fn front(&self, a: f64) -> bool {
        let (lo, hi) = self.cfg.slow_none_deg;
        pymod360(a - lo) <= hi - lo
    }

    /// Whether a pose with the head gap `gap` is at the depth limit or above it, less 1e-3 mm for the rounding.
    fn depth_ok(&mut self, t: &M4, gap: f64) -> R<bool> {
        Ok(gap >= self.depth.top || self.depth_slack(t)?.0 >= -1e-3)
    }

    /// Whether no contact beyond its depth limit at `b` is deeper than at `a`.
    fn lifts(&mut self, a: &M4, b: &M4) -> R<bool> {
        self.check()?;
        let (was, now) = (self.core.contacts_body(a, f64::INFINITY), self.core.contacts_body(b, f64::INFINITY));
        let before = |piece: i64| was.iter().find(|c| c.piece == piece).map_or(f64::INFINITY, |c| c.signed_mm);
        Ok(now.iter().all(|c| c.signed_mm >= self.depth.level(azimuth(&c.witness_head)) || c.signed_mm >= before(c.piece)))
    }

    /// Slow contact: where to go for a request `a` (scaled axes) with a head gap `gap`: the request, or the nearest pose at
    /// the depth limit when it is deeper, so that the head slides along the shell; and the head gap there.
    fn depth_goal(&mut self, a: &Q6, gap: f64) -> R<(Q6, f64)> {
        if !(gap < self.depth.top) || self.depth_slack(&unscale(a))?.0 >= 0.0 {
            return Ok((*a, gap));
        }
        let d = self.correction_from(a, SK::Depth, [0.0; 6])?;
        let goal = scaled(&self.reachable(&unscale(&add6(a, &d))));
        let gap = self.contact(&unscale(&goal))?.signed_mm;
        Ok((goal, gap))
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
            SK::Predicted(v) => self.regional_active(&t, v)?,
            SK::Depth => self.depth_slack(&t)?,
            _ => return Ok((f64::NAN, None)),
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
        // a depth is a limit, not a margin: nearly no overshoot, as it would be a jump when the request crosses it
        let (iters, overshoot) = if matches!(kind, SK::Depth) { (DEPTH_ITERS, 0.01) } else { (cfg.proj_iters, cfg.overshoot_mm) };
        let mut d = d0;
        for _ in 0..iters {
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
                d[i] += (-s + overshoot) * step[i] / gs;
            }
        }
        Ok(d)
    }

    /// One predicted head pose of a series (causal mode): its minimum distance as far as the approach speeds need
    /// it (exact below the speed band, else a bound above it), the approach speed at this sample, and the regional
    /// slack at that speed. `rf` = (lower bound of the distance [mm], pose) of the last pose bounded or queried: every
    /// head point moves at most dl + r * da, so a sequence of nearby poses chains the bound.
    fn head_tick_fast(&mut self, p: &M4, rf: &mut (f64, M4), sp: &mut Speeds, t: f64) -> R<(HeadMin, f64, f64)> {
        let band = self.rule.band;
        let (dl, da) = pose_delta(&rf.1, p);
        let lb_disp = rf.0 - (dl * 1e3 + self.head_r_mm * da);
        let c = if lb_disp.is_finite() && lb_disp >= band { HeadMin::Far(lb_disp) } else { self.head_min(p, band)? };
        let x = c.value();
        if x.is_finite() && !(x < lb_disp) {
            *rf = (x, *p);
        }
        sp.push(t, x, band);
        let v = sp.last(self.rule.window_s);
        let lb = if lb_disp > x { lb_disp } else { x };
        let s = self.head_slack_fast(p, lb, v)?;
        Ok((c, v, s))
    }

    /// Regional slack of a predicted pose at speed v (causal mode): a lower bound when one is >= 0 (from a lower
    /// bound `lb_c` [mm] of the distance) or when stage 1 settles it (>= cascade_band_mm), else exact.
    fn head_slack_fast(&mut self, p: &M4, lb_c: f64, v: f64) -> R<f64> {
        let lb = lb_c - self.nm.global(v) - self.rule.margin;
        if lb.is_finite() && lb >= 0.0 {
            return Ok(lb);
        }
        if let Some(s) = self.regional_bound(p, v, self.cfg.cascade_band_mm.max(0.0))? {
            return Ok(s);
        }
        Ok(self.regional(p, v)?.1)
    }

    /// The approach-speed series of the head channel, started with the history of the accepted outputs (their
    /// predicted minimum clearance at the next tick, at times ..., -dt, 0).
    fn head_series(&self) -> Speeds {
        let dt = self.dt();
        let past = &self.head_hist[self.head_hist.len().saturating_sub(self.head_w)..];
        let np = past.len() as i64;
        let mut sp = Speeds::default();
        for (i, c) in past.iter().enumerate() {
            sp.push((i as i64 - np + 1) as f64 * dt, *c, self.rule.band);
        }
        sp
    }

    /// Head channel of a candidate held (reference _head_predicted): (min regional slack over the predicted poses
    /// k+1..k+H, the tail ticks and the steady state (at rest), predicted minimum clearance at k+1, and in the causal
    /// mode the worst (slack, pose, approach speed)). The approach speed of each predicted tick comes from the
    /// predicted minimum clearances of the last ticks and of the ticks before it. An unsolved prediction is
    /// unknown: NaN. `c_t`: the candidate's own clearance (or a lower bound of it).
    #[allow(clippy::type_complexity)]
    fn head_predicted(&mut self, hist: &[Q6], q: &Q6, t: &M4, c_t: f64, early: Option<f64>) -> R<(f64, Option<f64>, Option<(f64, M4, f64)>)> {
        let preds = self.track.predict(hist, q);
        let js: Vec<usize> = (1..=self.track.h).chain(self.track.tail.iter().copied()).collect();
        let dt = self.dt();
        let band = self.rule.band;
        let mut sp = self.head_series();
        let n = preds.len();
        let mut p: Option<M4> = None;
        if !self.fast {
            // the reference arithmetic: every predicted pose first, then the speeds, then the slacks
            let mut pieces = Vec::with_capacity(n);
            for qp in &preds {
                p = self.fk6(qp, &[p, Some(*t)])?;
                match p {
                    Some(pp) => pieces.push(self.head_pieces(&pp, 1e3)?),
                    None => return Ok((f64::NAN, None, None)),
                }
            }
            let cmin: Vec<f64> = pieces.iter().map(|pc| pc.iter().map(|x| x.0).reduce(pymin).unwrap_or(1e3)).collect();
            let mut ph = f64::NAN;
            for j in 0..n - 1 {
                sp.push(js[j] as f64 * dt, cmin[j], band);
                let s = self.head_slack(&pieces[j], sp.last(self.rule.window_s), true).1;
                ph = if j == 0 { s } else { pymin(ph, s) };
            }
            ph = pymin(ph, self.head_slack(&pieces[n - 1], 0.0, true).1);
            return Ok((ph, Some(cmin[0]), None));
        }
        let mut rf = (c_t, *t);
        let (mut ph, mut worst, mut h1) = (f64::INFINITY, None::<(f64, M4, f64)>, None);
        for (j, qp) in preds.iter().enumerate() {
            p = self.fk6(qp, &[p, Some(*t)])?;
            let Some(pp) = p else { return Ok((f64::NAN, None, worst)) };
            let (s, v) = if j + 1 < n {
                let (c, v, s) = self.head_tick_fast(&pp, &mut rf, &mut sp, js[j] as f64 * dt)?;
                if j == 0 {
                    h1 = Some(c.value());
                }
                (s, v)
            } else {
                let (dl, da) = pose_delta(&rf.1, &pp);
                (self.head_slack_fast(&pp, rf.0 - (dl * 1e3 + self.head_r_mm * da), 0.0)?, 0.0)
            };
            if worst.is_none_or(|w| s < w.0) {
                worst = Some((s, pp, v));
            }
            ph = pymin(ph, s);
            if early.is_some_and(|f| ph < f) {
                return Ok((ph, h1, worst));
            }
        }
        Ok((ph, h1, worst))
    }

    /// (min over the horizon and the rods of c - requirement(v) - margin, per-rod c now), reference _rod_predicted.
    #[allow(clippy::type_complexity)]
    fn rod_predicted(&mut self, hist: &[Q6], q: &Q6, t: &M4) -> R<(f64, RodV, Option<(f64, M4, RodV)>)> {
        let seq = self.track_rods.predict_seq(hist, q);
        let h = self.track_rods.h;
        let mut cs: Vec<RodV> = vec![];
        let mut ps: Vec<Option<M4>> = vec![];
        let mut p: Option<M4> = None;
        let mut missing = false;
        let s1 = self.rod_s1();
        let mut rqs: Vec<Option<RodQ>> = vec![];
        for qp in &seq[..=h] {
            p = if self.unknown_ends && missing { None } else { self.fk6(qp, &[p, Some(*t)])? };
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
            cs.push(c.unwrap_or([f64::INFINITY; 12]));
        }
        let past: Vec<RodV> = self.rod_hist[self.rod_hist.len().saturating_sub(self.rod_w)..].to_vec();
        let (m, rest) = (self.rod_margin(), self.rod_rest());
        let mut steady: Option<(M4, RodQ)> = None;
        let mut pss_s1 = None;
        let v = if s1 {
            // rod stage 1. Resolved: every rod of the current tick's pose (kept in the rod history), every rod
            // that may be within the speed band (approach speeds), then, lowest bound first, every rod that may
            // reach the minimum slack. The others are strictly above it and outside the speed band: their bound
            // stands in for their value, the slack, the worst pose and the speeds are unchanged.
            let pss = if self.unknown_ends && missing { None } else { self.fk6(&seq[h + 1], &[p, Some(*t)])? };
            pss_s1 = Some(pss);
            for (j, rq) in rqs.iter_mut().enumerate() {
                if let Some(rq) = rq.as_mut() {
                    for r in 0..12 {
                        if j == 0 || !(rq.lb[r] >= ROD_SPEED_BAND_MM) {
                            self.lip.resolve(rq, r, Some((&self.spheres, self.far_mm)));
                        }
                    }
                }
            }
            let fill: Vec<RodV> = rqs.iter().map(|rq| rq.map_or([f64::INFINITY; 12], |rq| std::array::from_fn(|r| if rq.done[r] { rq.cen[r] } else { rq.lb[r] }))).collect();
            let v = self.speeds_after(&past, &fill);
            let mut all: Vec<RodQ> = vec![];
            let mut comps: Vec<(usize, usize, f64)> = vec![];
            for (j, rq) in rqs.iter().enumerate() {
                if let Some(rq) = rq {
                    let req = self.rod_requirement(&v[j]);
                    let k = all.len();
                    all.push(*rq);
                    comps.extend((0..12).map(|i| (k, i, req[i] + m[i])));
                }
            }
            if let Some(pp) = pss {
                let k = all.len();
                all.push(self.rod_prepare(&pp, &seq[h + 1]));
                comps.extend((0..12).map(|i| (k, i, rest[i])));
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
                    None => [f64::INFINITY; 12],
                });
            }
            v
        } else {
            self.speeds_after(&past, &cs)
        };
        let mut slack = npmin(cs.iter().zip(&v).flat_map(|(c, vv)| {
            let req = self.rod_requirement(vv);
            (0..12).map(move |i| c[i] - req[i] - m[i]).collect::<Vec<_>>()
        }));
        let mut worst = None;
        if self.fast {
            for (j, (c, vv)) in cs.iter().zip(&v).enumerate() {
                let req = self.rod_requirement(vv);
                let g = npmin((0..12).map(|i| c[i] - req[i] - m[i]));
                if let Some(pp) = ps[j] {
                    if worst.as_ref().is_none_or(|w: &(f64, M4, RodV)| g < w.0) {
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
                let g = npmin((0..12).map(|i| css[i] - rest[i]));
                if self.fast && worst.as_ref().is_none_or(|w: &(f64, M4, RodV)| g < w.0) {
                    worst = Some((g, pp, [0.0; 12]));
                }
                slack = pymin(slack, g);
            }
        }
        if missing || !steady_ok {
            slack = f64::NAN; // an unsolved prediction is unknown
        }
        Ok((slack, cs[0], worst))
    }

    /// Approach speeds of the rows `cs` following `past` (non-finite distances filled as in Python).
    fn speeds_after(&self, past: &[RodV], cs: &[RodV]) -> Vec<RodV> {
        let mut s: Vec<RodV> = past.iter().chain(cs.iter()).copied().collect();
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
        if let Some((tr, mm, rad)) = &caps.detour {
            let ((l0, a0), (l1, a1)) = (pose_delta(ta, tr), pose_delta(t, tr));
            if dl + l1 > l0 + mm || da + a1 > a0 + rad {
                return false;
            }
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
        // compared as a distance: a bound can be exactly `need`, and `need - target` rounds below the floor (#49)
        let need = cfg.head_target_mm + floor - tol;
        for i in 1..m {
            let ti = interpolate(&prev.t, &cand.t, i as f64 / m as f64);
            if self.contact_or_bound(&ti, need)?.signed_mm < need {
                return Ok(false);
            }
        }
        Ok(true)
    }

    fn gate_ok(&mut self, t: &M4, hist: &[Q6], prev: &Ev, floor: Floor) -> R<Option<Ev>> {
        self.early_floor = Some(floor);
        let e = self.evaluate(t, Some(hist), false);
        self.early_floor = None;
        let Some(e) = e? else { return Ok(None) };
        if !floor.accepts(&e, self.cfg.head_target_mm) || !self.segment_ok(prev, &e, floor.target)? {
            return Ok(None);
        }
        Ok(Some(e))
    }

    /// The per-tick gate (reference _tick). In the causal mode the projection gets part of the remaining
    /// budget, the bisection the rest; out of budget, the best accepted candidate or the last output is kept.
    /// `rh`: the request's head gap (`contact_or_bound(tr, report_mm())`, exact below the slow-contact band).
    #[allow(clippy::too_many_arguments)]
    fn tick(&mut self, prev: &Ev, td: &M4, tr: &M4, hist: &[Q6], allowed: bool, caps: &Caps, rh: f64) -> R<(Ev, &'static str)> {
        let td = if self.fast && !allowed { &self.reachable(td) } else { td };
        let (mut tc, limited) = self.rate_limit(&prev.t, td, caps);
        if self.fast && !allowed {
            let near = self.reachable(&tc);
            if near != tc {
                tc = self.rate_limit(&prev.t, &near, caps).0;
            }
        }
        if allowed {
            return match self.g6(prev, &tc, rh, caps) {
                Ok(e) => Ok((e, "allowed")),
                Err(Abort::Budget) => {
                    self.budget_hit = true;
                    Ok((*prev, "held"))
                }
                Err(e) => Err(e),
            };
        }
        let floor = if self.fast { Floor::per_check(prev, self.cfg.head_target_mm) } else { Floor::single(prev) };
        if self.fast && (self.cs.way_out.is_some() || self.cs.held > 0) {
            match self.way_out(prev, &tc, tr, rh, hist, caps) {
                Ok(Some(e)) => return Ok((e, "leaving")),
                Ok(None) => {}
                Err(Abort::Budget) => {
                    self.budget_hit = true;
                    return Ok((*prev, "held"));
                }
                Err(e) => return Err(e),
            }
        }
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
                match self.segment_ok(prev, &e, floor.target) {
                    Ok(true) if floor.accepts(&e, self.cfg.head_target_mm) => return Ok((e, if !limited { "ordinary" } else { "shaped" })),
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
        let d = match self.correction(&scaled(&tc), SK::Gate(floor.min()), Some(hist)) {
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
    /// `t`, or the farthest pose from neutral toward it that the head can take (joint limits). A correction can ask
    /// for more than the head can reach: every step toward it was then refused, and the head froze until the request
    /// came back.
    fn reachable(&mut self, t: &M4) -> M4 {
        let mut ok = |t: &M4| self.ik6(t).is_some_and(|q| self.can_have(t, &q));
        if !finite4(t) || ok(t) {
            return *t;
        }
        let (mut lo, mut hi) = (0.0, 1.0);
        for _ in 0..8 {
            let mid = 0.5 * (lo + hi);
            if ok(&interpolate(&NEUTRAL, t, mid)) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        interpolate(&NEUTRAL, t, lo)
    }

    /// Whether the straight way between two poses is clear: joint limits, the head at the target margin and the rods at
    /// `WAY_OUT_CLEAR_MM` or more.
    fn way_clear(&mut self, a: &M4, b: &M4) -> R<bool> {
        for i in 0..=8 {
            let t = interpolate(a, b, i as f64 / 8.0);
            let Some(q) = self.ik6(&t) else { return Ok(false) };
            if !self.can_have(&t, &q)
                || !self.rod_centres(&t, Some(q)).is_some_and(|c| npmin(c) >= WAY_OUT_CLEAR_MM)
                || !(self.contact_or_bound(&t, self.report_mm())?.signed_mm >= self.cfg.head_target_mm)
            {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// Held although the request is clear (#99): slow steps toward neutral (`leave_step`), until the straight way to the request
    /// is clear and the gate accepts a step on it, with nothing inside its margins. Only if the straight way from neutral to the
    /// request is clear, and once for each request: thus the head cannot come and go between the two. None: not in this case, no
    /// step found, or the way out is over.
    fn way_out(&mut self, prev: &Ev, tc: &M4, tr: &M4, rh: f64, hist: &[Q6], caps: &Caps) -> R<Option<Ev>> {
        if self.cs.way_out.is_none_or(|w| !within(&w.tr, tr, STILL)) {
            if self.cs.held < self.ticks_of(WAY_OUT_AFTER_S) as usize {
                return Ok(None);
            }
            let margin = self.cfg.head_target_mm;
            let clear = rh >= margin && self.can_rest(tr, rh)? && self.way_clear(&NEUTRAL, tr)?;
            self.cs.way_out = Some(WayOut { tr: *tr, clear, was: (npmin([prev.head, margin]), npmin([prev.rod, margin])), on: false, spent: false });
            self.cs.leave = None;
        }
        let mut w = self.cs.way_out.unwrap();
        // no step found: again after the same time, as the search costs more than a hold
        let again = self.cs.held > 0 && self.cs.held % self.ticks_of(WAY_OUT_AFTER_S).max(1) as usize == 0;
        if !(w.on || w.clear && !w.spent && again) {
            return Ok(None);
        }
        let done = self.way_clear(&prev.t, tr)? && self.evaluate(tc, Some(hist), false)?.is_some_and(|e| e.slack >= 0.0);
        if !w.on {
            self.cs.leave_failed = 0;
        }
        let step = if done { None } else { self.leave_step(prev, hist, caps, true)? };
        w.on = !done && self.cs.leave_failed < WAY_OUT_AXES.len() - 1;
        w.spent |= done;
        self.cs.way_out = Some(w);
        Ok(step)
    }

    /// A slow step toward neutral, on all axes or on some of them (`WAY_OUT_AXES`): none goes away from neutral. It is judged on
    /// the commanded pose: the joints stay in their limits, and the head gap and the rod distance do not go lower than before,
    /// or than the target margin when they are above it, less `floor_tol_mm`, at the step's end and on the way to it. "Before" is
    /// the best value since the start: the tolerance is given once, not at each step. With a `known` prediction, a distance
    /// predicted inside its margin does not go lower either, less the tolerance (`WAY_OUT_DIP_MM` for the rods).
    fn leave_step(&mut self, prev: &Ev, hist: &[Q6], caps: &Caps, known: bool) -> R<Option<Ev>> {
        let clear = self.cfg.head_target_mm;
        // a NaN (no distance) stays NaN and refuses every step
        let mut keep = [npmin([prev.head, clear]), npmin([prev.rod, clear]), pymin(prev.pred_head, 0.0), pymin(prev.pred_rod, 0.0)];
        if let Some(l) = self.cs.leave {
            keep = std::array::from_fn(|i| pymax(keep[i], l[i]));
        }
        self.cs.leave = Some(keep);
        let tol = self.cfg.floor_tol_mm;
        let was = if known { self.cs.way_out.map(|w| w.was) } else { None };
        let need = |keep: f64, now: f64, was: Option<f64>| pymax(keep - tol, was.map_or(f64::NEG_INFINITY, |w| pymin(w - tol, now)));
        let need = (need(keep[0], prev.head, was.map(|w| w.0)), need(keep[1], prev.rod, was.map(|w| w.1)));
        // all the axes, then one other set: the search is shared between ticks, as the time of a tick is limited. From an unknown
        // prediction, all the axes only: the request can be unsafe, and more steps would come and go more often
        let sets = [WAY_OUT_AXES[0], WAY_OUT_AXES[1 + self.cs.leave_failed % (WAY_OUT_AXES.len() - 1)]];
        for axes in &sets[..if known { 2 } else { 1 }] {
            for part in WAY_OUT_PARTS {
                let t = self.toward_neutral(&prev.t, axes, part, caps);
                if t == prev.t || !self.commanded_ok(&prev.t, &t, need)? {
                    continue;
                }
                if let Some(e) = self.evaluate(&t, Some(hist), false)? {
                    if !known || e.pred_head >= keep[2] - tol && e.pred_rod >= keep[3] - WAY_OUT_DIP_MM {
                        self.cs.leave_failed = 0;
                        return Ok(Some(e));
                    }
                }
            }
        }
        self.cs.leave_failed += 1;
        Ok(None)
    }

    /// A step from `t` toward neutral on some axes at `part` of the way-out speed, within the caps; `t` if it is there.
    fn toward_neutral(&self, t: &M4, axes: &[usize], part: f64, caps: &Caps) -> M4 {
        let mut x = xyzrpy(t);
        for i in axes {
            x[*i] = 0.0;
        }
        let to = if axes.len() == 6 { NEUTRAL } else { pose6(&x) };
        let (dl, da) = pose_delta(t, &to);
        let dt = self.dt();
        let whole = pymax(dl * 1e3 / (WAY_OUT_MM_S * dt), da.to_degrees() / (WAY_OUT_DEG_S * dt));
        if whole < 1e-3 {
            return *t;
        }
        self.rate_limit(t, &interpolate(t, &to, pymin(part / whole, 1.0)), &Caps { detour: None, ..*caps }).0
    }

    /// The last output has an unknown prediction, so that even holding it is not certified (#95). Known at rest, it passes
    /// with the motion that caused it: hold. Else leave, until the prediction is known: slow steps toward neutral, judged
    /// on the commanded pose alone. The joints stay in their limits, and the head gap and the rod distance do not go lower
    /// than before, or than the target margin when they are above it, less `floor_tol_mm`, at the step's end and on the
    /// way to it. "Before" is the best value since the start: the tolerance is given once, not at each step. No such
    /// step: hold.
    fn hold_unknown(&mut self, prev: &Ev, caps: &Caps) -> R<(Ev, &'static str)> {
        let hist = self.cs.hist.clone();
        let settled = hist.iter().all(|q| *q == prev.q);
        if self.cs.leave.is_some() || settled || self.at_rest(&prev.t)?.is_none_or(|e| e.unknown()) {
            if let Some(e) = self.leave_step(prev, &hist, caps, false)? {
                return Ok((e, "leaving"));
            }
        }
        if settled {
            return Ok((*prev, "held")); // the same prediction
        }
        Ok((self.evaluate(&prev.t, Some(&hist), false)?.unwrap_or(*prev), "held"))
    }

    /// Whether the commanded pose keeps its joint limits, the head gap `need.0` and the rod distance `need.1` [mm] at `b` and
    /// on the straight way from `a` to it, every `seg_step_mm`.
    fn commanded_ok(&mut self, a: &M4, b: &M4, need: (f64, f64)) -> R<bool> {
        let (dl, da) = pose_delta(a, b);
        let dd = dl * 1e3 + self.head_r_mm * da;
        let m = self.cfg.seg_max_samples.min(2usize.max((dd / self.cfg.seg_step_mm).ceil() as usize));
        for i in (1..=m).rev() {
            let t = if i == m { *b } else { interpolate(a, b, i as f64 / m as f64) };
            let Some(q) = self.ik6(&t) else { return Ok(false) };
            if !self.can_have(&t, &q)
                || !(self.rod_mm(&t, &q) >= need.1)
                || !(self.contact_or_bound(&t, self.report_mm())?.signed_mm >= need.0)
            {
                return Ok(false);
            }
        }
        Ok(true)
    }

    /// The gate's evaluation of the robot at rest on a pose. It leaves no trace: the next ticks start from the same caches.
    fn at_rest(&mut self, t: &M4) -> R<Option<Ev>> {
        let Some(q) = self.ik6(t) else { return Ok(None) };
        let past = (std::mem::take(&mut self.rod_hist), std::mem::take(&mut self.head_hist), self.jac, self.memo.clone());
        let ev = self.evaluate(t, Some(&vec![q; self.track.m]), false);
        (self.rod_hist, self.head_hist, self.jac, self.memo) = past;
        ev
    }

    /// Why the head is held on `acc` (see `PredictiveTick::hold`). `cut`: the gate ran out of budget.
    fn why_held(&mut self, acc: &Ev, tr: &M4, rh: f64, cut: bool) -> R<&'static str> {
        if cut {
            return Ok("budget");
        }
        if acc.unknown() {
            return Ok("unknown_prediction");
        }
        Ok(if self.can_rest(tr, rh)? { "blocked" } else { "request_unsafe" })
    }

    /// Whether the head could rest on the request `tr`, whose head gap is `rh`.
    fn can_rest(&mut self, tr: &M4, rh: f64) -> R<bool> {
        let rests = match self.cs.rests {
            Some((t, r)) if t == *tr => r,
            _ => rh >= self.cfg.head_target_mm && self.at_rest(tr)?.is_some_and(|e| e.slack >= 0.0),
        };
        self.cs.rests = Some((*tr, rests));
        Ok(rests)
    }

    fn tick_fast_slide(&mut self, prev: &Ev, tc: &M4, ev: Option<Ev>, hist: &[Q6], caps: &Caps, floor: Floor) -> R<(Ev, &'static str)> {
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
                {
                    let (_, p, v) = e.worst_pred.unwrap();
                    budget!(self.correction(&scaled(&p), SK::Predicted(v), None), [0.0; 6])
                }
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

    /// Slow contact: the gentle-approach rule (reference _g6), its approach capped at `slow_mm_s`, down to the depth limit
    /// (#92). `c_goal`: the head gap of the goal.
    fn g6(&mut self, prev: &Ev, tc: &M4, c_goal: f64, caps: &Caps) -> R<Ev> {
        let mut prev = *prev;
        if !prev.head_w.iter().all(|v| v.is_finite()) {
            // the previous output only has its cascade bound: the rule needs its exact distance and witness
            let c = self.contact(&prev.t)?;
            (prev.head, prev.head_w, prev.head_n) = (c.signed_mm, c.witness_head, c.normal);
        }
        let prev = &prev;
        let cfg = self.cfg.clone();
        let dt = self.dt();
        // beyond the depth limit (after a lift, or from a measured pose), no contact beyond it may go deeper; and the head
        // does not slide to the front inside the target margin, or goes no deeper there
        let front = |s: &Self, e: &Ev| e.head < s.cfg.head_target_mm && s.front(azimuth(&e.head_w));
        // a rod's head end does not come closer to the rim than it may at rest, or than it is (#117)
        let room = pymin(self.end_room(&prev.t, &prev.q), 0.0) - 1e-6;
        let deep = |s: &mut Self, e: &Ev| -> R<bool> {
            if front(s, e) && !(front(s, prev) && e.head >= prev.head) || !(s.end_room(&e.t, &e.q) >= room) {
                return Ok(true);
            }
            Ok(!s.depth_ok(&e.t, e.head)? && !s.lifts(&prev.t, &e.t)?)
        };
        let fine = |s: &mut Self, t: &M4| -> R<Option<Ev>> {
            let Some(e) = s.evaluate(t, None, true)? else { return Ok(None) };
            let (c0, c1) = (pymin(prev.head, prev.rod), pymin(e.head, e.rod));
            if c1 < c0 && c1 < cfg.g6_ref_mm {
                let v = pymin(pymax(cfg.g6_creep_mm_s, cfg.g6_rate_per_s * pymax(c0 - c_goal, 0.0)), cfg.slow_mm_s);
                if c0 - c1 > v * dt + 1e-9 {
                    return Ok(None);
                }
            }
            // sliding is limited while the head closes in or stays level, not while it lifts off
            if c1 <= c0 + 1e-3 && pymin(c0, c1) < cfg.g6_band_mm {
                let (p, n) = (prev.head_w, prev.head_n);
                let r = mm3(&rot(t), &tr3(&rot(&prev.t)));
                let dp = sub(&add(&mv3(&r, &sub(&p, &pos(&prev.t))), &pos(t)), &p);
                let tang = scale(&sub(&dp, &scale(&n, dot(&dp, &n))), 1e3);
                if norm(&tang) > cfg.g6_tangential_mm_s * dt + 1e-9 {
                    return Ok(None);
                }
            }
            Ok(if deep(s, &e)? { None } else { Some(e) })
        };
        if let Some(e) = fine(self, tc)? {
            return Ok(e);
        }
        let mut tc = *tc;
        let at_limit = match self.evaluate(&tc, None, true)? {
            Some(e) => deep(self, &e)?,
            None => false,
        };
        if at_limit {
            // slide along the limit
            let x = scaled(&tc);
            let d = self.correction_from(&x, SK::Depth, [0.0; 6])?;
            tc = self.rate_limit(&prev.t, &unscale(&add6(&x, &d)), caps).0;
            if let Some(e) = fine(self, &tc)? {
                return Ok(e);
            }
            if c_goal > prev.head {
                // the goal is higher: lift straight up. On the way out a contact can come to a region with a shallower limit,
                // and the limit alone could hold the head there for good
                for part in [1.0, 0.5, 0.25] {
                    let mut up = prev.t;
                    up[2][3] += part * 1e-3 * cfg.release_mm_s * dt;
                    let up = self.rate_limit(&prev.t, &up, caps).0;
                    if let Some(e) = self.evaluate(&up, None, true)? {
                        if self.lifts(&prev.t, &up)? && self.end_room(&e.t, &e.q) >= room {
                            return Ok(e);
                        }
                    }
                }
            }
        }
        let tc = &tc;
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
        match self.evaluate(&t, None, true)? {
            Some(e) if !deep(self, &e)? => Ok(e),
            _ => Ok(*prev),
        }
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

    /// The daemon limits the turn of the body to the head pose that it gets, not to the request (#41). A correction changes the
    /// tilt, and so the yaw that the daemon reads. The body yaw `by` of a request `tr` is turned to stay within
    /// `max_relative_yaw` of the output too, taking its yaw as far from the request's as on the last tick.
    fn keep_turn(&self, tr: &M4, by: f64) -> (M4, f64) {
        let h = body_to_world(tr, by);
        let (rel, max) = (by - daemon_yaw(&h) - self.cs.yaw_off, self.kin.p.max_relative_yaw);
        // more than the difference: the request itself is not within the limits, as it has no solution
        if !(rel.abs() > max + 1e-9) || rel.abs() > max + YAW_OFF + 1e-6 {
            return (*tr, by);
        }
        let by = by + rel.clamp(-max, max) - rel;
        (world_to_body(&h, by), by)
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

    /// The detour that a step may add to the way to the request (`Caps::detour`): straight away from the request, the head goes at
    /// most at the release speed, or `speed_factor` times as fast as the request moved in the last `speed_window_s`. A single
    /// jump of the request is not a speed: of two steps in a row, the smaller one counts.
    fn detour(&self, steps: &[(f64, f64)]) -> (f64, f64) {
        let c = &self.cfg;
        let dt = self.dt();
        let (mut mm, mut rad) = (c.release_mm_s * 1e-3 * dt, c.release_deg_s.to_radians() * dt);
        for w in steps.windows(2) {
            mm = pymax(mm, pymin(w[0].0, w[1].0) * c.speed_factor);
            rad = pymax(rad, pymin(w[0].1, w[1].1) * c.speed_factor);
        }
        (2.0 * mm, 2.0 * rad)
    }

    /// The tick's report; `rh`: the request's head gap, `contact_or_bound(tr, report_mm())`.
    #[allow(clippy::too_many_arguments)]
    fn final_tick(&mut self, acc: &Ev, cls: &'static str, tr: &M4, by: f64, by_send: f64, un: bool, cl: bool, rh: f64) -> R<PredictiveTick> {
        let wp = body_to_world(&acc.t, by);
        let (dl, da) = pose_delta(&acc.t, tr);
        let modified = dl > 1e-7 || da > 1e-7;
        let cls = if cls == "ordinary" && modified { "shaped" } else { cls };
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
        if acc.unknown() {
            flags |= flag::UNKNOWN_PREDICTION;
        }
        Ok(PredictiveTick {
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
            hold: None,
        })
    }

    /// A pose that `evaluate` refuses (out of reach or beyond the joint limits): its prediction is unknown.
    fn fallback_ev(&mut self, tr: &M4) -> R<Ev> {
        let c = self.contact(tr)?;
        let q = self.ik6(tr);
        let rod = q.map_or(f64::NAN, |q| self.rod_mm(tr, &q));
        let (q, nan) = (q.unwrap_or([f64::NAN; 6]), f64::NAN);
        Ok(Ev { t: *tr, q, head: c.signed_mm, head_w: c.witness_head, head_n: c.normal, rod, pred_head: nan, pred_rod: nan, slack: nan, rod_c0: None, head_c1: None, worst_pred: None, worst_rod: None })
    }

    /// First tick: no history yet (reference run, k = 0).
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

    /// Full mode, a first pose the gate does not accept (out of reach, beyond the joint limits or inside the margins):
    /// the farthest one it accepts, the robot at rest on it, from neutral toward `td` (#21). None when `td` is not
    /// finite or neutral is not accepted either.
    fn clear_seed(&mut self, td: &M4) -> R<Option<(Ev, Vec<Q6>)>> {
        if !finite4(td) {
            return Ok(None);
        }
        let (mut lo, mut hi, mut best) = (0.0, 1.0, None);
        for i in 0..=10 { // 10 halvings: within 0.1 % of the way
            let u = if i == 0 { 0.0 } else { 0.5 * (lo + hi) };
            let t = interpolate(&NEUTRAL, td, u);
            let ok = match self.ik6(&t) {
                Some(q) => {
                    let hist = vec![q; self.track.m];
                    self.evaluate(&t, Some(&hist), false)?.filter(|e| e.slack >= 0.0).map(|e| (e, hist))
                }
                None => None,
            };
            match ok {
                Some(x) => (lo, best) = (u, Some(x)),
                None if i == 0 => return Ok(None),
                None => hi = u,
            }
        }
        Ok(best)
    }

    // ---------------------------------------------------------------- full mode
    /// Predicted measured poses of a commanded sequence of body poses (reference predict_move).
    pub fn predict_move(&mut self, body_poses: &[M4]) -> R<PredMove> {
        let n = body_poses.len();
        let mut out = PredMove {
            head: vec![f64::NAN; n],
            azimuth: vec![f64::NAN; n],
            head_v: vec![0.0; n],
            head_rule: vec![f64::NAN; n],
            head_slack: vec![f64::NAN; n],
            rod_c: vec![[f64::NAN; 12]; n],
            rod_v: vec![[0.0; 12]; n],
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
        let y = self.track.lagged(&qs);
        let yr = self.track_rods.lagged(&qs);
        let mut pieces: Vec<Option<Vec<(f64, f64)>>> = vec![None; n];
        for k in 0..n {
            let seed = if k > 0 { out.poses[k - 1] } else { None };
            let f = self.fk6(&y[k], &[seed, Some(body_poses[k])])?;
            out.poses[k] = f;
            if let Some(ff) = f {
                let pc = self.head_pieces(&ff, 1e3)?;
                out.head[k] = pc.iter().map(|x| x.0).reduce(pymin).unwrap_or(f64::INFINITY);
                pieces[k] = Some(pc);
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
        let mut sp = Speeds::default();
        for k in 0..n {
            let h = out.head[k];
            sp.push(k as f64 / rate, if h.is_finite() { h } else { 1e3 }, self.rule.band);
            out.head_v[k] = sp.last(self.rule.window_s);
        }
        for k in 0..n {
            if let Some(pc) = &pieces[k] {
                let (_, r, az) = self.head_slack(pc, out.head_v[k], false);
                out.head_rule[k] = r;
                out.azimuth[k] = az;
                out.head_slack[k] = r - self.rule.margin;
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
            let filled: Vec<RodV> = out.rod_c.iter().map(|r| std::array::from_fn(|i| if r[i].is_nan() { fill } else { r[i] })).collect();
            out.rod_v = self.approach_speeds(&filled);
            let m = self.rod_margin();
            for k in 0..n {
                let req = self.rod_requirement(&out.rod_v[k]);
                out.rod_slack[k] = npmin((0..12).map(|i| out.rod_c[k][i] - req[i]));
                out.rod_gate[k] = npmin((0..12).map(|i| out.rod_c[k][i] - req[i] - m[i]));
            }
        }
        Ok(out)
    }

    /// The full mode on a whole requested move (reference FilterV2.run). Returns the ticks and the shaping time [s]. A slow
    /// contact (`slow_contact`, on the request's own head gaps) follows the gentle-approach rule on every tick, frame
    /// 0 included, and is flagged `allowed`; any other move gets the margins. `_tag` is not used (#44).
    pub fn run(&mut self, heads: &[M4], body_yaws: &[f64], _tag: Option<&str>) -> R<(Vec<PredictiveTick>, f64)> {
        self.shape_log.clear();
        self.armed = false;
        self.fast = false;
        self.limit = None;
        let cfg = self.cfg.clone();
        let n = heads.len();
        let t_shape = Instant::now();
        let mut last = None;
        let (mut req_t, mut req_by, mut req_send, mut flags) = (vec![], vec![], vec![], vec![]);
        let wr: Vec<M4> = heads.iter().map(orthonormalize).collect();
        for k in 0..n {
            let (turned, by) = self.kin.limit_turn(&wr[k], body_yaws[k], 0.0);
            let (tr, byr, bys, un, cl) = self.effective(&turned, by, &mut last);
            req_t.push(tr);
            req_by.push(byr);
            req_send.push(bys);
            flags.push((un, cl || turned != wr[k]));
        }
        // the request's head gaps: the decision, then the report of each tick (the same query)
        let gaps: Vec<f64> = req_t.iter().map(|t| self.contact(t).map(|c| c.signed_mm)).collect::<R<_>>()?;
        let mut allowed = slow_contact(&cfg, &gaps);
        for (t, g) in req_t.iter().zip(&gaps) {
            allowed = allowed && !self.at_front(t, *g)?;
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
        let mut goal_gap = gaps.clone();
        if allowed {
            for k in 0..n {
                (d[k], goal_gap[k]) = self.depth_goal(&a[k], gaps[k])?;
            }
        } else {
            let mut ct = vec![];
            for x in &a {
                ct.push(self.correction(x, SK::Target, None)?);
            }
            let env = self.smooth(&self.taper(&ct, 0));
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
                    let mut corr_r = vec![[0.0; 6]; n];
                    for &k in &bad_h {
                        // with the head's approach speed held
                        let c = self.correction(&scaled(&pred.poses[k].unwrap()), SK::Predicted(pred.head_v[k]), None)?;
                        corr[k] = add6(&corr[k], &c);
                    }
                    for &k in &bad_r {
                        let c = self.correction(&scaled(&pred.rod_poses[k].unwrap()), SK::Rod(pred.rod_v[k]), None)?;
                        corr_r[k] = add6(&corr_r[k], &c);
                    }
                    let env = if cfg.shape_smooth_ticks > 0 {
                        // the head envelope smoothed, the rods' as it is, per axis the larger
                        let (eh, er) = (self.smooth(&self.taper(&corr, LEAD)), self.taper(&corr_r, LEAD));
                        eh.iter().zip(&er).map(|(h, r)| std::array::from_fn(|i| if h[i].abs() >= r[i].abs() { h[i] } else { r[i] })).collect()
                    } else {
                        let both: Vec<Q6> = corr.iter().zip(&corr_r).map(|(h, r)| add6(h, r)).collect();
                        self.taper(&both, LEAD)
                    };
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
        self.head_hist.clear();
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
                    let (mut acc, mut h) = self.first(&td, &tr, allowed)?;
                    if !allowed && (self.seed_unchecked || !(acc.slack >= 0.0)) {
                        if let Some(s) = self.clear_seed(&td)? {
                            (acc, h) = s;
                        }
                    }
                    hist = h;
                    (acc, "ordinary")
                }
                Some((p, pby)) => {
                    let caps = Caps { mm: cap_mm, deg: cap_deg, w: wcaps, prev_world: body_to_world(&p.t, pby), by, detour: None };
                    self.tick(&p, &td, &td, &hist, allowed, &caps, goal_gap[k])?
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
            self.push_head_hist(&acc);
            prev = Some((acc, by));
            let mut t = self.final_tick(&acc, cls, &tr, by, by_send, flags[k].0, flags[k].1, gaps[k])?;
            if allowed {
                t.flags |= flag::ALLOWED;
            }
            t.cost_s = t0.elapsed().as_secs_f64();
            t.queries = self.queries() - q0;
            out.push(t);
        }
        Ok((out, shape_s))
    }

    // ---------------------------------------------------------------- causal mode
    fn push_head_hist(&mut self, acc: &Ev) {
        if let Some(c1) = acc.head_c1 {
            self.head_hist.push(c1);
            let l = self.head_hist.len();
            if l > self.head_w {
                self.head_hist.drain(..l - self.head_w);
            }
        }
    }

    /// Forget the causal state (history, corrections, the slow-contact history and its latch): the next step seeds
    /// from its request, and is not a slow contact. A failure latch stays (see `unlatch`).
    pub fn reset(&mut self) {
        self.cs = CausalState::default();
        self.rod_hist.clear();
        self.head_hist.clear();
        self.consecutive = 0;
    }

    /// Clear a latch (an explicit decision of the caller, after `latch_after` failures in a row) and reset.
    pub fn unlatch(&mut self) {
        self.latched = false;
        self.reset();
    }

    /// Whether an output was accepted since the last reset (the next step continues from it).
    pub fn has_output(&self) -> bool {
        self.cs.prev.is_some()
    }

    /// Reset and seed from a MEASURED head pose (world frame) and body yaw: the robot is there, so the next step
    /// continues from it (its lag history: that pose held; from inside the margins the slack may then only
    /// increase). The hold output, until a step is accepted, is that pose. Its head gap starts the slow-contact
    /// history: a request far from it is a fast approach.
    pub fn seed_measured(&mut self, pose: &M4, body_yaw: f64) -> Result<(), String> {
        self.reset();
        let h = orthonormalize(pose);
        let mut last = None;
        let (turned, by) = self.kin.limit_turn(&h, body_yaw, 0.0);
        let (tr, by) = if turned == h {
            let (tr, by, _, _, _) = self.effective(&h, by, &mut last);
            (tr, by)
        } else {
            (world_to_body(&h, by), by) // a head past 180 degrees: it is there
        };
        let q = self.ik6(&tr).ok_or("the measured pose is out of reach")?;
        let hist = vec![q; self.track.m];
        let ev = match self.evaluate(&tr, Some(&hist), false).map_err(|e| format!("{e:?}"))? {
            Some(e) => e,
            None => self.fallback_ev(&tr).map_err(|e| format!("{e:?}"))?,
        };
        self.push_head_hist(&ev);
        if let Some(c0) = ev.rod_c0 {
            self.rod_hist.push(c0);
        }
        // the measured pose starts the request's gap history, held over the window as the lag history is: a jump
        // from it into the shell is a fast approach
        self.cs.gaps = vec![ev.head; slow_ticks(&self.cfg) + 1];
        self.cs.slow = true;
        self.cs.last = last;
        self.cs.hist = hist;
        self.cs.prev = Some(ev);
        self.cs.prev_by = by;
        self.cs.last_out = Some((body_to_world(&tr, by), by));
        self.cs.last_by = body_yaw;
        Ok(())
    }

    /// The measured head pose to seed from, or None: see `Kin::measured_pose` (#101).
    pub fn measured_pose(&mut self, reported: &M4, body_yaw: f64, motors: Option<&Q6>) -> Option<M4> {
        self.kin.measured_pose(reported, body_yaw, motors)
    }

    /// A gap in the calls (IK not run meanwhile): the outputs carry on from the last one, but the request's own
    /// steps (the speed rule's reference) and its extrapolation restart, so the jump between the requests before
    /// and after the gap neither widens the rate limit nor is extrapolated.
    pub fn mark_gap(&mut self) {
        // slow contact: the last request's gap, held until now: a request that came nearer meanwhile was not seen to do it
        // slowly
        if let Some(g) = self.cs.gaps.last().copied() {
            self.cs.gaps = vec![g; slow_ticks(&self.cfg) + 1];
        }
        self.cs.steps.clear();
        self.cs.wsteps.clear();
        self.cs.req.clear();
        self.cs.last_tr = None;
        self.cs.last_h = None;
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

    /// The smoothed envelope at tick t (as `smooth` over the whole move): per axis and sign, the largest magnitude
    /// within shape_smooth_ticks of each tick, averaged over the same window.
    fn env_smooth(&self, entries: &[(i64, Q6)], t: i64) -> Q6 {
        let w = self.cfg.shape_smooth_ticks as i64;
        if w == 0 || entries.is_empty() {
            return self.env_at(entries, t);
        }
        let raw: Vec<Q6> = (t - 2 * w..=t + 2 * w).map(|u| self.env_at(entries, u)).collect();
        let mut out = [0.0; 6];
        for a in 0..6 {
            let up = |sgn: f64| {
                let mut s = 0.0;
                for j in 0..=(2 * w) as usize {
                    // dil at t - w + j: the largest magnitude within w of it
                    s += (j..=j + 2 * w as usize).map(|i| (sgn * raw[i][a]).max(0.0)).fold(0.0, f64::max);
                }
                s / (2 * w + 1) as f64
            };
            let (p, n) = (up(1.0), up(-1.0));
            out[a] = if p >= n { p } else { -n };
        }
        out
    }

    /// The causal shaping envelope at tick t: targets and predicted head poses smoothed, the rods' as they are, per
    /// axis the larger (the full mode's rule).
    fn env_total(&self, preview: &Option<(i64, Q6)>, t: i64) -> Q6 {
        let mut tg = self.cs.tgt.clone();
        if let Some(p) = preview {
            tg.push(*p);
        }
        let (eh, er) = (self.env_smooth(&self.cs.pred, t), self.env_at(&self.cs.pred_rod, t));
        let pred: Q6 = if self.cfg.shape_smooth_ticks > 0 {
            std::array::from_fn(|i| if eh[i].abs() >= er[i].abs() { eh[i] } else { er[i] })
        } else {
            add6(&eh, &er)
        };
        add6(&self.env_smooth(&tg, t), &pred)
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
        // the corrections of several ticks add up: they may level the head, not tip it to the other side of neutral.
        // Lower than LEVEL_ABOVE_MM the head may need that tilt to get clear (dying1; -16 to -25 mm all pass)
        const LEVEL_ABOVE_MM: f64 = -20.0;
        if a[2] > LEVEL_ABOVE_MM {
            for i in 3..5 {
                d0[i] = d0[i].clamp(a[i].min(0.0), a[i].max(0.0));
            }
        }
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
        let mut cs: Vec<RodV> = vec![];
        let mut heads: Vec<(f64, Option<M4>, f64)> = vec![];
        let mut sp = self.head_series();
        let dt = self.dt();
        let mut rposes: Vec<Option<M4>> = vec![];
        let s1 = self.rod_s1();
        let mut rqs: Vec<Option<RodQ>> = vec![];
        for j in 1..=hn {
            let y = self.track.statik(&self.track.at(&qall, m + j));
            p = self.fk6(&y, &[p, Some(dposes[j])])?;
            let (s, v) = match p {
                Some(pp) => {
                    let (_, v, s) = self.head_tick_fast(&pp, &mut rf, &mut sp, j as f64 * dt)?;
                    (s, v)
                }
                None => (f64::INFINITY, 0.0),
            };
            heads.push((s, p, v));
            if self.cfg.rods {
                let yr = self.track_rods.statik(&self.track_rods.at(&qall, m + j));
                pr = self.fk6(&yr, &[pr, Some(dposes[j])])?;
                if s1 {
                    rqs.push(pr.map(|pp| self.rod_prepare(&pp, &yr)));
                } else {
                    cs.push(pr.and_then(|pp| self.rod_centres(&pp, Some(yr))).unwrap_or([f64::INFINITY; 12]));
                }
                rposes.push(pr);
            }
        }
        let past: Vec<RodV> = self.rod_hist[self.rod_hist.len().saturating_sub(self.rod_w)..].to_vec();
        let v = if !self.cfg.rods {
            vec![]
        } else if s1 {
            // rod stage 1: only the sign of each pose's rod slack is used, and the speeds. Resolved: every rod
            // that may be within the speed band, then every rod whose bound does not clear its requirement.
            for rq in rqs.iter_mut().flatten() {
                for r in 0..12 {
                    if !(rq.lb[r] >= ROD_SPEED_BAND_MM) {
                        self.lip.resolve(rq, r, Some((&self.spheres, self.far_mm)));
                    }
                }
            }
            let fill: Vec<RodV> = rqs.iter().map(|rq| rq.map_or([f64::INFINITY; 12], |rq| std::array::from_fn(|r| if rq.done[r] { rq.cen[r] } else { rq.lb[r] }))).collect();
            let v = self.speeds_after(&past, &fill);
            let m = self.rod_margin();
            for (j, rq) in rqs.iter_mut().enumerate() {
                if let Some(rq) = rq.as_mut() {
                    let req = self.rod_requirement(&v[j]);
                    for r in 0..12 {
                        if !(rq.lb[r] - req[r] - m[r] >= 0.0) {
                            self.lip.resolve(rq, r, Some((&self.spheres, self.far_mm)));
                        }
                    }
                }
            }
            for rq in &rqs {
                cs.push(match rq {
                    Some(rq) => self.rod_values(rq),
                    None => [f64::INFINITY; 12],
                });
            }
            v
        } else {
            self.speeds_after(&past, &cs)
        };
        for j in 1..=hn {
            let centre = k + j as i64 - LEAD;
            let (hs, hp, hv) = heads[j - 1];
            let corr = if hs < 0.0 {
                Some((self.correction(&scaled(&hp.unwrap()), SK::Predicted(hv), None)?, true))
            } else if self.cfg.rods {
                let req = self.rod_requirement(&v[j - 1]);
                let m = self.rod_margin();
                let g = npmin((0..12).map(|i| cs[j - 1][i] - req[i] - m[i]));
                match rposes[j - 1] {
                    Some(rp) if g < 0.0 => Some((self.correction(&scaled(&rp), SK::Rod(v[j - 1]), None)?, false)),
                    _ => None,
                }
            } else {
                None
            };
            if let Some((c, head)) = corr {
                let list = if head { &mut self.cs.pred } else { &mut self.cs.pred_rod };
                match list.iter_mut().find(|e| e.0 == centre) {
                    Some(e) => e.1 = add6(&e.1, &c),
                    None => list.push((centre, c)),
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
            && !p.unknown()
            && cs.req.len() == 3
            && cs.req.iter().all(|r| *r == cs.req[0])
            && cs.hist.iter().all(|q| *q == p.q)
            && cs.tgt.is_empty()
            && cs.pred.is_empty()
            && p.rod_c0.is_none_or(|c| self.rod_hist.iter().all(|r| *r == c))
            && p.head_c1.is_none_or(|c| self.head_hist.len() == self.head_w && self.head_hist.iter().all(|r| *r == c))
            && cs.pred_rod.is_empty()
            && last.error.is_none()
            && last.flags & flag::BUDGET == 0
    }

    /// Slow contact, live (#44): adds the request's head gap of this tick and returns whether the tick follows the
    /// gentle-approach rule: once the request has come within the target margin, until it leaves the band, as the
    /// whole-move rule asks the move to come within it (a fast move's turning point just inside the band, fear1's at
    /// 5.4 mm, keeps its margins). A window that ends in the band and closes faster than `slow_mm_s` ends it until the
    /// request leaves the band: a fast approach keeps its margins through a reversal and through a stop, however long
    /// (#92). A request first seen in the band was not seen to come slowly: margins too, unless the head was measured
    /// (`seed_measured`): then the request's speed from there counts.
    fn slow_tick(&mut self, gap: f64) -> bool {
        let n = slow_ticks(&self.cfg);
        let dt = self.dt();
        let (band, slow) = (self.cfg.slow_band_mm, self.cfg.slow_mm_s);
        let g = &mut self.cs.gaps;
        g.push(gap);
        if g.len() > n + 1 {
            g.drain(..g.len() - n - 1);
        }
        if gap >= band {
            (self.cs.slow, self.cs.near) = (true, false);
            // lifting off: the gentle rule until the head itself is clear, as the margins' gate, which refuses any step
            // that lowers the clearance, could hold it on the shell for good
            return self.cs.last_allowed && self.cs.prev.as_ref().is_some_and(|p| p.head < self.cfg.head_target_mm);
        }
        if !(gap < band) {
            return false;
        }
        if gap < self.cfg.head_target_mm {
            self.cs.near = true;
        }
        // a gap of the window above the cascade's report band (13 mm) is a lower bound: the speed is then at least
        // (13 - 6) / 0.06 s, far above slow_mm_s, so the bound cannot hide a fast approach
        if self.cs.req_front || closing_speed(g, g.len() - 1, n, dt).is_some_and(|v| !(v <= slow)) {
            self.cs.slow = false;
        }
        self.cs.slow && self.cs.near && g.len() > n && self.cs.prev.is_some()
    }

    fn step_inner(&mut self, h: &M4, body_yaw: f64) -> R<PredictiveTick> {
        // the same request as the last tick: its head gap is known (no query)
        let cached = if self.cs.last_h == Some(*h) && self.cs.last_by == body_yaw { self.cs.req_gap } else { None };
        let mut decided = None;
        if let Some(g) = cached {
            let allowed = self.slow_tick(g);
            if self.steady(h, body_yaw, allowed) {
                let mut t = self.last.clone().unwrap();
                t.flags &= !(flag::RATE_LIMITED);
                self.cs.tick += 1;
                return Ok(t);
            }
            decided = Some(allowed);
        }
        self.side_min = self.cs.prev.map_or(SIDE_MIN, |p| pymin(SIDE_MIN, self.kin.side(&p.t, &p.q)));
        self.cs.last_by = body_yaw;
        let mut last = self.cs.last;
        let (turned, asked) = self.kin.limit_turn(h, body_yaw, self.cs.yaw_off);
        let (tr, by, _, un, cl) = self.effective(&turned, asked, &mut last);
        let cl = cl || turned != *h;
        self.cs.last = last;
        let (tr, by) = self.keep_turn(&tr, by);
        // the request's head gap (the tick's report, computed first): outside the filtering budget, as the report was
        let rh = match cached {
            Some(g) => g,
            None => {
                let outer = self.limit.take();
                let g = self.contact_or_bound(&tr, self.report_mm()).map(|c| c.signed_mm);
                self.limit = outer;
                g?
            }
        };
        self.cs.req_gap = Some(rh);
        if cached.is_none() {
            let outer = self.limit.take();
            let front = self.at_front(&tr, rh);
            self.limit = outer;
            self.cs.req_front = front?;
        }
        let allowed = match decided {
            Some(a) => a,
            None => self.slow_tick(rh),
        };
        self.cs.last_allowed = allowed;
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
        let (mm, rad) = self.detour(&steps);
        let detour = (!allowed).then_some((tr, mm, rad));
        let caps = self.cs.prev.map(|p| Caps { mm: cap_mm, deg: cap_deg, w: wcaps, prev_world: body_to_world(&p.t, self.cs.prev_by), by, detour });
        // the last output has an unknown prediction (#95): no candidate of the gate to try, hold or leave
        let mut left = None;
        if let (Some(p), Some(caps), false) = (self.cs.prev.filter(|p| p.unknown()), &caps, allowed) {
            self.unknown_ends = true;
            let r = self.hold_unknown(&p, caps);
            self.unknown_ends = false;
            left = Some(match r {
                Ok(x) => x,
                Err(Abort::Budget) => {
                    self.budget_hit = true;
                    (p, "held")
                }
                Err(e) => return Err(e),
            });
        }
        let ts = Instant::now();
        let qs0 = self.queries();
        // shaping, within its share of the budget
        let outer = self.limit;
        if let Some(l) = outer {
            let q = self.queries();
            self.limit = Some(q + ((l.saturating_sub(q)) as f64 * self.cfg.shape_share) as u64);
        }
        let mut goal_gap = rh;
        let d0 = if allowed {
            match self.depth_goal(&a, rh) {
                Ok((goal, gap)) => {
                    goal_gap = gap;
                    goal
                }
                Err(Abort::Budget) => a, // the gate keeps the limit
                Err(e) => return Err(e),
            }
        } else if left.is_some() {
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
        // the shaping out of its share of the budget is not the reason of a hold
        let shape_cut = left.is_none() && std::mem::take(&mut self.budget_hit);
        let (mut acc, cls) = match (left, self.cs.prev, caps) {
            (Some(l), ..) => l,
            (None, Some(p), Some(caps)) => {
                let hist = self.cs.hist.clone();
                self.tick(&p, &td, &tr, &hist, allowed, &caps, if allowed { goal_gap } else { rh })?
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
                    if allowed || acc.slack >= 0.0 {
                        break;
                    }
                    let ph = acc.worst_pred.map_or(f64::INFINITY, |w| w.0);
                    let pr = acc.worst_rod.map_or(f64::INFINITY, |w| w.0);
                    let d = if acc.head - self.cfg.head_target_mm <= ph.min(pr) {
                        self.correction(&scaled(&acc.t), SK::Target, None)?
                    } else if ph <= pr {
                        {
                        let (_, p, v) = acc.worst_pred.unwrap();
                        self.correction(&scaled(&p), SK::Predicted(v), None)?
                    }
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
                    if !(a2.slack > acc.slack || acc.unknown() && !a2.unknown()) {
                        break;
                    }
                    (acc, h) = (a2, h2);
                }
                if self.cfg.enforce && !allowed && !(acc.slack >= 0.0) {
                    // never accept a seed inside the margins, however many projections were tried
                    return Err(Abort::UnsafeSeed);
                }
                self.cs.hist = h;
                (acc, "ordinary")
            }
        };
        let gate_cut = self.budget_hit;
        self.budget_hit |= shape_cut;
        if cls == "held" && gate_cut && !allowed && self.cfg.predict && acc.pred_head == f64::INFINITY {
            // held right after a slow contact, and no budget left to predict it: not known, not clear
            (acc.pred_head, acc.pred_rod, acc.slack) = (f64::NAN, f64::NAN, f64::NAN);
        }
        if allowed || !acc.unknown() && cls != "leaving" {
            self.cs.leave = None;
        }
        // a hold forced by the budget keeps the last output as a whole: its pose and its yaw (the new request's
        // yaw has not been through a completed gate check)
        let by = if cls == "held" && self.budget_hit && self.cs.prev.is_some() { self.cs.prev_by } else { self.kin.short_of_behind(&acc.t, by) };
        // the body yaw of the check, which the daemon keeps (#41)
        let by_send = if (by - asked).abs() < 1e-9 { asked } else { by };
        self.cs.held = if cls == "held" { self.cs.held + 1 } else { 0 };
        self.cs.hist.remove(0);
        self.cs.hist.push(acc.q);
        if let Some(c0) = acc.rod_c0 {
            self.rod_hist.push(c0);
            let l = self.rod_hist.len();
            if l > self.rod_w {
                self.rod_hist.drain(..l - self.rod_w);
            }
        }
        self.push_head_hist(&acc);
        self.cs.prev = Some(acc);
        self.cs.prev_by = by;
        self.limit = None; // the report below (request clearances) is not part of the filtering work
        let pb = self.ticks_of(self.cfg.release_s);
        let k = self.cs.tick;
        // kept while they reach a tick still smoothed (release_s + 2 shape_smooth_ticks back)
        let keep = pb + 2 * self.cfg.shape_smooth_ticks as i64;
        self.cs.tgt.retain(|e| e.0 + keep >= k);
        self.cs.pred.retain(|e| e.0 + keep >= k);
        self.cs.pred_rod.retain(|e| e.0 + keep >= k);
        let mut t = self.final_tick(&acc, cls, &tr, by, by_send, un, cl, rh)?;
        self.cs.yaw_off = wrap_pi(daemon_yaw(&t.pose) - daemon_yaw(&body_to_world(&tr, by))).clamp(-YAW_OFF, YAW_OFF);
        t.shape_s = shape_s;
        t.shape_queries = shape_q;
        if allowed {
            t.flags |= flag::ALLOWED;
        }
        // still, whatever the class: at a margin the gate can accept the same pose again and again
        self.cs.still = match self.cs.still {
            Some((p, n)) if (t.modified || un) && within(&p, &acc.t, STILL) => Some((p, n + 1)),
            _ => Some((acc.t, 0)),
        };
        if self.cs.still.is_some_and(|(_, n)| n >= self.ticks_of(HOLD_REPORT_S)) {
            t.hold = Some(if un {
                "request_unsafe"
            } else if allowed && d0 != a {
                "depth_limit"
            } else if !allowed && !self.cs.slow && rh < self.cfg.head_target_mm && !acc.unknown() && !gate_cut {
                "no_slow_approach"
            } else {
                self.why_held(&acc, &tr, rh, gate_cut)?
            });
        }
        self.cs.last_out = Some((t.pose, t.body_yaw));
        self.cs.tick += 1;
        Ok(t)
    }

    fn hold_tick(&self, flags: u32, err: String, h: &M4, body_yaw: f64) -> PredictiveTick {
        // enforce: hold the last accepted output; with none (failed seed, or a failure right after a reset) the
        // request is never passed: the pose is NaN and flagged, and the caller keeps its previous command
        let (pose, by, ev, none) = match (self.cs.last_out, self.cs.prev) {
            (Some((p, b)), Some(e)) if self.cfg.enforce => (p, b, Some(e), false),
            _ if self.cfg.enforce => ([[f64::NAN; 4]; 4], f64::NAN, None, true),
            _ => (*h, body_yaw, None, false),
        };
        let nan = f64::NAN;
        PredictiveTick {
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
            hold: Some(match flags {
                f if f & flag::LATCHED != 0 => "latched",
                f if f & (flag::UNSAFE_SEED | flag::UNREACHABLE) != 0 => "request_unsafe",
                f if f & flag::BUDGET != 0 => "budget",
                _ => "error",
            }),
            flags: flags | if ev.is_some_and(|e| e.unknown()) { flag::UNKNOWN_PREDICTION } else { 0 } | flag::MODIFIED | if self.cfg.enforce { 0 } else { flag::LOG } | if none { flag::NO_SAFE_OUTPUT } else { 0 },
            error: Some(err),
        }
    }

    /// One causal tick: `(request world pose, body yaw, now) -> output`. Fail-safe: a deadline overrun, an
    /// error or a panic restores the state and holds the last accepted output (enforce) or passes the request
    /// through (log); `latch_after` failures in a row latch (hold until `reset`). `_tag` is not used (#44).
    pub fn step(&mut self, request: &M4, body_yaw: f64, _now: f64, _tag: Option<&str>) -> PredictiveTick {
        self.t0 = Instant::now();
        let q0 = self.queries();
        let h = if finite4(request) { orthonormalize(request) } else { *request };
        let mut out = if self.latched && self.cfg.enforce {
            // latched: hold until an explicit `unlatch` (a reset does not clear it); nothing to hold after a reset
            self.hold_tick(flag::LATCHED, "latched".into(), &h, body_yaw)
        } else if !finite4(&h) || !body_yaw.is_finite() {
            self.fail(flag::ERROR, "non-finite request".into(), &h, body_yaw)
        } else {
            let saved = (self.cs.clone(), self.rod_hist.clone(), self.head_hist.clone());
            self.armed = true;
            self.fast = self.cfg.skip_bound;
            // seeding (first tick after a reset) is not budgeted, as Target clearance's reset
            self.limit = if self.cs.prev.is_some() { self.cfg.max_queries.map(|m| q0 + m) } else { None };
            self.budget_hit = false;
            let r = catch_unwind(AssertUnwindSafe(|| self.step_inner(&h, body_yaw)));
            self.armed = false;
            self.fast = false;
            self.unknown_ends = false; // a panic can leave it set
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
                    (self.cs, self.rod_hist, self.head_hist) = saved;
                    self.consecutive = 0;
                    let mut t = self.hold_tick(flag::BUDGET, "budget".into(), &h, body_yaw);
                    t.error = None;
                    t
                }
                Ok(Err(Abort::UnsafeSeed)) if !late => {
                    (self.cs, self.rod_hist, self.head_hist) = saved;
                    self.consecutive = 0;
                    let mut t = self.hold_tick(flag::UNSAFE_SEED, "seed inside the margins".into(), &h, body_yaw);
                    t.error = None;
                    t
                }
                Ok(Err(Abort::Unreachable)) if !late => {
                    // unreachable request before any accepted output: nothing to send, not a failure (no
                    // latch); every tick seeds again until a request is checkable
                    (self.cs, self.rod_hist, self.head_hist) = saved;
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
                        Ok(Err(Abort::UnsafeSeed)) => (flag::UNSAFE_SEED, "seed inside the margins".to_string()),
                        Ok(Err(Abort::Error(e))) => (flag::ERROR, e),
                        Err(_) => (flag::ERROR, "panic".to_string()),
                    };
                    (self.cs, self.rod_hist, self.head_hist) = saved;
                    self.fail(f, e, &h, body_yaw)
                }
            }
        };
        out.cost_s = self.t0.elapsed().as_secs_f64();
        out.queries = self.queries() - q0;
        self.last = Some(out.clone());
        out
    }

    fn fail(&mut self, f: u32, e: String, h: &M4, body_yaw: f64) -> PredictiveTick {
        self.failures += 1;
        self.consecutive += 1;
        if self.consecutive >= self.cfg.latch_after {
            self.latched = true;
        }
        self.hold_tick(f, e, h, body_yaw)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rule() -> HeadRule {
        HeadRule::new(&PredictiveConfig::shipped().unwrap())
    }

    #[test]
    fn head_rule_per_region() {
        let r = rule();
        let c = PredictiveConfig::shipped().unwrap();
        for i in 0..8 {
            let (az, st) = c.head_static_mm[i];
            let (tau, cap) = (c.head_tau_s[i].1, c.head_cap_mm[i].1);
            for v in [0.0, 20.0, 25.0, 40.0, 100.0, 1000.0] {
                let want = st + cap.min(tau * (v - 25.0f64).max(0.0));
                assert!((r.need(az, v) - want).abs() < 1e-12, "az {az} v {v}: {} != {want}", r.need(az, v));
            }
        }
        // below the speed floor the rule is the static term; it grows with the speed, up to the cap
        assert_eq!(r.need(0.0, 25.0), 4.0);
        assert!((r.need(0.0, 75.0) - 7.0).abs() < 1e-12); // 4 + 0.06 s x 50 mm/s
        assert!((r.need(0.0, 500.0) - 10.0).abs() < 1e-12);
        // sector 225 (tau 0): static only, whatever the speed
        assert!((r.need(225.0, 500.0) - 3.98).abs() < 1e-12);
        // blended linearly within 7.5 degrees of a border: halfway at the border itself
        assert!((r.need(22.5, 0.0) - 3.25).abs() < 1e-12);
        assert!((r.need(15.0, 0.0) - 4.0).abs() < 1e-12 && (r.need(30.0, 0.0) - 2.5).abs() < 1e-12);
        // periodic
        assert!((r.need(-45.0, 60.0) - r.need(315.0, 60.0)).abs() < 1e-12);
    }

    #[test]
    fn the_depth_limit_has_no_step_between_regions() {
        let c = PredictiveConfig::shipped().unwrap();
        let d = DepthRule::new(&c);
        for (az, mm) in &c.slow_depth_mm {
            assert_eq!(d.level(*az), *mm);
        }
        assert_eq!(d.top, -2.0);
        assert!((0..3600).all(|k| (d.level(k as f64 * 0.1) - d.level(k as f64 * 0.1 + 0.1)).abs() < 0.031));
        assert_eq!(d.level(-45.0), d.level(315.0));
    }

    #[test]
    fn need_max_over_is_an_upper_bound_reached() {
        let r = rule();
        let mut worst_gap: f64 = 0.0;
        for (lo, hi) in [(0.0, 10.0), (10.0, 40.0), (100.0, 170.0), (300.0, 380.0), (-30.0, 30.0), (200.0, 240.0)] {
            for v in [0.0, 30.0, 50.0, 80.0, 150.0, 400.0] {
                let m = r.need_max_over(lo, hi, v);
                let mut best = f64::NEG_INFINITY;
                for k in 0..=2000 {
                    let a = lo + (hi - lo) * k as f64 / 2000.0;
                    let n = r.need(a, v);
                    assert!(n <= m, "need {n} > bound {m} at {a} v {v}");
                    best = best.max(n);
                }
                worst_gap = worst_gap.max(m - best);
            }
        }
        assert!(worst_gap < 1e-3, "the bound is exact up to the sampling: gap {worst_gap}");
    }

    #[test]
    fn head_spread_covers_the_requirement_range() {
        let r = rule();
        for v in [0.0, 60.0, 1e3] {
            let (lo, hi) = (0..3600).map(|k| r.need(k as f64 * 0.1, v)).fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), x| (a.min(x), b.max(x)));
            assert!(r.spread(v) >= hi - lo + 0.1 - 1e-9);
        }
    }

    #[test]
    fn approach_speeds_window_and_band() {
        // closing 2 mm per tick (100 mm/s) inside the 15 mm band, then held
        let mut s = Speeds::default();
        let c = [20.0, 14.0, 12.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0, 10.0];
        let mut v = vec![];
        for (k, x) in c.iter().enumerate() {
            s.push(k as f64 * 0.02, *x, 15.0);
            v.push(s.last(0.1));
        }
        // 20 -> 14 starts outside the band: not counted; 14 -> 12 and 12 -> 10 (samples 2, 3): 100 mm/s, kept over
        // the window (0.1 s back, both ends included: up to sample 8)
        assert!(v[0] == 0.0 && v[1] == 0.0);
        for k in 2..=8 {
            assert!((v[k] - 100.0).abs() < 1e-9, "{k}: {}", v[k]);
        }
        assert!(v[9] == 0.0);
        // receding: no approach speed
        let mut s = Speeds::default();
        s.push(0.0, 5.0, 15.0);
        s.push(0.02, 7.0, 15.0);
        assert_eq!(s.last(0.1), 0.0);
    }

    #[test]
    fn rod_rules_rod_five_has_its_own() {
        let c = PredictiveConfig::shipped().unwrap();
        let at = |v: f64| rod_requirement(&c, &[v; 6]);
        assert_eq!(at(0.0), [2.0; 6]); // the static margin
        let r = at(10.0); // rods 1-4, 6 tolerate 20 mm/s; rod 5 none (tau 0.25 s from 0)
        assert_eq!([r[0], r[1], r[2], r[3], r[5]], [2.0; 5]);
        assert!((r[4] - 4.5).abs() < 1e-12);
        let r = at(60.0);
        assert!((r[0] - 8.0).abs() < 1e-12 && (r[4] - 10.0).abs() < 1e-12); // 2 + 0.15 x 40; rod 5 capped at 2 + 8
        assert!(at(1000.0).iter().all(|x| (x - 10.0).abs() < 1e-12));
    }

    #[test]
    fn nan_never_passes_the_gate() {
        let nan = f64::NAN;
        // unknown stays unknown: not a depth
        assert!(gate_slack(1.0, nan, 2.0).is_nan() && gate_slack(nan, 1.0, 2.0).is_nan() && gate_slack(1.0, 2.0, nan).is_nan());
        assert_eq!(gate_slack(1.0, 0.5, 2.0), 0.5);
        for floor in [0.0, -1.0, -1e9, f64::NEG_INFINITY] {
            assert!(!gate_accepts(nan, floor) && !gate_accepts(gate_slack(5.0, nan, 5.0), floor));
        }
        assert!(gate_accepts(0.0, 0.0) && gate_accepts(-0.5, -1.0) && !gate_accepts(-1.5, -1.0));
    }

    fn ev(head: f64, pred_head: f64, pred_rod: f64) -> Ev {
        Ev {
            t: [[0.0; 4]; 4], q: [0.0; 6], head, head_w: [0.0; 3], head_n: [0.0; 3], rod: 0.0, pred_head, pred_rod,
            slack: gate_slack(head - 3.0, pred_head, pred_rod), rod_c0: None, head_c1: None, worst_pred: None, worst_rod: None,
        }
    }

    #[test]
    fn an_unknown_prediction_is_no_floor() {
        for (h, r) in [(f64::NAN, 1.0), (1.0, f64::NAN), (f64::NAN, f64::NAN)] {
            let prev = ev(10.0, h, r);
            assert!(prev.unknown());
            for f in [Floor::per_check(&prev, 3.0), Floor::single(&prev)] {
                assert!(f.min() == 0.0 && f.accepts(&ev(10.0, 0.0, 0.0), 3.0));
                assert!(!f.accepts(&ev(10.0, -0.1, 0.0), 3.0) && !f.accepts(&ev(10.0, 0.0, -0.1), 3.0) && !f.accepts(&prev, 3.0));
            }
        }
        // slow contact makes no prediction: that is not an unknown one
        assert!(!ev(1.0, f64::INFINITY, f64::INFINITY).unknown());
    }

    #[test]
    fn a_rod_inside_its_margin_does_not_relax_the_head() {
        let prev = ev(10.0, 0.7, -0.6);
        let f = Floor::per_check(&prev, 3.0);
        assert!(f.accepts(&ev(10.0, 0.0, -0.6), 3.0) && f.accepts(&ev(10.0, 0.1, -0.2), 3.0));
        assert!(!f.accepts(&ev(10.0, -0.5, -0.1), 3.0), "the head enters its margin");
        assert!(!f.accepts(&ev(2.9, 0.1, -0.1), 3.0), "the target enters its margin");
        assert!(!f.accepts(&ev(10.0, 0.1, -0.7), 3.0), "the rod goes deeper");
        assert!(!f.accepts(&ev(10.0, f64::NAN, 0.0), 3.0));
        assert!(Floor::single(&prev).accepts(&ev(10.0, -0.5, -0.1), 3.0), "the reference's single floor");
    }

    #[test]
    fn causal_memory_covers_the_response() {
        let c = PredictiveConfig::shipped().unwrap().causal();
        for m in [&c.track_model, &c.track_model_rods] {
            let n = (c.memory_s * c.rate_hz).round() as usize;
            let g = m.step_responses(1.0 / c.rate_hz, n + 50);
            let worst = g[n..].iter().flat_map(|r| (0..6).flat_map(move |i| (0..6).map(move |j| (r[i][j] - f64::from(u8::from(i == j))).abs()))).fold(0.0, f64::max);
            assert!(worst < 0.002, "{worst}: a target older than memory_s counts as reached");
        }
    }

    #[test]
    fn smoothing_is_a_smooth_upper_bound() {
        let mut env = vec![[0.0; 6]; 20];
        env[5][0] = 3.0;
        env[6][0] = 1.0;
        env[7][0] = 4.0;
        env[12][2] = -2.0;
        assert_eq!(smooth_envelope(&env, 0), env);
        let s = smooth_envelope(&env, 2);
        // reference _smooth, by hand: dilation over +-2, then the mean over +-2
        let dil: Vec<f64> = (0..20).map(|j: usize| (j.saturating_sub(2)..(j + 3).min(20)).map(|i| env[i][0]).fold(0.0, f64::max)).collect();
        for j in 0usize..20 {
            let w: Vec<f64> = (j.saturating_sub(2)..(j + 3).min(20)).map(|i| dil[i]).collect();
            assert!((s[j][0] - w.iter().sum::<f64>() / w.len() as f64).abs() < 1e-12);
            assert!(s[j][0] >= env[j][0] - 1e-12, "upper bound where the sign does not change");
        }
        assert!(s[12][2] <= -2.0 + 1e-12 && s[12][2] < 0.0 && s[10][2] < 0.0);
        assert!(s.iter().all(|r| r[1] == 0.0));
    }

    /// Request head gaps [mm] at `rate` Hz: from `from` to `to` at `v` mm/s, then held `hold` s.
    fn ramp(from: f64, to: f64, v: f64, hold: f64, rate: f64) -> Vec<f64> {
        let n = ((from - to).abs() / v * rate).round() as usize;
        (0..=n).map(|i| from + (to - from) * i as f64 / n as f64).chain(std::iter::repeat_n(to, (hold * rate) as usize)).collect()
    }

    #[test]
    fn slow_contact_is_a_speed_not_a_name() {
        let mut c = PredictiveConfig::shipped().unwrap();
        assert_eq!((c.slow_mm_s, c.slow_band_mm, c.slow_window_s, slow_ticks(&c)), (20.0, 6.0, 0.06, 3));
        assert!(slow_contact(&c, &ramp(12.0, -6.0, 16.0, 2.0, 50.0)), "waiting's speed");
        assert!(slow_contact(&c, &ramp(12.0, -6.0, 19.5, 2.0, 50.0)));
        assert!(!slow_contact(&c, &ramp(12.0, -6.0, 30.0, 2.0, 50.0)), "lonely1's speed");
        assert!(!slow_contact(&c, &ramp(12.0, 4.0, 5.0, 2.0, 50.0)), "never within the target margin");
        assert!(slow_contact(&c, &[-6.0; 100]), "resting from the start");
        // entry into the band counts: one jump from far away into contact, then still
        assert!(!slow_contact(&c, &[[30.0; 10].as_slice(), &[-6.0; 100]].concat()));
        // a fast approach that stops short of the band, then a slow one into it
        assert!(slow_contact(&c, &[ramp(40.0, 8.0, 200.0, 1.0, 50.0), ramp(8.0, -2.0, 10.0, 1.0, 50.0)].concat()));
        // a fast reversal inside the band: the approach that follows is fast
        let mut g = ramp(12.0, -2.0, 10.0, 0.0, 50.0);
        g.extend(ramp(-2.0, 5.0, 100.0, 0.0, 50.0).into_iter().skip(1));
        assert!(slow_contact(&c, &g), "moving away is never fast");
        g.extend(ramp(5.0, -2.0, 100.0, 0.0, 50.0).into_iter().skip(1));
        assert!(!slow_contact(&c, &g));
        // an unknown gap counts as fast for the window after it
        assert!(!slow_contact(&c, &[f64::NAN, -6.0, -6.0, -6.0]));
        // the window is a time: the same speeds at 100 Hz
        c.rate_hz = 100.0;
        assert_eq!(slow_ticks(&c), 6);
        assert!(slow_contact(&c, &ramp(12.0, -6.0, 16.0, 2.0, 100.0)));
        assert!(!slow_contact(&c, &ramp(12.0, -6.0, 30.0, 2.0, 100.0)));
    }
}
