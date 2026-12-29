//! Target clearance (targets only, any geometry profile; the study's `reachy_collision/filter.py`, ticket B2a, is the
//! reference).
//!
//! One call per tick: `TargetFilter::step(request, body_yaw, now)` returns the pose to send. The state (last
//! accepted output, deviation being released, latch) lives here. The semantics are the reference ones,
//! candidate by candidate (the study's docs/filter_b2a.md). Differences:
//!
//! * the margin is a constant (`margin_mm`); the Python `margin_map` hook has no native equivalent;
//! * a per-tick work budget (`max_queries` narrow-phase calls) and a deadline checked before every
//!   clearance query and kinematics call. Budget exhausted: the remaining candidates are skipped and the
//!   last accepted output is held (class "fallback", flag "budget"). Deadline overrun: the tick is a
//!   failure, the state is restored and the last accepted output is returned (flag "deadline"), never a
//!   pose that has not passed the gate;
//! * the IK/FK are Pollen's `reachy_mini_rust_kinematics` crate called directly (same code as the daemon).

use crate::geom::*;
use crate::{Contact, Core};
use reachy_mini_rust_kinematics::Kinematics;
use std::f64::consts::PI;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::time::Instant;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Cls {
    Ordinary,
    Releasing,
    Projecting,
    Penetrating,
    Fallback,
}

impl Cls {
    pub fn name(self) -> &'static str {
        match self {
            Cls::Ordinary => "ordinary",
            Cls::Releasing => "releasing",
            Cls::Projecting => "projecting",
            Cls::Penetrating => "penetrating",
            Cls::Fallback => "fallback",
        }
    }
}

pub mod flag {
    pub const MODIFIED: u32 = 1;
    pub const RATE_LIMITED: u32 = 2;
    pub const LIMIT_CLAMPED: u32 = 4;
    pub const UNREACHABLE: u32 = 8;
    pub const ALLOWED: u32 = 16;
    pub const DEADLINE: u32 = 32;
    pub const BUDGET: u32 = 64;
    pub const ERROR: u32 = 128;
    pub const LATCHED: u32 = 256;
    pub const LOG: u32 = 512;
    /// enforce mode, no accepted output to hold (failed seed, or a failure right after a reset): the returned
    /// pose is NaN and must not be sent; the caller keeps its previous command
    pub const NO_SAFE_OUTPUT: u32 = 1024;
    /// Predictive clearance, enforce: the seed is inside the margins (no output, the next request seeds again)
    pub const UNSAFE_SEED: u32 = 2048;
    /// Predictive clearance: the tracking model has no solution for the output (the predicted terms and the slack are
    /// NaN); live, the filter leaves such a pose (`leaving`)
    pub const UNKNOWN_PREDICTION: u32 = 4096;
    pub const NAMES: [(u32, &str); 13] = [
        (MODIFIED, "modified"),
        (RATE_LIMITED, "rate_limited"),
        (LIMIT_CLAMPED, "limit_clamped"),
        (UNREACHABLE, "unreachable"),
        (ALLOWED, "allowed"),
        (DEADLINE, "deadline"),
        (BUDGET, "budget"),
        (ERROR, "error"),
        (LATCHED, "latched"),
        (LOG, "log"),
        (NO_SAFE_OUTPUT, "no_safe_output"),
        (UNSAFE_SEED, "unsafe_seed"),
        (UNKNOWN_PREDICTION, "unknown_prediction"),
    ];
    pub fn names(f: u32) -> Vec<&'static str> {
        NAMES.iter().filter(|(b, _)| f & b != 0).map(|(_, n)| *n).collect()
    }
}

/// Target clearance's settings (the reference FilterConfig, minus its Python hooks).
#[derive(Clone, Debug)]
pub struct TargetConfig {
    pub margin_mm: f64,
    /// fixed tick rate for the per-tick limits; <= 0: use the interval between `now` values
    pub rate_hz: f64,
    pub max_speed_mm_s: f64,
    pub max_speed_deg_s: f64,
    pub max_body_yaw_deg_s: f64,
    pub release_mm_s: f64,
    pub release_deg_s: f64,
    pub release_min_scale: f64,
    pub release_slack_ref_mm: f64,
    pub grad_iters: usize,
    pub pinch_mm: f64,
    pub grad_overshoot_mm: f64,
    pub bisect_iters: usize,
    pub seg_step_mm: f64,
    pub seg_max_samples: usize,
    pub seg_tol_mm: f64,
    pub fk_tol_mm: f64,
    pub limit_tol_rad: f64,
    pub enforce: bool,
    pub deadline_s: Option<f64>,
    pub latch_after: u32,
    /// narrow-phase (GJK/EPA) calls allowed per tick for the candidate search, checked before each clearance
    /// query (a tick makes at most max_queries + 2 x pieces calls); None = unbounded
    pub max_queries: Option<u64>,
}

impl TargetConfig {
    /// Applies the keys of a JSON object (the reference FilterConfig's field names; `mode`: "enforce" | "log").
    pub fn apply(&mut self, m: &serde_json::Map<String, serde_json::Value>) -> Result<(), String> {
        let f = |v: &serde_json::Value, k: &str| v.as_f64().ok_or_else(|| format!("{k}: a number expected"));
        let u = |v: &serde_json::Value, k: &str| v.as_u64().ok_or_else(|| format!("{k}: an integer expected"));
        for (k, v) in m {
            let k = k.as_str();
            match k {
                "margin_mm" => self.margin_mm = f(v, k)?,
                "rate_hz" => self.rate_hz = f(v, k)?,
                "max_speed_mm_s" => self.max_speed_mm_s = f(v, k)?,
                "max_speed_deg_s" => self.max_speed_deg_s = f(v, k)?,
                "max_body_yaw_deg_s" => self.max_body_yaw_deg_s = f(v, k)?,
                "release_mm_s" => self.release_mm_s = f(v, k)?,
                "release_deg_s" => self.release_deg_s = f(v, k)?,
                "release_min_scale" => self.release_min_scale = f(v, k)?,
                "release_slack_ref_mm" => self.release_slack_ref_mm = f(v, k)?,
                "grad_iters" => self.grad_iters = u(v, k)? as usize,
                "pinch_mm" => self.pinch_mm = f(v, k)?,
                "grad_overshoot_mm" => self.grad_overshoot_mm = f(v, k)?,
                "bisect_iters" => self.bisect_iters = u(v, k)? as usize,
                "seg_step_mm" => self.seg_step_mm = f(v, k)?,
                "seg_max_samples" => self.seg_max_samples = u(v, k)? as usize,
                "seg_tol_mm" => self.seg_tol_mm = f(v, k)?,
                "fk_tol_mm" => self.fk_tol_mm = f(v, k)?,
                "limit_tol_rad" => self.limit_tol_rad = f(v, k)?,
                "mode" => {
                    self.enforce = match v.as_str() {
                        Some("enforce") => true,
                        Some("log") => false,
                        _ => return Err("mode must be 'enforce' or 'log'".into()),
                    }
                }
                "deadline_s" => self.deadline_s = if v.is_null() { None } else { Some(f(v, k)?) },
                "latch_after" => self.latch_after = u(v, k)? as u32,
                "max_queries" => self.max_queries = if v.is_null() { None } else { Some(u(v, k)?) },
                // the list of move names let down to the shell (0.1.0a1): no name is exempt any more (#44)
                "allow_tags" => {}
                _ => return Err(format!("unknown config key {k}")),
            }
        }
        if self.grad_iters > 64 || self.bisect_iters > 32 || self.seg_max_samples > 4096 {
            return Err("grad_iters <= 64, bisect_iters <= 32, seg_max_samples <= 4096".into());
        }
        Ok(())
    }
}

impl Default for TargetConfig {
    fn default() -> Self {
        TargetConfig {
            margin_mm: 5.0,
            rate_hz: 50.0,
            max_speed_mm_s: 500.0,
            max_speed_deg_s: 750.0,
            max_body_yaw_deg_s: 600.0,
            release_mm_s: 25.0,
            release_deg_s: 30.0,
            release_min_scale: 0.2,
            release_slack_ref_mm: 5.0,
            grad_iters: 5,
            pinch_mm: 2.0,
            grad_overshoot_mm: 1.0,
            bisect_iters: 6,
            seg_step_mm: 0.25,
            seg_max_samples: 64,
            seg_tol_mm: 0.5,
            fk_tol_mm: 5.0,
            limit_tol_rad: 1e-3,
            enforce: true,
            deadline_s: None,
            latch_after: 3,
            // bounds the worst tick (Mac: ~0.5 ms pollen-coarse, ~1.7 ms with 60 pieces); None = Python semantics
            max_queries: Some(256),
        }
    }
}

/// Kinematic data (Pollen's `reachy_mini/assets/kinematics_data.json`, see `assets::Assets::kinematics`).
pub struct KinParams {
    pub motor_arm_length: f64,
    pub rod_length: f64,
    pub head_z_offset: f64,
    /// (branch position, T_world_motor = inv(T_motor_world), solution +-1)
    pub branches: Vec<([f64; 3], M4, f64)>,
    pub joint_limits: [[f64; 2]; 7],
    pub max_relative_yaw: f64,
    pub max_body_yaw: f64,
}

pub struct Kin {
    k: Kinematics,
    pub(crate) p: KinParams,
    /// `assembly` at neutral
    pub(crate) neutral: f64,
}

fn na4(m: &M4) -> nalgebra::Matrix4<f64> {
    nalgebra::Matrix4::from_fn(|i, j| m[i][j])
}

fn from_na4(m: &nalgebra::Matrix4<f64>) -> M4 {
    std::array::from_fn(|i| std::array::from_fn(|j| m[(i, j)]))
}

/// The yaw that the daemon reads from a head pose to limit the turn of the body (`Kin::ik`). With a tilt, it differs by a few
/// degrees from the yaw of `predictive::xyzrpy`.
pub(crate) fn daemon_yaw(t: &M4) -> f64 {
    -t[0][1].atan2(t[0][0])
}

/// How near the head comes to 180 degrees (world) [rad], see `Kin::limit_turn`.
const BEHIND: f64 = 0.5 * PI / 180.0;

impl Kin {
    pub fn new(p: KinParams) -> Self {
        let mut k = Kinematics::new(p.motor_arm_length, p.rod_length);
        for (b, t, s) in &p.branches {
            k.add_branch(nalgebra::Vector3::new(b[0], b[1], b[2]), na4(t), *s);
        }
        let mut kin = Kin { k, p, neutral: f64::NAN };
        let neutral = crate::measured::pose(0.0, 0.0);
        let j = kin.ik_fixed(&neutral, 0.0);
        kin.neutral = kin.assembly(&neutral, &std::array::from_fn(|i| j[i + 1]));
        kin
    }

    /// 7 joints [body_yaw, stewart_1..6], NaN when unreachable (Kinematics.ik with automatic body yaw).
    pub fn ik(&mut self, pose: &M4, body_yaw: f64) -> [f64; 7] {
        let mut p = *pose;
        p[2][3] += self.p.head_z_offset;
        let (mr, mb) = (self.p.max_relative_yaw, self.p.max_body_yaw);
        let k = &mut self.k;
        match catch_unwind(AssertUnwindSafe(|| k.inverse_kinematics_safe(na4(&p), Some(body_yaw), Some(mr), Some(mb)))) {
            Ok(j) if j.len() == 7 => std::array::from_fn(|i| j[i]),
            _ => [f64::NAN; 7],
        }
    }

    /// The daemon's limits on a request (#41): the body within `max_body_yaw`, and within `max_relative_yaw` of the head. The
    /// daemon reads the head's yaw in +-180 degrees: for a head that goes past 180 with the body on the same side, it sends the
    /// body the long way round, up to 270 degrees in one tick (reachy_mini 1.15.1 and 1.16.0, automatic body yaw). Here such a head stops
    /// at 180. `off`: how much farther than the request's the yaw of the output is expected to be. Within the limits: unchanged.
    pub(crate) fn limit_turn(&self, h: &M4, by: f64, off: f64) -> (M4, f64) {
        let (mr, mb, y) = (self.p.max_relative_yaw, self.p.max_body_yaw, daemon_yaw(h));
        let (lo, hi) = (BEHIND - PI - off.min(0.0), PI - BEHIND - off.max(0.0));
        if !(y.is_finite() && by.is_finite()) || by.abs() <= mb && (by - y).abs() <= mr && y >= lo && y <= hi {
            return (*h, by);
        }
        let b = by.clamp(-mb, mb);
        let y = b + wrap_pi(y - b);
        let to = y.clamp(lo, hi);
        let h = if to == y { *h } else { mm4(h, &body_to_world(&crate::measured::pose(0.0, 0.0), to - y)) };
        (h, b.clamp(to - mr, to + mr))
    }

    /// The body yaw to send with a checked body pose: `by`, or less when the head would go past 180 degrees (`limit_turn`), as an
    /// output that has not yet followed its request can. The body and the head turn less together: the checked pose stays.
    pub(crate) fn short_of_behind(&self, t_body: &M4, mut by: f64) -> f64 {
        for _ in 0..3 {
            let y = by + wrap_pi(daemon_yaw(&body_to_world(t_body, by)) - by);
            by += y.clamp(BEHIND - PI, PI - BEHIND) - y;
        }
        by
    }

    /// Fixed body yaw (Kinematics(automatic_body_yaw=False).ik): [body_yaw, stewart_1..6], NaN when unreachable.
    pub(crate) fn ik_fixed(&mut self, pose: &M4, body_yaw: f64) -> [f64; 7] {
        let mut p = *pose;
        p[2][3] += self.p.head_z_offset;
        let k = &mut self.k;
        match catch_unwind(AssertUnwindSafe(|| k.inverse_kinematics(na4(&p), Some(body_yaw)))) {
            Ok(j) if j.len() == 6 => [body_yaw, j[0], j[1], j[2], j[3], j[4], j[5]],
            _ => [f64::NAN; 7],
        }
    }

    /// World head pose for 7 joints after `iters` Newton iterations seeded at `seed` (Kinematics.fk).
    pub(crate) fn fk_n(&mut self, joints: &[f64; 7], seed: &M4, iters: usize) -> M4 {
        match self.fk_iter(joints, seed, iters) {
            Some(mut f) => {
                f[2][3] -= self.p.head_z_offset;
                f
            }
            None => [[f64::NAN; 4]; 4],
        }
    }

    fn fk_iter(&mut self, joints: &[f64; 7], seed: &M4, iters: usize) -> Option<M4> {
        // the solver works in the body frame and turns its result by the body yaw at the end: a seed in the world frame
        // is off by that yaw, and the solver can then end on another assembly of the platform (#88)
        let mut p = world_to_body(seed, joints[0]);
        p[2][3] += self.p.head_z_offset;
        let k = &mut self.k;
        catch_unwind(AssertUnwindSafe(|| {
            k.reset_forward_kinematics(na4(&p));
            let mut f = na4(&p);
            for _ in 0..iters {
                f = k.forward_kinematics(joints[1..].to_vec(), Some(joints[0]));
            }
            from_na4(&f)
        }))
        .ok()
    }

    /// FK round trip from `pose`: position error [m], inf when not finite (Kinematics.fk_check).
    fn fk_check(&mut self, joints: &[f64; 7], pose: &M4) -> f64 {
        let Some(f) = self.fk_iter(joints, pose, 3) else { return f64::INFINITY };
        if !finite4(&f) {
            return f64::INFINITY;
        }
        let z = self.p.head_z_offset;
        norm(&[f[0][3] - pose[0][3], f[1][3] - pose[1][3], f[2][3] - (pose[2][3] + z)])
    }

    /// World head pose for 7 joints (Kinematics.fk, 10 Newton iterations seeded at `seed`).
    pub(crate) fn fk(&mut self, joints: &[f64; 7], seed: &M4) -> M4 {
        match self.fk_iter(joints, seed, 10) {
            Some(mut f) => {
                f[2][3] -= self.p.head_z_offset;
                f
            }
            None => [[f64::NAN; 4]; 4],
        }
    }

    pub(crate) fn clamp(&self, j: &[f64; 7]) -> [f64; 7] {
        std::array::from_fn(|i| j[i].max(self.p.joint_limits[i][0]).min(self.p.joint_limits[i][1]))
    }

    pub fn within_limits(&self, j: &[f64; 7], tol: f64) -> bool {
        (0..7).all(|i| j[i].is_finite() && j[i] >= self.p.joint_limits[i][0] - tol && j[i] <= self.p.joint_limits[i][1] + tol)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct St {
    pub pose: M4,
    pub body_yaw: f64,
    pub by_res: f64,
    pub t_body: M4,
    pub slack: f64,
    pub clearance: f64,
    pub joints: [f64; 7],
}

#[derive(Clone, Copy)]
struct Eval {
    j: [f64; 7],
    by: f64,
    tb: M4,
    c: Contact,
    s: f64,
}

#[derive(Debug)]
enum Abort {
    Deadline,
    Budget,
    Error(String),
}

/// Everything about one tick (the PyO3 `step` returns the first five; `last` exposes the rest).
#[derive(Clone, Debug)]
pub struct TargetTick {
    pub pose: M4,
    pub body_yaw: f64,
    pub body_yaw_resolved: f64,
    pub cls: Cls,
    pub slack_mm: f64,
    pub clearance_mm: f64,
    pub request_clearance_mm: f64,
    pub request_slack_mm: f64,
    pub flags: u32,
    pub seg_lb_mm: f64,
    pub request_reachable: M4,
    pub request_body_yaw: f64,
    pub joints: [f64; 7],
    pub cost_s: f64,
    pub queries: u64,
    pub error: Option<String>,
}

/// Context of an allowlist decision (reference TickContext).
pub struct AllowCtx<'a> {
    pub pose: &'a M4,
    pub body_yaw: f64,
    pub tag: Option<&'a str>,
    pub clearance_mm: f64,
    pub slack_mm: f64,
}

pub type AllowFn<'a> = &'a mut dyn FnMut(&AllowCtx) -> Result<bool, String>;

#[derive(Clone, Copy)]
struct Ctx {
    prev: St,
    floor: f64,
    allowed: bool,
}

type Acc = (St, f64, bool);

pub const REJECTIONS: [&str; 5] = ["non-finite", "joint limits", "fk", "slack", "segment"];

pub struct TargetFilter {
    pub core: Core,
    pub kin: Kin,
    pub cfg: TargetConfig,
    head_r_mm: f64,
    pub state: Option<St>,
    dev_t: V3,
    dev_w: V3,
    pub failures: u64,
    pub consecutive_failures: u32,
    pub latched: bool,
    pub rejections: [u64; 5],
    last_request: Option<(M4, f64)>,
    last_raw: Option<(M4, f64)>,
    req_step: (f64, f64, f64),
    memo: Option<(M4, f64, Eval)>,
    last_now: Option<f64>,
    dt: f64,
    t0: Instant,
    armed: bool,
    budget_armed: bool,
    queries0: u64,
    budget_queries0: u64,
    budget_hit: bool,
    pub last: Option<TargetTick>,
}

impl TargetFilter {
    /// Target clearance on a geometry profile and Pollen's kinematics.
    pub fn build(assets: &crate::assets::Assets, profile: &crate::assets::Profile, cfg: TargetConfig) -> Result<TargetFilter, String> {
        Ok(TargetFilter::new(profile.core()?, assets.kinematics()?, cfg, profile.head_radius_mm))
    }

    /// A whole move at its own rate, one step per present frame, seeded on the first request (a move starts where
    /// the robot is), or on the farthest acceptable pose toward it when it is out of reach, beyond the joint limits
    /// or inside the margin (see `clear_seed`). None for missing frames.
    pub fn run_move(&mut self, heads: &[M4], body_yaws: &[f64], t: &[f64], missing: Option<&[bool]>, tag: Option<&str>) -> Vec<Option<TargetTick>> {
        let n = heads.len();
        let ok = |k: usize| missing.is_none_or(|m| !m[k]);
        let mut d: Vec<f64> = t.windows(2).map(|w| w[1] - w[0]).collect();
        if !d.is_empty() {
            d.sort_by(f64::total_cmp);
            let m = d.len();
            let med = if m % 2 == 1 { d[m / 2] } else { 0.5 * (d[m / 2 - 1] + d[m / 2]) };
            self.cfg.rate_hz = 1.0 / med;
        }
        let Some(first) = (0..n).find(|&k| ok(k)) else { return vec![None; n] };
        let b0 = body_yaws[first];
        let (p0, _, _) = self.reachable_request(&heads[first], b0);
        self.reset(&p0, b0);
        self.clear_seed(b0);
        (0..n).map(|k| ok(k).then(|| self.step(&heads[k], body_yaws[k], t[k], tag, None))).collect()
    }

    pub fn new(core: Core, kin: KinParams, cfg: TargetConfig, head_radius_mm: f64) -> Self {
        let dt = if cfg.rate_hz > 0.0 { 1.0 / cfg.rate_hz } else { 0.0 };
        TargetFilter {
            core,
            kin: Kin::new(kin),
            cfg,
            head_r_mm: head_radius_mm,
            state: None,
            dev_t: [0.0; 3],
            dev_w: [0.0; 3],
            failures: 0,
            consecutive_failures: 0,
            latched: false,
            rejections: [0; 5],
            last_request: None,
            last_raw: None,
            req_step: (0.0, 0.0, 0.0),
            memo: None,
            last_now: None,
            dt,
            t0: Instant::now(),
            armed: false,
            budget_armed: false,
            queries0: 0,
            budget_queries0: 0,
            budget_hit: false,
            last: None,
        }
    }

    // ------------------------------------------------------------------ budget
    /// Called before every clearance query and kinematics call of a tick.
    fn check(&self) -> Result<(), Abort> {
        if !self.armed {
            return Ok(());
        }
        if let Some(d) = self.cfg.deadline_s {
            if self.t0.elapsed().as_secs_f64() > d {
                return Err(Abort::Deadline);
            }
        }
        if self.budget_armed {
            if let Some(m) = self.cfg.max_queries {
                if self.core.calls - self.budget_queries0 >= m {
                    return Err(Abort::Budget);
                }
            }
        }
        Ok(())
    }

    fn dist(&mut self, t_body: &M4) -> Result<f64, Abort> {
        self.check()?;
        Ok(self.core.distance_body(t_body) - self.cfg.margin_mm)
    }

    fn contact(&mut self, t_body: &M4) -> Result<Contact, Abort> {
        self.check()?;
        Ok(self.core.contact_body(t_body))
    }

    fn contacts(&mut self, t_body: &M4) -> Result<Vec<Contact>, Abort> {
        self.check()?;
        let cs = self.core.contacts_body(t_body, self.cfg.pinch_mm);
        if cs.is_empty() {
            return Err(Abort::Error("no contact".into()));
        }
        Ok(cs)
    }

    // ------------------------------------------------------------------ helpers
    fn eval(&mut self, pose: &M4, body_yaw: f64) -> Result<Eval, Abort> {
        if let Some((p, b, e)) = &self.memo {
            if p == pose && b.to_bits() == body_yaw.to_bits() {
                return Ok(*e);
            }
        }
        self.check()?;
        let j = self.kin.ik(pose, body_yaw);
        let by = if j[0].is_finite() { j[0] } else { body_yaw };
        let tb = world_to_body(pose, by);
        let c = self.contact(&tb)?;
        let e = Eval { j, by, tb, c, s: c.signed_mm - self.cfg.margin_mm };
        self.memo = Some((*pose, body_yaw, e));
        Ok(e)
    }

    fn seed_state(&mut self, pose: &M4, body_yaw: f64) -> Result<St, Abort> {
        let e = self.eval(pose, body_yaw)?;
        Ok(St { pose: *pose, body_yaw, by_res: e.by, t_body: e.tb, slack: e.s, clearance: e.c.signed_mm, joints: e.j })
    }

    /// Seed from the measured (or current commanded) state.
    pub fn reset(&mut self, pose: &M4, body_yaw: f64) {
        let armed = std::mem::replace(&mut self.armed, false);
        self.state = self.seed_state(pose, body_yaw).ok();
        self.armed = armed;
        self.dev_t = [0.0; 3];
        self.dev_w = [0.0; 3];
        self.consecutive_failures = 0;
        self.last_raw = None;
    }

    /// A seed out of reach, beyond the joint limits or inside the margin is replaced by the farthest acceptable one
    /// (within the limits, outside the margin) from neutral toward it, at the same body yaw (#21). A non-finite
    /// seed, or none acceptable, leaves the state as it is.
    fn clear_seed(&mut self, body_yaw: f64) {
        let tol = self.cfg.limit_tol_rad;
        let Some(st) = self.state else { return };
        let good = |f: &Self, s: &St| s.slack >= 0.0 && f.kin.within_limits(&s.joints, tol);
        if good(self, &st) || !finite4(&st.pose) {
            return;
        }
        let armed = std::mem::replace(&mut self.armed, false);
        let neutral = body_to_world(&[[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], body_yaw);
        let (mut lo, mut hi, mut best) = (0.0, 1.0, None);
        for i in 0..=10 { // 10 halvings: within 0.1 % of the way
            let u = if i == 0 { 0.0 } else { 0.5 * (lo + hi) };
            match self.seed_state(&interpolate(&neutral, &st.pose, u), body_yaw) {
                Ok(s) if good(self, &s) => (lo, best) = (u, Some(s)),
                _ if i == 0 => break,
                _ => hi = u,
            }
        }
        self.armed = armed;
        if best.is_some() {
            self.state = best;
        }
    }

    pub fn unlatch(&mut self, pose: &M4, body_yaw: f64) {
        self.latched = false;
        self.reset(pose, body_yaw);
    }

    fn release_scale(&self, slack: f64) -> f64 {
        let c = &self.cfg;
        let u = (slack.max(0.0) / c.release_slack_ref_mm).min(1.0);
        c.release_min_scale + (1.0 - c.release_min_scale) * u
    }

    /// Per-tick output step limits (translation [mm], rotation [deg], body yaw [deg]).
    fn speed_limits(&self, prev: &St, allowed: bool) -> [f64; 3] {
        let c = &self.cfg;
        let dt = self.dt;
        let k = self.release_scale(prev.slack);
        let floor = [c.release_mm_s * dt * k, c.release_deg_s * dt * k, c.release_deg_s * dt * k];
        let rq = if prev.slack >= 0.0 || allowed { self.req_step } else { (0.0, 0.0, 0.0) };
        let req = [rq.0, rq.1, rq.2];
        let caps = [c.max_speed_mm_s * dt, c.max_speed_deg_s * dt, c.max_body_yaw_deg_s * dt];
        std::array::from_fn(|i| req[i].max(floor[i]).min(caps[i]))
    }

    fn rate_limit(&self, prev: &St, pose: &M4, body_yaw: f64, allowed: bool) -> (M4, f64, bool) {
        let lim = self.speed_limits(prev, allowed);
        let (dl, da) = pose_delta(&prev.pose, pose);
        let d = [dl * 1e3, da.to_degrees(), (body_yaw - prev.body_yaw).abs().to_degrees()];
        let mut a: f64 = 1.0;
        for i in 0..3 {
            if d[i] > lim[i] {
                a = a.min(lim[i] / d[i]);
            }
        }
        if a >= 1.0 {
            return (*pose, body_yaw, false);
        }
        a *= 1.0 - 1e-9;
        (interpolate(&prev.pose, pose, a), prev.body_yaw + a * (body_yaw - prev.body_yaw), true)
    }

    /// Lower bound of the slack on the pose-space segment ta -> tb (displacement bound + subdivision).
    fn segment_lb(&mut self, ta: &M4, sa: f64, tb: &M4, sb: f64, floor: f64) -> Result<f64, Abort> {
        let (dl, da) = pose_delta(ta, tb);
        let dd = dl * 1e3 + self.head_r_mm * da;
        let lb = 0.5 * (sa + sb - dd);
        if lb >= floor || dd <= 1e-9 {
            return Ok(lb);
        }
        let tol = if floor < 0.0 { self.cfg.seg_tol_mm } else { 0.0 };
        let h = self.cfg.seg_step_mm.min(sa.min(sb) - floor + tol).max(0.02);
        let n = self.cfg.seg_max_samples.min(2usize.max((dd / h).ceil() as usize));
        let (mut s_prev, mut lb) = (sa, f64::INFINITY);
        for k in 1..=n {
            let sk = if k < n {
                let tk = interpolate(ta, tb, k as f64 / n as f64);
                let sk = self.dist(&tk)?;
                if sk < floor {
                    return Ok(sk);
                }
                sk
            } else {
                sb
            };
            lb = lb.min(0.5 * (s_prev + sk - dd / n as f64));
            if lb < floor - tol {
                return Ok(lb);
            }
            s_prev = sk;
        }
        Ok(if lb >= floor - tol { lb.max(floor) } else { lb })
    }

    /// Single acceptance gate: (ok, evaluated candidate, segment lower bound).
    fn gate(&mut self, pose: &M4, body_yaw: f64, cx: &Ctx) -> Result<(bool, Option<St>, f64), Abort> {
        if !finite4(pose) || !body_yaw.is_finite() {
            self.rejections[0] += 1;
            return Ok((false, None, f64::NEG_INFINITY));
        }
        let e = self.eval(pose, body_yaw)?;
        if !self.kin.within_limits(&e.j, self.cfg.limit_tol_rad) {
            self.rejections[1] += 1;
            return Ok((false, None, f64::NEG_INFINITY));
        }
        self.check()?;
        if self.kin.fk_check(&e.j, pose) * 1e3 > self.cfg.fk_tol_mm {
            self.rejections[2] += 1;
            return Ok((false, None, f64::NEG_INFINITY));
        }
        let cand = St { pose: *pose, body_yaw, by_res: e.by, t_body: e.tb, slack: e.s, clearance: e.c.signed_mm, joints: e.j };
        if cx.allowed {
            return Ok((true, Some(cand), f64::INFINITY));
        }
        if e.s < cx.floor {
            self.rejections[3] += 1;
            return Ok((false, Some(cand), f64::NEG_INFINITY));
        }
        let lb = self.segment_lb(&cx.prev.t_body, cx.prev.slack, &e.tb, e.s, cx.floor)?;
        if lb < cx.floor {
            self.rejections[4] += 1;
        }
        Ok((lb >= cx.floor, Some(cand), lb))
    }

    /// Gradient steps on the clearance in the body frame (metric: 1 mm ~ 1 deg), pinched pieces together.
    fn project(&mut self, tb_req: &M4, c: &Contact) -> Result<M4, Abort> {
        let mut t = *tb_req;
        let k = PI / 180.0;
        let target = self.cfg.grad_overshoot_mm;
        for it in 0..self.cfg.grad_iters {
            let cs = if it > 0 || self.cfg.pinch_mm > 0.0 { self.contacts(&t)? } else { vec![*c] };
            let m: Vec<f64> = cs.iter().map(|cc| cc.signed_mm - self.cfg.margin_mm).collect();
            if m.iter().cloned().fold(f64::INFINITY, f64::min) >= 0.0 {
                break;
            }
            let p = pos(&t);
            let g_rows: Vec<[f64; 6]> = cs
                .iter()
                .map(|cc| {
                    let r = scale(&sub(&cc.witness_head, &p), 1e3);
                    let w = scale(&cross(&r, &cc.normal), k);
                    [cc.normal[0], cc.normal[1], cc.normal[2], w[0], w[1], w[2]]
                })
                .collect();
            let mut g = [0.0; 6];
            for row in &g_rows {
                for i in 0..6 {
                    g[i] += row[i];
                }
            }
            let d6 = |a: &[f64; 6], b: &[f64; 6]| (0..6).map(|i| a[i] * b[i]).sum::<f64>();
            let proj: Vec<f64> = g_rows.iter().map(|r| d6(r, &g)).collect();
            let need: Vec<f64> = m.iter().map(|mi| target - mi).collect();
            let multi = g_rows.len() > 1 && (0..need.len()).all(|i| need[i] <= 0.0 || proj[i] > 1e-9);
            let d: [f64; 6] = if multi {
                let step_len = (0..need.len()).filter(|&i| need[i] > 0.0).map(|i| need[i] / proj[i]).fold(f64::NEG_INFINITY, f64::max);
                std::array::from_fn(|i| step_len * g[i])
            } else {
                let g0 = &g_rows[0];
                let s = need[0] / d6(g0, g0);
                std::array::from_fn(|i| s * g0[i])
            };
            let np = add(&p, &scale(&[d[0], d[1], d[2]], 1e-3));
            let nr = mm3(&so3_exp(&scale(&[d[3], d[4], d[5]], k)), &rot(&t));
            t = make(&nr, &np);
        }
        Ok(t)
    }

    fn escape(&mut self, prev: &St, floor: f64) -> Result<Option<M4>, Abort> {
        let cs = self.contacts(&prev.t_body)?;
        let nn: Vec<V3> = cs.iter().map(|c| c.normal).collect();
        let mut dirs: Vec<V3> = vec![nn.iter().fold([0.0; 3], |a, n| add(&a, n))];
        dirs.extend(nn.iter().cloned());
        dirs.push([0.0, 0.0, 1.0]);
        let dirs: Vec<V3> = dirs.into_iter().filter(|d| norm(d) > 1e-9).map(|d| scale(&d, 1.0 / norm(&d))).collect();
        let gains: Vec<f64> = dirs.iter().map(|d| nn.iter().map(|n| dot(n, d)).fold(f64::INFINITY, f64::min)).collect();
        let mut ib = 0;
        for i in 1..gains.len() {
            if gains[i] > gains[ib] {
                ib = i;
            }
        }
        let (n, gain) = (dirs[ib], gains[ib]);
        if gain <= 0.0 {
            return Ok(None);
        }
        let need = floor.max(0.0) + self.cfg.grad_overshoot_mm - prev.slack;
        let step = (need.max(0.0) / gain.max(1e-3)).min(self.speed_limits(prev, false)[0]);
        if step <= 1e-6 {
            return Ok(None);
        }
        let mut t = prev.t_body;
        for i in 0..3 {
            t[i][3] += n[i] * step * 1e-3;
        }
        Ok(Some(t))
    }

    /// The pose the robot reaches for a request: (pose, clamped, reachable).
    pub fn reachable_request(&mut self, pose: &M4, body_yaw: f64) -> (M4, bool, bool) {
        let j = self.kin.ik(pose, body_yaw);
        if !j.iter().all(|x| x.is_finite()) {
            return (*pose, false, false);
        }
        if self.kin.within_limits(&j, 0.0) {
            return (*pose, false, true);
        }
        let cj = self.kin.clamp(&j);
        let f = self.kin.fk(&cj, pose);
        if finite4(&f) {
            (f, true, true)
        } else {
            (*pose, false, true)
        }
    }

    fn try_(&mut self, cx: &Ctx, t_world: &M4, by: f64) -> Result<Option<Acc>, Abort> {
        let (t, b, limited) = self.rate_limit(&cx.prev, t_world, by, cx.allowed);
        let (ok, cand, lb) = self.gate(&t, b, cx)?;
        Ok(if ok { Some((cand.unwrap(), lb, limited)) } else { None })
    }

    fn bisect_toward(&mut self, cx: &Ctx, t_world: &M4, by: f64) -> Result<Option<Acc>, Abort> {
        let (mut lo, mut hi) = (0.0, 1.0);
        let mut best = None;
        for _ in 0..self.cfg.bisect_iters {
            let mid = 0.5 * (lo + hi);
            let tm = interpolate(&cx.prev.pose, t_world, mid);
            match self.try_(cx, &tm, cx.prev.body_yaw + mid * (by - cx.prev.body_yaw)) {
                Ok(Some(r)) => {
                    lo = mid;
                    best = Some(r);
                }
                Ok(None) => hi = mid,
                // out of budget after an accepted step: keep it (it passed the gate)
                Err(Abort::Budget) if best.is_some() => {
                    self.budget_hit = true;
                    return Ok(best);
                }
                Err(e) => return Err(e),
            }
        }
        Ok(best)
    }

    /// Candidates in order; the first accepted one wins (reference `_step`, candidate part).
    #[allow(clippy::too_many_arguments)]
    fn search(&mut self, cx: &Ctx, pose: &M4, body_yaw: f64, r: &Eval, releasing: bool) -> Result<Option<(Acc, Cls)>, Abort> {
        let cfg = self.cfg.clone();
        let (s_r, allowed, prev) = (r.s, cx.allowed, cx.prev);
        let mut acc: Option<Acc> = None;
        let mut cls = Cls::Fallback;
        if releasing && s_r >= 0.0 {
            let dt = self.dt;
            let (nt, nw) = (norm(&self.dev_t), norm(&self.dev_w));
            let ft = if nt > 0.0 { (nt - cfg.release_mm_s * dt * 1e-3).max(0.0) / nt } else { 0.0 };
            let fw = if nw > 0.0 { (nw - cfg.release_deg_s.to_radians() * dt).max(0.0) / nw } else { 0.0 };
            let p = add(&pos(&r.tb), &scale(&self.dev_t, ft));
            let rr = mm3(&so3_exp(&scale(&self.dev_w, fw)), &rot(&r.tb));
            acc = self.try_(cx, &body_to_world(&make(&rr, &p), r.by), body_yaw)?;
            cls = Cls::Releasing;
        }
        if acc.is_none() && (s_r >= 0.0 || allowed) && !releasing {
            acc = self.try_(cx, pose, body_yaw)?;
            cls = Cls::Ordinary;
        }
        if acc.is_none() && s_r < 0.0 && !allowed {
            let tp = self.project(&r.tb, &r.c)?;
            let tw = body_to_world(&tp, r.by);
            acc = match self.try_(cx, &tw, body_yaw)? {
                Some(a) => Some(a),
                None => self.bisect_toward(cx, &tw, body_yaw)?,
            };
            cls = Cls::Projecting;
        }
        if acc.is_none() && (s_r >= 0.0 || allowed) {
            acc = self.bisect_toward(cx, pose, body_yaw)?;
            cls = if releasing { Cls::Releasing } else { Cls::Projecting };
        }
        if acc.is_none() && !allowed {
            // slide: rate-limited step toward the request, projected back out
            let (mut t_step, _, _) = self.rate_limit(&prev, pose, body_yaw, false);
            let tb_step = world_to_body(&t_step, prev.by_res);
            let c_step = self.contact(&tb_step)?;
            if c_step.signed_mm - cfg.margin_mm < cx.floor.max(0.0) + cfg.grad_overshoot_mm {
                t_step = body_to_world(&self.project(&tb_step, &c_step)?, prev.by_res);
            }
            acc = self.try_(cx, &t_step, body_yaw)?;
            cls = if releasing && s_r >= 0.0 { Cls::Releasing } else { Cls::Projecting };
        }
        if acc.is_none() && !allowed {
            // escape: the last output translated straight out at the release rate
            if let Some(te) = self.escape(&prev, cx.floor)? {
                acc = self.try_(cx, &body_to_world(&te, prev.by_res), prev.body_yaw)?;
                cls = Cls::Projecting;
            }
        }
        Ok(acc.map(|a| (a, cls)))
    }

    fn step_inner(&mut self, pose: &M4, body_yaw: f64, tag: Option<&str>, allow_fn: Option<AllowFn>) -> Result<TargetTick, Abort> {
        let prev = self.state.ok_or_else(|| Abort::Error("no state".into()))?;
        // effective request: joint-saturated, or the previous request when the IK has no solution
        self.check()?;
        let asked = *pose;
        let (turned, body_yaw) = self.kin.limit_turn(pose, body_yaw, 0.0);
        let (mut pose, clamped, reachable) = self.reachable_request(&turned, body_yaw);
        let clamped = clamped || turned != asked;
        let mut body_yaw = body_yaw;
        let unreachable = !reachable;
        if unreachable {
            if let Some((p, b)) = self.last_request {
                pose = p;
                body_yaw = b;
            }
        } else {
            self.last_request = Some((pose, body_yaw));
        }
        let r = self.eval(&pose, body_yaw)?;
        let mut allowed = false;
        if let Some(f) = allow_fn {
            let ctx = AllowCtx { pose: &pose, body_yaw, tag, clearance_mm: r.c.signed_mm, slack_mm: r.s };
            allowed = f(&ctx).map_err(Abort::Error)?;
        }
        let floor = if prev.slack >= 0.0 { 0.0 } else { prev.slack };
        let releasing = self.dev_t.iter().chain(self.dev_w.iter()).any(|x| *x != 0.0);
        let cx = Ctx { prev, floor, allowed };
        let mut flags = 0;
        self.budget_armed = true;
        self.budget_queries0 = self.core.calls;
        self.budget_hit = false;
        let found = match self.search(&cx, &pose, body_yaw, &r, releasing) {
            Ok(x) => x,
            Err(Abort::Budget) => {
                flags |= flag::BUDGET;
                None
            }
            Err(e) => return Err(e),
        };
        self.budget_armed = false;
        if self.budget_hit {
            flags |= flag::BUDGET;
        }
        let (cand, lb, limited, mut cls) = match found {
            Some(((c, lb, lim), cls)) => (c, lb, lim, cls),
            None => (prev, f64::INFINITY, false, Cls::Fallback),
        };
        if cls != Cls::Fallback && r.c.signed_mm < 0.0 && !allowed {
            cls = Cls::Penetrating;
        }
        // deviation from the request, body frame of the request
        let tb_o = world_to_body(&cand.pose, r.by);
        self.dev_t = sub(&pos(&tb_o), &pos(&r.tb));
        self.dev_w = so3_log(&mm3(&rot(&tb_o), &tr3(&rot(&r.tb))));
        if norm(&self.dev_t) < 1e-7 && norm(&self.dev_w) < 1e-7 {
            self.dev_t = [0.0; 3];
            self.dev_w = [0.0; 3];
        }
        let modified = self.dev_t.iter().chain(self.dev_w.iter()).any(|x| *x != 0.0) || (cand.body_yaw - body_yaw).abs() > 1e-9;
        self.state = Some(cand);
        flags |= if modified { flag::MODIFIED } else { 0 }
            | if limited { flag::RATE_LIMITED } else { 0 }
            | if clamped { flag::LIMIT_CLAMPED } else { 0 }
            | if unreachable { flag::UNREACHABLE } else { 0 }
            | if allowed { flag::ALLOWED } else { 0 };
        Ok(TargetTick {
            pose: cand.pose,
            body_yaw: cand.body_yaw,
            body_yaw_resolved: cand.by_res,
            cls,
            slack_mm: cand.slack,
            clearance_mm: cand.clearance,
            request_clearance_mm: r.c.signed_mm,
            request_slack_mm: r.s,
            flags,
            seg_lb_mm: lb,
            request_reachable: pose,
            request_body_yaw: body_yaw,
            joints: cand.joints,
            cost_s: 0.0,
            queries: 0,
            error: None,
        })
    }

    fn hold(&self, flags: u32, err: Option<String>) -> TargetTick {
        let st = self.state.expect("hold without state");
        TargetTick {
            pose: st.pose,
            body_yaw: st.body_yaw,
            body_yaw_resolved: st.by_res,
            cls: Cls::Fallback,
            slack_mm: st.slack,
            clearance_mm: st.clearance,
            request_clearance_mm: f64::NAN,
            request_slack_mm: f64::NAN,
            flags: flags | flag::MODIFIED,
            seg_lb_mm: f64::INFINITY,
            request_reachable: st.pose,
            request_body_yaw: st.body_yaw,
            joints: st.joints,
            cost_s: 0.0,
            queries: 0,
            error: err,
        }
    }

    /// One tick. `now` is the caller's clock [s]; it sets the tick interval only when `rate_hz <= 0`.
    pub fn step(&mut self, request: &M4, body_yaw: f64, now: f64, tag: Option<&str>, allow_fn: Option<AllowFn>) -> TargetTick {
        self.t0 = Instant::now();
        self.queries0 = self.core.calls;
        if self.cfg.rate_hz > 0.0 {
            self.dt = 1.0 / self.cfg.rate_hz;
        } else {
            self.dt = match self.last_now {
                Some(l) if now.is_finite() => (now - l).clamp(0.0, 0.1),
                _ => 0.0,
            };
        }
        if now.is_finite() {
            self.last_now = Some(now);
        }
        let mut out = self.step_outer(request, body_yaw, tag, allow_fn);
        out.cost_s = self.t0.elapsed().as_secs_f64();
        out.queries = self.core.calls - self.queries0;
        self.last = Some(out.clone());
        out
    }

    fn step_outer(&mut self, request: &M4, body_yaw: f64, tag: Option<&str>, allow_fn: Option<AllowFn>) -> TargetTick {
        let fin = finite4(request);
        let pose = if fin { orthonormalize(request) } else { *request };
        if self.state.is_none() {
            let (p, _, _) = self.reachable_request(&pose, body_yaw);
            self.reset(&p, body_yaw);
            // a seed out of reach or beyond the joint limits is not a checked output
            let tol = self.cfg.limit_tol_rad;
            if self.state.is_some_and(|st| !self.kin.within_limits(&st.joints, tol)) {
                self.state = None;
            } else {
                self.clear_seed(body_yaw); // inside the margin: the farthest pose toward it outside (#21)
            }
            if self.state.is_none() {
                if self.cfg.enforce {
                    // nothing checked to send: no output (NaN), the caller keeps its previous command
                    let mut o = self.passthrough(&[[f64::NAN; 4]; 4], f64::NAN, flag::ERROR | flag::NO_SAFE_OUTPUT, Some("cannot seed".into()));
                    o.flags &= !flag::LOG;
                    return o;
                }
                return self.passthrough(&pose, body_yaw, flag::ERROR, Some("cannot seed".into()));
            }
        }
        if self.latched && self.cfg.enforce {
            return self.hold(flag::LATCHED, Some("latched".into()));
        }
        self.req_step = match (&self.last_raw, fin) {
            (Some((p, b)), true) => {
                let (dl, da) = pose_delta(p, &pose);
                (dl * 1e3, da.to_degrees(), (body_yaw - b).abs().to_degrees())
            }
            _ => (0.0, 0.0, 0.0),
        };
        if fin {
            self.last_raw = Some((pose, body_yaw));
        }
        let saved = (self.state, self.dev_t, self.dev_w);
        self.armed = true;
        let r = catch_unwind(AssertUnwindSafe(|| self.step_inner(&pose, body_yaw, tag, allow_fn)));
        self.armed = false;
        self.budget_armed = false;
        let fail = match r {
            Ok(Ok(res)) => {
                let late = self.cfg.deadline_s.is_some_and(|d| self.t0.elapsed().as_secs_f64() > d);
                if !late {
                    self.consecutive_failures = 0;
                    if !self.cfg.enforce {
                        let mut o = res.clone();
                        o.pose = pose;
                        o.body_yaw = body_yaw;
                        o.slack_mm = res.request_slack_mm;
                        o.clearance_mm = res.request_clearance_mm;
                        o.flags = flag::LOG | (res.flags & (flag::ALLOWED | flag::LIMIT_CLAMPED | flag::UNREACHABLE | flag::BUDGET));
                        return o;
                    }
                    return res;
                }
                (flag::DEADLINE, "deadline overrun".to_string())
            }
            Ok(Err(Abort::Deadline)) => (flag::DEADLINE, "deadline overrun".to_string()),
            Ok(Err(Abort::Budget)) => (flag::BUDGET, "budget".to_string()),
            Ok(Err(Abort::Error(e))) => (flag::ERROR, e),
            Err(_) => (flag::ERROR, "panic".to_string()),
        };
        // fail-safe: restore, count, latch; enforce holds the last accepted output, log fails open
        (self.state, self.dev_t, self.dev_w) = saved;
        self.memo = None;
        self.failures += 1;
        self.consecutive_failures += 1;
        if self.consecutive_failures >= self.cfg.latch_after {
            self.latched = true;
        }
        if !self.cfg.enforce {
            return self.passthrough(&pose, body_yaw, fail.0, Some(fail.1));
        }
        self.hold(fail.0, Some(fail.1))
    }

    fn passthrough(&self, pose: &M4, body_yaw: f64, flags: u32, err: Option<String>) -> TargetTick {
        TargetTick {
            pose: *pose,
            body_yaw,
            body_yaw_resolved: body_yaw,
            cls: Cls::Fallback,
            slack_mm: f64::NAN,
            clearance_mm: f64::NAN,
            request_clearance_mm: f64::NAN,
            request_slack_mm: f64::NAN,
            flags: flags | flag::LOG,
            seg_lb_mm: f64::NAN,
            request_reachable: *pose,
            request_body_yaw: body_yaw,
            joints: [f64::NAN; 7],
            cost_s: 0.0,
            queries: 0,
            error: err,
        }
    }
}
