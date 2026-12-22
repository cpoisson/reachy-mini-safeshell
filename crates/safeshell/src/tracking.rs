//! The tracking model: measured Stewart joints predicted from the joint targets sent.
//!
//! Two forms, both linear and time-invariant, so the prediction is a sum of step responses:
//!
//! * **coupled** (the study's `tools/tracking_model.py`, #42): one rigid head on six position servos, linearised
//!   at the neutral pose, `q'' = A (u(t - d) - q) - B q'`, nine physical parameters giving the 6 x 6 matrices A
//!   and B and one dead time d. Its step response is a 6 x 6 matrix per tick (a step of one motor's target moves
//!   all six joints): the platform's modes couple them. Targets beyond the joint limits are saturated first, as
//!   the motors do.
//! * **per motor** (the form of #30): per Stewart motor a dead time then a second-order lag.
//!
//! Then a static affine offset (load, compliance): `y + K y + b`.

use crate::assets::JOINT_LIMITS;
use serde_json::Value;

pub type Q6 = [f64; 6];
pub type M6 = [[f64; 6]; 6];

#[derive(Clone, Copy, Debug)]
pub struct Lag {
    pub d: f64,
    pub w: f64,
    pub z: f64,
}

#[derive(Clone, Debug)]
pub enum Kind {
    PerMotor([Lag; 6]),
    /// q'' = A (u(t - d) - q) - B q'
    Coupled { a: M6, b: M6, d: f64 },
}

#[derive(Clone, Debug)]
pub struct TrackModel {
    pub kind: Kind,
    pub k: M6,
    pub b: Q6,
}

const JOINTS: [&str; 6] = ["stewart_1", "stewart_2", "stewart_3", "stewart_4", "stewart_5", "stewart_6"];

fn m6(v: &Value, k: &str) -> Result<M6, String> {
    let r: Vec<Vec<f64>> = serde_json::from_value(v.clone()).map_err(|e| format!("{k}: {e}"))?;
    if r.len() != 6 || r.iter().any(|x| x.len() != 6) {
        return Err(format!("{k}: 6 x 6 expected"));
    }
    Ok(std::array::from_fn(|i| std::array::from_fn(|j| r[i][j])))
}

fn q6(v: &Value, k: &str) -> Result<Q6, String> {
    let r: Vec<f64> = serde_json::from_value(v.clone()).map_err(|e| format!("{k}: {e}"))?;
    r.try_into().map_err(|_| format!("{k}: 6 values expected"))
}

impl TrackModel {
    /// A tracking-model document: the coupled form (`{"coupled": {"A", "B", "d", "static": {"K", "b"}}}`) when
    /// present, else the per-motor form (`{"joints": {"stewart_i": {"d", "w", "z"}}, "static": {"K", "b"}}`).
    pub fn from_json(doc: &Value) -> Result<TrackModel, String> {
        if let Some(c) = doc.get("coupled") {
            let d = match &c["d"] {
                Value::Array(a) => a.iter().filter_map(Value::as_f64).fold(f64::NEG_INFINITY, f64::max),
                v => v.as_f64().ok_or("coupled.d")?,
            };
            if !d.is_finite() {
                return Err("coupled.d".into());
            }
            return Ok(TrackModel {
                kind: Kind::Coupled { a: m6(&c["A"], "coupled.A")?, b: m6(&c["B"], "coupled.B")?, d },
                k: m6(&c["static"]["K"], "coupled.static.K")?,
                b: q6(&c["static"]["b"], "coupled.static.b")?,
            });
        }
        let mut lags = [Lag { d: 0.0, w: 0.0, z: 0.0 }; 6];
        for (i, j) in JOINTS.iter().enumerate() {
            let l = &doc["joints"][j];
            let f = |k: &str| l[k].as_f64().ok_or_else(|| format!("joints.{j}.{k}"));
            lags[i] = Lag { d: f("d")?, w: f("w")?, z: f("z")? };
        }
        Ok(TrackModel { kind: Kind::PerMotor(lags), k: m6(&doc["static"]["K"], "static.K")?, b: q6(&doc["static"]["b"], "static.b")? })
    }

    pub fn parse(text: &str) -> Result<TrackModel, String> {
        TrackModel::from_json(&serde_json::from_str(text).map_err(|e| e.to_string())?)
    }

    pub fn coupled(&self) -> bool {
        matches!(self.kind, Kind::Coupled { .. })
    }

    /// Step responses G[k][i][j]: joint i at k * dt after a unit step of target j at 0, held, from rest
    /// (k < n). Diagonal for the per-motor form.
    pub fn step_responses(&self, dt: f64, n: usize) -> Vec<M6> {
        match &self.kind {
            Kind::PerMotor(lags) => (0..n)
                .map(|k| {
                    let mut g = [[0.0; 6]; 6];
                    for (j, l) in lags.iter().enumerate() {
                        g[j][j] = step_response(l, k as f64 * dt);
                    }
                    g
                })
                .collect(),
            Kind::Coupled { a, b, d } => coupled_step_response(a, b, *d, dt, n),
        }
    }
}

/// Unit step response of a dead time `d` then a second-order lag (w, z) at time `tau` [s].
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

/// G (n x 6 x 6) of the coupled model, from rest: the state x = (q, q') follows x' = Ac x + [0; A] u(t - d); a
/// unit step of u is exact over each tick with the matrix exponential of the augmented system.
pub fn coupled_step_response(a: &M6, b: &M6, d: f64, dt: f64, n: usize) -> Vec<M6> {
    use nalgebra::DMatrix;
    let mut g = vec![[[0.0; 6]; 6]; n];
    let mut aug = DMatrix::<f64>::zeros(18, 18);
    for i in 0..6 {
        aug[(i, 6 + i)] = 1.0;
        for j in 0..6 {
            aug[(6 + i, j)] = -a[i][j];
            aug[(6 + i, 6 + j)] = -b[i][j];
            aug[(6 + i, 12 + j)] = a[i][j];
        }
    }
    let k0 = (d / dt).floor() as usize + 1; // first tick after the dead time
    if k0 >= n {
        return g;
    }
    let first = (&aug * (k0 as f64 * dt - d)).exp();
    let mut x = first.view((0, 12), (12, 6)).into_owned();
    let e = (&aug * dt).exp();
    let phi = e.view((0, 0), (12, 12)).into_owned();
    let gam = e.view((0, 12), (12, 6)).into_owned();
    for gk in g.iter_mut().skip(k0) {
        for i in 0..6 {
            for j in 0..6 {
                gk[i][j] = x[(i, j)];
            }
        }
        x = &phi * &x + &gam;
    }
    g
}

/// The model over a tick grid: predictions from a history of targets (Predictive clearance's gate and shaping).
#[derive(Clone, Debug)]
pub struct Tracking {
    pub model: TrackModel,
    /// ticks of history (memory_s / dt)
    pub m: usize,
    /// horizon ticks
    pub h: usize,
    /// sparse ticks past the horizon where `predict` also predicts (head channel)
    pub tail: Vec<usize>,
    pub dt: f64,
    /// targets saturated at the joint limits before the model (as the motors do); None: not saturated
    pub limits: Option<[[f64; 2]; 6]>,
    g: Vec<M6>,
    diag: bool,
    /// elapsed-time mode: the step responses on a fine grid (step [s], table), for steps at any time
    fine: Option<(f64, Vec<M6>)>,
}

/// Resolution [s] of the elapsed-time mode's step-response table (linearly interpolated between its points).
pub const FINE_DT: f64 = 0.0005;

impl Tracking {
    pub fn new(model: TrackModel, dt: f64, memory_s: f64, h: usize, tail: Vec<usize>, saturate: bool) -> Self {
        let m = (memory_s / dt).round_ties_even() as usize;
        let tail: Vec<usize> = tail.into_iter().filter(|j| *j > h).collect();
        let last = tail.iter().copied().fold(h, usize::max);
        let g = model.step_responses(dt, m + last + 1);
        let diag = !model.coupled();
        let limits = saturate.then(|| std::array::from_fn(|i| JOINT_LIMITS[i + 1]));
        Tracking { model, m, h, tail, dt, limits, g, diag, fine: None }
    }

    /// Elapsed-time mode: tabulate the step responses every FINE_DT over the memory and the prediction span, so
    /// that targets sent at any time can be predicted (`predict_t`, `predict_seq_t`, `at_t`).
    pub fn enable_elapsed(&mut self) {
        if self.fine.is_some() {
            return;
        }
        let last = self.tail.iter().copied().fold(self.h, usize::max);
        let span = (self.m + last + 2) as f64 * self.dt;
        let n = (span / FINE_DT).ceil() as usize + 2;
        self.fine = Some((FINE_DT, self.model.step_responses(FINE_DT, n)));
    }

    /// The response at age `age` [s] to a step `dq`, interpolated in the fine table (0 before the step; the last
    /// entry beyond the table).
    #[inline]
    fn resp_t(fine: &(f64, Vec<M6>), diag: bool, age: f64, dq: &Q6, out: &mut Q6) {
        if !(age > 0.0) {
            return;
        }
        let (dtf, g) = (fine.0, &fine.1);
        let x = age / dtf;
        let k = x.floor() as usize;
        if k + 1 >= g.len() {
            Self::resp(g, diag, g.len() - 1, dq, out);
            return;
        }
        let w = x - k as f64;
        let (a, b) = (&g[k], &g[k + 1]);
        if diag {
            for c in 0..6 {
                out[c] += dq[c] * ((1.0 - w) * a[c][c] + w * b[c][c]);
            }
        } else {
            for (c, o) in out.iter_mut().enumerate() {
                let mut s = 0.0;
                for j in 0..6 {
                    s += ((1.0 - w) * a[c][j] + w * b[c][j]) * dq[j];
                }
                *o += s;
            }
        }
    }

    /// Lagged joints at time `tau` of saturated targets `qs` sent at times `ts` (`qs[0]` the base, held from before
    /// its time; a target sent at or after `tau` has no effect yet).
    fn sum_t(&self, qs: &[Q6], ts: &[f64], tau: f64) -> Q6 {
        let fine = self.fine.as_ref().expect("elapsed-time mode not enabled");
        let mut s = [0.0; 6];
        for i in 1..qs.len() {
            let dq: Q6 = std::array::from_fn(|c| qs[i][c] - qs[i - 1][c]);
            Self::resp_t(fine, self.diag, tau - ts[i], &dq, &mut s);
        }
        std::array::from_fn(|c| qs[0][c] + s[c])
    }

    /// `predict` with the send times of the history (`ht`, oldest first) and of `q_new` (`now`): the poses at
    /// now + j dt (j = 1..H, then the tail), then the steady state.
    pub fn predict_t(&self, hist: &[Q6], ht: &[f64], now: f64, q_new: &Q6) -> Vec<Q6> {
        let qs = self.sequence(hist, q_new);
        let ts: Vec<f64> = ht.iter().copied().chain([now]).collect();
        let mut out = Vec::with_capacity(self.h + self.tail.len() + 1);
        for j in (1..=self.h).chain(self.tail.iter().copied()) {
            out.push(self.statik(&self.sum_t(&qs, &ts, now + j as f64 * self.dt)));
        }
        out.push(self.statik(&qs[qs.len() - 1]));
        out
    }

    /// `predict_seq` with send times: the poses at now + j dt (j = 0..H), then the steady state.
    pub fn predict_seq_t(&self, hist: &[Q6], ht: &[f64], now: f64, q_new: &Q6) -> Vec<Q6> {
        let qs = self.sequence(hist, q_new);
        let ts: Vec<f64> = ht.iter().copied().chain([now]).collect();
        let mut out = Vec::with_capacity(self.h + 2);
        for j in 0..=self.h {
            out.push(self.statik(&self.sum_t(&qs, &ts, now + j as f64 * self.dt)));
        }
        out.push(self.statik(&qs[qs.len() - 1]));
        out
    }

    /// `at` with send times: lagged joints (before the static offset) at time `tau` of targets `q` sent at `t`.
    pub fn at_t(&self, q: &[Q6], t: &[f64], tau: f64) -> Q6 {
        let qs: Vec<Q6> = q.iter().map(|x| self.sat(x)).collect();
        self.sum_t(&qs, t, tau)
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

    /// A target as the motors take it.
    pub fn sat(&self, q: &Q6) -> Q6 {
        match &self.limits {
            Some(l) => std::array::from_fn(|i| q[i].max(l[i][0]).min(l[i][1])),
            None => *q,
        }
    }

    /// The response at age `age` [ticks] to a step `dq` (the six joints).
    #[inline]
    fn resp(g: &[M6], diag: bool, age: usize, dq: &Q6, out: &mut Q6) {
        let gk = &g[age];
        if diag {
            for c in 0..6 {
                out[c] += dq[c] * gk[c][c];
            }
        } else {
            for (c, o) in out.iter_mut().enumerate() {
                let mut s = 0.0;
                for j in 0..6 {
                    s += gk[c][j] * dq[j];
                }
                *o += s;
            }
        }
    }

    fn sum_at(&self, qs: &[Q6], j: usize) -> Q6 {
        let m = self.m;
        let mut s = [0.0; 6];
        for i in 0..m {
            let dq: Q6 = std::array::from_fn(|c| qs[i + 1][c] - qs[i][c]);
            Self::resp(&self.g, self.diag, (m - 1 - i) + j, &dq, &mut s);
        }
        std::array::from_fn(|c| qs[0][c] + s[c])
    }

    fn sequence(&self, hist: &[Q6], q_new: &Q6) -> Vec<Q6> {
        let mut qs: Vec<Q6> = hist.iter().map(|q| self.sat(q)).collect();
        qs.push(self.sat(q_new));
        qs
    }

    /// Ticks k+1..k+H after sending q_new at tick k and holding it, then the tail ticks, then steady state.
    /// `hist` (M, 6): the targets of ticks k-M..k-1, oldest first.
    pub fn predict(&self, hist: &[Q6], q_new: &Q6) -> Vec<Q6> {
        let qs = self.sequence(hist, q_new);
        let mut out = Vec::with_capacity(self.h + self.tail.len() + 1);
        for j in (1..=self.h).chain(self.tail.iter().copied()) {
            out.push(self.statik(&self.sum_at(&qs, j)));
        }
        out.push(self.statik(&qs[qs.len() - 1]));
        out
    }

    /// Ticks k..k+H (k independent of q_new), then the steady state.
    pub fn predict_seq(&self, hist: &[Q6], q_new: &Q6) -> Vec<Q6> {
        let qs = self.sequence(hist, q_new);
        let mut out = Vec::with_capacity(self.h + 2);
        for j in 0..=self.h {
            out.push(self.statik(&self.sum_at(&qs, j)));
        }
        out.push(self.statik(&qs[qs.len() - 1]));
        out
    }

    /// Lagged joints (before the static offset) at tick `idx` of a target sequence `q` (index 0 is the base; the
    /// step at `idx` itself has not started; `q` may end before `idx`: the last target is held).
    pub fn at(&self, q: &[Q6], idx: usize) -> Q6 {
        let q0 = self.sat(&q[0]);
        let mut s = [0.0; 6];
        let mut prev = q0;
        for (i, qi) in q.iter().enumerate().take(idx.min(q.len() - 1) + 1).skip(1) {
            let qi = self.sat(qi);
            let dq: Q6 = std::array::from_fn(|c| qi[c] - prev[c]);
            Self::resp(&self.g, self.diag, idx - i, &dq, &mut s);
            prev = qi;
        }
        std::array::from_fn(|c| q0[c] + s[c])
    }

    /// Predicted measured joints of a whole target sequence sent from rest on q[0] (static offset included).
    pub fn lagged(&self, q: &[Q6]) -> Vec<Q6> {
        let n = q.len();
        let g = if self.g.len() >= n { std::borrow::Cow::Borrowed(&self.g) } else { std::borrow::Cow::Owned(self.model.step_responses(self.dt, n)) };
        let qs: Vec<Q6> = q.iter().map(|x| self.sat(x)).collect();
        let dq: Vec<Q6> = (0..n).map(|i| if i == 0 { [0.0; 6] } else { std::array::from_fn(|c| qs[i][c] - qs[i - 1][c]) }).collect();
        (0..n)
            .map(|k| {
                let mut s = [0.0; 6];
                for i in 1..=k {
                    Self::resp(&g, self.diag, k - i, &dq[i], &mut s);
                }
                self.statik(&std::array::from_fn(|c| qs[0][c] + s[c]))
            })
            .collect()
    }
}
