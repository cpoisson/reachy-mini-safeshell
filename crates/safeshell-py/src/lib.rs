//! `reachy_mini_safeshell._native`: the Python bindings of the safeshell crate (PyO3, abi3). Everything here
//! converts arguments and results; the computation is the crate's.

use numpy::ndarray::arr2;
use numpy::{IntoPyArray, PyArray1, PyArray2, PyArrayMethods, PyReadonlyArrayDyn, PyUntypedArrayMethods};
use pyo3::exceptions::{PyRuntimeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList};
use safeshell::assets::{Assets, PieceSpec, Profile, ProfileSpec};
use safeshell::check::Checker;
use safeshell::config::PredictiveConfig;
use safeshell::geom::M4;
use safeshell::hook::PredictiveHook;
use safeshell::predictive::{rod_requirement, PredictiveFilter, PredMove, PredictiveTick, RodV};
use safeshell::target::{flag, TargetConfig, TargetFilter, TargetTick, REJECTIONS};
use safeshell::tracking::TrackModel;
use std::path::PathBuf;

type V3 = [f64; 3];

fn verr(e: String) -> PyErr {
    PyValueError::new_err(e)
}

fn flat(a: &PyReadonlyArrayDyn<f64>) -> Vec<f64> {
    a.as_array().iter().copied().collect()
}

fn parse_m4(a: &[f64]) -> PyResult<M4> {
    match a.len() {
        16 => Ok([[a[0], a[1], a[2], a[3]], [a[4], a[5], a[6], a[7]], [a[8], a[9], a[10], a[11]], [0.0, 0.0, 0.0, 1.0]]),
        n => Err(PyValueError::new_err(format!("pose must be a 4x4 matrix, got {n} values"))),
    }
}

fn m4_in(a: &PyReadonlyArrayDyn<f64>) -> PyResult<M4> {
    parse_m4(&flat(a))
}

fn m4s(a: &PyReadonlyArrayDyn<f64>) -> PyResult<Vec<M4>> {
    let s = a.shape();
    if s.len() != 3 || s[1] != 4 || s[2] != 4 {
        return Err(PyValueError::new_err("poses must be (n,4,4)"));
    }
    flat(a).chunks(16).map(parse_m4).collect()
}

fn poses_arr<'py>(py: Python<'py>, v: impl Iterator<Item = M4>) -> PyResult<Bound<'py, PyAny>> {
    let fl: Vec<f64> = v.flat_map(|m| m.into_iter().flatten()).collect();
    let n = fl.len() / 16;
    Ok(PyArray1::from_vec(py, fl).reshape([n, 4, 4])?.into_any())
}

fn rows<'py, const N: usize>(py: Python<'py>, v: &[[f64; N]]) -> PyResult<Bound<'py, PyAny>> {
    let fl: Vec<f64> = v.iter().flatten().copied().collect();
    Ok(PyArray1::from_vec(py, fl).reshape([v.len(), N])?.into_any())
}

fn assets(reachy_mini: &str) -> PyResult<Assets> {
    Assets::new(reachy_mini).map_err(verr)
}

/// A PredictiveConfig: `config` (a parameter file; None: SAFESHELL_PREDICTIVE_CONFIG or the shipped one), the causal settings
/// when `causal`, then `overrides` (a JSON object).
fn predictive_config(config: Option<&str>, causal: bool, overrides: Option<&str>) -> PyResult<PredictiveConfig> {
    let mut c = match config {
        Some(p) => PredictiveConfig::from_file(p),
        None => PredictiveConfig::from_env(),
    }
    .map_err(verr)?;
    if causal {
        c = c.causal();
    }
    if let Some(o) = overrides {
        c.apply_json(o, None).map_err(verr)?;
    }
    Ok(c)
}

// ------------------------------------------------------------------------------------------ geometry
/// A geometry profile: convex hulls of the head and shell pieces (built from STL meshes) and the clearance
/// queries on them.
#[pyclass(module = "reachy_mini_safeshell._native")]
struct Geometry {
    p: Profile,
    core: safeshell::Core,
}

type PySpec = (String, Vec<String>, PyReadonlyArrayDyn<'static, f64>);

#[pymethods]
impl Geometry {
    /// head / shell: [(name, [STL paths], placement 4x4 in the link frame)]; t_bd0: shell frame in the body frame;
    /// t_head_xl: xl_330 in the SDK head frame; z_offset: the SDK head z offset [m].
    #[new]
    fn new(py: Python<'_>, name: String, head: Vec<(String, Vec<String>, PyReadonlyArrayDyn<f64>)>, shell: Vec<(String, Vec<String>, PyReadonlyArrayDyn<f64>)>, t_bd0: PyReadonlyArrayDyn<f64>, t_head_xl: PyReadonlyArrayDyn<f64>, z_offset: f64) -> PyResult<Self> {
        let _: Option<PySpec> = None;
        let piece = |(n, s, t): &(String, Vec<String>, PyReadonlyArrayDyn<f64>)| -> PyResult<PieceSpec> { Ok(PieceSpec { name: n.clone(), sources: s.iter().map(PathBuf::from).collect(), placement: m4_in(t)? }) };
        let spec = ProfileSpec {
            name,
            head: head.iter().map(piece).collect::<PyResult<_>>()?,
            shell: shell.iter().map(piece).collect::<PyResult<_>>()?,
            t_bd0: m4_in(&t_bd0)?,
            t_head_xl: m4_in(&t_head_xl)?,
            z_offset,
        };
        let p = py.allow_threads(|| Profile::build(&spec)).map_err(verr)?;
        let core = p.core().map_err(verr)?;
        Ok(Geometry { p, core })
    }

    /// Pollen's fine shell blocks and the exact head hull of the installed reachy_mini.
    #[staticmethod]
    fn pollen_fine(py: Python<'_>, reachy_mini: &str) -> PyResult<Self> {
        let a = assets(reachy_mini)?;
        let p = py.allow_threads(|| a.pollen_fine()).map_err(verr)?;
        let core = p.core().map_err(verr)?;
        Ok(Geometry { p, core })
    }

    /// Pollen's coarse convex decomposition of the installed reachy_mini.
    #[staticmethod]
    fn pollen_coarse(py: Python<'_>, reachy_mini: &str) -> PyResult<Self> {
        let a = assets(reachy_mini)?;
        let p = py.allow_threads(|| a.pollen_coarse()).map_err(verr)?;
        let core = p.core().map_err(verr)?;
        Ok(Geometry { p, core })
    }

    #[getter]
    fn name(&self) -> String {
        self.p.name.clone()
    }

    /// An independent copy (its own query state).
    fn copy(&self) -> Self {
        Geometry { p: self.p.clone(), core: self.core.clone() }
    }

    #[getter]
    fn piece_names(&self) -> Vec<String> {
        self.p.shell.iter().map(|s| s.0.clone()).collect()
    }

    /// Largest distance from the SDK head origin to a head point [mm].
    #[getter]
    fn head_radius_mm(&self) -> f64 {
        self.p.head_radius_mm
    }

    /// Hull vertices [m]: (head (n,3) in the SDK head frame, [shell piece (m,3) in the shell frame]).
    fn vertices<'py>(&self, py: Python<'py>) -> PyResult<(Bound<'py, PyAny>, Vec<Bound<'py, PyAny>>)> {
        Ok((rows(py, &self.p.head)?, self.p.shell.iter().map(|s| rows(py, &s.1)).collect::<PyResult<_>>()?))
    }

    /// Minimum contact of a body-frame head pose: (signed_mm, witness_head, witness_shell, normal, piece index);
    /// points [m] and normal in the body frame (the normal points from the shell toward the head).
    fn contact_body(&mut self, t_body: PyReadonlyArrayDyn<f64>) -> PyResult<(f64, V3, V3, V3, i64)> {
        let c = self.core.contact_body(&m4_in(&t_body)?);
        Ok((c.signed_mm, c.witness_head, c.witness_shell, c.normal, c.piece))
    }

    /// Signed clearance [mm] of a body-frame head pose (no witness).
    fn distance_body(&mut self, t_body: PyReadonlyArrayDyn<f64>) -> PyResult<f64> {
        Ok(self.core.distance_body(&m4_in(&t_body)?))
    }

    /// Signed clearances [mm] of body-frame head poses (n,4,4).
    fn distances_body<'py>(&mut self, py: Python<'py>, t_body: PyReadonlyArrayDyn<f64>) -> PyResult<Bound<'py, PyArray1<f64>>> {
        let ms = m4s(&t_body)?;
        let core = &mut self.core;
        let d: Vec<f64> = py.allow_threads(|| ms.iter().map(|m| core.distance_body(m)).collect());
        Ok(PyArray1::from_vec(py, d))
    }

    /// Contacts with every piece within `within_mm` of the minimum, sorted, as contact_body.
    fn contacts_body(&mut self, t_body: PyReadonlyArrayDyn<f64>, within_mm: f64) -> PyResult<Vec<(f64, V3, V3, V3, i64)>> {
        let m = m4_in(&t_body)?;
        Ok(self.core.contacts_body(&m, within_mm).iter().map(|c| (c.signed_mm, c.witness_head, c.witness_shell, c.normal, c.piece)).collect())
    }
}

// ------------------------------------------------------------------------------------------ Predictive clearance
fn predictive_tick_dict<'py>(py: Python<'py>, t: &PredictiveTick) -> PyResult<Bound<'py, PyDict>> {
    let d = PyDict::new(py);
    d.set_item("pose", arr2(&t.pose).into_pyarray(py))?;
    d.set_item("body_yaw", t.body_yaw)?;
    d.set_item("body_pose", arr2(&t.body_pose).into_pyarray(py))?;
    d.set_item("request_body_pose", arr2(&t.request_body_pose).into_pyarray(py))?;
    d.set_item("cls", t.cls)?;
    d.set_item("modified", t.modified)?;
    d.set_item("target_head_mm", t.target_head)?;
    d.set_item("target_rod_mm", t.target_rod)?;
    d.set_item("pred_head_slack_mm", t.pred_head)?;
    d.set_item("pred_rod_mm", t.pred_rod)?;
    d.set_item("slack_mm", t.slack)?;
    d.set_item("request_head_mm", t.request_head)?;
    d.set_item("request_rod_mm", t.request_rod)?;
    d.set_item("cost_s", t.cost_s)?;
    d.set_item("shape_s", t.shape_s)?;
    d.set_item("shape_queries", t.shape_queries)?;
    d.set_item("queries", t.queries)?;
    d.set_item("flags", flag::names(t.flags))?;
    d.set_item("error", t.error.clone())?;
    d.set_item("hold", t.hold)?;
    Ok(d)
}

fn predictive_ticks_dict<'py>(py: Python<'py>, t: &[PredictiveTick]) -> PyResult<Bound<'py, PyDict>> {
    let d = PyDict::new(py);
    d.set_item("pose", poses_arr(py, t.iter().map(|x| x.pose))?)?;
    d.set_item("body_pose", poses_arr(py, t.iter().map(|x| x.body_pose))?)?;
    d.set_item("request_body_pose", poses_arr(py, t.iter().map(|x| x.request_body_pose))?)?;
    let f = |g: fn(&PredictiveTick) -> f64| PyArray1::from_iter(py, t.iter().map(g));
    d.set_item("body_yaw", f(|x| x.body_yaw))?;
    d.set_item("target_head_mm", f(|x| x.target_head))?;
    d.set_item("target_rod_mm", f(|x| x.target_rod))?;
    d.set_item("pred_head_slack_mm", f(|x| x.pred_head))?;
    d.set_item("pred_rod_mm", f(|x| x.pred_rod))?;
    d.set_item("slack_mm", f(|x| x.slack))?;
    d.set_item("request_head_mm", f(|x| x.request_head))?;
    d.set_item("request_rod_mm", f(|x| x.request_rod))?;
    d.set_item("cost_s", f(|x| x.cost_s))?;
    d.set_item("queries", f(|x| x.queries as f64))?;
    d.set_item("modified", PyArray1::from_iter(py, t.iter().map(|x| x.modified)))?;
    d.set_item("unreachable", PyArray1::from_iter(py, t.iter().map(|x| x.unreachable)))?;
    d.set_item("limit_clamped", PyArray1::from_iter(py, t.iter().map(|x| x.clamped)))?;
    d.set_item("cls", PyList::new(py, t.iter().map(|x| x.cls))?)?;
    d.set_item("flags", PyList::new(py, t.iter().map(|x| flag::names(x.flags)))?)?;
    Ok(d)
}

fn pred_dict<'py>(py: Python<'py>, p: &PredMove) -> PyResult<Bound<'py, PyDict>> {
    let d = PyDict::new(py);
    d.set_item("head", PyArray1::from_slice(py, &p.head))?;
    d.set_item("azimuth", PyArray1::from_slice(py, &p.azimuth))?;
    d.set_item("head_v", PyArray1::from_slice(py, &p.head_v))?;
    d.set_item("head_rule", PyArray1::from_slice(py, &p.head_rule))?;
    d.set_item("head_slack", PyArray1::from_slice(py, &p.head_slack))?;
    d.set_item("rod_slack", PyArray1::from_slice(py, &p.rod_slack))?;
    d.set_item("rod_gate", PyArray1::from_slice(py, &p.rod_gate))?;
    // the centre lines only: the head ends count in rod_slack and rod_gate
    let lines = |v: &[RodV]| -> Vec<[f64; 6]> { v.iter().map(|r| std::array::from_fn(|i| r[i])).collect() };
    d.set_item("rod_c", rows(py, &lines(&p.rod_c))?)?;
    d.set_item("rod_v", rows(py, &lines(&p.rod_v))?)?;
    let opt = |v: &Vec<Option<M4>>| -> PyResult<Bound<'py, PyList>> { PyList::new(py, v.iter().map(|m| m.map(|m| arr2(&m).into_pyarray(py)))) };
    d.set_item("poses", opt(&p.poses)?)?;
    d.set_item("rod_poses", opt(&p.rod_poses)?)?;
    Ok(d)
}

fn abort(e: safeshell::predictive::Abort) -> PyErr {
    PyRuntimeError::new_err(format!("{e:?}"))
}

type StepOut<'py> = (Bound<'py, PyArray2<f64>>, f64, &'static str, f64, Vec<&'static str>);

/// Predictive clearance: `run` (whole move known) and `step` (live, one call per tick).
#[pyclass(name = "PredictiveFilter", module = "reachy_mini_safeshell._native")]
struct PyPredictiveFilter {
    f: PredictiveFilter,
}

#[pymethods]
impl PyPredictiveFilter {
    /// geometry: a Geometry (`pollen-fine`); reachy_mini: the reachy_mini package directory; config: a parameter file (None:
    /// SAFESHELL_PREDICTIVE_CONFIG or the shipped one); causal: the live settings; overrides: JSON object of keys.
    #[new]
    #[pyo3(signature = (geometry, reachy_mini, config=None, causal=false, overrides=None))]
    fn new(py: Python<'_>, geometry: &Geometry, reachy_mini: &str, config: Option<&str>, causal: bool, overrides: Option<&str>) -> PyResult<Self> {
        let cfg = predictive_config(config, causal, overrides)?;
        let a = assets(reachy_mini)?;
        let f = py.allow_threads(|| PredictiveFilter::build_from_core(&a, &geometry.core, cfg, geometry.p.head_radius_mm)).map_err(verr)?;
        Ok(PyPredictiveFilter { f })
    }

    /// Whole move known (look-ahead): dict of per-tick arrays, plus "shaping_s" (shaping time).
    #[pyo3(signature = (heads, body_yaws, tag=None))]
    fn run<'py>(&mut self, py: Python<'py>, heads: PyReadonlyArrayDyn<f64>, body_yaws: Vec<f64>, tag: Option<String>) -> PyResult<Bound<'py, PyDict>> {
        let hs = m4s(&heads)?;
        if hs.len() != body_yaws.len() || hs.is_empty() {
            return Err(PyValueError::new_err("heads and body_yaws: same non-zero length"));
        }
        let f = &mut self.f;
        let (ticks, shape_s) = py.allow_threads(|| f.run(&hs, &body_yaws, tag.as_deref())).map_err(abort)?;
        let d = predictive_ticks_dict(py, &ticks)?;
        d.set_item("shaping_s", shape_s)?;
        d.set_item("shaped", self.f.shaped.clone())?;
        d.set_item("shape_rounds", self.f.shape_log.clone())?;
        Ok(d)
    }

    /// Live, one tick: (pose 4x4, body_yaw, tick_class, slack_mm, flags).
    #[pyo3(signature = (pose, body_yaw, now, tag=None))]
    fn step<'py>(&mut self, py: Python<'py>, pose: PyReadonlyArrayDyn<f64>, body_yaw: f64, now: f64, tag: Option<String>) -> PyResult<StepOut<'py>> {
        let m = m4_in(&pose)?;
        let f = &mut self.f;
        let o = py.allow_threads(|| f.step(&m, body_yaw, now, tag.as_deref()));
        Ok((arr2(&o.pose).into_pyarray(py), o.body_yaw, o.cls, o.slack, flag::names(o.flags)))
    }

    /// Forget the causal state (history, corrections): the next step seeds from its request. A latch stays.
    fn reset(&mut self) {
        self.f.reset();
    }

    /// Clear a latch (an explicit decision of the caller) and reset.
    fn unlatch(&mut self) {
        self.f.unlatch();
    }

    /// measured_pose(pose, body_yaw, motors=None): the head pose (world) to start from, or None. The reported pose if the
    /// head can have it and it matches the six motor angles; else the pose of these angles, solved from neutral (#101).
    #[pyo3(signature = (pose, body_yaw, motors=None))]
    fn measured_pose<'py>(&mut self, py: Python<'py>, pose: PyReadonlyArrayDyn<f64>, body_yaw: f64, motors: Option<[f64; 6]>) -> PyResult<Option<Bound<'py, PyArray2<f64>>>> {
        let m = m4_in(&pose)?;
        Ok(self.f.measured_pose(&m, body_yaw, motors.as_ref()).map(|p| arr2(&p).into_pyarray(py)))
    }

    /// Reset and seed from a measured head pose (world) and body yaw.
    #[pyo3(signature = (pose, body_yaw=0.0))]
    fn seed_measured(&mut self, pose: PyReadonlyArrayDyn<f64>, body_yaw: f64) -> PyResult<()> {
        let m = m4_in(&pose)?;
        self.f.seed_measured(&m, body_yaw).map_err(verr)
    }

    /// Whether an output was accepted since the last reset.
    #[getter]
    fn has_output(&self) -> bool {
        self.f.has_output()
    }

    /// Details of the last causal tick.
    #[getter]
    fn last<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyDict>>> {
        self.f.last.as_ref().map(|t| predictive_tick_dict(py, t)).transpose()
    }

    /// Change the causal deadline [s] and per-tick query budget (None: off).
    #[pyo3(signature = (deadline_s=None, max_queries=None))]
    fn set_budget(&mut self, deadline_s: Option<f64>, max_queries: Option<u64>) {
        self.f.cfg.deadline_s = deadline_s;
        self.f.cfg.max_queries = max_queries;
    }

    #[getter]
    fn latched(&self) -> bool {
        self.f.latched
    }

    #[getter]
    fn calls(&self) -> u64 {
        self.f.core.calls
    }

    #[getter]
    fn failures(&self) -> u64 {
        self.f.failures
    }

    #[getter]
    fn fk_failures(&self) -> u64 {
        self.f.fk_failures
    }

    #[getter]
    fn mode(&self) -> &'static str {
        if self.f.cfg.enforce { "enforce" } else { "log" }
    }

    #[getter]
    fn rate_hz(&self) -> f64 {
        self.f.cfg.rate_hz
    }

    #[getter]
    fn head_target_mm(&self) -> f64 {
        self.f.cfg.head_target_mm
    }

    /// Predicted measured poses of a commanded body-pose sequence (reference predict_move).
    fn predict_move<'py>(&mut self, py: Python<'py>, body_poses: PyReadonlyArrayDyn<f64>) -> PyResult<Bound<'py, PyDict>> {
        let ps = m4s(&body_poses)?;
        let p = self.f.predict_move(&ps).map_err(abort)?;
        pred_dict(py, &p)
    }

    /// (min head clearance, regional slack, azimuth) of a body pose for a head approach speed v [mm/s].
    #[pyo3(signature = (t_body, v=0.0))]
    fn regional(&mut self, t_body: PyReadonlyArrayDyn<f64>, v: f64) -> PyResult<(f64, f64, f64)> {
        let m = m4_in(&t_body)?;
        self.f.regional(&m, v).map_err(abort)
    }

    /// The head rule: clearance needed [mm] at witness azimuth `az` [deg] for an approach speed v [mm/s] (before
    /// head_margin_mm).
    fn head_need(&self, az: f64, v: f64) -> f64 {
        self.f.rule.need(az, v)
    }

    /// The rod rule: centre-line distance [mm] each rod must keep for its approach speed (before the margin).
    fn rod_requirement(&self, v: [f64; 6]) -> [f64; 6] {
        rod_requirement(&self.f.cfg, &v)
    }

    /// Per-rod centre-line distance to the rim band [mm] (joints from the IK when q6 is None).
    #[pyo3(signature = (t_body, q6=None))]
    fn rod_centres(&mut self, t_body: PyReadonlyArrayDyn<f64>, q6: Option<[f64; 6]>) -> PyResult<Option<[f64; 6]>> {
        let m = m4_in(&t_body)?;
        Ok(self.f.rod_centres(&m, q6).map(|c| std::array::from_fn(|i| c[i])))
    }

    /// Per-rod distance [mm] from the surface of the head end (the stud and the socket) to the rim band.
    fn rod_ends(&mut self, t_body: PyReadonlyArrayDyn<f64>) -> PyResult<Option<[f64; 6]>> {
        Ok(self.f.rod_ends(&m4_in(&t_body)?))
    }

    /// The head channel's tracking prediction: (H + tail + 1, 6) from M rows of history and a new target.
    fn track_predict(&self, hist: Vec<[f64; 6]>, q: [f64; 6]) -> PyResult<Vec<[f64; 6]>> {
        if hist.len() != self.f.track.m {
            return Err(PyValueError::new_err(format!("hist: {} rows expected", self.f.track.m)));
        }
        Ok(self.f.track.predict(&hist, &q))
    }

    /// Weighted projection of a pose in scaled axes (mm, deg): kind "target" | "predicted" (head speed v[0]) | "rod".
    #[pyo3(signature = (x, kind, v=None))]
    fn correction(&mut self, x: [f64; 6], kind: &str, v: Option<[f64; 6]>) -> PyResult<[f64; 6]> {
        self.f.correction_of(&x, kind, v.unwrap_or([0.0; 6])).map_err(abort)
    }

    /// Stage-1 lower bound [mm] of the head-shell signed distance of a body pose (no narrow phase).
    #[pyo3(signature = (t_body, accept_mm=None))]
    fn lower_bound_body(&self, t_body: PyReadonlyArrayDyn<f64>, accept_mm: Option<f64>) -> PyResult<f64> {
        let m = m4_in(&t_body)?;
        Ok(self.f.core.lower_bound_body(&m, accept_mm.unwrap_or(f64::INFINITY)))
    }

    /// Stage-1 lower bound [mm] of the regional slack of a body pose at head speed v (no narrow phase).
    #[pyo3(signature = (t_body, v=0.0))]
    fn regional_lower_bound(&self, t_body: PyReadonlyArrayDyn<f64>, v: f64) -> PyResult<f64> {
        let m = m4_in(&t_body)?;
        Ok(self.f.regional_lower_bound(&m, v))
    }

    /// Rod stage-1 counters since creation: rod values bounded, rod values settled by the bound alone.
    #[getter]
    fn rod_stats(&self) -> (u64, u64) {
        self.f.rod_stats()
    }

    /// Cascade counters since creation: stage-1 bounds computed, settled without narrow phase, exact head requests.
    #[getter]
    fn cascade_stats(&self) -> (u64, u64, u64) {
        (self.f.stage1_calls, self.f.stage1_accepts, self.f.exact_requests)
    }
}

// ------------------------------------------------------------------------------------------ Target clearance
fn target_tick_dict<'py>(py: Python<'py>, o: &TargetTick) -> PyResult<Bound<'py, PyDict>> {
    let d = PyDict::new(py);
    d.set_item("pose", arr2(&o.pose).into_pyarray(py))?;
    d.set_item("body_yaw", o.body_yaw)?;
    d.set_item("body_yaw_resolved", o.body_yaw_resolved)?;
    d.set_item("cls", o.cls.name())?;
    d.set_item("slack_mm", o.slack_mm)?;
    d.set_item("clearance_mm", o.clearance_mm)?;
    d.set_item("request_clearance_mm", o.request_clearance_mm)?;
    d.set_item("request_slack_mm", o.request_slack_mm)?;
    d.set_item("flags", PyList::new(py, flag::names(o.flags))?)?;
    d.set_item("seg_lb_mm", o.seg_lb_mm)?;
    d.set_item("request_reachable", arr2(&o.request_reachable).into_pyarray(py))?;
    d.set_item("request_body_yaw", o.request_body_yaw)?;
    d.set_item("joints", o.joints.to_vec())?;
    d.set_item("cost_s", o.cost_s)?;
    d.set_item("queries", o.queries)?;
    d.set_item("error", o.error.clone())?;
    Ok(d)
}

fn target_config(config: Option<&str>) -> PyResult<TargetConfig> {
    let mut c = TargetConfig::default();
    if let Some(s) = config {
        let v: serde_json::Value = serde_json::from_str(s).map_err(|e| verr(e.to_string()))?;
        c.apply(v.as_object().ok_or_else(|| verr("a JSON object expected".into()))?).map_err(verr)?;
    }
    Ok(c)
}

/// Target clearance (commanded poses only, any geometry profile): one `step` per tick, or `run_move` on a whole move.
#[pyclass(name = "TargetFilter", module = "reachy_mini_safeshell._native")]
struct PyTargetFilter {
    f: TargetFilter,
}

#[pymethods]
impl PyTargetFilter {
    /// config: JSON object (margin_mm, rate_hz, mode 'enforce'|'log', deadline_s, max_queries, ...).
    #[new]
    #[pyo3(signature = (geometry, reachy_mini, config=None))]
    fn new(geometry: &Geometry, reachy_mini: &str, config: Option<&str>) -> PyResult<Self> {
        let a = assets(reachy_mini)?;
        Ok(PyTargetFilter { f: TargetFilter::build(&a, &geometry.p, target_config(config)?).map_err(verr)? })
    }

    /// step(pose, body_yaw, now, tag=None) -> (pose 4x4, body_yaw, tick_class, slack_mm, flags)
    #[pyo3(signature = (pose, body_yaw, now, tag=None))]
    fn step<'py>(&mut self, py: Python<'py>, pose: PyReadonlyArrayDyn<f64>, body_yaw: f64, now: f64, tag: Option<String>) -> PyResult<StepOut<'py>> {
        let m = m4_in(&pose)?;
        let f = &mut self.f;
        let out = py.allow_threads(|| f.step(&m, body_yaw, now, tag.as_deref(), None));
        Ok((arr2(&out.pose).into_pyarray(py), out.body_yaw, out.cls.name(), out.slack_mm, flag::names(out.flags)))
    }

    /// A whole move at its own rate (seeded on its first request): dict of per-frame arrays.
    #[pyo3(signature = (heads, body_yaws, t, tag=None))]
    fn run_move<'py>(&mut self, py: Python<'py>, heads: PyReadonlyArrayDyn<f64>, body_yaws: Vec<f64>, t: Vec<f64>, tag: Option<String>) -> PyResult<Bound<'py, PyDict>> {
        let hs = m4s(&heads)?;
        if hs.len() != body_yaws.len() || hs.len() != t.len() || hs.is_empty() {
            return Err(PyValueError::new_err("heads, body_yaws, t: same non-zero length"));
        }
        let f = &mut self.f;
        let res: Vec<TargetTick> = py.allow_threads(|| f.run_move(&hs, &body_yaws, &t, None, tag.as_deref())).into_iter().map(|r| r.unwrap()).collect();
        let d = PyDict::new(py);
        d.set_item("pose", poses_arr(py, res.iter().map(|r| r.pose))?)?;
        d.set_item("body_yaw", PyArray1::from_iter(py, res.iter().map(|r| r.body_yaw)))?;
        d.set_item("clearance_mm", PyArray1::from_iter(py, res.iter().map(|r| r.clearance_mm)))?;
        d.set_item("slack_mm", PyArray1::from_iter(py, res.iter().map(|r| r.slack_mm)))?;
        d.set_item("modified", PyArray1::from_iter(py, res.iter().map(|r| r.flags & flag::MODIFIED != 0)))?;
        d.set_item("cls", PyList::new(py, res.iter().map(|r| r.cls.name()))?)?;
        d.set_item("flags", PyList::new(py, res.iter().map(|r| flag::names(r.flags)))?)?;
        Ok(d)
    }

    /// measured_pose(pose, body_yaw, motors=None): the head pose (world) to start from, or None. The reported pose if the
    /// head can have it and it matches the six motor angles; else the pose of these angles, solved from neutral (#101).
    #[pyo3(signature = (pose, body_yaw, motors=None))]
    fn measured_pose<'py>(&mut self, py: Python<'py>, pose: PyReadonlyArrayDyn<f64>, body_yaw: f64, motors: Option<[f64; 6]>) -> PyResult<Option<Bound<'py, PyArray2<f64>>>> {
        let m = m4_in(&pose)?;
        Ok(self.f.kin.measured_pose(&m, body_yaw, motors.as_ref()).map(|p| arr2(&p).into_pyarray(py)))
    }

    /// Seed from the measured (or current commanded) state.
    #[pyo3(signature = (pose, body_yaw=0.0))]
    fn reset(&mut self, pose: PyReadonlyArrayDyn<f64>, body_yaw: f64) -> PyResult<()> {
        let m = m4_in(&pose)?;
        self.f.reset(&m, body_yaw);
        if self.f.state.is_none() {
            return Err(PyValueError::new_err("cannot seed the filter from this pose"));
        }
        Ok(())
    }

    /// Clear a latch (an explicit decision of the caller) and reseed from a pose.
    #[pyo3(signature = (pose, body_yaw=0.0))]
    fn unlatch(&mut self, pose: PyReadonlyArrayDyn<f64>, body_yaw: f64) -> PyResult<()> {
        let m = m4_in(&pose)?;
        self.f.unlatch(&m, body_yaw);
        Ok(())
    }

    /// Whether the filter holds an accepted output (it continues from it).
    #[getter]
    fn has_output(&self) -> bool {
        self.f.state.is_some()
    }

    /// (pose the robot reaches, joint-clamped, reachable)
    fn reachable_request<'py>(&mut self, py: Python<'py>, pose: PyReadonlyArrayDyn<f64>, body_yaw: f64) -> PyResult<(Bound<'py, PyArray2<f64>>, bool, bool)> {
        let m = m4_in(&pose)?;
        let (p, c, r) = self.f.reachable_request(&m, body_yaw);
        Ok((arr2(&p).into_pyarray(py), c, r))
    }

    #[getter]
    fn last<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyDict>>> {
        self.f.last.as_ref().map(|o| target_tick_dict(py, o)).transpose()
    }

    #[getter]
    fn latched(&self) -> bool {
        self.f.latched
    }

    #[getter]
    fn failures(&self) -> u64 {
        self.f.failures
    }

    #[getter]
    fn rejections<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        for (k, v) in REJECTIONS.iter().zip(self.f.rejections) {
            d.set_item(k, v)?;
        }
        Ok(d)
    }

    #[getter]
    fn margin_mm(&self) -> f64 {
        self.f.cfg.margin_mm
    }

    #[pyo3(signature = (deadline_s=None, max_queries=None))]
    fn set_budget(&mut self, deadline_s: Option<f64>, max_queries: Option<u64>) {
        self.f.cfg.deadline_s = deadline_s;
        self.f.cfg.max_queries = max_queries;
    }
}

// ------------------------------------------------------------------------------------------ checker
#[pyclass(name = "Checker", module = "reachy_mini_safeshell._native")]
struct PyChecker {
    c: Checker,
    reachy_mini: String,
    geometry: Profile,
}

type FramesOut<'py> = (Bound<'py, PyArray1<f64>>, Vec<i64>, Bound<'py, PyAny>, Bound<'py, PyArray1<f64>>);

#[pymethods]
impl PyChecker {
    #[new]
    fn new(geometry: &Geometry, reachy_mini: &str) -> PyResult<Self> {
        let a = assets(reachy_mini)?;
        Ok(PyChecker { c: Checker::new(&geometry.p, a.kinematics().map_err(verr)?).map_err(verr)?, reachy_mini: reachy_mini.into(), geometry: geometry.p.clone() })
    }

    #[getter]
    fn head_radius_mm(&self) -> f64 {
        self.c.head_radius_mm
    }

    /// Per frame of world poses (n,4,4) and requested body yaws: (clearance [mm], piece index, body-frame pose (n,6)
    /// [mm, deg], resolved body yaw).
    fn resolve<'py>(&mut self, py: Python<'py>, poses: PyReadonlyArrayDyn<f64>, body_yaws: Vec<f64>) -> PyResult<FramesOut<'py>> {
        let ps = m4s(&poses)?;
        let c = &mut self.c;
        let f = py.allow_threads(|| c.resolve(&ps, &body_yaws));
        Ok((PyArray1::from_vec(py, f.clearance), f.piece, rows(py, &f.pose)?, PyArray1::from_vec(py, f.body_yaw)))
    }

    /// Worst-case wobble clearance per frame, and its piece (-2: the plain value kept).
    fn wobble_worst<'py>(&mut self, py: Python<'py>, poses: PyReadonlyArrayDyn<f64>, body_yaws: Vec<f64>, margin: f64, plain: Vec<f64>) -> PyResult<(Bound<'py, PyArray1<f64>>, Vec<i64>)> {
        let ps = m4s(&poses)?;
        let c = &mut self.c;
        let (w, p) = py.allow_threads(|| c.wobble_worst(&ps, &body_yaws, margin, &plain));
        Ok((PyArray1::from_vec(py, w), p))
    }

    /// Proposed fix: Target clearance (`config`: its JSON settings) then smoothing. (poses, body yaws, info dict).
    #[pyo3(signature = (heads, body_yaws, t, margin, tag=None, config=None, window=7))]
    #[allow(clippy::too_many_arguments)]
    fn propose_fix<'py>(&mut self, py: Python<'py>, heads: PyReadonlyArrayDyn<f64>, body_yaws: Vec<f64>, t: Vec<f64>, margin: f64, tag: Option<String>, config: Option<&str>, window: usize) -> PyResult<(Bound<'py, PyAny>, Bound<'py, PyArray1<f64>>, Bound<'py, PyDict>)> {
        let hs = m4s(&heads)?;
        let a = assets(&self.reachy_mini)?;
        let mut f = TargetFilter::build(&a, &self.geometry, target_config(config)?).map_err(verr)?;
        let c = &mut self.c;
        let (s, sb, info) = py.allow_threads(|| c.propose_fix(&mut f, &hs, &body_yaws, &t, tag.as_deref(), margin, window));
        let d = PyDict::new(py);
        d.set_item("frames", info.frames)?;
        d.set_item("frames_touched", info.frames_touched)?;
        d.set_item("max_dev_mm", info.max_dev_mm)?;
        d.set_item("max_dev_deg", info.max_dev_deg)?;
        d.set_item("max_body_yaw_dev_deg", info.max_body_yaw_dev_deg)?;
        d.set_item("filter_modified", info.filter_modified)?;
        d.set_item("joint_limit_frames", info.joint_limit_frames)?;
        d.set_item("frames_smoothed", info.frames_smoothed)?;
        d.set_item("touched", info.touched)?;
        Ok((poses_arr(py, s.into_iter())?, PyArray1::from_vec(py, sb), d))
    }
}

// ------------------------------------------------------------------------------------------ daemon hook
/// Predictive clearance (live) as the daemon's pose filter, unpipelined or pipelined on a worker thread.
#[pyclass(name = "PredictiveHook", module = "reachy_mini_safeshell._native")]
struct PyPredictiveHook {
    h: PredictiveHook,
}

type HookOut<'py> = (Bound<'py, PyArray2<f64>>, f64, Option<Bound<'py, PyDict>>, bool);

#[pymethods]
impl PyPredictiveHook {
    #[new]
    #[pyo3(signature = (geometry, reachy_mini, config=None, overrides=None, pipeline=false))]
    fn new(py: Python<'_>, geometry: &Geometry, reachy_mini: &str, config: Option<&str>, overrides: Option<&str>, pipeline: bool) -> PyResult<Self> {
        let cfg = predictive_config(config, true, overrides)?;
        let a = assets(reachy_mini)?;
        let p = &geometry.p;
        let f = py.allow_threads(|| PredictiveFilter::build(&a, p, cfg)).map_err(verr)?;
        Ok(PyPredictiveHook { h: PredictiveHook::new(f, pipeline) })
    }

    /// (request pose, body yaw, daemon time [s]) -> (pose, body yaw, the filter's tick (dict) or None, late).
    /// Raises RuntimeError in enforce mode when there is no accepted output to send.
    #[pyo3(signature = (pose, body_yaw, now, measured=None, measured_body_yaw=0.0))]
    fn __call__<'py>(&mut self, py: Python<'py>, pose: PyReadonlyArrayDyn<f64>, body_yaw: f64, now: f64, measured: Option<PyReadonlyArrayDyn<f64>>, measured_body_yaw: f64) -> PyResult<HookOut<'py>> {
        let m = m4_in(&pose)?;
        let meas = measured.map(|x| m4_in(&x)).transpose()?.map(|x| (x, measured_body_yaw));
        let h = &mut self.h;
        let r = py.allow_threads(|| h.call(&m, body_yaw, now, meas)).map_err(PyRuntimeError::new_err)?;
        Ok((arr2(&r.pose).into_pyarray(py), r.body_yaw, r.tick.as_ref().map(|t| predictive_tick_dict(py, t)).transpose()?, r.late))
    }

    /// Clear a latch (an explicit, logged decision of the caller) and reset.
    fn unlatch(&mut self, py: Python<'_>) {
        let h = &mut self.h;
        py.allow_threads(|| h.unlatch());
    }

    fn drain(&mut self, py: Python<'_>) {
        let h = &mut self.h;
        py.allow_threads(|| h.drain());
    }

    #[getter]
    fn pipelined(&self) -> bool {
        self.h.pipelined()
    }

    #[getter]
    fn late(&self) -> u64 {
        self.h.late
    }

    #[getter]
    fn reseeds(&self) -> u64 {
        self.h.reseeds
    }

    /// Measured poses the head cannot have: not used.
    #[getter]
    fn refused(&self) -> u64 {
        self.h.refused
    }

    #[getter]
    fn calls(&self) -> u64 {
        self.h.calls
    }

    #[getter]
    fn mode(&mut self) -> &'static str {
        if self.h.filter().cfg.enforce { "enforce" } else { "log" }
    }

    #[getter]
    fn head_target_mm(&mut self) -> f64 {
        self.h.filter().cfg.head_target_mm
    }
}

// ------------------------------------------------------------------------------------------ data
type PieceOut = (String, Vec<String>, Vec<Vec<f64>>);

fn piece_out(p: &PieceSpec) -> PieceOut {
    (p.name.clone(), p.sources.iter().map(|x| x.to_string_lossy().into_owned()).collect(), p.placement.iter().map(|r| r.to_vec()).collect())
}

/// The specification of a built-in profile ("pollen-fine" or "pollen-coarse"): (name, head
/// [(name, [STL paths], placement 4x4)], shell [...], t_bd0, t_head_xl, z_offset), the form `Geometry` takes.
#[pyfunction]
#[allow(clippy::type_complexity)]
fn profile_spec(kind: &str, reachy_mini: &str) -> PyResult<(String, Vec<PieceOut>, Vec<PieceOut>, Vec<Vec<f64>>, Vec<Vec<f64>>, f64)> {
    let a = assets(reachy_mini)?;
    let sp = match kind {
        "pollen-coarse" => a.pollen_coarse_spec(),
        "pollen-fine" => a.pollen_fine_spec(),
        _ => return Err(verr(format!("unknown built-in profile {kind:?}"))),
    };
    let m = |t: &M4| t.iter().map(|r| r.to_vec()).collect::<Vec<_>>();
    Ok((sp.name.clone(), sp.head.iter().map(piece_out).collect(), sp.shell.iter().map(piece_out).collect(), m(&sp.t_bd0), m(&sp.t_head_xl), sp.z_offset))
}

/// World head poses (n,4,4) composed with an offset (x, y, z [mm], roll, pitch, yaw [deg]) as the daemon composes
/// face tracking: translations add, rotations multiply in the world frame.
#[pyfunction]
fn compose_offset<'py>(py: Python<'py>, poses: PyReadonlyArrayDyn<f64>, offset: [f64; 6]) -> PyResult<Bound<'py, PyAny>> {
    let ps = m4s(&poses)?;
    let off = safeshell::check::head_offset(&offset);
    poses_arr(py, ps.iter().map(|t| safeshell::check::compose(t, &off)))
}

/// The shipped parameter file (JSON text).
#[pyfunction]
fn shipped_config() -> &'static str {
    safeshell::config::SHIPPED_CONFIG
}

/// The shipped tracking model (JSON text).
#[pyfunction]
fn shipped_tracking_model() -> &'static str {
    safeshell::config::SHIPPED_TRACKING_MODEL
}

/// Checks a parameter file (and overrides) the way the filter reads it; raises ValueError when it is invalid.
#[pyfunction]
#[pyo3(signature = (config=None, causal=false, overrides=None))]
fn check_config(config: Option<&str>, causal: bool, overrides: Option<&str>) -> PyResult<()> {
    predictive_config(config, causal, overrides).map(|_| ())
}

/// Slow contact (#44): whether a move's head gaps [mm, one per tick at rate_hz] come within the target margin and
/// close slowly enough near the shell (`slow_mm_s` over `slow_window_s`, below `slow_band_mm`) to rest on it.
#[pyfunction]
#[pyo3(signature = (gaps, rate_hz, config=None))]
fn slow_contact(gaps: Vec<f64>, rate_hz: f64, config: Option<&str>) -> PyResult<bool> {
    let mut c = predictive_config(config, false, None)?;
    c.rate_hz = rate_hz;
    c.validate().map_err(verr)?;
    Ok(safeshell::predictive::slow_contact(&c, &gaps))
}

/// Step responses (n, 6, 6) of a tracking model (JSON text; None: the shipped one) on a tick grid of dt [s].
#[pyfunction]
#[pyo3(signature = (model, dt, n))]
fn step_responses<'py>(py: Python<'py>, model: Option<&str>, dt: f64, n: usize) -> PyResult<Bound<'py, PyAny>> {
    let m = TrackModel::parse(model.unwrap_or(safeshell::config::SHIPPED_TRACKING_MODEL)).map_err(verr)?;
    let g = m.step_responses(dt, n);
    let fl: Vec<f64> = g.iter().flat_map(|x| x.iter().flatten().copied()).collect();
    Ok(PyArray1::from_vec(py, fl).reshape([n, 6, 6])?.into_any())
}

/// The rim band of the shell opening (360, 26, 3) [m], shell frame, from the installed reachy_mini.
#[pyfunction]
fn lip_table<'py>(py: Python<'py>, reachy_mini: &str) -> PyResult<Bound<'py, PyAny>> {
    let t = assets(reachy_mini)?.lip_table().map_err(verr)?;
    let fl: Vec<f64> = t.iter().flat_map(|r| r.iter().flatten().copied()).collect();
    Ok(PyArray1::from_vec(py, fl).reshape([360, safeshell::assets::ROWS, 3])?.into_any())
}

#[pymodule]
fn _native(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_class::<Geometry>()?;
    m.add_class::<PyPredictiveFilter>()?;
    m.add_class::<PyTargetFilter>()?;
    m.add_class::<PyChecker>()?;
    m.add_class::<PyPredictiveHook>()?;
    m.add_function(wrap_pyfunction!(shipped_config, m)?)?;
    m.add_function(wrap_pyfunction!(shipped_tracking_model, m)?)?;
    m.add_function(wrap_pyfunction!(check_config, m)?)?;
    m.add_function(wrap_pyfunction!(step_responses, m)?)?;
    m.add_function(wrap_pyfunction!(slow_contact, m)?)?;
    m.add_function(wrap_pyfunction!(lip_table, m)?)?;
    m.add_function(wrap_pyfunction!(profile_spec, m)?)?;
    m.add_function(wrap_pyfunction!(compose_offset, m)?)?;
    m.add("FLAGS", flag::NAMES.iter().map(|x| x.1).collect::<Vec<_>>())?;
    m.add("__version__", env!("CARGO_PKG_VERSION"))?;
    Ok(())
}
