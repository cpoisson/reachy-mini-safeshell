//! PyO3 wrapper of the native filter v2: `FilterV2.run(heads, body_yaws, tag)` (full, look-ahead) and
//! `FilterV2.step(pose, body_yaw, now, tag)` (causal, one call per tick). Built by `reachy_mini_safeshell._core._native.build_v2`.

use crate::filter::{flag, KinParams};
use crate::geom::M4;
use crate::v2::{Extrap, FilterV2, Lag, PredMove, RodLip, TickV2, TrackModel, V2Config, ROWS};
use crate::{parse_m4, pts3, Core};
use numpy::ndarray::arr2;
use numpy::{IntoPyArray, PyArray1, PyArray2, PyArrayMethods, PyReadonlyArrayDyn, PyUntypedArrayMethods};
use pyo3::exceptions::{PyKeyError, PyRuntimeError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList};

fn req<'py, T: FromPyObject<'py>>(d: &Bound<'py, PyDict>, k: &str) -> PyResult<T> {
    d.get_item(k)?.ok_or_else(|| PyKeyError::new_err(format!("missing {k}")))?.extract()
}

fn flat(a: &PyReadonlyArrayDyn<f64>) -> Vec<f64> {
    a.as_array().iter().copied().collect()
}

fn m4s(a: &PyReadonlyArrayDyn<f64>) -> PyResult<Vec<M4>> {
    let s = a.shape();
    if s.len() != 3 || s[1] != 4 || s[2] != 4 {
        return Err(PyValueError::new_err("poses must be (n,4,4)"));
    }
    let v = flat(a);
    v.chunks(16).map(|c| parse_m4(c).map_err(PyValueError::new_err)).collect()
}

fn m4_in(a: &PyReadonlyArrayDyn<f64>) -> PyResult<M4> {
    parse_m4(&flat(a)).map_err(PyValueError::new_err)
}

fn six(v: Vec<f64>, k: &str) -> PyResult<[f64; 6]> {
    v.try_into().map_err(|_| PyValueError::new_err(format!("{k}: 6 values expected")))
}

fn track_model(d: &Bound<'_, PyDict>) -> PyResult<TrackModel> {
    let lags: Vec<[f64; 3]> = req(d, "lags")?;
    let k: Vec<Vec<f64>> = req(d, "K")?;
    let b: Vec<f64> = req(d, "b")?;
    if lags.len() != 6 || k.len() != 6 || k.iter().any(|r| r.len() != 6) {
        return Err(PyValueError::new_err("track model: 6 lags, K 6x6, b 6"));
    }
    Ok(TrackModel {
        lags: std::array::from_fn(|i| Lag { d: lags[i][0], w: lags[i][1], z: lags[i][2] }),
        k: std::array::from_fn(|i| std::array::from_fn(|j| k[i][j])),
        b: six(b, "b")?,
    })
}

fn parse_config(d: Option<&Bound<'_, PyDict>>) -> PyResult<V2Config> {
    let mut c = V2Config::default();
    let Some(d) = d else { return Ok(c) };
    for (k, v) in d.iter() {
        let k: String = k.extract()?;
        match k.as_str() {
            "rate_hz" => c.rate_hz = v.extract()?,
            "head_target_mm" => c.head_target_mm = v.extract()?,
            "head_bias_mm" => c.head_bias_mm = v.extract()?,
            "rod_static_mm" => c.rod_static_mm = six(v.extract()?, &k)?,
            "rod_vcap_mm_s" => c.rod_vcap_mm_s = six(v.extract()?, &k)?,
            "rod_tau_s" => c.rod_tau_s = six(v.extract()?, &k)?,
            "rod_cap_mm" => c.rod_cap_mm = six(v.extract()?, &k)?,
            "rod_margin_mm" => c.rod_margin_mm = six(v.extract()?, &k)?,
            "rod_window_s" => c.rod_window_s = v.extract()?,
            "rods" => c.rods = v.extract()?,
            "predict" => c.predict = v.extract()?,
            "horizon_s" => c.horizon_s = v.extract()?,
            "preview_s" => c.preview_s = v.extract()?,
            "release_s" => c.release_s = v.extract()?,
            "weights" => c.weights = six(v.extract()?, &k)?,
            "exaggerate_weight" => c.exaggerate_weight = v.extract()?,
            "proj_iters" => c.proj_iters = v.extract()?,
            "overshoot_mm" => c.overshoot_mm = v.extract()?,
            "speed_factor" => c.speed_factor = v.extract()?,
            "release_mm_s" => c.release_mm_s = v.extract()?,
            "release_deg_s" => c.release_deg_s = v.extract()?,
            "bisect_iters" => c.bisect_iters = v.extract()?,
            "seg_step_mm" => c.seg_step_mm = v.extract()?,
            "seg_max_samples" => c.seg_max_samples = v.extract()?,
            "allow_tags" => c.allow_tags = v.extract()?,
            "g6_ref_mm" => c.g6_ref_mm = v.extract()?,
            "g6_rate_per_s" => c.g6_rate_per_s = v.extract()?,
            "g6_creep_mm_s" => c.g6_creep_mm_s = v.extract()?,
            "g6_band_mm" => c.g6_band_mm = v.extract()?,
            "g6_tangential_mm_s" => c.g6_tangential_mm_s = v.extract()?,
            "floor_tol_mm" => c.floor_tol_mm = v.extract()?,
            "library_caps" => c.library_caps = v.extract()?,
            "shape_rounds" => c.shape_rounds = v.extract()?,
            "limit_tol_rad" => c.limit_tol_rad = v.extract()?,
            "lip_back_mm" => c.lip_back_mm = v.extract()?,
            "lip_side_mm" => c.lip_side_mm = v.extract()?,
            "lip_back_sector_deg" => c.lip_back_sector_deg = v.extract()?,
            "extrapolate" => {
                let s: String = v.extract()?;
                c.extrapolate = match s.as_str() {
                    "hold" => Extrap::Hold,
                    "velocity" => Extrap::Velocity,
                    "accel" => Extrap::Accel,
                    _ => return Err(PyValueError::new_err("extrapolate: hold | velocity | accel")),
                }
            }
            "speed_window_s" => c.speed_window_s = v.extract()?,
            "max_queries" => c.max_queries = v.extract()?,
            "shape_share" => c.shape_share = v.extract()?,
            "deadline_s" => c.deadline_s = v.extract()?,
            "mode" => {
                let m: String = v.extract()?;
                c.enforce = match m.as_str() {
                    "enforce" => true,
                    "log" => false,
                    _ => return Err(PyValueError::new_err("mode must be 'enforce' or 'log'")),
                }
            }
            "latch_after" => c.latch_after = v.extract()?,
            "skip_bound" => c.skip_bound = v.extract()?,
            "cascade" => c.cascade = v.extract()?,
            "tail_s" => c.tail_s = v.extract()?,
            "tail_step_s" => c.tail_step_s = v.extract()?,
            "cascade_band_mm" => c.cascade_band_mm = v.extract()?,
            "rod_cascade" => c.rod_cascade = v.extract()?,
            _ => return Err(PyKeyError::new_err(format!("unknown config key {k}"))),
        }
    }
    if !(c.rate_hz >= 1.0) || c.head_bias_mm.is_empty() || c.proj_iters > 64 || c.bisect_iters > 32 || c.seg_max_samples > 4096 {
        return Err(PyValueError::new_err("rate_hz >= 1 (a lag-model history of at least one tick), head_bias_mm non-empty, proj_iters <= 64, bisect_iters <= 32, seg_max_samples <= 4096"));
    }
    Ok(c)
}

#[pyclass(name = "FilterV2", module = "reachy_mini_safeshell_native")]
pub struct PyFilterV2 {
    f: FilterV2,
}

type StepOut<'py> = (Bound<'py, PyArray2<f64>>, f64, &'static str, f64, Vec<&'static str>);

fn poses_arr<'py>(py: Python<'py>, v: impl Iterator<Item = M4>) -> PyResult<Bound<'py, PyAny>> {
    let fl: Vec<f64> = v.flat_map(|m| m.into_iter().flatten()).collect();
    let n = fl.len() / 16;
    Ok(PyArray1::from_vec(py, fl).reshape([n, 4, 4])?.into_any())
}

fn ticks_dict<'py>(py: Python<'py>, t: &[TickV2]) -> PyResult<Bound<'py, PyDict>> {
    let d = PyDict::new(py);
    d.set_item("pose", poses_arr(py, t.iter().map(|x| x.pose))?)?;
    d.set_item("body_pose", poses_arr(py, t.iter().map(|x| x.body_pose))?)?;
    d.set_item("request_body_pose", poses_arr(py, t.iter().map(|x| x.request_body_pose))?)?;
    let f = |g: fn(&TickV2) -> f64| PyArray1::from_iter(py, t.iter().map(g));
    d.set_item("body_yaw", f(|x| x.body_yaw))?;
    d.set_item("target_head_mm", f(|x| x.target_head))?;
    d.set_item("target_rod_mm", f(|x| x.target_rod))?;
    d.set_item("pred_head_slack_mm", f(|x| x.pred_head))?;
    d.set_item("pred_rod_mm", f(|x| x.pred_rod))?;
    d.set_item("slack_mm", f(|x| x.slack))?;
    d.set_item("request_head_mm", f(|x| x.request_head))?;
    d.set_item("request_rod_mm", f(|x| x.request_rod))?;
    d.set_item("cost_s", f(|x| x.cost_s))?;
    d.set_item("shape_s", f(|x| x.shape_s))?;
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
    d.set_item("head_slack", PyArray1::from_slice(py, &p.head_slack))?;
    d.set_item("rod_slack", PyArray1::from_slice(py, &p.rod_slack))?;
    d.set_item("rod_gate", PyArray1::from_slice(py, &p.rod_gate))?;
    let rows = |v: &Vec<[f64; 6]>| -> PyResult<Bound<'py, PyAny>> {
        let fl: Vec<f64> = v.iter().flatten().copied().collect();
        Ok(PyArray1::from_vec(py, fl).reshape([v.len(), 6])?.into_any())
    };
    d.set_item("rod_c", rows(&p.rod_c)?)?;
    d.set_item("rod_v", rows(&p.rod_v)?)?;
    let opt = |v: &Vec<Option<M4>>| -> PyResult<Bound<'py, PyList>> {
        PyList::new(py, v.iter().map(|m| m.map(|m| arr2(&m).into_pyarray(py))))
    };
    d.set_item("poses", opt(&p.poses)?)?;
    d.set_item("rod_poses", opt(&p.rod_poses)?)?;
    Ok(d)
}

fn err(e: crate::v2::Abort) -> PyErr {
    PyRuntimeError::new_err(format!("{e:?}"))
}

#[pymethods]
impl PyFilterV2 {
    /// head_vertices (n,3) SDK head frame; shell_pieces [(n,3)] shell frame; t_bd0_inv (4,4); head_radius_mm;
    /// kinematics (as Filter); lip_band (360, 26, 3) [m] shell frame; rods dict (t_motor (6,4,4), head_ball (6,3),
    /// t_bd0_inv (4,4), z_offset); track / track_rods dicts (lags [[d, w, z]] x 6, K 6x6, b 6); config dict.
    #[new]
    #[pyo3(signature = (head_vertices, shell_pieces, t_bd0_inv, head_radius_mm, kinematics, lip_band, rods, track, track_rods, config=None))]
    #[allow(clippy::too_many_arguments)]
    fn new(
        head_vertices: PyReadonlyArrayDyn<f64>,
        shell_pieces: Vec<PyReadonlyArrayDyn<f64>>,
        t_bd0_inv: PyReadonlyArrayDyn<f64>,
        head_radius_mm: f64,
        kinematics: &Bound<'_, PyDict>,
        lip_band: PyReadonlyArrayDyn<f64>,
        rods: &Bound<'_, PyDict>,
        track: &Bound<'_, PyDict>,
        track_rods: &Bound<'_, PyDict>,
        config: Option<&Bound<'_, PyDict>>,
    ) -> PyResult<Self> {
        let h = pts3(head_vertices)?;
        let s: Vec<Vec<[f64; 3]>> = shell_pieces.into_iter().map(pts3).collect::<PyResult<_>>()?;
        let t = m4_in(&t_bd0_inv)?;
        let z: f64 = req(kinematics, "head_z_offset")?;
        let core = Core::new(&h, &s, t, z).map_err(PyValueError::new_err)?;
        let kin = KinParams {
            motor_arm_length: req(kinematics, "motor_arm_length")?,
            rod_length: req(kinematics, "rod_length")?,
            head_z_offset: z,
            branches: req(kinematics, "branches")?,
            joint_limits: req(kinematics, "joint_limits")?,
            max_relative_yaw: req(kinematics, "max_relative_yaw")?,
            max_body_yaw: req(kinematics, "max_body_yaw")?,
        };
        if lip_band.shape() != [360, ROWS, 3] {
            return Err(PyValueError::new_err(format!("lip_band must be (360, {ROWS}, 3)")));
        }
        let b = flat(&lip_band);
        let band = (0..360).map(|a| std::array::from_fn(|r| std::array::from_fn(|c| b[(a * ROWS + r) * 3 + c]))).collect();
        let tm: PyReadonlyArrayDyn<f64> = req(rods, "t_motor")?;
        let tm = m4s(&tm)?;
        let hb: PyReadonlyArrayDyn<f64> = req(rods, "head_ball")?;
        let hb = pts3(hb)?;
        let rt: PyReadonlyArrayDyn<f64> = req(rods, "t_bd0_inv")?;
        if tm.len() != 6 || hb.len() != 6 {
            return Err(PyValueError::new_err("rods: 6 motors and 6 head balls"));
        }
        let lip = RodLip::new(band, std::array::from_fn(|i| tm[i]), std::array::from_fn(|i| hb[i]), m4_in(&rt)?, req(rods, "z_offset")?);
        let cfg = parse_config(config)?;
        Ok(PyFilterV2 { f: FilterV2::new(core, kin, lip, track_model(track)?, track_model(track_rods)?, cfg, head_radius_mm) })
    }

    /// Full v2 (look-ahead) on a whole move: dict of per-tick arrays, plus "shape_s" (shaping time).
    #[pyo3(signature = (heads, body_yaws, tag=None))]
    fn run<'py>(&mut self, py: Python<'py>, heads: PyReadonlyArrayDyn<f64>, body_yaws: Vec<f64>, tag: Option<String>) -> PyResult<Bound<'py, PyDict>> {
        let hs = m4s(&heads)?;
        if hs.len() != body_yaws.len() || hs.is_empty() {
            return Err(PyValueError::new_err("heads and body_yaws: same non-zero length"));
        }
        let f = &mut self.f;
        let (ticks, shape_s) = py.allow_threads(|| f.run(&hs, &body_yaws, tag.as_deref())).map_err(err)?;
        let d = ticks_dict(py, &ticks)?;
        d.set_item("shaping_s", shape_s)?;
        d.set_item("shaped", self.f.shaped.clone())?;
        d.set_item("shape_rounds", self.f.shape_log.clone())?;
        Ok(d)
    }

    /// Causal v2, one tick: (pose 4x4, body_yaw, tick_class, slack_mm, flags).
    #[pyo3(signature = (pose, body_yaw, now, tag=None))]
    fn step<'py>(&mut self, py: Python<'py>, pose: PyReadonlyArrayDyn<f64>, body_yaw: f64, now: f64, tag: Option<String>) -> PyResult<StepOut<'py>> {
        let m = m4_in(&pose)?;
        let f = &mut self.f;
        let o = py.allow_threads(|| f.step(&m, body_yaw, now, tag.as_deref()));
        Ok((arr2(&o.pose).into_pyarray(py), o.body_yaw, o.cls, o.slack, flag::names(o.flags)))
    }

    /// Forget the causal state (history, corrections, latch): the next step seeds from its request.
    fn reset(&mut self) {
        self.f.reset();
    }

    /// Details of the last causal tick.
    #[getter]
    fn last<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyDict>>> {
        let Some(t) = &self.f.last else { return Ok(None) };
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
        Ok(Some(d))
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

    /// narrow-phase (GJK/EPA) calls since creation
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

    /// Predicted measured poses of a commanded body-pose sequence (Python predict_move).
    fn predict_move<'py>(&mut self, py: Python<'py>, body_poses: PyReadonlyArrayDyn<f64>) -> PyResult<Bound<'py, PyDict>> {
        let ps = m4s(&body_poses)?;
        let p = self.f.predict_move(&ps).map_err(err)?;
        pred_dict(py, &p)
    }

    /// (min head clearance, regional slack, azimuth) of a body pose.
    fn regional(&mut self, t_body: PyReadonlyArrayDyn<f64>) -> PyResult<(f64, f64, f64)> {
        let m = m4_in(&t_body)?;
        self.f.regional(&m).map_err(err)
    }

    /// Per-rod centre-line distance to the rim band [mm] (joints from the IK when q6 is None).
    #[pyo3(signature = (t_body, q6=None))]
    fn rod_centres(&mut self, t_body: PyReadonlyArrayDyn<f64>, q6: Option<Vec<f64>>) -> PyResult<Option<[f64; 6]>> {
        let m = m4_in(&t_body)?;
        let q = q6.map(|v| six(v, "q6")).transpose()?;
        Ok(self.f.rod_centres(&m, q))
    }

    /// Tracking.predict of the head channel: (H + tail + 1, 6).
    fn track_predict(&self, hist: Vec<[f64; 6]>, q: [f64; 6]) -> PyResult<Vec<[f64; 6]>> {
        if hist.len() != self.f.track.m {
            return Err(PyValueError::new_err(format!("hist: {} rows expected", self.f.track.m)));
        }
        Ok(self.f.track.predict(&hist, &q))
    }

    /// Weighted projection of a pose in scaled axes (mm, deg): kind "target" | "predicted" | "rod".
    #[pyo3(signature = (x, kind, v=None))]
    fn correction(&mut self, x: [f64; 6], kind: &str, v: Option<[f64; 6]>) -> PyResult<[f64; 6]> {
        self.f.correction_of(&x, kind, v.unwrap_or([0.0; 6])).map_err(err)
    }

    fn contact_body(&mut self, t_body: PyReadonlyArrayDyn<f64>) -> PyResult<(f64, [f64; 3], [f64; 3])> {
        let m = m4_in(&t_body)?;
        let c = self.f.core.contact_body(&m);
        Ok((c.signed_mm, c.witness_head, c.normal))
    }

    /// Stage-1 lower bound [mm] of the head-shell signed distance of a body pose (every piece, no narrow
    /// phase; uses the separating directions cached by the earlier exact queries).
    #[pyo3(signature = (t_body, accept_mm=None))]
    fn lower_bound_body(&self, t_body: PyReadonlyArrayDyn<f64>, accept_mm: Option<f64>) -> PyResult<f64> {
        let m = m4_in(&t_body)?;
        Ok(self.f.core.lower_bound_body(&m, accept_mm.unwrap_or(f64::INFINITY)))
    }

    /// Stage-1 lower bound [mm] of the regional slack of a body pose (every piece, no narrow phase).
    fn regional_lower_bound(&self, t_body: PyReadonlyArrayDyn<f64>) -> PyResult<f64> {
        let m = m4_in(&t_body)?;
        Ok(self.f.regional_lower_bound(&m))
    }

    /// Rod stage 1 of a body pose (joints from the IK when q6 is None), per rod [mm]: (stage-1 lower bound,
    /// the causal rod test's value (window sphere bound when far, else exact), the exact window distance).
    #[pyo3(signature = (t_body, q6=None))]
    fn rod_lower_bounds(&mut self, t_body: PyReadonlyArrayDyn<f64>, q6: Option<Vec<f64>>) -> PyResult<Option<([f64; 6], [f64; 6], [f64; 6])>> {
        let m = m4_in(&t_body)?;
        let q = q6.map(|v| six(v, "q6")).transpose()?;
        Ok(self.f.rod_stage1_check(&m, q))
    }

    /// Rod stage-1 counters since creation: rod values bounded, rod values settled by the bound alone.
    #[getter]
    fn rod_stats(&self) -> (u64, u64) {
        self.f.rod_stats()
    }

    /// Cascade counters since creation: stage-1 bounds computed, stage-1 bounds that settled the request (no
    /// narrow phase), head requests answered by the narrow phase (contact or regional query).
    #[getter]
    fn cascade_stats(&self) -> (u64, u64, u64) {
        (self.f.stage1_calls, self.f.stage1_accepts, self.f.exact_requests)
    }
}
