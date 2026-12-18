//! PyO3 wrapper of the native filter: `Filter.step(pose, body_yaw, now)`, one call per tick.

use crate::filter::{flag, AllowCtx, Config, Filter, KinParams, TickOut, REJECTIONS};
use crate::geom::M4;
use crate::{parse_m4, pts3, Core};
use numpy::ndarray::arr2;
use numpy::{IntoPyArray, PyArray2, PyReadonlyArrayDyn};
use pyo3::exceptions::{PyKeyError, PyValueError};
use pyo3::prelude::*;
use pyo3::types::{PyDict, PyList};

fn req<'py, T: FromPyObject<'py>>(d: &Bound<'py, PyDict>, k: &str) -> PyResult<T> {
    d.get_item(k)?.ok_or_else(|| PyKeyError::new_err(format!("kinematics: missing {k}")))?.extract()
}

fn parse_config(d: Option<&Bound<'_, PyDict>>) -> PyResult<Config> {
    let mut c = Config::default();
    let Some(d) = d else { return Ok(c) };
    for (k, v) in d.iter() {
        let k: String = k.extract()?;
        match k.as_str() {
            "margin_mm" => c.margin_mm = v.extract()?,
            "rate_hz" => c.rate_hz = v.extract()?,
            "max_speed_mm_s" => c.max_speed_mm_s = v.extract()?,
            "max_speed_deg_s" => c.max_speed_deg_s = v.extract()?,
            "max_body_yaw_deg_s" => c.max_body_yaw_deg_s = v.extract()?,
            "release_mm_s" => c.release_mm_s = v.extract()?,
            "release_deg_s" => c.release_deg_s = v.extract()?,
            "release_min_scale" => c.release_min_scale = v.extract()?,
            "release_slack_ref_mm" => c.release_slack_ref_mm = v.extract()?,
            "grad_iters" => c.grad_iters = v.extract()?,
            "pinch_mm" => c.pinch_mm = v.extract()?,
            "grad_overshoot_mm" => c.grad_overshoot_mm = v.extract()?,
            "bisect_iters" => c.bisect_iters = v.extract()?,
            "seg_step_mm" => c.seg_step_mm = v.extract()?,
            "seg_max_samples" => c.seg_max_samples = v.extract()?,
            "seg_tol_mm" => c.seg_tol_mm = v.extract()?,
            "fk_tol_mm" => c.fk_tol_mm = v.extract()?,
            "limit_tol_rad" => c.limit_tol_rad = v.extract()?,
            "mode" => {
                let m: String = v.extract()?;
                c.enforce = match m.as_str() {
                    "enforce" => true,
                    "log" => false,
                    _ => return Err(PyValueError::new_err("mode must be 'enforce' or 'log'")),
                }
            }
            "deadline_s" => c.deadline_s = v.extract()?,
            "latch_after" => c.latch_after = v.extract()?,
            "max_queries" => c.max_queries = v.extract()?,
            "allow_tags" => c.allow_tags = v.extract()?,
            _ => return Err(PyKeyError::new_err(format!("unknown config key {k}"))),
        }
    }
    if c.grad_iters > 64 || c.bisect_iters > 32 || c.seg_max_samples > 4096 {
        return Err(PyValueError::new_err("grad_iters <= 64, bisect_iters <= 32, seg_max_samples <= 4096"));
    }
    Ok(c)
}

fn m4_in(a: PyReadonlyArrayDyn<f64>) -> PyResult<M4> {
    parse_m4(&a.as_array().iter().copied().collect::<Vec<_>>()).map_err(PyValueError::new_err)
}

#[pyclass(name = "Filter", module = "reachy_mini_safeshell_native")]
pub struct PyFilter {
    f: Filter,
    /// optional hook f(pose, body_yaw, tag, clearance_mm, slack_mm) -> bool (known-safe request)
    #[pyo3(get, set)]
    allowlist: Option<PyObject>,
}

type StepOut<'py> = (Bound<'py, PyArray2<f64>>, f64, &'static str, f64, Vec<&'static str>);

#[pymethods]
impl PyFilter {
    /// Built by `reachy_mini_safeshell._core._native.build_filter`. head_vertices (n,3) [m] in the SDK head frame; shell_pieces:
    /// list of (n,3) [m] in the shell frame; kinematics: dict (motor_arm_length, rod_length, head_z_offset,
    /// branches [(pos, T_world_motor, solution)], joint_limits (7x2), max_relative_yaw, max_body_yaw);
    /// config: FilterConfig fields (mode 'enforce'|'log', deadline_s, max_queries, allow_tags, ...).
    #[new]
    #[pyo3(signature = (head_vertices, shell_pieces, t_bd0_inv, head_radius_mm, kinematics, config=None))]
    fn new(
        head_vertices: PyReadonlyArrayDyn<f64>,
        shell_pieces: Vec<PyReadonlyArrayDyn<f64>>,
        t_bd0_inv: PyReadonlyArrayDyn<f64>,
        head_radius_mm: f64,
        kinematics: &Bound<'_, PyDict>,
        config: Option<&Bound<'_, PyDict>>,
    ) -> PyResult<Self> {
        let h = pts3(head_vertices)?;
        let s: Vec<Vec<[f64; 3]>> = shell_pieces.into_iter().map(pts3).collect::<PyResult<_>>()?;
        let t = m4_in(t_bd0_inv)?;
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
        if kin.branches.len() != 6 {
            return Err(PyValueError::new_err("kinematics: 6 branches expected"));
        }
        Ok(PyFilter { f: Filter::new(core, kin, parse_config(config)?, head_radius_mm), allowlist: None })
    }

    /// step(pose, body_yaw, now, tag=None) -> (pose 4x4, body_yaw, tick_class, slack_mm, flags)
    ///
    /// pose: world head pose (4x4 or xyzrpy) as given to set_target; now: caller clock [s] (used for the
    /// tick interval only when rate_hz <= 0). Returns the pose and body yaw to send.
    #[pyo3(signature = (pose, body_yaw, now, tag=None))]
    fn step<'py>(&mut self, py: Python<'py>, pose: PyReadonlyArrayDyn<f64>, body_yaw: f64, now: f64, tag: Option<String>) -> PyResult<StepOut<'py>> {
        let m = m4_in(pose)?;
        let out = match &self.allowlist {
            None => {
                let f = &mut self.f;
                py.allow_threads(|| f.step(&m, body_yaw, now, tag.as_deref(), None))
            }
            Some(cb) => {
                let cb = cb.clone_ref(py);
                let mut hook = |c: &AllowCtx| -> Result<bool, String> {
                    let p = arr2(c.pose).into_pyarray(py);
                    cb.call1(py, (p, c.body_yaw, c.tag, c.clearance_mm, c.slack_mm))
                        .and_then(|r| r.is_truthy(py))
                        .map_err(|e| e.to_string())
                };
                self.f.step(&m, body_yaw, now, tag.as_deref(), Some(&mut hook))
            }
        };
        Ok((arr2(&out.pose).into_pyarray(py), out.body_yaw, out.cls.name(), out.slack_mm, flag::names(out.flags)))
    }

    /// Seed from the measured (or current commanded) state.
    #[pyo3(signature = (pose, body_yaw=0.0))]
    fn reset(&mut self, pose: PyReadonlyArrayDyn<f64>, body_yaw: f64) -> PyResult<()> {
        let m = m4_in(pose)?;
        self.f.reset(&m, body_yaw);
        if self.f.state.is_none() {
            return Err(PyValueError::new_err("cannot seed the filter from this pose"));
        }
        Ok(())
    }

    #[pyo3(signature = (pose, body_yaw=0.0))]
    fn unlatch(&mut self, pose: PyReadonlyArrayDyn<f64>, body_yaw: f64) -> PyResult<()> {
        let m = m4_in(pose)?;
        self.f.unlatch(&m, body_yaw);
        Ok(())
    }

    /// (pose the robot reaches, joint-clamped, reachable)
    fn reachable_request<'py>(&mut self, py: Python<'py>, pose: PyReadonlyArrayDyn<f64>, body_yaw: f64) -> PyResult<(Bound<'py, PyArray2<f64>>, bool, bool)> {
        let m = m4_in(pose)?;
        let (p, c, r) = self.f.reachable_request(&m, body_yaw);
        Ok((arr2(&p).into_pyarray(py), c, r))
    }

    /// Details of the last tick (dict), or None.
    #[getter]
    fn last<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyDict>>> {
        let Some(o) = &self.f.last else { return Ok(None) };
        Ok(Some(tick_dict(py, o)?))
    }

    /// Last accepted output: (pose, body_yaw, body_yaw_resolved, slack_mm) or None.
    #[getter]
    fn state<'py>(&self, py: Python<'py>) -> Option<(Bound<'py, PyArray2<f64>>, f64, f64, f64)> {
        self.f.state.map(|s| (arr2(&s.pose).into_pyarray(py), s.body_yaw, s.by_res, s.slack))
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

    /// narrow-phase calls since creation
    #[getter]
    fn calls(&self) -> u64 {
        self.f.core.calls
    }

    #[getter]
    fn margin_mm(&self) -> f64 {
        self.f.cfg.margin_mm
    }

    /// Change the deadline [s] (None: off) and the per-tick query budget (None: unbounded).
    #[pyo3(signature = (deadline_s=None, max_queries=None))]
    fn set_budget(&mut self, deadline_s: Option<f64>, max_queries: Option<u64>) {
        self.f.cfg.deadline_s = deadline_s;
        self.f.cfg.max_queries = max_queries;
    }

    /// Minimum contact for a body-frame head pose: (signed_mm, witness_head [m], normal), body frame.
    fn contact_body(&mut self, t_body: PyReadonlyArrayDyn<f64>) -> PyResult<(f64, [f64; 3], [f64; 3])> {
        let m = m4_in(t_body)?;
        let c = self.f.core.contact_body(&m);
        Ok((c.signed_mm, c.witness_head, c.normal))
    }

    /// Contacts with every piece within `within_mm` of the minimum (sorted), as contact_body.
    fn contacts_body(&mut self, t_body: PyReadonlyArrayDyn<f64>, within_mm: f64) -> PyResult<Vec<(f64, [f64; 3], [f64; 3])>> {
        let m = m4_in(t_body)?;
        Ok(self.f.core.contacts_body(&m, within_mm).iter().map(|c| (c.signed_mm, c.witness_head, c.normal)).collect())
    }

    /// Signed clearance [mm] of a world head pose at a body yaw (no filtering), for checks.
    fn clearance(&mut self, pose: PyReadonlyArrayDyn<f64>, body_yaw: f64) -> PyResult<f64> {
        let m = m4_in(pose)?;
        Ok(self.f.core.distance_body(&crate::geom::world_to_body(&m, body_yaw)))
    }
}

fn tick_dict<'py>(py: Python<'py>, o: &TickOut) -> PyResult<Bound<'py, PyDict>> {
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
