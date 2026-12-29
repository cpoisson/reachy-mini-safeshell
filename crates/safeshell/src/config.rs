//! Predictive clearance's parameters: the shared parameter file (`data/predictive_config.json`, shipped in this crate and in
//! the Python package) and the tracking model (`data/tracking_model.json`), plus the values that are not tuned
//! per robot (the filter's arithmetic, the causal mode's budget).

use crate::tracking::{TrackModel, Q6};
use serde_json::{Map, Value};
use std::path::{Path, PathBuf};

/// The shipped parameter file.
pub const SHIPPED_CONFIG: &str = include_str!("../data/predictive_config.json");
/// The shipped tracking model (coupled, 9 parameters; the per-motor form of the same runs is included).
pub const SHIPPED_TRACKING_MODEL: &str = include_str!("../data/tracking_model.json");
/// File name of the shipped tracking model, as the parameter file refers to it.
pub const SHIPPED_TRACKING_MODEL_NAME: &str = "tracking_model.json";
/// Environment variable naming another parameter file of the same form.
pub const CONFIG_ENV: &str = "SAFESHELL_PREDICTIVE_CONFIG";
/// Older name of [`CONFIG_ENV`], still read when [`CONFIG_ENV`] is unset or empty.
pub const CONFIG_ENV_OLD: &str = "SAFESHELL_V2_CONFIG";

/// The parameter file named by [`CONFIG_ENV`], else by [`CONFIG_ENV_OLD`]; None when both are unset or empty.
pub fn config_env_path() -> Option<PathBuf> {
    [CONFIG_ENV, CONFIG_ENV_OLD].iter().find_map(|k| std::env::var_os(k).filter(|p| !p.is_empty()).map(PathBuf::from))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Extrap {
    Hold,
    Velocity,
    Accel,
}

/// Predictive clearance's settings. `PredictiveConfig::shipped()` (or `from_env()`) reads the parameter file; `default()` alone has
/// the same values, without the file.
#[derive(Clone, Debug)]
pub struct PredictiveConfig {
    pub rate_hz: f64,
    /// margin on targets (the commanded pose) [mm]
    pub head_target_mm: f64,
    /// head rule on predicted poses, per region (azimuth [deg], value): need >= static + min(cap, tau (v - vfloor))
    /// + head_margin_mm, v the head's approach speed [mm/s]
    pub head_static_mm: Vec<(f64, f64)>,
    pub head_tau_s: Vec<(f64, f64)>,
    pub head_cap_mm: Vec<(f64, f64)>,
    pub head_vfloor_mm_s: f64,
    pub head_margin_mm: f64,
    /// approach speed: the largest closing speed of the predicted minimum clearance over this window ...
    pub head_window_s: f64,
    /// ... counted with the clearance below this band [mm]
    pub head_speed_band_mm: f64,
    pub rod_static_mm: Q6,
    pub rod_vcap_mm_s: Q6,
    pub rod_tau_s: Q6,
    pub rod_cap_mm: Q6,
    pub rod_margin_mm: Q6,
    pub rod_window_s: f64,
    pub rods: bool,
    pub predict: bool,
    pub horizon_s: f64,
    /// head channel: predicted poses past the horizon every tail_step_s up to tail_s (0: none)
    pub tail_s: f64,
    pub tail_step_s: f64,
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
    /// slow contact (#44): a request whose head gap closes at slow_mm_s or less, measured over slow_window_s, on
    /// every sample below slow_band_mm (entry into the band included), may rest on the shell (gentle-approach rule
    /// g6 instead of the margins). Measured on the robot: the gentle moves close at 16-18 mm/s, the first one that
    /// hits at 30-37 mm/s
    pub slow_mm_s: f64,
    pub slow_band_mm: f64,
    pub slow_window_s: f64,
    /// how deep a slow contact goes, per region (azimuth [deg], head gap [mm]) (#92): -6.5 where the resting moves touch most,
    /// about -2 elsewhere (see `_doc` of the shipped file for the source of each value)
    pub slow_depth_mm: Vec<(f64, f64)>,
    /// no slow contact where the request's nearest contact is between these azimuths [deg] (the front): the normal margins
    pub slow_none_deg: (f64, f64),
    pub g6_ref_mm: f64,
    pub g6_rate_per_s: f64,
    pub g6_creep_mm_s: f64,
    pub g6_band_mm: f64,
    pub g6_tangential_mm_s: f64,
    pub floor_tol_mm: f64,
    pub library_caps: (f64, f64),
    pub shape_rounds: usize,
    /// the head shaping envelope widened by this many ticks on each side and averaged (0: off)
    pub shape_smooth_ticks: usize,
    pub limit_tol_rad: f64,
    pub track_model: TrackModel,
    pub track_model_rods: TrackModel,
    /// targets beyond the joint limits saturated before the tracking model, as the motors do (and as the model was
    /// fitted). Off by default: the reference filter (validated on the robot) does not saturate, and with it on, the
    /// full mode's output of dance2 reads a predicted head contact (-0.12 mm) the reference's does not (the study's
    /// tools/parity_safeshell.py)
    pub saturate_targets: bool,
    /// rim-lip effective radii (reported rod clearance only): back, side, back sector [deg]
    pub lip_back_mm: f64,
    pub lip_side_mm: f64,
    pub lip_back_sector_deg: (f64, f64),
    // ---- causal mode
    pub extrapolate: Extrap,
    /// window [s] of the request's own peak step for the speed rule (full mode: the whole move)
    pub speed_window_s: f64,
    /// per-tick budget: GJK calls (None: unbounded)
    pub max_queries: Option<u64>,
    /// share of the budget the shaping may use; the rest is the gate's
    pub shape_share: f64,
    pub deadline_s: Option<f64>,
    pub enforce: bool,
    pub latch_after: u32,
    /// predicted head poses within a displacement bound of a clearance known to be large are not queried (exact
    /// lower bound; causal mode only, the full mode keeps the reference arithmetic)
    pub skip_bound: bool,
    /// how far back [s] the tracking model looks at the targets sent; older ones count as reached
    pub memory_s: f64,
    /// two-stage head queries (causal mode): an exact lower bound per shell piece first, the narrow phase only
    /// where that bound does not settle the value (cascade_band_mm, slack units)
    pub cascade: bool,
    pub cascade_band_mm: f64,
    /// rod stage 1 (causal mode): the exact rod search only where a rod's lower bound does not settle it
    pub rod_cascade: bool,
}

impl Default for PredictiveConfig {
    fn default() -> Self {
        let tm = TrackModel::parse(SHIPPED_TRACKING_MODEL).expect("shipped tracking model");
        let az = |v: [f64; 8]| (0..8).map(|i| (45.0 * i as f64, v[i])).collect::<Vec<_>>();
        PredictiveConfig {
            rate_hz: 50.0,
            head_target_mm: 3.0,
            head_static_mm: az([0.0, 1.1, 1.1, 4.21, 0.02, 3.98, 2.35, 2.35]),
            head_tau_s: az([0.06, 0.08, 0.08, 0.08, 0.045, 0.0, 0.045, 0.045]),
            head_cap_mm: az([6.0, 2.0, 2.0, 8.0, 8.0, 2.0, 2.0, 2.0]),
            head_vfloor_mm_s: 25.0,
            head_margin_mm: 0.3,
            head_window_s: 0.1,
            head_speed_band_mm: 15.0,
            rod_static_mm: [0.0; 6],
            rod_vcap_mm_s: [20.0, 20.0, 20.0, 20.0, 0.0, 20.0],
            rod_tau_s: [0.15, 0.15, 0.15, 0.15, 0.25, 0.15],
            rod_cap_mm: [8.0; 6],
            rod_margin_mm: [0.3; 6],
            rod_window_s: 0.1,
            rods: true,
            predict: true,
            horizon_s: 0.14,
            tail_s: 0.32,
            tail_step_s: 0.06,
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
            slow_mm_s: 20.0,
            slow_band_mm: 6.0,
            slow_window_s: 0.06,
            slow_none_deg: (-45.0, 45.0),
            slow_depth_mm: az([-2.3, -6.5, -6.5, -2.0, -2.0, -6.5, -6.5, -6.5]),
            g6_ref_mm: 5.0,
            g6_rate_per_s: 4.0,
            g6_creep_mm_s: 3.0,
            g6_band_mm: 2.0,
            g6_tangential_mm_s: 10.0,
            floor_tol_mm: 0.05,
            library_caps: (1.578940 * 1.1, 34.906585 * 1.1),
            shape_rounds: 3,
            shape_smooth_ticks: 2,
            limit_tol_rad: 1e-3,
            track_model: tm.clone(),
            track_model_rods: tm,
            saturate_targets: false,
            lip_back_mm: 4.4,
            lip_side_mm: 4.4,
            lip_back_sector_deg: (225.0, 315.0),
            extrapolate: Extrap::Velocity,
            speed_window_s: 0.5,
            max_queries: Some(600),
            shape_share: 0.4,
            deadline_s: None,
            enforce: true,
            latch_after: 3,
            skip_bound: true,
            memory_s: 0.6,
            cascade: true,
            cascade_band_mm: 10.0,
            rod_cascade: true,
        }
    }
}

fn f(v: &Value, k: &str) -> Result<f64, String> {
    v.as_f64().ok_or_else(|| format!("{k}: a number expected"))
}

fn uint(v: &Value, k: &str) -> Result<usize, String> {
    v.as_u64().map(|x| x as usize).ok_or_else(|| format!("{k}: a non-negative integer expected"))
}

fn boolean(v: &Value, k: &str) -> Result<bool, String> {
    v.as_bool().ok_or_else(|| format!("{k}: true or false expected"))
}

fn opt<T>(v: &Value, k: &str, g: impl Fn(&Value, &str) -> Result<T, String>) -> Result<Option<T>, String> {
    if v.is_null() { Ok(None) } else { g(v, k).map(Some) }
}

/// A per-rod value: one number for the six rods, or six numbers.
fn per_rod(v: &Value, k: &str) -> Result<Q6, String> {
    if let Some(x) = v.as_f64() {
        return Ok([x; 6]);
    }
    let a: Vec<f64> = serde_json::from_value(v.clone()).map_err(|_| format!("{k}: a number or 6 numbers expected"))?;
    a.try_into().map_err(|_| format!("{k}: a number or 6 numbers expected"))
}

fn six(v: &Value, k: &str) -> Result<Q6, String> {
    let a: Vec<f64> = serde_json::from_value(v.clone()).map_err(|_| format!("{k}: 6 numbers expected"))?;
    a.try_into().map_err(|_| format!("{k}: 6 numbers expected"))
}

fn pair(v: &Value, k: &str) -> Result<(f64, f64), String> {
    let a: Vec<f64> = serde_json::from_value(v.clone()).map_err(|_| format!("{k}: 2 numbers expected"))?;
    match a.as_slice() {
        [x, y] => Ok((*x, *y)),
        _ => Err(format!("{k}: 2 numbers expected")),
    }
}

/// A per-region table: {"azimuth": value} or [[azimuth, value], ...], sorted by azimuth.
fn regional(v: &Value, k: &str) -> Result<Vec<(f64, f64)>, String> {
    let mut out: Vec<(f64, f64)> = match v {
        Value::Object(m) => m
            .iter()
            .map(|(a, x)| Ok((a.trim().parse::<f64>().map_err(|_| format!("{k}: bad azimuth {a:?}"))?, f(x, k)?)))
            .collect::<Result<_, String>>()?,
        Value::Array(a) => a.iter().map(|p| pair(p, k)).collect::<Result<_, _>>()?,
        _ => return Err(format!("{k}: {{azimuth: value}} expected")),
    };
    if out.is_empty() {
        return Err(format!("{k}: empty"));
    }
    out.sort_by(|a, b| a.0.total_cmp(&b.0));
    Ok(out)
}

/// A tracking model reference: an inline object, or a file name resolved against `base` (the parameter file's
/// directory), then the current directory; the shipped model's name falls back to the shipped model. Without `base`
/// (the shipped parameter file, overrides), the shipped model's name is always the shipped model: a file of that name
/// in the current directory is not read (#70).
fn track_model(v: &Value, k: &str, base: Option<&Path>) -> Result<TrackModel, String> {
    if v.is_object() {
        return TrackModel::from_json(v).map_err(|e| format!("{k}: {e}"));
    }
    let name = v.as_str().ok_or_else(|| format!("{k}: a file name or an object expected"))?;
    if base.is_none() && name == SHIPPED_TRACKING_MODEL_NAME {
        return TrackModel::parse(SHIPPED_TRACKING_MODEL);
    }
    let p = PathBuf::from(name);
    let mut tries = vec![];
    if p.is_absolute() {
        tries.push(p.clone());
    } else {
        if let Some(b) = base {
            tries.push(b.join(&p));
        }
        tries.push(p.clone());
    }
    for t in &tries {
        if t.is_file() {
            let text = std::fs::read_to_string(t).map_err(|e| format!("{k}: {}: {e}", t.display()))?;
            return TrackModel::parse(&text).map_err(|e| format!("{k}: {}: {e}", t.display()));
        }
    }
    if p.file_name().and_then(|n| n.to_str()) == Some(SHIPPED_TRACKING_MODEL_NAME) {
        return TrackModel::parse(SHIPPED_TRACKING_MODEL);
    }
    Err(format!("{k}: {name} not found"))
}

impl PredictiveConfig {
    /// The shipped parameter file.
    pub fn shipped() -> Result<PredictiveConfig, String> {
        let mut c = PredictiveConfig::default();
        c.apply_json(SHIPPED_CONFIG, None)?;
        Ok(c)
    }

    /// A parameter file of the form of the shipped one (track models relative to its directory).
    pub fn from_file(path: impl AsRef<Path>) -> Result<PredictiveConfig, String> {
        let p = path.as_ref();
        let text = std::fs::read_to_string(p).map_err(|e| format!("{}: {e}", p.display()))?;
        let mut c = PredictiveConfig::default();
        c.apply_json(&text, p.parent()).map_err(|e| format!("{}: {e}", p.display()))?;
        Ok(c)
    }

    /// The file named by SAFESHELL_PREDICTIVE_CONFIG (or the older SAFESHELL_V2_CONFIG) when set, else the shipped one.
    pub fn from_env() -> Result<PredictiveConfig, String> {
        match config_env_path() {
            Some(p) => PredictiveConfig::from_file(p),
            None => PredictiveConfig::shipped(),
        }
    }

    /// The causal mode's settings (the daemon hook's and SafePoseFilter's): velocity extrapolation, 600 GJK calls
    /// per tick, enforce, latch after 3 failures, 4 projection and 4 bisection steps.
    pub fn causal(mut self) -> PredictiveConfig {
        self.extrapolate = Extrap::Velocity;
        self.speed_window_s = 0.5;
        self.max_queries = Some(600);
        self.shape_share = 0.4;
        self.deadline_s = None;
        self.enforce = true;
        self.latch_after = 3;
        self.skip_bound = true;
        self.memory_s = 1.0; // the head still moves 0.6 s after a fast target: up to 0.4 mm on dying1 (#20)
        self.proj_iters = 4;
        self.bisect_iters = 4;
        self
    }

    /// Applies the keys of a JSON object (a parameter file, or overrides). Keys starting with "_" are comments;
    /// `head_bias_mm` (the static regional bias of #30, replaced by the speed rule) and `allow_tags` (the list of move
    /// names let down to the shell, replaced by the slow-contact rule, #44) and `slow_rearm_s` (slow contact after a wait,
    /// removed in #92) are accepted and ignored.
    pub fn apply_json(&mut self, text: &str, base: Option<&Path>) -> Result<(), String> {
        let v: Value = serde_json::from_str(text).map_err(|e| e.to_string())?;
        let m = v.as_object().ok_or("a JSON object expected")?;
        self.apply(m, base)
    }

    pub fn apply(&mut self, m: &Map<String, Value>, base: Option<&Path>) -> Result<(), String> {
        for (k, v) in m {
            let k = k.as_str();
            if k.starts_with('_') || matches!(k, "head_bias_mm" | "allow_tags" | "slow_rearm_s") {
                continue;
            }
            match k {
                "rate_hz" => self.rate_hz = f(v, k)?,
                "head_target_mm" => self.head_target_mm = f(v, k)?,
                "head_static_mm" => self.head_static_mm = regional(v, k)?,
                "head_tau_s" => self.head_tau_s = regional(v, k)?,
                "head_cap_mm" => self.head_cap_mm = regional(v, k)?,
                "head_vfloor_mm_s" => self.head_vfloor_mm_s = f(v, k)?,
                "head_margin_mm" => self.head_margin_mm = f(v, k)?,
                "head_window_s" => self.head_window_s = f(v, k)?,
                "head_speed_band_mm" => self.head_speed_band_mm = f(v, k)?,
                "rod_static_mm" => self.rod_static_mm = per_rod(v, k)?,
                "rod_vcap_mm_s" => self.rod_vcap_mm_s = per_rod(v, k)?,
                "rod_tau_s" => self.rod_tau_s = per_rod(v, k)?,
                "rod_cap_mm" => self.rod_cap_mm = per_rod(v, k)?,
                "rod_margin_mm" => self.rod_margin_mm = per_rod(v, k)?,
                "rod_window_s" => self.rod_window_s = f(v, k)?,
                "rods" => self.rods = boolean(v, k)?,
                "predict" => self.predict = boolean(v, k)?,
                "horizon_s" => self.horizon_s = f(v, k)?,
                "tail_s" => self.tail_s = f(v, k)?,
                "tail_step_s" => self.tail_step_s = f(v, k)?,
                "preview_s" => self.preview_s = f(v, k)?,
                "release_s" => self.release_s = f(v, k)?,
                "weights" => self.weights = six(v, k)?,
                "exaggerate_weight" => self.exaggerate_weight = f(v, k)?,
                "proj_iters" => self.proj_iters = uint(v, k)?,
                "overshoot_mm" => self.overshoot_mm = f(v, k)?,
                "speed_factor" => self.speed_factor = f(v, k)?,
                "release_mm_s" => self.release_mm_s = f(v, k)?,
                "release_deg_s" => self.release_deg_s = f(v, k)?,
                "bisect_iters" => self.bisect_iters = uint(v, k)?,
                "seg_step_mm" => self.seg_step_mm = f(v, k)?,
                "seg_max_samples" => self.seg_max_samples = uint(v, k)?,
                "slow_mm_s" => self.slow_mm_s = f(v, k)?,
                "slow_band_mm" => self.slow_band_mm = f(v, k)?,
                "slow_none_deg" => self.slow_none_deg = pair(v, k)?,
                "slow_depth_mm" => self.slow_depth_mm = regional(v, k)?,
                "slow_window_s" => self.slow_window_s = f(v, k)?,
                "g6_ref_mm" => self.g6_ref_mm = f(v, k)?,
                "g6_rate_per_s" => self.g6_rate_per_s = f(v, k)?,
                "g6_creep_mm_s" => self.g6_creep_mm_s = f(v, k)?,
                "g6_band_mm" => self.g6_band_mm = f(v, k)?,
                "g6_tangential_mm_s" => self.g6_tangential_mm_s = f(v, k)?,
                "floor_tol_mm" => self.floor_tol_mm = f(v, k)?,
                "library_caps" => self.library_caps = pair(v, k)?,
                "shape_rounds" => self.shape_rounds = uint(v, k)?,
                "shape_smooth_ticks" => self.shape_smooth_ticks = uint(v, k)?,
                "limit_tol_rad" => self.limit_tol_rad = f(v, k)?,
                "track_model" => self.track_model = track_model(v, k, base)?,
                "track_model_rods" => self.track_model_rods = track_model(v, k, base)?,
                "saturate_targets" => self.saturate_targets = boolean(v, k)?,
                "lip_back_mm" => self.lip_back_mm = f(v, k)?,
                "lip_side_mm" => self.lip_side_mm = f(v, k)?,
                "lip_back_sector_deg" => self.lip_back_sector_deg = pair(v, k)?,
                "extrapolate" => {
                    self.extrapolate = match v.as_str() {
                        Some("hold") => Extrap::Hold,
                        Some("velocity") => Extrap::Velocity,
                        Some("accel") => Extrap::Accel,
                        _ => return Err("extrapolate: hold | velocity | accel".into()),
                    }
                }
                "speed_window_s" => self.speed_window_s = f(v, k)?,
                "max_queries" => self.max_queries = opt(v, k, |v, k| v.as_u64().ok_or_else(|| format!("{k}: an integer or null expected")))?,
                "shape_share" => self.shape_share = f(v, k)?,
                "deadline_s" => self.deadline_s = opt(v, k, f)?,
                "mode" => {
                    self.enforce = match v.as_str() {
                        Some("enforce") => true,
                        Some("log") => false,
                        _ => return Err("mode must be 'enforce' or 'log'".into()),
                    }
                }
                "latch_after" => self.latch_after = uint(v, k)? as u32,
                "skip_bound" => self.skip_bound = boolean(v, k)?,
                "memory_s" => self.memory_s = f(v, k)?,
                "cascade" => self.cascade = boolean(v, k)?,
                "cascade_band_mm" => self.cascade_band_mm = f(v, k)?,
                "rod_cascade" => self.rod_cascade = boolean(v, k)?,
                _ => return Err(format!("unknown config key {k}")),
            }
        }
        self.validate()
    }

    pub fn validate(&self) -> Result<(), String> {
        if !(self.rate_hz >= 1.0) || self.proj_iters > 64 || self.bisect_iters > 32 || self.seg_max_samples > 4096 || self.shape_smooth_ticks > 50 {
            return Err("rate_hz >= 1, proj_iters <= 64, bisect_iters <= 32, seg_max_samples <= 4096, shape_smooth_ticks <= 50".into());
        }
        if !(self.slow_window_s > 0.0) || !(self.slow_mm_s >= 0.0) || self.slow_band_mm.is_nan() {
            return Err("slow_window_s > 0, slow_mm_s >= 0, slow_band_mm a number".into());
        }
        let tau_ok = self.head_tau_s.iter().all(|x| x.1 >= 0.0) && self.head_cap_mm.iter().all(|x| x.1 >= 0.0);
        if !tau_ok {
            return Err("head_tau_s and head_cap_mm must be >= 0 (the requirement grows with the approach speed)".into());
        }
        let az = |t: &Vec<(f64, f64)>| t.iter().map(|x| x.0).collect::<Vec<_>>();
        if az(&self.head_static_mm) != az(&self.head_tau_s) || az(&self.head_static_mm) != az(&self.head_cap_mm) {
            return Err("head_static_mm, head_tau_s and head_cap_mm: the same regions".into());
        }
        if az(&self.slow_depth_mm) != az(&self.head_static_mm) || !self.slow_depth_mm.iter().all(|x| x.1 <= self.head_target_mm) {
            return Err("slow_depth_mm: the regions of head_static_mm, each value head_target_mm or less".into());
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn config_env_reads_the_older_name_when_the_new_one_is_unset() {
        // The only test that touches these variables (no test reads them in parallel).
        std::env::remove_var(CONFIG_ENV);
        std::env::remove_var(CONFIG_ENV_OLD);
        assert_eq!(config_env_path(), None);
        std::env::set_var(CONFIG_ENV_OLD, "old.json");
        assert_eq!(config_env_path(), Some(PathBuf::from("old.json")));
        std::env::set_var(CONFIG_ENV, "");
        assert_eq!(config_env_path(), Some(PathBuf::from("old.json")));
        std::env::set_var(CONFIG_ENV, "new.json");
        assert_eq!(config_env_path(), Some(PathBuf::from("new.json")));
        std::env::remove_var(CONFIG_ENV);
        std::env::remove_var(CONFIG_ENV_OLD);
    }
}
