//! Pollen's robot data, read from an installed `reachy_mini` package, and what this crate builds from it.
//!
//! Provided by Pollen Robotics (`reachy_mini`, Apache-2.0), read at run time and never copied here: the STL
//! meshes (`descriptions/reachy_mini/urdf/assets`), the URDF (`robot.urdf`) and the kinematics data
//! (`assets/kinematics_data.json`). Built by this crate from them:
//!
//! * geometry profiles ([`Profile`]): `pollen-coarse` (Pollen's coarse convex decomposition, placed as in the
//!   commented-out block of `robot_simple_collision.urdf`), `rim60` (60 convex pieces of the visual shell near the
//!   rim, built once by the Python setup tool `safeshell-build-geometry`, plus the exact hull of the visual head
//!   parts), or any list of meshes and placements;
//! * the rim band of the shell opening ([`Assets::lip_table`]) and the rod geometry ([`Assets::rod_geometry`]).

use crate::filter::KinParams;
use crate::geom::*;
use parry3d_f64::math::Vector;
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, OnceLock};

/// Rows of the rim band per degree of azimuth: the lip and the inner wall down to 25 mm below the crest.
pub const ROWS: usize = 26;
/// The lip: innermost point of the section within this distance of the local crest [mm].
pub const LIP_BAND_MM: f64 = 8.0;

/// Constant transforms of reachy_mini 1.15.1 / 1.16.0 (identical URDF), extracted from the URDF at the zero
/// configuration: the shell frame (`body_down_3dprint`) in the body frame, and `xl_330` in the SDK head frame.
pub const T_BD0: M4 = [
    [-3.673205103638111e-06, 0.999999999993254, 3.7403247506285933e-16, -2.45997e-07],
    [-0.999999999993254, -3.673205103638111e-06, -1.7763613739099805e-15, 6.93889e-18],
    [-1.7763600000000003e-15, -3.7403900000000004e-16, 1.0, 0.0348],
    [0.0, 0.0, 0.0, 1.0],
];
pub const T_HEAD_XL: M4 = [
    [0.4821578608305457, -0.7067890653204325, -0.5176610999319742, 0.020648186722822436],
    [0.17664703625971537, -0.5003124359757886, 0.8476339369023818, -0.021763696061853435],
    [-0.8580906839139851, -0.5001366648741535, -0.1163773802273768, -8.95792011124108e-08],
    [0.0, 0.0, 0.0, 1.0],
];
/// `head_z_offset` of kinematics_data.json
pub const HEAD_Z_OFFSET: f64 = 0.177;
/// URDF joint limits: yaw_body, then stewart_1..6 [rad] (identical in 1.15.1 and 1.16.0)
pub const JOINT_LIMITS: [[f64; 2]; 7] = [
    [-2.79253, 2.79253],
    [-0.837758, 1.39626],
    [-1.39626, 1.22173],
    [-0.837758, 1.39626],
    [-1.39626, 0.837758],
    [-1.22173, 1.39626],
    [-1.39626, 0.837758],
];
/// The daemon's automatic body yaw: relative head/body yaw within 65 degrees, body yaw within 160 degrees.
pub const MAX_RELATIVE_YAW_DEG: f64 = 65.0;
pub const MAX_BODY_YAW_DEG: f64 = 160.0;
/// Pollen's coarse shell blocks and their placement (commented-out block of robot_simple_collision.urdf)
pub const COARSE_SHELL_PIECES: [&str; 7] = ["front_0", "front_1", "front_2", "back_0", "back_1", "back_2", "back_3"];
const T_SHELL_XYZ: V3 = [0.0, 0.0, 0.195];
#[allow(clippy::approx_constant)] // the URDF's value, not pi
const T_SHELL_RPY: V3 = [5.72119e-18, 0.0, -3.14159];
/// Pollen's visual head parts forming the outside of the head, placed with the head visual origin (xl_330 frame)
pub const HEAD_PARTS: [&str; 8] = [
    "head_front_3dprint",
    "head_back_3dprint",
    "head_mic_3dprint",
    "glasses_dolder_3dprint",
    "antenna_holder_l_3dprint",
    "antenna_holder_r_3dprint",
    "lens_cap_d30_3dprint",
    "lens_cap_d40_3dprint",
];
const T_HEAD_VISUAL_XYZ: V3 = [-0.0535717, -0.0190178, 0.0256147];
const T_HEAD_VISUAL_RPY: V3 = [1.79194, -1.01151, -1.23139];
/// The rod's ball joint in the horn frame (`passive_i_x`; `motor_arm_length` = 0.04)
pub const BALL_IN_HORN: V3 = [0.04, 0.0, 0.007];

/// URDF origin (xyz, fixed-axis rpy) -> 4x4.
pub fn urdf_t(xyz: &V3, rpy: &V3) -> M4 {
    let (sr, cr) = rpy[0].sin_cos();
    let (sp, cp) = rpy[1].sin_cos();
    let (sy, cy) = rpy[2].sin_cos();
    [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0]],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1]],
        [-sp, cp * sr, cp * cr, xyz[2]],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

pub fn inv4(m: &M4) -> M4 {
    let n = nalgebra::Matrix4::from_fn(|i, j| m[i][j]);
    let v = n.try_inverse().unwrap_or(n);
    std::array::from_fn(|i| std::array::from_fn(|j| v[(i, j)]))
}

fn apply(t: &M4, p: &V3) -> V3 {
    add(&mv3(&rot(t), p), &pos(t))
}

/// Triangles of an STL file (binary or ASCII) [file units, metres for Pollen's meshes].
pub fn read_stl(path: &Path) -> Result<Vec<[V3; 3]>, String> {
    let b = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    if b.len() >= 84 {
        let n = u32::from_le_bytes([b[80], b[81], b[82], b[83]]) as usize;
        if b.len() == 84 + 50 * n {
            let f = |o: usize| f32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]) as f64;
            return Ok((0..n)
                .map(|i| {
                    let o = 84 + 50 * i + 12;
                    std::array::from_fn(|v| std::array::from_fn(|c| f(o + 12 * v + 4 * c)))
                })
                .collect());
        }
    }
    // ASCII: "vertex x y z" lines, three per facet (single precision, as the binary form and Pollen's loaders)
    let text = String::from_utf8_lossy(&b);
    let mut pts: Vec<V3> = vec![];
    for line in text.lines() {
        let mut it = line.split_whitespace();
        if it.next() == Some("vertex") {
            let v: Vec<f64> = it.filter_map(|x| x.parse::<f32>().ok()).map(|x| x as f64).collect();
            if v.len() != 3 {
                return Err(format!("{}: bad vertex line", path.display()));
            }
            pts.push([v[0], v[1], v[2]]);
        }
    }
    if pts.is_empty() || pts.len() % 3 != 0 {
        return Err(format!("{}: not an STL file", path.display()));
    }
    Ok(pts.chunks(3).map(|c| [c[0], c[1], c[2]]).collect())
}

/// Distinct vertices of a triangle list (exact duplicates removed, first-seen order).
fn distinct(tris: &[[V3; 3]]) -> Vec<V3> {
    let mut seen = std::collections::HashSet::new();
    let mut out = vec![];
    for p in tris.iter().flatten() {
        if seen.insert(p.map(f64::to_bits)) {
            out.push(*p);
        }
    }
    out
}

/// Convex hull vertices of a point set.
pub fn hull_points(pts: &[V3]) -> Result<Vec<V3>, String> {
    let v: Vec<Vector> = pts.iter().map(|p| Vector::new(p[0], p[1], p[2])).collect();
    let (h, _) = parry3d_f64::transformation::try_convex_hull(&v).map_err(|e| format!("convex hull: {e:?}"))?;
    Ok(h.iter().map(|p| [p.x, p.y, p.z]).collect())
}

/// One convex piece of a profile: the hull of the vertices of `sources`, placed by `placement` in its link frame.
#[derive(Clone, Debug)]
pub struct PieceSpec {
    pub name: String,
    pub sources: Vec<PathBuf>,
    pub placement: M4,
}

/// A geometry profile before its hulls are computed: head pieces in the `xl_330` link frame, shell pieces in the
/// `body_down_3dprint` link frame, and the kinematic constants.
#[derive(Clone, Debug)]
pub struct ProfileSpec {
    pub name: String,
    pub head: Vec<PieceSpec>,
    pub shell: Vec<PieceSpec>,
    pub t_bd0: M4,
    pub t_head_xl: M4,
    pub z_offset: f64,
}

/// A geometry profile: the convex head hull in the SDK head frame and the convex shell pieces in the shell frame
/// (hull vertices [m]).
#[derive(Clone, Debug)]
pub struct Profile {
    pub name: String,
    pub head: Vec<V3>,
    pub shell: Vec<(String, Vec<V3>)>,
    pub t_bd0: M4,
    pub z_offset: f64,
    /// largest distance from the SDK head origin to a head point [mm] (displacement bounds)
    pub head_radius_mm: f64,
}

impl Profile {
    pub fn build(spec: &ProfileSpec) -> Result<Profile, String> {
        let piece = |p: &PieceSpec, pre: &M4| -> Result<Vec<V3>, String> {
            let mut tris = vec![];
            for s in &p.sources {
                tris.extend(read_stl(s)?);
            }
            let t = mm4(pre, &p.placement);
            let pts: Vec<V3> = distinct(&tris).iter().map(|v| apply(&t, v)).collect();
            hull_points(&pts).map_err(|e| format!("piece {}: {e}", p.name))
        };
        if spec.head.len() != 1 {
            return Err(format!("profile {}: one convex head piece expected, got {}", spec.name, spec.head.len()));
        }
        let head = piece(&spec.head[0], &spec.t_head_xl)?;
        let eye = urdf_t(&[0.0; 3], &[0.0; 3]);
        let mut shell = vec![];
        for p in &spec.shell {
            shell.push((p.name.clone(), piece(p, &eye)?));
        }
        if shell.is_empty() {
            return Err(format!("profile {}: no shell piece", spec.name));
        }
        let head_radius_mm = head.iter().map(norm).fold(0.0, f64::max) * 1e3;
        Ok(Profile { name: spec.name.clone(), head, shell, t_bd0: spec.t_bd0, z_offset: spec.z_offset, head_radius_mm })
    }

    /// The clearance queries of this profile.
    pub fn core(&self) -> Result<crate::Core, String> {
        let shell: Vec<Vec<V3>> = self.shell.iter().map(|s| s.1.clone()).collect();
        crate::Core::new(&self.head, &shell, inv4(&self.t_bd0), self.z_offset)
    }
}

/// Rod geometry from the URDF: the stewart_i joint frames at angle 0 (shell frame) and the head-end ball centres
/// (SDK head frame).
#[derive(Clone, Copy, Debug)]
pub struct RodGeometry {
    pub t_motor: [M4; 6],
    pub head_ball: [V3; 6],
}

/// An installed `reachy_mini` package (the directory of its `__init__.py`).
#[derive(Clone, Debug)]
pub struct Assets {
    pub root: PathBuf,
}

/// rim band tables per mesh path (computed once per process)
fn lip_cache() -> &'static Mutex<HashMap<PathBuf, Arc<Vec<[[f64; 3]; ROWS]>>>> {
    static C: OnceLock<Mutex<HashMap<PathBuf, Arc<Vec<[[f64; 3]; ROWS]>>>>> = OnceLock::new();
    C.get_or_init(Default::default)
}

fn attr<'a>(n: &roxmltree::Node<'a, 'a>, k: &str) -> Result<&'a str, String> {
    n.attribute(k).ok_or_else(|| format!("URDF: missing attribute {k}"))
}

fn floats3(s: &str) -> Result<V3, String> {
    let v: Vec<f64> = s.split_whitespace().map(|x| x.parse::<f64>().map_err(|e| e.to_string())).collect::<Result<_, _>>()?;
    v.try_into().map_err(|_| format!("URDF: 3 values expected in {s:?}"))
}

fn origin(n: &roxmltree::Node) -> Result<M4, String> {
    match n.children().find(|c| c.has_tag_name("origin")) {
        Some(o) => Ok(urdf_t(&floats3(o.attribute("xyz").unwrap_or("0 0 0"))?, &floats3(o.attribute("rpy").unwrap_or("0 0 0"))?)),
        None => Ok(urdf_t(&[0.0; 3], &[0.0; 3])),
    }
}

impl Assets {
    /// `root`: the `reachy_mini` package directory (holding `assets/kinematics_data.json` and `descriptions/`).
    pub fn new(root: impl Into<PathBuf>) -> Result<Assets, String> {
        let a = Assets { root: root.into() };
        for p in [a.kinematics_path(), a.urdf_path()] {
            if !p.exists() {
                return Err(format!("{} not found: not a reachy_mini package directory", p.display()));
            }
        }
        Ok(a)
    }

    pub fn mesh_dir(&self) -> PathBuf {
        self.root.join("descriptions/reachy_mini/urdf/assets")
    }

    pub fn urdf_path(&self) -> PathBuf {
        self.root.join("descriptions/reachy_mini/urdf/robot.urdf")
    }

    pub fn kinematics_path(&self) -> PathBuf {
        self.root.join("assets/kinematics_data.json")
    }

    /// The daemon's kinematics (kinematics_data.json) with the URDF joint limits and the automatic body yaw limits.
    pub fn kinematics(&self) -> Result<KinParams, String> {
        let p = self.kinematics_path();
        let d: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&p).map_err(|e| format!("{}: {e}", p.display()))?)
            .map_err(|e| format!("{}: {e}", p.display()))?;
        let num = |v: &serde_json::Value, k: &str| v[k].as_f64().ok_or_else(|| format!("kinematics_data.json: {k}"));
        let mut branches = vec![];
        for m in d["motors"].as_array().ok_or("kinematics_data.json: motors")? {
            let bp: Vec<f64> = serde_json::from_value(m["branch_position"].clone()).map_err(|e| e.to_string())?;
            let t: Vec<Vec<f64>> = serde_json::from_value(m["T_motor_world"].clone()).map_err(|e| e.to_string())?;
            if bp.len() != 3 || t.len() != 4 || t.iter().any(|r| r.len() != 4) {
                return Err("kinematics_data.json: bad motor".into());
            }
            let tm: M4 = std::array::from_fn(|i| std::array::from_fn(|j| t[i][j]));
            let sol = if m["solution"].as_bool().unwrap_or(m["solution"].as_f64().unwrap_or(0.0) != 0.0) { 1.0 } else { -1.0 };
            branches.push(([bp[0], bp[1], bp[2]], inv4(&tm), sol));
        }
        if branches.len() != 6 {
            return Err("kinematics_data.json: 6 motors expected".into());
        }
        Ok(KinParams {
            motor_arm_length: num(&d, "motor_arm_length")?,
            rod_length: num(&d, "rod_length")?,
            head_z_offset: num(&d, "head_z_offset")?,
            branches,
            joint_limits: JOINT_LIMITS,
            max_relative_yaw: MAX_RELATIVE_YAW_DEG.to_radians(),
            max_body_yaw: MAX_BODY_YAW_DEG.to_radians(),
        })
    }

    fn urdf(&self) -> Result<String, String> {
        let p = self.urdf_path();
        std::fs::read_to_string(&p).map_err(|e| format!("{}: {e}", p.display()))
    }

    /// Rod geometry (stewart_i joints, closing_i_2 frames, passive_7 at the xl_330 origin), checked against the
    /// kinematics data's ball offset.
    pub fn rod_geometry(&self) -> Result<RodGeometry, String> {
        let text = self.urdf()?;
        let doc = roxmltree::Document::parse(&text).map_err(|e| format!("URDF: {e}"))?;
        let joint = |name: &str| {
            doc.descendants().find(|n| n.has_tag_name("joint") && n.attribute("name") == Some(name)).ok_or_else(|| format!("URDF: joint {name} not found"))
        };
        let mut t_motor = [[[0.0; 4]; 4]; 6];
        let mut head = [[0.0; 3]; 6];
        for i in 1..=6 {
            let j = joint(&format!("stewart_{i}"))?;
            let axis = j.children().find(|c| c.has_tag_name("axis")).map(|a| a.attribute("xyz").unwrap_or("")).unwrap_or("");
            if floats3(axis)? != [0.0, 0.0, 1.0] {
                return Err(format!("stewart_{i}: unexpected axis {axis}"));
            }
            let parent = j.children().find(|c| c.has_tag_name("parent")).map(|p| attr(&p, "link")).transpose()?;
            if parent != Some("body_down_3dprint") {
                return Err(format!("stewart_{i}: unexpected parent"));
            }
            let px = pos(&origin(&joint(&format!("passive_{i}_x"))?)?);
            if (0..3).any(|k| (px[k] - BALL_IN_HORN[k]).abs() > 1e-6) {
                return Err(format!("passive_{i}_x at {px:?}, expected {BALL_IN_HORN:?}"));
            }
            t_motor[i - 1] = origin(&j)?;
            if i <= 5 {
                head[i - 1] = pos(&origin(&joint(&format!("closing_{i}_2_frame"))?)?);
            }
        }
        Ok(RodGeometry { t_motor, head_ball: head.map(|p| apply(&T_HEAD_XL, &p)) })
    }

    /// Path and placement (shell frame) of the visual shell `body_top_3dprint.stl` (URDF visual of body_down_3dprint).
    fn shell_visual(&self) -> Result<(PathBuf, M4), String> {
        let text = self.urdf()?;
        let doc = roxmltree::Document::parse(&text).map_err(|e| format!("URDF: {e}"))?;
        let link = doc.descendants().find(|n| n.has_tag_name("link") && n.attribute("name") == Some("body_down_3dprint")).ok_or("URDF: body_down_3dprint not found")?;
        for v in link.children().filter(|c| c.has_tag_name("visual")) {
            let mesh = v.descendants().find(|c| c.has_tag_name("mesh"));
            if mesh.and_then(|m| m.attribute("filename")).is_some_and(|f| f.rsplit('/').next() == Some("body_top_3dprint.stl")) {
                return Ok((self.mesh_dir().join("body_top_3dprint.stl"), origin(&v)?));
            }
        }
        Err("URDF: body_top_3dprint visual not found".into())
    }

    /// The rim band of the shell opening, shell frame [m] (360, ROWS): per degree of azimuth about the shell axis,
    /// the innermost point of Pollen's visual shell at each depth 0, 1, ... ROWS-1 mm below the local crest (NaN
    /// where the section has no wall at that depth). Row 0 is the lip itself. Computed once per process.
    pub fn lip_table(&self) -> Result<Arc<Vec<[[f64; 3]; ROWS]>>, String> {
        let (path, t) = self.shell_visual()?;
        if let Some(v) = lip_cache().lock().unwrap().get(&path) {
            return Ok(v.clone());
        }
        let tris: Vec<[V3; 3]> = read_stl(&path)?.iter().map(|tr| tr.map(|v| apply(&t, &v))).collect();
        let v = Arc::new(lip_table_of(&tris));
        lip_cache().lock().unwrap().insert(path, v.clone());
        Ok(v)
    }

    fn mesh(&self, name: &str) -> PathBuf {
        self.mesh_dir().join(format!("{name}.stl"))
    }

    /// Pollen's coarse convex decomposition: one head hull, seven shell blocks.
    pub fn pollen_coarse_spec(&self) -> ProfileSpec {
        let coarse = self.mesh_dir().join("collision/coarse");
        let ts = urdf_t(&T_SHELL_XYZ, &T_SHELL_RPY);
        let th = urdf_t(&T_HEAD_VISUAL_XYZ, &T_HEAD_VISUAL_RPY);
        ProfileSpec {
            name: "pollen-coarse".into(),
            head: vec![PieceSpec { name: "head".into(), sources: vec![coarse.join("head_one_3dprint_collider_0.stl")], placement: th }],
            shell: COARSE_SHELL_PIECES
                .iter()
                .map(|s| PieceSpec { name: s.to_string(), sources: vec![coarse.join(format!("body_top_3dprint_collider_{s}.stl"))], placement: ts })
                .collect(),
            t_bd0: T_BD0,
            t_head_xl: T_HEAD_XL,
            z_offset: HEAD_Z_OFFSET,
        }
    }

    /// The exact hull of Pollen's visual head parts (never smaller than the real head), xl_330 frame.
    pub fn exact_head_spec(&self) -> PieceSpec {
        PieceSpec { name: "head_hull".into(), sources: HEAD_PARTS.iter().map(|n| self.mesh(n)).collect(), placement: urdf_t(&T_HEAD_VISUAL_XYZ, &T_HEAD_VISUAL_RPY) }
    }

    /// Pollen's fine convex shell blocks, as shipped (no build), and the exact head hull.
    pub fn pollen_fine_spec(&self) -> ProfileSpec {
        let mut sp = self.pollen_coarse_spec();
        sp.name = "pollen-fine".into();
        sp.head = vec![self.exact_head_spec()];
        for p in &mut sp.shell {
            p.sources = vec![self.mesh_dir().join(format!("collision/fine/body_top_3dprint_collider_{}.stl", p.name))];
        }
        sp
    }

    /// rim60: the convex pieces `piece_*.stl` of `pieces_dir` (shell frame, built by safeshell-build-geometry)
    /// and the exact head hull.
    pub fn rim60_spec(&self, pieces_dir: &Path) -> Result<ProfileSpec, String> {
        let mut files: Vec<PathBuf> = std::fs::read_dir(pieces_dir)
            .map_err(|e| format!("{}: {e}", pieces_dir.display()))?
            .filter_map(|e| e.ok().map(|e| e.path()))
            .filter(|p| p.file_name().and_then(|n| n.to_str()).is_some_and(|n| n.starts_with("piece_") && n.ends_with(".stl")))
            .collect();
        files.sort();
        if files.is_empty() {
            return Err(format!("no rim60 pieces in {}", pieces_dir.display()));
        }
        let eye = urdf_t(&[0.0; 3], &[0.0; 3]);
        Ok(ProfileSpec {
            name: "rim60".into(),
            head: vec![self.exact_head_spec()],
            shell: files
                .into_iter()
                .map(|f| PieceSpec { name: f.file_stem().unwrap().to_string_lossy().into_owned(), sources: vec![f], placement: eye })
                .collect(),
            t_bd0: T_BD0,
            t_head_xl: T_HEAD_XL,
            z_offset: HEAD_Z_OFFSET,
        })
    }

    pub fn rim60(&self, pieces_dir: impl AsRef<Path>) -> Result<Profile, String> {
        Profile::build(&self.rim60_spec(pieces_dir.as_ref())?)
    }

    pub fn pollen_coarse(&self) -> Result<Profile, String> {
        Profile::build(&self.pollen_coarse_spec())
    }
}

/// The rim band (see `Assets::lip_table`) of a triangle soup in the shell frame.
pub fn lip_table_of(p: &[[V3; 3]]) -> Vec<[[f64; 3]; ROWS]> {
    let nan = [f64::NAN; 3];
    let mut out = vec![[nan; ROWS]; 360];
    for (deg, row) in out.iter_mut().enumerate() {
        let th = (deg as f64).to_radians();
        let n = [-th.sin(), th.cos(), 0.0];
        let u = [th.cos(), th.sin(), 0.0];
        // the section polyline: per triangle crossed by the plane, its two crossing points (edges in order)
        let mut seg: Vec<[V3; 2]> = vec![];
        for tr in p {
            let s = [0, 1, 2].map(|k| tr[k][0] * n[0] + tr[k][1] * n[1] + tr[k][2] * n[2]);
            let mut pts: Vec<V3> = vec![];
            for (a, b) in [(0, 1), (1, 2), (2, 0)] {
                if s[a] * s[b] < 0.0 {
                    let t = s[a] / (s[a] - s[b]);
                    pts.push(std::array::from_fn(|c| tr[a][c] + t * (tr[b][c] - tr[a][c])));
                }
            }
            if pts.len() == 2 {
                seg.push([pts[0], pts[1]]);
            }
        }
        let rr = |q: &V3| q[0] * u[0] + q[1] * u[1] + q[2] * u[2];
        seg.retain(|s| rr(&s[0]) > 0.0 && rr(&s[1]) > 0.0);
        if seg.is_empty() {
            continue;
        }
        let crest = seg.iter().flat_map(|s| [s[0][2], s[1][2]]).fold(f64::NEG_INFINITY, f64::max);
        // row 0: the innermost section point within LIP_BAND_MM of the crest (first minimum, flattened order)
        let mut best = (f64::INFINITY, None);
        for s in &seg {
            for q in s {
                let v = if q[2] >= crest - LIP_BAND_MM * 1e-3 { rr(q) } else { f64::INFINITY };
                if v < best.0 || best.1.is_none() {
                    best = (v, Some(*q));
                }
            }
        }
        row[0] = best.1.unwrap();
        for (k, cell) in row.iter_mut().enumerate().skip(1) {
            let z = crest - k as f64 * 1e-3;
            let mut r = f64::INFINITY;
            let mut any = false;
            for s in &seg {
                let (z0, z1) = (s[0][2], s[1][2]);
                if z0.min(z1) <= z && z0.max(z1) >= z && z0 != z1 {
                    any = true;
                    let f = (z - z0) / (z1 - z0);
                    let (r0, r1) = (rr(&s[0]), rr(&s[1]));
                    r = r.min(r0 + f * (r1 - r0));
                }
            }
            if any {
                *cell = [r * u[0], r * u[1], z];
            }
        }
    }
    out
}
