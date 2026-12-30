//! Head/shell signed clearance (parry3d GJK/EPA on convex hulls).
//!
//! Geometry (a `Profile`, built once):
//! * one convex head hull, expressed in the SDK *head* frame;
//! * N convex shell pieces, expressed in the *body_down* frame (rotating body).
//!
//! A query takes the SDK head pose (z offset removed, the convention of `create_head_pose`) in the rotating
//! body frame and returns the signed minimum distance (mm): > 0 separated, < 0 penetration depth (GJK + EPA
//! via parry's `contact`; plain `distance` would give 0 on overlap).

use parry3d_f64::math::{Matrix, Pose, Rotation, Vector};
use parry3d_f64::query;
use parry3d_f64::shape::SupportMap;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, OnceLock};

use crate::geom::{self, M4};

/// Result of one query. Lengths in millimetres, vectors in the body_down frame.
#[derive(Clone, Copy, Debug)]
pub struct Hit {
    pub signed_mm: f64,
    pub witness_head: [f64; 3],
    pub witness_shell: [f64; 3],
    /// Unit vector; moving the head along it increases the clearance.
    pub normal: [f64; 3],
    /// Index of the closest shell piece, -1 if the sphere quick-accept fired.
    pub piece: i64,
}

/// Convex hull with a hill-climbing support function on its vertex graph (exact on a convex polytope:
/// a vertex with no better neighbour maximises the linear function). parry's ConvexPolyhedron scans every
/// vertex, which is slow for the 2,233-vertex exact head hull. The last maximiser warm-starts the next call.
pub struct Hull {
    pts: Vec<Vector>,
    adj_off: Vec<u32>,
    adj: Vec<u32>,
    start: AtomicU32,
    /// large hulls: the maximising vertex for the centre direction of each cell of a cube map of directions,
    /// a start near the maximiser for any direction (the climb stays exact from any start)
    lut: Vec<u32>,
}

/// cells per cube-map face side (Hull::lut)
const LUT_N: usize = 8;

/// Cube-map cell of a direction.
fn lut_cell(d: Vector) -> usize {
    let a = [d.x.abs(), d.y.abs(), d.z.abs()];
    let (f, u, v, m) = if a[0] >= a[1] && a[0] >= a[2] {
        (if d.x >= 0.0 { 0 } else { 1 }, d.y, d.z, a[0])
    } else if a[1] >= a[2] {
        (if d.y >= 0.0 { 2 } else { 3 }, d.x, d.z, a[1])
    } else {
        (if d.z >= 0.0 { 4 } else { 5 }, d.x, d.y, a[2])
    };
    if !(m > 0.0) {
        return 0;
    }
    let c = |x: f64| ((((x / m) + 1.0) * 0.5 * LUT_N as f64) as usize).min(LUT_N - 1);
    (f * LUT_N + c(u)) * LUT_N + c(v)
}

impl Hull {
    pub(crate) fn new(points: &[Vector]) -> Option<Hull> {
        let (pts, tris) = parry3d_f64::transformation::try_convex_hull(points).ok()?;
        if pts.len() < 4 || tris.is_empty() {
            return None;
        }
        let mut nb: Vec<Vec<u32>> = vec![vec![]; pts.len()];
        for t in &tris {
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                if !nb[a as usize].contains(&b) {
                    nb[a as usize].push(b);
                }
                if !nb[b as usize].contains(&a) {
                    nb[b as usize].push(a);
                }
            }
        }
        let mut adj_off = vec![0u32];
        let mut adj = vec![];
        for n in nb {
            adj.extend(n);
            adj_off.push(adj.len() as u32);
        }
        let mut lut = vec![];
        if pts.len() > 256 {
            for f in 0..6 {
                for iu in 0..LUT_N {
                    for iv in 0..LUT_N {
                        let (u, v) = ((iu as f64 + 0.5) / LUT_N as f64 * 2.0 - 1.0, (iv as f64 + 0.5) / LUT_N as f64 * 2.0 - 1.0);
                        let sgn = if f % 2 == 0 { 1.0 } else { -1.0 };
                        let d = match f / 2 {
                            0 => Vector::new(sgn, u, v),
                            1 => Vector::new(u, sgn, v),
                            _ => Vector::new(u, v, sgn),
                        };
                        let best = (0..pts.len()).max_by(|&a, &b| pts[a].dot(d).total_cmp(&pts[b].dot(d))).unwrap_or(0);
                        debug_assert_eq!(lut.len(), lut_cell(d));
                        lut.push(best as u32);
                    }
                }
            }
        }
        Some(Hull { pts, adj_off, adj, start: AtomicU32::new(0), lut })
    }
}

impl Clone for Hull {
    fn clone(&self) -> Self {
        Hull { pts: self.pts.clone(), adj_off: self.adj_off.clone(), adj: self.adj.clone(), start: AtomicU32::new(0), lut: self.lut.clone() }
    }
}

impl SupportMap for Hull {
    fn local_support_point(&self, dir: Vector) -> Vector {
        self.climb(dir, &self.start)
    }
}

/// The head hull with its own warm start for one shell piece (the head's support directions toward a given
/// piece change little from one query to the next).
struct HeadFor<'a>(&'a Hull, &'a AtomicU32);

impl SupportMap for HeadFor<'_> {
    fn local_support_point(&self, dir: Vector) -> Vector {
        self.0.climb(dir, self.1)
    }
}

impl Hull {
    fn climb(&self, dir: Vector, start: &AtomicU32) -> Vector {
        let mut i = start.load(Ordering::Relaxed) as usize;
        let mut best = self.pts[i].dot(dir);
        if !self.lut.is_empty() {
            let j = self.lut[lut_cell(dir)] as usize;
            let dj = self.pts[j].dot(dir);
            if dj > best {
                (i, best) = (j, dj);
            }
        }
        loop {
            let mut moved = false;
            for &j in &self.adj[self.adj_off[i] as usize..self.adj_off[i + 1] as usize] {
                let d = self.pts[j as usize].dot(dir);
                if d > best {
                    best = d;
                    i = j as usize;
                    moved = true;
                }
            }
            if !moved {
                break;
            }
        }
        start.store(i as u32, Ordering::Relaxed);
        self.pts[i]
    }
}

#[derive(Clone)]
struct Sphere {
    c: Vector,
    r: f64,
}

type PieceAzimuths = Vec<Option<(f64, f64, f64)>>;

pub struct Core {
    head: Hull,
    head_start: Vec<AtomicU32>,
    /// warm starts of the head support for the centre-line direction of each piece (stage-1 bounds)
    head_start_c: Vec<AtomicU32>,
    head_sphere: Sphere,
    shell: Vec<Hull>,
    shell_sphere: Vec<Sphere>,
    piece_azimuths: Arc<OnceLock<PieceAzimuths>>,
    shell_id: Pose,
    t_bd0_inv: M4,
    t_bd0: M4,
    z_offset: f64,
    /// narrow-phase calls since creation (cost accounting)
    pub calls: u64,
    /// last GJK/EPA normal per shell piece (shell frame, from the head toward the piece): the warm-started
    /// separating direction of the stage-1 bound
    normals: Vec<Option<Vector>>,
    /// `best_contact`: the per-piece contacts of the last pose queried (a second query on the same pose, e.g.
    /// the minimum distance then the regional slack, reuses them)
    cache: Option<(M4, Vec<Option<Option<Contact>>>)>,
}

use crate::geom::mm4;

impl Clone for Core {
    fn clone(&self) -> Self {
        let z = |n: usize| (0..n).map(|_| AtomicU32::new(0)).collect::<Vec<_>>();
        Core {
            head: self.head.clone(),
            head_start: z(self.shell.len()),
            head_start_c: z(self.shell.len()),
            head_sphere: self.head_sphere.clone(),
            shell: self.shell.clone(),
            shell_sphere: self.shell_sphere.clone(),
            piece_azimuths: self.piece_azimuths.clone(),
            shell_id: self.shell_id,
            t_bd0_inv: self.t_bd0_inv,
            t_bd0: self.t_bd0,
            z_offset: self.z_offset,
            calls: 0,
            normals: vec![None; self.shell.len()],
            cache: None,
        }
    }
}

/// A contact in the SDK body frame (z offset removed).
#[derive(Clone, Copy, Debug)]
pub struct Contact {
    pub signed_mm: f64,
    /// closest (or deepest) point on the head, body frame [m]
    pub witness_head: [f64; 3],
    /// unit vector, body frame: translating the head along it increases the clearance
    pub normal: [f64; 3],
    /// closest point on the shell piece, body frame [m]
    pub witness_shell: [f64; 3],
    /// index of the shell piece (-1: unknown, a bound with no witness)
    pub piece: i64,
}

impl Contact {
    /// A distance (or a lower bound of it) with no witness.
    pub fn bound(signed_mm: f64) -> Contact {
        Contact { signed_mm, witness_head: [f64::NAN; 3], normal: [f64::NAN; 3], witness_shell: [f64::NAN; 3], piece: -1 }
    }
}

fn to_pose(m: &M4) -> Pose {
    let rot = Matrix::from_cols_array(&[
        m[0][0], m[1][0], m[2][0], m[0][1], m[1][1], m[2][1], m[0][2], m[1][2], m[2][2],
    ]);
    // re-orthonormalise through the quaternion
    Pose::from_parts(Vector::new(m[0][3], m[1][3], m[2][3]), Rotation::from_mat3(&rot).normalize())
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

fn bounding_sphere(pts: &[Vector]) -> Sphere {
    let c = pts.iter().fold(Vector::ZERO, |a, p| a + *p) / pts.len() as f64;
    let r = pts.iter().map(|p| (*p - c).length()).fold(0.0, f64::max);
    Sphere { c, r }
}

impl Core {
    pub fn new(
        head_pts: &[[f64; 3]],
        shell_pieces: &[Vec<[f64; 3]>],
        t_bd0_inv: M4,
        z_offset: f64,
    ) -> Result<Self, String> {
        let v = |p: &[f64; 3]| Vector::new(p[0], p[1], p[2]);
        let hp: Vec<Vector> = head_pts.iter().map(v).collect();
        let head = Hull::new(&hp).ok_or("degenerate head hull")?;
        let head_sphere = bounding_sphere(&hp);
        if shell_pieces.is_empty() {
            return Err("no shell piece".into());
        }
        let mut shell = vec![];
        let mut shell_sphere = vec![];
        for (i, s) in shell_pieces.iter().enumerate() {
            let sp: Vec<Vector> = s.iter().map(v).collect();
            shell.push(Hull::new(&sp).ok_or(format!("degenerate shell piece {i}"))?);
            shell_sphere.push(bounding_sphere(&sp));
        }
        let inv = nalgebra::Matrix4::from_fn(|i, j| t_bd0_inv[i][j]).try_inverse().ok_or("t_bd0_inv is singular")?;
        let t_bd0 = std::array::from_fn(|i| std::array::from_fn(|j| inv[(i, j)]));
        let head_start = (0..shell.len()).map(|_| AtomicU32::new(0)).collect();
        let normals = vec![None; shell.len()];
        let head_start_c = (0..shell.len()).map(|_| AtomicU32::new(0)).collect();
        Ok(Core { head, head_start, head_start_c, head_sphere, shell, shell_sphere, piece_azimuths: Arc::default(), shell_id: Pose::IDENTITY, t_bd0_inv, t_bd0, z_offset, calls: 0, normals, cache: None })
    }

    /// GJK/EPA contact between the head at `pose_h` (shell frame) and shell piece `i`, world (shell) frame.
    fn contact(&self, pose_h: &Pose, i: usize) -> Option<query::Contact> {
        let pos12 = pose_h.inverse() * self.shell_id;
        let c = query::contact::contact_support_map_support_map(&pos12, &HeadFor(&self.head, &self.head_start[i]), &self.shell[i], 10.0)?;
        Some(query::Contact::new(*pose_h * c.point1, c.point2, pose_h.rotation * c.normal1, c.normal2, c.dist))
    }

    /// Head pose in the rotating body frame (SDK convention) -> head pose in the shell frame.
    fn head_in_shell(&self, t_body: &M4) -> M4 {
        let mut t = *t_body;
        t[2][3] += self.z_offset;
        mm4(&self.t_bd0_inv, &t)
    }

    /// Hits with the shell pieces, nearest-first with the sphere lower bounds. `within_mm = None`: the
    /// minimum only (exact pruning). `Some(w)`: every piece within `w` of the minimum, sorted by distance.
    fn hits(&mut self, m: &M4, within_mm: Option<f64>) -> Vec<Hit> {
        let pose_h = to_pose(m);
        let hc = pose_h * self.head_sphere.c;
        let mut order: Vec<(f64, usize)> = self
            .shell_sphere
            .iter()
            .enumerate()
            .map(|(i, s)| ((hc - s.c).length() - self.head_sphere.r - s.r, i))
            .collect();
        order.sort_by(|a, b| a.0.total_cmp(&b.0));
        let w = within_mm.unwrap_or(0.0);
        let mut best = f64::INFINITY;
        let mut out: Vec<Hit> = vec![];
        for (lb, i) in order {
            let lb = lb * 1e3;
            if (within_mm.is_none() && lb >= best) || lb > best + w {
                break;
            }
            // Tighter bounds, still exact pruning (separating axes, two hill-climbing support calls each, no GJK):
            // along the last GJK normal of this piece (nearly exact while the pose moves little), then along the
            // unit vector between the sphere centres.
            let prune = |lb2: f64| (within_mm.is_none() && lb2 >= best) || lb2 > best + w;
            if let Some(nv) = self.normals[i] {
                if prune(self.sat_mm(&pose_h, i, nv).0) {
                    continue;
                }
            }
            if let Some(nv) = (self.shell_sphere[i].c - hc).try_normalize() {
                if prune(self.sat_mm_from(&pose_h, i, nv, &self.head_start_c[i]).0) {
                    continue;
                }
            }
            self.calls += 1;
            let Some(c) = self.contact(&pose_h, i) else { continue };
            self.normals[i] = Some(c.normal1);
            let d = c.dist * 1e3;
            let n = -c.normal1;
            let h = Hit {
                signed_mm: d,
                witness_head: [c.point1.x * 1e3, c.point1.y * 1e3, c.point1.z * 1e3],
                witness_shell: [c.point2.x * 1e3, c.point2.y * 1e3, c.point2.z * 1e3],
                normal: [n.x, n.y, n.z],
                piece: i as i64,
            };
            if within_mm.is_none() {
                if d < best {
                    best = d;
                    out = vec![h];
                }
            } else {
                best = best.min(d);
                out.push(h);
            }
        }
        if within_mm.is_some() {
            out.retain(|h| h.signed_mm <= best + w);
            out.sort_by(|a, b| a.signed_mm.total_cmp(&b.signed_mm));
        }
        out
    }

    /// Separating-axis bound along the unit vector `n` (shell frame, from the head toward piece `i`): the
    /// signed distance (and minus the penetration depth) is at least min_piece(n.y) - max_head(n.x) [mm].
    /// Also returns the distance between the two support points [mm], an upper bound of the distance.
    fn sat_mm(&self, pose_h: &Pose, i: usize, n: Vector) -> (f64, f64) {
        self.sat_mm_from(pose_h, i, n, &self.head_start[i])
    }

    fn sat_mm_from(&self, pose_h: &Pose, i: usize, n: Vector, start: &AtomicU32) -> (f64, f64) {
        let hs = *pose_h * self.head.climb(pose_h.rotation.inverse() * n, start);
        let ps = self.shell[i].local_support_point(-n);
        ((n.dot(ps) - n.dot(hs)) * 1e3, (ps - hs).length() * 1e3)
    }

    /// Stage 1 of the cascade, per shell piece, no narrow phase: calls `f(piece, lb, dabs)` for every piece
    /// whose bounding-sphere bound is below `far_mm` (the others are at least `far_mm` away), until `f`
    /// returns false. `lb` [mm] is the best of three exact lower bounds of the signed distance: the bounding
    /// spheres, the separating axis along the last GJK normal of that piece (warm start: nearly exact while
    /// the pose moves little) and along the line between the sphere centres. `dabs` [mm] bounds the size of
    /// the signed distance: |d| <= dabs (an upper bound of d >= 0 from the support points, -lb for d < 0).
    pub fn for_each_piece_bound(&self, t_body: &M4, far_mm: f64, mut f: impl FnMut(usize, f64, f64) -> bool) {
        let pose_h = to_pose(&self.head_in_shell(t_body));
        let hc = pose_h * self.head_sphere.c;
        for i in 0..self.shell.len() {
            if self.sphere_mm(hc, i) >= far_mm {
                continue;
            }
            let (lb, dabs) = self.refine(&pose_h, hc, i);
            if !f(i, lb, dabs) {
                return;
            }
        }
    }

    /// Bounding-sphere lower bound [mm] of the distance to piece `i` (head sphere centre `hc`, shell frame).
    fn sphere_mm(&self, hc: Vector, i: usize) -> f64 {
        let s = &self.shell_sphere[i];
        ((hc - s.c).length() - self.head_sphere.r - s.r) * 1e3
    }

    /// (lower bound, bound of |d|) [mm] of the signed distance to piece `i` (see for_each_piece_bound).
    fn refine(&self, pose_h: &Pose, hc: Vector, i: usize) -> (f64, f64) {
        let s = &self.shell_sphere[i];
        let dc = (hc - s.c).length();
        let (mut lb, mut ub) = ((dc - self.head_sphere.r - s.r) * 1e3, (dc + self.head_sphere.r + s.r) * 1e3);
        if let Some(n) = self.normals[i] {
            let (l, u) = self.sat_mm(pose_h, i, n);
            (lb, ub) = (lb.max(l), ub.min(u));
        }
        if self.normals[i].is_none() {
            if let Some(n) = (s.c - hc).try_normalize() {
                let (l, u) = self.sat_mm_from(pose_h, i, n, &self.head_start_c[i]);
                (lb, ub) = (lb.max(l), ub.min(u));
            }
        }
        (lb, ub.max(-lb).max(0.0))
    }

    /// The contact (body frame) minimising `val` over the shell pieces, exact, with the narrow phase run in the
    /// order of per-piece lower bounds and only on the pieces whose bound is below the best value found
    /// (best-first; a piece is refined from its sphere bound to its separating-axis bounds only when it
    /// reaches the front). `key(piece, lb, dabs)` must be a lower bound of `val` of that piece's contact,
    /// given a lower bound `lb` [mm] of its signed distance and |d| <= dabs [mm] (None: unknown).
    pub fn best_contact(&mut self, t_body: &M4, key: impl Fn(usize, f64, Option<f64>) -> f64,
                        val: impl Fn(&Contact) -> f64) -> Option<(f64, Contact)> {
        let pose_h = to_pose(&self.head_in_shell(t_body));
        let hc = pose_h * self.head_sphere.c;
        // sphere-level keys, sorted once; refined keys in a short list
        let mut sq: Vec<(f64, usize)> = (0..self.shell.len()).map(|i| (key(i, self.sphere_mm(hc, i), None), i)).collect();
        sq.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        let mut next = 0;
        let mut rq: Vec<(f64, usize)> = vec![];
        let mut best: Option<(f64, Contact)> = None;
        loop {
            let r = (0..rq.len()).min_by(|&a, &b| rq[a].0.total_cmp(&rq[b].0));
            let from_sphere = match (r, sq.get(next)) {
                (None, None) => break,
                (None, Some(_)) => true,
                (Some(_), None) => false,
                (Some(r), Some(s)) => s.0 < rq[r].0,
            };
            let (kv, i) = if from_sphere { sq[next] } else { rq[r.unwrap()] };
            if best.as_ref().is_some_and(|b| !(kv < b.0)) {
                break;
            }
            if from_sphere {
                next += 1;
                let (lb, dabs) = self.refine(&pose_h, hc, i);
                rq.push((key(i, lb, Some(dabs)), i));
                continue;
            }
            rq.swap_remove(r.unwrap());
            let cached = match &self.cache {
                Some((m, v)) if m == t_body => v[i],
                _ => None,
            };
            let cb = match cached {
                Some(c) => c,
                None => {
                    self.calls += 1;
                    let cb = self.contact(&pose_h, i).map(|c| {
                        self.normals[i] = Some(c.normal1);
                        let n = -c.normal1;
                        let h = Hit {
                            signed_mm: c.dist * 1e3,
                            witness_head: [c.point1.x * 1e3, c.point1.y * 1e3, c.point1.z * 1e3],
                            witness_shell: [c.point2.x * 1e3, c.point2.y * 1e3, c.point2.z * 1e3],
                            normal: [n.x, n.y, n.z],
                            piece: i as i64,
                        };
                        self.to_body(&h)
                    });
                    if !matches!(&self.cache, Some((m, _)) if m == t_body) {
                        self.cache = Some((*t_body, vec![None; self.shell.len()]));
                    }
                    if let Some((_, v)) = self.cache.as_mut() {
                        v[i] = Some(cb);
                    }
                    cb
                }
            };
            let Some(cb) = cb else { continue };
            let v = val(&cb);
            if best.as_ref().is_none_or(|b| v < b.0) {
                best = Some((v, cb));
            }
        }
        best
    }

    /// Stage-1 lower bound [mm] of the signed head-shell distance of a body pose. With a finite `accept_mm`
    /// the search stops at the first piece whose bound is below it and returns -inf ("below the threshold,
    /// unknown"); otherwise the value is a lower bound in which the pieces skipped by their sphere bound count
    /// as `accept_mm` (they are at least that far). `accept_mm` = +inf: the tightest bound over every piece.
    pub fn lower_bound_body(&self, t_body: &M4, accept_mm: f64) -> f64 {
        let mut lb_min = accept_mm;
        let mut below = false;
        self.for_each_piece_bound(t_body, accept_mm, |_, lb, _| {
            lb_min = lb_min.min(lb);
            below = lb_min < accept_mm && accept_mm.is_finite();
            !below
        });
        if below { f64::NEG_INFINITY } else { lb_min }
    }

    /// The shell piece intervals depend only on this geometry. Clones share them, not query state.
    pub(crate) fn piece_azimuths(&self) -> &[Option<(f64, f64, f64)>] {
        self.piece_azimuths.get_or_init(|| self.pieces_body().iter().map(|v| piece_azimuths(v)).collect())
    }

    /// Shell piece vertices in the SDK body frame [m] (z offset removed), for per-piece precomputations.
    pub fn pieces_body(&self) -> Vec<Vec<[f64; 3]>> {
        let t = &self.t_bd0;
        self.shell
            .iter()
            .map(|h| {
                h.pts
                    .iter()
                    .map(|p| {
                        let mut q = [0.0; 3];
                        for (r, qr) in q.iter_mut().enumerate() {
                            *qr = t[r][0] * p.x + t[r][1] * p.y + t[r][2] * p.z + t[r][3];
                        }
                        q[2] -= self.z_offset;
                        q
                    })
                    .collect()
            })
            .collect()
    }

    fn to_body(&self, h: &Hit) -> Contact {
        let t = &self.t_bd0;
        let p = [h.witness_head[0] * 1e-3, h.witness_head[1] * 1e-3, h.witness_head[2] * 1e-3];
        let ps = [h.witness_shell[0] * 1e-3, h.witness_shell[1] * 1e-3, h.witness_shell[2] * 1e-3];
        let mut q = [0.0; 3];
        let mut qs = [0.0; 3];
        let mut n = [0.0; 3];
        for i in 0..3 {
            q[i] = t[i][0] * p[0] + t[i][1] * p[1] + t[i][2] * p[2] + t[i][3];
            qs[i] = t[i][0] * ps[0] + t[i][1] * ps[1] + t[i][2] * ps[2] + t[i][3];
            n[i] = t[i][0] * h.normal[0] + t[i][1] * h.normal[1] + t[i][2] * h.normal[2];
        }
        q[2] -= self.z_offset;
        qs[2] -= self.z_offset;
        let l = geom::norm(&n);
        Contact { signed_mm: h.signed_mm, witness_head: q, normal: [n[0] / l, n[1] / l, n[2] / l], witness_shell: qs, piece: h.piece }
    }

    /// Signed clearance [mm] of a head pose given in the body frame.
    pub fn distance_body(&mut self, t_body: &M4) -> f64 {
        let m = self.head_in_shell(t_body);
        self.hits(&m, None).first().map_or(f64::INFINITY, |h| h.signed_mm)
    }

    /// Minimum contact (witness and normal in the body frame).
    pub fn contact_body(&mut self, t_body: &M4) -> Contact {
        let m = self.head_in_shell(t_body);
        let h = self.hits(&m, None);
        match h.first() {
            Some(h) => self.to_body(h),
            None => Contact::bound(f64::NAN),
        }
    }

    /// Contacts with every piece within `within_mm` of the minimum, sorted by distance.
    pub fn contacts_body(&mut self, t_body: &M4, within_mm: f64) -> Vec<Contact> {
        let m = self.head_in_shell(t_body);
        self.hits(&m, Some(within_mm)).iter().map(|h| self.to_body(h)).collect()
    }

    /// SDK world pose (4x4) + body yaw -> head frame -> body_down frame.
    pub fn head_in_body(&self, sdk: &M4, body_yaw: f64) -> M4 {
        let (s, c) = body_yaw.sin_cos();
        let rz = [[c, s, 0.0, 0.0], [-s, c, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]];
        let mut t = mm4(&rz, sdk);
        t[2][3] += self.z_offset;
        mm4(&self.t_bd0_inv, &t)
    }

    /// `accept_above_mm`: if the bounding-sphere lower bound of every piece exceeds it,
    /// return that lower bound without running GJK (piece = -1, witnesses zero).
    pub fn clearance(&self, sdk: &M4, body_yaw: f64, accept_above_mm: Option<f64>) -> Hit {
        let m = self.head_in_body(sdk, body_yaw);
        let pose_h = to_pose(&m);
        let hc = pose_h * self.head_sphere.c;
        // lower bound per piece from the spheres (metres)
        let mut order: Vec<(f64, usize)> = self
            .shell_sphere
            .iter()
            .enumerate()
            .map(|(i, s)| ((hc - s.c).length() - self.head_sphere.r - s.r, i))
            .collect();
        order.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
        if let Some(t) = accept_above_mm {
            if order[0].0 * 1e3 > t {
                return Hit { signed_mm: order[0].0 * 1e3, witness_head: [0.0; 3], witness_shell: [0.0; 3], normal: [0.0; 3], piece: -1 };
            }
        }
        let mut best = Hit { signed_mm: f64::INFINITY, witness_head: [0.0; 3], witness_shell: [0.0; 3], normal: [0.0; 3], piece: -1 };
        for (lb, i) in order {
            if lb * 1e3 >= best.signed_mm {
                break; // sorted: no later piece can beat the best
            }
            let Some(c) = self.contact(&pose_h, i) else { continue };
            let d = c.dist * 1e3;
            if d < best.signed_mm {
                // normal1 points from the head toward the shell when separated; flip so that
                // moving the head along `normal` increases the clearance.
                let n = -c.normal1;
                best = Hit {
                    signed_mm: d,
                    witness_head: [c.point1.x * 1e3, c.point1.y * 1e3, c.point1.z * 1e3],
                    witness_shell: [c.point2.x * 1e3, c.point2.y * 1e3, c.point2.z * 1e3],
                    normal: [n.x, n.y, n.z],
                    piece: i as i64,
                };
            }
        }
        best
    }
}

