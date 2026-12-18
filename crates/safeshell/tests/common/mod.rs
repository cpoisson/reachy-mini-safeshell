//! Test fixtures: Pollen's data from an installed reachy_mini package and the rim60 pieces built by the Python
//! setup tool, located by environment variables (CI sets them):
//!
//! * `SAFESHELL_TEST_REACHY_MINI`: the reachy_mini package directory;
//! * `SAFESHELL_TEST_RIM60`: a directory of rim60 pieces (`piece_*.stl`).
//!
//! Without them the tests that need the robot's geometry return early, unless `SAFESHELL_TEST_REQUIRE_ASSETS=1`
//! (CI), where they fail.
#![allow(dead_code)]

use safeshell::assets::{Assets, Profile};
use safeshell::geom::M4;
use std::sync::OnceLock;

pub fn fixtures() -> Option<(Assets, Profile)> {
    static F: OnceLock<Option<(Assets, Profile)>> = OnceLock::new();
    F.get_or_init(|| {
        let need = std::env::var("SAFESHELL_TEST_REQUIRE_ASSETS").is_ok_and(|v| v == "1");
        let (Some(rm), Some(rim)) = (std::env::var_os("SAFESHELL_TEST_REACHY_MINI"), std::env::var_os("SAFESHELL_TEST_RIM60")) else {
            assert!(!need, "SAFESHELL_TEST_REACHY_MINI and SAFESHELL_TEST_RIM60 must be set");
            eprintln!("skipped: SAFESHELL_TEST_REACHY_MINI / SAFESHELL_TEST_RIM60 not set");
            return None;
        };
        let a = Assets::new(rm).expect("reachy_mini assets");
        let p = a.rim60(rim).expect("rim60 profile");
        Some((a, p))
    })
    .clone()
}

pub fn eye() -> M4 {
    [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]
}

/// SDK head pose from x, y, z [mm] and roll, pitch, yaw [deg].
pub fn pose(x: f64, y: f64, z: f64, r: f64, p: f64, yw: f64) -> M4 {
    safeshell::check::head_offset(&[x, y, z, r, p, yw])
}

fn minjerk(u: f64) -> f64 {
    10.0 * u.powi(3) - 15.0 * u.powi(4) + 6.0 * u.powi(5)
}

/// A move at 50 Hz through keyframes (x, y, z, roll, pitch, yaw), min-jerk segments of `seg_s` each, body yaw 0.
pub fn keyframes(keys: &[[f64; 6]], seg_s: f64) -> Vec<M4> {
    let n = (seg_s * 50.0).round() as usize;
    let mut out = vec![];
    for w in keys.windows(2) {
        for i in 0..n {
            let s = minjerk(i as f64 / n as f64);
            let k: [f64; 6] = std::array::from_fn(|c| w[0][c] + s * (w[1][c] - w[0][c]));
            out.push(pose(k[0], k[1], k[2], k[3], k[4], k[5]));
        }
    }
    let l = keys[keys.len() - 1];
    out.push(pose(l[0], l[1], l[2], l[3], l[4], l[5]));
    out
}

/// Moves that reach into the shell: pitch forward and back, roll to each side, a tilt with z down, a fast nod.
pub fn risky_moves() -> Vec<(&'static str, Vec<M4>)> {
    let z = [0.0; 6];
    vec![
        ("pitch_down", keyframes(&[z, [0.0, 0.0, -10.0, 0.0, 35.0, 0.0], z], 1.2)),
        ("pitch_back", keyframes(&[z, [0.0, 0.0, -10.0, 0.0, -35.0, 0.0], z], 1.2)),
        ("roll_left", keyframes(&[z, [0.0, 0.0, -8.0, 35.0, 0.0, 0.0], z], 1.0)),
        ("roll_right_yaw", keyframes(&[z, [0.0, 0.0, -8.0, -35.0, 0.0, 30.0], z], 1.0)),
        ("fast_nod", keyframes(&[z, [0.0, 0.0, -15.0, 0.0, 30.0, 0.0], [0.0, 0.0, 0.0, 0.0, -20.0, 0.0], [0.0, 0.0, -15.0, 0.0, 30.0, 0.0], z], 0.35)),
        ("side_sway", keyframes(&[z, [0.0, 25.0, -12.0, 20.0, 0.0, 0.0], [0.0, -25.0, -12.0, -20.0, 0.0, 0.0], z], 0.6)),
    ]
}
