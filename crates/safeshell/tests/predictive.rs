//! Predictive clearance on the robot's geometry (fixtures: tests/common/mod.rs): the reference's predictions and safety
//! verdicts (golden vectors of the study's Python), the cascades' conservativeness, the causal mode's fail-safe,
//! deadline, latch and seed semantics.
mod common;
use common::*;
use safeshell::config::PredictiveConfig;
use safeshell::geom::*;
use safeshell::predictive::{xyzrpy, pose6, PredictiveFilter};
use safeshell::target::flag;

fn golden() -> serde_json::Value {
    serde_json::from_str(include_str!("data/golden_predictive.json")).unwrap()
}

fn cfg(json: &str) -> PredictiveConfig {
    let mut c = PredictiveConfig::shipped().unwrap();
    c.apply_json(json, None).unwrap();
    c
}

fn opt(v: &serde_json::Value) -> f64 {
    v.as_f64().unwrap_or(f64::NAN)
}

/// (min head-rule slack, min rod criterion) of a body-pose sequence, with the filter's own prediction (the rod
/// contact criterion of the study: c < min(8, 0.1 (v - 20))).
fn safety(f: &mut PredictiveFilter, body: &[M4]) -> (f64, f64) {
    let p = f.predict_move(body).unwrap();
    let hr = p.head_rule.iter().copied().filter(|x| x.is_finite()).fold(f64::INFINITY, f64::min);
    let rod = p.rod_c.iter().zip(&p.rod_v).flat_map(|(c, v)| (0..6).map(move |i| c[i] - (0.1 * (v[i] - 20.0).max(0.0)).min(8.0))).filter(|x| x.is_finite()).fold(f64::INFINITY, f64::min);
    (hr, rod)
}

/// Tolerances of the comparison with the reference, which measures the same meshes with another library (coal):
/// clearance [mm], approach speed [mm/s], head rule [mm].
const TOL: (f64, f64, f64) = (0.05, 2.5, 0.1);

#[test]
fn predictions_match_the_reference() {
    let Some((a, p)) = fixtures() else { return };
    let g = golden();
    let (t_mm, t_v, t_rule) = TOL;
    // the reference does not saturate the targets at the joint limits, and has the margins from before #98: compared so
    let mut f = PredictiveFilter::build(&a, &p, cfg(r#"{"saturate_targets": false, "head_static_mm":
        {"0": 0.0, "45": 1.1, "90": 1.1, "135": 4.21, "180": 0.02, "225": 3.98, "270": 2.35, "315": 2.35}}"#)).unwrap();
    let mut worst = [0.0f64; 4];
    for (name, m) in risky_moves() {
        let w = &g["moves"][name];
        assert_eq!(w["n"].as_u64().unwrap() as usize, m.len(), "{name}: the synthetic move differs from the study's");
        let pm = f.predict_move(&m).unwrap();
        let (mut rule, mut rule_py) = (f64::INFINITY, f64::INFINITY);
        for k in 0..m.len() {
            for (i, (got, want)) in [(pm.head[k], &w["head"][k]), (pm.head_v[k], &w["head_v"][k])].into_iter().enumerate() {
                let want = opt(want);
                assert_eq!(got.is_finite(), want.is_finite(), "{name} {k}");
                if got.is_finite() {
                    worst[i] = worst[i].max((got - want).abs());
                }
            }
            rule = rule.min(pm.head_rule[k]);
            rule_py = rule_py.min(opt(&w["head_rule"][k]));
            for r in 0..6 {
                let want = opt(&w["rod_c"][k][r]);
                assert_eq!(pm.rod_c[k][r].is_finite(), want.is_finite());
                if want.is_finite() {
                    worst[3] = worst[3].max((pm.rod_c[k][r] - want).abs());
                }
            }
        }
        worst[2] = worst[2].max((rule - rule_py).abs());
    }
    eprintln!("max |Rust - Python|: head {:.1e} mm, head speed {:.1e} mm/s, min head rule per move {:.1e} mm, rod {:.1e} mm", worst[0], worst[1], worst[2], worst[3]);
    // the rods do not depend on the shell pieces: exact up to the kinematics' round-off
    assert!(worst[3] < 0.05, "rods: {worst:?}");
    assert!(worst[0] < t_mm && worst[1] < t_v && worst[2] < t_rule, "{worst:?}");
}

#[test]
fn full_mode_keeps_the_references_verdicts() {
    let Some((a, p)) = fixtures() else { return };
    let g = golden();
    for sat in [false, true] {
        let c = cfg(&format!(r#"{{"saturate_targets": {sat}}}"#));
        let mut f = PredictiveFilter::build(&a, &p, c).unwrap();
        for (name, m) in risky_moves() {
            let (ticks, _) = f.run(&m, &vec![0.0; m.len()], Some(name)).unwrap();
            let body: Vec<M4> = ticks.iter().map(|t| t.body_pose).collect();
            let (hr, rod) = safety(&mut f, &body);
            let s = &g["moves"][name]["safety"];
            let (whr, wrod) = (s["head_rule"].as_f64().unwrap(), s["rod"].as_f64().unwrap());
            eprintln!("{name} saturate {sat}: head rule {hr:+.2} (py {whr:+.2}), rod {rod:+.2} (py {wrod:+.2})");
            assert_eq!(hr < 0.0, s["head_contact"].as_bool().unwrap(), "{name}: head verdict");
            assert_eq!(rod < 0.0, s["rod_contact"].as_bool().unwrap(), "{name}: rod verdict");
            let t = TOL.0;
            assert!(hr >= whr.min(0.0) - t && rod >= wrod.min(0.0) - 0.1, "{name}");
            let tgt = ticks.iter().map(|t| t.target_head).fold(f64::INFINITY, f64::min);
            assert!(tgt >= f.cfg.head_target_mm - 0.05, "{name}: target clearance {tgt}");
        }
    }
}

/// Poses around the risky moves (perturbed by up to 12 mm / 12 deg), body frame.
fn sample_poses(n_per: usize) -> Vec<M4> {
    let mut s = 0x2545F4914F6CDD1Du64;
    let mut rnd = || {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        (s >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
    };
    let mut out = vec![];
    for (_, m) in risky_moves() {
        for t in m.iter().step_by((m.len() / n_per).max(1)) {
            let x = xyzrpy(t);
            out.push(pose6(&std::array::from_fn(|i| x[i] + rnd() * if i < 3 { 0.012 } else { 12f64.to_radians() })));
        }
    }
    out
}

/// #117: the shape of the rods' head ends comes from Pollen's meshes, and a surface keeps `rod_static_mm` at rest.
#[test]
fn the_rod_ends_are_measured_on_the_meshes() {
    let Some((a, p)) = fixtures() else { return };
    let g = a.rod_geometry().unwrap();
    for (got, want) in [(g.ends.ball_r, 4.0), (g.ends.disc_r, 6.0), (g.ends.disc_h, 1.5), (g.ends.shaft_r, 2.5)] {
        assert!((got * 1e3 - want).abs() < 0.01, "{:?}", g.ends);
    }
    // the two studs at the back point to the back, the others to the sides at the front
    for (i, y) in [0.866, 0.866, 0.0, 0.0, -0.866, -0.866].into_iter().enumerate() {
        assert!((g.ends.stud[i][1].abs() - f64::abs(y)).abs() < 1e-3 && g.ends.stud[i][2].abs() < 1e-3, "{:?}", g.ends.stud);
    }
    let f = PredictiveFilter::build(&a, &p, PredictiveConfig::shipped().unwrap()).unwrap();
    // at rest: 2.0 mm for a centre line, and 2.0 mm from the surface of an end, whose distance counts the shaft's radius
    let rest = f.rod_requirement(&[0.0; 12]);
    let fast = f.rod_requirement(&[60.0; 12]);
    assert!((rest[2] - 2.0).abs() < 1e-9 && (rest[8] - 4.5).abs() < 0.01, "{rest:?}");
    assert!((0..6).all(|r| fast[r] == fast[r + 6]), "one speed rule for both: {fast:?}");
}

#[test]
fn cascades_are_conservative_and_exact() {
    let Some((a, p)) = fixtures() else { return };
    let mut f = PredictiveFilter::build(&a, &p, PredictiveConfig::shipped().unwrap()).unwrap();
    let (mut n, mut bad, mut inexact, mut rod_bad) = (0, 0, 0, 0);
    for t in sample_poses(60) {
        let d = f.core.distance_body(&t);
        if d > 40.0 {
            continue;
        }
        if f.core.lower_bound_body(&t, f64::INFINITY) > d + 1e-9 {
            eprintln!("distance bound {} > {d}", f.core.lower_bound_body(&t, f64::INFINITY));
            bad += 1;
        }
        for v in [0.0, 30.0, 60.0, 120.0, 400.0, 2000.0] {
            n += 1;
            let exact = f.regional(&t, v).unwrap().1;
            if f.regional_lower_bound(&t, v) > exact + 1e-9 {
                eprintln!("regional bound {} > {exact} at v {v}, distance {d}", f.regional_lower_bound(&t, v));
                let cs = f.core.contacts_body(&t, 30.0);
                for c in &cs {
                    let az = c.witness_head[1].atan2(c.witness_head[0]).to_degrees().rem_euclid(360.0);
                    let b = f.debug_piece_bounds(&t, v).into_iter().find(|x| x.0 as i64 == c.piece).unwrap();
                    eprintln!("  piece {} d {:.3} az {:.1} need {:.3} -> {:.3} | lb {:.3} dabs {:.3} needmax {:.3} -> {:.3}", c.piece, c.signed_mm, az, f.rule.need(az, v), c.signed_mm - f.rule.need(az, v), b.1, b.2, b.3, b.1 - b.3);
                }
                bad += 1;
            }
            if (f.regional_cascade(&t, v) - exact).abs() > 1e-9 {
                inexact += 1;
            }
        }
        if let Some((lb, causal, exact)) = f.rod_stage1_check(&t, None) {
            // the six centre lines, then the six head ends
            for r in 0..12 {
                if lb[r] > causal[r] + 1e-9 || (exact[r] < 15.0 && (causal[r] - exact[r]).abs() > 1e-9) {
                    rod_bad += 1;
                }
            }
        }
    }
    eprintln!("{n} head bounds checked");
    assert!(n > 1000);
    assert_eq!((bad, inexact, rod_bad), (0, 0, 0), "violations: bound above the value, cascade value differs, rod bound");
}

fn causal(json: &str) -> Option<PredictiveFilter> {
    let (a, p) = fixtures()?;
    let mut c = PredictiveConfig::shipped().unwrap().causal();
    c.apply_json(json, None).unwrap();
    Some(PredictiveFilter::build(&a, &p, c).unwrap())
}

#[test]
fn causal_keeps_the_margins_from_a_safe_start() {
    let Some(mut f) = causal("{}") else { return };
    for (name, m) in risky_moves() {
        f.reset();
        let mut before = 0.0f64;
        for (k, h) in m.iter().enumerate() {
            let o = f.step(h, 0.0, k as f64 * 0.02, Some(name));
            assert!(o.error.is_none() && o.flags & flag::NO_SAFE_OUTPUT == 0, "{name} {k}: {:?}", o.error);
            reported(&o);
            // an accepted output keeps the margins. A hold (the last output, predicted held) can enter the predicted one
            // after a fast approach, 0.6 mm here (as often with the margins from before #98, in other moves): from there,
            // no output goes deeper
            let floor = if o.cls == "held" { -0.7 } else { before.min(0.0) - 1e-9 };
            assert!(o.slack >= floor, "{name} {k}: {} slack {} after {before}", o.cls, o.slack);
            before = o.slack;
            assert!(o.target_head >= f.cfg.head_target_mm - 1e-6);
        }
        // the moves end at neutral: held or not on the way, the head gets there
        let o = (0..50).map(|k| f.step(&eye(), 0.0, (m.len() + k) as f64 * 0.02, None)).last().unwrap();
        let (dl, da) = pose_delta(&o.pose, &eye());
        assert!(dl < 1e-6 && da < 1e-6 && o.hold.is_none(), "{name}: {} {dl} {da}", o.cls);
    }
}

#[test]
fn a_prepared_core_starts_an_independent_filter() {
    let Some((a, p)) = fixtures() else { return };
    let mut core = p.core().unwrap();
    core.distance_body(&eye()); // Leave query state in the source core.
    let calls = core.calls;
    let config = cfg("{}").causal();
    // Populate the shared geometry data before building the filters under test.
    PredictiveFilter::build_from_core(&a, &core, config.clone(), p.head_radius_mm).unwrap();
    for (name, targets) in risky_moves() {
        let mut fresh = PredictiveFilter::build(&a, &p, config.clone()).unwrap();
        let mut reused = PredictiveFilter::build_from_core(&a, &core, config.clone(), p.head_radius_mm).unwrap();
        for (k, target) in targets.iter().enumerate() {
            let now = k as f64 * 0.02;
            let x = fresh.step(target, 0.0, now, Some(name));
            let y = reused.step(target, 0.0, now, Some(name));
            assert_eq!((x.pose, x.body_yaw, x.cls, x.flags, x.hold, x.queries, x.slack.to_bits()),
                       (y.pose, y.body_yaw, y.cls, y.flags, y.hold, y.queries, y.slack.to_bits()), "{name} {k}");
        }
    }
    assert_eq!(core.calls, calls);
}

#[test]
fn the_head_leaves_a_pose_with_an_unknown_prediction() {
    // #95: the last pose sent on the robot. The tracking model has no solution there, and the filter held it for good
    let Some(mut f) = causal("{}") else { return };
    let start = pose(2.9923, 2.6217, 5.4864, 40.5814, 19.6531, -9.441);
    f.seed_measured(&start, 0.0).unwrap();
    let (mut last, mut left) = (start, 0);
    for k in 0..200 {
        let o = f.step(&eye(), 0.0, k as f64 * 0.02, None);
        reported(&o);
        assert!(k > 0 || o.flags & flag::UNKNOWN_PREDICTION != 0 && o.cls == "leaving", "{k}: {}", o.cls);
        assert!(o.target_head >= 3.0 - f.cfg.floor_tol_mm, "{k}: {}", o.target_head);
        let (dl, da) = pose_delta(&last, &o.pose);
        assert!(dl <= 0.5e-3 + 1e-9 && da.to_degrees() <= 0.6 + 1e-6, "{k}: {dl} {da}");
        (last, left) = (o.pose, left + usize::from(o.cls == "leaving"));
    }
    let (dl, da) = pose_delta(&last, &eye());
    assert!(dl < 1e-6 && da < 1e-6 && (1..40).contains(&left), "{left} {dl} {da}");
}

#[test]
fn deadline_holds_then_latches_and_only_unlatch_clears() {
    let Some(mut f) = causal("{}") else { return };
    let m = &risky_moves()[0].1;
    let first = f.step(&m[0], 0.0, 0.0, None); // seeding is not under the deadline budget only for queries
    assert!(first.flags & flag::NO_SAFE_OUTPUT == 0);
    f.cfg.deadline_s = Some(1e-9);
    for k in 1..=3 {
        let o = f.step(&m[k * 10], 0.0, k as f64 * 0.02, None);
        assert!(o.flags & flag::DEADLINE != 0 || o.flags & flag::LATCHED != 0, "{k}");
        assert_eq!(o.pose, first.pose, "a failed tick holds the last accepted output");
    }
    assert!(f.latched);
    f.cfg.deadline_s = None;
    let o = f.step(&m[40], 0.0, 1.0, None);
    assert!(o.flags & flag::LATCHED != 0 && o.pose == first.pose);
    f.reset(); // a reset does not clear the latch: nothing to hold any more, no output
    assert!(f.latched);
    let o = f.step(&m[40], 0.0, 1.02, None);
    assert!(o.flags & flag::NO_SAFE_OUTPUT != 0 && o.pose[0][0].is_nan());
    f.unlatch();
    let o = f.step(&m[0], 0.0, 1.04, None);
    assert!(!f.latched && o.flags & flag::NO_SAFE_OUTPUT == 0 && o.pose[0][0].is_finite());
}

#[test]
fn seed_inside_the_margins_gives_no_output() {
    // without projections the seed stays where the request is: inside the margins, never accepted
    let Some(mut f) = causal(r#"{"proj_iters": 0}"#) else { return };
    let deep = pose(0.0, 0.0, -20.0, 0.0, 40.0, 0.0);
    assert!(f.core.distance_body(&deep) < f.cfg.head_target_mm, "the request must be inside the margin");
    let o = f.step(&deep, 0.0, 0.0, None);
    assert!(o.flags & flag::NO_SAFE_OUTPUT != 0 && o.flags & flag::UNSAFE_SEED != 0 && o.pose[0][0].is_nan(), "{:?}", flag::names(o.flags));
    assert!(!f.latched && !f.has_output());
    // a safe request then seeds
    let o = f.step(&eye(), 0.0, 0.02, None);
    assert!(o.flags & flag::NO_SAFE_OUTPUT == 0 && f.has_output());
    // with projections, an accepted seed is always outside the margins
    let Some(mut g) = causal("{}") else { return };
    let o = g.step(&deep, 0.0, 0.0, None);
    assert!(o.flags & flag::NO_SAFE_OUTPUT != 0 || o.slack >= 0.0);
}

#[test]
fn seeding_from_a_measured_pose_continues_from_it() {
    let Some(mut f) = causal("{}") else { return };
    let measured = pose(0.0, 0.0, -5.0, 0.0, 10.0, 0.0);
    f.seed_measured(&measured, 0.0).unwrap();
    assert!(f.has_output());
    // a far request: the output moves from the measured pose at the release rate, not to the request
    let o = f.step(&pose(0.0, 0.0, 10.0, 0.0, -20.0, 0.0), 0.0, 0.0, None);
    let (dl, da) = pose_delta(&measured, &o.pose);
    assert!(dl * 1e3 <= 25.0 * 0.02 * 1.2 + 1e-6 && da.to_degrees() <= 30.0 * 0.02 * 1.2 + 1e-6, "{dl} {da}");
}

#[test]
fn log_mode_passes_the_request_and_budget_holds_are_checked() {
    let Some(mut f) = causal(r#"{"mode": "log"}"#) else { return };
    let m = &risky_moves()[0].1;
    for (k, h) in m.iter().enumerate().step_by(5) {
        let o = f.step(h, 0.0, k as f64 * 0.02, None);
        assert!(o.flags & flag::LOG != 0 && o.pose == orthonormalize(h));
    }
    let Some(mut f) = causal(r#"{"max_queries": 3}"#) else { return };
    let mut prev: Option<M4> = None;
    for (k, h) in m.iter().enumerate() {
        let o = f.step(h, 0.0, k as f64 * 0.02, None);
        assert!(o.pose[0][0].is_finite());
        if o.cls == "held" || o.cls == "fallback" {
            assert_eq!(Some(o.pose), prev.or(Some(o.pose)), "{k}: a hold is the last output");
        } else {
            assert!(o.slack >= -1e-9, "{k}: accepted with slack {}", o.slack);
        }
        prev = Some(o.pose);
    }
}

#[test]
fn full_mode_corrects_a_first_pose_it_cannot_accept() {
    // #21: dying1's lowest pose, reached from out of reach in one tick (a fast entry); its shaped first pose is clear
    // but past a joint limit. The copy used to seed on the request, inside the shell, and keep it.
    let Some((a, p)) = fixtures() else { return };
    let mut f = PredictiveFilter::build(&a, &p, PredictiveConfig::shipped().unwrap()).unwrap();
    let held = pose(-10.131, -3.512, -9.469, 30.0, 22.5, 45.0);
    let depth = f.core.distance_body(&held);
    assert!(depth < -20.0, "the request must hit the model");
    let far = pose(0.0, 0.0, 80.0, 0.0, 0.0, 0.0); // out of reach
    let m = [vec![far], vec![held; 49]].concat();
    let (ticks, _) = f.run(&m, &vec![0.0; m.len()], None).unwrap();
    let low = ticks.iter().map(|t| t.target_head).fold(f64::INFINITY, f64::min);
    assert!(low >= f.cfg.head_target_mm - 0.05, "target clearance {low}");
    assert!(ticks.iter().all(|t| t.flags & flag::ALLOWED == 0));
    // the same pose held from the start touches at the front: no slow contact there (#92)
    let (ticks, _) = f.run(&vec![held; 50], &[0.0; 50], None).unwrap();
    assert!(ticks.iter().all(|t| t.flags & flag::ALLOWED == 0 && t.target_head >= f.cfg.head_target_mm - 0.05));
}

/// Straight down (or up) from z0 to z1 mm in `seconds`, at 50 Hz, without its first pose. From 20 mm below neutral to 40
/// mm, the head gap goes from about +9 to -2 mm.
fn line(z0: f64, z1: f64, seconds: f64) -> Vec<M4> {
    let n = ((seconds * 50.0).round() as usize).max(1);
    (1..=n).map(|i| pose(0.0, 0.0, z0 + (z1 - z0) * i as f64 / n as f64, 0.0, 0.0, 0.0)).collect()
}

fn still(z: f64, seconds: f64) -> Vec<M4> {
    vec![pose(0.0, 0.0, z, 0.0, 0.0, 0.0); (seconds * 50.0).round() as usize]
}

/// Straight down into the shell from z -20 to -40 mm (head gap about +9 to -2 mm) in `seconds`, then held 1 s.
fn descent(seconds: f64) -> Vec<M4> {
    [still(-20.0, 0.02), line(-20.0, -40.0, seconds), still(-40.0, 1.0)].concat()
}

/// The live filter on a move, seeded on its first pose (the robot measured there) or not.
fn live(f: &mut PredictiveFilter, m: &[M4], seeded: bool, tag: Option<&str>) -> Vec<safeshell::predictive::PredictiveTick> {
    f.reset();
    if seeded {
        f.seed_measured(&m[0], 0.0).unwrap();
    }
    let t: Vec<_> = m.iter().enumerate().map(|(k, h)| f.step(h, 0.0, k as f64 * 0.02, tag)).collect();
    t.iter().for_each(reported);
    t
}

fn allowed(t: &safeshell::predictive::PredictiveTick) -> bool {
    t.flags & flag::ALLOWED != 0
}

#[test]
fn a_slow_descent_rests_on_the_shell_the_same_one_fast_is_held_back() {
    // #44: about 6 mm/s of head gap near the shell (2 s) is a slow contact, whatever the move's name; about 60 mm/s
    // (0.2 s) is not
    let Some((a, p)) = fixtures() else { return };
    let mut f = PredictiveFilter::build(&a, &p, PredictiveConfig::shipped().unwrap()).unwrap();
    let end = f.core.distance_body(&pose(0.0, 0.0, -40.0, 0.0, 0.0, 0.0));
    assert!(end < 0.0);
    for tag in [None, Some("any-name")] {
        let m = descent(2.0);
        let (ticks, _) = f.run(&m, &vec![0.0; m.len()], tag).unwrap();
        assert!(ticks.iter().all(|t| t.flags & flag::ALLOWED != 0));
        let low = ticks.iter().map(|t| t.target_head).fold(f64::INFINITY, f64::min);
        assert!((low - end).abs() < 0.05, "rests where asked: {low} vs {end}");
        let m = descent(0.2);
        let (ticks, _) = f.run(&m, &vec![0.0; m.len()], tag).unwrap();
        assert!(ticks.iter().all(|t| t.flags & flag::ALLOWED == 0));
        let low = ticks.iter().map(|t| t.target_head).fold(f64::INFINITY, f64::min);
        assert!(low >= f.cfg.head_target_mm - 0.05, "held at the margins: {low}");
    }
}

#[test]
fn live_a_slow_descent_rests_on_the_shell_the_same_one_fast_is_held_back() {
    let Some(mut f) = causal("{}") else { return };
    let end = f.core.distance_body(&pose(0.0, 0.0, -40.0, 0.0, 0.0, 0.0));
    for tag in [None, Some("any-name")] {
        let t = live(&mut f, &descent(2.0), true, tag);
        // the margins until the request comes within the target margin, then the gentle-approach rule to the end
        let first = t.iter().position(allowed).expect("allowed");
        assert!(t[first].request_head < f.cfg.head_target_mm && t[first..].iter().all(allowed));
        assert!((t.last().unwrap().target_head - end).abs() < 0.05, "rests where asked: {}", t.last().unwrap().target_head);
        // fast, then parked deep: at the margins, however long (#92)
        let m = [descent(0.2), still(-40.0, 30.0)].concat();
        let t = live(&mut f, &m, true, tag);
        assert!(!t.iter().any(allowed) && t.last().unwrap().hold == Some("no_slow_approach"));
        let low = t.iter().map(|t| t.target_head).fold(f64::INFINITY, f64::min);
        assert!(low >= f.cfg.head_target_mm - 0.05, "held at the margins: {low}");
    }
}

#[test]
fn live_a_fast_approach_stays_latched_until_the_request_leaves_the_band() {
    let Some(mut f) = causal("{}") else { return };
    // fast in, back up to about 4 mm (still within 6), down again slowly: still the fast approach's margins
    let m = [still(-20.0, 0.02), line(-20.0, -40.0, 0.2), line(-40.0, -30.0, 0.5), line(-30.0, -40.0, 1.0), still(-40.0, 0.2)].concat();
    let t = live(&mut f, &m, true, None);
    assert!(!t.iter().any(allowed));
    // out of the band (z -15: about 12 mm), then down slowly: a new approach, allowed
    let n0 = m.len();
    let m = [m, line(-40.0, -15.0, 1.0), still(-15.0, 0.2), line(-15.0, -40.0, 2.5), still(-40.0, 1.0)].concat();
    let t = live(&mut f, &m, true, None);
    assert!(!t[..n0].iter().any(allowed) && t.last().map(allowed).unwrap());
}

#[test]
fn live_a_resting_head_lifts_off_when_asked() {
    // the margins' gate refuses any step that lowers the clearance: it held a head leaving the shell for good
    let Some(mut f) = causal("{}") else { return };
    let up = |s: f64| [still(-40.0, 1.0), line(-40.0, 0.0, s), still(0.0, 0.5)].concat();
    for s in [0.5, 1.0, 2.0, 4.0] {
        let m = up(s);
        let t = live(&mut f, &m, true, None);
        assert!(allowed(&t[0]) && !allowed(t.last().unwrap()));
        for (t, h) in t.iter().zip(&m) {
            assert!((t.pose[2][3] - h[2][3]).abs() < 0.008, "{s} s: {} for {}", t.pose[2][3], h[2][3]);
        }
        assert!((t.last().unwrap().pose[2][3]).abs() < 1e-4);
    }
}

#[test]
fn live_no_slow_contact_without_a_slow_approach() {
    let Some(mut f) = causal("{}") else { return };
    let deep = still(-40.0, 0.5);
    // no measured seed, first seen on the shell: nobody saw it come slowly, at the margins however long (#92)
    let t = live(&mut f, &still(-40.0, 10.0), false, None);
    assert!(!t.iter().any(allowed) && t.iter().all(|t| t.target_head >= f.cfg.head_target_mm - 0.05));
    // measured there: allowed from the first tick; measured 20 mm higher: a jump into the shell, latched
    assert!(live(&mut f, &deep, true, None).iter().all(allowed));
    f.reset();
    f.seed_measured(&pose(0.0, 0.0, -20.0, 0.0, 0.0, 0.0), 0.0).unwrap();
    assert!(deep.iter().all(|h| !allowed(&f.step(h, 0.0, 0.0, None))));
    // a reset clears the latch: measured where it rests, the request is a slow contact again
    f.seed_measured(&deep[0], 0.0).unwrap();
    assert!(deep.iter().all(|h| allowed(&f.step(h, 0.0, 0.0, None))));
    // a gap in the calls: the same request rests on; one that came down meanwhile was not seen to do it slowly
    f.mark_gap();
    assert!(deep.iter().all(|h| allowed(&f.step(h, 0.0, 0.0, None))));
    f.seed_measured(&pose(0.0, 0.0, -20.0, 0.0, 0.0, 0.0), 0.0).unwrap();
    f.step(&pose(0.0, 0.0, -20.0, 0.0, 0.0, 0.0), 0.0, 0.0, None);
    f.mark_gap();
    assert!(deep.iter().all(|h| !allowed(&f.step(h, 0.0, 0.0, None))));
}

#[test]
fn a_slow_contact_stops_at_its_depth_limit() {
    // #92: straight down slowly, far beyond the limit, live and whole move known
    let Some(mut f) = causal("{}") else { return };
    let Some((a, p)) = fixtures() else { return };
    let mut full = PredictiveFilter::build(&a, &p, PredictiveConfig::shipped().unwrap()).unwrap();
    let m = [line(0.0, -54.0, 6.0), still(-54.0, 1.0), line(-54.0, 0.0, 6.0)].concat();
    assert!(f.core.distance_body(&m[300]) < -9.0);
    let t = live(&mut f, &m, true, None);
    let (u, _) = full.run(&m, &vec![0.0; m.len()], None).unwrap();
    assert_eq!(t[340].hold, Some("depth_limit"));
    for t in [&t, &u] {
        for (k, o) in t.iter().enumerate() {
            for c in f.core.contacts_body(&o.body_pose, f64::INFINITY) {
                let az = c.witness_head[1].atan2(c.witness_head[0]).to_degrees();
                assert!(c.signed_mm >= f.depth.level(az) - 2e-3, "{k}: {} at {az}", c.signed_mm);
            }
        }
        assert!(t[340].target_head < -1.0 && pose_delta(&t.last().unwrap().pose, &eye()).0 < 1e-4);
        assert!(t.windows(2).all(|w| pose_delta(&w[0].pose, &w[1].pose).0 < 0.7e-3), "no jump");
    }
}
