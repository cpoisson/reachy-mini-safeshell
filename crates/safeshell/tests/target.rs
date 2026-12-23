//! Target clearance's seed in enforce mode: an output only when the seed is checked.
mod common;
use common::*;
use safeshell::target::{flag, TargetConfig, TargetFilter};

#[test]
fn seed_out_of_reach_gives_no_output_in_enforce_mode() {
    let Some((a, p)) = fixtures() else { return };
    let mut f = TargetFilter::build(&a, &p, TargetConfig { margin_mm: 3.0, ..TargetConfig::default() }).unwrap();
    let far = pose(0.0, 0.0, 120.0, 0.0, 0.0, 0.0); // out of the Stewart platform's reach
    let o = f.step(&far, 0.0, 0.0, None, None);
    assert!(o.flags & flag::NO_SAFE_OUTPUT != 0 && o.pose[0][0].is_nan(), "{:?}", flag::names(o.flags));
    let o = f.step(&eye(), 0.0, 0.02, None, None);
    assert!(o.flags & flag::NO_SAFE_OUTPUT == 0 && o.pose[0][0].is_finite());
    // log mode: the request passes (observation only)
    let mut f = TargetFilter::build(&a, &p, TargetConfig { enforce: false, ..TargetConfig::default() }).unwrap();
    let o = f.step(&far, 0.0, 0.0, None, None);
    assert!(o.flags & flag::LOG != 0 && o.pose == far);
}

#[test]
fn a_seed_inside_the_margin_is_replaced_by_one_outside() {
    // #21: the first request hits the model; a whole move and a live seed start outside the margin instead, whatever
    // the move's name (#44: no name is exempt)
    let Some((a, p)) = fixtures() else { return };
    let held = pose(-10.131, -3.512, -9.469, 30.0, 22.5, 45.0);
    let cfg = || TargetConfig { margin_mm: 2.0, ..TargetConfig::default() };
    let mut f = TargetFilter::build(&a, &p, cfg()).unwrap();
    let t: Vec<f64> = (0..50).map(|k| k as f64 * 0.02).collect();
    let out = f.run_move(&vec![held; 50], &[0.0; 50], &t, None, None);
    assert!(out.iter().all(|o| o.as_ref().unwrap().slack_mm >= 0.0));
    let mut f = TargetFilter::build(&a, &p, cfg()).unwrap();
    let o = f.step(&held, 0.0, 0.0, None, None);
    assert!(o.flags & flag::NO_SAFE_OUTPUT == 0 && o.slack_mm >= 0.0, "{:?} {}", flag::names(o.flags), o.slack_mm);
    let mut f = TargetFilter::build(&a, &p, cfg()).unwrap();
    let out = f.run_move(&vec![held; 2], &[0.0; 2], &t[..2], None, Some("sleep"));
    assert!(out[0].as_ref().unwrap().slack_mm >= 0.0);
    // a configuration that still names moves is read, and the names are ignored
    let mut c = cfg();
    c.apply(serde_json::json!({"allow_tags": ["sleep"]}).as_object().unwrap()).unwrap();
    let mut f = TargetFilter::build(&a, &p, c).unwrap();
    let out = f.run_move(&vec![held; 2], &[0.0; 2], &t[..2], None, Some("sleep"));
    assert!(out[0].as_ref().unwrap().slack_mm >= 0.0);
}
