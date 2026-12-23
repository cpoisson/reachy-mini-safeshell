//! The daemon hook's per-call logic: gaps, measured reseeds, latch, pipelining.
mod common;
use common::*;
use safeshell::config::PredictiveConfig;
use safeshell::hook::PredictiveHook;
use safeshell::predictive::PredictiveFilter;
use safeshell::target::flag;

fn hook(pipeline: bool, json: &str) -> Option<PredictiveHook> {
    let (a, p) = fixtures()?;
    let mut c = PredictiveConfig::shipped().unwrap().causal();
    c.apply_json(json, None).unwrap();
    Some(PredictiveHook::new(PredictiveFilter::build(&a, &p, c).unwrap(), pipeline))
}

#[test]
fn a_gap_without_a_measured_pose_carries_on_from_the_last_output() {
    let Some(mut h) = hook(false, "{}") else { return };
    let m = &risky_moves()[0].1;
    let mut last = None;
    for (k, t) in m.iter().enumerate().take(40) {
        last = Some(h.call(t, 0.0, k as f64 * 0.02, None).unwrap().pose);
    }
    // 1 s later (IK not run meanwhile), a far request: the output moves from the last one, rate limited
    let far = pose(0.0, 0.0, 15.0, 0.0, -25.0, 0.0);
    let o = h.call(&far, 0.0, 2.0, None).unwrap();
    let (dl, _) = safeshell::geom::pose_delta(&last.unwrap(), &o.pose);
    assert!(dl * 1e3 < 5.0, "carried on: {dl}");
    assert_eq!(h.reseeds, 0);
    // with a measured pose, it reseeds from it
    let measured = pose(0.0, 0.0, 5.0, 0.0, 0.0, 0.0);
    let o = h.call(&far, 0.0, 4.0, Some((measured, 0.0))).unwrap();
    assert_eq!(h.reseeds, 1);
    let (dl, _) = safeshell::geom::pose_delta(&measured, &o.pose);
    assert!(dl * 1e3 < 5.0, "from the measured pose: {dl}");
}

#[test]
fn enforce_never_sends_an_unchecked_request() {
    let Some(mut h) = hook(false, r#"{"proj_iters": 0}"#) else { return };
    let deep = pose(0.0, 0.0, -20.0, 0.0, 40.0, 0.0);
    assert!(h.call(&deep, 0.0, 0.0, None).is_err(), "seed inside the margins: an error, nothing sent");
    assert!(h.call(&deep, 0.0, 0.02, None).is_err());
    assert!(h.call(&eye(), 0.0, 0.04, None).is_ok());
    // a latch survives gaps; unlatch clears it
    h.filter().latched = true;
    let o = h.call(&eye(), 0.0, 3.0, None).unwrap();
    assert!(o.tick.unwrap().flags & flag::LATCHED != 0);
    h.unlatch();
    assert!(h.call(&eye(), 0.0, 3.02, None).unwrap().tick.unwrap().flags & flag::LATCHED == 0);
}

#[test]
fn pipelined_is_the_same_outputs_one_tick_later() {
    let (Some(mut seq), Some(mut pip)) = (hook(false, "{}"), hook(true, "{}")) else { return };
    let m = &risky_moves()[4].1;
    let mut a = vec![];
    let mut b = vec![];
    for (k, t) in m.iter().enumerate() {
        a.push(seq.call(t, 0.0, k as f64 * 0.02, None).unwrap().pose);
        if k > 0 {
            pip.drain_wait(); // the worker always on time
        }
        let o = pip.call(t, 0.0, k as f64 * 0.02, None).unwrap();
        assert!(!o.late);
        b.push(o.pose);
    }
    // call 0 seeds (both), call 1 holds the seed, call k >= 2 returns the result of request k - 1
    assert_eq!(b[0], a[0]);
    assert_eq!(b[1], a[0]);
    for k in 2..m.len() {
        assert_eq!(b[k], a[k - 1], "{k}");
    }
}

#[test]
fn pipelined_late_result_holds_the_last_output() {
    let Some(mut pip) = hook(true, "{}") else { return };
    let m = &risky_moves()[4].1;
    let mut prev = None;
    let mut lates = 0;
    for (k, t) in m.iter().enumerate() {
        let o = pip.call(t, 0.0, k as f64 * 0.02, None).unwrap(); // no wait: the worker is often late
        if o.late {
            lates += 1;
            assert_eq!(Some(o.pose), prev, "{k}: late holds the last output");
        }
        assert!(o.tick.is_some_and(|t| t.flags & flag::NO_SAFE_OUTPUT == 0));
        prev = Some(o.pose);
    }
    assert_eq!(lates as u64, pip.late);
}
