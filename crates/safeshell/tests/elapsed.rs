//! The causal mode with the time elapsed between calls (`elapsed`, #33): on the grid it is the fixed-rate filter;
//! off the grid the limits follow real time; close calls, stalls, the first call and a bad clock.
mod common;
use common::*;
use safeshell::config::V2Config;
use safeshell::filter::flag;
use safeshell::geom::*;
use safeshell::v2::{FilterV2, GAP_S, MIN_DT_S};

fn causal(json: &str) -> Option<FilterV2> {
    let (a, p) = fixtures()?;
    let mut c = V2Config::shipped().unwrap().causal();
    c.apply_json(json, None).unwrap();
    Some(FilterV2::build(&a, &p, c).unwrap())
}

/// The request at time t [s] of a 50 Hz move (linear between its samples).
fn at(m: &[M4], t: f64) -> M4 {
    let x = (t / 0.02).clamp(0.0, (m.len() - 1) as f64);
    let k = (x.floor() as usize).min(m.len() - 2);
    interpolate(&m[k], &m[k + 1], x - k as f64)
}

const T0: f64 = 5000.0; // a monotonic clock does not start at 0

#[test]
fn explicit_rate_does_not_read_the_clock() {
    let Some(mut a) = causal("{}") else { return };
    let Some(mut b) = causal("{}") else { return };
    for (name, m) in risky_moves() {
        a.reset();
        b.reset();
        for (k, h) in m.iter().enumerate() {
            let (x, y) = (a.step(h, 0.0, k as f64 * 0.02, Some(name)), b.step(h, 0.0, (k as f64 * 7.3).sin() * 1e3, Some(name)));
            assert!(x.pose == y.pose && x.slack.to_bits() == y.slack.to_bits() && x.cls == y.cls, "{name} {k}");
        }
    }
}

#[test]
fn uniform_50_hz_matches_the_fixed_rate() {
    let Some(mut fixed) = causal("{}") else { return };
    let Some(mut el) = causal(r#"{"elapsed": true}"#) else { return };
    let mut worst: f64 = 0.0;
    for (name, m) in risky_moves() {
        fixed.reset();
        el.reset();
        for (k, h) in m.iter().enumerate() {
            let a = fixed.step(h, 0.0, 0.0, Some(name));
            let b = el.step(h, 0.0, T0 + k as f64 * 0.02, Some(name));
            assert_eq!(a.cls, b.cls, "{name} {k}");
            let (dl, da) = pose_delta(&a.pose, &b.pose);
            worst = worst.max(dl * 1e3).max(da.to_degrees());
        }
    }
    // the same decisions; only the arithmetic of real times differs (round-off)
    assert!(worst < 1e-6, "{worst} mm or deg");
}

/// Runs `times` through an elapsed filter seeded at rest on the first request; checks every output against the
/// margins and its jump against the limits in real speed; returns the outputs. The margins: an accepted output is
/// outside them, or no further inside than the last output (a hold re-evaluated later may read slightly inside:
/// the gate's floor is then that value).
fn run_checked(f: &mut FilterV2, m: &[M4], times: &[f64]) -> Vec<TickV2Lite> {
    f.seed_measured(&at(m, times[0] - T0), 0.0).unwrap();
    let mut out: Vec<TickV2Lite> = vec![];
    let mut floor = 0.0f64;
    let mut speeds: Vec<(f64, f64, f64)> = vec![]; // the request's speeds since the last gap: (time, m/s, rad/s)
    let mut last: Option<(f64, M4, M4)> = None; // last processed call: time, request, output
    for &t in times {
        let h = at(m, t - T0);
        let o = f.step(&h, 0.0, t, None);
        assert!(o.error.is_none() && o.flags & flag::NO_SAFE_OUTPUT == 0, "{t}: {:?}", o.error);
        if o.cls != "held" {
            assert!(o.slack >= floor - 1e-9, "{t}: {} slack {} below {floor}", o.cls, o.slack);
        }
        floor = o.slack.min(0.0);
        let Some((tl, hl, pl)) = last else {
            last = Some((t, h, o.pose));
            out.push(TickV2Lite { t, pose: o.pose });
            continue;
        };
        let d = t - tl;
        if d < MIN_DT_S {
            assert_eq!(o.pose, pl, "{t}: a close call returns the last output");
            out.push(TickV2Lite { t, pose: o.pose });
            continue;
        }
        // the step: at most the larger of 1.2 x the request's speed over the last 0.5 s (since the last gap) and
        // the release speed, over this interval (at most GAP_S)
        if d > GAP_S {
            speeds.clear();
        } else {
            let (dl, da) = pose_delta(&hl, &h);
            speeds.push((t, dl / d, da / d));
        }
        speeds.retain(|s| s.0 > t - 0.5 + 1e-9);
        let v = speeds.iter().fold((0.0f64, 0.0f64), |a, s| (a.0.max(s.1), a.1.max(s.2)));
        let lim = ((1.2 * v.0).max(0.025) * d.min(GAP_S), (1.2 * v.1).max(30f64.to_radians()) * d.min(GAP_S));
        let (dl, da) = pose_delta(&pl, &o.pose);
        assert!(dl <= lim.0 * (1.0 + 1e-6) + 1e-12 && da <= lim.1 * (1.0 + 1e-6) + 1e-12, "{t}: step {dl} m {da} rad, limits {lim:?}");
        last = Some((t, h, o.pose));
        out.push(TickV2Lite { t, pose: o.pose });
    }
    out
}

struct TickV2Lite {
    t: f64,
    pose: M4,
}

fn grid(segments: &[(f64, f64)], start: f64) -> Vec<f64> {
    // (duration [s], interval [s]) segments
    let mut t = vec![start];
    for (dur, dt) in segments {
        let end = t.last().unwrap() + dur;
        while t.last().unwrap() + dt <= end + 1e-12 {
            t.push(t.last().unwrap() + dt);
        }
    }
    t
}

#[test]
fn rate_switch_keeps_the_margins_and_the_real_speed_limits() {
    let Some(mut f) = causal(r#"{"elapsed": true}"#) else { return };
    for (_, m) in risky_moves() {
        let dur = (m.len() - 1) as f64 * 0.02;
        let times = grid(&[(dur / 3.0, 0.02), (dur / 3.0, 1.0 / 60.0), (dur / 3.0, 1.0 / 46.0)], T0);
        run_checked(&mut f, &m, &times);
        let alt: Vec<f64> = grid(&[(dur, 0.02)], T0).iter().enumerate().map(|(k, t)| t + if k % 2 == 1 { -0.005 } else { 0.0 }).collect();
        run_checked(&mut f, &m, &alt);
    }
}

#[test]
fn a_stall_is_a_gap_and_a_burst_returns_the_last_output() {
    let Some(mut f) = causal(r#"{"elapsed": true}"#) else { return };
    let m = &risky_moves()[0].1; // pitch_down: the request moves fast through the stall
    let times = [grid(&[(0.6, 0.02)], T0), grid(&[(0.4, 0.02)], T0 + 0.8)].concat();
    let out = run_checked(&mut f, m, &times);
    // the call after the 0.2 s stall: the request's jump over it does not widen the limit (release speed, 0.1 s)
    let k = out.iter().position(|o| o.t > T0 + 0.7).unwrap();
    let (dl, da) = pose_delta(&out[k - 1].pose, &out[k].pose);
    assert!(dl <= 0.025 * GAP_S + 1e-9 && da <= 30f64.to_radians() * GAP_S + 1e-9, "{dl} {da}");
    // a burst: calls 1 ms apart
    let before = grid(&[(0.5, 0.02)], T0);
    let tb = *before.last().unwrap();
    let burst: Vec<f64> = [before.clone(), (1..=8).map(|i| tb + i as f64 * 0.001).collect(), grid(&[(0.5, 0.02)], tb + 0.02)].concat();
    let out = run_checked(&mut f, m, &burst);
    let k = before.len(); // the first call of the burst
    assert!(out[k..k + 4].iter().all(|o| o.pose == out[k - 1].pose), "the burst's first 4 ms return the last output");
}

#[test]
fn first_call_uses_one_tick_and_a_clock_going_back_holds() {
    let Some(mut f) = causal(r#"{"elapsed": true}"#) else { return };
    let measured = pose(0.0, 0.0, -5.0, 0.0, 10.0, 0.0);
    f.seed_measured(&measured, 0.0).unwrap();
    let far = pose(0.0, 0.0, 10.0, 0.0, -20.0, 0.0);
    let o = f.step(&far, 0.0, T0, None);
    let (dl, da) = pose_delta(&measured, &o.pose);
    assert!(dl * 1e3 <= 25.0 * 0.02 * 1.2 + 1e-6 && da.to_degrees() <= 30.0 * 0.02 * 1.2 + 1e-6, "{dl} {da}");
    let first = o.pose;
    for (k, now) in [T0 - 0.02, f64::NAN, T0 - 1.0].into_iter().enumerate() {
        let o = f.step(&far, 0.0, now, None);
        assert!(o.flags & flag::ERROR != 0 && o.pose == first, "{k}: holds the last output");
    }
    assert!(f.latched, "three failures in a row latch");
    f.unlatch();
    f.seed_measured(&measured, 0.0).unwrap();
    let o = f.step(&far, 0.0, T0 - 10.0, None); // after a reset any time is the first call
    assert!(o.error.is_none() && o.flags & flag::NO_SAFE_OUTPUT == 0);
}
