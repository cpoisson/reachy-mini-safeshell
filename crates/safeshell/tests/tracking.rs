//! The tracking model against the study's Python (tests/data/golden_v2.json, written by the study's
//! tools/parity_safeshell.py --golden).
use safeshell::config::{V2Config, SHIPPED_TRACKING_MODEL};
use safeshell::tracking::{step_response, Lag, TrackModel, Tracking};

fn golden() -> serde_json::Value {
    serde_json::from_str(include_str!("data/golden_v2.json")).unwrap()
}

#[test]
fn coupled_step_responses_match_the_study() {
    let g = golden();
    let dt = g["step_response"]["dt"].as_f64().unwrap();
    let want: Vec<Vec<Vec<f64>>> = serde_json::from_value(g["step_response"]["G"].clone()).unwrap();
    let m = TrackModel::parse(SHIPPED_TRACKING_MODEL).unwrap();
    assert!(m.coupled());
    let got = m.step_responses(dt, want.len());
    let mut worst: f64 = 0.0;
    for (k, w) in want.iter().enumerate() {
        for i in 0..6 {
            for j in 0..6 {
                worst = worst.max((got[k][i][j] - w[i][j]).abs());
            }
        }
    }
    assert!(worst < 1e-12, "max |Rust - Python| = {worst}");
    // the dead time: nothing moves before it; a step of one motor's target moves all six (coupling)
    assert!(got[0].iter().flatten().all(|x| *x == 0.0) && got[1].iter().flatten().all(|x| *x == 0.0));
    assert!((0..6).all(|i| got[10][i][0].abs() > 1e-4));
    // the diagonal settles at 1 (no static offset in G)
    let last = m.step_responses(dt, 400)[399];
    assert!((0..6).all(|i| (last[i][i] - 1.0).abs() < 1e-3), "{:?}", last);
}

#[test]
fn per_motor_step_response() {
    let l = Lag { d: 0.03, w: 20.0, z: 0.5 };
    assert_eq!(step_response(&l, 0.03), 0.0);
    let t: f64 = 0.1 - 0.03;
    let wd = 20.0 * (1.0f64 - 0.25).sqrt();
    let want = 1.0 - (-0.5 * 20.0 * t).exp() * ((wd * t).cos() + 0.5 / 0.75f64.sqrt() * (wd * t).sin());
    assert!((step_response(&l, 0.1) - want).abs() < 1e-15);
    assert!((step_response(&Lag { d: 0.0, w: 20.0, z: 1.0 }, 5.0) - 1.0).abs() < 1e-9);
    assert!((step_response(&Lag { d: 0.0, w: 20.0, z: 2.0 }, 5.0) - 1.0).abs() < 1e-9);
}

fn tracking(saturate: bool) -> Tracking {
    let c = V2Config::shipped().unwrap();
    Tracking::new(c.track_model.clone(), 0.02, 0.6, 7, vec![10, 13, 16], saturate)
}

#[test]
fn prediction_of_a_step_is_the_step_response() {
    let t = tracking(false);
    let g = t.model.step_responses(0.02, 40);
    let (q0, q1) = ([0.1, -0.2, 0.05, 0.3, -0.1, 0.2], [0.15, -0.1, 0.0, 0.25, 0.0, 0.1]);
    let hist = vec![q0; t.m];
    let p = t.predict(&hist, &q1);
    let js = [1usize, 2, 3, 4, 5, 6, 7, 10, 13, 16];
    for (r, j) in js.iter().enumerate() {
        let lag: [f64; 6] = std::array::from_fn(|i| q0[i] + (0..6).map(|c| g[*j][i][c] * (q1[c] - q0[c])).sum::<f64>());
        let want = t.statik(&lag);
        assert!((0..6).all(|i| (p[r][i] - want[i]).abs() < 1e-12), "tick {j}");
    }
    assert_eq!(p[p.len() - 1], t.statik(&q1)); // steady state
    // the whole-sequence form agrees: sent from rest on q0, q1 from index 5 on
    let mut seq = vec![q0; 5];
    seq.extend(vec![q1; 30]);
    let l = t.lagged(&seq);
    for (r, j) in js.iter().enumerate().take(7) {
        assert!((0..6).all(|i| (l[5 + j][i] - p[r][i]).abs() < 1e-12));
    }
}

#[test]
fn targets_beyond_the_joint_limits_are_saturated_first() {
    let (t, raw) = (tracking(true), tracking(false));
    let q0 = [0.0; 6];
    let beyond = [0.0, 0.0, 0.0, -1.66, 0.0, 0.0]; // stewart_4: -95 deg asked, the motor stops at -80 deg (-1.39626)
    let at = [0.0, 0.0, 0.0, -1.39626, 0.0, 0.0];
    let hist = vec![q0; t.m];
    assert_eq!(t.predict(&hist, &beyond), raw.predict(&hist, &at));
    assert_ne!(raw.predict(&hist, &beyond), raw.predict(&hist, &at));
    let mut seq = vec![q0; 3];
    seq.push(beyond);
    assert_eq!(t.lagged(&seq), raw.lagged(&[q0, q0, q0, at]));
}

/// A varied history of targets (radians), one per tick.
fn wiggle(n: usize) -> Vec<[f64; 6]> {
    (0..n).map(|k| std::array::from_fn(|i| 0.2 * ((k as f64) * 0.13 * (i + 1) as f64).sin())).collect()
}

#[test]
fn elapsed_time_predictions_match_the_grid_and_hold_targets_for_their_real_interval() {
    let mut t = tracking(false);
    t.enable_elapsed();
    let hist = wiggle(t.m);
    let q = [0.05, -0.1, 0.2, 0.0, 0.1, -0.05];
    // targets sent on the grid (absolute times far from 0, as a monotonic clock): the tick predictions
    let now = 12345.678;
    let ht: Vec<f64> = (0..t.m).map(|i| now - (t.m - i) as f64 * 0.02).collect();
    let (a, b) = (t.predict(&hist, &q), t.predict_t(&hist, &ht, now, &q));
    let worst = a.iter().zip(&b).flat_map(|(x, y)| (0..6).map(move |i| (x[i] - y[i]).abs())).fold(0.0, f64::max);
    assert!(worst < 1e-6, "predict_t on the grid: {worst} rad");
    let (a, b) = (t.predict_seq(&hist, &q), t.predict_seq_t(&hist, &ht, now, &q));
    assert!(a.iter().zip(&b).all(|(x, y)| (0..6).all(|i| (x[i] - y[i]).abs() < 1e-6)));
    // a target held for two ticks is the same history as that target sent twice: only the steps count
    let (q0, q1) = ([0.0; 6], [0.1, 0.0, -0.1, 0.05, 0.0, 0.0]);
    let one = t.predict_t(&[q0, q1], &[now - 1.0, now - 0.04], now, &q1);
    let two = t.predict_t(&[q0, q1, q1], &[now - 1.0, now - 0.04, now - 0.02], now, &q1);
    assert_eq!(one, two);
    // a step sent between grid times lies between the predictions of the two grid times
    let early = t.predict_t(&[q0], &[now - 1.0], now - 0.02, &q1); // the step 0.02 s earlier, seen from then
    let mid = t.predict_t(&[q0, q1], &[now - 1.0, now - 0.01], now, &q1);
    let late = t.predict_t(&[q0], &[now - 1.0], now, &q1);
    for j in 0..3 {
        for i in 0..6 {
            let (lo, hi) = (late[j][i].min(early[j + 1][i]), late[j][i].max(early[j + 1][i]));
            assert!(mid[j][i] >= lo - 1e-12 && mid[j][i] <= hi + 1e-12, "{j} {i}");
        }
    }
}
