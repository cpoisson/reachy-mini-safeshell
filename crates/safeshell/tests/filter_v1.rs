//! Filter v1's seed in enforce mode: an output only when the seed is checked.
mod common;
use common::*;
use safeshell::filter::{flag, Config, Filter};

#[test]
fn seed_out_of_reach_gives_no_output_in_enforce_mode() {
    let Some((a, p)) = fixtures() else { return };
    let mut f = Filter::build(&a, &p, Config { margin_mm: 3.0, ..Config::default() }).unwrap();
    let far = pose(0.0, 0.0, 120.0, 0.0, 0.0, 0.0); // out of the Stewart platform's reach
    let o = f.step(&far, 0.0, 0.0, None, None);
    assert!(o.flags & flag::NO_SAFE_OUTPUT != 0 && o.pose[0][0].is_nan(), "{:?}", flag::names(o.flags));
    let o = f.step(&eye(), 0.0, 0.02, None, None);
    assert!(o.flags & flag::NO_SAFE_OUTPUT == 0 && o.pose[0][0].is_finite());
    // log mode: the request passes (observation only)
    let mut f = Filter::build(&a, &p, Config { enforce: false, ..Config::default() }).unwrap();
    let o = f.step(&far, 0.0, 0.0, None, None);
    assert!(o.flags & flag::LOG != 0 && o.pose == far);
}
