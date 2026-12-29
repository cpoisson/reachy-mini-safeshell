//! The measured pose against the platform and the motors (#101).
mod common;
use common::*;
use safeshell::assets::JOINT_LIMITS;
use safeshell::config::PredictiveConfig;
use safeshell::geom::{body_to_world, pose_delta};
use safeshell::predictive::PredictiveFilter;

/// Over the head's range: a true pose is kept, with its motors and without, and the motors alone give it back when the
/// robot reports another one.
#[test]
fn the_motors_give_the_true_pose_over_the_heads_range() {
    let Some((a, p)) = fixtures() else { return };
    let mut f = PredictiveFilter::build(&a, &p, PredictiveConfig::shipped().unwrap().causal()).unwrap();
    let wrong = pose(0.0, 0.0, -58.1, 0.2, 1.8, -179.0);
    let by = 1.2;
    assert!(f.measured_pose(&wrong, by, None).is_none());
    let mut n = 0;
    for yaw in [-75.0, -65.0, -40.0, 0.0, 20.0, 65.0, 75.0] {
        for z in [-35.0, -20.0, 0.0, 8.0] {
            for (r, pi) in [(0.0, 0.0), (20.0, 0.0), (-20.0, 10.0), (0.0, 25.0), (0.0, -25.0)] {
                for (x, y) in [(0.0, 0.0), (15.0, -10.0)] {
                    let t = pose(x, y, z, r, pi, yaw);
                    let world = body_to_world(&t, by);
                    let Some(q) = f.ik6(&t) else { continue };
                    if (0..6).any(|i| q[i] < JOINT_LIMITS[i + 1][0] - 0.2 || q[i] > JOINT_LIMITS[i + 1][1] + 0.2) {
                        continue; // more than 11 degrees past a motor's limit
                    }
                    assert_eq!(f.measured_pose(&world, by, None), Some(world), "{x} {y} {z} {r} {pi} {yaw}");
                    assert_eq!(f.measured_pose(&world, by, Some(&q)), Some(world));
                    let (m, rad) = pose_delta(&f.measured_pose(&wrong, by, Some(&q)).unwrap(), &world);
                    assert!(m < 1e-3 && rad < 0.02, "{x} {y} {z} {r} {pi} {yaw}: {m} {rad}");
                    n += 1;
                }
            }
        }
    }
    assert!(n > 200, "{n}");
}
