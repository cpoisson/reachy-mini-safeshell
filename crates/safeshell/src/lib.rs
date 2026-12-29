//! safeshell: keeps Reachy Mini's head and Stewart rods off its body shell.
//!
//! Community project, not affiliated with or endorsed by Pollen Robotics. Pollen provides the robot's meshes,
//! URDF and kinematics data (read from an installed `reachy_mini` package, see [`assets::Assets`]) and the IK/FK
//! crate `reachy_mini_rust_kinematics`; this crate adds the collision model built on them, the tracking model,
//! the filters and the move checker.
//!
//! * [`assets`]: Pollen's data (STL meshes, URDF, kinematics), the geometry profiles (`pollen-fine`, `pollen-coarse`),
//!   the rim band of the shell opening and the rod geometry;
//! * [`core`]: signed head/shell clearance (parry3d GJK/EPA) with the cascade's exact lower bounds;
//! * [`tracking`]: the tracking model (coupled 9-parameter model of the head on its six servos, or the older
//!   per-motor lag model);
//! * [`config`]: Predictive clearance's parameters, read from the shared parameter file (shipped: [`config::SHIPPED_CONFIG`]);
//! * [`predictive`]: Predictive clearance, whole move known (full mode) and live (causal mode: bounded work, fail-safe);
//! * [`target`]: Target clearance (commanded poses only, any geometry profile);
//! * [`check`]: the move checker and its proposed fix;
//! * [`hook`]: the daemon hook's per-call logic, unpipelined or pipelined on a worker thread.
//!
//! ```no_run
//! use safeshell::{assets::Assets, config::PredictiveConfig, predictive::PredictiveFilter};
//! let assets = Assets::new("/path/to/site-packages/reachy_mini").unwrap();
//! let profile = assets.pollen_fine().unwrap();
//! let mut f = PredictiveFilter::build(&assets, &profile, PredictiveConfig::shipped().unwrap().causal()).unwrap();
//! let out = f.step(&[[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]], 0.0, 0.0, None);
//! println!("{} {:?}", out.cls, out.pose);
//! ```

pub mod assets;
pub mod check;
pub mod config;
pub mod core;
pub mod geom;
pub mod hook;
mod measured;
pub mod predictive;
pub mod target;
pub mod tracking;

pub use crate::core::{Contact, Core, Hit};
pub use crate::geom::M4;
