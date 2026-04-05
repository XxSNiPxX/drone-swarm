//! # fluid_swarm
//!
//! Decentralized swarm coordination that behaves like a controllable fluid.
//!
//! Built on:
//! - Reynolds (1987) — separation, alignment, cohesion
//! - Olfati-Saber (2006) — smooth collective potentials
//! - Optimal control (2019) — energy-cost minimization
//! - Hanada-Lee-Chong (2007) — adaptive split/merge
//!
//! ## Quick start
//!
//! ```rust
//! use fluid_swarm::{Swarm, Command};
//!
//! let mut swarm = Swarm::new(30, 600.0, 400.0);
//! swarm.command(Command::Circle { radius: 100.0 });
//!
//! for _ in 0..300 {
//!     swarm.step(1.0 / 60.0);
//! }
//!
//! let cost = swarm.cost();
//! println!("Total distance: {:.0}", cost.total_distance);
//! println!("Collisions:     {}", cost.total_collisions);
//! ```

pub mod vec2;
pub mod agent;
pub mod command;
pub mod cost;
pub mod forces;
pub mod swarm;
pub mod rigid;
pub mod benchmark;
pub mod vertex_bridge;

pub use command::Command;
pub use cost::CostMetrics;
pub use forces::ForceParams;
pub use swarm::Swarm;
pub use rigid::RigidSwarm;
pub use vec2::Vec2;
pub use vertex_bridge::SwarmMessage;
