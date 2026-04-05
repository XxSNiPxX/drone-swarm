use serde::{Deserialize, Serialize};

use crate::vec2::Vec2;

/// High-level commands the user can issue to the swarm.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum Command {
    /// Form a circle of the given radius around the centroid.
    Circle { radius: f32 },
    /// Split into N sub-groups, each behaving as an independent flock.
    Split { groups: usize },
    /// Merge all sub-groups back into a single flock.
    Merge,
    /// Spread out: increase preferred inter-agent distance.
    Spread { strength: f32 },
    /// Move the swarm centroid toward a target.
    Goto { target: Vec2 },
    /// Free-flock with no formation target (default Reynolds behavior).
    Flock,
}
