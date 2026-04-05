use serde::{Deserialize, Serialize};

use crate::vec2::Vec2;

pub type AgentId = u32;

/// A single member of the swarm.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Agent {
    pub id: AgentId,
    pub pos: Vec2,
    pub vel: Vec2,
    #[serde(skip)]
    pub force: Vec2,
    pub group: usize,
    pub distance_traveled: f32,
}

impl Agent {
    pub fn new(id: AgentId, pos: Vec2) -> Self {
        Self {
            id,
            pos,
            vel: Vec2::ZERO,
            force: Vec2::ZERO,
            group: 0,
            distance_traveled: 0.0,
        }
    }

    /// Integrate forces -> velocity -> position (semi-implicit Euler).
    /// Returns displacement magnitude for cost tracking.
    pub fn integrate(&mut self, dt: f32, max_speed: f32, damping: f32) -> f32 {
        self.vel = (self.vel + self.force * dt) * damping;
        self.vel = self.vel.clamp_length(max_speed);

        let displacement = self.vel * dt;
        self.pos += displacement;

        let dist = displacement.length();
        self.distance_traveled += dist;
        dist
    }
}
