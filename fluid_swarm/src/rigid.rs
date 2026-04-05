//! Rigid-formation baseline.
//! Agents move directly to assigned positions in straight lines.
//! No collision avoidance, no flocking. The "dumb" baseline.

use crate::agent::{Agent, AgentId};
use crate::cost::CostMetrics;
use crate::forces;
use crate::vec2::Vec2;

#[derive(Debug, Clone)]
pub struct RigidSwarm {
    pub agents: Vec<Agent>,
    targets: Vec<Vec2>,
    speed: f32,
    cost: CostMetrics,
    collision_radius: f32,
}

impl RigidSwarm {
    pub fn from_positions(positions: &[Vec2], speed: f32) -> Self {
        let agents: Vec<Agent> = positions
            .iter()
            .enumerate()
            .map(|(i, &p)| Agent::new(i as AgentId, p))
            .collect();
        let targets = vec![Vec2::ZERO; positions.len()];
        Self {
            agents,
            targets,
            speed,
            cost: CostMetrics::new(),
            collision_radius: 10.0,
        }
    }

    pub fn set_circle_targets(&mut self, center: Vec2, radius: f32) {
        let n = self.agents.len();
        self.targets = (0..n)
            .map(|i| {
                let angle = 2.0 * std::f32::consts::PI * (i as f32) / (n as f32);
                Vec2::new(center.x + radius * angle.cos(), center.y + radius * angle.sin())
            })
            .collect();
        self.assign_targets_greedy();
    }

    pub fn set_split_targets(&mut self, center: Vec2, groups: usize, spread: f32) {
        let n = self.agents.len();
        let g = groups.max(1).min(n);
        let chunk = (n + g - 1) / g;
        let mut indices: Vec<usize> = (0..n).collect();
        indices.sort_by(|&a, &b| {
            self.agents[a].pos.x.partial_cmp(&self.agents[b].pos.x).unwrap()
        });
        for (rank, &idx) in indices.iter().enumerate() {
            let group = rank / chunk;
            self.agents[idx].group = group;
            let angle = 2.0 * std::f32::consts::PI * (group as f32) / (g as f32);
            self.targets[idx] = Vec2::new(
                center.x + spread * angle.cos(),
                center.y + spread * angle.sin(),
            );
        }
    }

    pub fn set_merge_target(&mut self, center: Vec2) {
        for t in &mut self.targets {
            *t = center;
        }
    }

    pub fn step(&mut self, dt: f32) {
        let n = self.agents.len();
        if n == 0 {
            return;
        }
        let mut step_distance = 0.0f32;
        let mut max_speed = 0.0f32;
        let mut total_speed = 0.0f32;

        for (i, agent) in self.agents.iter_mut().enumerate() {
            let diff = self.targets[i] - agent.pos;
            let dist = diff.length();
            if dist < 1.0 {
                agent.vel = Vec2::ZERO;
                continue;
            }
            let direction = diff.normalized();
            let move_dist = (self.speed * dt).min(dist);
            let displacement = direction * move_dist;
            agent.pos += displacement;
            agent.vel = direction * self.speed;
            agent.distance_traveled += move_dist;
            step_distance += move_dist;
            let s = agent.vel.length();
            total_speed += s;
            if s > max_speed {
                max_speed = s;
            }
        }

        let collisions = forces::count_collisions(&self.agents, self.collision_radius);
        let avg_speed = total_speed / n as f32;
        self.cost.record_step(step_distance, collisions, avg_speed, max_speed, 2.0);
    }

    pub fn cost(&self) -> &CostMetrics {
        &self.cost
    }

    pub fn positions(&self) -> Vec<Vec2> {
        self.agents.iter().map(|a| a.pos).collect()
    }

    pub fn centroid(&self) -> Vec2 {
        if self.agents.is_empty() {
            return Vec2::ZERO;
        }
        let sum: Vec2 = self.agents.iter().fold(Vec2::ZERO, |acc, a| acc + a.pos);
        sum / self.agents.len() as f32
    }

    fn assign_targets_greedy(&mut self) {
        let n = self.agents.len();
        let mut used = vec![false; n];
        let mut assignment: Vec<usize> = vec![0; n];
        for i in 0..n {
            let mut best_j = 0;
            let mut best_dist = f32::MAX;
            for j in 0..n {
                if used[j] {
                    continue;
                }
                let d = self.agents[i].pos.distance(self.targets[j]);
                if d < best_dist {
                    best_dist = d;
                    best_j = j;
                }
            }
            assignment[i] = best_j;
            used[best_j] = true;
        }
        let new_targets: Vec<Vec2> = assignment.iter().map(|&j| self.targets[j]).collect();
        self.targets = new_targets;
    }
}
