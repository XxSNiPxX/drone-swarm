//! Main swarm controller.
//!
//! ```rust
//! use fluid_swarm::{Swarm, Command};
//! let mut swarm = Swarm::new(30, 400.0, 300.0);
//! swarm.command(Command::Circle { radius: 100.0 });
//! for _ in 0..300 { swarm.step(1.0 / 60.0); }
//! println!("{}", swarm.cost().summary("fluid"));
//! ```

use crate::agent::{Agent, AgentId};
use crate::command::Command;
use crate::cost::CostMetrics;
use crate::forces::{self, ForceParams};
use crate::vec2::Vec2;
use rand::Rng;
use rand::SeedableRng;

#[derive(Debug, Clone)]
pub struct Swarm {
    pub agents: Vec<Agent>,
    pub params: ForceParams,
    command: Command,
    targets: Vec<Vec2>,
    cost: CostMetrics,
    origin: Vec2,
    group_count: usize,
}

impl Swarm {
    /// Spawn `n` agents randomly within `width x height`.
    pub fn new(n: usize, width: f32, height: f32) -> Self {
        let mut rng = rand::thread_rng();
        Self::build(n, width, height, &mut rng)
    }

    /// Spawn `n` agents with a fixed seed — both nodes get identical positions.
    pub fn new_seeded(n: usize, width: f32, height: f32, seed: u64) -> Self {
        let mut rng = rand::rngs::StdRng::seed_from_u64(seed);
        Self::build(n, width, height, &mut rng)
    }

    fn build<R: Rng>(n: usize, width: f32, height: f32, rng: &mut R) -> Self {
        let origin = Vec2::new(width / 2.0, height / 2.0);
        let agents: Vec<Agent> = (0..n)
            .map(|i| {
                let pos = Vec2::new(rng.gen_range(0.0..width), rng.gen_range(0.0..height));
                Agent::new(i as AgentId, pos)
            })
            .collect();
        let targets = vec![origin; n];
        Self {
            agents,
            params: ForceParams::default(),
            command: Command::Flock,
            targets,
            cost: CostMetrics::new(),
            origin,
            group_count: 1,
        }
    }

    /// Spawn agents at explicit positions.
    pub fn with_positions(positions: &[Vec2]) -> Self {
        let agents: Vec<Agent> = positions
            .iter()
            .enumerate()
            .map(|(i, &p)| Agent::new(i as AgentId, p))
            .collect();
        let cx = positions.iter().map(|p| p.x).sum::<f32>() / positions.len() as f32;
        let cy = positions.iter().map(|p| p.y).sum::<f32>() / positions.len() as f32;
        let origin = Vec2::new(cx, cy);
        let targets = vec![origin; positions.len()];
        Self {
            agents,
            params: ForceParams::default(),
            command: Command::Flock,
            targets,
            cost: CostMetrics::new(),
            origin,
            group_count: 1,
        }
    }

    /// Issue a high-level command.  Recomputes formation targets.
    pub fn command(&mut self, cmd: Command) {
        match &cmd {
            Command::Circle { radius } => {
                let n = self.agents.len();
                let center = self.centroid();
                self.targets = (0..n)
                    .map(|i| {
                        let angle = 2.0 * std::f32::consts::PI * (i as f32) / (n as f32);
                        Vec2::new(
                            center.x + radius * angle.cos(),
                            center.y + radius * angle.sin(),
                        )
                    })
                    .collect();
                self.assign_targets_greedy();
                for a in &mut self.agents {
                    a.group = 0;
                }
                self.group_count = 1;
            }
            Command::Split { groups } => {
                let g = (*groups).max(1).min(self.agents.len());
                self.group_count = g;
                let mut indices: Vec<usize> = (0..self.agents.len()).collect();
                indices.sort_by(|&a, &b| {
                    self.agents[a]
                        .pos
                        .x
                        .partial_cmp(&self.agents[b].pos.x)
                        .unwrap()
                });
                let chunk = (indices.len() + g - 1) / g;
                for (rank, &idx) in indices.iter().enumerate() {
                    self.agents[idx].group = rank / chunk;
                }
                self.targets = self
                    .agents
                    .iter()
                    .map(|a| self.group_centroid(a.group))
                    .collect();
            }
            Command::Merge => {
                for a in &mut self.agents {
                    a.group = 0;
                }
                self.group_count = 1;
                let c = self.centroid();
                self.targets = vec![c; self.agents.len()];
            }
            Command::Spread { strength } => {
                self.params.preferred_distance = 40.0 + strength * 30.0;
                self.targets = self.agents.iter().map(|a| a.pos).collect();
            }
            Command::Goto { target } => {
                self.targets = vec![*target; self.agents.len()];
            }
            Command::Flock => {
                self.targets = self.agents.iter().map(|a| a.pos).collect();
            }
        }
        self.command = cmd;
    }

    /// Advance the simulation by `dt` seconds.
    pub fn step(&mut self, dt: f32) {
        let n = self.agents.len();
        if n == 0 {
            return;
        }

        for a in &mut self.agents {
            a.force = Vec2::ZERO;
        }

        forces::compute_forces(&mut self.agents, &self.params);

        if !matches!(self.command, Command::Flock) {
            forces::apply_formation_targets(
                &mut self.agents,
                &self.targets,
                self.params.formation_weight,
                self.params.max_force,
            );
        }

        let mut step_distance = 0.0f32;
        let mut max_speed = 0.0f32;
        let mut total_speed = 0.0f32;
        for a in &mut self.agents {
            let d = a.integrate(dt, self.params.max_speed, self.params.damping);
            step_distance += d;
            let s = a.vel.length();
            total_speed += s;
            if s > max_speed {
                max_speed = s;
            }
        }

        let collisions = forces::count_collisions(&self.agents, self.params.collision_radius);
        let avg_speed = total_speed / n as f32;
        self.cost
            .record_step(step_distance, collisions, avg_speed, max_speed, 2.0);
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

    pub fn group_centroid(&self, group: usize) -> Vec2 {
        let members: Vec<&Agent> = self.agents.iter().filter(|a| a.group == group).collect();
        if members.is_empty() {
            return self.centroid();
        }
        let sum: Vec2 = members.iter().fold(Vec2::ZERO, |acc, a| acc + a.pos);
        sum / members.len() as f32
    }

    pub fn avg_speed(&self) -> f32 {
        if self.agents.is_empty() {
            return 0.0;
        }
        self.agents.iter().map(|a| a.vel.length()).sum::<f32>() / self.agents.len() as f32
    }

    pub fn snapshot_json(&self) -> String {
        serde_json::to_string(
            &self
                .agents
                .iter()
                .map(|a| {
                    serde_json::json!({
                        "id": a.id, "x": a.pos.x, "y": a.pos.y,
                        "vx": a.vel.x, "vy": a.vel.y, "group": a.group,
                    })
                })
                .collect::<Vec<_>>(),
        )
        .unwrap()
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
