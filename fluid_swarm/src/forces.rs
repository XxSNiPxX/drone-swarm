//! Force computations:
//!   - Reynolds separation / alignment / cohesion
//!   - Olfati-Saber smooth collective potential V(q)
//!   - Formation-specific attractors
//!   - Velocity damping for energy minimization

use crate::agent::Agent;
use crate::vec2::Vec2;

/// Tunable physics parameters.
#[derive(Debug, Clone)]
pub struct ForceParams {
    pub separation_weight: f32,
    pub separation_radius: f32,
    pub alignment_weight: f32,
    pub cohesion_weight: f32,
    pub neighbor_radius: f32,
    /// Preferred inter-agent distance d*.  The pairwise potential has a
    /// minimum here — repulsion if closer, attraction if farther.
    pub preferred_distance: f32,
    pub potential_weight: f32,
    pub formation_weight: f32,
    pub max_force: f32,
    pub max_speed: f32,
    /// Velocity damping per tick (0.96 = light drag).
    pub damping: f32,
    pub collision_radius: f32,
}

impl Default for ForceParams {
    fn default() -> Self {
        Self {
            separation_weight: 2.5,
            separation_radius: 25.0,
            alignment_weight: 1.0,
            cohesion_weight: 1.0,
            neighbor_radius: 80.0,
            preferred_distance: 40.0,
            potential_weight: 1.8,
            formation_weight: 0.6,
            max_force: 4.0,
            max_speed: 120.0,
            damping: 0.96,
            collision_radius: 10.0,
        }
    }
}

/// Olfati-Saber smooth pairwise potential gradient.
/// F(r) = weight * (d* - r) / d*
#[inline]
fn potential_gradient(dist: f32, params: &ForceParams) -> f32 {
    if dist < 1e-6 || dist > params.neighbor_radius {
        return 0.0;
    }
    let d_star = params.preferred_distance;
    params.potential_weight * (d_star - dist) / d_star
}

/// Compute Reynolds + potential forces for ALL agents (O(n^2)).
/// Writes into each agent's `force` field.
pub fn compute_forces(agents: &mut [Agent], params: &ForceParams) {
    let n = agents.len();
    if n < 2 {
        return;
    }

    let snap: Vec<(Vec2, Vec2, usize)> = agents
        .iter()
        .map(|a| (a.pos, a.vel, a.group))
        .collect();

    for i in 0..n {
        let (pi, vi, gi) = snap[i];
        let mut separation = Vec2::ZERO;
        let mut alignment = Vec2::ZERO;
        let mut cohesion = Vec2::ZERO;
        let mut potential = Vec2::ZERO;
        let mut neighbor_count: f32 = 0.0;

        for j in 0..n {
            if i == j {
                continue;
            }
            let (pj, vj, gj) = snap[j];

            // Only same-group neighbors (critical for Split).
            if gi != gj {
                continue;
            }

            let diff = pj - pi;
            let dist = diff.length();
            if dist < 1e-6 {
                continue;
            }

            if dist < params.separation_radius {
                let strength = (params.separation_radius - dist) / params.separation_radius;
                separation += (pi - pj).normalized() * strength;
            }

            if dist < params.neighbor_radius {
                alignment += vj;
                cohesion += pj;
                neighbor_count += 1.0;

                let grad = potential_gradient(dist, params);
                potential += (pi - pj).normalized() * grad;
            }
        }

        let mut force = Vec2::ZERO;
        force += separation * params.separation_weight;

        if neighbor_count > 0.0 {
            let avg_vel = alignment / neighbor_count;
            force += (avg_vel - vi) * params.alignment_weight;

            let centroid = cohesion / neighbor_count;
            force += (centroid - pi) * params.cohesion_weight;
        }

        force += potential;
        agents[i].force = force.clamp_length(params.max_force);
    }
}

/// Apply formation-target force to each agent.
pub fn apply_formation_targets(agents: &mut [Agent], targets: &[Vec2], weight: f32, max_force: f32) {
    for (agent, &target) in agents.iter_mut().zip(targets.iter()) {
        let pull = (target - agent.pos) * weight;
        agent.force = (agent.force + pull).clamp_length(max_force);
    }
}

/// Count collision pairs (agents closer than `collision_radius`).
pub fn count_collisions(agents: &[Agent], collision_radius: f32) -> u32 {
    let mut count = 0u32;
    let n = agents.len();
    for i in 0..n {
        for j in (i + 1)..n {
            if agents[i].pos.distance(agents[j].pos) < collision_radius {
                count += 1;
            }
        }
    }
    count
}
