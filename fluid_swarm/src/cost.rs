use serde::{Deserialize, Serialize};

/// Accumulated cost metrics for a swarm run.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct CostMetrics {
    pub total_distance: f32,
    pub steps: u32,
    pub stabilized_at: Option<u32>,
    pub total_collisions: u32,
    pub peak_speed: f32,
}

impl CostMetrics {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn record_step(
        &mut self,
        step_distance: f32,
        step_collisions: u32,
        avg_speed: f32,
        max_speed: f32,
        stability_threshold: f32,
    ) {
        self.steps += 1;
        self.total_distance += step_distance;
        self.total_collisions += step_collisions;
        if max_speed > self.peak_speed {
            self.peak_speed = max_speed;
        }
        if self.stabilized_at.is_none() && avg_speed < stability_threshold {
            self.stabilized_at = Some(self.steps);
        }
    }

    /// Composite cost scalar (lower is better).
    pub fn composite_cost(&self) -> f32 {
        let stab_penalty = match self.stabilized_at {
            Some(s) => s as f32,
            None => self.steps as f32 * 2.0,
        };
        self.total_distance * 0.001
            + stab_penalty * 0.5
            + self.total_collisions as f32 * 10.0
    }

    pub fn summary(&self, label: &str) -> String {
        format!(
            "{label:<12} dist={:.0}  stab={:>4}  collisions={:<4}  cost={:.1}",
            self.total_distance,
            self.stabilized_at
                .map(|s| format!("{s}"))
                .unwrap_or_else(|| "---".to_string()),
            self.total_collisions,
            self.composite_cost(),
        )
    }
}
