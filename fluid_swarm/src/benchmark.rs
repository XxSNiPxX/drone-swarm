//! Fluid-vs-rigid comparison scenarios.

use crate::command::Command;
use crate::cost::CostMetrics;
use crate::rigid::RigidSwarm;
use crate::swarm::Swarm;
use crate::vec2::Vec2;
use rand::Rng;

#[derive(Debug, Clone)]
pub struct BenchmarkResult {
    pub scenario: String,
    pub fluid: CostMetrics,
    pub rigid: CostMetrics,
}

impl BenchmarkResult {
    pub fn print(&self) {
        println!("=== {} ===", self.scenario);
        println!("  {}", self.fluid.summary("Fluid"));
        println!("  {}", self.rigid.summary("Rigid"));
        let fc = self.fluid.composite_cost();
        let rc = self.rigid.composite_cost();
        let winner = if fc < rc { "FLUID WINS" } else { "RIGID WINS" };
        println!("  ratio={:.2}  -> {winner}", fc / rc.max(0.001));
        println!();
    }
}

fn random_positions(n: usize, width: f32, height: f32) -> Vec<Vec2> {
    let mut rng = rand::thread_rng();
    (0..n)
        .map(|_| Vec2::new(rng.gen_range(0.0..width), rng.gen_range(0.0..height)))
        .collect()
}

/// Scenario 1: Form a circle from random scatter.
pub fn bench_circle(n: usize) -> BenchmarkResult {
    let positions = random_positions(n, 600.0, 400.0);
    let center = Vec2::new(300.0, 200.0);
    let radius = 120.0;

    let mut fluid = Swarm::with_positions(&positions);
    fluid.command(Command::Circle { radius });
    for _ in 0..400 {
        fluid.step(1.0 / 60.0);
    }

    let mut rigid = RigidSwarm::from_positions(&positions, 120.0);
    rigid.set_circle_targets(center, radius);
    for _ in 0..400 {
        rigid.step(1.0 / 60.0);
    }

    BenchmarkResult {
        scenario: format!("Circle formation (n={n})"),
        fluid: fluid.cost().clone(),
        rigid: rigid.cost().clone(),
    }
}

/// Scenario 2: Split into groups, then merge back.
pub fn bench_split_merge(n: usize, groups: usize) -> BenchmarkResult {
    let positions = random_positions(n, 600.0, 400.0);
    let center = Vec2::new(300.0, 200.0);

    let mut fluid = Swarm::with_positions(&positions);
    fluid.command(Command::Split { groups });
    for _ in 0..200 {
        fluid.step(1.0 / 60.0);
    }
    fluid.command(Command::Merge);
    for _ in 0..200 {
        fluid.step(1.0 / 60.0);
    }

    let mut rigid = RigidSwarm::from_positions(&positions, 120.0);
    rigid.set_split_targets(center, groups, 150.0);
    for _ in 0..200 {
        rigid.step(1.0 / 60.0);
    }
    rigid.set_merge_target(center);
    for _ in 0..200 {
        rigid.step(1.0 / 60.0);
    }

    BenchmarkResult {
        scenario: format!("Split({groups})->Merge (n={n})"),
        fluid: fluid.cost().clone(),
        rigid: rigid.cost().clone(),
    }
}

/// Scenario 3: Circle -> Split -> Merge.
pub fn bench_full_reconfig(n: usize) -> BenchmarkResult {
    let positions = random_positions(n, 600.0, 400.0);
    let center = Vec2::new(300.0, 200.0);

    let mut fluid = Swarm::with_positions(&positions);
    fluid.command(Command::Circle { radius: 100.0 });
    for _ in 0..200 {
        fluid.step(1.0 / 60.0);
    }
    fluid.command(Command::Split { groups: 3 });
    for _ in 0..200 {
        fluid.step(1.0 / 60.0);
    }
    fluid.command(Command::Merge);
    for _ in 0..200 {
        fluid.step(1.0 / 60.0);
    }

    let mut rigid = RigidSwarm::from_positions(&positions, 120.0);
    rigid.set_circle_targets(center, 100.0);
    for _ in 0..200 {
        rigid.step(1.0 / 60.0);
    }
    rigid.set_split_targets(center, 3, 150.0);
    for _ in 0..200 {
        rigid.step(1.0 / 60.0);
    }
    rigid.set_merge_target(center);
    for _ in 0..200 {
        rigid.step(1.0 / 60.0);
    }

    BenchmarkResult {
        scenario: format!("Circle->Split->Merge (n={n})"),
        fluid: fluid.cost().clone(),
        rigid: rigid.cost().clone(),
    }
}

/// Run all benchmarks.
pub fn run_all(n: usize) -> Vec<BenchmarkResult> {
    let results = vec![
        bench_circle(n),
        bench_split_merge(n, 3),
        bench_full_reconfig(n),
    ];
    println!();
    for r in &results {
        r.print();
    }
    results
}
