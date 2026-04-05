# fluid_swarm

Pure Rust physics library for decentralized swarm coordination.
No Vertex dependency — can be used standalone for simulation and benchmarking.

## What's inside

| File | Purpose |
|------|---------|
| `vec2.rs` | 2D vector math (add, sub, normalize, clamp, rotate) |
| `agent.rs` | Agent struct: `{id, pos, vel, force, group, distance_traveled}` |
| `command.rs` | `enum Command { Circle, Split, Merge, Spread, Goto, Flock }` |
| `forces.rs` | Reynolds separation/alignment/cohesion + Olfati-Saber potential |
| `cost.rs` | CostMetrics: total distance, collisions, stabilization step |
| `swarm.rs` | `Swarm` controller — the main API: `new()`, `command()`, `step()` |
| `rigid.rs` | Rigid baseline (straight-line movement, no collision avoidance) |
| `benchmark.rs` | Fluid-vs-rigid comparison: Circle, Split→Merge, full reconfig |
| `vertex_bridge.rs` | Wire types for Vertex consensus broadcast |

## Usage

```rust
use fluid_swarm::{Swarm, Command};

let mut swarm = Swarm::new(30, 600.0, 400.0);
swarm.command(Command::Circle { radius: 120.0 });

for _ in 0..300 {
    swarm.step(1.0 / 60.0);
}

println!("Cost: {:.1}", swarm.cost().composite_cost());
println!("Collisions: {}", swarm.cost().total_collisions);
```

## Run benchmarks

```bash
cargo run -p fluid_swarm --example demo   # prints fluid vs rigid comparison
cargo bench -p fluid_swarm                # criterion benchmarks
```

## Physics

Forces computed per agent per tick (O(n²)):

1. **Separation** — repel if closer than `separation_radius`
2. **Alignment** — steer toward average neighbor velocity
3. **Cohesion** — steer toward neighbor centroid
4. **Olfati-Saber potential** — smooth V(q) with minimum at `preferred_distance`
5. **Formation pull** — attract toward assigned target point (circle/split/merge)

Integration: semi-implicit Euler with velocity damping.

## Cost function

```
composite_cost = distance × 0.001 + stabilization_step × 0.5 + collisions × 10
```

Fluid wins because: local negotiation avoids path crossings, damping prevents
overshoot, potential field provides soft collision avoidance (rigid has none).
