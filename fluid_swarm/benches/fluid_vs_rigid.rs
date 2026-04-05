use criterion::{black_box, criterion_group, criterion_main, Criterion};
use fluid_swarm::{Command, RigidSwarm, Swarm, Vec2};

fn bench_fluid_circle(c: &mut Criterion) {
    c.bench_function("fluid_circle_30", |b| {
        b.iter(|| {
            let mut swarm = Swarm::new(30, 600.0, 400.0);
            swarm.command(Command::Circle { radius: 100.0 });
            for _ in 0..300 {
                swarm.step(black_box(1.0 / 60.0));
            }
            swarm.cost().composite_cost()
        })
    });
}

fn bench_rigid_circle(c: &mut Criterion) {
    c.bench_function("rigid_circle_30", |b| {
        b.iter(|| {
            let positions: Vec<Vec2> = (0..30)
                .map(|i| Vec2::new((i as f32) * 20.0, (i as f32) * 13.0))
                .collect();
            let mut rigid = RigidSwarm::from_positions(&positions, 120.0);
            rigid.set_circle_targets(Vec2::new(300.0, 200.0), 100.0);
            for _ in 0..300 {
                rigid.step(black_box(1.0 / 60.0));
            }
            rigid.cost().composite_cost()
        })
    });
}

fn bench_fluid_split_merge(c: &mut Criterion) {
    c.bench_function("fluid_split_merge_30", |b| {
        b.iter(|| {
            let mut swarm = Swarm::new(30, 600.0, 400.0);
            swarm.command(Command::Split { groups: 3 });
            for _ in 0..200 {
                swarm.step(black_box(1.0 / 60.0));
            }
            swarm.command(Command::Merge);
            for _ in 0..200 {
                swarm.step(black_box(1.0 / 60.0));
            }
            swarm.cost().composite_cost()
        })
    });
}

criterion_group!(benches, bench_fluid_circle, bench_rigid_circle, bench_fluid_split_merge);
criterion_main!(benches);
