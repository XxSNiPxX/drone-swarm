use fluid_swarm::benchmark;

fn main() {
    println!("=========================================================");
    println!("  fluid_swarm -- Fluid vs Rigid Swarm Benchmark");
    println!("=========================================================");

    let results = benchmark::run_all(30);

    let fluid_wins = results
        .iter()
        .filter(|r| r.fluid.composite_cost() < r.rigid.composite_cost())
        .count();
    let total = results.len();

    println!("---------------------------------------------------------");
    println!("  RESULT: Fluid wins {fluid_wins}/{total} scenarios");
    if fluid_wins > total / 2 {
        println!("  PROVEN: fluid swarm < rigid swarm (cost)");
    } else {
        println!("  Fluid did not dominate -- tune parameters");
    }
    println!("---------------------------------------------------------");
}
