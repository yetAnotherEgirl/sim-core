fn main() {
    let ticks: u64 = std::env::args()
        .nth(1)
        .and_then(|s| s.parse().ok())
        .unwrap_or(600);

    let mut world = sim::World::new();
    for _ in 0..ticks {
        world.step();
    }
    println!("ran {ticks} ticks, world tick = {}", world.tick());
}