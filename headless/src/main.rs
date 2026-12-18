//! Runs a command log without graphics and prints the resulting state hash.

use sim::{Stamped, World};
use std::error::Error;
use std::process::ExitCode;

const USAGE: &str = "usage: headless <log.ron> <ticks> [--jump] [--entities]
  --jump      jump to the end instead of running every tick; the hash must not differ
  --entities  also print a hash for each entity";

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(why) => {
            eprintln!("{why}");
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<(), Box<dyn Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let [path, ticks, flags @ ..] = args.as_slice() else {
        return Err(USAGE.into());
    };
    let ticks: u64 = ticks.parse().map_err(|_| USAGE)?;
    let (mut jump, mut per_entity) = (false, false);
    for flag in flags {
        match flag.as_str() {
            "--jump" => jump = true,
            "--entities" => per_entity = true,
            _ => return Err(USAGE.into()),
        }
    }
    let log: Vec<Stamped> = ron::from_str(&std::fs::read_to_string(path)?)?;

    let mut world = World::new();
    for stamped in log {
        let (tick, seq) = (stamped.tick, stamped.seq);
        world
            .queue(stamped)
            .map_err(|why| format!("tick {tick} seq {seq}: {why:?}"))?;
    }
    if jump {
        world.jump_to(ticks);
    } else {
        for _ in 0..ticks {
            world.step();
        }
    }
    for outcome in world.take_outcomes() {
        if let Err(why) = outcome.result {
            eprintln!(
                "rejected: tick {} seq {}: {why:?}",
                outcome.tick, outcome.seq
            );
        }
    }

    // Comparing this output between two runs shows the first entity to differ.
    if per_entity {
        for (id, hash) in world.entity_hashes() {
            println!("entity {} {hash:016x}", id.0);
        }
    }
    println!("tick {} hash {:016x}", world.tick(), world.state_hash());
    Ok(())
}
