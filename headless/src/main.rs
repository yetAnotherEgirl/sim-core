//! Runs a command log without graphics and prints the resulting state hash. With
//! `--frames`, passes time the way the game does at a warp instead, and prints what each
//! frame cost.

mod frames;

use sim::{
    Angle, BodyId, BuildingKind, Cargo, Command, CommandLog, Design, EntityId, PlayerId, Pos,
    ShipId, Stamped, Stop, TICKS_PER_SECOND, World,
};
use std::error::Error;
use std::process::ExitCode;
use std::sync::Arc;

const USAGE: &str = "usage: headless <log.ron | fleet:N> <ticks> [--jump] [--entities]
                [--frames WARP] [--csv PATH]
  fleet:N        N haulers on routes between pads on Solum and Pulvaris, instead of a log
  --jump         jump to the end instead of running every tick; the hash must not differ
  --entities     also print a hash for each entity
  --frames WARP  pass time as the game does at this warp, 60 frames a second, and print
                 what the frames cost (build with --release to compare with the game)
  --csv PATH     with --frames, also write every frame to PATH";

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
    let (mut warp, mut csv) = (None, None);
    let mut flags = flags.iter();
    while let Some(flag) = flags.next() {
        match flag.as_str() {
            "--jump" => jump = true,
            "--entities" => per_entity = true,
            "--frames" => {
                let value = flags.next().and_then(|w| w.parse::<u64>().ok());
                warp = Some(value.filter(|&w| w > 0).ok_or(USAGE)?);
            }
            "--csv" => csv = Some(flags.next().ok_or(USAGE)?.clone()),
            _ => return Err(USAGE.into()),
        }
    }
    let log = match path.strip_prefix("fleet:") {
        Some(count) => CommandLog {
            terrain_seed: 0,
            commands: fleet(count.parse().map_err(|_| USAGE)?),
        },
        None => CommandLog::from_ron(&std::fs::read_to_string(path)?)?,
    };

    // A log saved after a new terrain seed was picked (in the game's pause menu) is
    // for a world with that terrain.
    let mut world = match log.terrain_seed {
        0 => World::new(),
        _ => World::with_data(Arc::new(log.data())),
    };
    for stamped in log.commands {
        let (tick, seq) = (stamped.tick, stamped.seq);
        world
            .queue(stamped)
            .map_err(|why| format!("tick {tick} seq {seq}: {why:?}"))?;
    }
    if let Some(warp) = warp {
        frames::run(&mut world, ticks, warp, csv.as_deref())?;
        world.settle();
    } else if jump {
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

/// `count` haulers, each going between a pad of its own on Solum and one on the near side
/// of Pulvaris. They wait a little longer each, so that they soon stop flying together.
fn fleet(count: u32) -> Vec<Stamped> {
    const SOLUM: BodyId = BodyId(1);
    const PULVARIS: BodyId = BodyId(2);
    // Pads in a square, 100 m apart.
    let side = (1..).find(|n| n * n >= count).unwrap_or(1);
    let spot = |i: u32| {
        let (row, column) = (i64::from(i / side), i64::from(i % side));
        (row * 100_000, column * 100_000)
    };
    let pad = |body, x, i| {
        let (y, z) = spot(i);
        Command::BuildOnGround {
            kind: BuildingKind::DockingPad,
            body,
            at: Pos::new(x, y, z),
            heading: Angle::ZERO,
        }
    };
    let mut log = Vec::new();
    let mut at = |tick, cmd| {
        let seq = log.iter().filter(|s: &&Stamped| s.tick == tick).count() as u32;
        log.push(Stamped {
            tick,
            player: PlayerId(0),
            seq,
            cmd,
        });
    };
    for i in 0..count {
        at(0, pad(SOLUM, 640_000_000, i));
    }
    for i in 0..count {
        at(0, pad(PULVARIS, -174_000_000, i));
    }
    for i in 0..count {
        let design = Design::hauler();
        at(
            1,
            Command::BuildShip {
                pad: EntityId(i),
                design,
            },
        );
    }
    for i in 0..count {
        let dwell = 10 * 60 * TICKS_PER_SECOND + u64::from(i) * 7 * TICKS_PER_SECOND;
        let stop = |pad, cargo| Stop { pad, cargo, dwell };
        at(
            2,
            Command::SetRoute {
                ship: ShipId(i),
                stops: vec![
                    stop(EntityId(i), Cargo::Load),
                    stop(EntityId(count + i), Cargo::Unload),
                ],
                cruise: 3270,
            },
        );
    }
    log
}
