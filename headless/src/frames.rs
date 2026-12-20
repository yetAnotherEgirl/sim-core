//! Passes time the way the game's `SimWorld` does at a warp, frame by frame, and says
//! what the frames cost: to find out where time goes without Godot.
//!
//! Each frame owes `warp` ticks (at 60 frames a second), passed in chunks of a second of
//! game time until they are done, the frame's budget runs out, or a flight plan being run
//! hasn't got further, as in the bridge's `pass_time`. Then every ship's pose is taken, as
//! drawing them does.

use sim::{Profile, Span, TICKS_PER_SECOND, Tick, World};
use std::error::Error;
use std::fmt::Write as _;
use std::time::{Duration, Instant};

/// As `TIME_PER_FRAME` in the bridge.
const TIME_PER_FRAME: Duration = Duration::from_millis(8);
/// A frame, as the screen shows them. Frames that finish sooner wait for the rest, as
/// with vsync, so that plans being run on the workers get the time they would get.
const FRAME: Duration = Duration::from_micros(16_667);
/// Frames shown as the slowest.
const SLOWEST: usize = 5;

/// Reads one of the costs of a frame.
type Getter = fn(&Frame) -> Duration;

struct Frame {
    tick: Tick,
    passed: Tick,
    pass: Duration,
    ships: Duration,
    profile: Profile,
}

impl Frame {
    fn total(&self) -> Duration {
        self.pass + self.ships
    }
}

pub fn run(
    world: &mut World,
    ticks: Tick,
    warp: u64,
    csv: Option<&str>,
) -> Result<(), Box<dyn Error>> {
    let mut frames = Vec::new();
    let mut owed: Tick = 0;
    world.take_profile();
    while world.tick() < ticks {
        owed += warp;
        let first = world.tick();
        let goal = (first + owed).min(ticks);
        let frame_start = Instant::now();
        let start = frame_start;
        while world.tick() < goal {
            let ready = world.plans_ready_until().unwrap_or(goal);
            let next = (world.tick() + TICKS_PER_SECOND).min(goal).min(ready);
            if next <= world.tick() {
                break;
            }
            world.pass_to(next);
            if start.elapsed() > TIME_PER_FRAME {
                break;
            }
        }
        let pass = start.elapsed();
        let passed = world.tick() - first;
        owed = if world.tick() < goal {
            0
        } else {
            owed - passed
        };

        let start = Instant::now();
        let ids: Vec<_> = world.ship_ids().collect();
        for id in ids {
            world.ship_pose(id);
        }
        let ships = start.elapsed();
        frames.push(Frame {
            tick: first,
            passed,
            pass,
            ships,
            profile: world.take_profile(),
        });
        if let Some(rest) = FRAME.checked_sub(frame_start.elapsed()) {
            std::thread::sleep(rest);
        }
    }
    print!("{}", report(&frames, warp));
    if let Some(path) = csv {
        std::fs::write(path, to_csv(&frames))?;
    }
    Ok(())
}

fn ms(d: Duration) -> String {
    format!("{:7.2}", d.as_secs_f64() * 1e3)
}

fn nanos_ms(n: u64) -> String {
    ms(Duration::from_nanos(n))
}

/// Average, middle, 99th percentile and most.
fn spread(mut values: Vec<u64>) -> [u64; 4] {
    if values.is_empty() {
        return [0; 4];
    }
    values.sort_unstable();
    let at = |p: usize| values[(values.len() - 1) * p / 100];
    let sum: u64 = values.iter().sum();
    [sum / values.len() as u64, at(50), at(99), at(100)]
}

fn report(frames: &[Frame], warp: u64) -> String {
    let mut out = String::new();
    let n = frames.len().max(1) as u64;
    let passed: u64 = frames.iter().map(|f| f.passed).sum();
    let short = frames.iter().filter(|f| f.passed < warp).count();
    let _ = writeln!(
        out,
        "{} frames, warp {warp}: {:.1} ticks a frame on average, {short} frames ran out of time",
        frames.len(),
        passed as f64 / n as f64,
    );
    let _ = writeln!(out, "\nframe cost, ms          avg     p50     p99     max");
    let rows: [(&str, Getter); 3] = [
        ("pass time (budgeted)", |f| f.pass),
        ("bring ships (drawing)", |f| f.ships),
        ("total", Frame::total),
    ];
    for (name, get) in rows {
        let s = spread(frames.iter().map(|f| get(f).as_nanos() as u64).collect());
        let _ = writeln!(out, "  {name:<21}{}", s.map(nanos_ms).join(" "));
    }
    let _ = writeln!(
        out,
        "\nsim spans, ms a frame    avg     p50     p99     max  (nested: totals overlap)"
    );
    for span in Span::ALL {
        let s = spread(frames.iter().map(|f| f.profile.nanos(span)).collect());
        if s[3] > 0 {
            let _ = writeln!(out, "  {:<21}{}", span.name(), s.map(nanos_ms).join(" "));
        }
    }
    let _ = writeln!(
        out,
        "\ncounts a frame             avg     p50     p99     max"
    );
    for i in 0..Profile::default().counts().len() {
        let s = spread(frames.iter().map(|f| f.profile.counts()[i].1).collect());
        if s[3] > 0 {
            let name = Profile::default().counts()[i].0;
            let _ = writeln!(
                out,
                "  {name:<23}{:>7} {:>7} {:>7} {:>7}",
                s[0], s[1], s[2], s[3]
            );
        }
    }
    let mut slowest: Vec<&Frame> = frames.iter().collect();
    slowest.sort_by_key(|f| std::cmp::Reverse(f.total()));
    let _ = writeln!(out, "\nslowest frames");
    for f in slowest.iter().take(SLOWEST) {
        let busy: Vec<String> = f
            .profile
            .counts()
            .into_iter()
            .filter(|(_, v)| *v > 0)
            .map(|(k, v)| format!("{k} {v}"))
            .collect();
        let _ = writeln!(
            out,
            "  tick {:>8}: {} ms (pass {} ms, ships {} ms), {}",
            f.tick,
            ms(f.total()).trim(),
            ms(f.pass).trim(),
            ms(f.ships).trim(),
            busy.join(", ")
        );
    }
    out
}

fn to_csv(frames: &[Frame]) -> String {
    let mut out = String::from("tick,passed,pass_us,ships_us");
    for span in Span::ALL {
        let _ = write!(out, ",{}_us", span.name());
    }
    for (name, _) in Profile::default().counts() {
        let _ = write!(out, ",{name}");
    }
    out.push('\n');
    for f in frames {
        let _ = write!(
            out,
            "{},{},{},{}",
            f.tick,
            f.passed,
            f.pass.as_micros(),
            f.ships.as_micros()
        );
        for span in Span::ALL {
            let _ = write!(out, ",{}", f.profile.nanos(span) / 1000);
        }
        for (_, v) in f.profile.counts() {
            let _ = write!(out, ",{v}");
        }
        out.push('\n');
    }
    out
}
