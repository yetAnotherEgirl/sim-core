//! Tests of the terrain of the built-in worlds: where each biome is, determinism,
//! continuity and speed.

use super::noise::{UNIT, sin_mdeg};
use super::*;
use crate::data::GameData;

fn terrain(name: &str) -> Terrain {
    let data = GameData::built_in();
    let id = data.bodies().find(name).expect(name);
    data.terrain(id).expect("every body has one").clone()
}

/// Evenly spread directions, as unit vectors: a Fibonacci sphere.
fn directions(n: i64) -> impl Iterator<Item = [i64; 3]> {
    // The golden angle, in thousandths of a degree.
    const GOLDEN: i64 = 137_508;
    (0..n).map(move |i| {
        let y = UNIT - (2 * i + 1) * UNIT / n;
        let across = ((UNIT as i128 * UNIT as i128 - y as i128 * y as i128) as u128).isqrt() as i64;
        let turn = GOLDEN * i;
        let (s, c) = (sin_mdeg(turn), sin_mdeg(turn + 90_000));
        [(across * c) >> 30, y, (across * s) >> 30]
    })
}

const WORLDS: [&str; 9] = [
    "fornax", "solum", "pulvaris", "aestus", "bifron", "ferrios", "indignor", "fax", "gelum",
];

/// Not a check: what share of each world each biome covers, and its heights.
#[test]
#[ignore]
fn summary() {
    for name in WORLDS {
        let terrain = terrain(name);
        let mut counts = vec![0; terrain.biomes().len()];
        let (mut low, mut high, mut wet) = (i64::MAX, i64::MIN, 0);
        let mut ores = 0;
        let n = 20_000;
        for dir in directions(n) {
            let s = terrain.sample(dir);
            counts[usize::from(s.biome.0)] += 1;
            low = low.min(s.height.0);
            high = high.max(s.height.0);
            wet += i64::from(s.liquid.is_some());
            ores += i64::from(s.deposit.is_some());
        }
        println!(
            "{name}: {low}..{high} mm, bound {}, liquid {wet}, ores {ores}",
            terrain.relief().0
        );
        for (biome, count) in terrain.biomes().iter().zip(counts) {
            println!("    {}: {}", biome.name, count * 1000 / n);
        }
    }
}

fn biome_name(terrain: &Terrain, id: BiomeId) -> &str {
    &terrain.biomes()[usize::from(id.0)].name
}

fn at(terrain: &Terrain, dir: [i64; 3]) -> (String, Sample) {
    let s = terrain.sample(dir);
    (biome_name(terrain, s.biome).to_string(), s)
}

/// The exit test of the milestone, as far as numbers go: every planned biome is on its
/// world, and where the plan puts it.
/// The great storm is where the bridge draws it (atmospheres.ron: latitude -22, longitude
/// -150; the bridge's own test checks the angles), as wide as the storm, and nowhere else.
#[test]
fn the_great_storm_is_where_it_is_drawn() {
    let indignor = terrain("indignor");
    let spots = indignor.spots();
    assert_eq!(spots.len(), 1);
    let (name, middle, radius) = spots[0];
    assert_eq!(name, "great storm");
    assert_eq!(at(&indignor, middle).0, "great storm");
    // Well outside it, the bands decide, and the opposite side is no storm.
    let away = [-middle[0], -middle[1], -middle[2]];
    assert_ne!(at(&indignor, away).0, "great storm");
    // Its edge is at 11 degrees of its middle, 700 km on a radius of 3500 km.
    assert_eq!(radius, 700_000_000);
    let hits = directions(20_000)
        .filter(|d| at(&indignor, *d).0 == "great storm")
        .count();
    // A cap of 11 degrees is (1 - cos 11 degrees) / 2 = 0.92 % of the sphere's area.
    assert!((140..240).contains(&hits), "{hits}");
}

#[test]
fn every_biome_is_where_planned() {
    let data = GameData::built_in();
    for name in WORLDS {
        let terrain = terrain(name);
        let mut seen = vec![false; terrain.biomes().len()];
        for dir in directions(20_000) {
            seen[usize::from(terrain.sample(dir).biome.0)] = true;
            if let Some(below) = terrain.beneath(dir) {
                seen[usize::from(below.0)] = true;
            }
        }
        let spec = terrain.inner.spec.as_ref().expect("built in");
        for spot in &spec.spots {
            let (biome, _) = at(&terrain, [spot.at.0, spot.at.1, spot.at.2]);
            assert_eq!(biome, spot.biome);
            seen[terrain
                .biomes()
                .iter()
                .position(|b| b.name == biome)
                .unwrap()] = true;
        }
        for (biome, seen) in terrain.biomes().iter().zip(seen) {
            assert!(seen, "no {} on {name}", biome.name);
        }
    }

    // Solum: cold poles, and players start on dry, flat plains with iron and copper.
    let solum = terrain("solum");
    for pole in [[0, 1, 0], [0, -1, 0]] {
        assert_eq!(at(&solum, pole).0, "polar ice");
    }
    let r = 640_000_000;
    for (x, z) in [
        (0, 0),
        (500_000, 0),
        (0, -2_000_000),
        (-1_000_000, 1_000_000),
    ] {
        let (biome, s) = at(&solum, [r, x, z]);
        assert_eq!(
            (biome.as_str(), s.height, s.liquid),
            ("plains", Mm(0), None)
        );
    }
    let item = |name| data.item(name);
    assert_eq!(at(&solum, [r, 0, 15_000]).1.deposit, item("iron_ore"));
    assert_eq!(at(&solum, [r, -8_000, 13_000]).1.deposit, item("iron_ore"));
    assert_eq!(at(&solum, [r, 0, -70_000]).1.deposit, item("copper_ore"));
    assert_eq!(solum.sea(), Some((Liquid::Water, Mm(-60_000))));
    let ocean = directions(5000)
        .find(|&d| at(&solum, d).0 == "ocean")
        .unwrap();
    let (_, s) = at(&solum, ocean);
    assert!(s.height.0 < -60_000 && s.liquid == Some((Liquid::Water, Mm(-60_000))));

    // Bifron: the sun point faces fornax and holds lava; the dark pole faces away.
    let bifron = terrain("bifron");
    let (biome, s) = at(&bifron, [-1, 0, 0]);
    assert_eq!(biome, "sun point");
    assert!(matches!(s.liquid, Some((Liquid::Lava, _))));
    assert_eq!(at(&bifron, [1, 0, 0]).0, "dark pole");
    assert_eq!(at(&bifron, [0, 0, 1]).0, "twilight band");
    let bodies = data.bodies();
    let id = bodies.find("bifron").unwrap();
    let radius = bodies.get(id).unwrap().radius.0;
    for tick in [0, 123_456, 9_999_999] {
        use crate::maths_types::real::Pos;
        use crate::orbits::bodies::Place;
        let star = Place {
            body: crate::orbits::bodies::BodyId(0),
            at: Pos::default(),
        };
        let near = Place {
            body: id,
            at: Pos::new(-radius, 0, 0),
        };
        let far = Place {
            body: id,
            at: Pos::new(radius, 0, 0),
        };
        assert!(bodies.distance(near, star, tick) < bodies.distance(far, star, tick));
    }

    // Shadowed craters only near the poles, of pulvaris and aestus.
    for (name, shadowed, degrees) in [
        ("pulvaris", "shadowed craters", 65),
        ("aestus", "shadowed polar craters", 68),
    ] {
        let terrain = terrain(name);
        for dir in directions(20_000) {
            if at(&terrain, dir).0 == shadowed {
                assert!(dir[1].abs() > sin_mdeg(degrees * 1000), "{name}");
            }
        }
    }
    // Ice caps at the poles of ferrios; lava in the lakes of fax.
    assert_eq!(at(&terrain("ferrios"), [0, 1, 0]).0, "polar ice caps");
    let fax = terrain("fax");
    for dir in directions(20_000) {
        let (biome, s) = at(&fax, dir);
        assert_eq!(
            biome == "lava lakes",
            matches!(s.liquid, Some((Liquid::Lava, _)))
        );
    }
    // No ground on the star, the gas giant, or the wormhole.
    assert!(
        !terrain("fornax").has_ground()
            && !terrain("indignor").has_ground()
            && !terrain("ianua").has_ground()
    );
    assert!(terrain("gelum").has_ground());
    assert_eq!(terrain("indignor").height([1, 2, 3]), Mm(0));
    assert_eq!(terrain("ianua").height([1, 2, 3]), Mm(0));
}

/// Pins the terrain: a change to any generator or figure shows here.
#[test]
fn terrain_is_the_same_everywhere() {
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    let mut add = |n: i64| {
        for b in n.to_le_bytes() {
            hash = (hash ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3);
        }
    };
    for name in WORLDS {
        let terrain = terrain(name);
        for (_, map) in &terrain.inner.maps {
            map.0.iter().for_each(|&b| add(i64::from(b)));
        }
        for dir in directions(500) {
            let s = terrain.sample(dir);
            add(s.height.0);
            add(i64::from(s.biome.0));
            add(s.liquid.map_or(-1, |(l, level)| level.0 * 2 + l as i64));
            add(s.deposit.map_or(-1, |i| i64::from(i.0)));
        }
    }
    assert_eq!(
        hash, 6_533_810_994_516_870_647,
        "update if the change was meant"
    );
}

/// The maps made when the crate was built are the ones the data asks for.
#[test]
fn built_maps_are_current() {
    for name in WORLDS {
        let terrain = terrain(name);
        let spec = terrain.inner.spec.as_ref().unwrap();
        for map in &spec.maps {
            let built = BUILT_MAPS.iter().find(|b| b.0 == name && b.1 == map.name);
            let built = built.unwrap_or_else(|| panic!("{name} {}", map.name));
            assert_eq!(built.2, map.key());
            assert_eq!(built.3, map.make(), "{name} {}", map.name);
        }
    }
}

/// Along a line across the edges of cube faces (and everywhere else), the ground and
/// the maps never jump.
#[test]
fn no_seams() {
    for name in ["solum", "pulvaris", "bifron", "ferrios", "fax", "gelum"] {
        let terrain = terrain(name);
        // Through the corner (1, 1, 1) and the edges near it, 10 m at a time.
        let r = terrain.inner.radius;
        let steps = 4000;
        let mut last: Option<(i64, Vec<u8>)> = None;
        for i in 0..steps {
            let t = i * 2_000_000 / steps;
            let dir = [r, r - 1_000_000 + t / 3, r + 1_000_000 - t];
            let h = terrain.height(dir).0;
            let maps: Vec<u8> = terrain
                .map_names()
                .map(|m| terrain.map(m, dir).unwrap())
                .collect();
            if let Some((h0, maps0)) = &last {
                // Steeper than 45° over a few metres would be a seam.
                assert!((h - h0).abs() < 20_000, "{name} at {i}: {h0} to {h}");
                for (a, b) in maps0.iter().zip(&maps) {
                    assert!(a.abs_diff(*b) <= 2, "{name} at {i}");
                }
            }
            last = Some((h, maps));
        }
    }
}

/// The renderer samples thousands of points per mesh chunk.
#[test]
#[cfg_attr(debug_assertions, ignore = "timing needs a release build")]
fn sampling_is_fast() {
    for name in [
        "solum", "pulvaris", "aestus", "bifron", "ferrios", "fax", "gelum",
    ] {
        let terrain = terrain(name);
        let dirs: Vec<_> = directions(20_000).collect();
        let start = std::time::Instant::now();
        let mut sum = 0;
        for &dir in &dirs {
            sum += terrain.sample(dir).height.0;
        }
        let each = start.elapsed() / dirs.len() as u32;
        println!("{name}: {each:?} per sample ({sum})");
        // About 1-2 µs; loose, as other work may share the machine.
        assert!(
            each < std::time::Duration::from_micros(8),
            "{name}: {each:?}"
        );
    }
}

/// The renderer samples from worker threads.
#[test]
fn terrain_is_shared_between_threads() {
    fn shared<T: Send + Sync>() {}
    shared::<Terrain>();
    let solum = terrain("solum");
    let other = solum.clone();
    let there = std::thread::spawn(move || other.sample([1, 2, 3]));
    assert_eq!(there.join().unwrap(), solum.sample([1, 2, 3]));
}

/// A terrain seed gives other ground and biomes everywhere but where players start,
/// which stays flat plains with iron; seed 0 is the data as built in.
#[test]
fn reseeding_keeps_the_start() {
    use crate::world::hash::stable_hash;
    let built = GameData::built_in();
    let same = built.with_terrain_seed(0);
    assert_eq!(same, built);
    assert_eq!(stable_hash(&same), stable_hash(&built));

    for salt in [1, 482_913] {
        let data = built.with_terrain_seed(salt);
        assert_ne!(stable_hash(&data), stable_hash(&built));
        assert_eq!(data, built.with_terrain_seed(salt), "the same every time");
        let solum = data.bodies().find("solum").unwrap();
        let (old, new) = (terrain("solum"), data.terrain(solum).unwrap().clone());
        let (mut heights, mut biomes, mut ores, mut old_ores) = (0, 0, 0, 0);
        let n = 2000;
        for dir in directions(n) {
            let (a, b) = (old.sample(dir), new.sample(dir));
            heights += i64::from(a.height != b.height);
            biomes += i64::from(a.biome != b.biome);
            ores += i64::from(b.deposit.is_some());
            old_ores += i64::from(a.deposit.is_some());
        }
        assert!(heights > n * 9 / 10, "{salt}: {heights} heights differ");
        assert!(biomes > n / 10, "{salt}: {biomes} biomes differ");
        // Deposits are still everywhere.
        assert!(ores * 2 > old_ores, "{salt}: {ores} ores, from {old_ores}");

        let r = 640_000_000;
        for (x, z) in [
            (0, 0),
            (500_000, 0),
            (0, -2_000_000),
            (-1_000_000, 1_000_000),
        ] {
            let (biome, s) = at(&new, [r, x, z]);
            assert_eq!(
                (biome.as_str(), s.height, s.liquid),
                ("plains", Mm(0), None)
            );
        }
        let item = |name| data.item(name);
        assert_eq!(at(&new, [r, 0, 15_000]).1.deposit, item("iron_ore"));
        assert_eq!(at(&new, [r, 0, -70_000]).1.deposit, item("copper_ore"));
        for pole in [[0, 1, 0], [0, -1, 0]] {
            assert_eq!(at(&new, pole).0, "polar ice");
        }

        // Every other world changes too, and still has ground where it had.
        for name in WORLDS {
            let id = data.bodies().find(name).unwrap();
            let (old, new) = (terrain(name), data.terrain(id).unwrap());
            assert_eq!(old.has_ground(), new.has_ground());
            assert_eq!(old.biomes(), new.biomes());
            if name != "fornax" {
                assert!(
                    directions(50).any(|d| old.sample(d) != new.sample(d)),
                    "{name}"
                );
            }
        }
    }
}

/// Walking anywhere, 5 m at a time, the ground never jumps: features placed in 3D cells
/// (craters, volcanoes) fade out as their middles leave the sphere, rather than being cut
/// off where a point stops looking at their cell (which made walls kilometres high).
#[test]
fn no_cliffs() {
    for name in [
        "solum", "pulvaris", "aestus", "bifron", "ferrios", "fax", "gelum",
    ] {
        let terrain = terrain(name);
        let r = terrain.inner.radius;
        for start in directions(40) {
            let s = start.map(|c| ((i128::from(c) * i128::from(r)) >> 30) as i64);
            let along = unit([s[1], -s[0], 0]);
            let mut last: Option<i64> = None;
            for i in 0..2000i64 {
                let off = i * 5_000;
                let dir = [0, 1, 2]
                    .map(|k| s[k] + ((i128::from(along[k]) * i128::from(off)) >> 30) as i64);
                let h = terrain.height(dir).0;
                if let Some(h0) = last {
                    assert!((h - h0).abs() < 15_000, "{name} at {dir:?}: {h0} to {h}");
                }
                last = Some(h);
            }
        }
    }
}

/// Down a steep canyon wall a quarter of a metre at a time, the ground goes down
/// smoothly: no stairs from noise sampled too coarsely.
#[test]
fn no_stairs() {
    let terrain = terrain("ferrios");
    let s = [27_625_195i64, 779_759_237, -177_083_108];
    let along = unit([s[1], -s[0], 0]);
    let mut steps: Vec<i64> = vec![];
    for i in -200..40i64 {
        let off = i * 250;
        let dir = [0, 1, 2].map(|k| s[k] + ((i128::from(along[k]) * i128::from(off)) >> 30) as i64);
        steps.push(terrain.height(dir).0);
    }
    let rise = steps.last().unwrap() - steps[0];
    assert!(rise > 20_000, "not on a wall: {rise} mm");
    for w in steps.windows(2) {
        let d = w[1] - w[0];
        // About 0.2 m per step on this wall, never flat and never a riser.
        assert!((1..1000).contains(&d), "{steps:?}");
    }
}

#[test]
fn no_lava_on_the_cold_side() {
    let data = GameData::built_in();
    let bifron = data.bodies().find("bifron").unwrap();
    let terrain = data.terrain(bifron).unwrap();
    let mut seen = 0;
    for i in 0..40_000_i64 {
        // Over the half facing away from fornax (+x), well past the twilight.
        let p = [
            (super::noise::hash(i, 1, 0, 0) % 1000) as i64 * 1_000_000 + 300_000_000,
            (super::noise::hash(i, 2, 0, 0) % 2001) as i64 * 1_000_000 - 1_000_000_000,
            (super::noise::hash(i, 3, 0, 0) % 2001) as i64 * 1_000_000 - 1_000_000_000,
        ];
        let sample = terrain.sample(p);
        assert!(sample.liquid.is_none(), "lava at {p:?}");
        seen += 1;
    }
    assert_eq!(seen, 40_000);
}
