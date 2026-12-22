//! Where each biome of each world is, from its height, what the relief left there, its
//! static maps and a patchy "regions" noise. One set of rules per world, chosen in its
//! data file; the thresholds are here, the maps and relief in the data.

use super::noise::{ONE, sin_mdeg};
use super::relief::Features;
use super::{BiomeId, Inner, Liquid};
use crate::maths_types::fx::Mm;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Rules {
    Star,
    Solum,
    Pulvaris,
    Aestus,
    Bifron,
    Ferrios,
    Indignor,
    Fax,
    Gelum,
    Ianua,
}

/// Names and colours of the biomes of a world, in order of [`BiomeId`].
pub(super) fn biomes(rules: Rules) -> &'static [(&'static str, [u8; 3])] {
    match rules {
        Rules::Star => &[("photosphere", [255, 200, 90])],
        Rules::Solum => &[
            ("ocean", [58, 86, 112]),
            ("plains", [176, 98, 62]),
            ("forest", [34, 85, 40]),
            ("swampland", [98, 104, 52]),
            ("polar ice", [235, 240, 245]),
        ],
        Rules::Pulvaris => &[
            ("dust flats", [160, 158, 152]),
            ("craters", [112, 110, 106]),
            ("shadowed craters", [40, 44, 62]),
        ],
        Rules::Aestus => &[
            ("scorched plains", [124, 102, 86]),
            ("lava fields", [70, 45, 40]),
            ("shadowed polar craters", [52, 56, 76]),
        ],
        Rules::Bifron => &[
            ("sun point", [255, 120, 30]),
            ("glass desert", [212, 190, 140]),
            ("twilight band", [44, 56, 48]),
            ("ice fields", [200, 215, 230]),
            ("dark pole", [70, 80, 112]),
        ],
        Rules::Ferrios => &[
            ("iron flats", [150, 75, 45]),
            ("deep canyons", [95, 50, 35]),
            ("fault plains", [132, 112, 82]),
            ("polar ice caps", [232, 226, 220]),
        ],
        Rules::Indignor => &[
            ("light zone", [230, 215, 180]),
            ("dark belt", [160, 110, 75]),
            ("polar haze", [120, 140, 160]),
            ("great storm", [200, 90, 60]),
        ],
        Rules::Fax => &[
            ("volcanic plains", [92, 80, 60]),
            ("sulphur fields", [220, 200, 60]),
            ("lava lakes", [255, 90, 20]),
            ("vent fields", [120, 140, 90]),
        ],
        Rules::Gelum => &[
            ("cracked ice plains", [212, 200, 186]),
            ("ridged ice", [170, 140, 115]),
            ("under-ice ceiling", [60, 80, 110]),
            ("vent fields", [150, 80, 60]),
            ("frozen base", [90, 160, 120]),
        ],
        Rules::Ianua => &[("aperture", [18, 12, 28])],
    }
}

/// Whether anything can stand on it.
pub(super) fn has_ground(rules: Rules) -> bool {
    !matches!(rules, Rules::Star | Rules::Indignor | Rules::Ianua)
}

/// A value of a map, from 0 to 255, or `default` without the map.
fn map(terrain: &Inner, index: Option<usize>, dir: [i64; 3], default: i64) -> i64 {
    index.map_or(default, |i| terrain.maps[i].1.at(dir) / 256)
}

/// |sin| of latitude above which a point counts as polar, for an angle in degrees.
fn polar(degrees: i64) -> i64 {
    sin_mdeg(degrees * 1000)
}

/// The biome and the liquid (with the level of its surface) at a point of height `h`.
pub(super) fn place(
    terrain: &Inner,
    dir: [i64; 3],
    p: [i64; 3],
    h: i64,
    found: &Features,
) -> (BiomeId, Option<(Liquid, Mm)>) {
    let [first, second] = terrain.map_slots;
    let region = || terrain.region.as_ref().map_or(0, |noise| noise.at(p));
    let lat = dir[1].abs();
    let Some(rules) = terrain.rules else {
        return (BiomeId(0), None);
    };
    let (biome, liquid) = match rules {
        Rules::Star | Rules::Ianua => (0, None),
        Rules::Solum => {
            let level = terrain.sea.map_or(i64::MIN, |(_, level)| level.0);
            if h < level {
                (0, Some((Liquid::Water, Mm(level))))
            } else {
                // Colder higher up: 25 steps of the map per km.
                let cold = (h - level).max(0) * 25 / 1_000_000;
                let warmth = map(terrain, first, dir, 128) - cold;
                let wet = map(terrain, second, dir, 128);
                let biome = if warmth < 45 {
                    4
                } else if h - level < 60_000 && wet > 145 {
                    3
                } else if wet > 135 && warmth > 70 {
                    2
                } else {
                    1
                };
                (biome, None)
            }
        }
        Rules::Pulvaris => match found.crater {
            Some(layer) if layer < 2 && lat > polar(65) => (2, None),
            Some(layer) if layer < 2 => (1, None),
            _ => (0, None),
        },
        Rules::Aestus => match found.crater {
            Some(layer) if layer < 3 && lat > polar(68) => (2, None),
            _ if region() > ONE / 5 => (1, None),
            _ => (0, None),
        },
        Rules::Bifron => {
            // Humid air (from the hot side) keeps the edge of the day a little cooler.
            let warmth = map(terrain, first, dir, 128) - (map(terrain, second, dir, 128) - 128) / 4;
            // The lava's surface is level at the sun point and sinks away from it (by
            // warmth, and out of the basin), so that it ends at a shore wherever the
            // ground rises through it, never at a wall where the biome changes.
            let sink_warmth = (238 - warmth).max(0) * 300_000;
            // Out of the basin it sinks below any crater, which would else hold lava on
            // the cold side.
            let sink_basin = (ONE / 2 - found.basin).max(0) * 80_000_000 / ONE;
            let lava = terrain
                .lava
                .map(|level| Mm(level.0 - sink_warmth.min(sink_basin)))
                .filter(|level| h < level.0)
                .map(|level| (Liquid::Lava, level));
            if warmth > 238 || found.basin > ONE / 2 || lava.is_some() {
                (0, lava)
            } else if warmth > 165 {
                (1, None)
            } else if warmth > 95 {
                (2, None)
            } else if warmth > 50 {
                (3, None)
            } else {
                (4, None)
            }
        }
        Rules::Ferrios => {
            if map(terrain, first, dir, 128) < 40 {
                (3, None)
            } else if found.canyon > ONE / 3 {
                (1, None)
            } else if region() > ONE / 6 {
                (2, None)
            } else {
                (0, None)
            }
        }
        Rules::Indignor => {
            let bands = map(terrain, first, dir, 128);
            let biome = match bands {
                ..40 => 2,
                40..120 => 1,
                _ => 0,
            };
            (biome, None)
        }
        Rules::Fax => {
            let heat = map(terrain, first, dir, 128);
            match found.caldera {
                Some(Some(level)) if h < level.0 => (2, Some((Liquid::Lava, level))),
                _ if heat > 160 && region() < -ONE / 8 => (3, None),
                _ if region() > ONE / 5 => (1, None),
                _ => (0, None),
            }
        }
        Rules::Gelum => {
            let ice = map(terrain, first, dir, 128);
            match found.mountain > ONE / 4 || ice > 185 {
                true => (1, None),
                false => (0, None),
            }
        }
    };
    (BiomeId(biome), liquid)
}

/// What is under the surface, where a world has more than its surface: the ocean under
/// gelum's ice.
pub(super) fn beneath(terrain: &Inner, dir: [i64; 3]) -> Option<BiomeId> {
    match terrain.rules? {
        Rules::Gelum => {
            let vents = map(terrain, terrain.map_slots[1], dir, 0);
            Some(BiomeId(if vents > 190 { 3 } else { 2 }))
        }
        _ => None,
    }
}

/// The maps each set of rules reads, in the order of `map_slots`.
pub(super) fn map_names(rules: Rules) -> [Option<&'static str>; 2] {
    match rules {
        Rules::Solum | Rules::Bifron => [Some("temperature"), Some("humidity")],
        Rules::Ferrios => [Some("temperature"), None],
        Rules::Indignor => [Some("storm_bands"), None],
        Rules::Fax => [Some("heat_flow"), Some("radiation")],
        Rules::Gelum => [Some("ice_thickness"), Some("vents")],
        Rules::Star | Rules::Pulvaris | Rules::Aestus | Rules::Ianua => [None, None],
    }
}
