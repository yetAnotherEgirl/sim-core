//! What a ship is built from, and what follows from that: its mass, how that is spread
//! out, and how hard its drive can push.
//!
//! The figures of every part are game data, in `ships.ron`. The equations are those that
//! players design against: thrust = 2P ÷ vₑ for jet power P and exhaust speed vₑ, so
//! that more thrust costs more propellant, and waste heat that radiators must shed.

use crate::maths_types::real::{Real, Vec3};
use crate::maths_types::time::TICKS_PER_SECOND;
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;

/// The kinds of block.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum Part {
    Hull,
    Tank,
    FusionTorch,
    Radiator,
    CargoHold,
    DockingPort,
    Gyroscope,
    // Only append: designs in saves and logs store the position.
}

/// One block of a ship's grid. The drive pushes along +y. Blocks with y = 0 stand on the
/// ground, and the origin of the ship is the middle of the bottom of block (0, 0, 0).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Block {
    pub part: Part,
    pub at: [i8; 3],
}

/// A section that turns on bearings around the ship's y axis, for gravity from spin: a
/// drum with its floor `radius` blocks out from the axis, `width` blocks along it, with
/// the middle of its width at the middle of layer `at_y`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Ring {
    pub at_y: i8,
    pub radius: u8,
    pub width: u8,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Design {
    pub blocks: Vec<Block>,
    #[serde(default)]
    pub rings: Vec<Ring>,
}

/// The most rings in a ship.
pub const MAX_RINGS: usize = 8;

/// The most blocks in a ship.
pub const MAX_BLOCKS: usize = 1024;

impl Design {
    /// A cargo ship for short trips, such as from a planet to its moon: a torch at the
    /// bottom with radiators around it, tanks, the hold, and gyroscopes at the top. With
    /// the afterburner it can lift off a planet like Solum; it cruises at about 1/3 g.
    pub fn hauler() -> Self {
        use Part::*;
        let mut blocks = Vec::new();
        let mut add = |part, x, y, z| {
            blocks.push(Block {
                part,
                at: [x, y, z],
            })
        };
        add(FusionTorch, 0, 0, 0);
        for (x, z) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
            add(Radiator, x, 0, z);
            add(Tank, x, 1, z);
        }
        add(Tank, 0, 1, 0);
        add(Tank, 0, 2, 0);
        add(Tank, 1, 2, 0);
        add(Tank, -1, 2, 0);
        add(Hull, 0, 2, 1);
        add(Hull, 0, 2, -1);
        add(CargoHold, 0, 3, 0);
        for (x, z) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
            add(Hull, x, 3, z);
        }
        add(Gyroscope, 0, 4, 0);
        add(Gyroscope, 1, 4, 0);
        add(Hull, -1, 4, 0);
        add(DockingPort, 0, 5, 0);
        Self {
            blocks,
            rings: vec![],
        }
    }

    /// A hauler with two rings turning opposite ways around its middle, so that spinning
    /// them up and down doesn't turn the ship.
    pub fn liner() -> Self {
        let ring = |at_y| Ring {
            at_y,
            radius: 6,
            width: 2,
        };
        Self {
            rings: vec![ring(2), ring(4)],
            ..Self::hauler()
        }
    }

    pub fn count(&self, part: Part) -> usize {
        self.blocks.iter().filter(|b| b.part == part).count()
    }

    /// Whether it can be built. For now a ship has at most one hold.
    pub fn check(&self) -> Result<(), &'static str> {
        if self.blocks.len() > MAX_BLOCKS {
            return Err("too many blocks");
        }
        let places: BTreeSet<[i8; 3]> = self.blocks.iter().map(|b| b.at).collect();
        if places.len() != self.blocks.len() {
            return Err("two blocks in one place");
        }
        if self.blocks.iter().any(|b| b.at[1] < 0) {
            return Err("below the ground");
        }
        for (part, what) in [
            (Part::FusionTorch, "no drive"),
            (Part::Tank, "no tank"),
            (Part::Gyroscope, "no gyroscope"),
        ] {
            if self.count(part) == 0 {
                return Err(what);
            }
        }
        if self.count(Part::CargoHold) > 1 {
            return Err("more than one hold");
        }
        if self.rings.len() > MAX_RINGS {
            return Err("too many rings");
        }
        if self
            .rings
            .iter()
            .any(|r| r.radius < 2 || r.width == 0 || r.at_y < 0)
        {
            return Err("a ring too small, or below the ground");
        }
        Ok(())
    }
}

/// The figures of every part, from `ships.ron`. Masses are in kg.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ShipData {
    pub block_mm: i64,
    pub cargo_item_kg: i64,
    pub max_turn_millirad_per_s: i64,
    pub hull: Plain,
    pub tank: Tank,
    pub fusion_torch: Torch,
    pub radiator: Radiator,
    pub cargo_hold: Plain,
    pub docking_port: Plain,
    pub gyroscope: Gyroscope,
    /// Without it, designs with rings can't be built.
    #[serde(default)]
    pub ring: Option<RingData>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RingData {
    /// For each square metre of floor.
    pub kg_per_square_metre: i64,
    pub max_rpm: i64,
    /// How fast its motors change its rate, in rpm per minute.
    pub spin_up_rpm_per_minute: i64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Plain {
    pub mass_kg: i64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Tank {
    pub mass_kg: i64,
    pub holds_kg: i64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Torch {
    pub mass_kg: i64,
    pub jet_power_mw: i64,
    pub waste_permille: i64,
    pub pure_exhaust_kms: i64,
    pub least_exhaust_kms: i64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Radiator {
    pub mass_kg: i64,
    pub sheds_mw: i64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Gyroscope {
    pub mass_kg: i64,
    pub torque_knm: i64,
}

impl ShipData {
    pub(crate) fn check(&self) -> Result<(), String> {
        let figures = [
            self.block_mm,
            self.cargo_item_kg,
            self.max_turn_millirad_per_s,
            self.hull.mass_kg,
            self.tank.mass_kg,
            self.tank.holds_kg,
            self.fusion_torch.mass_kg,
            self.fusion_torch.jet_power_mw,
            self.fusion_torch.pure_exhaust_kms,
            self.fusion_torch.least_exhaust_kms,
            self.radiator.mass_kg,
            self.radiator.sheds_mw,
            self.cargo_hold.mass_kg,
            self.docking_port.mass_kg,
            self.gyroscope.mass_kg,
            self.gyroscope.torque_knm,
        ];
        if !figures.iter().all(|f| (1..=1_000_000_000).contains(f)) {
            return Err("every figure must be from 1 to 1000000000".into());
        }
        let torch = &self.fusion_torch;
        if !(0..1000).contains(&torch.waste_permille) {
            return Err("waste_permille must be less than 1000".into());
        }
        if torch.least_exhaust_kms > torch.pure_exhaust_kms {
            return Err("the afterburner can't be faster than pure exhaust".into());
        }
        if let Some(ring) = &self.ring {
            let figures = [
                ring.kg_per_square_metre,
                ring.max_rpm,
                ring.spin_up_rpm_per_minute,
            ];
            if !figures.iter().all(|f| (1..=1000).contains(f)) {
                return Err("every figure of rings must be from 1 to 1000".into());
            }
        }
        Ok(())
    }

    pub fn mass_kg(&self, part: Part) -> i64 {
        match part {
            Part::Hull => self.hull.mass_kg,
            Part::Tank => self.tank.mass_kg,
            Part::FusionTorch => self.fusion_torch.mass_kg,
            Part::Radiator => self.radiator.mass_kg,
            Part::CargoHold => self.cargo_hold.mass_kg,
            Part::DockingPort => self.docking_port.mass_kg,
            Part::Gyroscope => self.gyroscope.mass_kg,
        }
    }

    /// The fastest a ship turns, in radians per tick.
    pub fn max_turn(&self) -> Real {
        let per_second = Real::from_ratio(self.max_turn_millirad_per_s, 1000);
        per_second / Real::from_int(TICKS_PER_SECOND as i64)
    }
}

/// How the fusion torch runs.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum DriveMode {
    /// The fastest exhaust: efficient, but little thrust.
    Pure,
    /// Extra propellant in the exhaust, which leaves at this speed: more thrust for the
    /// same power. Kept between the torch's least and pure exhaust speed.
    Afterburner { exhaust_kms: u32 },
    // Only append: saves and logs store the position.
}

/// Sums over the mass of a ship, for where its centre is and how hard it is to turn. In
/// kg and metres.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
struct Moments {
    mass: Real,
    /// Σ m r.
    first: Vec3,
    /// Σ m x², Σ m y², Σ m z².
    second: Vec3,
}

impl Moments {
    fn point(mass: Real, at: Vec3) -> Self {
        let square = |c: Real| mass * c.squared();
        Self {
            mass,
            first: at * mass,
            second: Vec3::new(square(at.x), square(at.y), square(at.z)),
        }
    }

    fn plus(self, other: Self) -> Self {
        Self {
            mass: self.mass + other.mass,
            first: self.first + other.first,
            second: self.second + other.second,
        }
    }

    fn times(self, k: Real) -> Self {
        Self {
            mass: self.mass * k,
            first: self.first * k,
            second: self.second * k,
        }
    }
}

/// What follows from a design, worked out once when the ship is built.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Specs {
    /// Everything but propellant and cargo, in kg.
    pub dry_kg: Real,
    /// What the tanks hold, in mg.
    pub tank_mg: u64,
    dry: Moments,
    /// Of the propellant in full tanks.
    tanks: Moments,
    /// The middle of the hold, where cargo is, in metres.
    hold_at: Vec3,
    /// What blocks add about their own centres, about any axis: Σ m s² ÷ 6.
    own: Real,
    /// Jet power that the radiators can shed the heat of, in W.
    pub jet_power: Real,
    /// That all gyroscopes give together, in N m.
    pub torque: Real,
    /// The part of the jet power that radiators can shed the heat of: 1 if all of it.
    pub heat_limit: Real,
    pub has_hold: bool,
    /// Of each ring, about the ship's axis, in kg m².
    pub ring_inertia: Vec<Real>,
}

/// What the drive gives at full throttle, in units of ticks.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Drive {
    /// mm per tick.
    pub exhaust: Real,
    /// kg mm per tick².
    pub thrust: Real,
    /// Propellant used, mg per tick.
    pub flow: Real,
}

/// mm per tick from m/s.
fn per_tick(metres_per_second: Real) -> Real {
    metres_per_second * Real::from_int(1000) / Real::from_int(TICKS_PER_SECOND as i64)
}

impl Specs {
    pub fn new(design: &Design, data: &ShipData) -> Self {
        let side = Real::from_ratio(data.block_mm, 1000);
        let centre = |at: [i8; 3]| {
            let [x, y, z] = at.map(|c| Real::from_int(c.into()));
            Vec3::new(x * side, (y + Real::HALF) * side, z * side)
        };
        let mut dry = Moments::default();
        let mut tanks = Moments::default();
        let mut hold_at = Vec3::default();
        let tank_kg = Real::from_int(data.tank.holds_kg);
        for block in &design.blocks {
            let at = centre(block.at);
            let mass = Real::from_int(data.mass_kg(block.part));
            dry = dry.plus(Moments::point(mass, at));
            match block.part {
                Part::Tank => tanks = tanks.plus(Moments::point(tank_kg, at)),
                Part::CargoHold => hold_at = at,
                _ => {}
            }
        }
        let mut ring_inertia = Vec::new();
        for ring in &design.rings {
            let per_area = data.ring.map_or(0, |r| r.kg_per_square_metre);
            let radius = Real::from_int(ring.radius.into()) * side;
            let width = Real::from_int(ring.width.into()) * side;
            let mass = Real::TAU * radius * width * Real::from_int(per_area);
            let y = (Real::from_int(ring.at_y.into()) + Real::HALF) * side;
            // A thin drum: all its mass at its radius, half of it along x and half along z.
            let across = mass * radius.squared() * Real::HALF;
            dry = dry.plus(Moments {
                mass,
                first: Vec3::new(Real::ZERO, mass * y, Real::ZERO),
                second: Vec3::new(across, mass * y.squared(), across),
            });
            ring_inertia.push(mass * radius.squared());
        }
        let count = |part| Real::from_int(design.count(part) as i64);
        let torch = &data.fusion_torch;
        let power = count(Part::FusionTorch) * Real::from_int(torch.jet_power_mw * 1_000_000);
        let waste = power * Real::from_ratio(torch.waste_permille, 1000);
        let sheds = count(Part::Radiator) * Real::from_int(data.radiator.sheds_mw * 1_000_000);
        let heat_limit = match waste.is_zero() {
            true => Real::ONE,
            false => (sheds / waste).min(Real::ONE),
        };
        let tank_mg = count(Part::Tank) * tank_kg * Real::from_int(1_000_000);
        Self {
            dry_kg: dry.mass,
            tank_mg: tank_mg.to_int() as u64,
            own: dry.mass * side.squared() / Real::from_int(6),
            dry,
            tanks,
            hold_at,
            jet_power: power * heat_limit,
            torque: count(Part::Gyroscope) * Real::from_int(data.gyroscope.torque_knm * 1000),
            heat_limit,
            has_hold: design.count(Part::CargoHold) > 0,
            ring_inertia,
        }
    }

    /// About the axis of the drive through the centre of mass, in kg m². What a ring
    /// spinning up turns the ship against.
    pub fn axial_inertia(&self, propellant: u64, cargo: u64, data: &ShipData) -> Real {
        self.inertias(propellant, cargo, data).1
    }

    fn cargo_kg(cargo: u64, data: &ShipData) -> Real {
        Real::from_int(cargo as i64) * Real::from_int(data.cargo_item_kg)
    }

    /// With some propellant, in mg, and items of cargo. In kg.
    pub fn mass(&self, propellant: u64, cargo: u64, data: &ShipData) -> Real {
        let propellant = Real::from_int(propellant as i64) / Real::from_int(1_000_000);
        self.dry_kg + propellant + Self::cargo_kg(cargo, data)
    }

    fn moments(&self, propellant: u64, cargo: u64, data: &ShipData) -> Moments {
        let full = match self.tank_mg {
            0 => Real::ZERO,
            all => Real::from_ratio(propellant as i64, all as i64),
        };
        let cargo = Moments::point(Self::cargo_kg(cargo, data), self.hold_at);
        self.dry.plus(self.tanks.times(full)).plus(cargo)
    }

    /// The centre of mass, in metres from the origin of the ship.
    pub fn centre(&self, propellant: u64, cargo: u64, data: &ShipData) -> Vec3 {
        let all = self.moments(propellant, cargo, data);
        all.first * (Real::ONE / all.mass)
    }

    /// About the centre of mass, the larger of the two across the axis of the drive, in
    /// kg m². What limits how fast the ship can turn.
    pub fn turning_inertia(&self, propellant: u64, cargo: u64, data: &ShipData) -> Real {
        self.inertias(propellant, cargo, data).0
    }

    /// [`turning_inertia`](Self::turning_inertia) and
    /// [`axial_inertia`](Self::axial_inertia) together, for the price of one: each tick of
    /// flight needs both.
    pub fn inertias(&self, propellant: u64, cargo: u64, data: &ShipData) -> (Real, Real) {
        let all = self.moments(propellant, cargo, data);
        let c = all.first * (Real::ONE / all.mass);
        let Vec3 { x, y, z } = all.second;
        let across_x = y + z + self.own - all.mass * (c.y.squared() + c.z.squared());
        let across_z = x + y + self.own - all.mass * (c.x.squared() + c.y.squared());
        let axial = x + z + self.own - all.mass * (c.x.squared() + c.z.squared());
        (across_x.max(across_z), axial)
    }

    /// The exhaust speed of a mode, in m/s.
    pub fn exhaust(mode: DriveMode, data: &ShipData) -> Real {
        let torch = &data.fusion_torch;
        let kms = match mode {
            DriveMode::Pure => torch.pure_exhaust_kms,
            DriveMode::Afterburner { exhaust_kms } => {
                i64::from(exhaust_kms).clamp(torch.least_exhaust_kms, torch.pure_exhaust_kms)
            }
        };
        Real::from_int(kms * 1000)
    }

    pub fn drive(&self, mode: DriveMode, data: &ShipData) -> Drive {
        let exhaust = Self::exhaust(mode, data);
        let thrust = Real::TWO * self.jet_power / exhaust;
        let ticks = Real::from_int(TICKS_PER_SECOND as i64);
        Drive {
            exhaust: per_tick(exhaust),
            thrust: per_tick(thrust) / ticks,
            flow: thrust / exhaust * Real::from_int(1_000_000) / ticks,
        }
    }

    /// The change of speed that the propellant aboard is good for, in mm per tick: the
    /// rocket equation, Δv = vₑ ln(m_full ÷ m_empty).
    pub fn delta_v(&self, mode: DriveMode, propellant: u64, cargo: u64, data: &ShipData) -> Real {
        let full = self.mass(propellant, cargo, data);
        let empty = self.mass(0, cargo, data);
        self.drive(mode, data).exhaust * (full / empty).ln()
    }

    /// The propellant, in mg, used for a change of speed in mm per tick, starting with
    /// some aboard: m (1 - e^(-Δv ÷ vₑ)).
    pub fn propellant_for(
        &self,
        mode: DriveMode,
        delta_v: Real,
        propellant: u64,
        cargo: u64,
        data: &ShipData,
    ) -> Real {
        let mass = self.mass(propellant, cargo, data) * Real::from_int(1_000_000);
        let exhaust = self.drive(mode, data).exhaust;
        mass * (Real::ONE - (-delta_v / exhaust).exp())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::data::GameData;

    fn data() -> ShipData {
        GameData::built_in().ships().unwrap().clone()
    }

    /// g in mm per tick².
    fn g() -> Real {
        Real::from_ratio(9_810, 3600)
    }

    #[test]
    fn mass_and_balance_add_up() {
        let data = data();
        let design = Design::hauler();
        design.check().unwrap();
        let specs = Specs::new(&design, &data);
        let blocks: i64 = design.blocks.iter().map(|b| data.mass_kg(b.part)).sum();
        assert_eq!(specs.dry_kg, Real::from_int(blocks));
        assert_eq!(specs.tank_mg, 8 * 6000 * 1_000_000);
        // Symmetric enough across, and in the lower half: the torch is heavy.
        for propellant in [0, specs.tank_mg] {
            let centre = specs.centre(propellant, 0, &data);
            assert!(
                centre.x.abs() < Real::ONE && centre.z.abs() < Real::ONE,
                "{centre:?}"
            );
            assert!(
                centre.y > Real::TWO && centre.y < Real::from_int(6),
                "{centre:?}"
            );
        }
        let inertia = specs.turning_inertia(specs.tank_mg, 0, &data);
        assert!(inertia > Real::from_int(100_000) && inertia < Real::from_int(10_000_000));
        // A single block, about its own centre: m s² / 6.
        let one = Design {
            blocks: vec![Block {
                part: Part::Hull,
                at: [0, 0, 0],
            }],
            rings: vec![],
        };
        let own = Specs::new(&one, &data).turning_inertia(0, 0, &data);
        let expected = Real::from_int(800 * 4) / Real::from_int(6);
        assert!((own - expected).abs() < Real::scaled(1, -40), "{own:?}");
    }

    #[test]
    fn the_hauler_lifts_off_with_the_afterburner_and_cruises_at_a_third_of_g() {
        let data = data();
        let specs = Specs::new(&Design::hauler(), &data);
        let loaded = specs.mass(specs.tank_mg, 1000, &data);
        let accel = |mode| specs.drive(mode, &data).thrust / loaded / g();
        let afterburner = accel(DriveMode::Afterburner { exhaust_kms: 30 });
        assert!(afterburner > Real::from_ratio(13, 10), "{afterburner:?}");
        assert!(accel(DriveMode::Pure) < Real::from_ratio(1, 10));
        // Slower exhaust than the least is the least.
        assert_eq!(
            accel(DriveMode::Afterburner { exhaust_kms: 1 }),
            afterburner
        );
        // thrust = 2P ÷ vₑ and flow = thrust ÷ vₑ, both per second here.
        let drive = specs.drive(DriveMode::Afterburner { exhaust_kms: 100 }, &data);
        let newtons = drive.thrust * Real::from_int(3600) / Real::from_int(1000);
        assert_eq!(newtons.to_int(), 400_000);
        assert_eq!((drive.flow * Real::from_int(60)).to_int(), 4_000_000);
        assert_eq!(specs.heat_limit, Real::ONE);
    }

    #[test]
    fn the_rocket_equation() {
        let data = data();
        let specs = Specs::new(&Design::hauler(), &data);
        let mode = DriveMode::Afterburner { exhaust_kms: 30 };
        let full = specs.tank_mg;
        let delta_v = specs.delta_v(mode, full, 0, &data);
        // Using all of it for that change of speed takes all of it.
        let used = specs.propellant_for(mode, delta_v, full, 0, &data);
        assert!(
            (used - Real::from_int(full as i64)).abs() < Real::from_int(1000),
            "{used:?}"
        );
        // About 37 km/s, at 30 km/s exhaust: e^1.23 is 67.8 t ÷ 19.8 t.
        let km_per_second = delta_v * Real::from_int(60) / Real::from_int(1_000_000);
        assert_eq!(km_per_second.to_int(), 37);
    }

    #[test]
    fn too_few_radiators_limit_the_power() {
        let data = data();
        let mut design = Design::hauler();
        design
            .blocks
            .retain(|b| b.part != Part::Radiator || b.at != [1, 0, 0]);
        design
            .blocks
            .retain(|b| b.part != Part::Radiator || b.at != [-1, 0, 0]);
        let specs = Specs::new(&design, &data);
        // 600 MW of radiators for 1000 MW of waste heat.
        assert!((specs.heat_limit - Real::from_ratio(3, 5)).abs() < Real::scaled(1, -50));
        assert_eq!(specs.jet_power.to_int() / 1000, 12_000_000);
    }

    #[test]
    fn bad_designs_are_refused() {
        let mut design = Design::hauler();
        let mut copy = design.blocks[0];
        design.blocks.push(copy);
        assert!(design.check().is_err());
        design.blocks.pop();
        copy.at = [0, -1, 0];
        design.blocks.push(copy);
        assert!(design.check().is_err());
        let mut design = Design::hauler();
        design.blocks.retain(|b| b.part != Part::Gyroscope);
        assert_eq!(design.check(), Err("no gyroscope"));
        let mut design = Design::hauler();
        design.blocks.push(Block {
            part: Part::CargoHold,
            at: [5, 5, 5],
        });
        assert_eq!(design.check(), Err("more than one hold"));
    }
}
