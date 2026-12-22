//! The star, planets and moons: where they are and which way they face at any tick.
//!
//! All move on circles on rails, and never pull on each other. Two frames are used.
//! The *fixed* frame of a body is centred on it and turns with it, so things on its
//! surface stay put. The *still* frame of the system is centred on the star.

use crate::maths_types::fx::Mm;
use crate::maths_types::real::{Angle, Pos, Real, Vec3};
use crate::maths_types::time::{Tick, seconds_to_ticks};
use crate::orbits::orbit::{Orbit, State, mu_per_tick};
use crate::orbits::solve::next_change;
use crate::terrain::{Terrain, TerrainSpec};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct BodyId(pub u16);

impl BodyId {
    fn index(self) -> usize {
        self.0.into()
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct Body {
    pub name: String,
    pub radius: Mm,
    /// In mm³ per tick².
    pub mu: Real,
    /// What it goes around, unless it is the star.
    pub orbit: Option<(BodyId, Orbit)>,
    pub spin: Spin,
    /// Its sphere of influence: within this distance only its own pull counts. The
    /// star's has no edge.
    pub soi: Option<Mm>,
    /// Its surface.
    pub terrain: Terrain,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub enum Spin {
    None,
    /// Ticks per turn.
    Period(Tick),
    /// Always the same side towards what it goes around.
    Locked,
}

/// A point that turns with a body.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Place {
    pub body: BodyId,
    pub at: Pos,
}

/// The cheapest way from one circular orbit to another: half an ellipse that touches
/// both. Pulls of the bodies at its ends are left out.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Transfer {
    pub depart: Tick,
    pub arrive: Tick,
    /// Changes of speed needed at the start and at the end, in mm per tick.
    pub delta_v: [Real; 2],
}

/// The star first, and every other body after the one it goes around.
#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize)]
pub struct Bodies(Vec<Body>);

impl Bodies {
    pub fn get(&self, id: BodyId) -> Option<&Body> {
        self.0.get(id.index())
    }

    pub fn find(&self, name: &str) -> Option<BodyId> {
        self.iter().find(|(_, b)| b.name == name).map(|(id, _)| id)
    }

    pub fn iter(&self) -> impl Iterator<Item = (BodyId, &Body)> {
        (0..).map(BodyId).zip(&self.0)
    }

    /// Position and speed in the still frame.
    pub fn state(&self, id: BodyId, tick: Tick) -> State {
        let mut sum = State {
            pos: Vec3::default(),
            vel: Vec3::default(),
        };
        let mut next = Some(id);
        while let Some(id) = next {
            next = None;
            if let Some((around, orbit)) = &self.0[id.index()].orbit {
                let own = orbit.at(tick);
                sum.pos = sum.pos + own.pos;
                sum.vel = sum.vel + own.vel;
                next = Some(*around);
            }
        }
        sum
    }

    /// How far a body has turned, anticlockwise seen from the north.
    pub fn facing(&self, id: BodyId, tick: Tick) -> Angle {
        let body = &self.0[id.index()];
        match (body.spin, &body.orbit) {
            (Spin::Period(period), _) => {
                let part = u128::from(tick % period) << 64;
                Angle((part / u128::from(period)) as u64)
            }
            (Spin::Locked, Some((_, orbit))) => orbit.mean_anomaly(tick),
            _ => Angle::ZERO,
        }
    }

    /// How fast a body turns, in radians per tick, anticlockwise seen from the north.
    pub fn spin_rate(&self, id: BodyId) -> Real {
        let body = &self.0[id.index()];
        match (body.spin, &body.orbit) {
            (Spin::Period(period), _) => Real::TAU / Real::from_int(period as i64),
            (Spin::Locked, Some((_, orbit))) => orbit.angular_rate(),
            _ => Real::ZERO,
        }
    }

    /// The bodies that go around one.
    pub(crate) fn set_terrain(&mut self, id: BodyId, terrain: Terrain) {
        self.0[id.index()].terrain = terrain;
    }

    pub fn moons_of(&self, id: BodyId) -> impl Iterator<Item = (BodyId, &Body)> {
        self.iter()
            .filter(move |(_, body)| body.orbit.is_some_and(|(around, _)| around == id))
    }

    /// Position and speed of a place relative to the centre of a body, along the axes
    /// of the still frame. The place turns with its own body.
    pub fn place_state(&self, place: Place, tick: Tick, frame: BodyId) -> State {
        let offset = Vec3::from(place.at).turned(self.facing(place.body, tick));
        let rate = self.spin_rate(place.body);
        let turning = Vec3::new(offset.z * rate, Real::ZERO, -offset.x * rate);
        let [own, other] = [place.body, frame].map(|id| self.state(id, tick));
        State {
            pos: own.pos - other.pos + offset,
            vel: own.vel - other.vel + turning,
        }
    }

    /// Where a place is in the still frame.
    pub fn locate(&self, place: Place, tick: Tick) -> Vec3 {
        let offset = Vec3::from(place.at).turned(self.facing(place.body, tick));
        self.state(place.body, tick).pos + offset
    }

    /// Where a point of the still frame is in the fixed frame of a body.
    pub fn seen_from(&self, id: BodyId, point: Vec3, tick: Tick) -> Vec3 {
        (point - self.state(id, tick).pos).turned(-self.facing(id, tick))
    }

    /// Whether no body is between two places. One that contains either of them, by
    /// more than a metre, doesn't count, so the centre of a body stands for all of it.
    pub fn in_sight(&self, from: Place, to: Place, tick: Tick) -> bool {
        let [a, b] = [from, to].map(|place| self.locate(place, tick));
        let way = b - a;
        let squared = way.dot(way);
        if squared.is_zero() {
            return true;
        }
        self.iter().all(|(id, body)| {
            let centre = self.state(id, tick).pos;
            let radius = Real::from(body.radius) - Real::from_int(1000);
            let is_outside = |point: Vec3| (point - centre).length() >= radius;
            if !is_outside(a) || !is_outside(b) {
                return true;
            }
            let part = (centre - a).dot(way) / squared;
            let nearest = a + way * part.max(Real::ZERO).min(Real::ONE);
            is_outside(nearest)
        })
    }

    pub fn distance(&self, from: Place, to: Place, tick: Tick) -> Real {
        (self.locate(from, tick) - self.locate(to, tick)).length()
    }

    /// The shortest time in which anything about the position of a place repeats.
    pub fn shortest_period(&self, id: BodyId) -> Tick {
        let mut shortest = Tick::MAX;
        let mut next = Some(id);
        while let Some(id) = next {
            let body = &self.0[id.index()];
            if let Spin::Period(period) = body.spin {
                shortest = shortest.min(period);
            }
            next = body.orbit.map(|(around, orbit)| {
                shortest = shortest.min(orbit.period());
                around
            });
        }
        shortest
    }

    /// A circle at a tenth of the radius above the surface, around the equator.
    pub fn low_orbit(&self, id: BodyId) -> Orbit {
        let body = &self.0[id.index()];
        let radius = Real::from(body.radius) * Real::from_ratio(11, 10);
        Orbit::circular(body.mu, radius, Angle::ZERO)
    }

    /// The first launch window later than a tick, from one body to another around the
    /// same one, or between low orbit of a body and one of its moons. `None` for any
    /// other pair.
    pub fn next_transfer(&self, from: BodyId, to: BodyId, after: Tick) -> Option<Transfer> {
        let (a, b) = (self.get(from)?, self.get(to)?);
        match (a.orbit, b.orbit) {
            _ if from == to => None,
            (Some((x, a)), Some((y, b))) if x == y => next_transfer(&a, &b, after),
            (_, Some((around, b))) if around == from => {
                next_transfer(&self.low_orbit(from), &b, after)
            }
            (Some((around, a)), _) if around == to => {
                // It doesn't matter where in low orbit it arrives.
                Some(transfer_at(&a, &self.low_orbit(to), after))
            }
            _ => None,
        }
    }
}

fn transfer_at(from: &Orbit, to: &Orbit, depart: Tick) -> Transfer {
    let mu = from.mu();
    let (start, end) = (from.radius(), to.radius());
    let radius = (start + end) * Real::HALF;
    let ticks = Orbit::circular(mu, radius, Angle::ZERO).period() / 2;
    let change = |r: Real| {
        let on_ellipse = (mu * (Real::TWO / r - Real::ONE / radius)).sqrt();
        (on_ellipse - (mu / r).sqrt()).abs()
    };
    Transfer {
        depart,
        arrive: depart.saturating_add(ticks),
        delta_v: [change(start), change(end)],
    }
}

/// Between circles in the same plane.
fn next_transfer(from: &Orbit, to: &Orbit, after: Tick) -> Option<Transfer> {
    let ticks = transfer_at(from, to, 0).arrive;
    // How far the target will be ahead of where the ship arrives, from -1/2 turn.
    let lead = |depart: Tick| {
        let target = to.mean_anomaly(depart.saturating_add(ticks));
        (target - from.mean_anomaly(depart) - Angle::HALF).0 as i64
    };
    let [a, b] = [from, to].map(|orbit| orbit.period());
    if a == b {
        return None;
    }
    // Lead changes by a full turn in this time.
    let cycle = (u128::from(a) * u128::from(b) / u128::from(a.abs_diff(b))) as Tick;
    let until = after.saturating_add(cycle.saturating_mul(2));
    let mut tick = after;
    loop {
        tick = next_change(tick, until, cycle / 16 + 1, |t| lead(t) >= 0)?;
        // The sign also changes on the far side, at half a turn.
        if lead(tick).unsigned_abs() < 1 << 62 {
            return Some(transfer_at(from, to, tick));
        }
    }
}

/// A body as written in its file, plus its name.
#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct RawBody {
    #[serde(default)]
    pub name: String,
    /// In a single document, the position takes its place.
    #[serde(default)]
    pub id: u16,
    radius_km: i64,
    pull: RawPull,
    #[serde(default)]
    orbit: Option<RawOrbit>,
    #[serde(default)]
    day: RawDay,
    /// Worked out from the masses if not given.
    #[serde(default)]
    soi_km: Option<i64>,
    /// A smooth sphere if not given.
    #[serde(default)]
    pub terrain: Option<TerrainSpec>,
}

#[derive(Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct RawOrbit {
    around: String,
    radius_km: i64,
    /// Where it is at tick 0.
    #[serde(default)]
    start_degrees: i64,
}

#[derive(Clone, Copy, Deserialize)]
enum RawPull {
    /// The gravitational parameter, in m³/s².
    Mu(i64),
    /// In mm/s².
    SurfaceGravity(i64),
}

#[derive(Clone, Copy, Default, Deserialize)]
enum RawDay {
    #[default]
    None,
    Seconds(u64),
    Locked,
}

/// In percent.
#[derive(Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct RawScale {
    interplanetary_distances: i64,
    moon_orbits: i64,
    planet_sizes: i64,
}

impl Default for RawScale {
    fn default() -> Self {
        Self {
            interplanetary_distances: 100,
            moon_orbits: 100,
            planet_sizes: 100,
        }
    }
}

impl RawScale {
    pub fn check(&self) -> Result<(), String> {
        let all = [
            self.interplanetary_distances,
            self.moon_orbits,
            self.planet_sizes,
        ];
        match all.iter().all(|percent| (1..=100_000).contains(percent)) {
            true => Ok(()),
            false => Err("must be between 1 and 100000 percent".into()),
        }
    }
}

/// An error comes with the position of the body it is about.
/// The terrain of each body as written, if given.
type Specs = Vec<Option<TerrainSpec>>;

/// The terrains are left smooth, for the caller to make from the specs.
pub(crate) fn resolve(
    raw: Vec<RawBody>,
    scale: &RawScale,
) -> Result<(Bodies, Specs), (usize, String)> {
    let mut bodies = Bodies::default();
    let mut specs = Vec::new();
    for (i, mut raw) in raw.into_iter().enumerate() {
        specs.push(raw.terrain.take());
        let body = resolve_one(raw, scale, &bodies).map_err(|e| (i, e))?;
        bodies.0.push(body);
    }
    Ok((bodies, specs))
}

fn resolve_one(raw: RawBody, scale: &RawScale, bodies: &Bodies) -> Result<Body, String> {
    // With the largest scale, still well within what positions in mm have room for.
    let length = |what: &str, km: i64, percent: i64| match km {
        1..=1_000_000_000 => Ok(Real::from_int(km * 10_000) * Real::from_int(percent)),
        _ => Err(format!("{what} of {km} km is out of range")),
    };
    let is_star = raw.orbit.is_none();
    if is_star != bodies.0.is_empty() {
        return Err("the first body, and no other, must be without an orbit".into());
    }
    let size = if is_star { 100 } else { scale.planet_sizes };
    let radius = length("radius", raw.radius_km, size)?;
    let mu = match raw.pull {
        RawPull::Mu(mu) if mu > 0 => mu_per_tick(mu),
        RawPull::SurfaceGravity(g) if g > 0 => Real::from_ratio(g, 3600) * radius.squared(),
        _ => return Err("pull must be positive".into()),
    };
    let spin = match raw.day {
        RawDay::None => Spin::None,
        RawDay::Locked if is_star => return Err("nothing to be locked to".into()),
        RawDay::Locked => Spin::Locked,
        RawDay::Seconds(0) => return Err("a day must take some time".into()),
        RawDay::Seconds(seconds) => Spin::Period(seconds_to_ticks(&seconds.to_string())?),
    };
    let id = BodyId(bodies.0.len() as u16);
    let mut body = Body {
        name: raw.name,
        radius: radius.to_mm(),
        mu,
        orbit: None,
        spin,
        soi: None,
        terrain: Terrain::flat(id, radius.to_mm()),
    };
    let Some(orbit) = raw.orbit else {
        return match raw.soi_km {
            Some(_) => Err("the star's SOI has no edge".into()),
            None => Ok(body),
        };
    };

    let around = bodies.find(&orbit.around);
    let around = around.ok_or(format!(
        "goes around {}, which isn't before it",
        orbit.around
    ))?;
    let parent = &bodies.0[around.index()];
    let percent = match parent.orbit {
        None => scale.interplanetary_distances,
        Some(_) => scale.moon_orbits,
    };
    let distance = length("orbit", orbit.radius_km, percent)?;
    let soi = match raw.soi_km {
        Some(km) => length("SOI", km, 100)?,
        None => distance * fifth_root((mu / parent.mu).squared()),
    };
    if soi <= radius {
        return Err("its SOI is inside it".into());
    }
    // SOIs nest, and never overlap.
    if let Some(outer) = parent.soi
        && distance + soi > Real::from(outer)
    {
        return Err(format!("its SOI reaches outside that of {}", parent.name));
    }
    if distance - soi <= Real::from(parent.radius) {
        return Err(format!("its SOI reaches into {}", parent.name));
    }
    for other in &bodies.0 {
        if let (Some((same, orbit)), Some(other_soi)) = (&other.orbit, other.soi)
            && *same == around
            && (orbit.radius() - distance).abs() < soi + Real::from(other_soi)
        {
            return Err(format!("its SOI and that of {} overlap", other.name));
        }
    }
    let start = Angle::from_degrees(orbit.start_degrees.rem_euclid(360));
    body.orbit = Some((around, Orbit::circular(parent.mu, distance, start)));
    body.soi = Some(soi.to_mm());
    Ok(body)
}

/// Of a positive number up to 1.
fn fifth_root(x: Real) -> Real {
    let mut root = Real::ONE;
    // Newton's method, from above.
    for _ in 0..500 {
        let fourth = root.squared().squared();
        let next = (root * Real::from_int(4) + x / fourth) / Real::from_int(5);
        if next >= root {
            break;
        }
        root = next;
    }
    root
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::data::GameData;
    use crate::maths_types::time::TICKS_PER_SECOND;

    /// Every world in the plans.
    fn planets() -> Bodies {
        let data = GameData::from_ron(include_str!("../../tests/logs/planets.ron")).unwrap();
        data.bodies().clone()
    }

    #[track_caller]
    fn assert_close(what: &str, actual: i64, expected: i64, percent: i64) {
        let off = (actual - expected).abs() * 100;
        assert!(
            off <= expected * percent,
            "{what}: {actual}, not {expected}"
        );
    }

    /// The tables in plans/planets and the map.md.
    #[test]
    fn periods_and_spheres_of_influence_are_as_planned() {
        let bodies = planets();
        for (name, minutes, soi) in [
            ("aestus", 234, 380),
            ("bifron", 444, 1480),
            ("solum", 960, 4000),
            ("pulvaris", 214, 475),
            ("ferrios", 1800, 7750),
            ("indignor", 11_400, 71_000),
            ("fax", 732, 830),
            ("gelum", 1470, 1050),
        ] {
            let body = bodies.get(bodies.find(name).unwrap()).unwrap();
            let period = body.orbit.unwrap().1.period() / TICKS_PER_SECOND / 60;
            assert_close(name, period as i64, minutes, 2);
            assert_close(name, body.soi.unwrap().0 / 1_000_000, soi, 2);
        }
        // Built-in data also includes Ianua on its planned outer orbit beyond Indignor.
        let built = GameData::built_in();
        let ianua_id = built.bodies().find("ianua").expect("ianua body");
        let ianua = built.bodies().get(ianua_id).unwrap();
        let (around, orbit) = ianua.orbit.expect("ianua orbits fornax");
        assert_eq!(around, BodyId(0));
        let hours = orbit.period() / TICKS_PER_SECOND / 3600;
        assert_close("ianua period (h)", hours as i64, 2600, 3);
        assert_eq!(ianua.soi.unwrap().0 / 1_000_000, 5000);
        assert!(!built.terrain(ianua_id).unwrap().has_ground());
    }

    /// The slow routes in the same file.
    #[test]
    fn transfers_from_solum_are_as_planned() {
        let bodies = planets();
        let id = |name| bodies.find(name).unwrap();
        for (name, speed, minutes) in [
            ("bifron", 15, 342),
            ("aestus", 30, 276),
            ("ferrios", 10, 678),
            ("indignor", 26, 2640),
        ] {
            let after = 1_000_000;
            let window = bodies.next_transfer(id("solum"), id(name), after).unwrap();
            assert!(window.depart > after);
            let km_per_second = (window.delta_v[0] + window.delta_v[1]) * Real::from_int(60);
            assert_close(name, km_per_second.to_int() / 1000, speed * 1000, 4);
            let took = (window.arrive - window.depart) / TICKS_PER_SECOND / 60;
            assert_close(name, took as i64, minutes, 2);

            // It arrives on the far side of the star from where it left, and there is
            // the target.
            let from = bodies.state(id("solum"), window.depart).pos.unit();
            let to = bodies.state(id(name), window.arrive).pos.unit();
            assert!((from + to).length() < Real::scaled(1, -14), "{name}");
            // Nothing sooner would do.
            let earlier = bodies.next_transfer(id("solum"), id(name), window.depart - 1);
            assert_eq!(earlier, Some(window));
            let later = bodies.next_transfer(id("solum"), id(name), window.depart);
            assert!(later.unwrap().depart > window.depart + 1_000_000);
        }
    }

    #[test]
    fn transfers_to_and_from_a_moon() {
        let bodies = GameData::built_in().bodies().clone();
        let [solum, pulvaris] = ["solum", "pulvaris"].map(|name| bodies.find(name).unwrap());
        let out = bodies.next_transfer(solum, pulvaris, 500).unwrap();
        let back = bodies.next_transfer(pulvaris, solum, 500).unwrap();
        assert_eq!(back.depart, 500);
        for transfer in [out, back] {
            let minutes = (transfer.arrive - transfer.depart) / TICKS_PER_SECOND / 60;
            assert_eq!(minutes, 54); // 0.9 h
        }
        assert_eq!(bodies.next_transfer(solum, solum, 0), None);
        assert_eq!(bodies.next_transfer(BodyId(0), pulvaris, 0), None);
    }

    #[test]
    fn places_turn_with_their_body() {
        let bodies = GameData::built_in().bodies().clone();
        let [solum, pulvaris] = ["solum", "pulvaris"].map(|name| bodies.find(name).unwrap());
        let day = 7200 * TICKS_PER_SECOND;
        let at = Pos::new(640_000_000, 0, 0);
        let place = Place { body: solum, at };
        for tick in [0, 1234, day / 4, 10 * day + 99] {
            let there = bodies.locate(place, tick);
            assert_eq!(bodies.seen_from(solum, there, tick).to_pos(), at);
        }
        // A locked moon keeps the same side towards its planet.
        let near_side = Place {
            body: pulvaris,
            at: Pos::new(-174_000_000, 0, 0),
        };
        let centre = Place {
            body: solum,
            at: Pos::default(),
        };
        for tick in [0, 1_000_000, 123_456_789] {
            let distance = bodies.distance(near_side, centre, tick);
            assert_eq!(distance.to_int(), (2560 - 174) * 1_000_000);
            assert!(bodies.in_sight(near_side, centre, tick));
        }
        // From the spinning planet the moon rises and sets.
        let visible = |tick| {
            let moon = Place {
                body: pulvaris,
                at: Pos::default(),
            };
            bodies.in_sight(place, moon, tick)
        };
        assert!(visible(0) && !visible(day / 2));
    }

    #[test]
    fn bad_systems_are_refused() {
        let text = include_str!("../../tests/logs/planets.ron");
        for (from, to, why) in [
            (
                "radius_km: 2560)",
                "radius_km: 3700)",
                "outside that of solum",
            ),
            ("soi_km: Some(4000)", "soi_km: Some(300000)", "overlap"),
            ("radius_km: 2560)", "radius_km: 700)", "is inside it"),
            ("radius_km: 290000)", "radius_km: 189000)", "overlap"),
            ("around: \"solum\"", "around: \"gelum\"", "isn't before it"),
            ("radius_km: 640", "radius_km: 0", "out of range"),
        ] {
            let edited = text.replacen(from, to, 1);
            assert_ne!(edited, text, "no {from}");
            let error = GameData::from_ron(&edited).expect_err(to);
            assert!(error.contains(why), "{to}: {error}");
        }
    }
}
