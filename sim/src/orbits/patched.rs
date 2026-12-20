//! Patched conics: only the pull of one body counts at a time, that of the smallest
//! whose sphere of influence (SOI) something is in. Crossing the edge of one changes
//! the body that its position and speed are relative to, and so its orbit.
//!
//! Positions here are relative to the centre of a body, along the axes of the still
//! frame, which don't turn.

use crate::maths_types::fx::Mm;
use crate::maths_types::real::{Real, Vec3};
use crate::maths_types::time::Tick;
use crate::orbits::bodies::{Bodies, BodyId};
use crate::orbits::orbit::{Conic, State};
use crate::orbits::solve::next_change;

/// How often to look for a crossing ahead of time. Something at 30 km/s moves 300 km
/// in this time, less than the smallest SOI across.
pub const LOOK_EVERY: Tick = 600;

/// The body whose pull counts for something at `state` relative to `frame`, and the
/// state relative to it, if that is another body. Leaving an SOI moves out one level,
/// and entering that of a moon one level in.
pub fn switch(bodies: &Bodies, frame: BodyId, state: State, tick: Tick) -> Option<(BodyId, State)> {
    let body = bodies.get(frame)?;
    let distance = state.pos.length();
    if let (Some(soi), Some((parent, orbit))) = (body.soi, body.orbit)
        && distance > Real::from(soi)
    {
        let own = orbit.at(tick);
        let pos = state.pos + own.pos;
        return Some((
            parent,
            State {
                pos,
                vel: state.vel + own.vel,
            },
        ));
    }
    for (id, moon) in bodies.moons_of(frame) {
        let (Some(soi), Some((_, orbit))) = (moon.soi, moon.orbit) else {
            continue;
        };
        let soi = Real::from(soi);
        // Moons go round on circles, so most of the time this is enough.
        if (distance - orbit.radius()).abs() >= soi {
            continue;
        }
        let own = orbit.at(tick);
        let pos = state.pos - own.pos;
        if pos.length() < soi {
            return Some((
                id,
                State {
                    pos,
                    vel: state.vel - own.vel,
                },
            ));
        }
    }
    None
}

/// Whether something at `pos` relative to a body is below its ground at `tick`.
pub fn is_underground(bodies: &Bodies, frame: BodyId, state: &State, tick: Tick) -> bool {
    let Some(body) = bodies.get(frame) else {
        return false;
    };
    let distance = state.pos.length();
    let bound = body.terrain.relief().0;
    // Most of the time the terrain needn't be looked at.
    if distance > Real::from(Mm(body.radius.0 + bound)) {
        return false;
    }
    if distance < Real::from(Mm(body.radius.0 - bound)) {
        return true;
    }
    distance
        < Real::from(Mm(
            body.radius.0 + ground_height(bodies, frame, state.pos, tick).0
        ))
}

/// The height of the ground under a point relative to a body, along the axes of the
/// still frame.
pub fn ground_height(bodies: &Bodies, frame: BodyId, pos: Vec3, tick: Tick) -> Mm {
    let Some(body) = bodies.get(frame) else {
        return Mm(0);
    };
    let fixed = pos.turned(-bodies.facing(frame, tick)).to_pos();
    if fixed == Default::default() {
        return Mm(0);
    }
    body.terrain.height([fixed.x.0, fixed.y.0, fixed.z.0])
}

/// The first tick after `after`, up to `until`, at which something coasting on `conic`
/// around `frame` changes SOI or reaches the ground. A crossing that comes and goes
/// within [`LOOK_EVERY`] ticks may be missed.
pub fn next_crossing(
    bodies: &Bodies,
    frame: BodyId,
    conic: &Conic,
    after: Tick,
    until: Tick,
) -> Option<Tick> {
    let crosses = |tick| {
        let state = conic.at(tick);
        is_underground(bodies, frame, &state, tick) || switch(bodies, frame, state, tick).is_some()
    };
    if crosses(after) {
        return Some(after);
    }
    next_change(after, until, LOOK_EVERY, crosses)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::data::GameData;
    use crate::orbits::orbit::{FreeBody, gravity};

    /// Out of the moon's SOI on a hyperbola, found ahead of time, then seen from the
    /// planet.
    #[test]
    fn crossing_out_of_the_moon_and_back() {
        let data = GameData::built_in();
        let bodies = data.bodies();
        let [solum, pulvaris] = ["solum", "pulvaris"].map(|name| bodies.find(name).unwrap());
        let moon = bodies.get(pulvaris).unwrap();
        let soi = Real::from(moon.soi.unwrap());
        // 300 km out, at 1.5 times the speed of escape, sideways and a little up.
        let start = 1_000_000;
        let pos = Vec3::new(Real::from_int(300_000_000), Real::ZERO, Real::ZERO);
        let escape = (Real::TWO * moon.mu / pos.length()).sqrt();
        let way = Vec3::new(Real::from_ratio(1, 5), Real::from_ratio(1, 3), -Real::ONE).unit();
        let state = State {
            pos,
            vel: way * (escape * Real::from_ratio(3, 2)),
        };
        let open = Conic::from_state(moon.mu, state, start).unwrap();
        assert!(matches!(open, Conic::Open(_)));
        assert_eq!(switch(bodies, pulvaris, state, start), None);

        let crossing = next_crossing(bodies, pulvaris, &open, start, start + 1_000_000).unwrap();
        // Verlet, tick by tick, agrees within a few ticks.
        let mut body = FreeBody::new(state);
        let mut tick = start;
        while body.state().pos.length() <= soi {
            body.run(1, |pos| gravity(moon.mu, pos));
            tick += 1;
        }
        assert!(crossing.abs_diff(tick) <= 2, "{crossing} {tick}");

        let before = switch(bodies, pulvaris, open.at(crossing - 1), crossing - 1);
        let (frame, outside) = switch(bodies, pulvaris, open.at(crossing), crossing).unwrap();
        assert!(before.is_none() && frame == solum);
        let moon_state = moon.orbit.unwrap().1.at(crossing);
        let expected = open.at(crossing).pos + moon_state.pos;
        assert!((outside.pos - expected).length() < Real::ONE);
        // Just inside again, it is back around the moon.
        let inside = State {
            pos: moon_state.pos + open.at(crossing).pos * Real::from_ratio(99, 100),
            ..outside
        };
        let (back, again) = switch(bodies, solum, inside, crossing).unwrap();
        assert_eq!(back, pulvaris);
        let expected = open.at(crossing).pos * Real::from_ratio(99, 100);
        assert!((again.pos - expected).length() < Real::ONE);
        assert!((again.vel - open.at(crossing).vel).length() < Real::scaled(1, -20));

        // Falling into the moon is found too.
        let falling = State {
            pos,
            vel: Vec3::new(
                -escape * Real::HALF,
                Real::ZERO,
                escape * Real::from_ratio(1, 10),
            ),
        };
        let down = Conic::from_state(moon.mu, falling, start).unwrap();
        let landing = next_crossing(bodies, pulvaris, &down, start, start + 1_000_000).unwrap();
        assert!(is_underground(bodies, pulvaris, &down.at(landing), landing));
        assert!(!is_underground(
            bodies,
            pulvaris,
            &down.at(landing - 1),
            landing - 1
        ));
    }
}
