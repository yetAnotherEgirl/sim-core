//! Finds in advance when a condition on predictable things will change, so that
//! whatever waits for it needs no ticking.

use crate::maths_types::time::Tick;

/// The first tick after `after` at which `holds` gives another answer than at `after`.
/// `None` if there is none up to `until`.
///
/// Looks only every `step` ticks, then narrows down the change it found. A condition
/// that changes and changes back between two looks is missed, so `step` has to be
/// shorter than the shortest time that matters.
pub fn next_change(
    after: Tick,
    until: Tick,
    step: Tick,
    holds: impl Fn(Tick) -> bool,
) -> Option<Tick> {
    debug_assert!(step > 0);
    let now = holds(after);
    let mut same = after;
    while same < until {
        let mut changed = same.saturating_add(step).min(until);
        if holds(changed) == now {
            same = changed;
            continue;
        }
        while changed - same > 1 {
            let middle = same + (changed - same) / 2;
            if holds(middle) == now {
                same = middle;
            } else {
                changed = middle;
            }
        }
        return Some(changed);
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn nothing_changes() {
        assert_eq!(next_change(5, 1000, 7, |_| true), None);
        assert_eq!(next_change(5, 5, 7, |t| t > 5), None);
        assert_eq!(next_change(5, 1000, 7, |t| t > 1000), None);
        assert_eq!(next_change(Tick::MAX - 1, Tick::MAX, 7, |_| false), None);
    }

    proptest! {
        #[test]
        fn finds_the_exact_tick(
            on in 20u64..500,
            off in 20u64..500,
            after in 0u64..10_000,
            step in 1u64..20,
        ) {
            let holds = |t: Tick| t % (on + off) < on;
            let found = next_change(after, after + 2000, step, holds).unwrap();
            let expected = (after + 1..).find(|&t| holds(t) != holds(after)).unwrap();
            prop_assert_eq!(found, expected);
        }
    }
}
