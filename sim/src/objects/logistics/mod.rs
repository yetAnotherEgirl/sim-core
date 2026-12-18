//! Things that move, sort and hold items.

pub mod belt;
pub mod merger;
pub mod splitter;
pub mod storage;

/// All three ports, starting at `next`.
fn round_robin(next: u8) -> impl Iterator<Item = u8> {
    (0..3).map(move |i| (next + i) % 3)
}

#[cfg(test)]
mod tests {
    use crate::objects::testing::{A, data, tick};
    use crate::objects::{BuildingKind, Entity};

    #[test]
    fn routing_and_storage_pass_one_item_per_tick() {
        let data = data();
        for kind in [
            BuildingKind::Splitter,
            BuildingKind::Merger,
            BuildingKind::Storage,
        ] {
            let mut entity = Entity::new(kind);
            let (mut fed, mut out) = (0, 0);
            for now in 0..100 {
                let drain: Vec<u8> = (0..entity.ports().1).collect();
                let (accepted, taken) = tick(&mut entity, now, &data, &[Some(A)], &drain);
                fed += accepted.iter().filter(|&&a| a).count();
                out += taken.iter().flatten().count();
            }
            assert_eq!(fed, 100, "{kind:?}");
            let delay = if kind == BuildingKind::Storage { 2 } else { 1 };
            assert_eq!(out, 100 - delay, "{kind:?}");
        }
    }
}
