pub const TICKS_PER_SECOND: u64 = 60;

#[derive(Default)]
pub struct World {
    tick: u64,
}

impl World {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn step(&mut self) {
        self.tick += 1;
    }

    pub fn tick(&self) -> u64 {
        self.tick
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sixty_steps_is_one_second() {
        let mut w = World::new();
        for _ in 0..TICKS_PER_SECOND {
            w.step();
        }
        assert_eq!(w.tick(), 60);
    }
}