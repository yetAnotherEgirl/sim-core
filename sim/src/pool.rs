//! Worker threads, shared by every world in the process, for work that is a cache outside
//! the state (such as flight plans): its result never depends on which thread did it, or
//! when, only how soon it is there.
//!
//! There are a fixed number of workers, however many jobs there are. Each job is run a
//! slice at a time and then queued again, so hundreds of jobs all move on together, the
//! one that has got least far first.

use crate::maths_types::time::Tick;
use std::cmp::Ordering;
use std::collections::BinaryHeap;
use std::sync::{Arc, Condvar, Mutex, OnceLock, Weak};

/// Work to be done in slices.
pub(crate) trait Job: Send + Sync {
    /// Which jobs go first: the lowest. For a flight plan, how far it has got.
    fn priority(&self) -> Tick;
    /// Does one slice of the work. Returns whether there is more to do.
    fn work(&self) -> bool;
    /// Called instead of `work` if it panicked, so that whoever waits for it hears.
    fn fail(&self);
}

struct Queued {
    priority: Tick,
    /// In the order queued, among those of the same priority.
    seq: u64,
    /// Forgotten by everyone else means no longer wanted.
    job: Weak<dyn Job>,
}

impl PartialEq for Queued {
    fn eq(&self, other: &Self) -> bool {
        (self.priority, self.seq) == (other.priority, other.seq)
    }
}

impl Eq for Queued {}

impl PartialOrd for Queued {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for Queued {
    // Reversed, as the heap gives the greatest first.
    fn cmp(&self, other: &Self) -> Ordering {
        (other.priority, other.seq).cmp(&(self.priority, self.seq))
    }
}

#[derive(Default)]
struct Queue {
    jobs: BinaryHeap<Queued>,
    seq: u64,
}

struct Pool {
    queue: Mutex<Queue>,
    waiting: Condvar,
}

/// Queues a job to be worked on until it is done or nobody else holds it any longer.
pub(crate) fn submit(job: &Arc<dyn Job>) {
    pool().push(Arc::downgrade(job), job.priority());
}

fn pool() -> &'static Pool {
    static POOL: OnceLock<&'static Pool> = OnceLock::new();
    POOL.get_or_init(|| {
        let pool: &'static Pool = Box::leak(Box::new(Pool {
            queue: Mutex::new(Queue::default()),
            waiting: Condvar::new(),
        }));
        // One core is left for the thread that plays the game.
        let cores = std::thread::available_parallelism().map_or(2, |n| n.get());
        for i in 0..cores.saturating_sub(1).max(1) {
            std::thread::Builder::new()
                .name(format!("sim worker {i}"))
                .spawn(move || pool.run())
                .expect("can start a thread");
        }
        pool
    })
}

impl Pool {
    fn push(&self, job: Weak<dyn Job>, priority: Tick) {
        let mut queue = self.queue.lock().expect("never poisoned");
        let seq = queue.seq;
        queue.seq += 1;
        queue.jobs.push(Queued { priority, seq, job });
        self.waiting.notify_one();
    }

    fn run(&self) {
        loop {
            let queued = {
                let mut queue = self.queue.lock().expect("never poisoned");
                loop {
                    if let Some(queued) = queue.jobs.pop() {
                        break queued;
                    }
                    queue = self.waiting.wait(queue).expect("never poisoned");
                }
            };
            let Some(job) = queued.job.upgrade() else {
                continue;
            };
            let more = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| job.work()));
            match more {
                Ok(true) => self.push(queued.job, job.priority()),
                Ok(false) => {}
                Err(_) => job.fail(),
            }
        }
    }
}
