//! Lock-free single-producer / single-consumer ring buffer for the real-time
//! audio hand-off.
//!
//! The `cpal` callbacks currently hand samples to/from the codec through a
//! `Mutex<VecDeque>` (simple, correct, but the callback thread can block on the
//! lock and `VecDeque` can allocate — both forbidden in a real-time audio
//! callback). This is the lock-free replacement: a fixed-capacity SPSC ring
//! where the producer (one thread) and consumer (one other thread) never block
//! each other and never allocate after construction.
//!
//! It stays inside this crate's `#![forbid(unsafe_code)]` rule by storing each
//! sample as an [`AtomicU32`] (the `f32` bit pattern) and coordinating with two
//! [`AtomicUsize`] cursors. The producer only writes the head and sample slots
//! it owns; the consumer only writes the tail. Acquire/Release ordering on the
//! cursors publishes written samples before they become visible to read.
//!
//! Capacity is rounded up to a power of two so index wrap is a mask. One slot is
//! kept empty to disambiguate full from empty, so a ring built for `n` holds up
//! to `next_pow2(n+1) - 1` samples.

use std::sync::atomic::{AtomicU32, AtomicUsize, Ordering};
use std::sync::Arc;

/// Shared storage for one SPSC ring. Split into a [`Producer`] and [`Consumer`]
/// with [`Producer`]/[`Consumer`] via [`spsc`].
struct Ring {
    slots: Box<[AtomicU32]>,
    mask: usize,
    /// Next index the producer will write.
    head: AtomicUsize,
    /// Next index the consumer will read.
    tail: AtomicUsize,
}

/// The write end. `Send` to the audio output callback (or filled by the DSP
/// worker for capture). Only one thread may hold it.
pub struct Producer {
    ring: Arc<Ring>,
}

/// The read end. Only one thread may hold it.
pub struct Consumer {
    ring: Arc<Ring>,
}

/// Create an SPSC ring that holds at least `min_capacity` samples, returning the
/// two ends. The producer and consumer can live on different threads.
pub fn spsc(min_capacity: usize) -> (Producer, Consumer) {
    // +1 for the always-empty slot, then round up to a power of two.
    let cap = (min_capacity + 1).next_power_of_two().max(2);
    let slots = (0..cap).map(|_| AtomicU32::new(0)).collect::<Vec<_>>();
    let ring = Arc::new(Ring {
        slots: slots.into_boxed_slice(),
        mask: cap - 1,
        head: AtomicUsize::new(0),
        tail: AtomicUsize::new(0),
    });
    (
        Producer {
            ring: Arc::clone(&ring),
        },
        Consumer { ring },
    )
}

impl Producer {
    /// Usable capacity (samples) — one less than the slot count.
    pub fn capacity(&self) -> usize {
        self.ring.slots.len() - 1
    }

    /// Push as many of `samples` as fit, returning the count accepted. Never
    /// blocks or allocates. The remainder (if the ring is full) is dropped by
    /// the caller's choosing — for audio that means the consumer fell behind.
    pub fn push(&self, samples: &[f32]) -> usize {
        let mask = self.ring.mask;
        let mut head = self.ring.head.load(Ordering::Relaxed);
        let tail = self.ring.tail.load(Ordering::Acquire);
        let mut written = 0;
        for &s in samples {
            let next = (head + 1) & mask;
            if next == (tail & mask) {
                break; // full
            }
            self.ring.slots[head & mask].store(s.to_bits(), Ordering::Relaxed);
            head = next;
            written += 1;
        }
        // Publish all written samples before advancing head.
        self.ring.head.store(head, Ordering::Release);
        written
    }

    /// Number of samples currently queued (approximate across threads).
    pub fn len(&self) -> usize {
        let head = self.ring.head.load(Ordering::Acquire);
        let tail = self.ring.tail.load(Ordering::Acquire);
        head.wrapping_sub(tail) & self.ring.mask
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

impl Consumer {
    /// Usable capacity (samples).
    pub fn capacity(&self) -> usize {
        self.ring.slots.len() - 1
    }

    /// Pop up to `out.len()` samples into `out`, returning the count produced.
    /// Never blocks or allocates. `0` means the ring was empty.
    pub fn pop(&self, out: &mut [f32]) -> usize {
        let mask = self.ring.mask;
        let mut tail = self.ring.tail.load(Ordering::Relaxed);
        let head = self.ring.head.load(Ordering::Acquire);
        let mut read = 0;
        for slot in out.iter_mut() {
            if (tail & mask) == (head & mask) {
                break; // empty
            }
            let bits = self.ring.slots[tail & mask].load(Ordering::Relaxed);
            *slot = f32::from_bits(bits);
            tail = (tail + 1) & mask;
            read += 1;
        }
        // Publish the freed slots.
        self.ring.tail.store(tail, Ordering::Release);
        read
    }

    /// Number of samples currently available to read (approximate).
    pub fn len(&self) -> usize {
        let head = self.ring.head.load(Ordering::Acquire);
        let tail = self.ring.tail.load(Ordering::Acquire);
        head.wrapping_sub(tail) & self.ring.mask
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn capacity_is_one_less_than_power_of_two() {
        let (p, c) = spsc(100);
        // 100+1 -> 128 slots -> 127 usable.
        assert_eq!(p.capacity(), 127);
        assert_eq!(c.capacity(), 127);
    }

    #[test]
    fn single_thread_round_trip_preserves_order_and_values() {
        let (p, c) = spsc(64);
        let data: Vec<f32> = (0..50).map(|i| i as f32 * 0.5 - 3.0).collect();
        let n = p.push(&data);
        assert_eq!(n, data.len());
        let mut out = vec![0.0f32; data.len()];
        let got = c.pop(&mut out);
        assert_eq!(got, data.len());
        assert_eq!(out, data);
    }

    #[test]
    fn push_stops_at_full_and_pop_makes_room() {
        let (p, c) = spsc(8); // 16 slots -> 15 usable
        let big = vec![1.0f32; 100];
        let accepted = p.push(&big);
        assert_eq!(accepted, p.capacity(), "should fill exactly to capacity");
        // Ring full: another push accepts nothing.
        assert_eq!(p.push(&[2.0]), 0);
        // Drain some, then we can push again.
        let mut out = vec![0.0; 5];
        assert_eq!(c.pop(&mut out), 5);
        assert_eq!(p.push(&[2.0, 3.0, 4.0]), 3);
    }

    #[test]
    fn wraparound_is_correct_over_many_cycles() {
        let (p, c) = spsc(8);
        let mut next_in = 0u32;
        let mut next_out = 0u32;
        let mut scratch = vec![0.0f32; 4];
        for _ in 0..1000 {
            // Push a small batch.
            let batch: Vec<f32> = (0..3)
                .map(|_| {
                    let v = next_in as f32;
                    next_in += 1;
                    v
                })
                .collect();
            let pushed = p.push(&batch);
            // Roll back the counter for any not accepted.
            next_in -= (batch.len() - pushed) as u32;

            let got = c.pop(&mut scratch);
            for &v in &scratch[..got] {
                assert_eq!(v, next_out as f32, "out-of-order or corrupted sample");
                next_out += 1;
            }
        }
    }

    #[test]
    fn concurrent_producer_consumer_transfers_all_samples_in_order() {
        use std::thread;

        let (p, c) = spsc(256);
        const N: u32 = 200_000;

        let producer = thread::spawn(move || {
            let mut i = 0u32;
            while i < N {
                let batch: Vec<f32> = (i..(i + 64).min(N)).map(|x| x as f32).collect();
                let mut off = 0;
                while off < batch.len() {
                    off += p.push(&batch[off..]);
                }
                i += batch.len() as u32;
            }
        });

        let consumer = thread::spawn(move || {
            let mut expected = 0u32;
            let mut buf = vec![0.0f32; 128];
            while expected < N {
                let got = c.pop(&mut buf);
                for &v in &buf[..got] {
                    assert_eq!(
                        v, expected as f32,
                        "sample {expected} corrupted/out-of-order"
                    );
                    expected += 1;
                }
            }
        });

        producer.join().unwrap();
        consumer.join().unwrap();
    }
}
