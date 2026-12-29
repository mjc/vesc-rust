#![cfg(feature = "test-support")]

//! Integration tests for RAII firmware synchronization and lock-free primitives.

use core::mem::size_of;
use core::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Barrier};
use std::thread;

use vescpkg_rs::sync::{
    AtomicBitmask, AtomicFlag, ConsumerPerm, FirmwareSemaphore, NoSlowIo, PackageMutex,
    ProducerPerm, SemaphoreWaitOutcome, Seqlock, SpscPushError, SpscQueue, WriterPerm,
};
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{FirmwareEffects, TickDuration};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Snapshot {
    left: u32,
    right: u32,
}

impl Snapshot {
    const fn from_id(id: u32) -> Self {
        Self {
            left: id,
            right: id,
        }
    }
}

struct SnapshotTag;
struct ProducerTag;
struct ConsumerTag;

struct DropCounter(Arc<AtomicUsize>);

impl Drop for DropCounter {
    fn drop(&mut self) {
        self.0.fetch_add(1, Ordering::AcqRel);
    }
}

fn assert_send_sync<T: Send + Sync>() {}
fn assert_send<T: Send>() {}

#[test]
fn sync_types_have_expected_marker_traits_and_token_sizes() {
    assert_send_sync::<PackageMutex<u32>>();
    assert_send_sync::<Seqlock<Snapshot, SnapshotTag>>();
    assert_send_sync::<SpscQueue<u32, 4, ProducerTag, ConsumerTag>>();
    assert_send_sync::<FirmwareSemaphore>();
    assert_send_sync::<AtomicFlag>();
    assert_send_sync::<AtomicBitmask>();
    assert_send::<WriterPerm<SnapshotTag>>();
    assert_send::<ProducerPerm<ProducerTag>>();
    assert_send::<ConsumerPerm<ConsumerTag>>();

    assert_eq!(size_of::<NoSlowIo>(), 0);
    assert_eq!(size_of::<WriterPerm<SnapshotTag>>(), 0);
    assert_eq!(size_of::<ProducerPerm<ProducerTag>>(), 0);
    assert_eq!(size_of::<ConsumerPerm<ConsumerTag>>(), 0);
}

#[test]
fn package_mutex_with_lock_accepts_no_slow_io_and_firmware_effects_tokens() {
    let mut slow_io = NoSlowIo::new_for_test();
    let mut effects = FirmwareEffects::new_for_test();
    let mut mutex = PackageMutex::new(10_u32);

    let doubled = mutex.with_lock(&mut slow_io, |value| {
        *value *= 2;
        *value
    });
    assert_eq!(doubled, 20);

    let incremented = mutex.with_lock(&mut effects, |value| {
        *value += 5;
        *value
    });
    assert_eq!(incremented, 25);

    *mutex.get_mut() += 1;
    assert_eq!(mutex.into_inner(), 26);
    assert_eq!(PackageMutex::<u32>::default().into_inner(), 0);
}

#[test]
fn package_mutex_with_lock_releases_on_panic_unwind() {
    let mut token = NoSlowIo::new_for_test();
    let mutex = PackageMutex::new(1_u32);

    let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        mutex.with_lock(&mut token, |value| {
            *value = 2;
            panic!("intentional panic inside with_lock");
        });
    }));

    assert!(result.is_err());
    assert_eq!(mutex.with_lock(&mut token, |value| *value), 2);
}

#[test]
fn package_mutex_serializes_concurrent_cross_thread_mutations() {
    const THREADS: usize = 4;
    const ITERATIONS: usize = 250;

    let mutex = Arc::new(PackageMutex::new(0_u32));
    let barrier = Arc::new(Barrier::new(THREADS));
    let mut handles = Vec::new();
    for _ in 0..THREADS {
        let mutex = Arc::clone(&mutex);
        let barrier = Arc::clone(&barrier);
        handles.push(thread::spawn(move || {
            let mut token = NoSlowIo::new_for_test();
            barrier.wait();
            for _ in 0..ITERATIONS {
                mutex.with_lock(&mut token, |counter| {
                    *counter += 1;
                });
            }
        }));
    }
    for handle in handles {
        handle.join().expect("worker thread joined");
    }

    let mut token = NoSlowIo::new_for_test();
    assert_eq!(
        mutex.with_lock(&mut token, |counter| *counter),
        u32::try_from(THREADS * ITERATIONS).expect("fits in u32")
    );
}

#[test]
fn seqlock_round_trips_snapshots_and_advances_even_sequence() {
    let (seqlock, mut writer) = Seqlock::<Snapshot, SnapshotTag>::new_pair(Snapshot::from_id(7));
    assert_eq!(seqlock.sequence(), 0);
    assert_eq!(seqlock.try_read(), Some(Snapshot::from_id(7)));
    assert_eq!(seqlock.read(), Some(Snapshot::from_id(7)));

    seqlock.write(&mut writer, Snapshot::from_id(42));
    assert_eq!(seqlock.sequence(), 2);
    assert_eq!(seqlock.sequence() % 2, 0);
    assert_eq!(seqlock.try_read(), Some(Snapshot::from_id(42)));
    assert_eq!(seqlock.read(), Some(Snapshot::from_id(42)));

    seqlock.write(&mut writer, Snapshot::from_id(u32::MAX));
    assert_eq!(seqlock.sequence(), 4);
    assert_eq!(seqlock.read(), Some(Snapshot::from_id(u32::MAX)));
}

#[test]
fn seqlock_preserves_snapshot_consistency_under_concurrent_writes() {
    const WRITES: u32 = 2_000;

    let (seqlock, mut writer) = Seqlock::<Snapshot, SnapshotTag>::new_pair(Snapshot::from_id(0));
    let seqlock = Arc::new(seqlock);
    let done = Arc::new(AtomicBool::new(false));
    let barrier = Arc::new(Barrier::new(2));

    let reader_lock = Arc::clone(&seqlock);
    let reader_done = Arc::clone(&done);
    let reader_barrier = Arc::clone(&barrier);
    let reader = thread::spawn(move || {
        reader_barrier.wait();
        let mut saw_snapshot = false;
        while !reader_done.load(Ordering::Acquire) {
            if let Some(snapshot) = reader_lock.try_read() {
                assert_eq!(snapshot.left, snapshot.right);
                saw_snapshot = true;
            }
            if let Some(snapshot) = reader_lock.read() {
                assert_eq!(snapshot.left, snapshot.right);
                saw_snapshot = true;
            }
        }
        let final_snapshot = reader_lock.read().expect("final snapshot readable");
        assert_eq!(final_snapshot, Snapshot::from_id(WRITES));
        assert!(saw_snapshot);
    });

    barrier.wait();
    for id in 1..=WRITES {
        seqlock.write(&mut writer, Snapshot::from_id(id));
    }
    done.store(true, Ordering::Release);
    reader.join().expect("reader thread joined");

    assert_eq!(seqlock.sequence(), WRITES * 2);
    assert_eq!(seqlock.read(), Some(Snapshot::from_id(WRITES)));
}

#[test]
fn spsc_queue_preserves_fifo_order_and_reports_full_errors() {
    let (queue, mut tx, mut rx) = SpscQueue::<u32, 4, ProducerTag, ConsumerTag>::new_parts();
    assert_eq!(queue.capacity(), 4);
    assert_eq!(queue.len(), 0);
    assert!(queue.is_empty());
    assert_eq!(queue.pop(&mut rx), None);

    for value in 1_u32..=4 {
        assert_eq!(queue.push(&mut tx, value), Ok(()));
        assert_eq!(queue.len(), usize::try_from(value).expect("fits in usize"));
        assert!(!queue.is_empty());
    }

    let error = queue
        .push(&mut tx, 5)
        .expect_err("queue should reject item past capacity");
    assert_eq!(error, SpscPushError::Full(5));
    assert_eq!(error.into_inner(), 5);
    assert_eq!(queue.len(), 4);

    for expected in 1_u32..=4 {
        assert_eq!(queue.pop(&mut rx), Some(expected));
    }
    assert_eq!(queue.len(), 0);
    assert!(queue.is_empty());
    assert_eq!(queue.pop(&mut rx), None);
}

#[test]
fn spsc_queue_wraps_around_capacity() {
    const CAPACITY: usize = 8;
    const TOTAL: u32 = 43;

    let (queue, mut tx, mut rx) = SpscQueue::<u32, CAPACITY, ProducerTag, ConsumerTag>::new_parts();
    let mut next_push = 0_u32;
    let mut next_pop = 0_u32;

    while next_pop < TOTAL {
        while next_push < TOTAL && queue.len() < queue.capacity() {
            assert_eq!(queue.push(&mut tx, next_push), Ok(()));
            next_push += 1;
        }
        assert_eq!(queue.pop(&mut rx), Some(next_pop));
        next_pop += 1;
    }

    assert!(queue.is_empty());
    assert_eq!(queue.len(), 0);
    assert_eq!(queue.pop(&mut rx), None);
}

#[test]
fn spsc_queue_drops_remaining_items_on_shutdown() {
    let drops = Arc::new(AtomicUsize::new(0));
    let (queue, mut tx, mut rx) =
        SpscQueue::<DropCounter, 4, ProducerTag, ConsumerTag>::new_parts();

    for _ in 0..3 {
        assert!(queue.push(&mut tx, DropCounter(Arc::clone(&drops))).is_ok());
    }
    assert_eq!(drops.load(Ordering::Acquire), 0);

    drop(queue.pop(&mut rx).expect("first item"));
    assert_eq!(drops.load(Ordering::Acquire), 1);

    drop(queue);
    assert_eq!(drops.load(Ordering::Acquire), 3);
}

#[test]
fn spsc_queue_transfers_items_between_producer_and_consumer_threads() {
    const COUNT: u32 = 10_000;

    let (queue, mut tx, mut rx) = SpscQueue::<u32, 8, ProducerTag, ConsumerTag>::new_parts();
    let queue = Arc::new(queue);
    let producer_queue = Arc::clone(&queue);
    let producer = thread::spawn(move || {
        for value in 0..COUNT {
            let mut item = value;
            loop {
                match producer_queue.push(&mut tx, item) {
                    Ok(()) => break,
                    Err(SpscPushError::Full(returned)) => {
                        item = returned;
                        core::hint::spin_loop();
                    }
                    Err(SpscPushError::Contended(_)) => {
                        panic!("single producer contended on queue");
                    }
                }
            }
        }
    });

    for expected in 0..COUNT {
        loop {
            if let Some(actual) = queue.pop(&mut rx) {
                assert_eq!(actual, expected);
                break;
            }
            core::hint::spin_loop();
        }
    }

    producer.join().expect("producer thread joined");
    assert!(queue.is_empty());
    assert_eq!(queue.len(), 0);
}

#[test]
fn firmware_semaphore_can_be_shared_and_reports_wait_outcomes() {
    let firmware = FirmwareTest::new();
    let semaphore = Arc::new(FirmwareSemaphore::new().expect("fake firmware creates a semaphore"));

    let worker_sem = Arc::clone(&semaphore);
    thread::spawn(move || {
        worker_sem.signal();
    })
    .join()
    .expect("signaler thread joined");

    semaphore.wait();
    assert_eq!(
        semaphore.wait_timeout(TickDuration::from_ticks(25)),
        SemaphoreWaitOutcome::Signaled
    );
    semaphore.reset();

    assert_eq!(firmware.semaphore_wait_count(), 1);
    assert_eq!(firmware.semaphore_timed_wait_ticks(), Some(25));
    assert_eq!(firmware.semaphore_signal_count(), 1);
    assert_eq!(firmware.semaphore_reset_count(), 1);
    drop(semaphore);
    assert_eq!(firmware.semaphore_free_count(), 1);
}

#[test]
fn semaphore_wait_outcomes_have_named_predicates() {
    assert!(SemaphoreWaitOutcome::Signaled.is_signaled());
    assert!(!SemaphoreWaitOutcome::Signaled.is_timed_out());
    assert!(!SemaphoreWaitOutcome::TimedOut.is_signaled());
    assert!(SemaphoreWaitOutcome::TimedOut.is_timed_out());
}

#[test]
fn semaphore_creation_and_timed_wait_failures_are_reported() {
    let firmware = FirmwareTest::new();
    firmware.fail_semaphore_creation();
    assert!(FirmwareSemaphore::new().is_none());
    drop(firmware);

    let firmware = FirmwareTest::new();
    let semaphore = FirmwareSemaphore::new().expect("fake firmware creates a semaphore");
    firmware.fail_semaphore_timeout();
    assert_eq!(
        semaphore.wait_timeout(TickDuration::from_ticks(5)),
        SemaphoreWaitOutcome::TimedOut
    );
}

#[test]
fn atomic_flag_exposes_acquire_release_flag_transitions() {
    let flag = AtomicFlag::default();
    assert!(!flag.is_set());

    flag.set();
    assert!(flag.is_set());
    assert!(!flag.try_claim());

    flag.clear();
    assert!(!flag.is_set());
    assert!(flag.try_claim());
    assert!(!flag.try_claim());
    assert!(flag.swap(false));
    assert!(!flag.is_set());

    let initialized = AtomicFlag::new(true);
    assert!(initialized.is_set());
    assert!(initialized.swap(false));
    assert!(!initialized.is_set());
}

#[test]
fn atomic_flag_claims_have_a_single_winner_under_contention() {
    const THREADS: usize = 4;
    const ROUNDS: usize = 100;

    let flag = Arc::new(AtomicFlag::new(false));
    let start = Arc::new(Barrier::new(THREADS));
    let end = Arc::new(Barrier::new(THREADS));
    let winners = Arc::new(AtomicUsize::new(0));
    let handles: Vec<_> = (0..THREADS)
        .map(|_| {
            let flag = Arc::clone(&flag);
            let start = Arc::clone(&start);
            let end = Arc::clone(&end);
            let winners = Arc::clone(&winners);
            thread::spawn(move || {
                for _ in 0..ROUNDS {
                    start.wait();
                    let won = flag.try_claim();
                    if won {
                        winners.fetch_add(1, Ordering::Relaxed);
                    }
                    end.wait();
                    if won {
                        flag.clear();
                    }
                }
            })
        })
        .collect();

    for handle in handles {
        handle.join().expect("contention thread joined");
    }
    assert_eq!(winners.load(Ordering::Relaxed), ROUNDS);
    assert!(!flag.is_set());
}

#[test]
fn atomic_bitmask_claims_and_releases_disjoint_bits() {
    let mask = AtomicBitmask::default();
    assert_eq!(mask.bits(), 0);
    assert!(!mask.try_claim(0));

    assert!(mask.try_claim(0b0101));
    assert_eq!(mask.bits(), 0b0101);

    assert!(mask.try_claim(0b0010));
    assert_eq!(mask.bits(), 0b0111);

    assert!(!mask.try_claim(0b1100));
    assert_eq!(mask.bits(), 0b0111);

    mask.release(0);
    assert_eq!(mask.bits(), 0b0111);
    mask.release(0b0010);
    assert_eq!(mask.bits(), 0b0101);
    mask.release(0b1000);
    assert_eq!(mask.bits(), 0b0101);

    mask.clear();
    assert_eq!(mask.bits(), 0);

    assert!(mask.try_claim(u32::MAX));
    assert!(!mask.try_claim(1));
    mask.release(u32::MAX);
    assert_eq!(mask.bits(), 0);
}

#[test]
fn atomic_bitmask_preserves_exclusive_claims_under_contention() {
    const THREADS: usize = 4;
    const ROUNDS: usize = 100;

    let mask = Arc::new(AtomicBitmask::new(0));
    let start = Arc::new(Barrier::new(THREADS));
    let mid = Arc::new(Barrier::new(THREADS));
    let checked = Arc::new(Barrier::new(THREADS));
    let end = Arc::new(Barrier::new(THREADS));
    let handles: Vec<_> = (0..THREADS)
        .map(|id| {
            let mask = Arc::clone(&mask);
            let start = Arc::clone(&start);
            let mid = Arc::clone(&mid);
            let checked = Arc::clone(&checked);
            let end = Arc::clone(&end);
            let own_bit = 1_u32 << id;
            thread::spawn(move || {
                for _ in 0..ROUNDS {
                    start.wait();
                    assert!(mask.try_claim(own_bit));
                    mid.wait();
                    assert_eq!(mask.bits(), (1_u32 << THREADS) - 1);
                    checked.wait();
                    mask.release(own_bit);
                    end.wait();
                    assert_eq!(mask.bits(), 0);
                }
            })
        })
        .collect();

    for handle in handles {
        handle.join().expect("bitmask thread joined");
    }
    assert_eq!(mask.bits(), 0);
}
