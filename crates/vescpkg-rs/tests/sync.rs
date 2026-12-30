#![cfg(feature = "test-support")]

//! Integration tests for RAII firmware synchronization and lock-free primitives.

use core::mem::size_of;
use core::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Barrier};
use std::thread;

use vescpkg_rs::sync::{
    AtomicBitmask, AtomicFlag, ConsumerPerm, FirmwareSemaphore, NoSlowIo, OwnerCell, OwnerPerm,
    PackageMutex, ProducerPerm, SemaphoreWaitOutcome, Seqlock, SharedWriter, SpscPushError,
    SpscQueue, WriterPerm,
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

    const fn pack(self) -> [u32; 2] {
        [self.left, self.right]
    }

    const fn unpack(words: [u32; 2]) -> Self {
        let [left, right] = words;
        Self { left, right }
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
    assert_send_sync::<Seqlock<[u32; 2], SnapshotTag>>();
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
    let (seqlock, mut writer) =
        Seqlock::<[u32; 2], SnapshotTag>::new_pair(Snapshot::from_id(7).pack());
    assert_eq!(seqlock.sequence(), 0);
    assert_eq!(
        seqlock.try_read().map(Snapshot::unpack),
        Some(Snapshot::from_id(7))
    );
    assert_eq!(
        seqlock.read().map(Snapshot::unpack),
        Some(Snapshot::from_id(7))
    );

    seqlock.write(&mut writer, Snapshot::from_id(42).pack());
    assert_eq!(seqlock.sequence(), 2);
    assert_eq!(seqlock.sequence() % 2, 0);
    assert_eq!(
        seqlock.try_read().map(Snapshot::unpack),
        Some(Snapshot::from_id(42))
    );
    assert_eq!(
        seqlock.read().map(Snapshot::unpack),
        Some(Snapshot::from_id(42))
    );

    seqlock.write(&mut writer, Snapshot::from_id(u32::MAX).pack());
    assert_eq!(seqlock.sequence(), 4);
    assert_eq!(
        seqlock.read().map(Snapshot::unpack),
        Some(Snapshot::from_id(u32::MAX))
    );
}

#[test]
fn seqlock_preserves_snapshot_consistency_under_concurrent_writes() {
    const WRITES: u32 = 2_000;

    let (seqlock, mut writer) =
        Seqlock::<[u32; 2], SnapshotTag>::new_pair(Snapshot::from_id(0).pack());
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
            if let Some(words) = reader_lock.try_read() {
                let snapshot = Snapshot::unpack(words);
                assert_eq!(snapshot.left, snapshot.right);
                saw_snapshot = true;
            }
            if let Some(words) = reader_lock.read() {
                let snapshot = Snapshot::unpack(words);
                assert_eq!(snapshot.left, snapshot.right);
                saw_snapshot = true;
            }
        }
        let final_snapshot = Snapshot::unpack(reader_lock.read().expect("final snapshot readable"));
        assert_eq!(final_snapshot, Snapshot::from_id(WRITES));
        assert!(saw_snapshot);
    });

    barrier.wait();
    for id in 1..=WRITES {
        seqlock.write(&mut writer, Snapshot::from_id(id).pack());
    }
    done.store(true, Ordering::Release);
    reader.join().expect("reader thread joined");

    assert_eq!(seqlock.sequence(), WRITES * 2);
    assert_eq!(
        seqlock.read().map(Snapshot::unpack),
        Some(Snapshot::from_id(WRITES))
    );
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

#[cfg(feature = "macros")]
#[forbid(unsafe_code)]
mod derived_seqlock_tests {
    use core::num::NonZeroU16;
    use core::sync::atomic::{AtomicBool, Ordering};
    use std::sync::{Arc, Barrier};
    use std::thread;

    use vescpkg_rs::{
        Angle, BatteryCellCount, BmsSample, BmsTemperature, Current, DirectionalCurrentLimits,
        DutyCycle, DutyCycleLimit, ElectricalSpeed, FirmwareFaultRecord, FirmwareFaultWireCode,
        MotorCurrent, MotorCurrentLimit, MotorTorqueConstant, Seqlock, SeqlockField, SharedWriter,
        SystemInstant, Temperature, TemperatureLimitStart, TickDuration, VescSeconds, Voltage,
        WireByte,
    };

    #[derive(Debug, Default, Clone, Copy, PartialEq, Eq, SeqlockField)]
    enum DriveState {
        Idle,
        #[default]
        Ready,
        Running,
        Fault,
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq, SeqlockField)]
    enum SingleVariant {
        Only,
    }

    #[derive(Debug, Default, Clone, Copy, PartialEq, Eq, SeqlockField)]
    struct UnitMarker;

    #[derive(Debug, Default, Clone, Copy, PartialEq, SeqlockField)]
    struct NewtypeAngle(Angle);

    #[derive(Debug, Default, Clone, Copy, PartialEq, Eq, SeqlockField)]
    struct PairTuple(u8, u32);

    #[derive(Debug, Default, Clone, Copy, PartialEq, SeqlockField)]
    struct PaddedTelemetry {
        flag: bool,
        seq: u32,
        state: DriveState,
        sample_ns: u64,
        ratio: f64,
        nested: NewtypeAngle,
        pair: PairTuple,
        marker: UnitMarker,
        optional_code: Option<u16>,
        values: [i16; 3],
    }

    impl PaddedTelemetry {
        fn from_id(id: u32) -> Self {
            let state = match id % 4 {
                0 => DriveState::Idle,
                1 => DriveState::Ready,
                2 => DriveState::Running,
                _ => DriveState::Fault,
            };
            let seq_i16 = i16::try_from(id % 1000).expect("fits in i16");
            Self {
                flag: id.is_multiple_of(2),
                seq: id,
                state,
                sample_ns: u64::from(id) * 1000 + u64::from(!id),
                ratio: f64::from(id) * 0.25,
                nested: NewtypeAngle(Angle::from_degrees(f32::from(seq_i16))),
                pair: PairTuple(u8::try_from(id & 0xff).expect("masked byte"), !id),
                marker: UnitMarker,
                optional_code: id
                    .is_multiple_of(3)
                    .then_some(u16::try_from(id & 0xffff).expect("masked")),
                values: [seq_i16, -seq_i16, seq_i16.saturating_mul(2)],
            }
        }

        fn check_invariants(self) {
            let expected = Self::from_id(self.seq);
            assert_eq!(self, expected);
        }
    }

    #[derive(Debug, Clone, Copy, PartialEq, Eq, SeqlockField)]
    struct GenericSample<T: Copy> {
        id: u32,
        payload: T,
    }

    #[test]
    fn derive_seqlock_field_covers_padding_enums_option_arrays_and_generics() {
        let initial = PaddedTelemetry::from_id(0);
        let (lock, mut perm) = Seqlock::<PaddedTelemetry>::new_pair(initial);
        assert_eq!(lock.read(), Some(initial));

        for id in [1_u32, 2, 3, 42, 777] {
            let next = PaddedTelemetry::from_id(id);
            lock.write(&mut perm, next);
            assert_eq!(lock.read(), Some(next));
        }

        let (single, mut single_perm) = Seqlock::<SingleVariant>::new_pair(SingleVariant::Only);
        single.write(&mut single_perm, SingleVariant::Only);
        assert_eq!(single.read(), Some(SingleVariant::Only));

        let (generic, mut generic_perm) =
            Seqlock::<GenericSample<Option<u64>>, SharedWriter>::new_pair(GenericSample {
                id: 5,
                payload: Some(99),
            });
        generic.write_shared(GenericSample {
            id: 6,
            payload: None,
        });
        assert_eq!(
            generic.read(),
            Some(GenericSample {
                id: 6,
                payload: None,
            })
        );
        generic.write(
            &mut generic_perm,
            GenericSample {
                id: 7,
                payload: Some(123),
            },
        );
        assert_eq!(
            generic.read(),
            Some(GenericSample {
                id: 7,
                payload: Some(123),
            })
        );
    }

    #[test]
    fn sdk_unit_and_value_types_round_trip_in_seqlock() {
        #[derive(Debug, Clone, Copy, PartialEq, SeqlockField)]
        struct UnitBundle {
            voltage: Voltage,
            current: Current,
            motor_current: MotorCurrent,
            duty: DutyCycle,
            duty_limit: DutyCycleLimit,
            erpm: ElectricalSpeed,
            temp: Temperature,
            temp_limit: TemperatureLimitStart,
            ticks: TickDuration,
            instant: SystemInstant,
            seconds: VescSeconds,
            cells: BatteryCellCount,
            kt: MotorTorqueConstant,
            wire: WireByte,
            limits: DirectionalCurrentLimits<MotorCurrentLimit>,
            bms: BmsSample,
            fault: FirmwareFaultRecord,
        }

        let sample = UnitBundle {
            voltage: Voltage::from_volts(50.4),
            current: Current::from_amps(12.5),
            motor_current: MotorCurrent::from_amps(-30.0),
            duty: DutyCycle::clamped(0.75),
            duty_limit: DutyCycleLimit::clamped(0.95),
            erpm: ElectricalSpeed::from_revolutions_per_minute(12_000.0),
            temp: Temperature::from_degrees_celsius(45.5),
            temp_limit: TemperatureLimitStart::from_degrees_celsius(85.0),
            ticks: TickDuration::from_ticks(1234),
            instant: SystemInstant::from_ticks(5678),
            seconds: VescSeconds::from_seconds(1.25),
            cells: BatteryCellCount::new(NonZeroU16::new(16).expect("nonzero")),
            kt: MotorTorqueConstant::try_from_newton_meters_per_amp(0.45).expect("positive"),
            wire: WireByte::new(0xab),
            limits: DirectionalCurrentLimits::new(
                MotorCurrentLimit::from_amps(60.0),
                MotorCurrentLimit::from_amps(40.0),
            ),
            bms: BmsSample::new(
                Voltage::from_volts(3.7),
                Voltage::from_volts(3.8),
                BmsTemperature::from_degrees_celsius(22),
                BmsTemperature::from_degrees_celsius(28),
                BmsTemperature::from_degrees_celsius(31),
                VescSeconds::from_seconds(0.1),
            ),
            fault: FirmwareFaultRecord {
                timestamp: SystemInstant::from_ticks(999),
                id: 1,
                active: true,
                code: FirmwareFaultWireCode::from_wire_code(7),
            },
        };

        let (lock, _perm) = Seqlock::<UnitBundle>::new_pair(sample);
        assert_eq!(lock.read(), Some(sample));
    }

    #[test]
    fn derived_padded_struct_is_consistent_under_concurrent_writes() {
        const WRITES: u32 = 4_000;

        let (lock, mut perm) = Seqlock::<PaddedTelemetry>::new_pair(PaddedTelemetry::from_id(0));
        let lock = Arc::new(lock);
        let done = Arc::new(AtomicBool::new(false));
        let barrier = Arc::new(Barrier::new(3));

        let readers: Vec<_> = (0..2)
            .map(|_| {
                let lock = Arc::clone(&lock);
                let done = Arc::clone(&done);
                let barrier = Arc::clone(&barrier);
                thread::spawn(move || {
                    barrier.wait();
                    while !done.load(Ordering::Acquire) {
                        if let Some(snap) = lock.try_read() {
                            snap.check_invariants();
                        }
                    }
                    let final_snap = lock.read().expect("final snapshot readable");
                    assert_eq!(final_snap, PaddedTelemetry::from_id(WRITES));
                })
            })
            .collect();

        barrier.wait();
        for id in 1..=WRITES {
            lock.write(&mut perm, PaddedTelemetry::from_id(id));
        }
        done.store(true, Ordering::Release);

        for reader in readers {
            reader.join().expect("reader thread joined");
        }
    }

    #[cfg(feature = "in-place-init")]
    #[test]
    fn derive_seqlock_default_init_works_without_unsafe() {
        #[derive(Debug, Default, Clone, Copy, PartialEq, Eq, SeqlockField)]
        #[seqlock(default_init)]
        enum DefaultMode {
            Off,
            #[default]
            Standby,
            Active,
        }

        #[derive(Debug, Default, Clone, Copy, PartialEq, SeqlockField)]
        #[seqlock(default_init)]
        struct DefaultConfig {
            mode: DefaultMode,
            enabled: bool,
            counts: [u32; 4],
            voltage: Voltage,
            extra: Option<u64>,
        }

        let (init, mut perm) = Seqlock::<DefaultConfig>::init_in_place_default();
        let _ = (init, &mut perm);

        let (lock, mut lock_perm) = Seqlock::<DefaultConfig>::new_pair(DefaultConfig::default());
        assert_eq!(lock.read().map(|c| c.mode), Some(DefaultMode::Standby));
        lock.write(
            &mut lock_perm,
            DefaultConfig {
                mode: DefaultMode::Active,
                enabled: true,
                counts: [1, 2, 3, 4],
                voltage: Voltage::from_volts(48.0),
                extra: Some(42),
            },
        );
        assert_eq!(lock.read().map(|c| c.extra), Some(Some(42)));
    }
}

#[cfg(all(feature = "macros", feature = "in-place-init"))]
#[test]
fn derive_seqlock_default_init_executes_in_place_for_large_arrays_and_enums() {
    use vescpkg_rs::pin_init::Init as _;
    use vescpkg_rs::{SeqlockField, Voltage};

    #[derive(Debug, Default, Clone, Copy, PartialEq, Eq, SeqlockField)]
    #[seqlock(default_init)]
    enum DefaultMode {
        Off,
        #[default]
        Standby,
        Active,
    }

    #[derive(Debug, Clone, Copy, PartialEq, SeqlockField)]
    #[seqlock(default_init)]
    struct LargeConfig {
        mode: DefaultMode,
        enabled: bool,
        words: [u32; 64],
        voltage: Voltage,
        extra: Option<u64>,
    }

    let (init, mut perm) = Seqlock::<LargeConfig>::init_in_place_default();
    let mut storage = core::mem::MaybeUninit::uninit();
    // SAFETY: `storage` is exclusively owned, valid for `Seqlock<LargeConfig>`,
    // and `__init` is infallible so `storage` is initialized on return.
    let lock = unsafe {
        let _ok = init.__init(vescpkg_rs::pin_init::PinUninit::new(&mut storage));
        storage.assume_init_ref()
    };

    let initial = lock.read().expect("initial snapshot readable");
    assert_eq!(initial.mode, DefaultMode::Standby);
    assert!(!initial.enabled);
    assert_eq!(initial.words, [0; 64]);
    assert_eq!(initial.voltage, Voltage::ZERO);
    assert_eq!(initial.extra, None);

    let mut updated = initial;
    updated.mode = DefaultMode::Active;
    updated.enabled = true;
    updated.words[63] = 0xdead_beef;
    updated.extra = Some(99);
    lock.write(&mut perm, updated);
    assert_eq!(lock.read(), Some(updated));
}

#[test]
fn package_mutex_try_with_lock_handles_contention_and_unwind() {
    const THREADS: usize = 4;
    const TARGET_PER_THREAD: u32 = 200;

    let mutex = Arc::new(PackageMutex::new(0_u32));
    let barrier = Arc::new(Barrier::new(THREADS));
    let mut handles = Vec::new();
    for id in 0..THREADS {
        let mutex = Arc::clone(&mutex);
        let barrier = Arc::clone(&barrier);
        handles.push(thread::spawn(move || {
            let mut token = NoSlowIo::new_for_test();
            barrier.wait();
            let mut completed = 0_u32;
            while completed < TARGET_PER_THREAD {
                if id % 2 == 0 {
                    if mutex
                        .try_with_lock(&mut token, |counter| {
                            *counter += 1;
                        })
                        .is_some()
                    {
                        completed += 1;
                    } else {
                        thread::yield_now();
                    }
                } else {
                    mutex.with_lock(&mut token, |counter| {
                        *counter += 1;
                    });
                    completed += 1;
                }
            }
        }));
    }
    for handle in handles {
        handle.join().expect("mutex stress thread joined");
    }

    let mut token = NoSlowIo::new_for_test();
    assert_eq!(
        mutex.with_lock(&mut token, |counter| *counter),
        u32::try_from(THREADS).expect("fits") * TARGET_PER_THREAD
    );

    let panicked = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let _ = mutex.try_with_lock(&mut token, |counter| {
            *counter += 7;
            panic!("intentional unwind in try_with_lock");
        });
    }));
    assert!(panicked.is_err());
    assert_eq!(
        mutex.try_with_lock(&mut token, |counter| *counter),
        Some(u32::try_from(THREADS).expect("fits") * TARGET_PER_THREAD + 7)
    );
}

#[test]
fn owner_cell_enforces_exclusive_borrows_under_crossed_tag_contention_and_unwind() {
    struct SharedTag;

    let (cell, mut perm_a) = OwnerCell::<u32, SharedTag>::new_pair(0);
    let (_other, mut perm_b) = OwnerCell::<u32, SharedTag>::new_pair(0);
    assert_eq!(size_of::<OwnerPerm<SharedTag>>(), 0);

    let cell = Arc::new(cell);
    let start = Arc::new(Barrier::new(2));
    let entered = Arc::new(AtomicBool::new(false));
    let release = Arc::new(AtomicBool::new(false));

    let holder_cell = Arc::clone(&cell);
    let holder_start = Arc::clone(&start);
    let holder_entered = Arc::clone(&entered);
    let holder_release = Arc::clone(&release);
    let holder = thread::spawn(move || {
        holder_start.wait();
        let outcome = holder_cell.with_mut(&mut perm_a, |value| {
            *value += 1;
            holder_entered.store(true, Ordering::Release);
            while !holder_release.load(Ordering::Acquire) {
                thread::yield_now();
            }
            *value
        });
        assert_eq!(outcome, Some(1));
    });

    start.wait();
    while !entered.load(Ordering::Acquire) {
        thread::yield_now();
    }
    assert_eq!(cell.with_mut(&mut perm_b, |value| *value), None);
    release.store(true, Ordering::Release);
    holder.join().expect("holder thread joined");

    let panicked = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let _ = cell.with_mut(&mut perm_b, |value| {
            *value += 10;
            panic!("intentional owner_cell unwind");
        });
    }));
    assert!(panicked.is_err());
    assert_eq!(cell.with_mut(&mut perm_b, |value| *value), Some(11));
}

#[test]
fn seqlock_shared_writer_serializes_monotonic_generation_under_concurrent_readers() {
    use core::sync::atomic::AtomicU32;

    const WRITERS: usize = 4;
    const WRITES_PER_THREAD: u32 = 250;

    let (lock, _) = Seqlock::<[u32; 2], SharedWriter>::new_pair([0, 0]);
    let lock = Arc::new(lock);
    let next_gen = Arc::new(AtomicU32::new(0));
    let done = Arc::new(AtomicBool::new(false));
    let barrier = Arc::new(Barrier::new(WRITERS + 2));

    let readers: Vec<_> = (0..2)
        .map(|_| {
            let lock = Arc::clone(&lock);
            let done = Arc::clone(&done);
            let barrier = Arc::clone(&barrier);
            thread::spawn(move || {
                barrier.wait();
                let mut prev = 0_u32;
                while !done.load(Ordering::Acquire) {
                    if let Some([generation, checksum]) = lock.try_read() {
                        assert_eq!(checksum, generation.wrapping_mul(7));
                        assert!(
                            generation >= prev,
                            "generation regressed: {generation} < {prev}"
                        );
                        prev = generation;
                    }
                }
                let [final_gen, final_checksum] = lock.read().expect("final shared snapshot");
                assert_eq!(final_checksum, final_gen.wrapping_mul(7));
                assert_eq!(
                    final_gen,
                    u32::try_from(WRITERS).expect("fits") * WRITES_PER_THREAD
                );
            })
        })
        .collect();

    let writers: Vec<_> = (0..WRITERS)
        .map(|_| {
            let lock = Arc::clone(&lock);
            let next_gen = Arc::clone(&next_gen);
            let barrier = Arc::clone(&barrier);
            thread::spawn(move || {
                barrier.wait();
                for _ in 0..WRITES_PER_THREAD {
                    lock.with_shared_writer(|writer| {
                        let generation = next_gen.fetch_add(1, Ordering::Relaxed) + 1;
                        writer.write_ref(&[generation, generation.wrapping_mul(7)]);
                    });
                }
            })
        })
        .collect();

    for writer in writers {
        writer.join().expect("shared writer joined");
    }
    done.store(true, Ordering::Release);
    for reader in readers {
        reader.join().expect("reader joined");
    }
}

#[test]
fn spsc_queue_crossed_tag_contention_never_loses_or_duplicates_items() {
    const PER_PRODUCER: u32 = 250;

    let (queue, tx_a, rx_a) = SpscQueue::<u32, 16, ProducerTag, ConsumerTag>::new_parts();
    let (_other, tx_b, rx_b) = SpscQueue::<u32, 16, ProducerTag, ConsumerTag>::new_parts();
    let queue = Arc::new(queue);
    let start = Arc::new(Barrier::new(4));

    let spawn_producer = |base: u32, mut tx: ProducerPerm<ProducerTag>| {
        let queue = Arc::clone(&queue);
        let start = Arc::clone(&start);
        thread::spawn(move || {
            start.wait();
            for offset in 0..PER_PRODUCER {
                let mut item = base + offset;
                loop {
                    match queue.push(&mut tx, item) {
                        Ok(()) => break,
                        Err(SpscPushError::Full(v) | SpscPushError::Contended(v)) => {
                            item = v;
                            thread::yield_now();
                        }
                    }
                }
            }
        })
    };

    let total = usize::try_from(PER_PRODUCER * 2).expect("fits");
    let popped = Arc::new(AtomicUsize::new(0));
    let spawn_consumer = |mut rx: ConsumerPerm<ConsumerTag>| {
        let queue = Arc::clone(&queue);
        let start = Arc::clone(&start);
        let popped = Arc::clone(&popped);
        thread::spawn(move || {
            start.wait();
            let mut seen = Vec::new();
            while popped.load(Ordering::Acquire) < total {
                if let Some(value) = queue.pop(&mut rx) {
                    seen.push(value);
                    popped.fetch_add(1, Ordering::AcqRel);
                } else {
                    thread::yield_now();
                }
            }
            seen
        })
    };

    let p1 = spawn_producer(0, tx_a);
    let p2 = spawn_producer(PER_PRODUCER, tx_b);
    let c1 = spawn_consumer(rx_a);
    let c2 = spawn_consumer(rx_b);

    p1.join().expect("producer 1 joined");
    p2.join().expect("producer 2 joined");
    let mut all = c1.join().expect("consumer 1 joined");
    all.extend(c2.join().expect("consumer 2 joined"));
    all.sort_unstable();
    let expected: Vec<u32> = (0..(PER_PRODUCER * 2)).collect();
    assert_eq!(all, expected);
    assert!(queue.is_empty());
}

#[cfg(feature = "in-place-init")]
#[test]
fn in_place_init_sync_primitives_execute_via_pin_with() {
    use pin_init::PtrPinWith;

    let (cell_init, mut owner_perm) = OwnerCell::<[u32; 8], SnapshotTag>::init_in_place([3; 8]);
    let cell = Box::pin_with(cell_init).expect("infallible OwnerCell init");
    assert_eq!(
        cell.as_ref().get_ref().with_mut(&mut owner_perm, |arr| {
            arr[7] = 99;
            arr[0] + arr[7]
        }),
        Some(102)
    );

    let (zeroed_init, mut zeroed_perm) = Seqlock::<[u32; 4], SnapshotTag>::init_in_place_zeroed();
    let zeroed = Box::pin_with(zeroed_init).expect("infallible zeroed seqlock init");
    assert_eq!(zeroed.read(), Some([0; 4]));
    zeroed.write(&mut zeroed_perm, [1, 2, 3, 4]);
    assert_eq!(zeroed.read(), Some([1, 2, 3, 4]));

    let (unwritten_init, mut unwritten_perm) =
        Seqlock::<u32, SnapshotTag>::init_in_place_unwritten();
    let unwritten = Box::pin_with(unwritten_init).expect("infallible unwritten seqlock init");
    assert_eq!(unwritten.sequence(), 1);
    assert_eq!(unwritten.try_read(), None);
    unwritten.write(&mut unwritten_perm, 77);
    assert_eq!(unwritten.read(), Some(77));

    let shared_unwritten =
        Box::pin_with(Seqlock::<u32, SharedWriter>::init_in_place_unwritten_shared())
            .expect("infallible shared unwritten seqlock init");
    assert_eq!(shared_unwritten.try_read(), None);
    shared_unwritten.with_shared_writer(|w| w.write_ref(&88));
    assert_eq!(shared_unwritten.read(), Some(88));

    let mut captured_perm = None;
    let on_perm_init = Seqlock::<u32, SnapshotTag>::init_in_place_unwritten_on_perm(|perm| {
        captured_perm = Some(perm);
    });
    let on_perm = Box::pin_with(on_perm_init).expect("infallible on-perm seqlock init");
    assert_eq!(on_perm.try_read(), None);
    let mut perm = captured_perm.expect("perm captured");
    on_perm.write(&mut perm, 55);
    assert_eq!(on_perm.read(), Some(55));

    let (queue_init, mut tx, mut rx) =
        SpscQueue::<u32, 4, ProducerTag, ConsumerTag>::init_in_place();
    let queue = Box::pin_with(queue_init).expect("infallible SpscQueue init");
    assert_eq!(queue.push(&mut tx, 11), Ok(()));
    assert_eq!(queue.pop(&mut rx), Some(11));
}
