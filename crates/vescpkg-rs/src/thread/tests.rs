use super::{
    Firmware, ThreadGroup, ThreadName, ThreadWorkingAreaSize, ThreadWorkingAreaSizeError, Worker,
};
use crate::thread::test_support::FakeThreadBindings;
use crate::types::ThreadPriority;
use core::ffi::c_void;
use core::time::Duration;

struct Shared;
struct CapabilitySeed;
struct ValueSeed(u32);

struct CapabilityWorker;

impl Worker<Shared> for CapabilityWorker {
    type Seed = CapabilitySeed;

    fn start(
        _shared: &Shared,
        _seed: Self::Seed,
        _fw: &Firmware,
        _io: &mut crate::FirmwareEffects,
    ) -> Option<Self> {
        Some(Self)
    }

    fn step(
        &mut self,
        _shared: &Shared,
        _fw: &Firmware,
        _io: &mut crate::FirmwareEffects,
    ) -> Option<Duration> {
        None
    }
}

struct ValueWorker(u32);

impl Worker<Shared> for ValueWorker {
    type Seed = ValueSeed;

    fn start(
        _shared: &Shared,
        seed: Self::Seed,
        _fw: &Firmware,
        _io: &mut crate::FirmwareEffects,
    ) -> Option<Self> {
        Some(Self(seed.0))
    }

    fn step(
        &mut self,
        _shared: &Shared,
        _fw: &Firmware,
        _io: &mut crate::FirmwareEffects,
    ) -> Option<Duration> {
        self.0 = self.0.saturating_add(1);
        Some(Duration::ZERO)
    }
}

#[test]
fn worker_seeds_support_zero_sized_capabilities_and_owned_values() {
    assert_eq!(core::mem::size_of::<CapabilitySeed>(), 0);
    assert!(core::mem::size_of::<ValueSeed>() > 0);

    let fw = Firmware::from_gpio_leases(None);
    let mut io = crate::FirmwareEffects::new_for_test();
    let shared = Shared;
    assert!(CapabilityWorker::start(&shared, CapabilitySeed, &fw, &mut io).is_some());
    assert_eq!(
        ValueWorker::start(&shared, ValueSeed(37), &fw, &mut io).map(|w| w.0),
        Some(37)
    );
}

#[test]
fn worker_initial_sleep_defaults_to_zero_and_steps_can_clamp_to_tick() {
    let fw = Firmware::from_gpio_leases(None);
    let mut io = crate::FirmwareEffects::new_for_test();
    let shared = Shared;
    let mut worker = ValueWorker::start(&shared, ValueSeed(10), &fw, &mut io)
        .expect("worker starts with a value seed");

    assert_eq!(worker.initial_sleep(), Duration::ZERO);
    assert_eq!(worker.step(&shared, &fw, &mut io), Some(Duration::ZERO));
    assert_eq!(worker.0, 11);
    assert_eq!(super::MIN_WORKER_SLEEP, crate::TickDuration::RESOLUTION);
}

#[test]
fn thread_working_area_validates_chibios_sizes() {
    const MIN_SIZE: ThreadWorkingAreaSize = ThreadWorkingAreaSize::new_const(416);
    assert_eq!(MIN_SIZE.usable_stack_bytes(), 0);
    assert_eq!(
        ThreadWorkingAreaSize::try_from_bytes(1_536)
            .unwrap()
            .usable_stack_bytes(),
        1_120
    );
    assert_eq!(
        ThreadWorkingAreaSize::try_from_bytes(408),
        Err(ThreadWorkingAreaSizeError::TooSmall)
    );
    assert_eq!(
        ThreadWorkingAreaSize::try_from_bytes(420),
        Err(ThreadWorkingAreaSizeError::Misaligned)
    );
}

#[test]
fn thread_group_is_fixed_capacity_and_tracks_its_handles() {
    let mut group = ThreadGroup::new();
    assert!(group.is_empty());
    assert_eq!(group.len(), 0);

    for address in 1..=super::MAX_PACKAGE_THREADS {
        // SAFETY: each non-null value is used only as an opaque test handle.
        let handle = unsafe {
            super::ThreadHandle::from_firmware(core::ptr::without_provenance_mut::<c_void>(address))
        }
        .expect("non-null handle");
        assert!(group.push(handle));
    }
    assert_eq!(group.len(), super::MAX_PACKAGE_THREADS);
    assert!(!group.is_empty());

    // SAFETY: this non-null value is used only as an opaque test handle.
    let overflow = unsafe {
        super::ThreadHandle::from_firmware(core::ptr::without_provenance_mut::<c_void>(99))
    }
    .expect("non-null handle");
    assert!(!group.push(overflow));
}

#[test]
fn thread_group_terminates_handles_in_reverse_order() {
    let mut group = ThreadGroup::new();
    for address in [0x1000, 0x2000] {
        // SAFETY: each non-null value is used only as an opaque test handle.
        let handle = unsafe {
            super::ThreadHandle::from_firmware(core::ptr::without_provenance_mut::<c_void>(address))
        }
        .expect("non-null handle");
        assert!(group.push(handle));
    }

    let bindings = FakeThreadBindings::new();
    group.terminate_reverse(&super::ThreadApi::new(&bindings));
    assert_eq!(bindings.terminate_calls.get(), 2);
    assert_eq!(bindings.terminated_threads.get()[..2], [0x2000, 0x1000]);
}

#[test]
fn thread_name_exposes_text_without_abi_terminator() {
    let name = crate::thread_name!("Float Out Boy Main");
    assert_eq!(name.as_str(), "Float Out Boy Main");
    assert!(ThreadName::__from_terminated("thread\0").is_some());
    assert!(ThreadName::__from_terminated("thread").is_none());
    assert!(ThreadName::__from_terminated("bad\0name\0").is_none());
}

#[test]
fn thread_api_spawns_named_entries_and_forwards_priority() {
    unsafe extern "C" fn entry(_arg: *mut c_void) {}

    let bindings = FakeThreadBindings::new().with_priority_result(false);
    let threads = super::ThreadApi::new(&bindings);
    let name = crate::thread_name!("worker");
    let handle = threads
        .spawn(entry, 1_536, name, core::ptr::null_mut())
        .expect("fake binding returns a live handle");

    assert_eq!(bindings.spawn_calls.get(), 1);
    assert_eq!(bindings.spawn_stacks.get()[0], 1_536);
    assert_eq!(bindings.spawn_args.get()[0], 0);
    assert_ne!(bindings.spawn_entries.get()[0], 0);
    assert_eq!(bindings.spawn_names.get()[0], name.as_cstr().as_ptr());
    assert_eq!(handle.as_ptr(), core::ptr::without_provenance_mut(1));
    let priority = ThreadPriority::try_new(5).expect("priority is in the ABI range");
    assert_eq!(
        threads.set_priority(priority),
        Err(super::ThreadError::PriorityUnsupported)
    );
    assert_eq!(bindings.priority_calls.get(), 1);

    let terminating = FakeThreadBindings::new().with_termination_after_checks(1);
    assert!(super::ThreadApi::new(&terminating).should_terminate());
    assert_eq!(terminating.should_terminate_calls.get(), 1);

    let sleeping = FakeThreadBindings::new();
    super::ThreadApi::new(&sleeping).sleep_for(Duration::from_micros(1));
    assert_eq!(sleeping.sleep_calls.get(), 1);
    assert_eq!(sleeping.sleep_micros.get()[0], 1);
}
