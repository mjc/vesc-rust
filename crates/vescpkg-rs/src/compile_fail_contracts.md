
# Compile-time contracts

These examples protect API boundaries that ordinary runtime tests cannot
exercise. Each block checks one invariant so one remaining compiler error
cannot hide a regression in another.

Custom EEPROM access requires an SDK-issued firmware-effect phase:

```compile_fail
use vescpkg_rs::{CustomEeprom, EepromWordOffset};

fn read_without_effects(eeprom: CustomEeprom) {
    let offset = EepromWordOffset::from_index(0);
    let _ = eeprom.with_effects().read(offset);
}
```

Unchecked capability handles cannot be forged directly outside SDK entrypoints:

```compile_fail
let _ = vescpkg_rs::CustomEeprom::new();
```

```compile_fail
let _ = vescpkg_rs::Nvm::new();
```

Firmware-setting mutation requires an SDK-issued firmware-effect phase:

```compile_fail
use vescpkg_rs::{FirmwareFloatSetting, FirmwareSettings};

fn write_without_effects(settings: FirmwareSettings) {
    let _ = settings.set_float(FirmwareFloatSetting::MotorCurrentMax, 1.0);
}
```

Firmware log transport requires an SDK-issued firmware-effect phase:

```compile_fail
let log = vescpkg_rs::FirmwareLog::<8>::new();
let _ = log.flush();
```

A zero-capacity firmware log is rejected at compile time because it cannot hold a NUL terminator:

```compile_fail
let _ = vescpkg_rs::FirmwareLog::<0>::new();
```

Reading a `LispBM` byte array as a C string requires `unsafe`:

```compile_fail
let value = vescpkg_rs::LispValue::nil();
let _ = value.with_str(|text| text.len());
```

Firmware-effect permission cannot be constructed by package code:

```compile_fail
let _ = vescpkg_rs::FirmwareEffects { _private: () };
```

```compile_fail
let _ = vescpkg_rs::FirmwareEffects::new();
```

```compile_fail
let _ = vescpkg_rs::sync::NoSlowIo::new();
```

```compile_fail
let _ = vescpkg_rs::sync::NoSlowIo { _private: () };
```

Macro implementation traits are not available at the package-author root:

```compile_fail
use vescpkg_rs::PackageAppDataCallback;
```

Direct app-data transport is not available to package code:

```compile_fail
use vescpkg_rs::FirmwareAppData;
```

```compile_fail
use vescpkg_rs::AppDataSendError;
```

```compile_fail
fn send_app_data(firmware: &vescpkg_rs::Firmware) {
    let _ = firmware.app_data();
}
```

App-data reply writers remain callback-scoped:

```compile_fail
let _ = vescpkg_rs::AppDataReply::new();
```

Macro implementation traits require an unsafe implementation:

```compile_fail
use vescpkg_rs::__macro_support::PackageAppDataCallback;

struct Callback;

impl PackageAppDataCallback for Callback {
    fn image_address() -> usize {
        0
    }
}
```

IMU acceleration and angular-rate vectors are not interchangeable:

```compile_fail
use vescpkg_rs::{
    AccelerationG, ImuAcceleration, ImuAccelerationX, ImuAccelerationY, ImuAccelerationZ,
    ImuAngularRate,
};

fn update_gyro(_: ImuAngularRate) {}

let accel = ImuAcceleration::from_axes(
    ImuAccelerationX::new(AccelerationG::from_g(0.0)),
    ImuAccelerationY::new(AccelerationG::from_g(0.0)),
    ImuAccelerationZ::new(AccelerationG::from_g(1.0)),
);
update_gyro(accel);
```

Legacy implementation details remain private:

```compile_fail
use vescpkg_rs::app_data_packet;
```

```compile_fail
use vescpkg_rs::bindings;
```

```compile_fail
use vescpkg_rs::encode_integer;
```

```compile_fail
use vescpkg_rs::ffi;
```

```compile_fail
use vescpkg_rs::PackageProgramAddress;
```

```compile_fail
use vescpkg_rs::ProtocolFrame;
```

```compile_fail
use vescpkg_rs::FirmwareThreadHandle;
```

```compile_fail
use vescpkg_rs::FirmwareThreadPair;
```

```compile_fail
use vescpkg_rs::FirmwareThreadPairSpec;
```

```compile_fail
use vescpkg_rs::FirmwareThreadSpec;
```

```compile_fail
use vescpkg_rs::ThreadGroup;
```

```compile_fail
use vescpkg_rs::ThreadHandle;
```

```compile_fail
use vescpkg_rs::WireCommand;
```

```compile_fail
use vescpkg_rs::WireVersion;
```

```compile_fail
use vescpkg_rs::LoaderInfo;
```

```compile_fail
let info: *mut vescpkg_rs::__macro_support::LoaderInfo = core::ptr::null_mut();
let _ = unsafe { vescpkg_rs::PackageStart::from_raw(info) };
```

Distinct motor semantics are not interchangeable:

```compile_fail
use vescpkg_rs::{Current, MotorCurrent, TotalMotorCurrent};

fn set_total_motor_current(_: TotalMotorCurrent) {}

set_total_motor_current(MotorCurrent::new(Current::from_amps(1.0)));
```

```compile_fail
use vescpkg_rs::{Current, InputCurrent, MotorCurrent};

fn set_input_current(_: InputCurrent) {}

set_input_current(MotorCurrent::new(Current::from_amps(1.0)));
```

```compile_fail
use vescpkg_rs::{Current, DCurrent, MotorCurrent};

fn set_d_current(_: DCurrent) {}

set_d_current(MotorCurrent::new(Current::from_amps(1.0)));
```

```compile_fail
use vescpkg_rs::{DutyCycle, SignedRatio};

fn set_duty_cycle(_: DutyCycle) {}

set_duty_cycle(SignedRatio::from_ratio_const(0.5));
```

```compile_fail
use vescpkg_rs::{BrakeCurrent, Current, MotorCurrent};

fn set_brake_current(_: BrakeCurrent) {}

set_brake_current(MotorCurrent::new(Current::from_amps(1.0)));
```

Non-zero firmware tokens do not implement `Default`:

```compile_fail
use vescpkg_rs::BaudRate;

fn requires_default<T: Default>() {}

requires_default::<BaudRate>();
```

```compile_fail
use vescpkg_rs::PacketLength;

fn requires_default<T: Default>() {}

requires_default::<PacketLength>();
```

Internal implementation modules are not public API:

```compile_fail
use vescpkg_rs::bindings;
```

```compile_fail
use vescpkg_rs::ffi;
```

```compile_fail
use vescpkg_rs::units;
```

Specialized subsystems and domain wrapper types stay out of `prelude`:

```compile_fail
use vescpkg_rs::prelude::BmsMonitor;
```

```compile_fail
use vescpkg_rs::prelude::MotorCurrent;
```

Controller duty cycle and generic PWM are not interchangeable:

```compile_fail
use vescpkg_rs::{DutyCycle, Pwm, SignedRatio};

fn set_pwm(_: Pwm) {}

let duty = DutyCycle::new(SignedRatio::from_ratio_const(-0.25));
set_pwm(duty);
```

Raw package-state borrowing remains macro-internal:

```compile_fail
let _ = unsafe { vescpkg_rs::firmware_package_state_mut!(u32, main) };
```

Raw package startup remains macro-internal:

```compile_fail
let _ = vescpkg_rs::__macro_support::__package_start_from_raw(core::ptr::null_mut());
```

Mechanical and electrical speed are not interchangeable:

```compile_fail
use vescpkg_rs::{ElectricalSpeed, MechanicalSpeed, Rpm};

fn set_electrical_speed(_: ElectricalSpeed) {}

let mechanical = MechanicalSpeed::new(Rpm::from_revolutions_per_minute(3000.0));
set_electrical_speed(mechanical);
```

GPIO reads and writes require an exclusive lease:

```compile_fail
use vescpkg_rs::{AnalogPin, DigitalOutputLevel, DigitalPin, Firmware};

fn direct_gpio(firmware: &Firmware) {
    let _ = firmware.gpio().read_analog(AnalogPin::ADC1);
    let _ = firmware.gpio().configure_output(DigitalPin::HW_1);
    let _ = firmware
        .gpio()
        .write(DigitalPin::HW_1, DigitalOutputLevel::High);
}
```

Capability handles and RAII guards cannot be constructed directly outside the SDK:

```compile_fail
let _ = vescpkg_rs::ShutdownInhibit;
```

```compile_fail
let _ = vescpkg_rs::FirmwareInputs;
```

```compile_fail
fn requires_default<T: Default>() {}
requires_default::<vescpkg_rs::FirmwareInputs>();
```

```compile_fail
let _ = vescpkg_rs::CanBus;
```

```compile_fail
let _ = vescpkg_rs::Uart;
```

```compile_fail
fn requires_default<T: Default>() {}
requires_default::<vescpkg_rs::Uart>();
```

```compile_fail
let _ = vescpkg_rs::FocAudio;
```

```compile_fail
fn requires_default<T: Default>() {}
requires_default::<vescpkg_rs::FocAudio>();
```

```compile_fail
let _ = vescpkg_rs::Gnss;
```

```compile_fail
fn requires_default<T: Default>() {}
requires_default::<vescpkg_rs::Gnss>();
```

```compile_fail
let _ = vescpkg_rs::Plot;
```

```compile_fail
fn requires_default<T: Default>() {}
requires_default::<vescpkg_rs::Plot>();
```

```compile_fail
fn uninitialized_plot_cannot_add_graph(mut plot: vescpkg_rs::Plot) {
    let _ = plot.add_graph(c"Pitch");
}
```

```compile_fail
fn initialized_plot_cannot_send_point_without_selecting_graph(
    mut plot: vescpkg_rs::InitializedPlot,
    point: vescpkg_rs::FinitePlotPoint,
) {
    let _ = plot.send_point(point);
}
```

```compile_fail
fn write_token_is_not_clone<T: Clone>() {}
write_token_is_not_clone::<vescpkg_rs::WriteToken>();
```

```compile_fail
fn read_token_is_not_clone<T: Clone>() {}
read_token_is_not_clone::<vescpkg_rs::ReadToken>();
```

```compile_fail
let _ = vescpkg_rs::AdvancedFoc;
```

```compile_fail
fn requires_default<T: Default>() {}
requires_default::<vescpkg_rs::AdvancedFoc>();
```

```compile_fail
let _ = vescpkg_rs::FirmwareSettings;
```

```compile_fail
let _ = vescpkg_rs::Commands;
```

```compile_fail
fn requires_default<T: Default>() {}
requires_default::<vescpkg_rs::Commands>();
```

```compile_fail
let _ = vescpkg_rs::Terminal;
```

```compile_fail
fn requires_default<T: Default>() {}
requires_default::<vescpkg_rs::Terminal>();
```

```compile_fail
let _ = vescpkg_rs::Firmware::new();
```

```compile_fail
fn requires_default<T: Default>() {}
requires_default::<vescpkg_rs::Firmware>();
```

```compile_fail
let _ = vescpkg_rs::FirmwareCapabilities::new(vescpkg_rs::VescIfPresence::empty());
```

FOC audio sample buffers and terminal metadata require `'static` storage:

```compile_fail
use vescpkg_rs::{AudioChannel, FocAudio};

fn local_table(audio: FocAudio, channel: AudioChannel) {
    let samples = [0.1_f32, 0.2_f32];
    let _ = audio.set_sample_table(channel, &samples);
}
```

```compile_fail
use vescpkg_rs::{FocAudio, SampleRate, Voltage};

fn local_samples(audio: FocAudio) {
    let samples = [1_i8, -2_i8, 3_i8];
    let _ = audio.play_samples(
        &samples,
        SampleRate::from_hertz(22_050.0),
        Voltage::from_volts(0.2),
    );
}
```

```compile_fail
use core::ffi::CStr;
use vescpkg_rs::{Terminal, TerminalArgs, TerminalHandler};

struct Handler;
impl TerminalHandler for Handler {
    fn run(_args: TerminalArgs<'_>) {}
}

fn local_metadata(terminal: Terminal) {
    let command = *b"cmd\0";
    let command = CStr::from_bytes_with_nul(&command).unwrap();
    let _ = terminal.register::<Handler>(command, c"help", c"args");
}
```

`PackageMutex`, `Seqlock`, `OwnerCell`, `SpscQueue`, and `FirmwareSemaphore` are `Send + Sync` when their contents allow it, while capability tokens are non-`Copy` single-owner handles:

```rust
use vescpkg_rs::sync::{
    FirmwareSemaphore, OwnerCell, OwnerPerm, PackageMutex, Seqlock, SharedWriter, SpscQueue,
};

struct WriterTag;
struct OwnerTag;
struct ProducerTag;
struct ConsumerTag;

fn requires_send_sync<T: Send + Sync>() {}

requires_send_sync::<PackageMutex<u32>>();
requires_send_sync::<FirmwareSemaphore>();
requires_send_sync::<Seqlock<u32, WriterTag>>();
requires_send_sync::<Seqlock<u32, SharedWriter>>();
requires_send_sync::<SharedWriter>();
requires_send_sync::<OwnerCell<u32, OwnerTag>>();
requires_send_sync::<OwnerPerm<OwnerTag>>();
requires_send_sync::<SpscQueue<u32, 4, ProducerTag, ConsumerTag>>();
```

```compile_fail
use std::rc::Rc;
use vescpkg_rs::sync::PackageMutex;

fn requires_send<T: Send>() {}

requires_send::<PackageMutex<Rc<u32>>>();
```

```compile_fail
use std::rc::Rc;
use vescpkg_rs::sync::PackageMutex;

fn requires_sync<T: Sync>() {}

requires_sync::<PackageMutex<Rc<u32>>>();
```

```compile_fail
fn requires_copy<T: Copy>() {}
requires_copy::<vescpkg_rs::sync::WriterPerm>();
```

```compile_fail
fn requires_copy<T: Copy>() {}
requires_copy::<vescpkg_rs::sync::ProducerPerm>();
```

```compile_fail
fn requires_copy<T: Copy>() {}
requires_copy::<vescpkg_rs::sync::ConsumerPerm>();
```

```compile_fail
fn requires_clone<T: Clone>() {}
requires_clone::<vescpkg_rs::sync::WriterPerm>();
```

```compile_fail
fn requires_clone<T: Clone>() {}
requires_clone::<vescpkg_rs::sync::ProducerPerm>();
```

```compile_fail
fn requires_clone<T: Clone>() {}
requires_clone::<vescpkg_rs::sync::ConsumerPerm>();
```

Slow blocking I/O (`eeprom`, `nvm`, `settings`) cannot be invoked while a `PackageMutex` is held:

```compile_fail
use vescpkg_rs::FirmwareEffects;
use vescpkg_rs::sync::PackageMutex;

fn eeprom_during_lock(mutex: &PackageMutex<u32>, io: &mut FirmwareEffects) {
    mutex.with_lock(io, |_| {
        let _ = io.eeprom();
    });
}
```

```compile_fail
use vescpkg_rs::FirmwareEffects;
use vescpkg_rs::sync::PackageMutex;

fn nvm_during_lock(mutex: &PackageMutex<u32>, io: &mut FirmwareEffects) {
    mutex.with_lock(io, |_| {
        let _ = io.nvm();
    });
}
```

```compile_fail
use vescpkg_rs::FirmwareEffects;
use vescpkg_rs::sync::PackageMutex;

fn settings_during_lock(mutex: &PackageMutex<u32>, io: &mut FirmwareEffects) {
    mutex.with_lock(io, |_| {
        let _ = io.settings();
    });
}
```

`SlowIo` is the public name of the same `FirmwareEffects` permission, so a `SlowIo` borrow cannot be used inside a `PackageMutex` critical section either:

```compile_fail
use vescpkg_rs::SlowIo;
use vescpkg_rs::sync::PackageMutex;

fn slow_io_during_lock(mutex: &PackageMutex<u32>, io: &mut SlowIo) {
    mutex.with_lock(io, |_| {
        let _ = io.nvm();
    });
}
```

A `PackageMutex` critical section cannot be nested inside another critical section using the same `FirmwareEffects` token:

```compile_fail
use vescpkg_rs::FirmwareEffects;
use vescpkg_rs::sync::PackageMutex;

fn nested_lock(
    outer: &PackageMutex<u32>,
    inner: &PackageMutex<u32>,
    io: &mut FirmwareEffects,
) {
    outer.with_lock(io, |_| {
        inner.with_lock(io, |_| ());
    });
}
```

A `NoSlowIo` token cannot be reused inside a nested `PackageMutex` critical section:

```compile_fail
use vescpkg_rs::sync::{NoSlowIo, PackageMutex};

fn nested_no_slow_io(
    outer: &PackageMutex<u32>,
    inner: &PackageMutex<u32>,
    token: &mut NoSlowIo,
) {
    outer.with_lock(token, |_| {
        inner.with_lock(token, |_| ());
    });
}
```

`CustomConfigHandler::set_config` receives a `NoSlowIo` token, so it cannot call slow blocking I/O such as `eeprom()`:

```compile_fail
use vescpkg_rs::sync::NoSlowIo;
use vescpkg_rs::{ConfigXml, CustomConfigHandler, Firmware};

struct SlowConfig;

impl CustomConfigHandler<()> for SlowConfig {
    const LEN: usize = 0;
    type Error = ();

    fn default_config() -> &'static [u8] {
        &[]
    }

    fn write_current_config(
        _shared: &(),
        _out: &mut [u8],
        _fw: &Firmware,
        _lock: &mut NoSlowIo,
    ) -> usize {
        0
    }

    fn set_config(
        _shared: &(),
        _bytes: &[u8],
        _fw: &Firmware,
        lock: &mut NoSlowIo,
    ) -> Result<(), Self::Error> {
        let _ = lock.eeprom();
        Ok(())
    }

    fn config_xml() -> ConfigXml<'static> {
        ConfigXml::new(&[])
    }
}
```

Lock tokens are single-owner capabilities, so neither `NoSlowIo` nor `FirmwareEffects` can be copied or cloned:

```compile_fail
fn requires_copy<T: Copy>() {}
requires_copy::<vescpkg_rs::sync::NoSlowIo>();
```

```compile_fail
fn requires_clone<T: Clone>() {}
requires_clone::<vescpkg_rs::sync::NoSlowIo>();
```

```compile_fail
fn requires_copy<T: Copy>() {}
requires_copy::<vescpkg_rs::FirmwareEffects>();
```

```compile_fail
fn requires_clone<T: Clone>() {}
requires_clone::<vescpkg_rs::FirmwareEffects>();
```

A `WriterPerm` only authorizes writes to its matching `Seqlock` tag:

```compile_fail
use vescpkg_rs::sync::{Seqlock, WriterPerm};

struct RightTag;
struct WrongTag;

fn wrong_writer(
    lock: &Seqlock<u32, RightTag>,
    perm: &mut WriterPerm<WrongTag>,
) {
    lock.write(perm, 1);
}
```

An `OwnerPerm` only authorizes access to its matching `OwnerCell` tag, and is neither `Copy` nor `Clone`:

```compile_fail
use vescpkg_rs::sync::{OwnerCell, OwnerPerm};

struct RightTag;
struct WrongTag;

fn wrong_owner(
    cell: &OwnerCell<u32, RightTag>,
    perm: &mut OwnerPerm<WrongTag>,
) {
    let _ = cell.with_mut(perm, |value| *value = 1);
}
```

```compile_fail
fn requires_copy<T: Copy>() {}
requires_copy::<vescpkg_rs::sync::OwnerPerm>();
```

```compile_fail
fn requires_clone<T: Clone>() {}
requires_clone::<vescpkg_rs::sync::OwnerPerm>();
```

`Seqlock` rejects types that do not implement `SeqlockField`:

```compile_fail
use vescpkg_rs::sync::Seqlock;

#[derive(Clone, Copy)]
struct NotAtomic {
    tag: u8,
    value: u32,
}

let _ = Seqlock::<NotAtomic>::new_pair(NotAtomic { tag: 1, value: 2 });
```

A `ProducerPerm` only authorizes pushes to its matching `SpscQueue` producer tag, and a `ConsumerPerm` only authorizes pops for its matching consumer tag:

```compile_fail
use vescpkg_rs::sync::{ProducerPerm, SpscQueue};

struct RightTag;
struct WrongTag;

fn wrong_producer(
    queue: &SpscQueue<u32, 4, RightTag, ()>,
    tx: &mut ProducerPerm<WrongTag>,
) {
    let _ = queue.push(tx, 1);
}
```

```compile_fail
use vescpkg_rs::sync::{ConsumerPerm, SpscQueue};

struct RightTag;
struct WrongTag;

fn wrong_consumer(
    queue: &SpscQueue<u32, 4, (), RightTag>,
    rx: &mut ConsumerPerm<WrongTag>,
) -> Option<u32> {
    queue.pop(rx)
}
```

A locked borrow cannot escape `PackageMutex::with_lock` or `try_with_lock`, and `try_with_lock` enforces the same slow-I/O and non-nesting rules:

```compile_fail
use vescpkg_rs::sync::{LockToken, PackageMutex};

fn escape_inner<'a>(
    mutex: &'a PackageMutex<u32>,
    token: &mut impl LockToken,
) -> &'a mut u32 {
    mutex.with_lock(token, |value| value)
}
```

```compile_fail
use vescpkg_rs::sync::{LockToken, PackageMutex};

fn escape_try_inner<'a>(
    mutex: &'a PackageMutex<u32>,
    token: &mut impl LockToken,
) -> Option<&'a mut u32> {
    mutex.try_with_lock(token, |value| value)
}
```

```compile_fail
use vescpkg_rs::FirmwareEffects;
use vescpkg_rs::sync::PackageMutex;

fn eeprom_during_try_lock(mutex: &PackageMutex<u32>, io: &mut FirmwareEffects) {
    let _ = mutex.try_with_lock(io, |_| {
        let _ = io.eeprom();
    });
}
```

```compile_fail
use vescpkg_rs::sync::{NoSlowIo, PackageMutex};

fn nested_try_lock(
    outer: &PackageMutex<u32>,
    inner: &PackageMutex<u32>,
    token: &mut NoSlowIo,
) {
    outer.with_lock(token, |_| {
        let _ = inner.try_with_lock(token, |_| ());
    });
}
```

Single-writer `Seqlock<T, CustomTag>` does not expose shared-writer methods, `SharedSeqlockWriter` cannot escape `with_shared_writer`, and `WriterPerm<Tag>` is invariant in `Tag`:

```compile_fail
use vescpkg_rs::sync::Seqlock;

struct CustomTag;

fn shared_write_on_single_writer(lock: &Seqlock<u32, CustomTag>) {
    lock.write_shared(1);
}
```

```compile_fail
use vescpkg_rs::sync::Seqlock;

struct CustomTag;

fn shared_writer_scope_on_single_writer(lock: &Seqlock<u32, CustomTag>) {
    lock.with_shared_writer(|writer| writer.write_ref(&1));
}
```

```compile_fail
use vescpkg_rs::sync::{Seqlock, SharedSeqlockWriter, SharedWriter};

fn escape_shared_writer<'a>(
    lock: &'a Seqlock<u32, SharedWriter>,
) -> &'a mut SharedSeqlockWriter<'a, u32> {
    lock.with_shared_writer(|writer| writer)
}
```

```compile_fail
use vescpkg_rs::sync::WriterPerm;

fn coerce_writer_perm<'a>(perm: WriterPerm<&'static str>) -> WriterPerm<&'a str> {
    perm
}
```

`OwnerCell` rejects `!Send` payloads, enforces tag invariance on `OwnerPerm`, and does not let `&mut T` escape `with_mut`:

```compile_fail
use std::rc::Rc;
use vescpkg_rs::sync::OwnerCell;

fn requires_send<T: Send>() {}

requires_send::<OwnerCell<Rc<u32>>>();
```

```compile_fail
use std::rc::Rc;
use vescpkg_rs::sync::OwnerCell;

fn requires_sync<T: Sync>() {}

requires_sync::<OwnerCell<Rc<u32>>>();
```

```compile_fail
use vescpkg_rs::sync::{OwnerCell, OwnerPerm};

fn escape_owner_mut<'a>(
    cell: &'a OwnerCell<u32>,
    perm: &mut OwnerPerm,
) -> Option<&'a mut u32> {
    cell.with_mut(perm, |value| value)
}
```

```compile_fail
use vescpkg_rs::sync::OwnerPerm;

fn coerce_owner_perm<'a>(perm: OwnerPerm<&'static str>) -> OwnerPerm<&'a str> {
    perm
}
```

`SpscQueue` rejects `!Send` items, non-power-of-two capacities, and tag variance:

```compile_fail
use std::rc::Rc;
use vescpkg_rs::sync::SpscQueue;

fn requires_send<T: Send>() {}

requires_send::<SpscQueue<Rc<u32>, 4>>();
```

```compile_fail
use std::rc::Rc;
use vescpkg_rs::sync::SpscQueue;

fn requires_sync<T: Sync>() {}

requires_sync::<SpscQueue<Rc<u32>, 4>>();
```

```compile_fail
use vescpkg_rs::sync::SpscQueue;

let _ = SpscQueue::<u32, 0>::new_parts();
```

```compile_fail
use vescpkg_rs::sync::SpscQueue;

let _ = SpscQueue::<u32, 3>::new_parts();
```

```compile_fail
use vescpkg_rs::sync::ProducerPerm;

fn coerce_producer_perm<'a>(perm: ProducerPerm<&'static str>) -> ProducerPerm<&'a str> {
    perm
}
```

```compile_fail
use vescpkg_rs::sync::ConsumerPerm;

fn coerce_consumer_perm<'a>(perm: ConsumerPerm<&'static str>) -> ConsumerPerm<&'a str> {
    perm
}
```

`OwnedAnalogPin` is a single-owner capability (`!Copy`, `!Clone`):

```compile_fail
fn requires_copy<T: Copy>() {}
requires_copy::<vescpkg_rs::OwnedAnalogPin>();
```

```compile_fail
fn requires_clone<T: Clone>() {}
requires_clone::<vescpkg_rs::OwnedAnalogPin>();
```

`Firmware` subsystem accessors return concrete `Copy` handles:

```rust
use vescpkg_rs::{
    Firmware, FirmwareImu, FirmwareMotorOutput, FirmwareMotorTelemetry, FirmwareThreadControl,
};

fn requires_copy<T: Copy>() {}

requires_copy::<Firmware>();
requires_copy::<FirmwareImu>();
requires_copy::<FirmwareMotorTelemetry>();
requires_copy::<FirmwareMotorOutput>();
requires_copy::<FirmwareThreadControl>();
```

`UartSession` is `!Sync`, and `Stm32Pad` / `Stm32F4CircularDmaPwm` are non-`Copy` / non-`Clone`:

```compile_fail
fn requires_sync<T: Sync>() {}
requires_sync::<vescpkg_rs::UartSession>();
```

```compile_fail
fn requires_copy<T: Copy>() {}
requires_copy::<vescpkg_rs::stm32::Stm32Pad>();
```

```compile_fail
fn requires_clone<T: Clone>() {}
requires_clone::<vescpkg_rs::stm32::Stm32Pad>();
```

```compile_fail
fn requires_copy<T: Copy>() {}
requires_copy::<vescpkg_rs::stm32::Stm32F4CircularDmaPwm>();
```

```compile_fail
fn requires_clone<T: Clone>() {}
requires_clone::<vescpkg_rs::stm32::Stm32F4CircularDmaPwm>();
```

Digital GPIO mode typestates prevent unconfigured or mismatched reads and writes, and analog leases configure analog mode on acquisition:

```compile_fail
use vescpkg_rs::{DigitalPin, Gpio};

fn read_unconfigured(gpio: &Gpio) {
    let pin = gpio.acquire_digital(DigitalPin::HW_1).unwrap();
    let _ = pin.read();
}
```

```compile_fail
use vescpkg_rs::{DigitalOutputLevel, DigitalPin, Gpio};

fn write_unconfigured(gpio: &Gpio) {
    let mut pin = gpio.acquire_digital(DigitalPin::HW_1).unwrap();
    let _ = pin.write(DigitalOutputLevel::High);
}
```

```compile_fail
use vescpkg_rs::{DigitalOutputLevel, DigitalPin, Gpio, GpioMode};

fn write_input(gpio: &Gpio) {
    let mut pin = gpio.acquire_digital(DigitalPin::HW_1).unwrap().into_input(GpioMode::Input).unwrap();
    let _ = pin.write(DigitalOutputLevel::High);
}
```

```compile_fail
use vescpkg_rs::{DigitalPin, Gpio, GpioMode};

fn read_output(gpio: &Gpio) {
    let pin = gpio.acquire_digital(DigitalPin::HW_1).unwrap().into_output(GpioMode::Output).unwrap();
    let _ = pin.read();
}
```

```compile_fail
use vescpkg_rs::{AnalogPin, Gpio, GpioMode};

fn reconfigure_analog(gpio: &Gpio) {
    let pin = gpio.acquire_analog(AnalogPin::ADC1).unwrap();
    let _ = pin.set_mode(GpioMode::Analog);
}
```

`LispFlatValueBuilder` must be finished before `unblock_flat`, finished `LispFlatValue` rejects appends, and `LispCtx` is `!Send + !Sync` and callback-scoped:

```compile_fail
use vescpkg_rs::{LispContextId, LispFlatValueBuilder, LispProcess};

fn unblock_unfinished(builder: LispFlatValueBuilder) {
    let _ = LispProcess::unblock_flat(LispContextId::new(1), builder);
}
```

```compile_fail
use vescpkg_rs::LispFlatValue;

fn append_finished(mut flat: LispFlatValue) {
    let _ = flat.push_i32(1);
}
```

```compile_fail
fn requires_send<T: Send>() {}
requires_send::<vescpkg_rs::LispCtx<'_>>();
```

```compile_fail
fn requires_sync<T: Sync>() {}
requires_sync::<vescpkg_rs::LispCtx<'_>>();
```

```compile_fail
use vescpkg_rs::{LispArgs, LispCtx};

fn escape_ctx<'a>(args: LispArgs<'a>) -> LispCtx<'a> {
    args.ctx()
}
```

Mutably borrowing an `ExpressAllocation` as initialized bytes requires `unsafe`:

```compile_fail
fn borrow_mut(alloc: &mut vescpkg_rs::express::ExpressAllocation<'_>) {
    let _ = alloc.as_mut_slice();
}
```

`ExpressFlatValueBuilder` must be finished before `unblock_context_flat`, and finished `ExpressFlatValue` rejects appends:

```compile_fail
use vescpkg_rs::express::{ExpressFlatValueBuilder, ExpressLisp};

fn unblock_unfinished<'a>(lisp: ExpressLisp<'a>, builder: ExpressFlatValueBuilder<'a>) {
    let _ = lisp.unblock_context_flat(1, builder);
}
```

```compile_fail
use vescpkg_rs::express::ExpressFlatValue;

fn append_finished(mut flat: ExpressFlatValue<'_>) {
    let _ = flat.push_i(1);
}
```

`MotorCommandSession` cannot be constructed directly, is `Send` + `!Copy` + `!Clone` + `!Sync`, and prevents late motor commands after `end` consumes ownership:

```compile_fail
let _ = vescpkg_rs::MotorCommandSession;
```

```rust
fn requires_send<T: Send>() {}
requires_send::<vescpkg_rs::MotorCommandSession>();
```

```compile_fail
fn requires_copy<T: Copy>() {}
requires_copy::<vescpkg_rs::MotorCommandSession>();
```

```compile_fail
fn requires_clone<T: Clone>() {}
requires_clone::<vescpkg_rs::MotorCommandSession>();
```

```compile_fail
fn requires_sync<T: Sync>() {}
requires_sync::<vescpkg_rs::MotorCommandSession>();
```

```compile_fail
use vescpkg_rs::{Current, MotorCommandSession, MotorCurrent, VescSeconds};

fn command_after_end(mut session: MotorCommandSession) {
    let _ = session.end(VescSeconds::from_seconds(0.1));
    let _ = session.set_current(MotorCurrent::new(Current::from_amps(1.0)));
}
```

```compile_fail
use vescpkg_rs::{DutyCycle, MotorCommandSession, SignedRatio, VescSeconds};

fn duty_after_end(mut session: MotorCommandSession) {
    let _ = session.end(VescSeconds::from_seconds(0.1));
    let _ = session.set_duty_cycle(DutyCycle::new(SignedRatio::from_ratio_const(0.25)));
}
```

```compile_fail
use vescpkg_rs::{MotorCommandSession, VescSeconds};

fn reset_timeout_after_end(mut session: MotorCommandSession) {
    let _ = session.end(VescSeconds::from_seconds(0.1));
    let _ = session.reset_timeout();
}
```

`init_zeroed_in_place!` rejects non-`AlreadyZeroedInit` initializers in its `zeroed { ... }` block, and `pin_init::zeroed` rejects types that do not implement `ZeroInit`:

```compile_fail
struct WithMutex {
    lock: vescpkg_rs::sync::PackageMutex<u32>,
}

let _ = vescpkg_rs::init_zeroed_in_place!(WithMutex {
    zeroed {
        lock: vescpkg_rs::sync::PackageMutex::new(0_u32),
    },
});
```

```compile_fail
struct WithNonZero {
    n: core::num::NonZeroU32,
}

let _ = vescpkg_rs::init_zeroed_in_place!(WithNonZero {
    zeroed {
        n: core::num::NonZeroU32::MIN,
    },
});
```

```compile_fail
struct WithUnwritten {
    lock: vescpkg_rs::sync::Seqlock<u32>,
}

let (lock, _perm) = vescpkg_rs::sync::Seqlock::<u32>::init_in_place_unwritten();
let _ = vescpkg_rs::init_zeroed_in_place!(WithUnwritten {
    zeroed {
        lock: lock,
    },
});
```

```compile_fail
let _ = vescpkg_rs::pin_init::zeroed::<core::num::NonZeroU32>();
```
