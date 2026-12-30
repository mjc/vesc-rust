#![cfg(feature = "test-support")]
//! End-to-end package testing for declarative packages, callbacks and workers.

use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU8, AtomicU32, Ordering};
use core::time::Duration;

use vescpkg_rs::sync::{NoSlowIo, PackageMutex};
use vescpkg_rs::test_support::{FirmwareTest, TestPackage};
use vescpkg_rs::{
    AngularVelocity, AppDataHandler, AppDataPacket, AppDataReply, AppDataReplyBuffer, ConfigXml,
    CustomConfigHandler, DigitalOutputLevel, DigitalPin, Firmware, FirmwareEffects,
    ImuAcceleration, ImuAccelerationX, ImuAccelerationY, ImuAccelerationZ, ImuAngularRate,
    ImuAngularRatePitch, ImuAngularRateRoll, ImuAngularRateYaw, ImuMagneticField,
    ImuMagneticFieldX, ImuMagneticFieldY, ImuMagneticFieldZ, ImuReadHandler, ImuReadSample,
    LbmExtension, LispArgs, LispValue, NoAppDataReply, PackageStartContext, PackageStartError,
    PackageStopDisposition, PayloadInit, VescIfPresence, VescPackage, VescSeconds, Worker,
};

fn locked<T: Copy>(mutex: &PackageMutex<T>) -> T {
    mutex.with_lock(&mut NoSlowIo::new_for_test(), |value| *value)
}

#[test]
fn advance_us_accumulates_fractional_ticks_and_wraps_both_clocks() {
    let fw = FirmwareTest::new();
    fw.advance_us(50);
    fw.advance_us(50);
    let clock = fw.clock();
    assert_eq!(clock.now().as_ticks(), 1);
    assert_eq!(clock.high_res_now().as_ticks(), 100);

    fw.set_clock_ticks(u32::MAX);
    fw.set_timer_ticks(u32::MAX);
    fw.advance_us(200);
    assert_eq!(clock.now().as_ticks(), 1);
    assert_eq!(clock.high_res_now().as_ticks(), 199);

    fw.set_clock_ticks(10);
    fw.advance_us(50);
    fw.set_clock_ticks(10);
    fw.advance_us(50);
    assert_eq!(
        clock.now().as_ticks(),
        10,
        "set_clock_ticks resets fractional carry"
    );
}

#[test]
fn firmware_test_observes_and_clears_digital_gpio_writes() {
    let fw = FirmwareTest::new();
    assert_eq!(fw.digital_write_count(), 0);
    assert_eq!(fw.last_digital_write(), None);

    fw.gpio()
        .write_digital(DigitalPin::PPM, DigitalOutputLevel::High)
        .expect("write PPM high");
    assert_eq!(fw.digital_write_count(), 1);
    assert_eq!(
        fw.last_digital_write(),
        Some((DigitalPin::PPM, DigitalOutputLevel::High))
    );

    fw.gpio()
        .write_digital(DigitalPin::PPM, DigitalOutputLevel::Low)
        .expect("write PPM low");
    assert_eq!(fw.digital_write_count(), 2);
    assert_eq!(
        fw.last_digital_write(),
        Some((DigitalPin::PPM, DigitalOutputLevel::Low))
    );

    fw.clear_digital_writes();
    assert_eq!(fw.digital_write_count(), 0);
    assert_eq!(fw.last_digital_write(), None);
}

mod quiet {
    use super::*;

    pub struct QuietShared;

    pub struct QuietPackage;

    impl VescPackage for QuietPackage {
        type Shared = QuietShared;
        type Imu = ();
        type AppData = ();
        type AppDataReply = NoAppDataReply;
        type CustomConfig = ();
        type StartTokens = ();

        fn init_payload(
            payload: &mut PayloadInit<'_, Self>,
            _fw: &Firmware,
            _io: &mut FirmwareEffects,
        ) -> Result<(), PackageStartError> {
            payload.write_shared(QuietShared);
            Ok(())
        }

        fn start(
            _ctx: &mut PackageStartContext<'_, Self>,
            (): (),
        ) -> Result<(), PackageStartError> {
            Ok(())
        }
    }

    vescpkg_rs::vesc_package!(QuietPackage, library);
}

struct ZeroDelayWorker;
impl Worker<quiet::QuietShared> for ZeroDelayWorker {
    type Seed = ();

    fn start(
        _shared: &quiet::QuietShared,
        (): (),
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Option<Self> {
        Some(Self)
    }

    fn step(
        &mut self,
        _shared: &quiet::QuietShared,
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Option<Duration> {
        Some(Duration::ZERO)
    }
}

struct NeverStartsWorker;
impl Worker<quiet::QuietShared> for NeverStartsWorker {
    type Seed = ();

    fn start(
        _shared: &quiet::QuietShared,
        (): (),
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Option<Self> {
        None
    }

    fn step(
        &mut self,
        _shared: &quiet::QuietShared,
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Option<Duration> {
        None
    }
}

#[test]
fn test_worker_clamps_zero_delay_to_minimum_firmware_tick() {
    let fw = FirmwareTest::new();
    let pkg = TestPackage::<quiet::QuietPackage>::start(&fw).expect("package start");
    {
        let mut worker = pkg
            .spawn_worker_harness::<ZeroDelayWorker>(())
            .expect("spawned worker");
        assert_eq!(worker.step(), Some(Duration::from_micros(100)));
    }
    assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
}

#[test]
fn custom_config_codec_fields_round_trip_big_endian_values() {
    use vescpkg_rs::{
        CustomConfigCodecField, CustomConfigEditableField, CustomConfigEditor, CustomConfigImage,
    };

    let mut bytes = [0_u8; 16];
    {
        let mut editor = CustomConfigEditor::from_bytes(&mut bytes);
        assert!(CustomConfigCodecField::<i8>::new(4).write_field(&mut editor, -2));
        assert!(CustomConfigCodecField::<u16>::new(5).write_field(&mut editor, 0x1234));
        assert!(CustomConfigCodecField::<i32>::new(7).write_field(&mut editor, -0x0123_4567));
        assert!(CustomConfigCodecField::<f32>::new(11).write_field(&mut editor, 1.5));
    }

    let image = CustomConfigImage::from_raw_bytes(bytes);
    assert_eq!(CustomConfigCodecField::<i8>::new(4).read(&image), Some(-2));
    assert_eq!(
        CustomConfigCodecField::<u16>::new(5).read(&image),
        Some(0x1234)
    );
    assert_eq!(
        CustomConfigCodecField::<i32>::new(7).read(&image),
        Some(-0x0123_4567)
    );
    assert_eq!(
        CustomConfigCodecField::<f32>::new(11).read(&image),
        Some(1.5)
    );
}

fn assert_clean_teardown(fw: &FirmwareTest) {
    let probe = TestPackage::<quiet::QuietPackage>::start(fw).expect("quiet probe starts cleanly");
    assert!(probe.dispatch_app_data(&[1]).is_none());
    assert!(!probe.dispatch_imu_read(sample()));
    assert!(
        probe
            .dispatch_custom_config_get(false, &mut [0; 2])
            .is_none()
    );
    assert!(probe.dispatch_custom_config_set(&[1, 2]).is_none());
    assert_eq!(probe.stop(), PackageStopDisposition::Drop);
}

#[test]
fn unregistered_callbacks_and_worker_are_absent() {
    let fw = FirmwareTest::new();
    let pkg = TestPackage::<quiet::QuietPackage>::start(&fw).expect("package start");
    assert!(pkg.dispatch_app_data(&[1]).is_none());
    assert!(!pkg.dispatch_imu_read(sample()));
    assert!(pkg.dispatch_custom_config_get(false, &mut [0; 2]).is_none());
    assert!(pkg.spawn_worker_harness::<NeverStartsWorker>(()).is_none());
    assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
}

mod callbacks {
    use super::*;

    #[derive(Default)]
    pub struct CallbackShared {
        pub app_data_calls: AtomicU32,
        pub imu_calls: AtomicU32,
        pub gyro: PackageMutex<[f32; 3]>,
        pub config: PackageMutex<[u8; 2]>,
        pub config_set_calls: AtomicU32,
    }

    pub struct App;

    impl AppDataHandler<CallbackShared> for App {
        fn handle(
            &mut self,
            shared: &CallbackShared,
            packet: AppDataPacket<'_>,
            reply: &mut AppDataReply<'_>,
            _fw: &Firmware,
            _io: &mut FirmwareEffects,
        ) {
            shared.app_data_calls.fetch_add(1, Ordering::AcqRel);
            let _ = reply.write_bytes(packet.as_bytes());
        }
    }

    pub struct Imu;

    impl ImuReadHandler<CallbackShared> for Imu {
        fn read(
            &mut self,
            shared: &CallbackShared,
            sample: ImuReadSample,
            _fw: &Firmware,
            lock: &mut NoSlowIo,
        ) {
            let rate = sample.angular_rate();
            shared.imu_calls.fetch_add(1, Ordering::AcqRel);
            shared.gyro.with_lock(lock, |gyro| {
                *gyro = [
                    rate.roll().as_radians_per_second(),
                    rate.pitch().as_radians_per_second(),
                    rate.yaw().as_radians_per_second(),
                ];
            });
        }
    }

    pub struct Config;

    impl CustomConfigHandler<CallbackShared> for Config {
        const LEN: usize = 2;
        type Error = ();

        fn default_config() -> &'static [u8] {
            &[1, 2]
        }

        fn write_current_config(
            shared: &CallbackShared,
            out: &mut [u8],
            _fw: &Firmware,
            lock: &mut NoSlowIo,
        ) -> usize {
            let config = shared.config.with_lock(lock, |config| *config);
            out[..2].copy_from_slice(&config);
            2
        }

        fn set_config(
            shared: &CallbackShared,
            bytes: &[u8],
            _fw: &Firmware,
            io: &mut FirmwareEffects,
        ) -> Result<(), Self::Error> {
            let bytes = <[u8; 2]>::try_from(bytes).map_err(|_| ())?;
            shared.config.with_lock(io, |config| *config = bytes);
            shared.config_set_calls.fetch_add(1, Ordering::AcqRel);
            Ok(())
        }

        fn config_xml() -> ConfigXml<'static> {
            ConfigXml::new(b"<Config/>")
        }
    }

    pub struct CallbackPackage;

    impl VescPackage for CallbackPackage {
        type Shared = CallbackShared;
        type Imu = Imu;
        type AppData = App;
        type AppDataReply = AppDataReplyBuffer<16>;
        type CustomConfig = Config;
        type StartTokens = ();

        fn init_payload(
            payload: &mut PayloadInit<'_, Self>,
            _fw: &Firmware,
            _io: &mut FirmwareEffects,
        ) -> Result<(), PackageStartError> {
            payload.write_shared(CallbackShared {
                config: PackageMutex::new([1, 2]),
                ..CallbackShared::default()
            });
            payload.write_imu(Imu);
            payload.write_app_data(App);
            Ok(())
        }

        fn start(
            _ctx: &mut PackageStartContext<'_, Self>,
            (): (),
        ) -> Result<(), PackageStartError> {
            Ok(())
        }
    }

    vescpkg_rs::vesc_package!(CallbackPackage, library);
}

#[test]
fn registered_callbacks_run_through_c_abi_and_stop_clears_registration() {
    let fw = FirmwareTest::new();
    let pkg = TestPackage::<callbacks::CallbackPackage>::start(&fw).expect("package start");
    let reply = pkg
        .dispatch_app_data(&[9, 8])
        .expect("app-data registration");
    assert_eq!(reply.as_bytes(), Some(&[9, 8][..]));
    assert!(pkg.dispatch_imu_read(sample()));
    let rate = sample().angular_rate();
    let expected = [
        rate.roll().as_radians_per_second(),
        rate.pitch().as_radians_per_second(),
        rate.yaw().as_radians_per_second(),
    ];
    for (actual, expected) in locked(&pkg.shared().gyro).into_iter().zip(expected) {
        assert!((actual - expected).abs() < f32::EPSILON);
    }
    assert_eq!(pkg.dispatch_custom_config_get(false, &mut [0; 2]), Some(2));
    assert_eq!(pkg.dispatch_custom_config_set(&[3, 4]), Some(true));
    assert_eq!(pkg.get_custom_config(false), vec![3, 4]);
    assert_eq!(pkg.get_custom_config(true), vec![1, 2]);

    let before = (
        locked(&pkg.shared().config),
        pkg.shared().config_set_calls.load(Ordering::Acquire),
    );
    assert_eq!(pkg.dispatch_custom_config_set(&[3]), None);
    assert_eq!(pkg.dispatch_custom_config_set(&[3, 4, 5]), None);
    assert_eq!(
        (
            locked(&pkg.shared().config),
            pkg.shared().config_set_calls.load(Ordering::Acquire),
        ),
        before
    );
    assert_eq!(pkg.shared().app_data_calls.load(Ordering::Acquire), 1);
    assert_eq!(pkg.shared().imu_calls.load(Ordering::Acquire), 1);
    assert_eq!(pkg.send_app_data(&[7]), Some(vec![7]));
    assert_eq!(pkg.stop(), PackageStopDisposition::Drop);

    assert_clean_teardown(&fw);
}

mod extension {
    use super::*;

    pub struct ExtensionShared {
        pub total: AtomicI32,
    }

    pub struct AddExtension;

    impl LbmExtension<ExtensionShared> for AddExtension {
        fn call(shared: &ExtensionShared, args: LispArgs<'_>, _lock: &mut NoSlowIo) -> LispValue {
            let Some((left, right)) = args.extract::<(i32, i32)>() else {
                return LispValue::nil();
            };
            let total = left + right;
            shared.total.store(total, Ordering::Release);
            LispValue::from_i32(total)
        }
    }

    pub struct ExtensionPackage;

    impl VescPackage for ExtensionPackage {
        type Shared = ExtensionShared;
        type Imu = ();
        type AppData = ();
        type AppDataReply = NoAppDataReply;
        type CustomConfig = ();
        type StartTokens = ();

        fn init_payload(
            payload: &mut PayloadInit<'_, Self>,
            _fw: &Firmware,
            _io: &mut FirmwareEffects,
        ) -> Result<(), PackageStartError> {
            payload.write_shared(ExtensionShared {
                total: AtomicI32::new(0),
            });
            Ok(())
        }

        fn start(ctx: &mut PackageStartContext<'_, Self>, (): ()) -> Result<(), PackageStartError> {
            ctx.register_extension::<AddExtension>(vescpkg_rs::extension_name!("ext-test-add"))
        }
    }

    vescpkg_rs::vesc_package!(ExtensionPackage, library);
}

#[test]
fn registered_stateful_extension_dispatches_through_test_package() {
    let fw = FirmwareTest::new();
    let pkg = TestPackage::<extension::ExtensionPackage>::start(&fw).expect("package start");
    assert_eq!(fw.registered_extension_count(), 1);

    let result = pkg
        .dispatch_extension(
            "ext-test-add",
            &[LispValue::from_i32(2), LispValue::from_i32(3)],
        )
        .expect("registered extension");
    assert_eq!(result.decode_i32_exact(), Some(5));
    assert_eq!(pkg.shared().total.load(Ordering::Acquire), 5);
    assert_eq!(pkg.dispatch_extension("ext-missing", &[]), None);
    assert_eq!(
        pkg.call_extension::<extension::AddExtension>(&[
            LispValue::from_i32(4),
            LispValue::from_i32(4),
        ])
        .decode_i32_exact(),
        Some(8)
    );
    assert_eq!(pkg.stop(), PackageStopDisposition::Drop);

    let probe = TestPackage::<quiet::QuietPackage>::start(&fw).expect("quiet package start");
    let after_stop = probe
        .dispatch_extension(
            "ext-test-add",
            &[LispValue::from_i32(8), LispValue::from_i32(9)],
        )
        .expect("firmware keeps the handler until Lisp restart");
    assert_eq!(after_stop.decode_i32_exact(), None);
    assert_eq!(probe.stop(), PackageStopDisposition::Drop);
}

mod rollback {
    use super::*;

    pub const OK: u8 = 0;
    pub const INIT_FAILS: u8 = 1;
    pub const PAYLOAD_INCOMPLETE: u8 = 2;
    pub const SPAWN_FAILS: u8 = 3;
    pub const START_FAILS: u8 = 4;
    pub const FILL_EXTENSIONS: u8 = 5;
    pub const EXTENSION_OVERFLOW: u8 = 6;

    static MODE: AtomicU8 = AtomicU8::new(OK);

    pub fn set_mode(mode: u8) {
        MODE.store(mode, Ordering::Release);
    }

    fn mode() -> u8 {
        MODE.load(Ordering::Acquire)
    }

    #[derive(Default)]
    pub struct RollbackShared {
        pub calls: AtomicU32,
    }

    pub struct RollbackApp;

    impl AppDataHandler<RollbackShared> for RollbackApp {
        fn handle(
            &mut self,
            shared: &RollbackShared,
            packet: AppDataPacket<'_>,
            reply: &mut AppDataReply<'_>,
            _fw: &Firmware,
            _io: &mut FirmwareEffects,
        ) {
            shared.calls.fetch_add(1, Ordering::AcqRel);
            let _ = reply.write_bytes(packet.as_bytes());
        }
    }

    pub struct RollbackImu;

    impl ImuReadHandler<RollbackShared> for RollbackImu {
        fn read(
            &mut self,
            shared: &RollbackShared,
            _sample: ImuReadSample,
            _fw: &Firmware,
            _lock: &mut NoSlowIo,
        ) {
            shared.calls.fetch_add(1, Ordering::AcqRel);
        }
    }

    pub struct RollbackWorker;

    impl Worker<RollbackShared> for RollbackWorker {
        type Seed = ();

        fn start(
            _shared: &RollbackShared,
            (): (),
            _fw: &Firmware,
            _io: &mut FirmwareEffects,
        ) -> Option<Self> {
            Some(Self)
        }

        fn step(
            &mut self,
            _shared: &RollbackShared,
            _fw: &Firmware,
            _io: &mut FirmwareEffects,
        ) -> Option<Duration> {
            Some(Duration::from_millis(10))
        }
    }

    pub struct RollbackAdd;

    impl LbmExtension<RollbackShared> for RollbackAdd {
        fn call(_shared: &RollbackShared, _args: LispArgs<'_>, _lock: &mut NoSlowIo) -> LispValue {
            LispValue::nil()
        }
    }

    fn fill_extension_slots(
        ctx: &mut PackageStartContext<'_, RollbackPackage>,
    ) -> Result<(), PackageStartError> {
        ctx.register_extension::<RollbackAdd>(vescpkg_rs::extension_name!("ext-fill-00"))?;
        ctx.register_extension::<RollbackAdd>(vescpkg_rs::extension_name!("ext-fill-01"))?;
        ctx.register_extension::<RollbackAdd>(vescpkg_rs::extension_name!("ext-fill-02"))?;
        ctx.register_extension::<RollbackAdd>(vescpkg_rs::extension_name!("ext-fill-03"))?;
        ctx.register_extension::<RollbackAdd>(vescpkg_rs::extension_name!("ext-fill-04"))?;
        ctx.register_extension::<RollbackAdd>(vescpkg_rs::extension_name!("ext-fill-05"))?;
        ctx.register_extension::<RollbackAdd>(vescpkg_rs::extension_name!("ext-fill-06"))?;
        ctx.register_extension::<RollbackAdd>(vescpkg_rs::extension_name!("ext-fill-07"))?;
        ctx.register_extension::<RollbackAdd>(vescpkg_rs::extension_name!("ext-fill-08"))?;
        ctx.register_extension::<RollbackAdd>(vescpkg_rs::extension_name!("ext-fill-09"))?;
        ctx.register_extension::<RollbackAdd>(vescpkg_rs::extension_name!("ext-fill-10"))?;
        ctx.register_extension::<RollbackAdd>(vescpkg_rs::extension_name!("ext-fill-11"))?;
        ctx.register_extension::<RollbackAdd>(vescpkg_rs::extension_name!("ext-fill-12"))?;
        ctx.register_extension::<RollbackAdd>(vescpkg_rs::extension_name!("ext-fill-13"))?;
        ctx.register_extension::<RollbackAdd>(vescpkg_rs::extension_name!("ext-fill-14"))?;
        ctx.register_extension::<RollbackAdd>(vescpkg_rs::extension_name!("ext-fill-15"))
    }

    pub struct RollbackPackage;

    impl VescPackage for RollbackPackage {
        type Shared = RollbackShared;
        type Imu = RollbackImu;
        type AppData = RollbackApp;
        type AppDataReply = AppDataReplyBuffer<16>;
        type CustomConfig = ();
        type StartTokens = ();

        fn init_payload(
            payload: &mut PayloadInit<'_, Self>,
            _fw: &Firmware,
            _io: &mut FirmwareEffects,
        ) -> Result<(), PackageStartError> {
            match mode() {
                INIT_FAILS => return Err(PackageStartError::AllocationFailed),
                PAYLOAD_INCOMPLETE => return Ok(()),
                _ => {}
            }
            payload.write_shared(RollbackShared::default());
            payload.write_imu(RollbackImu);
            payload.write_app_data(RollbackApp);
            Ok(())
        }

        fn start(ctx: &mut PackageStartContext<'_, Self>, (): ()) -> Result<(), PackageStartError> {
            match mode() {
                SPAWN_FAILS => {
                    ctx.spawn_worker::<RollbackWorker, 1_024>(
                        vescpkg_rs::thread_name!("rb-a"),
                        (),
                    )?;
                    ctx.spawn_worker::<RollbackWorker, 1_024>(vescpkg_rs::thread_name!("rb-b"), ())
                }
                START_FAILS => {
                    ctx.spawn_worker::<RollbackWorker, 1_024>(
                        vescpkg_rs::thread_name!("rb-a"),
                        (),
                    )?;
                    Err(PackageStartError::LoaderUnavailable)
                }
                FILL_EXTENSIONS => fill_extension_slots(ctx),
                EXTENSION_OVERFLOW => ctx
                    .register_extension::<RollbackAdd>(vescpkg_rs::extension_name!("ext-overflow")),
                _ => {
                    ctx.spawn_worker::<RollbackWorker, 1_024>(vescpkg_rs::thread_name!("rb-a"), ())
                }
            }
        }
    }

    vescpkg_rs::vesc_package!(RollbackPackage, library);
}

#[test]
#[allow(clippy::too_many_lines)]
fn required_registration_failures_roll_back_cleanly_at_every_boundary() {
    use rollback::{
        EXTENSION_OVERFLOW, FILL_EXTENSIONS, INIT_FAILS, OK, PAYLOAD_INCOMPLETE, RollbackPackage,
        SPAWN_FAILS, START_FAILS, set_mode,
    };

    {
        let fw = FirmwareTest::new();
        set_mode(INIT_FAILS);
        assert_eq!(
            TestPackage::<RollbackPackage>::start(&fw).err(),
            Some(PackageStartError::AllocationFailed)
        );
        assert_eq!(fw.thread_spawn_count(), 0);
        assert_clean_teardown(&fw);
    }

    {
        let fw = FirmwareTest::new();
        set_mode(PAYLOAD_INCOMPLETE);
        assert_eq!(
            TestPackage::<RollbackPackage>::start(&fw).err(),
            Some(PackageStartError::PayloadIncomplete)
        );
        assert_clean_teardown(&fw);
    }

    {
        let fw = FirmwareTest::new();
        fw.fail_second_thread_spawn();
        set_mode(SPAWN_FAILS);
        assert_eq!(
            TestPackage::<RollbackPackage>::start(&fw).err(),
            Some(PackageStartError::ThreadSpawnFailed)
        );
        assert!(fw.thread_termination_count() >= 1);
        assert_clean_teardown(&fw);
    }

    {
        let fw = FirmwareTest::new();
        set_mode(START_FAILS);
        assert_eq!(
            TestPackage::<RollbackPackage>::start(&fw).err(),
            Some(PackageStartError::LoaderUnavailable)
        );
        assert!(fw.thread_termination_count() >= 1);
        assert_clean_teardown(&fw);
    }

    {
        let fw = FirmwareTest::new();
        set_mode(OK);
        let first = TestPackage::<RollbackPackage>::start(&fw).expect("first package start");
        assert_eq!(
            TestPackage::<RollbackPackage>::start(&fw).err(),
            Some(PackageStartError::AppDataHandlerAlreadyRegistered)
        );
        assert!(first.dispatch_app_data(&[4, 5]).is_some());
        assert!(first.dispatch_imu_read(sample()));
        assert_eq!(first.stop(), PackageStopDisposition::Drop);
        assert_clean_teardown(&fw);
    }

    {
        let fw = FirmwareTest::new();
        set_mode(FILL_EXTENSIONS);
        let filler = TestPackage::<RollbackPackage>::start(&fw).expect("fill 16 extension slots");
        assert_eq!(fw.registered_extension_count(), 16);
        set_mode(EXTENSION_OVERFLOW);
        assert_eq!(
            TestPackage::<RollbackPackage>::start(&fw).err(),
            Some(PackageStartError::ExtensionRegistrationIncomplete)
        );
        assert_eq!(fw.registered_extension_count(), 16);
        assert!(filler.dispatch_app_data(&[6]).is_some());
        assert_eq!(filler.stop(), PackageStopDisposition::Drop);
        assert_clean_teardown(&fw);
    }

    {
        let fw = FirmwareTest::new();
        set_mode(OK);
        let pkg = TestPackage::<RollbackPackage>::start(&fw).expect("recovery start");
        assert!(pkg.dispatch_app_data(&[4, 5]).is_some());
        assert!(pkg.dispatch_imu_read(sample()));
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
        assert_clean_teardown(&fw);
    }
}

mod minimal {
    use super::*;

    #[derive(Default)]
    pub struct MinimalShared {
        pub ticks: AtomicU32,
        pub recorder_absent: AtomicBool,
    }

    pub struct MinimalPackage;

    impl VescPackage for MinimalPackage {
        type Shared = MinimalShared;
        type Imu = ();
        type AppData = ();
        type AppDataReply = NoAppDataReply;
        type CustomConfig = ();
        type StartTokens = ();

        fn init_payload(
            payload: &mut PayloadInit<'_, Self>,
            _fw: &Firmware,
            _io: &mut FirmwareEffects,
        ) -> Result<(), PackageStartError> {
            payload.write_shared(MinimalShared::default());
            Ok(())
        }

        fn start(ctx: &mut PackageStartContext<'_, Self>, (): ()) -> Result<(), PackageStartError> {
            let absent = ctx.take_data_recorder_buffer().is_none();
            ctx.shared()
                .recorder_absent
                .store(absent, Ordering::Release);
            Ok(())
        }
    }

    pub struct TickWorker;

    impl Worker<MinimalShared> for TickWorker {
        type Seed = ();

        fn start(
            _shared: &MinimalShared,
            (): (),
            _fw: &Firmware,
            _io: &mut FirmwareEffects,
        ) -> Option<Self> {
            Some(Self)
        }

        fn step(
            &mut self,
            shared: &MinimalShared,
            _fw: &Firmware,
            _io: &mut FirmwareEffects,
        ) -> Option<Duration> {
            shared.ticks.fetch_add(1, Ordering::AcqRel);
            Some(Duration::from_millis(5))
        }
    }

    vescpkg_rs::vesc_package!(MinimalPackage, library);
}

#[test]
fn minimal_package_starts_executes_and_unloads_with_all_optional_services_disabled() {
    let fw = FirmwareTest::new();
    fw.set_audio_available(false);
    fw.set_audio_stop_available(false);
    fw.set_plot_available(false);
    fw.set_data_recorder_buffer_len(None);
    fw.set_gnss_available(false);
    fw.set_can_available(false);
    fw.set_uart_available(false);
    fw.set_encoder_available(false);
    fw.set_terminal_available(false);
    fw.set_commands_available(false);
    fw.set_packet_available(false);
    fw.set_backup_available(false);
    fw.set_ppm_available(false);
    fw.set_pwm_available(false);
    fw.set_presence(VescIfPresence::empty());

    let pkg = TestPackage::<minimal::MinimalPackage>::start(&fw)
        .expect("minimal package starts with all optional services disabled");
    assert!(pkg.shared().recorder_absent.load(Ordering::Acquire));
    assert_eq!(fw.registered_extension_count(), 0);
    assert!(pkg.dispatch_app_data(&[1]).is_none());
    assert!(!pkg.dispatch_imu_read(sample()));
    assert!(pkg.dispatch_custom_config_get(false, &mut [0; 2]).is_none());

    {
        let mut worker = pkg
            .spawn_worker_harness::<minimal::TickWorker>(())
            .expect("minimal core worker");
        assert_eq!(worker.step(), Some(Duration::from_millis(5)));
    }
    assert_eq!(pkg.shared().ticks.load(Ordering::Acquire), 1);

    assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    assert!(!fw.shutdown_disabled());
}

fn sample() -> ImuReadSample {
    ImuReadSample::from_parts(
        ImuAcceleration::from_axes(
            ImuAccelerationX::from_g(1.0),
            ImuAccelerationY::from_g(2.0),
            ImuAccelerationZ::from_g(3.0),
        ),
        ImuAngularRate::from_axes(
            ImuAngularRateRoll::new(AngularVelocity::from_radians_per_second(0.4)),
            ImuAngularRatePitch::new(AngularVelocity::from_radians_per_second(-0.5)),
            ImuAngularRateYaw::new(AngularVelocity::from_radians_per_second(0.6)),
        ),
        ImuMagneticField::from_axes(
            ImuMagneticFieldX::from_microteslas(7.0),
            ImuMagneticFieldY::from_microteslas(8.0),
            ImuMagneticFieldZ::from_microteslas(9.0),
        ),
        VescSeconds::from_seconds(0.01),
    )
}
