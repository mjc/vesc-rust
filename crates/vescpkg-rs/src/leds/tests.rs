use super::{
    Color, CustomOutputPin, Gauge, GpioPort, Grb, Grbw, LedStrip, OutputDrive, OutputPin, Pixel,
    PixelSink, ReversedPixels, Rgb, Rgbw, SolidPixels, TimerChannel, Ws2812Error, Ws2812Strip,
    pulses_for_leds,
};
use crate::stm32::ws2812::{
    ONE_PULSE, PAL_MODE_ALTERNATE_2_MID_SPEED, PAL_OPEN_DRAIN, RESET_PULSE, ZERO_PULSE,
    encode_byte, host_last_setup, host_quiesce_count, host_restart_count,
    host_retained_buffer_count, host_setup_count, host_teardown_count, output_mode,
    reset_host_state, set_host_fail_quiesce, set_host_fail_restart, set_host_fail_setup,
    set_host_fail_teardown,
};

#[test]
fn output_drive_selects_push_pull_or_open_drain() {
    assert_eq!(
        output_mode(OutputDrive::PushPull),
        PAL_MODE_ALTERNATE_2_MID_SPEED
    );
    assert_eq!(
        output_mode(OutputDrive::OpenDrain),
        PAL_MODE_ALTERNATE_2_MID_SPEED | PAL_OPEN_DRAIN
    );
}

#[test]
fn ws2812_strip_enforces_exclusive_pin_and_shared_timer_leasing() {
    let _lock = crate::gpio::lock_and_reset_leases();
    reset_host_state();

    let mut b6 =
        Ws2812Strip::open(OutputPin::B6, OutputDrive::OpenDrain).expect("B6 open succeeds");
    assert_eq!(b6.pin(), OutputPin::B6);
    assert_eq!(b6.drive(), OutputDrive::OpenDrain);
    assert_eq!(b6.pulse_count(), 0);
    assert!(b6.is_operational());
    // Opening claims the pin/timer without starting a hidden off-frame transfer.
    assert_eq!(host_setup_count(), 0);

    // Rejects invalid pulse counts cleanly without faulting the strip.
    assert_eq!(b6.paint(0, |_| true), Err(Ws2812Error::InvalidPulseCount));
    assert_eq!(b6.paint(1, |_| true), Err(Ws2812Error::InvalidPulseCount));
    assert_eq!(
        b6.paint(usize::from(u16::MAX) + 1, |_| true),
        Err(Ws2812Error::InvalidPulseCount)
    );
    assert_eq!(host_setup_count(), 0);

    b6.paint(9, |data| {
        data.fill(ZERO_PULSE);
        true
    })
    .expect("first paint starts DMA");
    assert_eq!(b6.pulse_count(), 9);
    assert_eq!(
        host_last_setup(),
        Some((OutputPin::B6, OutputDrive::OpenDrain, 9))
    );

    // Same pin and same TIM4 partner B7 both conflict while B6 is open.
    assert_eq!(
        Ws2812Strip::open(OutputPin::B6, OutputDrive::OpenDrain),
        Err(Ws2812Error::PeripheralBusy)
    );
    assert_eq!(
        Ws2812Strip::open(OutputPin::B7, OutputDrive::PushPull),
        Err(Ws2812Error::PeripheralBusy)
    );

    // Disjoint TIM3 custom pin can open simultaneously, while C6/C7 conflict with it.
    let custom_c9 = OutputPin::Custom(
        CustomOutputPin::for_stm32f4_af2(GpioPort::C, 9, TimerChannel::Tim3Ch4)
            .expect("PC9 TIM3 CH4 route"),
    );
    let c9 =
        Ws2812Strip::open(custom_c9, OutputDrive::PushPull).expect("disjoint TIM3 strip opens");
    assert_eq!(
        Ws2812Strip::open(OutputPin::C6, OutputDrive::PushPull),
        Err(Ws2812Error::PeripheralBusy)
    );
    assert_eq!(
        Ws2812Strip::open(OutputPin::C7, OutputDrive::PushPull),
        Err(Ws2812Error::PeripheralBusy)
    );

    // Dropping a started strip tears down once; dropping an idle strip frees
    // the lease without calling teardown on uninitialized hardware.
    drop(b6);
    assert_eq!(host_teardown_count(), 1);
    let b7 =
        Ws2812Strip::open(OutputPin::B7, OutputDrive::PushPull).expect("B7 opens after B6 drops");
    drop(b7);
    drop(c9);
    assert_eq!(host_teardown_count(), 1);
}

#[test]
fn one_route_per_frame_including_resize_and_rejected_draw() {
    use vesc_leds::stm32f4::host::host_route_count;

    let _lock = crate::gpio::lock_and_reset_leases();
    reset_host_state();
    let mut strip = Ws2812Strip::open(OutputPin::C7, OutputDrive::PushPull).unwrap();
    strip.write_bytes(&[1]).unwrap();
    assert_eq!(host_route_count(), 1);
    strip.write_bytes(&[2]).unwrap();
    assert_eq!(host_route_count(), 2);
    strip.paint(65, |_| true).unwrap();
    assert_eq!(host_route_count(), 3);
    assert_eq!(
        strip.draw(1, |_| Err(Ws2812Error::EncodeFailed)),
        Err(Ws2812Error::EncodeFailed)
    );
    assert_eq!(host_route_count(), 4);
    assert!(strip.is_quiesced());
    assert_eq!(strip.pulses_for_test().last(), Some(&RESET_PULSE));
}

#[test]
fn ws2812_strip_paint_quiesce_and_restart_manage_pulse_buffer_safely() {
    let _lock = crate::gpio::lock_and_reset_leases();
    reset_host_state();

    let custom_c9 = OutputPin::Custom(
        CustomOutputPin::for_stm32f4_af2(GpioPort::C, 9, TimerChannel::Tim3Ch4)
            .expect("PC9 TIM3 CH4 route"),
    );
    let mut strip = Ws2812Strip::open(custom_c9, OutputDrive::PushPull).expect("strip opens");
    strip
        .paint(9, |data| {
            data.fill(ZERO_PULSE);
            true
        })
        .expect("initial paint starts DMA");
    assert_eq!(host_setup_count(), 1);
    assert_eq!(
        strip.pulses_for_test(),
        &[
            ZERO_PULSE,
            ZERO_PULSE,
            ZERO_PULSE,
            ZERO_PULSE,
            ZERO_PULSE,
            ZERO_PULSE,
            ZERO_PULSE,
            ZERO_PULSE,
            RESET_PULSE
        ]
    );

    strip
        .paint(9, |data| {
            assert_eq!(data.len(), 8);
            data.copy_from_slice(&encode_byte(0xff));
            true
        })
        .expect("second paint quiesces and restarts");
    assert_eq!(host_quiesce_count(), 1);
    assert_eq!(host_restart_count(), 1);
    assert!(strip.is_operational());
    assert_eq!(
        strip.pulses_for_test(),
        &[
            ONE_PULSE,
            ONE_PULSE,
            ONE_PULSE,
            ONE_PULSE,
            ONE_PULSE,
            ONE_PULSE,
            ONE_PULSE,
            ONE_PULSE,
            RESET_PULSE
        ]
    );

    // Explicit quiesce/restart pair.
    strip.quiesce().expect("quiesce succeeds");
    assert!(strip.is_quiesced());
    assert!(!strip.is_operational());
    // Quiescing an already-quiesced strip is idempotent without touching hardware.
    strip.quiesce().expect("idempotent quiesce");
    assert_eq!(host_quiesce_count(), 2);

    // Encoding failure leaves the strip quiesced without restarting DMA.
    assert_eq!(strip.paint(9, |_| false), Err(Ws2812Error::EncodeFailed));
    assert!(strip.is_quiesced());
    assert_eq!(host_restart_count(), 1);

    strip.restart().expect("restart after quiesce succeeds");
    assert!(strip.is_operational());
    assert_eq!(host_restart_count(), 2);

    // Hardware quiesce failure faults the strip.
    set_host_fail_quiesce(true);
    assert_eq!(strip.paint(9, |_| true), Err(Ws2812Error::QuiesceFailed));
    assert!(!strip.is_operational());
    assert!(!strip.is_quiesced());
    assert_eq!(strip.restart(), Err(Ws2812Error::NotOperational));
    assert_eq!(strip.paint(9, |_| true), Err(Ws2812Error::NotOperational));

    // Explicit try_stop still tears down cleanly and releases the lease.
    strip.try_stop().expect("try_stop succeeds");
    assert_eq!(host_teardown_count(), 1);
    // Idempotent second stop does not touch hardware again.
    strip.try_stop().expect("idempotent try_stop");
    assert_eq!(host_teardown_count(), 1);
}

#[test]
fn ws2812_strip_failed_setup_rolls_back_and_failed_stop_allows_retry() {
    let _lock = crate::gpio::lock_and_reset_leases();
    reset_host_state();

    let mut strip =
        Ws2812Strip::open(OutputPin::B6, OutputDrive::OpenDrain).expect("open claims lease");
    set_host_fail_setup(true);
    assert_eq!(
        strip.write(&[Grb::RED]),
        Err(Ws2812Error::HardwareSetupFailed)
    );
    assert_eq!(host_setup_count(), 1);
    assert_eq!(host_teardown_count(), 0);
    assert_eq!(host_retained_buffer_count(), 0);
    assert!(strip.is_operational());

    // Once setup succeeds, strip starts running.
    set_host_fail_setup(false);
    strip
        .write(&[Grb::RED])
        .expect("write after setup recovery");

    // Failed try_stop keeps the lease & buffer so caller can retry without moving `strip`.
    set_host_fail_teardown(true);
    assert_eq!(strip.try_stop(), Err(Ws2812Error::TeardownFailed));
    assert!(!strip.is_operational());
    assert_eq!(strip.pulses_for_test().len(), 25);
    assert_eq!(host_teardown_count(), 1);
    assert_eq!(
        Ws2812Strip::open(OutputPin::B6, OutputDrive::OpenDrain),
        Err(Ws2812Error::PeripheralBusy)
    );

    // Subsequent retry succeeds and releases lease + buffer.
    set_host_fail_teardown(false);
    strip.try_stop().expect("retry try_stop succeeds");
    assert_eq!(host_teardown_count(), 2);
    assert_eq!(host_retained_buffer_count(), 0);
    let reopened =
        Ws2812Strip::open(OutputPin::B6, OutputDrive::OpenDrain).expect("reopen after retry stop");
    drop(reopened);
}

#[test]
fn ws2812_strip_drop_retains_buffer_and_lease_when_teardown_fails() {
    let _lock = crate::gpio::lock_and_reset_leases();
    reset_host_state();

    let custom_c9 = OutputPin::Custom(
        CustomOutputPin::for_stm32f4_af2(GpioPort::C, 9, TimerChannel::Tim3Ch4)
            .expect("PC9 TIM3 CH4 route"),
    );
    let mut strip = Ws2812Strip::open(custom_c9, OutputDrive::PushPull).expect("strip opens");
    strip.write(&[Grb::OFF]).expect("start DMA");
    set_host_fail_teardown(true);
    drop(strip);

    assert_eq!(host_teardown_count(), 1);
    assert_eq!(host_retained_buffer_count(), 1);
    // Lease stays claimed so no new strip can alias the stuck DMA stream.
    assert_eq!(
        Ws2812Strip::open(custom_c9, OutputDrive::PushPull),
        Err(Ws2812Error::PeripheralBusy)
    );
    assert_eq!(
        Ws2812Strip::open(OutputPin::C6, OutputDrive::PushPull),
        Err(Ws2812Error::PeripheralBusy)
    );

    // Restart failure faults strip cleanly too.
    reset_host_state();
    let mut strip =
        Ws2812Strip::open(OutputPin::B6, OutputDrive::PushPull).expect("strip opens after reset");
    strip.write(&[Grb::OFF]).expect("initial start");
    set_host_fail_restart(true);
    assert_eq!(strip.write(&[Grb::RED]), Err(Ws2812Error::RestartFailed));
    assert!(!strip.is_operational());
    drop(strip);
    assert_eq!(host_retained_buffer_count(), 0);
}

#[test]
fn ws2812_strip_and_gpio_exclude_each_other_on_one_pad() {
    use crate::{DigitalOutputMode, DigitalPin, FirmwareEffects, GpioError};

    let _lock = crate::gpio::lock_and_reset_leases();
    reset_host_state();
    let effects = FirmwareEffects::new_for_test();
    let claim_ppm = || {
        effects
            .firmware()
            .gpio()
            .into_digital_output(DigitalPin::PPM, DigitalOutputMode::Output)
    };
    let open_b6 = || Ws2812Strip::open(OutputPin::B6, OutputDrive::PushPull);

    // The host firmware routes PPM to PB6. A GPIO owner blocks DMA there.
    let ppm = claim_ppm().expect("claim PPM");
    assert_eq!(open_b6(), Err(Ws2812Error::PeripheralBusy));
    assert_eq!(host_setup_count(), 0);

    // The rejected open released TIM4, so its other pad still works.
    let b7 =
        Ws2812Strip::open(OutputPin::B7, OutputDrive::PushPull).expect("PB7 is a different pad");
    drop(b7);

    drop(ppm);

    // DMA blocks GPIO until it closes.
    let b6 = open_b6().expect("PB6 is free");
    assert_eq!(claim_ppm().err(), Some(GpioError::Busy));
    b6.close().expect("close PB6");
    drop(claim_ppm().expect("close released PPM"));

    // If DMA may still be running, the pad stays claimed on drop.
    let mut b6 = open_b6().expect("reopen PB6");
    b6.write(&[Grb::OFF]).expect("start DMA");
    set_host_fail_teardown(true);
    drop(b6);
    assert_eq!(claim_ppm().err(), Some(GpioError::Busy));
    set_host_fail_teardown(false);
    crate::gpio::clear_leases_for_test();
}

#[test]
fn pixels_are_laid_out_in_wire_order_whatever_the_argument_order() {
    assert_eq!(
        Grb::slice_as_bytes(&[Grb::new(1, 2, 3), Grb::RED]),
        [2, 1, 3, 0, 255, 0]
    );
    assert_eq!(Rgb::slice_as_bytes(&[Rgb::new(1, 2, 3)]), [1, 2, 3]);
    assert_eq!(Grbw::slice_as_bytes(&[Grbw::new(1, 2, 3, 4)]), [2, 1, 3, 4]);
    assert_eq!(Rgbw::slice_as_bytes(&[Rgbw::new(1, 2, 3, 4)]), [1, 2, 3, 4]);
    assert_eq!(Grb::slice_as_bytes(&[]), []);
}

#[test]
fn pixel_scaling_and_pulse_counts() {
    const SATURATED: usize = pulses_for_leds::<Grb>(usize::MAX);

    let color = Grbw::new(200, 100, 50, 255);
    assert_eq!(color.scaled(0), Grbw::OFF);
    assert_eq!(color.scaled(255), color);
    assert_eq!(color.scaled(51), Grbw::new(40, 20, 10, 51));
    assert_eq!(Grb::default(), Grb::OFF);

    assert_eq!((Grb::CHANNELS, Grbw::CHANNELS), (3, 4));
    assert_eq!(pulses_for_leds::<Grb>(0), 1);
    assert_eq!(pulses_for_leds::<Grb>(10), 241);
    assert_eq!(pulses_for_leds::<Rgbw>(4), 129);
    assert_eq!(SATURATED, usize::MAX);
}

#[test]
fn ws2812_strip_auto_sizes_streams_patterns_and_composes_sources() {
    let _lock = crate::gpio::lock_and_reset_leases();
    reset_host_state();

    let encode_expected = |bytes: &[u8]| {
        let mut pulses = crate::rust_alloc::vec![ZERO_PULSE; bytes.len() * 8 + 1];
        for (slot, &byte) in pulses.as_chunks_mut::<8>().0.iter_mut().zip(bytes) {
            *slot = encode_byte(byte);
        }
        *pulses.last_mut().unwrap() = RESET_PULSE;
        pulses
    };

    let mut strip = Ws2812Strip::open(OutputPin::B6, OutputDrive::PushPull).expect("open strip");
    strip.reserve::<Grb>(3).expect("pre-allocate 3 RGB LEDs");
    assert_eq!(strip.pulse_count(), 73);
    assert_eq!(host_setup_count(), 0);

    LedStrip::write(
        &mut strip,
        &[Grb::new(0x11, 0x22, 0x33), Grb::RED, Grb::BLUE],
    )
    .expect("write 3 LEDs");
    assert_eq!(host_setup_count(), 1);
    assert_eq!(
        strip.pulses_for_test(),
        encode_expected(&[0x22, 0x11, 0x33, 0, 255, 0, 0, 0, 255])
    );

    // Growing past reserved size tears down cleanly and sets up the larger buffer.
    strip
        .write(&[Grb::RED; 4])
        .expect("grow buffer to 4 RGB LEDs");
    assert_eq!(host_teardown_count(), 1);
    assert_eq!(host_setup_count(), 2);
    assert_eq!(strip.pulse_count(), 97);

    // Streaming a declarative pattern straight into DMA pulses without a buffer.
    let gauge = Gauge::new(2, Color::BLUE);
    strip
        .write_pattern::<Grb>(&gauge, 3, 0)
        .expect("stream gauge pattern");
    assert_eq!(
        strip.pulses_for_test(),
        encode_expected(&[0, 0, 255, 0, 0, 255, 0, 0, 0])
    );

    // Composing heterogeneous chained strips via PixelSource tuple.
    let front = [Grb::RED, Grb::GREEN];
    let rear = [Rgbw::new(1, 2, 3, 4)];
    strip
        .write_source(&(ReversedPixels(&front), rear, SolidPixels::new(Grb::OFF, 1)))
        .expect("write heterogeneous tuple");
    assert_eq!(
        strip.pulses_for_test(),
        encode_expected(&[255, 0, 0, 0, 255, 0, 1, 2, 3, 4, 0, 0, 0])
    );

    // FrameWriter rejects overflow cleanly without restarting DMA, keeping RESET_PULSE.
    assert_eq!(
        strip.draw(3, |out| out.write_pixels(&[Grb::RED, Grb::BLUE])),
        Err(Ws2812Error::TooManyPixels)
    );
    assert!(strip.is_quiesced());
    assert_eq!(strip.pulses_for_test().last().copied(), Some(RESET_PULSE));

    // Shortening via reserve_bytes keeps the trailing RESET_PULSE before restart.
    strip.write_bytes(&[0xff; 6]).expect("write 6 bytes");
    strip.reserve_bytes(3).expect("shorten active frame");
    assert!(strip.is_quiesced());
    assert_eq!(strip.pulses_for_test().len(), 25);
    assert_eq!(strip.pulses_for_test().last().copied(), Some(RESET_PULSE));

    // Empty writes leave the active stream running.
    strip.restart().expect("restart after draw error");
    let before = (host_quiesce_count(), host_restart_count());
    strip.write::<Grb>(&[]).expect("empty write is no-op");
    assert_eq!((host_quiesce_count(), host_restart_count()), before);

    strip.close().expect("close strip");
}
