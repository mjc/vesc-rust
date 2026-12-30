//! Integration coverage for FOC-safe WS2812 bitbang output.
#![cfg(feature = "test-support")]

use vescpkg_rs::stm32::ws2812::{
    ColorOrder, OutputDrive, OutputPin, Rgb, Rgbw, Ws2812Bitbang, Ws2812BitbangError,
    Ws2812BitbangTiming, Ws2812Error, Ws2812Strip, pulses_for_leds,
};
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{DigitalOutputMode, DigitalPin, GpioError};

#[test]
fn firmware_test_observes_ws2812_bitbang_frames_and_preemption_retries() {
    let fw = FirmwareTest::new();
    let pin = fw
        .firmware()
        .gpio()
        .into_digital_output(DigitalPin::HW_1, DigitalOutputMode::Output)
        .expect("claim HW_1");

    let mut strip = fw
        .with_effects(|io| {
            Ws2812Bitbang::try_open_with_timing(pin, Ws2812BitbangTiming::SK6812, io)
        })
        .expect("open bitbang strip");
    assert_eq!(strip.digital_pin(), Some(DigitalPin::HW_1));
    assert_eq!(
        fw.firmware()
            .gpio()
            .into_digital_output(DigitalPin::HW_1, DigitalOutputMode::Output)
            .err(),
        Some(GpioError::Busy)
    );

    fw.set_ws2812_bitbang_preempt_failures(1);
    let grbw = [0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80];
    fw.with_effects(|io| strip.write_bytes(&grbw, io))
        .expect("retry recovers from single preemption");
    assert_eq!(fw.ws2812_bitbang_frame_count(), 1);
    assert_eq!(fw.ws2812_bitbang_retry_count(), 1);
    assert_eq!(fw.ws2812_bitbang_last_frame(), grbw);

    strip.set_max_retries(1);
    fw.set_ws2812_bitbang_preempt_failures(2);
    assert_eq!(
        fw.with_effects(|io| strip.write_bytes(&grbw, io)),
        Err(Ws2812BitbangError::Preempted)
    );

    drop(strip);
    assert!(
        fw.firmware()
            .gpio()
            .into_digital_output(DigitalPin::HW_1, DigitalOutputMode::Output)
            .is_ok()
    );
}

#[test]
fn dma_and_bitbang_strips_cannot_share_a_pad() {
    let fw = FirmwareTest::new();
    let claim_ppm = || {
        fw.firmware()
            .gpio()
            .into_digital_output(DigitalPin::PPM, DigitalOutputMode::Output)
    };
    let open_dma = || Ws2812Strip::<25>::try_open(OutputPin::B6, OutputDrive::PushPull, 25);

    // The fake firmware resolves PPM to PB6.
    let pin = claim_ppm().expect("claim PPM");
    let bitbang = fw
        .with_effects(|io| Ws2812Bitbang::try_open(pin, io))
        .expect("open bitbang strip");
    assert_eq!(open_dma().err(), Some(Ws2812Error::PeripheralBusy));

    drop(bitbang);
    let dma = open_dma().expect("bitbang released PB6");
    assert_eq!(claim_ppm().err(), Some(GpioError::Busy));

    dma.close().expect("close DMA strip");
    assert!(claim_ppm().is_ok());
}

#[test]
fn public_pixel_api_drives_dma_and_bitbang_strips() {
    type StatusBar = Ws2812Strip<{ pulses_for_leds::<Rgb>(10) }>;

    let fw = FirmwareTest::new();
    let mut bar =
        StatusBar::try_open_full(OutputPin::B6, OutputDrive::PushPull).expect("open status bar");
    bar.write(&[Rgb::RED, Rgb::GREEN.scaled(64)])
        .expect("write RGB status bar");
    bar = bar.with_color_order(ColorOrder::Rgb);
    bar.write(&[Rgbw::new(1, 2, 3, 4)])
        .expect("write RGBW pixel");
    bar.close().expect("close status bar");

    let pin = fw
        .firmware()
        .gpio()
        .into_digital_output(DigitalPin::HW_1, DigitalOutputMode::Output)
        .expect("claim HW_1");
    let mut strip = fw
        .with_effects(|io| Ws2812Bitbang::try_open(pin, io))
        .expect("open bitbang strip");
    fw.with_effects(|io| strip.write(&[Rgb::new(0, 40, 0); 8], io))
        .expect("write bitbang pixels");
    assert_eq!(fw.ws2812_bitbang_frame_count(), 1);
    assert_eq!(fw.ws2812_bitbang_last_frame().len(), 24);
}
