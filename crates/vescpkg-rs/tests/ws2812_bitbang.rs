//! Integration coverage for the WS2812 drivers.
#![cfg(feature = "test-support")]

use vescpkg_rs::leds::{
    Color, Gauge, Grb, LedStrip, OutputDrive, OutputPin, Rgbw, Ws2812Bitbang, Ws2812BitbangError,
    Ws2812BitbangTiming, Ws2812Error, Ws2812Strip,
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
    let open_dma = || Ws2812Strip::open(OutputPin::B6, OutputDrive::PushPull);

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

fn show_same_scene<S: LedStrip>(strip: &mut S) -> Result<(), S::Error> {
    strip.write(&[Grb::RED, Grb::GREEN.scaled(64)])
}

#[test]
fn progressive_led_strip_api_drives_dma_and_bitbang_identically() {
    let fw = FirmwareTest::new();
    let mut bar = Ws2812Strip::open(OutputPin::B6, OutputDrive::PushPull).expect("open status bar");
    show_same_scene(&mut bar).expect("write via universal LedStrip on DMA");
    bar.write_pattern::<Grb>(&Gauge::new(4, Color::GREEN), 10, 0)
        .expect("stream declarative pattern on DMA");
    bar.write(&[Rgbw::new(1, 2, 3, 4)])
        .expect("write RGBW pixel");
    bar.try_stop().expect("stop status bar");

    let pin = fw
        .firmware()
        .gpio()
        .into_digital_output(DigitalPin::HW_1, DigitalOutputMode::Output)
        .expect("claim HW_1");
    let mut strip = fw
        .with_effects(|io| Ws2812Bitbang::try_open(pin, io))
        .expect("open bitbang strip");
    fw.with_effects(|io| show_same_scene(&mut strip.with_io(io)))
        .expect("write via universal LedStrip on bitbang");
    assert_eq!(fw.ws2812_bitbang_frame_count(), 1);
    assert_eq!(fw.ws2812_bitbang_last_frame().len(), 6);
}

#[test]
fn one_renderer_drives_dma_and_buffered_bitbang_without_replaying_on_retry() {
    use vescpkg_rs::leds::dma::{RESET_PULSE, encode_byte};
    use vescpkg_rs::leds::{PixelSink, Solid, SolidPixels, Ws2812};

    fn scene<S: Ws2812>(strip: &mut S, draws: &mut usize) -> Result<(), S::Error> {
        strip.draw(9, |out| {
            *draws += 1;
            out.write_pattern::<Grb>(&Solid(Color::RED), 1, 0)?;
            out.write_source(&SolidPixels::new(Rgbw::new(1, 2, 3, 4), 1))
        })
    }

    let fw = FirmwareTest::new();
    let expected = [0, 255, 0, 1, 2, 3, 4, 0, 0];
    let mut dma = Ws2812Strip::open(OutputPin::B6, OutputDrive::PushPull).expect("DMA");
    let mut draws = 0;
    scene(&mut dma, &mut draws).expect("DMA frame");
    let pulses: Vec<_> = expected
        .into_iter()
        .flat_map(encode_byte)
        .chain([RESET_PULSE])
        .collect();
    assert_eq!(dma.pulses_for_test(), pulses);
    dma.close().expect("release DMA");

    let pin = fw
        .firmware()
        .gpio()
        .into_digital_output(DigitalPin::HW_1, DigitalOutputMode::Output)
        .expect("HW_1");
    let mut bitbang = fw
        .with_effects(|io| Ws2812Bitbang::try_open(pin, io))
        .expect("bitbang");
    fw.set_ws2812_bitbang_preempt_failures(1);
    fw.with_effects(|io| {
        let mut scratch = [0xaa; 12];
        scene(&mut bitbang.with_io(io).buffered(&mut scratch), &mut draws).expect("bitbang frame");
        assert_eq!(&scratch[9..], &[0xaa; 3]);
    });
    assert_eq!(draws, 2);
    assert_eq!(fw.ws2812_bitbang_retry_count(), 1);
    assert_eq!(fw.ws2812_bitbang_frame_count(), 1);
    assert_eq!(fw.ws2812_bitbang_last_frame(), expected);
}
