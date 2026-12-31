//! Public STM32 timer/DMA API and portable frame rendering.
#![cfg(feature = "test-support")]

use core::convert::Infallible;
use vescpkg_rs::leds::dma::{RESET_PULSE, encode_byte};
use vescpkg_rs::leds::{
    Color, Grb, LedStrip, OutputDrive, OutputPin, PixelSink, Rgbw, Solid, SolidPixels, Ws2812,
    Ws2812Error, Ws2812Strip,
};
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{DigitalOutputMode, DigitalPin, GpioError};

fn open(pin: OutputPin) -> Result<Ws2812Strip, Ws2812Error> {
    let words = vec![0_u16; 128].into_boxed_slice();
    Ws2812Strip::open_with_buffer(pin, OutputDrive::PushPull, Box::leak(words))
}

#[test]
fn busy_pad_or_timer_rejects_the_strip_before_output_starts() {
    let fw = FirmwareTest::new();
    let claim_ppm = || {
        fw.firmware()
            .gpio()
            .into_digital_output(DigitalPin::PPM, DigitalOutputMode::Output)
    };
    // The fake firmware resolves PPM to PB6. PB6 and PB7 share TIM4.
    let pin = claim_ppm().expect("claim PPM");
    assert_eq!(open(OutputPin::B6).err(), Some(Ws2812Error::PeripheralBusy));
    drop(pin);
    let dma = open(OutputPin::B6).expect("released PB6");
    assert_eq!(claim_ppm().err(), Some(GpioError::Busy));
    assert_eq!(open(OutputPin::B7).err(), Some(Ws2812Error::PeripheralBusy));
    assert_eq!(fw.ws2812_setup_count(), 0);

    dma.close().expect("release DMA");
    let _pin = claim_ppm().expect("released pad");
    let _strip = open(OutputPin::B7).expect("released timer");
}

#[test]
fn dma_pulses_match_the_same_scene_rendered_to_wire_bytes() {
    fn scene<S: Ws2812>(strip: &mut S) -> Result<(), S::Error> {
        strip.draw(9, |out| {
            out.write_pattern::<Grb>(&Solid(Color::RED), 1, 0)?;
            out.write_source(&SolidPixels::new(Rgbw::new(1, 2, 3, 4), 1))
        })
    }

    #[derive(Default)]
    struct Frames(Vec<Vec<u8>>);
    impl LedStrip for Frames {
        type Error = Infallible;

        fn write_bytes(&mut self, bytes: &[u8]) -> Result<(), Self::Error> {
            self.0.push(bytes.to_vec());
            Ok(())
        }
    }

    let fw = FirmwareTest::new();
    let expected = [0, 255, 0, 1, 2, 3, 4, 0, 0];
    let mut frames = Frames::default();
    let mut scratch = [0xaa; 12];
    scene(&mut frames.buffered(&mut scratch)).expect("wire frame");
    assert_eq!(frames.0, [expected]);
    assert_eq!(&scratch[9..], &[0xaa; 3]);

    let mut dma = open(OutputPin::B6).expect("DMA");
    scene(&mut dma).expect("DMA frame");
    let pulses: Vec<_> = expected
        .into_iter()
        .flat_map(encode_byte)
        .chain([RESET_PULSE])
        .collect();
    assert_eq!(dma.pulses_for_test(), pulses);
    assert_eq!(fw.ws2812_setup_count(), 1);
    dma.close().expect("release DMA");
}

#[test]
fn fixed_dma_storage_rejects_growth_without_replacing_the_buffer() {
    let fw = FirmwareTest::new();
    let words = vec![0_u16; 80].into_boxed_slice();
    let mut dma =
        Ws2812Strip::open_with_buffer(OutputPin::B6, OutputDrive::PushPull, Box::leak(words))
            .expect("fixed buffer");
    dma.reserve_bytes(9).expect("fits fixed buffer");
    assert_eq!(dma.pulse_count(), 73);
    assert_eq!(dma.reserve_bytes(10), Err(Ws2812Error::BufferTooSmall));
    assert_eq!(dma.pulse_count(), 73);
    assert_eq!(fw.ws2812_setup_count(), 0);
    dma.close().expect("release DMA");
}
