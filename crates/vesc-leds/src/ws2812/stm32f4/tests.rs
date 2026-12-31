use super::routing::{DMA1_BASE, TIM_CCR1, TIM_CCR2, TIM_CCR4};
use super::{
    CustomOutputPin, GpioPort, Lease, OutputPin, Stm32F4CircularDmaPwm, TimerChannel, Ws2812Error,
    encode_byte,
};

struct Unavailable;
// SAFETY: This test inspects register maps only and never grants access.
unsafe impl Lease for Unavailable {
    fn try_claim(_: OutputPin) -> Result<Self, Ws2812Error> {
        Err(Ws2812Error::PeripheralBusy)
    }
}
fn stream_for(pin: OutputPin) -> Stm32F4CircularDmaPwm<Unavailable> {
    super::routing::stream_for(pin)
}

#[test]
fn every_byte_maps_to_the_vesc_ws2812_pulses() {
    let masks = [0x80_u8, 0x40, 0x20, 0x10, 0x08, 0x04, 0x02, 0x01];

    for byte in 0_u8..=u8::MAX {
        let pulses = encode_byte(byte);
        assert_eq!(
            pulses,
            masks.map(|mask| if byte & mask == 0 { 31 } else { 72 }),
            "wrong pulses for byte {byte:#04x}"
        );
    }
}

#[test]
fn source_and_additional_stm32_pin_maps_keep_their_timer_dma_tuples() {
    let b6 = stream_for(OutputPin::B6).config();
    assert_eq!(
        (b6.gpio, b6.gpio_pin, b6.timer, b6.timer_ccr, b6.dma_stream),
        (0x4002_0400, 6, 0x4000_0800, TIM_CCR1, DMA1_BASE + 0x10)
    );

    let b7 = stream_for(OutputPin::B7).config();
    assert_eq!(
        (b7.gpio, b7.gpio_pin, b7.timer, b7.timer_ccr, b7.dma_stream),
        (0x4002_0400, 7, 0x4000_0800, TIM_CCR2, DMA1_BASE + 0x58)
    );

    let c6 = stream_for(OutputPin::C6).config();
    assert_eq!(
        (c6.gpio, c6.gpio_pin, c6.timer, c6.timer_ccr, c6.dma_stream),
        (0x4002_0800, 6, 0x4000_0400, TIM_CCR1, DMA1_BASE + 0x70)
    );
    assert_eq!(c6.timer_dma_source, 0x0200);
    assert_eq!(c6.dma_channel, 0x0a00_0000);
    assert_eq!(c6.dma_flag_shift, 0);

    let c7 = stream_for(OutputPin::C7).config();
    assert_eq!(
        (c7.gpio, c7.gpio_pin, c7.timer, c7.timer_ccr, c7.dma_stream),
        (0x4002_0800, 7, 0x4000_0400, TIM_CCR2, DMA1_BASE + 0x88)
    );
    assert_eq!(c7.timer_dma_source, 0x0400);
    assert_eq!(c7.dma_channel, 0x0a00_0000);
    assert_eq!(c7.dma_flag_shift, 6);
}

#[test]
#[allow(clippy::too_many_lines)]
fn custom_af2_extension_keeps_its_timer_dma_tuple_and_validates_routes() {
    const GPIOA: usize = 0x4002_0000;
    const GPIOB: usize = 0x4002_0400;
    const GPIOC: usize = 0x4002_0800;
    const GPIOD: usize = 0x4002_0c00;
    const TIM3: usize = 0x4000_0400;
    const TIM4: usize = 0x4000_0800;
    const DMA1_TIM3_CH: u32 = 0x0a00_0000;
    const DMA1_TIM4_CH: u32 = 0x0400_0000;

    let valid_routes = [
        (
            GpioPort::A,
            6_u8,
            TimerChannel::Tim3Ch1,
            GPIOA,
            TIM3,
            TIM_CCR1,
            0x0200_u32,
            DMA1_BASE + 0x70,
            DMA1_TIM3_CH,
            0_u32,
        ),
        (
            GpioPort::C,
            6,
            TimerChannel::Tim3Ch1,
            GPIOC,
            TIM3,
            TIM_CCR1,
            0x0200,
            DMA1_BASE + 0x70,
            DMA1_TIM3_CH,
            0,
        ),
        (
            GpioPort::B,
            4,
            TimerChannel::Tim3Ch1,
            GPIOB,
            TIM3,
            TIM_CCR1,
            0x0200,
            DMA1_BASE + 0x70,
            DMA1_TIM3_CH,
            0,
        ),
        (
            GpioPort::A,
            7,
            TimerChannel::Tim3Ch2,
            GPIOA,
            TIM3,
            TIM_CCR2,
            0x0400,
            DMA1_BASE + 0x88,
            DMA1_TIM3_CH,
            6,
        ),
        (
            GpioPort::C,
            7,
            TimerChannel::Tim3Ch2,
            GPIOC,
            TIM3,
            TIM_CCR2,
            0x0400,
            DMA1_BASE + 0x88,
            DMA1_TIM3_CH,
            6,
        ),
        (
            GpioPort::B,
            5,
            TimerChannel::Tim3Ch2,
            GPIOB,
            TIM3,
            TIM_CCR2,
            0x0400,
            DMA1_BASE + 0x88,
            DMA1_TIM3_CH,
            6,
        ),
        (
            GpioPort::B,
            1,
            TimerChannel::Tim3Ch4,
            GPIOB,
            TIM3,
            TIM_CCR4,
            0x1000,
            DMA1_BASE + 0x40,
            DMA1_TIM3_CH,
            16,
        ),
        (
            GpioPort::C,
            9,
            TimerChannel::Tim3Ch4,
            GPIOC,
            TIM3,
            TIM_CCR4,
            0x1000,
            DMA1_BASE + 0x40,
            DMA1_TIM3_CH,
            16,
        ),
        (
            GpioPort::B,
            6,
            TimerChannel::Tim4Ch1,
            GPIOB,
            TIM4,
            TIM_CCR1,
            0x0200,
            DMA1_BASE + 0x10,
            DMA1_TIM4_CH,
            0,
        ),
        (
            GpioPort::D,
            12,
            TimerChannel::Tim4Ch1,
            GPIOD,
            TIM4,
            TIM_CCR1,
            0x0200,
            DMA1_BASE + 0x10,
            DMA1_TIM4_CH,
            0,
        ),
        (
            GpioPort::B,
            7,
            TimerChannel::Tim4Ch2,
            GPIOB,
            TIM4,
            TIM_CCR2,
            0x0400,
            DMA1_BASE + 0x58,
            DMA1_TIM4_CH,
            22,
        ),
        (
            GpioPort::D,
            13,
            TimerChannel::Tim4Ch2,
            GPIOD,
            TIM4,
            TIM_CCR2,
            0x0400,
            DMA1_BASE + 0x58,
            DMA1_TIM4_CH,
            22,
        ),
    ];

    for (port, pin, channel, gpio, timer, ccr, dma_src, stream, dma_ch, flag_shift) in valid_routes
    {
        let custom = CustomOutputPin::for_stm32f4_af2(port, pin, channel)
            .expect("valid STM32F405 AF2 route");
        let hw = stream_for(OutputPin::Custom(custom)).config();
        assert_eq!(
            (
                hw.gpio,
                hw.gpio_pin,
                hw.timer,
                hw.timer_ccr,
                hw.timer_dma_source,
                hw.dma_stream,
                hw.dma_channel,
                hw.dma_flag_shift,
            ),
            (
                gpio,
                u32::from(pin),
                timer,
                ccr,
                dma_src,
                stream,
                dma_ch,
                flag_shift,
            ),
            "unexpected hardware route for {port:?}{pin} / {channel:?}"
        );
    }

    assert!(CustomOutputPin::for_stm32f4_af2(GpioPort::C, 9, TimerChannel::Tim3Ch1).is_none());
    assert!(CustomOutputPin::for_stm32f4_af2(GpioPort::C, 8, TimerChannel::Tim3Ch3).is_none());
    assert!(CustomOutputPin::for_stm32f4_af2(GpioPort::B, 8, TimerChannel::Tim4Ch3).is_none());
}

#[test]
fn every_output_pin_selects_matching_dma1_isr_ifcr_and_flag_shift() {
    const DMA1_LISR: usize = DMA1_BASE;
    const DMA1_HISR: usize = DMA1_BASE + 0x04;
    const DMA1_LIFCR: usize = DMA1_BASE + 0x08;
    const DMA1_HIFCR: usize = DMA1_BASE + 0x0c;

    let custom_c9 = OutputPin::Custom(
        CustomOutputPin::for_stm32f4_af2(GpioPort::C, 9, TimerChannel::Tim3Ch4)
            .expect("PC9 TIM3 CH4 route"),
    );
    let expected = [
        // Streams 0–3 use LISR/LIFCR.
        (OutputPin::B6, DMA1_LISR, DMA1_LIFCR, 0),
        (OutputPin::B7, DMA1_LISR, DMA1_LIFCR, 22),
        (custom_c9, DMA1_LISR, DMA1_LIFCR, 16),
        // Streams 4–5 use HISR/HIFCR.
        (OutputPin::C6, DMA1_HISR, DMA1_HIFCR, 0),
        (OutputPin::C7, DMA1_HISR, DMA1_HIFCR, 6),
    ];

    for (pin, isr, ifcr, flag_shift) in expected {
        let stream = stream_for(pin);
        assert_eq!(
            stream.dma_interrupt_registers(),
            Some((isr, ifcr)),
            "wrong DMA1 ISR/IFCR registers for {pin:?}"
        );
        assert_eq!(
            stream.config().dma_flag_shift,
            flag_shift,
            "wrong DMA1 flag shift for {pin:?}"
        );
    }
}
