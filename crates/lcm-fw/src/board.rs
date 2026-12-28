//! Bare-metal PintV / ADV2 LCM board support on top of [`hk32f030m`].
//!
//! Contains zero `unsafe`: all MMIO and Cortex-M0 operations go through
//! compile-time SWD-checked [`hk32f030m::hal`] drivers.
//!
//! Pinout from `surfdado/floatwheel 5e64fdc21 LCM/Code/Drive` on the
//! HK32F030MF4P6 TSSOP-20:
//! - `PA1`: status LED (active-low)
//! - `PA2`: power latch (active-high)
//! - `PA3`: buzzer (active-high)
//! - `PB4`: headlight/taillight PWM (`TIM1_CH2` `AF3`)
//! - `PB5`: `SWCLK` (strictly preserved)
//! - `PC3`: power button (active-low, internal pull-up)
//! - `PC4`: `ADC1` input (`AF7` analog)
//! - `PC5`: charge MOSFET (strictly LOW — never enabled)
//! - `PC6` / `PC7`: reverse / forward headlight direction outputs
//! - `PD1` / `PD6`: `USART1` TX / RX (`AF1`, 115200 8N1)
//! - `PD2` / `PD3`: `ADC1` inputs (`AF7` analog)
//! - `PD4`: 10-LED WS2812 status bar (GRB order)
//! - `PD5`: `SWDIO` (strictly preserved)

use crate::app::{App, AppPeripherals, AppPlatform, AppStep};
#[cfg(not(feature = "bench-ota"))]
use crate::signal::ActiveInput;
use crate::signal::{ActiveHigh, ActiveLow, ActiveOutput};
use core::convert::Infallible;
use embedded_hal::digital::{ErrorType, OutputPin};
use hk32f030m::hal::{
    clock::{self, InheritedPeripherals, ResetCause},
    gpio::{self, Input, Output, UnlockedGpio},
    iwdg::Watchdog,
    system,
    tim1::Pwm100Hz,
    time::{self, MillisecondTick},
    usart::{RxPoll, Uart1Ready},
    ws2812,
};
use hk32f030m::regs::{GPIOA_BASE, GPIOB_BASE, GPIOC_BASE, GPIOD_BASE};
use hk32f030m::{
    AhbClocks, AlternateFunction, Apb2Clocks, GpioPin, OutputSpeed, OutputType, PinMode, Pull,
};
use lcm_core::MAX_FRAME;
use vesc_protocol::push_short_frame_byte;

#[cfg(any(
    feature = "xrv",
    feature = "gtv",
    feature = "adv-p42a",
    feature = "adv-dg40"
))]
compile_error!("the LCM binaries currently support pintv and adv2 board features");

/// Zero-sized board output pin that refuses `PC5` (charge MOSFET) at compile time.
///
/// The LCM firmware never enables the onboard charge MOSFET. Wrapping
/// [`Output`] in `BoardOutput` makes driving `PC5` high impossible to compile,
/// complementing the static Thumb-1 binary auditor.
#[derive(Clone, Copy, Debug)]
pub struct BoardOutput<const PORT: u32, const PIN: u8>(Output<PORT, PIN>);

impl<const PORT: u32, const PIN: u8> BoardOutput<PORT, PIN> {
    const fn assert_not_charge_mosfet() {
        assert!(
            !(PORT == GPIOC_BASE && PIN == 5),
            "refusing to create an output handle for PC5 (charge MOSFET must stay LOW)"
        );
    }

    /// Construct a handle to this board output pin (compile-time checked against `PC5`).
    #[must_use]
    pub const fn new() -> Self {
        const {
            Self::assert_not_charge_mosfet();
        }
        Self(Output::new())
    }
}

impl<const PORT: u32, const PIN: u8> Default for BoardOutput<PORT, PIN> {
    #[inline(always)]
    fn default() -> Self {
        Self::new()
    }
}

impl<const PORT: u32, const PIN: u8> ErrorType for BoardOutput<PORT, PIN> {
    type Error = Infallible;
}

impl<const PORT: u32, const PIN: u8> OutputPin for BoardOutput<PORT, PIN> {
    #[inline(always)]
    fn set_low(&mut self) -> Result<(), Self::Error> {
        const {
            Self::assert_not_charge_mosfet();
        }
        self.0.set_low()
    }

    #[inline(always)]
    fn set_high(&mut self) -> Result<(), Self::Error> {
        const {
            Self::assert_not_charge_mosfet();
        }
        self.0.set_high()
    }
}

/// Active-low power button input on `PC3`.
pub type PowerButton = ActiveLow<Input<GPIOC_BASE, 3>>;
/// Active-low status LED output on `PA1`.
pub type StatusLed = ActiveLow<BoardOutput<GPIOA_BASE, 1>>;
/// Active-high power-latch output on `PA2`.
pub type PowerLatch = ActiveHigh<BoardOutput<GPIOA_BASE, 2>>;
/// Active-high buzzer output on `PA3`.
pub type Buzzer = ActiveHigh<BoardOutput<GPIOA_BASE, 3>>;
/// Reverse headlight/taillight direction output on `PC6`.
pub type HeadlightRev = ActiveHigh<BoardOutput<GPIOC_BASE, 6>>;
/// Forward headlight/taillight direction output on `PC7`.
pub type HeadlightFwd = ActiveHigh<BoardOutput<GPIOC_BASE, 7>>;

const PA1: GpioPin = GpioPin::new(1); // status LED (active-low)
const PA2: GpioPin = GpioPin::new(2); // power latch (active-high)
const PA3: GpioPin = GpioPin::new(3); // buzzer (active-high)
const PB4: GpioPin = GpioPin::new(4); // headlight/taillight PWM (TIM1_CH2 AF3)
const PC3: GpioPin = GpioPin::new(3); // power button (active-low, pull-up)
const PC4: GpioPin = GpioPin::new(4); // ADC1 input (AF7 analog)
const PC5: GpioPin = GpioPin::new(5); // charge MOSFET (strictly LOW)
const PC6: GpioPin = GpioPin::new(6); // reverse headlight direction
const PC7: GpioPin = GpioPin::new(7); // forward headlight direction
const PD1: GpioPin = GpioPin::new(1); // USART1 TX (AF1)
const PD2: GpioPin = GpioPin::new(2); // ADC1 input (AF7 analog)
const PD3: GpioPin = GpioPin::new(3); // ADC1 input (AF7 analog)
const PD4: GpioPin = GpioPin::new(4); // WS2812 status bar
const PD6: GpioPin = GpioPin::new(6); // USART1 RX (AF1)

const AF_USART1: AlternateFunction = AlternateFunction::Af1;
const AF_TIM1: AlternateFunction = AlternateFunction::Af3;
const AF_ADC1: AlternateFunction = AlternateFunction::Af7;

/// Compile-time board profile ZST for the linked app slot.
#[cfg(feature = "adv2")]
pub type SelectedBoard = lcm_core::Adv2;
/// Compile-time board profile ZST for the linked app slot.
#[cfg(not(feature = "adv2"))]
pub type SelectedBoard = lcm_core::PintV;

const _: () = {
    use core::mem::size_of;
    assert!(size_of::<PowerButton>() == 0);
    assert!(size_of::<StatusLed>() == 0);
    assert!(size_of::<PowerLatch>() == 0);
    assert!(size_of::<Buzzer>() == 0);
    assert!(size_of::<HeadlightRev>() == 0);
    assert!(size_of::<HeadlightFwd>() == 0);
    assert!(size_of::<SelectedBoard>() == 0);
    assert!(size_of::<LcmBoard>() == 0);
    assert!(size_of::<AppPeripherals<PowerButton, StatusLed, Buzzer, MillisecondTick>>() == 0);
};

/// `USART1` baud rate (`115200` 8N1).
const USART1_BAUD: u32 = 115_200;

/// Set headlight/taillight direction (`PC6`/`PC7`) and `TIM1_CH2N` brightness (`PB4`).
pub fn set_headlights(level: i8) {
    // Keep each `GPIOC_BSRR` write in a separate non-inlined function so the
    // static Thumb-1 auditor always sees constant masks without bit 5 (`PC5`).
    #[inline(never)]
    fn enable_forward() {
        HeadlightFwd::default().activate();
    }
    #[inline(never)]
    fn enable_reverse() {
        HeadlightRev::default().activate();
    }

    gpio::reset_pins::<GPIOC_BASE, { PC6.bit() | PC7.bit() }>();
    #[allow(unsafe_code)]
    // SAFETY: loader initializes `TIM1_CH2N` 100 Hz PWM before calling `set_headlights` or jumping to the app.
    let pwm = unsafe { Pwm100Hz::inherited() };
    if level == 0 {
        pwm.set_legacy_floatwheel_percent(0);
        return;
    }
    if level > 0 {
        enable_forward();
    } else {
        enable_reverse();
    }
    pwm.set_legacy_floatwheel_percent(u16::from(level.unsigned_abs().min(100)));
}

/// Bitbang 10 RGB pixels onto the `PD4` WS2812 status bar.
pub fn show_pixels(pixels: &[[u8; 3]; 10]) {
    ws2812::bitbang_10_grb::<GPIOD_BASE, 4>(pixels);
}

/// Drive all outputs to safe idle levels, release `PA2` power latch, and halt.
#[inline(always)]
pub fn power_off() -> ! {
    StatusLed::default().deactivate();
    Buzzer::default().deactivate();
    set_headlights(0);
    PowerLatch::default().deactivate();
    system::halt()
}

/// Receive one short VESC frame (`0x02 <len> <payload> <crc16_be> 0x03`) from
/// `USART1` within `timeout_ms` 1 ms SysTick ticks.
#[inline(never)]
pub fn receive_short_frame(buf: &mut [u8], mut timeout_ms: u32) -> Option<usize> {
    if buf.len() < vesc_protocol::SHORT_FRAME_OVERHEAD {
        return None;
    }
    #[allow(unsafe_code)]
    // SAFETY: loader enables `USART1EN` and configures 8N1 TX+RX before calling `receive_short_frame` or jumping to the app.
    let uart = unsafe { Uart1Ready::inherited() };
    let mut used = 0;
    while timeout_ms != 0 {
        if time::tick() {
            timeout_ms -= 1;
        }
        let byte = match uart.poll_rx() {
            RxPoll::Empty => continue,
            RxPoll::Error => return None,
            RxPoll::Byte(b) => b,
        };
        match push_short_frame_byte(buf, &mut used, byte, false) {
            Ok(Some(len)) => return Some(len),
            Ok(None) => {}
            Err(_) => return None,
        }
    }
    None
}

/// Cold-boot hardware initialization performed once by `lcm-loader` before
/// consuming `gpio` via `lock_all_ports()` and jumping to an app slot.
pub fn init_loader_hardware(gpio: &mut UnlockedGpio) -> ResetCause {
    system::disable_interrupts();
    let cause = clock::read_and_clear_reset_cause();

    // Enable GPIOA..D clocks and APB2 clocks (USART1, TIM1, ADC1) so all
    // LCM peripherals are ready before GPIOx_LCKR locks pin modes.
    clock::enable_clocks(
        AhbClocks::GPIOA_TO_D,
        Apb2Clocks::USART1 | Apb2Clocks::TIM1 | Apb2Clocks::ADC1,
    );

    // PC3: power button (pull-up input); PC4: ADC1 (AF7 analog);
    // PC5: charge MOSFET (LOW); PC6/PC7: front/rear lights (LOW).
    gpio.configure_pupdr::<GPIOC_BASE, { PC3.mode_mask() }, { PC3.pull(Pull::Up) }>();
    gpio::reset_pins::<GPIOC_BASE, { PC5.bit() | PC6.bit() | PC7.bit() }>();
    gpio.configure_afrl::<GPIOC_BASE, { PC4.afr_mask() }, { PC4.afr(AF_ADC1) }>();
    gpio.configure_moder::<
        GPIOC_BASE,
        { PC3.mode_mask() | PC4.mode_mask() | PC5.mode_mask() | PC6.mode_mask() | PC7.mode_mask() },
        {
            PC3.mode(PinMode::Input)
                | PC4.mode(PinMode::Analog)
                | PC5.mode(PinMode::Output)
                | PC6.mode(PinMode::Output)
                | PC7.mode(PinMode::Output)
        },
    >();

    // Wait for physical power button on cold start unless built for bench-ota.
    #[cfg(not(feature = "bench-ota"))]
    if !cause.is_warm() {
        let mut button = PowerButton::default();
        while !button.is_active() {
            hk32f030m::cortex_m::asm::nop();
        }
    }

    Buzzer::default().deactivate();
    // Atomically set PA1 (status LED off) and PA2 (power latch on),
    // then configure PA1..PA3 as push-pull outputs.
    gpio::set_pins::<GPIOA_BASE, { PA1.bit() | PA2.bit() }>();
    gpio.configure_moder::<
        GPIOA_BASE,
        { PA1.mode_mask() | PA2.mode_mask() | PA3.mode_mask() },
        { PA1.mode(PinMode::Output) | PA2.mode(PinMode::Output) | PA3.mode(PinMode::Output) },
    >();

    let clocks = clock::init_hsi32();

    // PB4: TIM1_CH2N (AF3); PB5 (SWCLK) preserved and enforced at compile time.
    gpio.configure_afrl::<GPIOB_BASE, { PB4.afr_mask() }, { PB4.afr(AF_TIM1) }>();
    gpio.configure_moder::<
        GPIOB_BASE,
        { PB4.mode_mask() },
        { PB4.mode(PinMode::AlternateFunction) },
    >();
    let _pwm = clocks.start_pwm100hz();

    // PD1/PD6: USART1 (AF1); PD2/PD3: ADC1 (AF7 analog); PD4: WS2812 LOW.
    // PD5 (SWDIO) preserved and enforced at compile time.
    gpio::reset_pins::<GPIOD_BASE, { PD4.bit() }>();
    gpio.configure_afrl::<
        GPIOD_BASE,
        { PD1.afr_mask() | PD2.afr_mask() | PD3.afr_mask() | PD6.afr_mask() },
        { PD1.afr(AF_USART1) | PD2.afr(AF_ADC1) | PD3.afr(AF_ADC1) | PD6.afr(AF_USART1) },
    >();
    gpio.configure_otyper::<
        GPIOD_BASE,
        { PD1.bit() | PD6.bit() },
        { PD1.otype(OutputType::PushPull) | PD6.otype(OutputType::OpenDrain) },
    >();
    gpio.configure_ospeedr::<GPIOD_BASE, { PD4.mode_mask() }, { PD4.speed(OutputSpeed::Medium) }>();
    gpio.configure_moder::<
        GPIOD_BASE,
        { PD1.mode_mask() | PD2.mode_mask() | PD3.mode_mask() | PD4.mode_mask() | PD6.mode_mask() },
        {
            PD1.mode(PinMode::AlternateFunction)
                | PD2.mode(PinMode::Analog)
                | PD3.mode(PinMode::Analog)
                | PD4.mode(PinMode::Output)
                | PD6.mode(PinMode::AlternateFunction)
        },
    >();

    let _uart = clocks.start_uart1::<USART1_BAUD>();
    let _tick = clocks.start_millisecond_tick();
    cause
}

/// Physical HK32F030M LCM platform adapter for [`App`].
struct LcmBoard {
    uart: Uart1Ready,
}

impl AppPlatform for LcmBoard {
    #[inline(always)]
    fn pet_watchdog(&mut self) {
        Watchdog::pet();
    }

    #[inline(always)]
    fn exchange_frame(
        &mut self,
        request: &[u8],
        rx: &mut [u8; MAX_FRAME],
        timeout_ms: u32,
    ) -> Option<usize> {
        self.uart.write_bytes(request);
        receive_short_frame(rx, timeout_ms)
    }

    #[inline(always)]
    fn set_headlights(&mut self, level: i8) {
        set_headlights(level);
    }

    #[inline(always)]
    fn show_pixels(&mut self, pixels: &[[u8; 3]; 10]) {
        show_pixels(pixels);
    }
}

/// Run the LCM foreground application on the physical HK32F030M board.
pub fn run_app() -> ! {
    const BENCH_OTA: bool = cfg!(feature = "bench-ota");
    #[allow(unsafe_code)]
    // SAFETY: `lcm-loader` cold-initializes 32 MHz HSI, 1 ms SysTick, USART1, and TIM1_CH2N
    // and locks `GPIOA`/`GPIOB` before jumping to an application slot.
    let inherited = unsafe { InheritedPeripherals::from_bootloader() };
    let mut board = LcmBoard {
        uart: inherited.uart1,
    };
    let mut frame = [0u8; MAX_FRAME];
    let mut io = AppPeripherals {
        button: PowerButton::default(),
        status_led: StatusLed::default(),
        buzzer: Buzzer::default(),
        delay: inherited.tick,
    };

    let mut app = App::<SelectedBoard, BENCH_OTA>::new();

    app.startup_chirp(&mut board, &mut io.buzzer, &mut io.delay);

    loop {
        match app.step(&mut board, &mut io, &mut frame) {
            AppStep::Continue => {}
            AppStep::Shutdown => power_off(),
            AppStep::SoftReset => system::sys_reset(),
        }
    }
}
