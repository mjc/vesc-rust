//! Bare-metal PintV / ADV2 LCM board support on top of [`hk32f030m`].
//!
//! Raw MMIO and Cortex-M0 operations stay encapsulated inside [`hk32f030m`];
//! this module uses compile-time SWD-checked [`hk32f030m::hal`] drivers and
//! [`PortConfig`] masks, with [`InheritedPeripherals::from_bootloader`] in
//! [`run_app`] as the single `unsafe` peripheral-claim boundary in this module.
//!
//! Pinout from `surfdado/floatwheel 5e64fdc21 LCM/Code/Drive` on the
//! HK32F030MF4P6 TSSOP-20:
//! - `PA1`: status LED (active-low)
//! - `PA2`: power latch (active-high)
//! - `PA3`: buzzer (active-high)
//! - `PB4`: headlight/taillight PWM (`TIM1_CH2N` `AF3`)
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
    time::MillisecondTick,
    usart::{RxPoll, Uart1Ready},
    ws2812,
};
use hk32f030m::regs::{GPIOA_BASE, GPIOB_BASE, GPIOC_BASE, GPIOD_BASE, Pin, PortConfig};
use hk32f030m::{AhbClocks, AlternateFunction, Apb2Clocks, OutputSpeed, OutputType, PinMode, Pull};
use lcm_core::{Headlight, HeadlightDrive, MAX_FRAME};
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

/// Zero-sized peripheral capabilities initialized once by [`init_loader_hardware`].
#[derive(Debug)]
pub struct LoaderPeripherals {
    /// Free-running 1 ms `SysTick` timer.
    pub tick: MillisecondTick,
    /// Polled `USART1` (`115200` 8N1).
    pub uart1: Uart1Ready,
    /// `TIM1_CH2N` 100 Hz inverted headlight PWM (`PB4 AF3`).
    pub pwm: Pwm100Hz,
}

const PA1: Pin<GPIOA_BASE, 1> = Pin::new(); // status LED (active-low)
const PA2: Pin<GPIOA_BASE, 2> = Pin::new(); // power latch (active-high)
const PC5: Pin<GPIOC_BASE, 5> = Pin::new(); // charge MOSFET (strictly LOW)
const PC6: Pin<GPIOC_BASE, 6> = Pin::new(); // reverse headlight direction
const PC7: Pin<GPIOC_BASE, 7> = Pin::new(); // forward headlight direction
const PD4: Pin<GPIOD_BASE, 4> = Pin::new(); // WS2812 status bar

const AF_USART1: AlternateFunction = AlternateFunction::Af1;
const AF_TIM1: AlternateFunction = AlternateFunction::Af3;
const AF_ADC1: AlternateFunction = AlternateFunction::Af7;

/// `GPIOA`: `PA1` status LED, `PA2` power latch, `PA3` buzzer (all outputs).
const PORT_A: PortConfig<GPIOA_BASE> = PortConfig::empty()
    .mode::<1>(PinMode::Output)
    .mode::<2>(PinMode::Output)
    .mode::<3>(PinMode::Output);

/// `GPIOB`: `PB4` `TIM1_CH2N` (`AF3`); `PB5` (`SWCLK`) preserved at compile time.
const PORT_B: PortConfig<GPIOB_BASE> = PortConfig::empty()
    .alternate::<4>(AF_TIM1)
    .mode::<4>(PinMode::AlternateFunction);

/// `GPIOC`: `PC3` power button (pull-up input), `PC4` `ADC1` (`AF7` analog),
/// `PC5` charge MOSFET (output, kept LOW), `PC6`/`PC7` headlight directions (outputs).
const PORT_C: PortConfig<GPIOC_BASE> = PortConfig::empty()
    .pull::<3>(Pull::Up)
    .mode::<3>(PinMode::Input)
    .alternate::<4>(AF_ADC1)
    .mode::<4>(PinMode::Analog)
    .mode::<5>(PinMode::Output)
    .mode::<6>(PinMode::Output)
    .mode::<7>(PinMode::Output);

/// `GPIOD`: `PD1`/`PD6` `USART1` (`AF1`, TX push-pull / RX open-drain),
/// `PD2`/`PD3` `ADC1` (`AF7` analog), `PD4` WS2812 (medium-speed output);
/// `PD5` (`SWDIO`) preserved at compile time.
const PORT_D: PortConfig<GPIOD_BASE> = PortConfig::empty()
    .alternate::<1>(AF_USART1)
    .otype::<1>(OutputType::PushPull)
    .mode::<1>(PinMode::AlternateFunction)
    .alternate::<2>(AF_ADC1)
    .mode::<2>(PinMode::Analog)
    .alternate::<3>(AF_ADC1)
    .mode::<3>(PinMode::Analog)
    .speed::<4>(OutputSpeed::Medium)
    .mode::<4>(PinMode::Output)
    .alternate::<6>(AF_USART1)
    .otype::<6>(OutputType::OpenDrain)
    .mode::<6>(PinMode::AlternateFunction);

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
    assert!(size_of::<LoaderPeripherals>() == 0);
};

/// `USART1` baud rate (`115200` 8N1).
const USART1_BAUD: u32 = 115_200;

/// Set headlight/taillight direction (`PC6`/`PC7`) and `TIM1_CH2N` brightness (`PB4`).
pub fn set_headlights(pwm: &Pwm100Hz, level: Headlight) {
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
    let duty = match level.drive() {
        HeadlightDrive::Off => 0,
        HeadlightDrive::Forward(pct) => {
            enable_forward();
            u16::from(pct.get())
        }
        HeadlightDrive::Reverse(pct) => {
            enable_reverse();
            u16::from(pct.get())
        }
    };
    pwm.set_legacy_floatwheel_percent(duty);
}

/// Bitbang 10 RGB pixels onto the `PD4` WS2812 status bar.
pub fn show_pixels(pixels: &[[u8; 3]; 10]) {
    ws2812::bitbang_10_grb::<GPIOD_BASE, 4>(pixels);
}

/// Default timeout (`ms`) for transmitting one short recovery or poll frame.
pub const TX_TIMEOUT_MS: u32 = 10;
/// Maximum consecutive reads performed by [`drain_rx`] so a permanently faulted
/// RX line cannot spin forever without returning to the watchdog loop.
const MAX_DRAIN_POLLS: u8 = 64;

/// Drain stale RX bytes and clear pending `USART1_ISR` line errors before TX.
#[inline(never)]
pub fn drain_rx(uart: &Uart1Ready) {
    let mut remaining = MAX_DRAIN_POLLS;
    while remaining != 0 {
        match uart.poll_rx() {
            RxPoll::Empty => return,
            RxPoll::Byte(_) | RxPoll::Error => remaining -= 1,
        }
    }
}

/// Transmit `bytes` over `USART1` using a bounded `SysTick` timeout.
///
/// Returns `false` if `TXE` stalls past `timeout_ms` ticks.
#[inline(never)]
pub fn write_bytes_timeout(
    uart: &Uart1Ready,
    tick: &MillisecondTick,
    bytes: &[u8],
    mut timeout_ms: u32,
) -> bool {
    for &b in bytes {
        while !uart.try_write_byte(b) {
            if timeout_ms == 0 {
                return false;
            }
            if tick.tick() {
                timeout_ms -= 1;
            }
        }
    }
    true
}

/// Drive all outputs to safe idle levels, release `PA2` power latch, and keep
/// petting `IWDG` so holding the button or an external rail past 3 s after
/// shutdown cannot trigger a watchdog warm reboot.
#[inline(always)]
pub fn power_off(pwm: &Pwm100Hz) -> ! {
    StatusLed::default().deactivate();
    Buzzer::default().deactivate();
    set_headlights(pwm, Headlight::OFF);
    PowerLatch::default().deactivate();
    loop {
        Watchdog::pet();
        hk32f030m::cortex_m::asm::nop();
    }
}

/// Receive one short VESC frame (`0x02 <len> <payload> <crc16_be> 0x03`) from
/// `USART1` within `timeout_ms` 1 ms SysTick ticks.
#[inline(never)]
pub fn receive_short_frame(
    uart: &Uart1Ready,
    tick: &MillisecondTick,
    buf: &mut [u8],
    mut timeout_ms: u32,
) -> Option<usize> {
    if buf.len() < vesc_protocol::SHORT_FRAME_OVERHEAD {
        return None;
    }
    let mut used = 0;
    while timeout_ms != 0 {
        if tick.tick() {
            timeout_ms -= 1;
        }
        let byte = match uart.poll_rx() {
            RxPoll::Empty => continue,
            RxPoll::Error => {
                used = 0;
                continue;
            }
            RxPoll::Byte(b) => b,
        };
        match push_short_frame_byte(buf, &mut used, byte, false) {
            Ok(Some(len)) => return Some(len),
            Ok(None) => {}
            Err(_) => used = 0,
        }
    }
    None
}

/// Cold-boot hardware initialization performed once by `lcm-loader` before
/// consuming `gpio` via `lock_all_ports()` and jumping to an app slot.
pub fn init_loader_hardware(gpio: &mut UnlockedGpio) -> (ResetCause, LoaderPeripherals) {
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
    gpio.configure_pupdr::<GPIOC_BASE, { PORT_C.pupdr().clear() }, { PORT_C.pupdr().set() }>();
    gpio::reset_pins::<GPIOC_BASE, { PC5.bit() | PC6.bit() | PC7.bit() }>();
    gpio.configure_afrl::<GPIOC_BASE, { PORT_C.afrl().clear() }, { PORT_C.afrl().set() }>();
    gpio.configure_moder::<GPIOC_BASE, { PORT_C.moder().clear() }, { PORT_C.moder().set() }>();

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
    gpio.configure_moder::<GPIOA_BASE, { PORT_A.moder().clear() }, { PORT_A.moder().set() }>();

    let clocks = clock::init_hsi32();

    // PB4: TIM1_CH2N (AF3); PB5 (SWCLK) preserved and enforced at compile time.
    gpio.configure_afrl::<GPIOB_BASE, { PORT_B.afrl().clear() }, { PORT_B.afrl().set() }>();
    gpio.configure_moder::<GPIOB_BASE, { PORT_B.moder().clear() }, { PORT_B.moder().set() }>();
    let pwm = clocks.start_pwm100hz();

    // PD1/PD6: USART1 (AF1); PD2/PD3: ADC1 (AF7 analog); PD4: WS2812 LOW.
    // PD5 (SWDIO) preserved and enforced at compile time.
    gpio::reset_pins::<GPIOD_BASE, { PD4.bit() }>();
    gpio.configure_afrl::<GPIOD_BASE, { PORT_D.afrl().clear() }, { PORT_D.afrl().set() }>();
    gpio.configure_otyper::<GPIOD_BASE, { PORT_D.otyper().clear() }, { PORT_D.otyper().set() }>();
    gpio.configure_ospeedr::<GPIOD_BASE, { PORT_D.ospeedr().clear() }, { PORT_D.ospeedr().set() }>(
    );
    gpio.configure_moder::<GPIOD_BASE, { PORT_D.moder().clear() }, { PORT_D.moder().set() }>();

    let uart1 = clocks.start_uart1::<USART1_BAUD>();
    let tick = clocks.start_millisecond_tick();
    (cause, LoaderPeripherals { tick, uart1, pwm })
}

/// Physical HK32F030M LCM platform adapter for [`App`].
struct LcmBoard<'a> {
    uart: Uart1Ready,
    tick: &'a MillisecondTick,
    pwm: Pwm100Hz,
}

impl AppPlatform for LcmBoard<'_> {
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
        drain_rx(&self.uart);
        if !write_bytes_timeout(&self.uart, self.tick, request, TX_TIMEOUT_MS) {
            return None;
        }
        receive_short_frame(&self.uart, self.tick, rx, timeout_ms)
    }

    #[inline(always)]
    fn set_headlights(&mut self, level: Headlight) {
        set_headlights(&self.pwm, level);
    }

    #[inline(always)]
    fn show_pixels(&mut self, pixels: &[[u8; 3]; 10]) {
        show_pixels(pixels);
    }
}

/// Run the LCM foreground application on the physical HK32F030M board.
pub fn run_app() -> ! {
    const BENCH_OTA: bool = cfg!(feature = "bench-ota");
    #[expect(
        unsafe_code,
        reason = "claim bootloader-initialized ZST peripheral handles"
    )]
    // SAFETY: `lcm-loader` cold-initializes 32 MHz HSI, 1 ms SysTick, USART1, and TIM1_CH2N
    // and locks `GPIOA`/`GPIOB` before jumping to an application slot.
    let inherited = unsafe { InheritedPeripherals::from_bootloader() };
    let mut board = LcmBoard {
        uart: inherited.uart1,
        tick: &inherited.tick,
        pwm: inherited.pwm,
    };
    let mut frame = [0u8; MAX_FRAME];
    let mut io = AppPeripherals {
        button: PowerButton::default(),
        status_led: StatusLed::default(),
        buzzer: Buzzer::default(),
        delay: &inherited.tick,
    };

    let mut app = App::<SelectedBoard, BENCH_OTA>::new();

    app.startup_chirp(&mut board, &mut io.buzzer, &mut io.delay);

    loop {
        match app.step(&mut board, &mut io, &mut frame) {
            AppStep::Continue => {}
            AppStep::Shutdown => power_off(&board.pwm),
            AppStep::SoftReset => system::sys_reset(),
        }
    }
}

const fn assert_port_swd_safe<const PORT: u32>(cfg: PortConfig<PORT>) {
    use hk32f030m::regs::{is_swd_safe_1bit, is_swd_safe_2bit, is_swd_safe_afrh, is_swd_safe_afrl};
    assert!(is_swd_safe_2bit(
        PORT,
        cfg.moder().clear(),
        cfg.moder().set()
    ));
    assert!(is_swd_safe_1bit(
        PORT,
        cfg.otyper().clear(),
        cfg.otyper().set()
    ));
    assert!(is_swd_safe_2bit(
        PORT,
        cfg.ospeedr().clear(),
        cfg.ospeedr().set()
    ));
    assert!(is_swd_safe_2bit(
        PORT,
        cfg.pupdr().clear(),
        cfg.pupdr().set()
    ));
    assert!(is_swd_safe_afrl(PORT, cfg.afrl().clear(), cfg.afrl().set()));
    assert!(is_swd_safe_afrh(PORT, cfg.afrh().clear(), cfg.afrh().set()));
}

const _: () = {
    assert!(PORT_A.moder().clear() == 0x00fc && PORT_A.moder().set() == 0x0054);
    assert!(PORT_A.otyper().is_empty() && PORT_A.ospeedr().is_empty());
    assert!(PORT_A.pupdr().is_empty() && PORT_A.afrl().is_empty() && PORT_A.afrh().is_empty());
    assert_port_swd_safe(PORT_A);

    assert!(PORT_B.afrl().clear() == 0x000f_0000 && PORT_B.afrl().set() == 0x0003_0000);
    assert!(PORT_B.moder().clear() == 0x0300 && PORT_B.moder().set() == 0x0200);
    assert!(PORT_B.otyper().is_empty() && PORT_B.ospeedr().is_empty());
    assert!(PORT_B.pupdr().is_empty() && PORT_B.afrh().is_empty());
    assert_port_swd_safe(PORT_B);

    assert!(PORT_C.pupdr().clear() == 0x00c0 && PORT_C.pupdr().set() == 0x0040);
    assert!(PORT_C.afrl().clear() == 0x000f_0000 && PORT_C.afrl().set() == 0x0007_0000);
    assert!(PORT_C.moder().clear() == 0xffc0 && PORT_C.moder().set() == 0x5700);
    assert!(PORT_C.otyper().is_empty() && PORT_C.ospeedr().is_empty() && PORT_C.afrh().is_empty());
    assert!(PORT_C.moder().clear() & PC5.mode_mask() == PC5.mode_mask());
    assert!(PORT_C.moder().set() & PC5.mode_mask() == PC5.mode(PinMode::Output));
    assert!(PORT_C.pupdr().clear() & PC5.mode_mask() == 0);
    assert!(PORT_C.afrl().clear() & PC5.afr_mask() == 0);
    assert_port_swd_safe(PORT_C);

    assert!(PORT_D.afrl().clear() == 0x0f00_fff0 && PORT_D.afrl().set() == 0x0100_7710);
    assert!(PORT_D.otyper().clear() == 0x0042 && PORT_D.otyper().set() == 0x0040);
    assert!(PORT_D.ospeedr().clear() == 0x0300 && PORT_D.ospeedr().set() == 0x0100);
    assert!(PORT_D.moder().clear() == 0x33fc && PORT_D.moder().set() == 0x21f8);
    assert!(PORT_D.pupdr().is_empty() && PORT_D.afrh().is_empty());
    assert_port_swd_safe(PORT_D);
};
