//! Bare-metal PintV / ADV2 LCM board support on top of [`hk32f030m`].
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
use embedded_hal::digital::{InputPin, OutputPin};
use embedded_hal::pwm::SetDutyCycle;
use hk32f030m::hal::{
    clock::{self, ResetCause},
    gpio::{Input, Output},
    iwdg::Watchdog,
    mmio::{modify, write},
    system,
    tim1::Tim1Ch2Pwm,
    time::{self, SysTickDelay},
    usart::{RxPoll, Usart1},
    ws2812,
};
use hk32f030m::{
    GPIO_AFRL, GPIO_BRR, GPIO_BSRR, GPIO_MODER, GPIO_OSPEEDR, GPIO_OTYPER, GPIO_PUPDR, GPIOA_BASE,
    GPIOB_BASE, GPIOC_BASE, GPIOD_BASE, regs::rcc,
};
use lcm_core::{Board, MAX_FRAME};
use vesc_protocol::push_short_frame_byte;

#[cfg(any(
    feature = "xrv",
    feature = "gtv",
    feature = "adv-p42a",
    feature = "adv-dg40"
))]
compile_error!("the LCM binaries currently support pintv and adv2 board features");

/// Active-low power button input on `PC3`.
pub type PowerButton = Input<GPIOC_BASE, 3>;
/// Active-low status LED output on `PA1`.
pub type StatusLed = Output<GPIOA_BASE, 1>;
/// Active-high power-latch output on `PA2`.
pub type PowerLatch = Output<GPIOA_BASE, 2>;
/// Active-high buzzer output on `PA3`.
pub type Buzzer = Output<GPIOA_BASE, 3>;
/// Reverse headlight/taillight direction output on `PC6`.
pub type HeadlightRev = Output<GPIOC_BASE, 6>;
/// Forward headlight/taillight direction output on `PC7`.
pub type HeadlightFwd = Output<GPIOC_BASE, 7>;

/// Selected board profile for the linked app slot.
pub const SELECTED_BOARD: Board = if cfg!(feature = "adv2") {
    Board::Adv2
} else {
    Board::PintV
};

/// `USART1` baud divider for 115200 baud at 32 MHz PCLK (`32_000_000 / 115_200`).
const USART1_BRR_115200: u32 = 278;
/// SysTick reload for 1 ms ticks at 32 MHz HCLK (`32_000 - 1`).
const SYSTICK_RELOAD_1MS: u32 = 31_999;

/// Set headlight/taillight direction (`PC6`/`PC7`) and `TIM1_CH2` brightness (`PB4`).
pub fn set_headlights(level: i8) {
    // Keep each `GPIOC_BSRR` write in a separate non-inlined function so the
    // static Thumb-1 auditor always sees constant masks without bit 5 (`PC5`).
    #[inline(never)]
    fn enable_forward() {
        let Ok(()) = HeadlightFwd::new().set_high();
    }
    #[inline(never)]
    fn enable_reverse() {
        let Ok(()) = HeadlightRev::new().set_high();
    }

    // SAFETY: `GPIOC_BRR` atomically resets only `PC6` and `PC7`.
    unsafe { write(GPIOC_BASE + GPIO_BRR, (1 << 6) | (1 << 7)) };
    if level == 0 {
        let Ok(()) = Tim1Ch2Pwm.set_duty_cycle(0);
        return;
    }
    if level > 0 {
        enable_forward();
    } else {
        enable_reverse();
    }
    let Ok(()) = Tim1Ch2Pwm.set_duty_cycle(u16::from(level.unsigned_abs().min(100)));
}

/// Bitbang 10 RGB pixels onto the `PD4` WS2812 status bar.
pub fn show_pixels(pixels: &[[u8; 3]; 10]) {
    ws2812::bitbang_10_grb::<GPIOD_BASE, 4>(pixels);
}

/// Drive all outputs to safe idle levels, release `PA2` power latch, and halt.
#[inline(always)]
pub fn power_off() -> ! {
    let Ok(()) = StatusLed::new().set_high();
    let Ok(()) = Buzzer::new().set_low();
    set_headlights(0);
    let Ok(()) = PowerLatch::new().set_low();
    system::halt()
}

/// Receive one short VESC frame (`0x02 <len> <payload> <crc16_be> 0x03`) from
/// `USART1` within `timeout_ms` 1 ms SysTick ticks.
#[inline(never)]
pub fn receive_short_frame(buf: &mut [u8], mut timeout_ms: u32) -> Option<usize> {
    if buf.len() < vesc_protocol::SHORT_FRAME_OVERHEAD {
        return None;
    }
    let mut used = 0;
    while timeout_ms != 0 {
        if time::tick() {
            timeout_ms -= 1;
        }
        let byte = match Usart1::poll_rx() {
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
/// locking `GPIOA..D` via `GPIOx_LCKR` and jumping to an app slot.
pub fn init_loader_hardware() -> ResetCause {
    system::disable_interrupts();
    let cause = clock::read_and_clear_reset_cause();

    // Enable GPIOA..D clocks and APB2 clocks (USART1, TIM1, ADC1) so all
    // LCM peripherals are ready before GPIOx_LCKR locks pin modes.
    clock::enable_clocks(
        rcc::AHBENR_GPIOA_TO_D,
        rcc::APB2ENR_USART1 | rcc::APB2ENR_TIM1 | rcc::APB2ENR_ADC1,
    );

    // SAFETY: loader-only pin setup preserving PB5 (SWCLK), PD5 (SWDIO),
    // and keeping PC5 (charge MOSFET) strictly LOW.
    unsafe {
        // PC3: power button (pull-up input); PC4: ADC1 (AF7 analog);
        // PC5: charge MOSFET (LOW); PC6/PC7: front/rear lights (LOW).
        modify(GPIOC_BASE + GPIO_PUPDR, 3 << 6, 1 << 6);
        write(GPIOC_BASE + GPIO_BRR, 0xe0);
        modify(GPIOC_BASE + GPIO_AFRL, 0x000f_0000, 0x0007_0000);
        modify(GPIOC_BASE + GPIO_MODER, 0xffc0, 0x5700);
    }

    // Wait for physical power button on cold start unless built for bench-ota.
    #[cfg(not(feature = "bench-ota"))]
    if !cause.warm {
        loop {
            let Ok(pressed) = PowerButton::new().is_low();
            if pressed {
                break;
            }
            hk32f030m::cortex_m::asm::nop();
        }
    }

    let Ok(()) = Buzzer::new().set_low();
    // SAFETY: atomically set PA1 (status LED off) and PA2 (power latch on),
    // then configure PA1..PA3 as push-pull outputs.
    unsafe {
        write(GPIOA_BASE + GPIO_BSRR, (1 << 1) | (1 << 2));
        modify(GPIOA_BASE + GPIO_MODER, 0xfc, 0x54);
    }

    clock::init_hsi32();

    // SAFETY: configure PB4 = TIM1_CH2 (AF3) while preserving PB5 (SWCLK).
    unsafe {
        modify(GPIOB_BASE + GPIO_AFRL, 0x000f_0000, 0x0003_0000);
        modify(GPIOB_BASE + GPIO_MODER, 0x0000_0300, 0x0000_0200);
    }
    Tim1Ch2Pwm::init_100hz();

    // SAFETY: PD1/PD6 = USART1 (AF1), PD2/PD3 = ADC1 (AF7 analog), PD4 = WS2812 LOW.
    // PD5 (SWDIO) is strictly preserved.
    unsafe {
        write(GPIOD_BASE + GPIO_BRR, 1 << 4);
        modify(GPIOD_BASE + GPIO_AFRL, 0x0f00_fff0, 0x0100_7710);
        modify(GPIOD_BASE + GPIO_OTYPER, 0x42, 0x40);
        modify(GPIOD_BASE + GPIO_OSPEEDR, 0x0300, 0x0100);
        modify(GPIOD_BASE + GPIO_MODER, 0x33fc, 0x21f8);
    }

    Usart1::init(USART1_BRR_115200);
    time::init_systick(SYSTICK_RELOAD_1MS);
    cause
}

/// Physical HK32F030M LCM platform adapter for [`App`].
struct LcmBoard;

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
        Usart1::write_bytes(request);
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
    let mut board = LcmBoard;
    let mut frame = [0u8; MAX_FRAME];
    let mut io = AppPeripherals {
        button: PowerButton::new(),
        status_led: StatusLed::new(),
        buzzer: Buzzer::new(),
        delay: SysTickDelay,
    };

    let Ok(initially_pressed) = io.button.is_low();
    let mut app = App::<BENCH_OTA>::new(initially_pressed);

    app.startup_chirp(&mut board, &mut io.buzzer, &mut io.delay);

    loop {
        match app.step(SELECTED_BOARD, &mut board, &mut io, &mut frame) {
            AppStep::Continue => {}
            AppStep::Shutdown => power_off(),
            AppStep::SoftReset => system::sys_reset(),
        }
    }
}
