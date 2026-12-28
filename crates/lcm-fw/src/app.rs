//! Hardware-agnostic LCM application controller built on `embedded-hal` 1.0.
//!
//! Encapsulates startup chirp, status LED blink cadence, Refloat polling,
//! short-click headlight toggle, stale telemetry standby bar, alarm buzzer
//! cadence, guarded shutdown, and optional `bench-ota` soft-reset trigger.

#![forbid(unsafe_code)]

use crate::power::Shutdown;
use crate::signal::{ActiveInput, ActiveOutput};
use core::marker::PhantomData;
use embedded_hal::delay::DelayNs;
use lcm_core::{Board, BoardProfile, Display, Lights, Link, MAX_FRAME, Telemetry};
use lcm_protocol::recovery::BENCH_REBOOT_FRAME;

/// Frame receive timeout per Refloat poll (`ms`).
pub const POLL_TIMEOUT_MS: u32 = 25;
/// Inter-poll delay at the end of each loop iteration (`ms`).
pub const LOOP_DELAY_MS: u32 = 51;
/// Status LED blink cycle length in loop ticks (wraps explicitly to avoid division on Cortex-M0).
pub const STATUS_BLINK_PERIOD_TICKS: u8 = 20;
/// Active-low status LED stays on for ticks `0..STATUS_BLINK_ON_TICKS`.
pub const STATUS_BLINK_ON_TICKS: u8 = 10;
/// Missed poll iterations before telemetry is considered stale and the standby bar takes over.
pub const STALE_TIMEOUT_TICKS: u8 = 20;
/// Maximum press duration (exclusive, in ticks; ~50..900 ms) treated as a headlight toggle click.
pub const SHORT_CLICK_MAX_TICKS: u8 = 12;
/// Standby headlight brightness percentage while waiting for Refloat telemetry.
pub const STANDBY_HEADLIGHT_PCT: i8 = 25;
/// Soft teal RGB color for the moving standby pixel while waiting for Refloat telemetry.
pub const STANDBY_PIXEL_RGB: [u8; 3] = [0, 32, 24];
/// Right-shift mapping the 20-tick status counter (`0..20`) onto the 10-pixel WS2812 bar.
const STANDBY_BAR_TICK_SHIFT: u8 = 1;
/// Duration of the audible startup chirp (`ms`).
pub const STARTUP_CHIRP_MS: u32 = 40;
/// Duration of the audible shutdown chirp (`ms`).
pub const SHUTDOWN_CHIRP_MS: u32 = 50;
/// Bitmask producing a 2-tick-on / 2-tick-off alarm buzzer cadence from `count`.
pub const ALARM_BUZZER_MASK: u8 = 2;

/// Board-level operations used by [`App`] alongside standard `embedded-hal` pins.
pub trait AppPlatform {
    /// Pet the independent watchdog (`IWDG_KR = 0xAAAA`).
    fn pet_watchdog(&mut self);
    /// Transmit `request` and wait up to `timeout_ms` for one short VESC frame.
    fn exchange_frame(
        &mut self,
        request: &[u8],
        rx: &mut [u8; MAX_FRAME],
        timeout_ms: u32,
    ) -> Option<usize>;
    /// Set headlight/taillight direction (`PC6`/`PC7`) and PWM brightness (`-100..=100`).
    fn set_headlights(&mut self, level: i8);
    /// Push 10 RGB pixels to the WS2812 status bar.
    fn show_pixels(&mut self, pixels: &[[u8; 3]; 10]);
}

/// Standard `embedded-hal` 1.0 peripherals owned by the LCM application loop.
pub struct AppPeripherals<Btn, Led, Buz, D> {
    /// Active-low power button input (`PC3`).
    pub button: Btn,
    /// Active-low status LED output (`PA1`).
    pub status_led: Led,
    /// Active-high buzzer output (`PA3`).
    pub buzzer: Buz,
    /// Blocking millisecond delay (`SysTick`).
    pub delay: D,
}

/// Outcome of one [`App::step`] iteration.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AppStep {
    /// Continue running the foreground loop after the inter-poll delay.
    Continue,
    /// Guarded button-hold shutdown requested (buzzer chirped and LEDs cleared).
    Shutdown,
    /// Bench-only UART OTA reboot frame received; caller should trigger `SYSRESETREQ`.
    SoftReset,
}

/// Result of sampling the power button for one loop tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct ButtonSample {
    pressed: bool,
    short_click: bool,
}

/// Debounces press duration to distinguish short clicks from shutdown holds.
#[derive(Default)]
struct ButtonTracker {
    was_pressed: bool,
    hold_ticks: u8,
}

impl ButtonTracker {
    #[inline(always)]
    const fn new(initially_pressed: bool) -> Self {
        Self {
            was_pressed: initially_pressed,
            hold_ticks: 0,
        }
    }

    #[inline(always)]
    fn sample(&mut self, pressed: bool) -> ButtonSample {
        let short_click = if pressed {
            self.hold_ticks = self.hold_ticks.saturating_add(1);
            false
        } else {
            let clicked =
                self.was_pressed && self.hold_ticks > 0 && self.hold_ticks < SHORT_CLICK_MAX_TICKS;
            self.hold_ticks = 0;
            clicked
        };
        self.was_pressed = pressed;
        ButtonSample {
            pressed,
            short_click,
        }
    }
}

/// Retains the most recently rendered [`Lights`] in place until telemetry goes stale.
struct TelemetryCache {
    stale: u8,
    last_lights: Lights,
}

impl Default for TelemetryCache {
    fn default() -> Self {
        Self {
            stale: STALE_TIMEOUT_TICKS,
            last_lights: Lights::default(),
        }
    }
}

impl TelemetryCache {
    #[inline(always)]
    fn record_sample(&mut self, display: &mut Display, board: Board, sample: &Telemetry) {
        self.stale = 0;
        display.render_into(board, sample, &mut self.last_lights);
    }

    #[inline(always)]
    fn record_disabled(&mut self) {
        // `stale == STALE_TIMEOUT_TICKS` prevents reading `last_lights` until fresh telemetry arrives.
        self.stale = STALE_TIMEOUT_TICKS;
    }

    #[inline(always)]
    fn record_miss(&mut self) {
        self.stale = self.stale.saturating_add(1).min(STALE_TIMEOUT_TICKS);
    }

    #[inline(always)]
    fn active_lights(&self) -> Option<&Lights> {
        (self.stale < STALE_TIMEOUT_TICKS).then_some(&self.last_lights)
    }

    #[inline(always)]
    fn clear_pixels(&mut self) -> &[[u8; 3]; 10] {
        self.last_lights.pixels = [[0; 3]; 10];
        &self.last_lights.pixels
    }
}

/// Tick counter wrapping over `0..STATUS_BLINK_PERIOD_TICKS` without division.
#[derive(Default)]
struct StatusClock {
    tick: u8,
}

impl StatusClock {
    #[inline(always)]
    const fn led_on(&self) -> bool {
        self.tick < STATUS_BLINK_ON_TICKS
    }

    #[inline(always)]
    fn advance(&mut self) {
        // Wrap explicitly to avoid a software divider on Cortex-M0.
        self.tick = if self.tick == STATUS_BLINK_PERIOD_TICKS - 1 {
            0
        } else {
            self.tick + 1
        };
    }

    #[inline(always)]
    const fn alarm_beep_on(&self) -> bool {
        self.tick & ALARM_BUZZER_MASK == 0
    }

    #[inline(always)]
    fn standby_pixel_index(&self) -> usize {
        usize::from(self.tick >> STANDBY_BAR_TICK_SHIFT)
    }
}

/// Foreground LCM application state machine.
///
/// `B` is a zero-sized [`BoardProfile`] marker so LLVM monomorphizes a single
/// board constant and strips unused Refloat poll strings and battery curves.
/// `BENCH_OTA` is a compile-time parameter so production builds completely omit
/// the bench-only reboot frame and unparked-fallback shutdown path.
pub struct App<B: BoardProfile, const BENCH_OTA: bool> {
    _board: PhantomData<B>,
    link: Link,
    display: Display,
    shutdown: Shutdown,
    clock: StatusClock,
    lights_on: bool,
    button: ButtonTracker,
    cache: TelemetryCache,
}

impl<B: BoardProfile, const BENCH_OTA: bool> App<B, BENCH_OTA> {
    /// Create a fresh application controller seeded with the initial button state.
    #[inline(always)]
    #[must_use]
    pub fn new(initially_pressed: bool) -> Self {
        Self {
            _board: PhantomData,
            link: Link::default(),
            display: Display::default(),
            shutdown: Shutdown::default(),
            clock: StatusClock::default(),
            lights_on: true,
            button: ButtonTracker::new(initially_pressed),
            cache: TelemetryCache::default(),
        }
    }

    /// Play the brief startup chirp so boot is audible on hardware.
    #[inline(always)]
    pub fn startup_chirp<P, Buz, D>(&mut self, platform: &mut P, buzzer: &mut Buz, delay: &mut D)
    where
        P: AppPlatform,
        Buz: ActiveOutput,
        D: DelayNs,
    {
        platform.pet_watchdog();
        buzzer.activate();
        delay.delay_ms(STARTUP_CHIRP_MS);
        buzzer.deactivate();
    }

    /// Execute one foreground poll/render iteration (~76 ms nominal period).
    #[inline(always)]
    pub fn step<P, Btn, Led, Buz, D>(
        &mut self,
        platform: &mut P,
        io: &mut AppPeripherals<Btn, Led, Buz, D>,
        frame: &mut [u8; MAX_FRAME],
    ) -> AppStep
    where
        P: AppPlatform,
        Btn: ActiveInput,
        Led: ActiveOutput,
        Buz: ActiveOutput,
        D: DelayNs,
    {
        platform.pet_watchdog();
        io.status_led.set_active(self.clock.led_on());
        self.clock.advance();

        let req = self.link.request(B::BOARD);
        let rx_len = platform.exchange_frame(req, frame, POLL_TIMEOUT_MS);
        let reply = if let Some(n) = rx_len
            && let Some(bytes) = frame.get(..n)
        {
            if BENCH_OTA
                && bytes.len() == BENCH_REBOOT_FRAME.len()
                && bytes.iter().zip(&BENCH_REBOOT_FRAME).all(|(&a, &b)| a == b)
            {
                return AppStep::SoftReset;
            }
            self.link.receive(bytes).ok()
        } else {
            None
        };

        let btn = self.button.sample(io.button.is_active());
        if btn.short_click {
            self.lights_on = !self.lights_on;
        }

        let telemetry = match reply {
            Some(Some(t)) => {
                self.cache.record_sample(&mut self.display, B::BOARD, &t);
                Some(t)
            }
            Some(None) => {
                self.cache.record_disabled();
                None
            }
            None => {
                self.cache.record_miss();
                None
            }
        };

        let should_off = if telemetry.is_some() {
            self.shutdown.sample(btn.pressed, telemetry.as_ref())
        } else {
            // On bench-ota without Refloat running, allow button hold to shut off cleanly.
            self.shutdown.sample_parked(btn.pressed, BENCH_OTA)
        };
        if should_off {
            io.buzzer.activate();
            io.delay.delay_ms(SHUTDOWN_CHIRP_MS);
            io.buzzer.deactivate();
            platform.show_pixels(self.cache.clear_pixels());
            return AppStep::Shutdown;
        }

        if let Some(lights) = self.cache.active_lights() {
            let hl = if self.lights_on { lights.headlight } else { 0 };
            platform.set_headlights(hl);
            platform.show_pixels(&lights.pixels);
            io.buzzer
                .set_active(lights.alarm && self.clock.alarm_beep_on());
        } else {
            // No Refloat telemetry yet (idle / bench): soft standby bar + click-toggleable headlights.
            platform.set_headlights(if self.lights_on {
                STANDBY_HEADLIGHT_PCT
            } else {
                0
            });
            let mut bar = [[0u8; 3]; 10];
            if let Some(pixel) = bar.get_mut(self.clock.standby_pixel_index()) {
                *pixel = STANDBY_PIXEL_RGB;
            }
            platform.show_pixels(&bar);
            io.buzzer.deactivate();
        }

        io.delay.delay_ms(LOOP_DELAY_MS);
        AppStep::Continue
    }
}

#[cfg(test)]
mod tests;
