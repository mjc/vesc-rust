//! Hardware-agnostic LCM application controller built on `embedded-hal` 1.0.
//!
//! Encapsulates startup chirp, status LED blink cadence, Refloat polling,
//! short-click headlight toggle, stale telemetry standby bar, alarm buzzer
//! cadence, guarded shutdown, and optional `bench-ota` soft-reset trigger.

#![forbid(unsafe_code)]

use crate::power::Shutdown;
use core::convert::Infallible;
use embedded_hal::delay::DelayNs;
use embedded_hal::digital::{InputPin, OutputPin, PinState};
use lcm_core::{Board, Display, Lights, Link, MAX_FRAME};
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

/// Foreground LCM application state machine.
///
/// `BENCH_OTA` is a compile-time parameter so production builds completely omit
/// the bench-only reboot frame and unparked-fallback shutdown path.
pub struct App<const BENCH_OTA: bool> {
    link: Link,
    display: Display,
    shutdown: Shutdown,
    count: u8,
    lights_on: bool,
    was_pressed: bool,
    hold_ticks: u8,
    stale: u8,
    last_lights: Lights,
}

impl<const BENCH_OTA: bool> App<BENCH_OTA> {
    /// Create a fresh application controller seeded with the initial button state.
    #[inline(always)]
    #[must_use]
    pub fn new(initially_pressed: bool) -> Self {
        Self {
            link: Link::default(),
            display: Display::default(),
            shutdown: Shutdown::default(),
            count: 0,
            lights_on: true,
            was_pressed: initially_pressed,
            hold_ticks: 0,
            stale: STALE_TIMEOUT_TICKS,
            last_lights: Lights::default(),
        }
    }

    /// Play the brief startup chirp so boot is audible on hardware.
    #[inline(always)]
    pub fn startup_chirp<P, B, D>(&mut self, platform: &mut P, buzzer: &mut B, delay: &mut D)
    where
        P: AppPlatform,
        B: OutputPin<Error = Infallible>,
        D: DelayNs,
    {
        platform.pet_watchdog();
        let Ok(()) = buzzer.set_high();
        delay.delay_ms(STARTUP_CHIRP_MS);
        let Ok(()) = buzzer.set_low();
    }

    #[inline(always)]
    fn update_button(&mut self, pressed: bool) {
        if pressed {
            self.hold_ticks = self.hold_ticks.saturating_add(1);
        } else {
            // Short click toggles headlights on release.
            if self.was_pressed && self.hold_ticks > 0 && self.hold_ticks < SHORT_CLICK_MAX_TICKS {
                self.lights_on = !self.lights_on;
            }
            self.hold_ticks = 0;
        }
        self.was_pressed = pressed;
    }

    #[inline(always)]
    fn set_standby_pixel(count: u8, bar: &mut [[u8; 3]; 10]) {
        if let Some(pixel) = bar.get_mut(usize::from(count >> STANDBY_BAR_TICK_SHIFT)) {
            *pixel = STANDBY_PIXEL_RGB;
        }
    }

    /// Execute one foreground poll/render iteration (~76 ms nominal period).
    #[inline(always)]
    pub fn step<P, Btn, Led, Buz, D>(
        &mut self,
        board: Board,
        platform: &mut P,
        io: &mut AppPeripherals<Btn, Led, Buz, D>,
        frame: &mut [u8; MAX_FRAME],
    ) -> AppStep
    where
        P: AppPlatform,
        Btn: InputPin<Error = Infallible>,
        Led: OutputPin<Error = Infallible>,
        Buz: OutputPin<Error = Infallible>,
        D: DelayNs,
    {
        platform.pet_watchdog();
        // PA1 status LED is active-low: low turns it on for ticks 0..STATUS_BLINK_ON_TICKS.
        let Ok(()) = io
            .status_led
            .set_state(PinState::from(self.count >= STATUS_BLINK_ON_TICKS));
        // Wrap explicitly to avoid a software divider on Cortex-M0.
        self.count = if self.count == STATUS_BLINK_PERIOD_TICKS - 1 {
            0
        } else {
            self.count + 1
        };

        let req = self.link.request(board);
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

        let Ok(btn) = io.button.is_low();
        self.update_button(btn);

        let telemetry = match reply {
            Some(Some(t)) => {
                self.stale = 0;
                self.display.render_into(board, &t, &mut self.last_lights);
                Some(t)
            }
            Some(None) => {
                // `stale == STALE_TIMEOUT_TICKS` prevents reading `last_lights` until fresh telemetry arrives.
                self.stale = STALE_TIMEOUT_TICKS;
                None
            }
            None => {
                self.stale = self.stale.saturating_add(1).min(STALE_TIMEOUT_TICKS);
                None
            }
        };

        let should_off = if telemetry.is_some() {
            self.shutdown.sample(btn, telemetry.as_ref())
        } else {
            // On bench-ota without Refloat running, allow button hold to shut off cleanly.
            self.shutdown.sample_parked(btn, BENCH_OTA)
        };
        if should_off {
            let Ok(()) = io.buzzer.set_high();
            io.delay.delay_ms(SHUTDOWN_CHIRP_MS);
            let Ok(()) = io.buzzer.set_low();
            self.last_lights.pixels = [[0; 3]; 10];
            platform.show_pixels(&self.last_lights.pixels);
            return AppStep::Shutdown;
        }

        if self.stale < STALE_TIMEOUT_TICKS {
            let hl = if self.lights_on {
                self.last_lights.headlight
            } else {
                0
            };
            platform.set_headlights(hl);
            platform.show_pixels(&self.last_lights.pixels);
            let Ok(()) = io.buzzer.set_state(PinState::from(
                self.last_lights.alarm && (self.count & ALARM_BUZZER_MASK == 0),
            ));
        } else {
            // No Refloat telemetry yet (idle / bench): soft standby bar + click-toggleable headlights.
            platform.set_headlights(if self.lights_on {
                STANDBY_HEADLIGHT_PCT
            } else {
                0
            });
            let mut bar = [[0u8; 3]; 10];
            Self::set_standby_pixel(self.count, &mut bar);
            platform.show_pixels(&bar);
            let Ok(()) = io.buzzer.set_low();
        }

        io.delay.delay_ms(LOOP_DELAY_MS);
        AppStep::Continue
    }
}

#[cfg(test)]
mod tests;
