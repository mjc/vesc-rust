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
            stale: 20,
            last_lights: Lights::default(),
        }
    }

    /// Play the brief 40 ms startup chirp so boot is audible on hardware.
    #[inline(always)]
    pub fn startup_chirp<P, B, D>(&mut self, platform: &mut P, buzzer: &mut B, delay: &mut D)
    where
        P: AppPlatform,
        B: OutputPin<Error = Infallible>,
        D: DelayNs,
    {
        platform.pet_watchdog();
        let Ok(()) = buzzer.set_high();
        delay.delay_ms(40);
        let Ok(()) = buzzer.set_low();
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
        // PA1 status LED is active-low: low turns it on for ticks 0..10.
        let Ok(()) = io.status_led.set_state(PinState::from(self.count >= 10));
        // Wrap explicitly to avoid a software divider on Cortex-M0.
        self.count = if self.count == 19 { 0 } else { self.count + 1 };

        let req = self.link.request(board);
        let rx_len = platform.exchange_frame(req, frame, 25);
        let reply = if let Some(n) = rx_len
            && let Some(bytes) = frame.get(..n)
        {
            if BENCH_OTA && bytes == BENCH_REBOOT_FRAME {
                return AppStep::SoftReset;
            }
            self.link.receive(bytes).ok()
        } else {
            None
        };

        let Ok(btn) = io.button.is_low();
        if btn {
            self.hold_ticks = self.hold_ticks.saturating_add(1);
        } else {
            // Short click (1..12 ticks, ~50..900 ms) toggles headlights.
            if self.was_pressed && self.hold_ticks > 0 && self.hold_ticks < 12 {
                self.lights_on = !self.lights_on;
            }
            self.hold_ticks = 0;
        }
        self.was_pressed = btn;

        let telemetry = match reply {
            Some(Some(t)) => {
                self.stale = 0;
                self.last_lights = self.display.render(board, &t);
                Some(t)
            }
            Some(None) => {
                self.stale = 20;
                self.last_lights = Lights::default();
                None
            }
            None => {
                self.stale = self.stale.saturating_add(1).min(20);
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
            io.delay.delay_ms(50);
            let Ok(()) = io.buzzer.set_low();
            platform.show_pixels(&[[0; 3]; 10]);
            return AppStep::Shutdown;
        }

        if self.stale < 20 {
            let hl = if self.lights_on {
                self.last_lights.headlight
            } else {
                0
            };
            platform.set_headlights(hl);
            platform.show_pixels(&self.last_lights.pixels);
            let Ok(()) = io.buzzer.set_state(PinState::from(
                self.last_lights.alarm && (self.count & 2 == 0),
            ));
        } else {
            // No Refloat telemetry yet (idle / bench): soft standby bar + click-toggleable headlights.
            platform.set_headlights(if self.lights_on { 25 } else { 0 });
            let mut bar = [[0u8; 3]; 10];
            bar[usize::from(self.count >> 1)] = [0, 32, 24];
            platform.show_pixels(&bar);
            let Ok(()) = io.buzzer.set_low();
        }

        io.delay.delay_ms(51);
        AppStep::Continue
    }
}

#[cfg(test)]
mod tests;
