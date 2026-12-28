//! Hardware-agnostic LCM application controller built on `embedded-hal` 1.0.
//!
//! Encapsulates startup chirp, status LED blink cadence, Refloat polling,
//! short-click headlight toggle, stale telemetry standby bar, alarm buzzer
//! cadence, guarded shutdown, and optional `bench-ota` soft-reset trigger.

#![forbid(unsafe_code)]

use crate::power::{Shutdown, ShutdownEvidence};
use crate::signal::{ActiveInput, ActiveOutput};
use core::marker::PhantomData;
use core::num::NonZeroU8;
use embedded_hal::delay::DelayNs;
use lcm_core::{
    Board, BoardProfile, Display, Headlight, Lights, Link, MAX_FRAME, Percent, Telemetry,
};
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
/// Standby headlight target while waiting for Refloat telemetry (`25%` forward).
pub const STANDBY_HEADLIGHT: Headlight =
    Headlight::forward(const { Percent::try_new(25).unwrap() });
/// Soft teal RGB color for the moving standby pixel while waiting for Refloat telemetry.
pub const STANDBY_PIXEL_RGB: [u8; 3] = [0, 32, 24];
/// Right-shift mapping the 20-tick status counter (`0..20`) onto the 10-pixel WS2812 bar.
const STANDBY_BAR_TICK_SHIFT: u8 = 1;
/// Duration of the audible startup chirp (`ms`).
pub const STARTUP_CHIRP_MS: u32 = 40;
/// Duration of the audible shutdown chirp (`ms`).
pub const SHUTDOWN_CHIRP_MS: u32 = 50;

/// 16-bit MSB-first buzzer melody bitmasks (one bit stepped per foreground tick).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct BuzzerPattern(pub(crate) u16);

impl BuzzerPattern {
    /// Positive acknowledgement chirp (`1100_0000_0000_0000`).
    pub(crate) const ACK: Self = Self(0xC000);
    /// High-duty danger warning loop (`1111_0000_1111_0000`).
    pub(crate) const DANGER: Self = Self(0xF0F0);
    /// Motor fault warning loop (`1010_1010_1010_1111`).
    pub(crate) const FAULT: Self = Self(0xAAAF);
}

const MELODY_BITS: NonZeroU8 = NonZeroU8::new(16).unwrap();

/// Active MSB-first melody and the nonzero number of bits left to play.
///
/// `Option<ActiveMelody>` uses the `NonZeroU8` niche for `Idle` (4 bytes total).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct ActiveMelody {
    mask: u16,
    remaining: NonZeroU8,
}

impl ActiveMelody {
    #[inline(always)]
    #[must_use]
    pub(crate) const fn new(pattern: BuzzerPattern) -> Self {
        Self {
            mask: pattern.0,
            remaining: MELODY_BITS,
        }
    }

    #[inline(always)]
    #[must_use]
    pub(crate) fn step(self) -> (bool, Option<Self>) {
        let on = self.mask & 0x8000 != 0;
        let next = NonZeroU8::new(self.remaining.get().wrapping_sub(1)).map(|remaining| Self {
            mask: self.mask << 1,
            remaining,
        });
        (on, next)
    }
}

const _: () = assert!(core::mem::size_of::<ActiveMelody>() == 4);
const _: () = assert!(core::mem::size_of::<Option<ActiveMelody>>() == 4);

/// Active looping warning tone ordered by precedence (`Fault` > `Danger`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum AlarmTone {
    Danger,
    Fault,
}

impl AlarmTone {
    #[inline(always)]
    const fn classify(fault_active: bool, alarm_active: bool) -> Option<Self> {
        if fault_active {
            Some(Self::Fault)
        } else if alarm_active {
            Some(Self::Danger)
        } else {
            None
        }
    }

    #[inline(always)]
    const fn pattern(self) -> BuzzerPattern {
        match self {
            Self::Danger => BuzzerPattern::DANGER,
            Self::Fault => BuzzerPattern::FAULT,
        }
    }
}

/// Encapsulates active melody playback and looping warning precedence.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
struct BuzzerController {
    melody: Option<ActiveMelody>,
    alarm: Option<AlarmTone>,
}

impl BuzzerController {
    #[inline(always)]
    const fn new() -> Self {
        Self {
            melody: None,
            alarm: None,
        }
    }

    #[inline(always)]
    fn step(&mut self, target: Option<AlarmTone>, trigger_ack: bool) -> bool {
        match target {
            Some(tone) => {
                if self.alarm != Some(tone) || self.melody.is_none() {
                    self.alarm = Some(tone);
                    self.melody = Some(ActiveMelody::new(tone.pattern()));
                }
            }
            None => {
                if self.alarm.take().is_some() {
                    self.melody = None;
                }
                if trigger_ack {
                    self.melody = Some(ActiveMelody::new(BuzzerPattern::ACK));
                }
            }
        }
        let Some(melody) = self.melody else {
            return false;
        };
        let (on, next) = melody.step();
        self.melody = next;
        on
    }
}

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
    fn set_headlights(&mut self, level: Headlight);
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

/// Press-duration state distinguishing short clicks from shutdown holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ButtonState {
    /// Held across boot or past `SHORT_CLICK_MAX_TICKS`; wait for a release.
    WaitRelease,
    /// Released and ready to observe a fresh press.
    Idle,
    /// Actively pressed for `1..SHORT_CLICK_MAX_TICKS` consecutive ticks.
    Pressed(NonZeroU8),
}

/// Debounces press duration to distinguish short clicks from shutdown holds.
struct ButtonTracker {
    state: ButtonState,
}

impl Default for ButtonTracker {
    #[inline(always)]
    fn default() -> Self {
        Self::new()
    }
}

impl ButtonTracker {
    #[inline(always)]
    const fn new() -> Self {
        // Start in `WaitRelease` so a button already held across boot cannot
        // emit a short click when released on ticks 1..SHORT_CLICK_MAX_TICKS.
        Self {
            state: ButtonState::WaitRelease,
        }
    }

    #[inline(always)]
    fn sample(&mut self, pressed: bool) -> ButtonSample {
        let short_click = if pressed {
            self.state = match self.state {
                ButtonState::Idle => ButtonState::Pressed(NonZeroU8::MIN),
                ButtonState::Pressed(ticks) if ticks.get() < SHORT_CLICK_MAX_TICKS - 1 => {
                    ButtonState::Pressed(ticks.saturating_add(1))
                }
                ButtonState::WaitRelease | ButtonState::Pressed(_) => ButtonState::WaitRelease,
            };
            false
        } else {
            let clicked = match self.state {
                ButtonState::Pressed(_) => true,
                ButtonState::WaitRelease | ButtonState::Idle => false,
            };
            self.state = ButtonState::Idle;
            clicked
        };
        ButtonSample {
            pressed,
            short_click,
        }
    }
}

/// Freshness state of [`TelemetryCache`], tying `fault_active` strictly to fresh samples.
#[derive(Clone, Copy, Default)]
enum CacheFreshness {
    #[default]
    Standby,
    Fresh {
        misses: u8,
        fault_active: bool,
    },
}

/// Retains the most recently rendered [`Lights`] in place until telemetry goes stale.
#[derive(Default)]
struct TelemetryCache {
    freshness: CacheFreshness,
    last_lights: Lights,
}

impl TelemetryCache {
    #[inline(always)]
    fn record_sample(&mut self, display: &mut Display, board: Board, sample: &Telemetry) {
        self.freshness = CacheFreshness::Fresh {
            misses: 0,
            fault_active: sample.fault.is_some(),
        };
        display.render_into(board, sample, &mut self.last_lights);
    }

    #[inline(always)]
    fn record_disabled(&mut self) {
        self.freshness = CacheFreshness::Standby;
    }

    #[inline(always)]
    fn record_miss(&mut self) {
        if let CacheFreshness::Fresh { misses, .. } = &mut self.freshness {
            let next = *misses + 1;
            if next >= STALE_TIMEOUT_TICKS {
                self.freshness = CacheFreshness::Standby;
            } else {
                *misses = next;
            }
        }
    }

    #[inline(always)]
    fn output(&mut self, clock: &StatusClock) -> (&Lights, bool) {
        match self.freshness {
            CacheFreshness::Fresh { fault_active, .. } => (&self.last_lights, fault_active),
            CacheFreshness::Standby => {
                // No fresh telemetry (initial, disabled, or 20 consecutive misses):
                // write soft standby bar and headlight level in place.
                self.last_lights.headlight = STANDBY_HEADLIGHT;
                self.last_lights.alarm = false;
                self.last_lights.pixels.as_flattened_mut().fill(0);
                if let Some(pixel) = self.last_lights.pixels.get_mut(clock.standby_pixel_index()) {
                    *pixel = STANDBY_PIXEL_RGB;
                }
                (&self.last_lights, false)
            }
        }
    }

    #[inline(always)]
    fn clear_pixels(&mut self) -> &[[u8; 3]; 10] {
        self.last_lights.pixels.as_flattened_mut().fill(0);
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
        // Explicit wrap avoids `__aeabi_uidivmod` in `-Os` Cortex-M0 builds.
        let next = self.tick + 1;
        self.tick = if next >= STATUS_BLINK_PERIOD_TICKS {
            0
        } else {
            next
        };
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
    buzzer: BuzzerController,
}

impl<B: BoardProfile, const BENCH_OTA: bool> App<B, BENCH_OTA> {
    /// Create a fresh application controller.
    #[inline(always)]
    #[must_use]
    pub fn new() -> Self {
        Self {
            _board: PhantomData,
            link: Link::default(),
            display: Display::default(),
            shutdown: Shutdown::default(),
            clock: StatusClock::default(),
            lights_on: true,
            button: ButtonTracker::new(),
            cache: TelemetryCache::default(),
            buzzer: BuzzerController::new(),
        }
    }

    /// Poll one link frame and update cached telemetry, returning shutdown evidence
    /// or `Err(AppStep::SoftReset)` on a `bench-ota` reboot trigger.
    #[inline(always)]
    fn poll_evidence<P: AppPlatform>(
        &mut self,
        platform: &mut P,
        frame: &mut [u8; MAX_FRAME],
    ) -> Result<ShutdownEvidence, AppStep> {
        let req = self.link.request(B::BOARD);
        if let Some(bytes) = platform
            .exchange_frame(req, frame, POLL_TIMEOUT_MS)
            .and_then(|n| frame.get(..n))
        {
            if BENCH_OTA
                && bytes.len() == BENCH_REBOOT_FRAME.len()
                && bytes.iter().zip(&BENCH_REBOOT_FRAME).all(|(&a, &b)| a == b)
            {
                return Err(AppStep::SoftReset);
            }
            match self.link.receive(bytes) {
                Ok(Some(ref sample)) => {
                    self.cache
                        .record_sample(&mut self.display, B::BOARD, sample);
                    return Ok(if sample.is_safe_parked_for_shutdown() {
                        ShutdownEvidence::Parked
                    } else {
                        ShutdownEvidence::Unsafe
                    });
                }
                Ok(None) => {
                    self.cache.record_disabled();
                    return Ok(ShutdownEvidence::Missing);
                }
                Err(_) => {}
            }
        }
        self.cache.record_miss();
        Ok(ShutdownEvidence::Missing)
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

        let evidence = match self.poll_evidence(platform, frame) {
            Ok(ev) => ev,
            Err(step) => return step,
        };

        let btn = self.button.sample(io.button.is_active());

        if self.shutdown.update::<BENCH_OTA>(btn.pressed, evidence) {
            io.buzzer.activate();
            io.delay.delay_ms(SHUTDOWN_CHIRP_MS);
            io.buzzer.deactivate();
            platform.show_pixels(self.cache.clear_pixels());
            return AppStep::Shutdown;
        }

        let (lights, fault_active) = self.cache.output(&self.clock);
        let alarm_active = lights.alarm;
        if btn.short_click {
            self.lights_on = !self.lights_on;
        }
        platform.set_headlights(if self.lights_on {
            lights.headlight
        } else {
            Headlight::OFF
        });
        platform.show_pixels(&lights.pixels);
        io.buzzer.set_active(self.buzzer.step(
            AlarmTone::classify(fault_active, alarm_active),
            btn.short_click,
        ));

        io.delay.delay_ms(LOOP_DELAY_MS);
        AppStep::Continue
    }
}

impl<B: BoardProfile, const BENCH_OTA: bool> Default for App<B, BENCH_OTA> {
    #[inline(always)]
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests;
