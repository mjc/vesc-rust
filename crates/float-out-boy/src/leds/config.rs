//! Float Out Boy LED configuration types, wire enums, and named palette.

use super::{LedPixel, finite_or_zero, pack_rgbw};

/// Fixed-point normalized fade/brightness weight in `0..=30_000` (`1.0 = 30_000`).
///
/// Using `30_000` makes every Refloat 30 Hz slew step (`3/30 = 3_000`,
/// `10/30 = 10_000`, `5/30 = 5_000`), every dyadic fraction (`0.25`, `0.5`,
/// `0.75`), and every XML `raw / 10_000` basis-point value (`raw * 3`) an exact
/// integer without float round-trips.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Default)]
#[repr(transparent)]
pub struct FadeUnit {
    raw: u16,
}

impl FadeUnit {
    /// Zero weight (`0.0`).
    pub const ZERO: Self = Self { raw: 0 };
    /// Full weight (`1.0`).
    pub const FULL: Self = Self { raw: 30_000 };
    pub(super) const LED_STEP: Self = Self { raw: 3_000 };
    pub(super) const SENSOR_STEP: Self = Self { raw: 10_000 };
    pub(super) const UTILIZATION_STEP: Self = Self { raw: 5_000 };

    pub(super) fn zeroed_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(FadeUnit {
            zeroed {
                raw: vescpkg_rs::pin_init::zeroed(),
            }
        })
    }

    /// Build from serialized basis points (`0..=10_000`, clamped).
    #[inline]
    #[must_use]
    pub const fn from_bps(raw: u16) -> Self {
        let clamped = if raw > 10_000 { 10_000 } else { raw };
        Self {
            raw: clamped.saturating_mul(3),
        }
    }

    #[inline]
    pub(super) const fn from_bool(on: bool) -> Self {
        if on { Self::FULL } else { Self::ZERO }
    }

    #[inline]
    pub(super) const fn is_zero(self) -> bool {
        self.raw == 0
    }

    #[inline]
    pub(super) const fn is_full(self) -> bool {
        self.raw >= Self::FULL.raw
    }

    #[inline]
    pub(super) const fn min(self, rhs: Self) -> Self {
        if self.raw < rhs.raw { self } else { rhs }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn slew_toward(&mut self, target: Self, step: Self) {
        self.raw = if self.raw < target.raw {
            self.raw.saturating_add(step.raw).min(target.raw)
        } else {
            self.raw.saturating_sub(step.raw).max(target.raw)
        };
    }

    /// Convert to Q0.8 (`0..=256`, exact half-up rounding, no runtime division).
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(super) fn to_q8(self) -> u16 {
        use vesc_math::DivConst;
        let raw = ((u32::from(self.raw) << 8).wrapping_add(15_000)).div_const::<30_000>();
        let [b0, b1, ..] = raw.to_le_bytes();
        u16::from_le_bytes([b0, b1])
    }

    #[cfg(test)]
    #[must_use]
    pub(crate) const fn raw(self) -> u16 {
        self.raw
    }
}

vescpkg_rs::wire_enum! {
/// Refloat-compatible internal LED output pin.
pub enum FloatOutBoyLedPin {
    /// STM32 B6.
    B6 = 0,
    /// STM32 B7.
    B7 = 1,
    /// STM32 C9.
    C9 = 2,
}
}

vescpkg_rs::wire_enum! {
/// Refloat-compatible internal LED output-drive configuration.
pub enum FloatOutBoyLedPinConfig {
    /// Open drain for an external 5 V pull-up.
    PullupTo5v = 0,
    /// Push-pull alternate-function output.
    NoPullup = 1,
}
}

impl FloatOutBoyLedPin {
    const REFLOAT_C9_OUTPUT: Option<vescpkg_rs::leds::CustomOutputPin> =
        vescpkg_rs::leds::CustomOutputPin::for_stm32f4_af2(
            vescpkg_rs::leds::GpioPort::C,
            9,
            vescpkg_rs::leds::TimerChannel::Tim3Ch4,
        );

    pub(crate) fn ws2812_pin(self) -> Option<vescpkg_rs::leds::OutputPin> {
        match self {
            FloatOutBoyLedPin::B6 => Some(vescpkg_rs::leds::OutputPin::B6),
            FloatOutBoyLedPin::B7 => Some(vescpkg_rs::leds::OutputPin::B7),
            FloatOutBoyLedPin::C9 => {
                Self::REFLOAT_C9_OUTPUT.map(vescpkg_rs::leds::OutputPin::Custom)
            }
        }
    }
}

impl From<FloatOutBoyLedPinConfig> for vescpkg_rs::leds::OutputDrive {
    fn from(config: FloatOutBoyLedPinConfig) -> Self {
        match config {
            FloatOutBoyLedPinConfig::PullupTo5v => Self::OpenDrain,
            FloatOutBoyLedPinConfig::NoPullup => Self::PushPull,
        }
    }
}

vescpkg_rs::wire_enum! {
/// Float Out Boy hardware LED mode.
///
/// C map: `third_party/float-out-boy/src/conf/datatypes.h:36-60`.
pub enum FloatOutBoyLedMode {
    /// LEDs are disabled.
    Off = 0,
    /// Internal/status LEDs are enabled.
    Internal = 1,
    /// External LCM LEDs are enabled.
    External = 2,
    /// Internal/status and external LCM LEDs are enabled.
    Both = 3,
}
}

impl FloatOutBoyLedMode {
    /// Return whether internal/status LEDs are enabled in this mode.
    #[must_use]
    pub const fn uses_internal_leds(self) -> bool {
        matches!(self, Self::Internal | Self::Both)
    }

    /// Return whether external LCM LEDs are enabled in this mode.
    #[must_use]
    pub const fn uses_external_leds(self) -> bool {
        matches!(self, Self::External | Self::Both)
    }
}

vescpkg_rs::wire_enum! {
/// Float Out Boy LED color channel order.
pub enum FloatOutBoyLedColorOrder {
    /// Green, red, blue.
    Grb = 0,
    /// Green, red, blue, white.
    Grbw = 1,
    /// Red, green, blue.
    Rgb = 2,
    /// White, red, green, blue.
    Wrgb = 3,
}
}

impl FloatOutBoyLedColorOrder {
    /// Return the number of physical byte channels per pixel (`3` for RGB/GRB, `4` for RGBW).
    #[must_use]
    pub(crate) const fn channel_count(self) -> usize {
        match self {
            Self::Grb | Self::Rgb => 3,
            Self::Grbw | Self::Wrgb => 4,
        }
    }
}

macro_rules! named_led_colors {
    ($($name:ident = $id:literal => [$r:expr, $g:expr, $b:expr, $w:expr]),+ $(,)?) => {
        vescpkg_rs::wire_enum! {
        /// Float Out Boy named LED color.
        ///
        /// C map: these IDs follow the `enumNames` order for LED color config fields at
        /// `third_party/float-out-boy/src/conf/settings.xml:3456-3487`.
        pub enum FloatOutBoyLedColor {
            $(#[doc = concat!(stringify!($name), " LED color.")]
            $name = $id,)+
        }
        }

        const NAMED_COLORS: [LedPixel; 32] = [
            $(pack_rgbw($r, $g, $b, $w),)+
        ];
    };
}

named_led_colors! {
    Black = 0 => [0x00, 0x00, 0x00, 0x00],
    WhiteFull = 1 => [0xff, 0xff, 0xff, 0xff],
    WhiteRgb = 2 => [0xff, 0xff, 0xff, 0x00],
    WhiteSingle = 3 => [0x00, 0x00, 0x00, 0xff],
    Red = 4 => [0xff, 0x00, 0x00, 0x00],
    Ferrari = 5 => [0xff, 0x38, 0x00, 0x00],
    Flame = 6 => [0xff, 0x50, 0x00, 0x00],
    Coral = 7 => [0xff, 0x60, 0x40, 0x00],
    Sunset = 8 => [0xff, 0x78, 0x30, 0x00],
    Sunrise = 9 => [0xff, 0x90, 0x40, 0x00],
    Gold = 10 => [0xff, 0x80, 0x20, 0x00],
    Orange = 11 => [0xff, 0x78, 0x00, 0x00],
    Yellow = 12 => [0xff, 0xa0, 0x00, 0x00],
    Banana = 13 => [0xff, 0xb0, 0x40, 0x00],
    Lime = 14 => [0xff, 0xff, 0x00, 0x00],
    Acid = 15 => [0xa0, 0xff, 0x00, 0x00],
    Sage = 16 => [0xa0, 0xff, 0x50, 0x00],
    Green = 17 => [0x00, 0xff, 0x00, 0x00],
    Mint = 18 => [0x00, 0xff, 0x50, 0x00],
    Tiffany = 19 => [0x00, 0xff, 0xc0, 0x00],
    Cyan = 20 => [0x00, 0xff, 0xff, 0x00],
    Steel = 21 => [0x90, 0xc0, 0xff, 0x00],
    Sky = 22 => [0x70, 0xd0, 0xff, 0x00],
    Azure = 23 => [0x00, 0xa0, 0xff, 0x00],
    Sapphire = 24 => [0x00, 0x70, 0xff, 0x00],
    Blue = 25 => [0x00, 0x00, 0xff, 0x00],
    Violet = 26 => [0x80, 0x00, 0xff, 0x00],
    Amethyst = 27 => [0xa0, 0x60, 0xff, 0x00],
    Magenta = 28 => [0xff, 0x00, 0xff, 0x00],
    Pink = 29 => [0xff, 0x00, 0xc0, 0x00],
    Fuchsia = 30 => [0xff, 0x00, 0x70, 0x00],
    Lavender = 31 => [0xff, 0x70, 0xa0, 0x00],
}

pub(super) fn color_pixel(color: FloatOutBoyLedColor) -> LedPixel {
    NAMED_COLORS
        .get(usize::from(color.id()))
        .copied()
        .unwrap_or(0)
}

vescpkg_rs::wire_enum! {
/// Float Out Boy LED animation mode.
pub enum FloatOutBoyLedAnimationMode {
    /// Solid color.
    Solid = 0,
    /// Fade between colors.
    Fade = 1,
    /// Pulse between colors.
    Pulse = 2,
    /// Strobe between colors.
    Strobe = 3,
    /// Knight-rider sweep.
    KnightRider = 4,
    /// Alternating red/blue style animation.
    Felony = 5,
    /// Cycle rainbow colors.
    RainbowCycle = 6,
    /// Fade rainbow colors.
    RainbowFade = 7,
    /// Roll rainbow colors.
    RainbowRoll = 8,
}
}

vescpkg_rs::wire_enum! {
/// Float Out Boy LED transition mode.
pub enum FloatOutBoyLedTransition {
    /// Fade directly to the target bar.
    Fade = 0,
    /// Fade out, then fade in.
    FadeOutIn = 1,
    /// Cipher transition.
    Cipher = 2,
    /// Monochrome cipher transition.
    MonoCipher = 3,
}
}

/// Float Out Boy LED bar configuration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FloatOutBoyLedBarConfig {
    /// Bar brightness weight (`0..=30_000`).
    pub brightness: FadeUnit,
    /// Primary named color.
    pub primary_color: FloatOutBoyLedColor,
    /// Secondary named color.
    pub secondary_color: FloatOutBoyLedColor,
    /// Animation mode.
    pub animation_mode: FloatOutBoyLedAnimationMode,
    /// Animation speed multiplier.
    pub animation_speed: f32,
}

impl FloatOutBoyLedBarConfig {
    pub(super) fn speed(&self) -> f32 {
        finite_or_zero(self.animation_speed).max(0.0)
    }
}

impl Default for FloatOutBoyLedBarConfig {
    fn default() -> Self {
        Self {
            brightness: FadeUnit::FULL,
            primary_color: FloatOutBoyLedColor::Black,
            secondary_color: FloatOutBoyLedColor::Black,
            animation_mode: FloatOutBoyLedAnimationMode::Solid,
            animation_speed: 1.0,
        }
    }
}

/// Float Out Boy status-bar configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FloatOutBoyStatusBarConfig {
    /// Idle timeout in source configuration units.
    pub idle_timeout: u16,
    /// Duty threshold in basis points (`0..=10_000`).
    pub duty_threshold_bps: u16,
    /// Red portion of the status bar in basis points (`0..=10_000`).
    pub red_bar_percentage_bps: u16,
    /// Whether running sensor state appears on the status bar.
    pub show_sensors_while_running: bool,
    /// Status brightness with headlights on (`0..=30_000`).
    pub brightness_headlights_on: FadeUnit,
    /// Status brightness with headlights off (`0..=30_000`).
    pub brightness_headlights_off: FadeUnit,
}

impl Default for FloatOutBoyStatusBarConfig {
    fn default() -> Self {
        Self {
            idle_timeout: 0,
            duty_threshold_bps: 9_000,
            red_bar_percentage_bps: 1_000,
            show_sensors_while_running: false,
            brightness_headlights_on: FadeUnit::FULL,
            brightness_headlights_off: FadeUnit::FULL,
        }
    }
}

/// Lifted-board LED behavior.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct FloatOutBoyLiftedLedsConfig {
    /// Turn lights off while lifted.
    pub lights_off: bool,
    /// Render status on the front strip while lifted.
    pub status_on_front: bool,
}

/// Float Out Boy LEDs configuration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FloatOutBoyLedsConfig {
    /// Master LED enable.
    pub on: bool,
    /// Headlight enable.
    pub headlights_on: bool,
    /// Headlight transition mode.
    pub headlights_transition: FloatOutBoyLedTransition,
    /// Direction-change transition mode.
    pub direction_transition: FloatOutBoyLedTransition,
    /// Lifted-board behavior.
    pub lifted: FloatOutBoyLiftedLedsConfig,
    /// Active headlight bar.
    pub headlights: FloatOutBoyLedBarConfig,
    /// Active taillight bar.
    pub taillights: FloatOutBoyLedBarConfig,
    /// Front direction bar.
    pub front: FloatOutBoyLedBarConfig,
    /// Rear direction bar.
    pub rear: FloatOutBoyLedBarConfig,
    /// Active status bar.
    pub status: FloatOutBoyStatusBarConfig,
    /// Idle status bar.
    pub status_idle: FloatOutBoyLedBarConfig,
}

impl Default for FloatOutBoyLedsConfig {
    fn default() -> Self {
        Self {
            on: false,
            headlights_on: false,
            headlights_transition: FloatOutBoyLedTransition::Fade,
            direction_transition: FloatOutBoyLedTransition::Fade,
            lifted: FloatOutBoyLiftedLedsConfig::default(),
            headlights: FloatOutBoyLedBarConfig::default(),
            taillights: FloatOutBoyLedBarConfig::default(),
            front: FloatOutBoyLedBarConfig::default(),
            rear: FloatOutBoyLedBarConfig::default(),
            status: FloatOutBoyStatusBarConfig::default(),
            status_idle: FloatOutBoyLedBarConfig::default(),
        }
    }
}

/// Runtime LED enable overrides owned by package state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FloatOutBoyLedRuntimeStatus {
    /// Whether LED rendering is enabled.
    pub enabled: bool,
    /// Whether headlights are enabled.
    pub headlights_enabled: bool,
}

vescpkg_rs::wire_enum! {
/// Float Out Boy physical LED strip order.
pub enum FloatOutBoyLedStripOrder {
    /// No strip is assigned.
    None = 0,
    /// First LED strip.
    First = 1,
    /// Second LED strip.
    Second = 2,
    /// Third LED strip.
    Third = 3,
}
}

/// Float Out Boy LED strip configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FloatOutBoyLedStripConfig {
    /// Physical strip order.
    pub order: FloatOutBoyLedStripOrder,
    /// Pixel count.
    pub count: u8,
    /// Physical channel order.
    pub color_order: FloatOutBoyLedColorOrder,
    /// Whether logical pixels are reversed.
    pub reverse: bool,
}

#[cfg(test)]
impl Default for FloatOutBoyLedStripConfig {
    fn default() -> Self {
        Self {
            order: FloatOutBoyLedStripOrder::None,
            count: 0,
            color_order: FloatOutBoyLedColorOrder::Grb,
            reverse: false,
        }
    }
}

/// Sign convention for mapping motor distance changes onto front/rear LED direction.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum FloatOutBoyLedTravelDirection {
    /// Positive motor distance advances LED direction forward.
    #[default]
    Normal,
    /// Positive motor distance advances LED direction backward.
    Reversed,
}

/// Startup telemetry must be rejected before reading the rest of the frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum LedRunState {
    Disabled,
    Ready,
    Running,
}

impl LedRunState {
    pub(crate) const fn new(state: crate::FloatOutBoyRunState) -> Option<Self> {
        use crate::FloatOutBoyRunState as Run;
        match state {
            Run::Startup => None,
            Run::Disabled => Some(Self::Disabled),
            Run::Ready => Some(Self::Ready),
            Run::Running => Some(Self::Running),
        }
    }
}

/// Inputs copied into one pure 30 Hz LED state update.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FloatOutBoyLedUpdate<State = crate::FloatOutBoyRunState> {
    /// Current package run state.
    pub run_state: State,
    /// Current package operating mode.
    pub mode: crate::FloatOutBoyMode,
    /// Sign convention for motor distance changes.
    pub travel_direction: FloatOutBoyLedTravelDirection,
    /// Current decoded footpad state.
    pub footpad: crate::FloatOutBoyFootpadState,
    /// Current board pitch in degrees.
    pub pitch_degrees: f32,
    /// Current motor distance.
    pub distance: f32,
    /// Remaining battery fraction.
    pub battery_level: f32,
    /// Raw VESC duty-cycle fraction.
    pub duty_cycle: f32,
    /// Motor-current saturation fraction.
    pub motor_current_saturation: f32,
    /// Battery-current saturation fraction.
    pub battery_current_saturation: f32,
    /// Whether motor distance changed during this update.
    pub moving: bool,
}

#[cfg(test)]
impl FloatOutBoyLedUpdate {
    pub(crate) fn active(self) -> Option<FloatOutBoyLedUpdate<LedRunState>> {
        Some(FloatOutBoyLedUpdate {
            run_state: LedRunState::new(self.run_state)?,
            mode: self.mode,
            travel_direction: self.travel_direction,
            footpad: self.footpad,
            pitch_degrees: self.pitch_degrees,
            distance: self.distance,
            battery_level: self.battery_level,
            duty_cycle: self.duty_cycle,
            motor_current_saturation: self.motor_current_saturation,
            battery_current_saturation: self.battery_current_saturation,
            moving: self.moving,
        })
    }
}

#[cfg(test)]
impl Default for FloatOutBoyLedUpdate {
    fn default() -> Self {
        Self {
            run_state: crate::FloatOutBoyRunState::Disabled,
            mode: crate::FloatOutBoyMode::Normal,
            travel_direction: FloatOutBoyLedTravelDirection::Normal,
            footpad: crate::FloatOutBoyFootpadState::None,
            pitch_degrees: 0.0,
            distance: 0.0,
            battery_level: 0.0,
            duty_cycle: 0.0,
            motor_current_saturation: 0.0,
            battery_current_saturation: 0.0,
            moving: false,
        }
    }
}
