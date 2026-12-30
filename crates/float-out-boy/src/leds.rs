//! Float Out Boy LED support types.
//!
//! This module deliberately owns FOB-specific LED configuration and rendering. It is
//! not a generic VESC or `vescpkg-rs` LED API. Raw config field packing stays at
//! package/config boundaries.

mod hardware;

pub use self::hardware::FloatOutBoyHardwareLedsConfig;

use vesc_math::DivConst;
use vescpkg_rs::{Ratio, VescSeconds};

const LED_FADE_STEP: Ratio = Ratio::from_ratio_const(3.0 / 30.0);
const SENSOR_FADE_STEP: Ratio = Ratio::from_ratio_const(10.0 / 30.0);
const UTILIZATION_FADE_STEP: Ratio = Ratio::from_ratio_const(5.0 / 30.0);

// Refloat's internal LED setup accepts at most 30 front, rear, or status
// pixels; keeping only that physical bound avoids oversized scratch frames on
// the firmware startup stack.
const MAX_LED_STRIP_PIXELS_U8: u8 = 30;
pub(crate) const MAX_LED_STRIP_PIXELS: usize = 30;

/// Packed pixel color in `0xWWRRGGBB` byte order (`to_be_bytes()` yields `[w, r, g, b]`).
pub(crate) type LedPixel = u32;

const fn pack_rgb(red: u8, green: u8, blue: u8) -> LedPixel {
    u32::from_be_bytes([0, red, green, blue])
}

const fn pack_rgbw(red: u8, green: u8, blue: u8, white: u8) -> LedPixel {
    u32::from_be_bytes([white, red, green, blue])
}

const COLOR_RED_BAR: LedPixel = pack_rgb(0xff, 0x38, 0x28);
const COLOR_LOW_BATTERY: LedPixel = pack_rgb(0xff, 0x50, 0x38);
const COLOR_BATTERY: LedPixel = pack_rgb(0x90, 0x90, 0x90);
const COLOR_DUTY: LedPixel = pack_rgb(0xff, 0xb0, 0x30);
const COLOR_MOTOR_CURRENT: LedPixel = pack_rgb(0xff, 0x50, 0x90);
const COLOR_BATTERY_CURRENT: LedPixel = pack_rgb(0, 0xff, 0x80);
const COLOR_FOOTPAD: LedPixel = pack_rgb(0, 0xc0, 0xff);
const COLOR_CONFIRM: LedPixel = pack_rgb(0xa0, 0x40, 0xff);
const COLOR_RED: LedPixel = pack_rgb(0xff, 0, 0);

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
    #[cfg(target_arch = "arm")]
    const REFLOAT_C9_OUTPUT: Option<vescpkg_rs::stm32::ws2812::CustomOutputPin> =
        vescpkg_rs::stm32::ws2812::CustomOutputPin::for_stm32f4_af2(
            vescpkg_rs::stm32::ws2812::GpioPort::C,
            9,
            vescpkg_rs::stm32::ws2812::TimerChannel::Tim3Ch4,
        );

    #[cfg(target_arch = "arm")]
    pub(crate) fn ws2812_pin(self) -> Option<vescpkg_rs::stm32::ws2812::OutputPin> {
        match self {
            FloatOutBoyLedPin::B6 => Some(vescpkg_rs::stm32::ws2812::OutputPin::B6),
            FloatOutBoyLedPin::B7 => Some(vescpkg_rs::stm32::ws2812::OutputPin::B7),
            FloatOutBoyLedPin::C9 => {
                Self::REFLOAT_C9_OUTPUT.map(vescpkg_rs::stm32::ws2812::OutputPin::Custom)
            }
        }
    }
}

impl From<FloatOutBoyLedPinConfig> for vescpkg_rs::stm32::ws2812::OutputDrive {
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

fn color_pixel(color: FloatOutBoyLedColor) -> LedPixel {
    NAMED_COLORS
        .get(usize::from(color.id()))
        .copied()
        .unwrap_or(0)
}

fn blend_pixel(original: LedPixel, target: LedPixel, brightness: f32, blend: f32) -> LedPixel {
    let blend = Ratio::clamped(blend).as_ratio();
    if blend <= 0.0 {
        return original;
    }
    let brightness = Ratio::clamped(brightness).as_ratio();
    let orig = original.to_be_bytes();
    let tgt = target.to_be_bytes();
    let out = core::array::from_fn(|index| {
        let target_ch = tgt.get(index).copied().unwrap_or_default();
        let scaled =
            crate::protocol::saturating_trunc_f32_to_u8(f32::from(target_ch) * brightness + 0.5);
        if blend >= 1.0 {
            return scaled;
        }
        let orig_ch = orig.get(index).copied().unwrap_or_default();
        crate::protocol::saturating_trunc_f32_to_u8(
            f32::from(scaled) * blend + f32::from(orig_ch) * (1.0 - blend),
        )
    });
    u32::from_be_bytes(out)
}

fn blend_colors(first: LedPixel, second: LedPixel, blend: f32) -> LedPixel {
    if blend.is_nan() {
        return 0;
    }
    blend_pixel(first, second, 1.0, blend)
}

fn finite_or_zero(value: f32) -> f32 {
    if value.is_finite() { value } else { 0.0 }
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn slew_led_brightness(current: Ratio, target: Ratio) -> Ratio {
    current.slew_toward(target, LED_FADE_STEP)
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
    /// Bar brightness ratio.
    pub brightness: Ratio,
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
    fn speed(&self) -> f32 {
        finite_or_zero(self.animation_speed).max(0.0)
    }
}

impl Default for FloatOutBoyLedBarConfig {
    fn default() -> Self {
        Self {
            brightness: Ratio::FULL,
            primary_color: FloatOutBoyLedColor::Black,
            secondary_color: FloatOutBoyLedColor::Black,
            animation_mode: FloatOutBoyLedAnimationMode::Solid,
            animation_speed: 1.0,
        }
    }
}

/// Float Out Boy status-bar configuration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FloatOutBoyStatusBarConfig {
    /// Idle timeout in source configuration units.
    pub idle_timeout: u16,
    /// Duty threshold for red progress.
    pub duty_threshold: Ratio,
    /// Red portion of the status bar.
    pub red_bar_percentage: Ratio,
    /// Whether running sensor state appears on the status bar.
    pub show_sensors_while_running: bool,
    /// Status brightness with headlights on.
    pub brightness_headlights_on: Ratio,
    /// Status brightness with headlights off.
    pub brightness_headlights_off: Ratio,
}

impl Default for FloatOutBoyStatusBarConfig {
    fn default() -> Self {
        Self {
            idle_timeout: 0,
            duty_threshold: Ratio::from_ratio_const(0.9),
            red_bar_percentage: Ratio::from_ratio_const(0.1),
            show_sensors_while_running: false,
            brightness_headlights_on: Ratio::FULL,
            brightness_headlights_off: Ratio::FULL,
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

/// Inputs copied into one pure 30 Hz LED state update.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FloatOutBoyLedUpdate {
    /// Current package run state.
    pub run_state: crate::FloatOutBoyRunState,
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

/// Pure composed status/front/rear frames and 30 Hz animation state for internal LEDs.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FloatOutBoyLedRenderer {
    run_state: crate::FloatOutBoyRunState,
    board_is_upright: bool,
    on_off_fade: Ratio,
    left_sensor: Ratio,
    right_sensor: Ratio,
    headlights_on: bool,
    headlights_time: Option<f32>,
    headlights_split: f32,
    direction_forward: bool,
    direction_split: f32,
    split_distance: f32,
    status_brightness: Ratio,
    utilization_blend: Ratio,
    idle_blend: Ratio,
    idle_time: f32,
    status_anim_start: f32,
    /// Current status-strip frame.
    pub status: FloatOutBoyLedStripFrame,
    /// Current front-strip frame.
    pub front: FloatOutBoyLedStripFrame,
    /// Current rear-strip frame.
    pub rear: FloatOutBoyLedStripFrame,
    front_bar: FloatOutBoyLedBarConfig,
    rear_bar: FloatOutBoyLedBarConfig,
    anim_start: f32,
    confirm_start: Option<f32>,
    front_brightness: Ratio,
    rear_brightness: Ratio,
    status_on_front_blend: Ratio,
    status_on_front_idle_blend: Ratio,
    status_on_front_idle_time: f32,
    front_cipher_map: [u8; MAX_LED_STRIP_PIXELS],
    rear_cipher_map: [u8; MAX_LED_STRIP_PIXELS],
    cipher_seed: Option<u32>,
}

impl Default for FloatOutBoyLedRenderer {
    fn default() -> Self {
        Self {
            run_state: crate::FloatOutBoyRunState::Startup,
            board_is_upright: false,
            on_off_fade: Ratio::ZERO,
            left_sensor: Ratio::ZERO,
            right_sensor: Ratio::ZERO,
            headlights_on: false,
            headlights_time: None,
            headlights_split: 1.0,
            direction_forward: true,
            direction_split: 1.0,
            split_distance: 0.0,
            status_brightness: Ratio::ZERO,
            utilization_blend: Ratio::ZERO,
            idle_blend: Ratio::ZERO,
            idle_time: 0.0,
            status_anim_start: 0.0,
            status: FloatOutBoyLedStripFrame::new(0),
            front: FloatOutBoyLedStripFrame::new(0),
            rear: FloatOutBoyLedStripFrame::new(0),
            front_bar: FloatOutBoyLedBarConfig::default(),
            rear_bar: FloatOutBoyLedBarConfig::default(),
            anim_start: 0.0,
            confirm_start: None,
            front_brightness: Ratio::FULL,
            rear_brightness: Ratio::FULL,
            status_on_front_blend: Ratio::ZERO,
            status_on_front_idle_blend: Ratio::ZERO,
            status_on_front_idle_time: 0.0,
            front_cipher_map: [0; MAX_LED_STRIP_PIXELS],
            rear_cipher_map: [0; MAX_LED_STRIP_PIXELS],
            cipher_seed: None,
        }
    }
}

impl FloatOutBoyLedRenderer {
    /// Build cleared frames and source-default front/rear bar roles.
    #[cfg(test)]
    #[must_use]
    pub fn new(
        hardware: FloatOutBoyHardwareLedsConfig,
        config: FloatOutBoyLedsConfig,
        distance: f32,
    ) -> Self {
        Self {
            split_distance: finite_or_zero(distance),
            status: FloatOutBoyLedStripFrame::new(hardware.status.count),
            front: FloatOutBoyLedStripFrame::new(hardware.front.count),
            rear: FloatOutBoyLedStripFrame::new(hardware.rear.count),
            front_bar: config.front,
            rear_bar: config.rear,
            front_brightness: config.front.brightness,
            rear_brightness: config.rear.brightness,
            ..Self::default()
        }
    }

    /// Initialize a default renderer directly in place without staging it on the stack.
    pub(crate) fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(FloatOutBoyLedRenderer {
            zeroed {
                board_is_upright: vescpkg_rs::pin_init::zeroed(),
                on_off_fade: vescpkg_rs::pin_init::zeroed(),
                left_sensor: vescpkg_rs::pin_init::zeroed(),
                right_sensor: vescpkg_rs::pin_init::zeroed(),
                headlights_on: vescpkg_rs::pin_init::zeroed(),
                split_distance: vescpkg_rs::pin_init::zeroed(),
                status_brightness: vescpkg_rs::pin_init::zeroed(),
                utilization_blend: vescpkg_rs::pin_init::zeroed(),
                idle_blend: vescpkg_rs::pin_init::zeroed(),
                idle_time: vescpkg_rs::pin_init::zeroed(),
                status_anim_start: vescpkg_rs::pin_init::zeroed(),
                status: FloatOutBoyLedStripFrame::default_in_place(),
                front: FloatOutBoyLedStripFrame::default_in_place(),
                rear: FloatOutBoyLedStripFrame::default_in_place(),
                anim_start: vescpkg_rs::pin_init::zeroed(),
                status_on_front_blend: vescpkg_rs::pin_init::zeroed(),
                status_on_front_idle_blend: vescpkg_rs::pin_init::zeroed(),
                status_on_front_idle_time: vescpkg_rs::pin_init::zeroed(),
                front_cipher_map: vescpkg_rs::pin_init::zeroed(),
                rear_cipher_map: vescpkg_rs::pin_init::zeroed(),
            },
            run_state: crate::FloatOutBoyRunState::Startup,
            headlights_time: None,
            headlights_split: 1.0,
            direction_forward: true,
            direction_split: 1.0,
            front_bar: FloatOutBoyLedBarConfig::default(),
            rear_bar: FloatOutBoyLedBarConfig::default(),
            confirm_start: None,
            front_brightness: Ratio::FULL,
            rear_brightness: Ratio::FULL,
            cipher_seed: None,
        })
    }

    /// Reset animation state and frames in place without staging a temporary renderer.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(crate) fn reset(
        &mut self,
        hardware: FloatOutBoyHardwareLedsConfig,
        config: FloatOutBoyLedsConfig,
        distance: f32,
    ) {
        self.run_state = crate::FloatOutBoyRunState::Startup;
        self.board_is_upright = false;
        self.on_off_fade = Ratio::ZERO;
        self.left_sensor = Ratio::ZERO;
        self.right_sensor = Ratio::ZERO;
        self.headlights_on = false;
        self.headlights_time = None;
        self.headlights_split = 1.0;
        self.direction_forward = true;
        self.direction_split = 1.0;
        self.split_distance = finite_or_zero(distance);
        self.status_brightness = Ratio::ZERO;
        self.utilization_blend = Ratio::ZERO;
        self.idle_blend = Ratio::ZERO;
        self.idle_time = 0.0;
        self.status_anim_start = 0.0;
        self.status.reset(hardware.status.count);
        self.front.reset(hardware.front.count);
        self.rear.reset(hardware.rear.count);
        self.front_bar = config.front;
        self.rear_bar = config.rear;
        self.anim_start = 0.0;
        self.confirm_start = None;
        self.front_brightness = config.front.brightness;
        self.rear_brightness = config.rear.brightness;
        self.status_on_front_blend = Ratio::ZERO;
        self.status_on_front_idle_blend = Ratio::ZERO;
        self.status_on_front_idle_time = 0.0;
        self.front_cipher_map.fill(0);
        self.rear_cipher_map.fill(0);
        self.cipher_seed = None;
    }

    /// Return the current status-strip frame.
    #[must_use]
    pub(crate) const fn status_frame(&self) -> &FloatOutBoyLedStripFrame {
        &self.status
    }

    /// Return the current front-strip frame.
    #[must_use]
    pub(crate) const fn front_frame(&self) -> &FloatOutBoyLedStripFrame {
        &self.front
    }

    /// Return the current rear-strip frame.
    #[must_use]
    pub(crate) const fn rear_frame(&self) -> &FloatOutBoyLedStripFrame {
        &self.rear
    }

    /// Return whether the renderer is enabled or still fading out.
    #[must_use]
    pub(crate) fn needs_frame(&self, config: &FloatOutBoyLedsConfig) -> bool {
        config.on || !self.on_off_fade.is_zero()
    }

    /// Trigger the status confirmation pulse at `now`.
    pub(crate) fn force_confirmation(&mut self, now: VescSeconds) {
        self.confirm_start = Some(finite_or_zero(now.as_seconds()));
    }

    #[cfg(test)]
    pub(crate) fn confirmation_start_for_test(&self) -> f32 {
        self.confirm_start.unwrap_or(-1.0)
    }

    /// Advance and compose the status, front, and rear frames in Refloat's transition order.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub(crate) fn update(
        &mut self,
        config: &FloatOutBoyLedsConfig,
        input: Option<FloatOutBoyLedUpdate>,
        now: VescSeconds,
    ) -> bool {
        let Some(input) = input else {
            return false;
        };
        if input.run_state == crate::FloatOutBoyRunState::Startup
            || (!config.on && self.on_off_fade.is_zero())
        {
            self.run_state = input.run_state;
            return false;
        }

        let current_time = finite_or_zero(now.as_seconds());
        let prev_run_state = self.run_state;
        let prev_on_off_fade = self.on_off_fade;
        let was_upright = self.board_is_upright;
        let was_headlights_transitioning = self.headlights_time.is_some();
        let prev_direction_forward = self.direction_forward;
        let prev_direction_split = self.direction_split;

        self.update_dynamics(config, &input, current_time);

        let upright_changed = self.board_is_upright != was_upright;
        let fade = self.on_off_fade;
        let status_brightness = self.update_brightness_and_epochs(
            config,
            &input,
            prev_run_state,
            prev_on_off_fade,
            was_upright,
            current_time,
        );
        if input.run_state == crate::FloatOutBoyRunState::Disabled {
            self.status
                .render_disabled(status_brightness * fade, current_time);
            self.front
                .render_disabled(self.front_brightness * fade, current_time);
            self.rear
                .render_disabled(self.rear_brightness * fade, current_time);
            return true;
        }

        let utilization =
            self.update_status_dynamics(config, &input, upright_changed, current_time);
        let battery = Ratio::clamped(input.battery_level);
        self.render_status_strip(config, battery, utilization, current_time, false);

        let animation_time = current_time - self.anim_start;
        self.front.render_bar(
            &self.front_bar,
            self.front_brightness * fade,
            animation_time,
        );
        self.rear
            .render_bar(&self.rear_bar, self.rear_brightness * fade, animation_time);

        self.compose_transitions(
            config,
            was_headlights_transitioning,
            prev_direction_forward,
            prev_direction_split,
            current_time,
            fade,
        );
        self.render_status_strip(config, battery, utilization, current_time, true);
        true
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn render_status_strip(
        &mut self,
        config: &FloatOutBoyLedsConfig,
        battery: Ratio,
        utilization: (Ratio, LedPixel),
        current_time: f32,
        on_front: bool,
    ) {
        if on_front {
            if !config.lifted.status_on_front || self.status_on_front_blend.is_zero() {
                return;
            }
            let front_idle =
                config.lifted.lights_off && current_time - self.status_on_front_idle_time > 3.0;
            self.status_on_front_idle_blend = self
                .status_on_front_idle_blend
                .slew_toward(front_idle, LED_FADE_STEP);
        }

        let fade = self.on_off_fade;
        let (frame, brightness, blend, idle_blend, reverse) = if on_front {
            (
                &mut self.front,
                self.front_brightness,
                self.status_on_front_blend,
                self.status_on_front_idle_blend,
                true,
            )
        } else {
            (
                &mut self.status,
                self.status_brightness,
                Ratio::FULL,
                self.idle_blend,
                false,
            )
        };
        if !idle_blend.is_zero() {
            if on_front {
                frame.render_target(0, brightness * fade, blend);
            } else {
                let idle_time = current_time - self.status_anim_start;
                frame.render_bar(&config.status_idle, brightness * fade, idle_time);
            }
        }

        let eff_brightness = (brightness * fade).as_ratio();
        let red_percentage = config.status.red_bar_percentage;
        if !idle_blend.is_full() {
            if !self.utilization_blend.is_full() {
                frame.render_battery_status(
                    battery,
                    red_percentage,
                    reverse,
                    current_time,
                    eff_brightness,
                    blend.min(idle_blend.complement()).as_ratio(),
                );
            }
            if !self.utilization_blend.is_zero() {
                frame.render_status_progress(
                    utilization.0,
                    utilization.1,
                    red_bar_count(frame.count, red_percentage),
                    reverse,
                    eff_brightness,
                    self.utilization_blend.as_ratio(),
                );
            }
            if !self.left_sensor.is_zero() || !self.right_sensor.is_zero() {
                frame.render_footpads(
                    self.left_sensor,
                    self.right_sensor,
                    reverse,
                    eff_brightness,
                    blend.as_ratio(),
                );
            }
        }
        if let Some(progress) = self
            .confirm_start
            .map(|start| (current_time - start) / 0.8)
            .filter(|progress| (0.0..=1.0).contains(progress))
        {
            frame.render_confirmation(brightness * fade, progress);
        }
    }

    fn update_dynamics(
        &mut self,
        config: &FloatOutBoyLedsConfig,
        input: &FloatOutBoyLedUpdate,
        current_time: f32,
    ) {
        let pitch_degrees = finite_or_zero(input.pitch_degrees);
        let distance = finite_or_zero(input.distance);
        self.on_off_fade = self.on_off_fade.slew_toward(config.on, LED_FADE_STEP);

        if !self.board_is_upright && pitch_degrees > 60.0 {
            self.board_is_upright = true;
        } else if self.board_is_upright && pitch_degrees < 50.0 {
            self.board_is_upright = false;
        }

        let running = input.run_state == crate::FloatOutBoyRunState::Running;
        if input.run_state != self.run_state {
            if self.run_state == crate::FloatOutBoyRunState::Disabled
                || input.run_state == crate::FloatOutBoyRunState::Disabled
            {
                self.on_off_fade = Ratio::ZERO;
            }
            if running && self.headlights_time.is_none() {
                self.direction_forward = pitch_degrees >= 0.0;
                self.direction_split = if self.direction_forward { 1.0 } else { -1.0 };
            }
        }
        self.run_state = input.run_state;
        if input.run_state == crate::FloatOutBoyRunState::Disabled {
            return;
        }

        let show_sensors = config.status.show_sensors_while_running || !running;
        let both = !running && input.footpad == crate::FloatOutBoyFootpadState::Both;
        let left = show_sensors && (both || input.footpad == crate::FloatOutBoyFootpadState::Left);
        let right =
            show_sensors && (both || input.footpad == crate::FloatOutBoyFootpadState::Right);
        self.left_sensor = self.left_sensor.slew_toward(left, SENSOR_FADE_STEP);
        self.right_sensor = self.right_sensor.slew_toward(right, SENSOR_FADE_STEP);

        let headlights_should =
            running && input.mode != crate::FloatOutBoyMode::Flywheel && config.headlights_on;
        let was_transitioning = self.headlights_time.is_some();

        if let Some(transition_time) = self.headlights_time {
            let direction = if headlights_should { 1.0 } else { -1.0 };
            let elapsed = current_time - transition_time;
            let next_split = (self.headlights_split + direction * elapsed * 2.0).clamp(-1.0, 1.0);
            if next_split >= 1.0 || (!headlights_should && next_split <= -1.0) {
                self.headlights_on = headlights_should;
                self.headlights_time = None;
                self.headlights_split = next_split;
                self.split_distance = distance;
            } else {
                self.headlights_split = next_split;
                self.headlights_time = Some(current_time);
            }
        } else if !self.headlights_on && headlights_should {
            if running {
                if self.direction_split > 0.0 {
                    self.direction_split = 1.0;
                    self.direction_forward = true;
                } else {
                    self.direction_split = -1.0;
                    self.direction_forward = false;
                }
            }
            self.headlights_on = true;
            self.headlights_time = Some(current_time);
            self.headlights_split = -1.0;
        } else if self.headlights_on && !headlights_should {
            self.headlights_on = false;
            self.headlights_time = Some(current_time);
            self.headlights_split = -1.0;
        }

        if running && !was_transitioning && self.headlights_time.is_none() {
            let distance_change = match input.travel_direction {
                FloatOutBoyLedTravelDirection::Normal => distance - self.split_distance,
                FloatOutBoyLedTravelDirection::Reversed => self.split_distance - distance,
            };
            self.direction_split = (self.direction_split + distance_change * 2.0).clamp(-1.0, 1.0);
            self.split_distance = distance;
            if self.direction_split >= 1.0 {
                self.direction_forward = true;
            } else if self.direction_split <= -1.0 {
                self.direction_forward = false;
            }
        }
    }

    fn update_status_dynamics(
        &mut self,
        config: &FloatOutBoyLedsConfig,
        input: &FloatOutBoyLedUpdate,
        reset_idle: bool,
        current_time: f32,
    ) -> (Ratio, LedPixel) {
        if reset_idle || !input.footpad.is_clear() {
            self.idle_time = current_time;
        }

        let (duty, motor_current, battery_current) = if input.run_state
            == crate::FloatOutBoyRunState::Running
            && input.mode != crate::FloatOutBoyMode::Flywheel
        {
            (
                Ratio::clamped(input.duty_cycle.abs() * 10.0 / 9.0),
                Ratio::clamped(input.motor_current_saturation),
                Ratio::clamped(input.battery_current_saturation),
            )
        } else {
            (Ratio::ZERO, Ratio::ZERO, Ratio::ZERO)
        };
        let mut utilization = duty;
        let mut utilization_color = COLOR_DUTY;
        if motor_current.as_ratio() > utilization.as_ratio() {
            utilization = motor_current;
            utilization_color = COLOR_MOTOR_CURRENT;
        }
        if battery_current.as_ratio() > utilization.as_ratio() {
            utilization = battery_current;
            utilization_color = COLOR_BATTERY_CURRENT;
        }
        // Upstream 73086101 reuses this serialized field as the motor-utilization threshold.
        let utilization_threshold = config.status.duty_threshold.as_ratio().max(0.15);
        let utilization_target = if utilization.as_ratio() > utilization_threshold {
            Ratio::FULL
        } else if utilization.as_ratio() < utilization_threshold - 0.1 {
            Ratio::ZERO
        } else {
            self.utilization_blend
        };
        self.utilization_blend = self
            .utilization_blend
            .slew_toward(utilization_target, UTILIZATION_FADE_STEP);

        if self.left_sensor.is_full() || self.right_sensor.is_full() {
            self.idle_blend = Ratio::ZERO;
        }
        let idle = config.status.idle_timeout > 0
            && current_time - self.idle_time > f32::from(config.status.idle_timeout);
        if idle && self.idle_blend.is_zero() {
            self.status_anim_start = current_time;
        }
        self.idle_blend = self.idle_blend.slew_toward(idle, LED_FADE_STEP);
        if input.moving {
            self.idle_time = current_time;
        }
        (utilization, utilization_color)
    }

    fn update_brightness_and_epochs(
        &mut self,
        config: &FloatOutBoyLedsConfig,
        input: &FloatOutBoyLedUpdate,
        prev_run_state: crate::FloatOutBoyRunState,
        prev_on_off_fade: Ratio,
        was_upright: bool,
        current_time: f32,
    ) -> Ratio {
        let was_startup = prev_run_state == crate::FloatOutBoyRunState::Startup;
        let upright = self.board_is_upright;
        if (config.on && prev_on_off_fade.is_zero()) || was_startup {
            self.anim_start = current_time;
            self.idle_time = current_time;
            self.status_on_front_idle_time = current_time;
        }
        if was_upright && !upright && config.lifted.lights_off {
            self.anim_start = current_time;
        }
        if was_startup {
            if upright {
                self.status_on_front_blend = Ratio::FULL;
            }
        } else if input.run_state == crate::FloatOutBoyRunState::Disabled
            && prev_run_state != crate::FloatOutBoyRunState::Disabled
        {
            self.anim_start = current_time;
        }
        if !input.footpad.is_clear() || (!was_upright && upright) {
            self.status_on_front_idle_time = current_time;
        }

        let status_on_front = config.lifted.status_on_front
            && input.run_state == crate::FloatOutBoyRunState::Ready
            && upright;
        let mut status_target = if config.headlights_on {
            config.status.brightness_headlights_on
        } else {
            config.status.brightness_headlights_off
        };
        if !self.idle_blend.is_zero() {
            status_target = status_target.min(config.status_idle.brightness);
        }
        self.status_brightness = self
            .status_brightness
            .slew_toward(status_target, LED_FADE_STEP);

        let front_target = if status_on_front {
            self.status_brightness
        } else if upright && config.lifted.lights_off {
            Ratio::ZERO
        } else {
            self.front_bar.brightness
        };
        let rear_target = if upright && config.lifted.lights_off {
            Ratio::ZERO
        } else {
            self.rear_bar.brightness
        };
        self.front_brightness = slew_led_brightness(self.front_brightness, front_target);
        self.rear_brightness = slew_led_brightness(self.rear_brightness, rear_target);
        self.status_on_front_blend = self
            .status_on_front_blend
            .slew_toward(status_on_front, LED_FADE_STEP);
        self.status_brightness
    }

    fn ensure_cipher_maps(&mut self, seed: u32) {
        if self.cipher_seed == Some(seed) {
            return;
        }
        let front_len = self.front.len();
        let rear_len = self.rear.len();
        init_cipher_map(
            seed,
            self.front_cipher_map
                .get_mut(..front_len)
                .unwrap_or_default(),
        );
        if rear_len == front_len {
            self.rear_cipher_map = self.front_cipher_map;
        } else {
            init_cipher_map(
                seed,
                self.rear_cipher_map.get_mut(..rear_len).unwrap_or_default(),
            );
        }
        self.cipher_seed = Some(seed);
    }

    fn compose_transitions(
        &mut self,
        config: &FloatOutBoyLedsConfig,
        was_headlights_transitioning: bool,
        prev_direction_forward: bool,
        prev_direction_split: f32,
        current_time: f32,
        fade: Ratio,
    ) {
        let seed = crate::protocol::saturating_trunc_f32_to_u32(self.anim_start);
        let headlights_transitioning = self.headlights_time.is_some();
        if headlights_transitioning || was_headlights_transitioning {
            let targets =
                select_front_rear_bars(config, self.headlights_on, self.direction_forward);
            let split = if self.headlights_on && !headlights_transitioning {
                1.0
            } else {
                self.headlights_split
            };
            self.render_pair_transition(config.headlights_transition, split, seed, fade, targets);
            if !headlights_transitioning {
                self.finish_bar_transition(targets, current_time);
            }
        }
        if self.headlights_on
            && !headlights_transitioning
            && (self.direction_split.abs() < 1.0
                || self.direction_split.to_bits() != prev_direction_split.to_bits())
        {
            let targets = select_front_rear_bars(config, true, !prev_direction_forward);
            let progress = if prev_direction_forward {
                -self.direction_split
            } else {
                self.direction_split
            };
            self.render_pair_transition(config.direction_transition, progress, seed, fade, targets);
            if self.direction_split.abs() >= 1.0 {
                let targets = select_front_rear_bars(config, true, self.direction_forward);
                self.finish_bar_transition(targets, current_time);
            }
        }
    }

    fn finish_bar_transition(
        &mut self,
        targets: (&FloatOutBoyLedBarConfig, &FloatOutBoyLedBarConfig),
        current_time: f32,
    ) {
        self.front_bar = *targets.0;
        self.rear_bar = *targets.1;
        self.front_brightness = targets.0.brightness;
        self.rear_brightness = targets.1.brightness;
        self.anim_start = current_time;
        self.cipher_seed = None;
    }

    fn render_pair_transition(
        &mut self,
        mode: FloatOutBoyLedTransition,
        progress: f32,
        seed: u32,
        fade: Ratio,
        targets: (&FloatOutBoyLedBarConfig, &FloatOutBoyLedBarConfig),
    ) {
        if matches!(
            mode,
            FloatOutBoyLedTransition::Cipher | FloatOutBoyLedTransition::MonoCipher
        ) {
            self.ensure_cipher_maps(seed);
        }
        let front_from = FloatOutBoyLedBarConfig {
            brightness: self.front_brightness,
            ..self.front_bar
        };
        let rear_from = FloatOutBoyLedBarConfig {
            brightness: self.rear_brightness,
            ..self.rear_bar
        };
        self.front.render_transition(
            mode,
            progress,
            &self.front_cipher_map,
            &front_from,
            targets.0,
            fade,
        );
        self.rear.render_transition(
            mode,
            progress,
            &self.rear_cipher_map,
            &rear_from,
            targets.1,
            fade,
        );
    }
}

/// Allocation-free packed pixels (`0xWWRRGGBB`) for one configured internal LED strip.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FloatOutBoyLedStripFrame {
    count: u8,
    pixels: [LedPixel; MAX_LED_STRIP_PIXELS],
}

impl Default for FloatOutBoyLedStripFrame {
    fn default() -> Self {
        Self::new(0)
    }
}

const fn map_strip_index(index: usize, len: usize, reverse: bool) -> usize {
    if reverse {
        len.saturating_sub(index).saturating_sub(1)
    } else {
        index
    }
}

fn red_bar_count(pixel_count: u8, red_percentage: Ratio) -> usize {
    usize::from(crate::protocol::saturating_trunc_f32_to_u8(
        vesc_math::round(f32::from(pixel_count) * red_percentage.as_ratio()),
    ))
}

impl FloatOutBoyLedStripFrame {
    /// Build a cleared frame for one strip length (clamped to [`MAX_LED_STRIP_PIXELS`]).
    #[must_use]
    pub const fn new(count: u8) -> Self {
        let count = if count > MAX_LED_STRIP_PIXELS_U8 {
            MAX_LED_STRIP_PIXELS_U8
        } else {
            count
        };
        Self {
            count,
            pixels: [0; MAX_LED_STRIP_PIXELS],
        }
    }

    /// Initialize an empty cleared frame directly in place.
    pub(crate) fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(FloatOutBoyLedStripFrame {
            zeroed {
                count: vescpkg_rs::pin_init::zeroed(),
                pixels: vescpkg_rs::pin_init::zeroed(),
            }
        })
    }

    /// Reset pixel count and clear the entire frame in place.
    pub(crate) fn reset(&mut self, count: u8) {
        self.count = count.min(MAX_LED_STRIP_PIXELS_U8);
        self.pixels.fill(0);
    }

    /// Return the active pixel count (at most [`MAX_LED_STRIP_PIXELS`]).
    #[must_use]
    pub(crate) fn len(&self) -> usize {
        usize::from(self.count)
    }

    /// Return the active logical pixels in packed `0xWWRRGGBB` format.
    #[cfg(test)]
    #[must_use]
    pub(crate) fn pixels(&self) -> &[LedPixel] {
        self.pixels.get(..self.len()).unwrap_or_default()
    }

    /// Return one packed `0xWWRRGGBB` pixel in physical strip order, or `0` if out of bounds.
    #[must_use]
    pub(crate) fn physical_pixel(&self, index: usize, reversed: bool) -> LedPixel {
        let len = self.len();
        if index >= len {
            return 0;
        }
        self.pixels
            .get(map_strip_index(index, len, reversed))
            .copied()
            .unwrap_or(0)
    }

    /// Gamma-correct (`round(c^2 / 255)`) and reorder one packed `0xWWRRGGBB` pixel for a physical strip.
    #[must_use]
    pub(crate) fn color_channels(
        pixel: LedPixel,
        order: FloatOutBoyLedColorOrder,
    ) -> ([u8; 4], usize) {
        let [white, red, green, blue] = pixel.to_be_bytes().map(|c| vesc_math::scale_u8(c, c));
        match order {
            FloatOutBoyLedColorOrder::Grb => ([green, red, blue, 0], 3),
            FloatOutBoyLedColorOrder::Grbw => ([green, red, blue, white], 4),
            FloatOutBoyLedColorOrder::Rgb => ([red, green, blue, 0], 3),
            FloatOutBoyLedColorOrder::Wrgb => ([white, red, green, blue], 4),
        }
    }

    fn pixels_mut(&mut self) -> &mut [LedPixel] {
        let len = self.len();
        self.pixels.get_mut(..len).unwrap_or_default()
    }

    fn render_footpads(
        &mut self,
        left: Ratio,
        right: Ratio,
        reverse_roles: bool,
        brightness: f32,
        blend: f32,
    ) {
        let len = self.len();
        if len == 0 {
            return;
        }
        let offset = len.div_ceil(2).saturating_sub(1);
        let right_offset = len.saturating_sub(offset).saturating_sub(1);
        let (left, right) = if reverse_roles {
            (right.as_ratio(), left.as_ratio())
        } else {
            (left.as_ratio(), right.as_ratio())
        };
        let eff_blend = blend.min(left.max(right));

        for index in 0..len {
            let mut dim = 0.0_f32;
            if left > 0.0 && index <= offset {
                dim = if index == offset { 0.6 * left } else { left };
            }
            if right > 0.0 && index >= right_offset {
                let right_dim = if index == right_offset {
                    0.6 * right
                } else {
                    right
                };
                dim = dim.max(right_dim);
            }
            self.render_pixel_blended(index, COLOR_FOOTPAD, brightness * dim, eff_blend);
        }
    }

    /// Paint one Refloat status progress bar over this strip.
    ///
    /// When `red_end_count > 0`, the top `red_end_count` LEDs render in the red
    /// warning color; callers using a full-bar warning (low battery) pass the
    /// warning color directly with `red_end_count = 0`.
    fn render_status_progress(
        &mut self,
        value: Ratio,
        color: LedPixel,
        red_end_count: usize,
        reverse: bool,
        brightness: f32,
        blend: f32,
    ) {
        let len = self.len();
        let progress = f32::from(self.count) * value.as_ratio();
        let offset = usize::from(crate::protocol::saturating_trunc_f32_to_u8(progress));
        let remaining = (progress - vesc_math::floor(progress)) * 0.7;
        let red_offset = len.saturating_sub(red_end_count);

        for index in 0..len {
            let (target, dim) = if index <= offset {
                let target = if index >= red_offset {
                    COLOR_RED_BAR
                } else {
                    color
                };
                (target, if index == offset { remaining } else { 1.0 })
            } else {
                (0, 1.0)
            };
            self.render_pixel_blended(
                map_strip_index(index, len, reverse),
                target,
                brightness * dim,
                blend,
            );
        }
    }

    fn render_battery_status(
        &mut self,
        battery: Ratio,
        red_percentage: Ratio,
        reverse: bool,
        current_time: f32,
        brightness: f32,
        blend: f32,
    ) {
        let len_float = f32::from(self.count);
        let progress = len_float * battery.as_ratio();
        let floor_progress = vesc_math::floor(progress);
        let ceil_progress = if progress > floor_progress {
            floor_progress + 1.0
        } else {
            floor_progress
        };
        let red_count = red_bar_count(self.count, red_percentage);
        let low_battery =
            usize::from(crate::protocol::saturating_trunc_f32_to_u8(ceil_progress)) <= red_count;
        let color = if low_battery {
            COLOR_RED_BAR
        } else {
            COLOR_BATTERY
        };
        self.render_status_progress(battery, color, 0, reverse, brightness, blend);

        let len = self.len();
        if self.count == 0 || battery.as_ratio() > 1.0 / len_float {
            return;
        }
        let index = if reverse { len.saturating_sub(1) } else { 0 };
        let blink = 0.15 + 0.85 * refloat_cosine_progress(current_time * 2.0);
        self.render_pixel_blended(index, COLOR_LOW_BATTERY, brightness * blink, blend);
    }

    /// Paint Refloat's disabled red pulse.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub fn render_disabled(&mut self, brightness: Ratio, time: f32) {
        self.render_pulse_shape(COLOR_RED, 0, brightness, time / 2.0, 3.0);
    }

    /// Paint Refloat's status-confirm pulse over this strip.
    pub fn render_confirmation(&mut self, brightness: Ratio, progress: f32) {
        let len_float = f32::from(self.count);
        let progress = progress.min(1.0);
        let blend_time = 0.06;
        let blend = if progress <= blend_time {
            progress / blend_time
        } else if progress >= 1.0 - blend_time {
            (1.0 - progress) / blend_time
        } else {
            1.0
        };
        let period = 1.0 - blend_time;
        let half_period = period * 0.5;
        let progress = (progress - blend_time).min(period);
        let mut pulse = if progress <= half_period {
            progress / half_period * 1.5
        } else {
            (period - progress) / half_period * 1.5
        };
        if pulse > 1.0 {
            pulse = 2.0 - pulse;
        }
        pulse *= pulse;

        let sides = len_float * 0.1;
        let center = len_float * 0.125;
        let length = len_float * 0.5 - sides - center;
        let offset = sides + length * (1.0 - pulse);
        let feather = len_float * 0.25;
        self.render_feathered_pulse(
            offset,
            feather,
            1.0,
            0,
            COLOR_CONFIRM,
            brightness,
            Ratio::clamped(blend),
        );
    }

    /// Render one currently implemented Refloat bar animation.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub fn render_bar(&mut self, bar: &FloatOutBoyLedBarConfig, brightness: Ratio, time: f32) {
        let time = time * bar.speed();
        let target = match bar.animation_mode {
            FloatOutBoyLedAnimationMode::Felony => {
                return self.render_felony(bar, brightness, time);
            }
            FloatOutBoyLedAnimationMode::RainbowCycle => {
                let step = crate::protocol::saturating_trunc_f32_to_u8(vesc_math::fmod(
                    time.max(0.0) * 10.0,
                    10.0,
                ))
                .rem_const::<10>();
                let hue = crate::protocol::saturating_trunc_f32_to_u8(f32::from(step) * 25.5);
                refloat_hue_to_pixel(hue)
            }
            FloatOutBoyLedAnimationMode::RainbowFade => {
                let hue =
                    crate::protocol::saturating_trunc_f32_to_u8(vesc_math::fmod(time, 1.0) * 255.0);
                refloat_hue_to_pixel(hue)
            }
            FloatOutBoyLedAnimationMode::RainbowRoll => {
                if self.count == 0 {
                    return;
                }
                let len_float = f32::from(self.count);
                let offset = vesc_math::fmod(time, 1.0) * 255.0;
                let brightness = brightness.as_ratio();
                for index in 0..self.len() {
                    let index_u8 = u8::try_from(index).unwrap_or_default();
                    let raw_hue = 255.0 / len_float * f32::from(index_u8) + offset;
                    let hue = crate::protocol::saturating_trunc_f32_to_u8(vesc_math::fmod(
                        raw_hue.max(0.0),
                        256.0,
                    ));
                    self.render_pixel_blended(index, refloat_hue_to_pixel(hue), brightness, 1.0);
                }
                return;
            }
            FloatOutBoyLedAnimationMode::Pulse => {
                return self.render_pulse_shape(
                    color_pixel(bar.primary_color),
                    color_pixel(bar.secondary_color),
                    brightness,
                    time,
                    5.0,
                );
            }
            FloatOutBoyLedAnimationMode::KnightRider => {
                return self.render_knight_rider(bar, brightness, time);
            }
            FloatOutBoyLedAnimationMode::Solid => color_pixel(bar.primary_color),
            FloatOutBoyLedAnimationMode::Fade => blend_colors(
                color_pixel(bar.secondary_color),
                color_pixel(bar.primary_color),
                refloat_cosine_progress(time),
            ),
            FloatOutBoyLedAnimationMode::Strobe => {
                let color = if vesc_math::fmod(time, 2.0) >= 1.0 {
                    bar.secondary_color
                } else {
                    bar.primary_color
                };
                color_pixel(color)
            }
        };
        self.render_target(target, brightness, Ratio::FULL);
    }

    /// Render one Refloat transition over the existing source frame.
    #[cfg_attr(target_arch = "arm", inline(never))]
    pub fn render_transition(
        &mut self,
        transition: FloatOutBoyLedTransition,
        progress: f32,
        cipher_map: &[u8],
        from_bar: &FloatOutBoyLedBarConfig,
        to_bar: &FloatOutBoyLedBarConfig,
        on_off_fade: Ratio,
    ) {
        match transition {
            FloatOutBoyLedTransition::Fade => {
                let blend = Ratio::clamped(progress.midpoint(1.0));
                let brightness = from_bar
                    .brightness
                    .lerp(to_bar.brightness, blend.as_ratio())
                    * on_off_fade;
                self.render_target(transition_target(to_bar), brightness, blend);
            }
            FloatOutBoyLedTransition::FadeOutIn => {
                let (target, blend, brightness_progress) = if progress <= 0.0 {
                    let blend = Ratio::clamped(progress + 1.0);
                    (0, blend, blend.as_ratio())
                } else {
                    (
                        blend_colors(0, transition_target(to_bar), progress),
                        Ratio::FULL,
                        progress,
                    )
                };
                let brightness = from_bar
                    .brightness
                    .lerp(to_bar.brightness, brightness_progress)
                    * on_off_fade;
                self.render_target(target, brightness, blend);
            }
            FloatOutBoyLedTransition::Cipher | FloatOutBoyLedTransition::MonoCipher => {
                self.render_cipher(
                    transition,
                    progress,
                    cipher_map,
                    from_bar,
                    to_bar,
                    on_off_fade,
                );
            }
        }
    }

    fn render_cipher(
        &mut self,
        transition: FloatOutBoyLedTransition,
        progress: f32,
        cipher_map: &[u8],
        from_bar: &FloatOutBoyLedBarConfig,
        to_bar: &FloatOutBoyLedBarConfig,
        on_off_fade: Ratio,
    ) {
        let len = self.len();
        if len == 0 {
            return;
        }

        let len_i16 = i16::try_from(len).unwrap_or_default();
        let stop = crate::protocol::saturating_trunc_f32_to_i16(progress * f32::from(len_i16));
        let target = transition_target(to_bar);
        let mid_brightness =
            (from_bar.brightness.lerp(to_bar.brightness, 0.5) * on_off_fade).as_ratio();
        let target_brightness = (to_bar.brightness * on_off_fade).as_ratio();
        let from_primary = color_pixel(from_bar.primary_color);

        for index in 1_i16.saturating_sub(len_i16)..=stop {
            let (target_index, pixel, brightness) = if index <= 0 {
                let source_index = usize::try_from(index.saturating_neg()).unwrap_or_default();
                let target_index =
                    usize::from(cipher_map.get(source_index).copied().unwrap_or_default());
                let random_seed =
                    u32::try_from(source_index.saturating_add(target_index)).unwrap_or_default();
                let random = u8::try_from(refloat_random(random_seed) % 256).unwrap_or_default();
                let pixel = if refloat_random(random_seed.wrapping_add(17)) % 8 < 3 {
                    0
                } else if transition == FloatOutBoyLedTransition::MonoCipher {
                    blend_colors(from_primary, target, f32::from(random) / 256.0)
                } else {
                    let white = u8::try_from(
                        (refloat_random(random_seed.wrapping_add(23)) % 128).wrapping_add(80),
                    )
                    .unwrap_or_default();
                    refloat_hue_to_pixel(random) | pack_rgb(white, white, white)
                };
                (target_index, pixel, mid_brightness)
            } else {
                let offset = usize::try_from(index.saturating_sub(1)).unwrap_or_default();
                (
                    usize::from(cipher_map.get(offset).copied().unwrap_or_default()),
                    target,
                    target_brightness,
                )
            };
            self.render_pixel_blended(target_index, pixel, brightness, 1.0);
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn render_pixel_blended(
        &mut self,
        index: usize,
        target: LedPixel,
        brightness: f32,
        blend: f32,
    ) {
        if let Some(pixel) = self.pixels.get_mut(index) {
            *pixel = blend_pixel(*pixel, target, brightness, blend);
        }
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "shared feathered-pulse helper for confirmation and pulse animations"
    )]
    fn render_feathered_pulse(
        &mut self,
        offset: f32,
        feather: f32,
        fade: f32,
        from: LedPixel,
        to: LedPixel,
        brightness: Ratio,
        blend: Ratio,
    ) {
        let len = self.len();
        let len_float = f32::from(self.count);
        let brightness = brightness.as_ratio();
        let blend = blend.as_ratio();
        for index in 0..len {
            let index_float = f32::from(u8::try_from(index).unwrap_or_default());
            let distance = (index_float - offset + 1.0).min(len_float - offset - index_float);
            let target = blend_colors(from, to, (distance / feather).clamp(0.0, 1.0) * fade);
            self.render_pixel_blended(index, target, brightness, blend);
        }
    }

    fn render_pulse_shape(
        &mut self,
        primary: LedPixel,
        secondary: LedPixel,
        brightness: Ratio,
        time: f32,
        center_divisor: f32,
    ) {
        let len_float = f32::from(self.count);
        if len_float == 0.0 {
            return;
        }
        let progress = refloat_cosine_progress(time);
        let center = len_float / center_divisor;
        let length = len_float / 2.0 - center;
        let offset = length * (1.0 - progress);
        let feather = len_float / 4.0;
        let ratio = center / length;
        let fade = if time < ratio { time / ratio } else { 1.0 };
        self.render_feathered_pulse(
            offset,
            feather,
            fade,
            secondary,
            primary,
            brightness,
            Ratio::FULL,
        );
    }

    fn render_knight_rider(&mut self, bar: &FloatOutBoyLedBarConfig, brightness: Ratio, time: f32) {
        if self.count == 0 {
            return;
        }
        let len_float = f32::from(self.count);
        let tail = f32::from(self.count.div_const::<3>().saturating_add(1));
        let time = time * 0.7;
        let backlight = if time > 0.3 { 0.08 } else { 0.0 };
        let first = len_float * vesc_math::fmod(time, 2.0) - 0.5 * len_float - 1.0;
        let second = 1.5 * len_float - len_float * vesc_math::fmod(time - 1.0, 2.0);
        let primary = color_pixel(bar.primary_color);
        let secondary = color_pixel(bar.secondary_color);
        let brightness = brightness.as_ratio();
        for index in 0..self.len() {
            let pixel_index = index;
            let index = f32::from(u8::try_from(pixel_index).unwrap_or_default());
            let trail_blend = |position, direction| {
                let distance = direction * (position - index);
                if (0.0..=tail).contains(&distance) {
                    (tail - distance) / tail
                } else if distance > -1.0 && distance < 0.0 {
                    distance + 1.0
                } else {
                    backlight
                }
            };
            let blend = trail_blend(first, 1.0_f32).max(trail_blend(second, -1.0));
            self.render_pixel_blended(
                pixel_index,
                blend_colors(secondary, primary, blend),
                brightness,
                1.0,
            );
        }
    }

    fn render_felony(&mut self, bar: &FloatOutBoyLedBarConfig, brightness: Ratio, time: f32) {
        let phase = vesc_math::fmod(time, 0.15);
        let len = self.len();
        let stop = len / 2;
        let start = stop.saturating_add(len & 1);
        let primary = color_pixel(bar.primary_color);
        let secondary = color_pixel(bar.secondary_color);
        let brightness = brightness.as_ratio();
        for index in 0..len {
            let target = if phase < 0.05 {
                if index < stop { primary } else { 0 }
            } else if phase < 0.1 {
                if index >= start { secondary } else { 0 }
            } else if index < stop {
                secondary
            } else if index >= start {
                primary
            } else {
                0
            };
            self.render_pixel_blended(index, target, brightness, 1.0);
        }
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn render_target(&mut self, target: LedPixel, brightness: Ratio, blend: Ratio) {
        let brightness = brightness.as_ratio();
        let blend = blend.as_ratio();
        for pixel in self.pixels_mut() {
            *pixel = blend_pixel(*pixel, target, brightness, blend);
        }
    }
}

fn transition_target(bar: &FloatOutBoyLedBarConfig) -> LedPixel {
    color_pixel(match bar.animation_mode {
        FloatOutBoyLedAnimationMode::Solid => bar.primary_color,
        FloatOutBoyLedAnimationMode::Fade
        | FloatOutBoyLedAnimationMode::Pulse
        | FloatOutBoyLedAnimationMode::Strobe
        | FloatOutBoyLedAnimationMode::KnightRider
        | FloatOutBoyLedAnimationMode::Felony
        | FloatOutBoyLedAnimationMode::RainbowCycle
        | FloatOutBoyLedAnimationMode::RainbowFade
        | FloatOutBoyLedAnimationMode::RainbowRoll => bar.secondary_color,
    })
}

const fn select_front_rear_bars(
    config: &FloatOutBoyLedsConfig,
    headlights_on: bool,
    direction_forward: bool,
) -> (&FloatOutBoyLedBarConfig, &FloatOutBoyLedBarConfig) {
    if !headlights_on {
        (&config.front, &config.rear)
    } else if direction_forward {
        (&config.headlights, &config.taillights)
    } else {
        (&config.taillights, &config.headlights)
    }
}

fn refloat_random(seed: u32) -> u32 {
    seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223)
}

fn init_cipher_map(seed: u32, values: &mut [u8]) {
    for (value, slot) in (0_u8..).zip(values.iter_mut()) {
        *slot = value;
    }
    for index in (1..values.len()).rev() {
        let divisor = u32::try_from(index).unwrap_or(1);
        let target = usize::try_from(
            refloat_random(seed.wrapping_add(u32::try_from(index).unwrap_or_default()))
                .checked_rem(divisor)
                .unwrap_or_default(),
        )
        .unwrap_or_default();
        if let (Some(&a), Some(&b)) = (values.get(index), values.get(target)) {
            if let Some(slot) = values.get_mut(index) {
                *slot = b;
            }
            if let Some(slot) = values.get_mut(target) {
                *slot = a;
            }
        }
    }
}

#[cfg(test)]
fn build_cipher_map(seed: u32, len: usize) -> [u8; MAX_LED_STRIP_PIXELS] {
    let mut map = [0_u8; MAX_LED_STRIP_PIXELS];
    let len = len.min(MAX_LED_STRIP_PIXELS);
    init_cipher_map(seed, map.get_mut(..len).unwrap_or_default());
    map
}

fn refloat_cosine_progress(time: f32) -> f32 {
    let rounded = vesc_math::round(time);
    let mut x = (time - rounded) * core::f32::consts::PI;
    x *= x;
    let cosine = 2.5 * x / (x + core::f32::consts::PI * core::f32::consts::PI);
    let rounded = crate::protocol::saturating_trunc_f32_to_u32(rounded);
    if rounded.checked_rem(2) == Some(1) {
        1.0 - cosine
    } else {
        cosine
    }
}

fn refloat_hue_to_pixel(hue: u8) -> LedPixel {
    const RGB: &[u8; 256 * 3] = include_bytes!(concat!(env!("OUT_DIR"), "/rainbow.rgb"));
    let [red, green, blue] = RGB
        .as_chunks::<3>()
        .0
        .get(usize::from(hue))
        .copied()
        .unwrap_or_default();
    pack_rgb(red, green, blue)
}

#[cfg(test)]
mod renderer_tests;
