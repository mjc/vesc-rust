//! Pure 30 Hz Refloat LED state machine composing status, front, and rear
//! [`FloatOutBoyLedStripFrame`]s.

use vescpkg_rs::{Ratio, VescSeconds};

use super::{
    COLOR_BATTERY_CURRENT, COLOR_DUTY, COLOR_MOTOR_CURRENT, FloatOutBoyHardwareLedsConfig,
    FloatOutBoyLedBarConfig, FloatOutBoyLedStripFrame, FloatOutBoyLedTransition,
    FloatOutBoyLedTravelDirection, FloatOutBoyLedUpdate, FloatOutBoyLedsConfig, LedPixel,
    MAX_LED_STRIP_PIXELS, finite_or_zero, red_bar_count, refloat_random,
};

const LED_FADE_STEP: Ratio = Ratio::from_ratio_const(3.0 / 30.0);
const SENSOR_FADE_STEP: Ratio = Ratio::from_ratio_const(10.0 / 30.0);
const UTILIZATION_FADE_STEP: Ratio = Ratio::from_ratio_const(5.0 / 30.0);

#[cfg_attr(target_arch = "arm", inline(never))]
fn slew_led_brightness(current: Ratio, target: Ratio) -> Ratio {
    current.slew_toward(target, LED_FADE_STEP)
}

pub(super) const fn select_front_rear_bars(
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
pub(super) fn build_cipher_map(seed: u32, len: usize) -> [u8; MAX_LED_STRIP_PIXELS] {
    let mut map = [0_u8; MAX_LED_STRIP_PIXELS];
    let len = len.min(MAX_LED_STRIP_PIXELS);
    init_cipher_map(seed, map.get_mut(..len).unwrap_or_default());
    map
}

/// Pure composed status/front/rear frames and 30 Hz animation state for internal LEDs.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FloatOutBoyLedRenderer {
    run_state: crate::FloatOutBoyRunState,
    pub(super) board_is_upright: bool,
    pub(super) on_off_fade: Ratio,
    pub(super) left_sensor: Ratio,
    pub(super) right_sensor: Ratio,
    pub(super) headlights_on: bool,
    pub(super) headlights_time: Option<f32>,
    pub(super) headlights_split: f32,
    pub(super) direction_forward: bool,
    pub(super) direction_split: f32,
    split_distance: f32,
    status_brightness: Ratio,
    utilization_blend: Ratio,
    pub(super) idle_blend: Ratio,
    pub(super) idle_time: f32,
    status_anim_start: f32,
    /// Current status-strip frame.
    pub status: FloatOutBoyLedStripFrame,
    /// Current front-strip frame.
    pub front: FloatOutBoyLedStripFrame,
    /// Current rear-strip frame.
    pub rear: FloatOutBoyLedStripFrame,
    front_bar: FloatOutBoyLedBarConfig,
    rear_bar: FloatOutBoyLedBarConfig,
    pub(super) anim_start: f32,
    confirm_start: Option<f32>,
    front_brightness: Ratio,
    rear_brightness: Ratio,
    status_on_front_blend: Ratio,
    status_on_front_idle_blend: Ratio,
    status_on_front_idle_time: f32,
    pub(super) front_cipher_map: [u8; MAX_LED_STRIP_PIXELS],
    pub(super) rear_cipher_map: [u8; MAX_LED_STRIP_PIXELS],
    pub(super) cipher_seed: Option<u32>,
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
