//! Float Out Boy external-beeper sequencing.

use core::num::NonZeroU8;
pub(crate) use vescpkg_rs::DigitalOutputLevel as FloatOutBoyBeeperLevel;
use vescpkg_rs::{SystemInstant, TickDuration};

/// Source-defined alert sequences used by Float Out Boy's BMS paths.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum FloatOutBoyBeeperAlert {
    Short(u8),
    Long(u8),
}

// Refloat main uses 0.05 and 0.25 seconds after `0274273c`.
const SHORT_BEEP_PERIOD: TickDuration = TickDuration::saturating_from_millis(50);
const LONG_BEEP_PERIOD: TickDuration = TickDuration::saturating_from_millis(250);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BeeperState {
    Disabled,
    Idle,
    Alert {
        remaining_transitions: NonZeroU8,
        period: TickDuration,
        timer: SystemInstant,
    },
}

/// Float Out Boy's source-compatible external-beeper state machine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct FloatOutBoyBeeper {
    state: BeeperState,
    now: SystemInstant,
    pending_level: Option<FloatOutBoyBeeperLevel>,
}

impl Default for FloatOutBoyBeeper {
    fn default() -> Self {
        Self::new(crate::config::FLOAT_OUT_BOY_DEFAULT_CONFIG[248] != 0)
    }
}

impl FloatOutBoyBeeper {
    pub(crate) fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(FloatOutBoyBeeper {
            zeroed { now: vescpkg_rs::pin_init::zeroed() },
            state: if crate::config::FLOAT_OUT_BOY_DEFAULT_CONFIG[248] != 0 {
                BeeperState::Idle
            } else {
                BeeperState::Disabled
            },
            pending_level: None,
        })
    }

    pub(crate) const fn new(enabled: bool) -> Self {
        Self {
            state: if enabled {
                BeeperState::Idle
            } else {
                BeeperState::Disabled
            },
            now: SystemInstant::from_ticks(0),
            pending_level: None,
        }
    }

    pub(crate) fn sync_clock(&mut self, now: SystemInstant) {
        self.now = now;
    }

    pub(crate) fn alert(&mut self, alert: FloatOutBoyBeeperAlert) {
        if let BeeperState::Idle = self.state {
            let (count, period) = match alert {
                FloatOutBoyBeeperAlert::Short(count) => (count, SHORT_BEEP_PERIOD),
                FloatOutBoyBeeperAlert::Long(count) => (count, LONG_BEEP_PERIOD),
            };
            // `count.saturating_mul(2).saturating_add(1)` is always at least 1.
            self.state = BeeperState::Alert {
                remaining_transitions: NonZeroU8::MIN.saturating_add(count.saturating_mul(2)),
                period,
                timer: self.now,
            };
        }
    }

    pub(crate) fn set_enabled(&mut self, enabled: bool) {
        // Refloat's unused `beeper_enable` helper also drives low here, but
        // `configure` assigns the flag directly and can leave the pin high.
        // Keep the intended fail-safe behavior instead of reproducing that bug.
        match (self.state, enabled) {
            (BeeperState::Disabled, true) => self.state = BeeperState::Idle,
            (BeeperState::Idle | BeeperState::Alert { .. }, false) => {
                self.pending_level = Some(FloatOutBoyBeeperLevel::Low);
                self.state = BeeperState::Disabled;
            }
            (BeeperState::Disabled, false)
            | (BeeperState::Idle | BeeperState::Alert { .. }, true) => {}
        }
    }

    fn set_level(&mut self, level: FloatOutBoyBeeperLevel, force: bool) {
        let allowed = match self.state {
            BeeperState::Idle => true,
            BeeperState::Alert { .. } => force,
            BeeperState::Disabled => force && level == FloatOutBoyBeeperLevel::Low,
        };
        if allowed {
            self.pending_level = Some(level);
        }
    }

    pub(crate) fn on(&mut self, force: bool) {
        self.set_level(FloatOutBoyBeeperLevel::High, force);
    }

    pub(crate) fn off(&mut self, force: bool) {
        self.set_level(FloatOutBoyBeeperLevel::Low, force);
    }

    pub(crate) fn take_level(&mut self) -> Option<FloatOutBoyBeeperLevel> {
        self.pending_level.take()
    }

    pub(crate) fn tick_at(&mut self, now: SystemInstant) -> Option<FloatOutBoyBeeperLevel> {
        self.now = now;
        if let BeeperState::Alert {
            remaining_transitions,
            period,
            timer,
        } = &mut self.state
            && now.wrapping_duration_since(*timer) > *period
        {
            *timer = now;
            let next_remaining = remaining_transitions.get().saturating_sub(1);
            self.pending_level = Some(if next_remaining & 1 == 1 {
                FloatOutBoyBeeperLevel::High
            } else {
                FloatOutBoyBeeperLevel::Low
            });
            match NonZeroU8::new(next_remaining) {
                Some(next) => *remaining_transitions = next,
                None => self.state = BeeperState::Idle,
            }
        }

        self.take_level()
    }

    #[cfg(test)]
    pub(crate) fn tick(&mut self) -> Option<FloatOutBoyBeeperLevel> {
        self.tick_at(
            self.now
                .wrapping_add(TickDuration::saturating_from_millis(10)),
        )
    }
}

#[cfg(test)]
mod tests;
