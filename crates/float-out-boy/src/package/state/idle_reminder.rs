//! READY reminder timing and charging suppression. Activity starts a new
//! waiting period and discards the previous voltage peak.
use vescpkg_rs::{BatteryVoltage, SystemInstant, TickDuration};

const IDLE_REMINDER_DELAY: TickDuration = TickDuration::saturating_from_secs(1_800);
const IDLE_NAG_INTERVAL: TickDuration = TickDuration::saturating_from_secs(60);

#[derive(Debug, Clone, Copy, PartialEq)]
pub(in crate::package) enum IdleReminder {
    Waiting {
        idle_since: SystemInstant,
        last_check: SystemInstant,
    },
    Nagging {
        last_check: SystemInstant,
        peak_voltage: BatteryVoltage,
    },
}

impl Default for IdleReminder {
    fn default() -> Self {
        Self::new(SystemInstant::from_ticks(0))
    }
}

impl IdleReminder {
    pub(in crate::package) const fn new(now: SystemInstant) -> Self {
        Self::Waiting {
            idle_since: now,
            last_check: now,
        }
    }

    pub(in crate::package) fn reset(&mut self, now: SystemInstant) {
        *self = Self::new(now);
    }

    pub(super) fn check(&mut self, now: SystemInstant, voltage: BatteryVoltage) -> bool {
        let (last_check, peak_voltage) = match self {
            Self::Waiting {
                idle_since,
                last_check,
            } => {
                if now.wrapping_duration_since(*idle_since) <= IDLE_REMINDER_DELAY {
                    *last_check = now;
                    return false;
                }
                (*last_check, BatteryVoltage::default())
            }
            Self::Nagging {
                last_check,
                peak_voltage,
            } => (*last_check, *peak_voltage),
        };
        if now.wrapping_duration_since(last_check) <= IDLE_NAG_INTERVAL {
            return false;
        }
        let suppressed = voltage > peak_voltage;
        *self = Self::Nagging {
            last_check: now,
            peak_voltage: if suppressed { voltage } else { peak_voltage },
        };
        !suppressed
    }
}

#[test]
fn idle_reminder_handles_sparse_checks_and_wraps_without_losing_the_voltage_peak() {
    let start = SystemInstant::from_ticks(u32::MAX - 500);
    let at = |offset| SystemInstant::from_ticks(start.as_ticks().wrapping_add(offset));
    let volts = |v| BatteryVoltage::new(vescpkg_rs::Voltage::from_volts(v));
    let mut reminder = IdleReminder::new(start);

    // A sparse first check after wrap establishes the baseline. Only a new
    // peak suppresses the reminder, even when the previous reading was lower.
    assert!(!reminder.check(at(18_600_001), volts(50.0)));
    assert!(!reminder.check(at(19_200_001), volts(49.0)));
    assert!(reminder.check(at(19_200_002), volts(49.0)));
    assert!(reminder.check(at(19_800_003), volts(50.0)));
    assert!(!reminder.check(at(20_400_004), volts(51.0)));

    let activity = at(20_400_004);
    reminder.reset(activity);
    assert!(!reminder.check(at(38_400_004), volts(0.0)));
    assert!(!reminder.check(at(39_000_005), volts(48.0)));
    assert!(reminder.check(at(39_600_006), volts(48.0)));
}
