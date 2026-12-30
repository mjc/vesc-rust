use crate::config::BmsConfig;
use crate::protocol::FloatOutBoyBeepReason;
use vescpkg_rs::TickDuration;
use vescpkg_rs::{
    BmsFaults, BmsMonitor, BmsPolicy, BmsSample, BmsTemperaturePolicy, SystemInstant, VescSeconds,
};

#[expect(
    non_snake_case,
    reason = "keep the existing package policy name while returning its fallibly constructed typed value"
)]
pub(crate) fn REFLOAT_BMS_POLICY() -> BmsPolicy {
    BmsPolicy::try_new(
        VescSeconds::from_seconds(42.0),
        VescSeconds::from_seconds(5.0),
        VescSeconds::from_seconds(5.0),
        BmsTemperaturePolicy::NonPositiveMaxDisables,
    )
    .unwrap_or(BmsPolicy::DEFAULT)
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct BmsRuntimeState {
    monitor: BmsMonitor,
    config: BmsConfig,
    alert_ticks: SystemInstant,
    needs_start_epoch_reset: bool,
}

impl Default for BmsRuntimeState {
    fn default() -> Self {
        Self {
            monitor: BmsMonitor::new(REFLOAT_BMS_POLICY()),
            config: BmsConfig::Disabled,
            alert_ticks: SystemInstant::default(),
            needs_start_epoch_reset: false,
        }
    }
}

impl BmsRuntimeState {
    pub(super) fn default_in_place() -> impl vescpkg_rs::pin_init::AlreadyZeroedInit<Self> {
        vescpkg_rs::init_zeroed_in_place!(BmsRuntimeState {
            zeroed {
                alert_ticks: vescpkg_rs::pin_init::zeroed(),
                needs_start_epoch_reset: vescpkg_rs::pin_init::zeroed(),
            },
            monitor: BmsMonitor::new(REFLOAT_BMS_POLICY()),
            config: BmsConfig::Disabled,
        })
    }

    pub(super) fn record_sample(&mut self, sample: BmsSample) {
        if self.enabled() {
            self.monitor.record_sample(sample);
        }
    }

    pub(super) fn initialize_start_epoch(&mut self, now: SystemInstant) {
        self.monitor.initialize_start_epoch(now);
        self.needs_start_epoch_reset = false;
    }

    pub(super) fn configure(&mut self, config: BmsConfig) {
        let was_enabled = self.enabled();
        let is_enabled = matches!(config, BmsConfig::Enabled(_));
        if was_enabled && !is_enabled {
            self.monitor = BmsMonitor::new(REFLOAT_BMS_POLICY());
            self.needs_start_epoch_reset = false;
        } else if !was_enabled && is_enabled {
            self.needs_start_epoch_reset = true;
        }
        self.config = config;
    }

    pub(super) fn refresh(&mut self, now: SystemInstant) {
        if let BmsConfig::Enabled(thresholds) = self.config {
            if self.needs_start_epoch_reset {
                // Keep any sample that arrived between enable and the first refresh.
                self.monitor.initialize_start_epoch(now);
                self.needs_start_epoch_reset = false;
            }
            self.monitor.refresh(thresholds, now);
        }
    }

    pub(super) const fn enabled(&self) -> bool {
        matches!(self.config, BmsConfig::Enabled(_))
    }

    pub(super) const fn faults(&self) -> BmsFaults {
        self.monitor.faults()
    }

    #[cfg(test)]
    pub(super) fn sample(&self) -> BmsSample {
        self.monitor.sample()
    }

    pub(super) fn take_ready_alert_reason(
        &mut self,
        system_time_ticks: SystemInstant,
        disengage_ticks: SystemInstant,
    ) -> Option<FloatOutBoyBeepReason> {
        let connection = self.faults().contains(BmsFaults::CONNECTION);
        let balance = self.faults().contains(BmsFaults::CELL_BALANCE)
            && system_time_ticks.wrapping_duration_since(disengage_ticks)
                > TickDuration::saturating_from_secs(5);
        ((connection || balance)
            && system_time_ticks.wrapping_duration_since(self.alert_ticks)
                > TickDuration::saturating_from_secs(15))
        .then(|| {
            self.alert_ticks = system_time_ticks;
            if connection {
                FloatOutBoyBeepReason::BmsConnection
            } else {
                FloatOutBoyBeepReason::CellBalance
            }
        })
    }
}

#[cfg(test)]
mod tests {
    use super::BmsRuntimeState;
    use crate::config::BmsConfig;
    use vescpkg_rs::{
        BmsFaults, BmsSample, BmsTemperature, BmsThresholds, SystemInstant, VescSeconds, Voltage,
    };

    fn thresholds() -> BmsThresholds {
        BmsThresholds::try_new(
            Voltage::from_volts(2.7),
            Voltage::from_volts(4.3),
            Voltage::from_volts(0.2),
            BmsTemperature::from_degrees_celsius(0),
            BmsTemperature::from_degrees_celsius(45),
            BmsTemperature::from_degrees_celsius(60),
        )
        .expect("test BMS thresholds are valid")
    }

    fn sample() -> BmsSample {
        BmsSample::new(
            Voltage::from_volts(3.9),
            Voltage::from_volts(4.0),
            BmsTemperature::from_degrees_celsius(10),
            BmsTemperature::from_degrees_celsius(30),
            BmsTemperature::from_degrees_celsius(40),
            VescSeconds::from_seconds(1.0),
        )
    }

    #[test]
    fn disabled_monitor_clears_faults_and_enabled_config_restarts_monitoring() {
        let mut runtime = BmsRuntimeState::default();
        let now = SystemInstant::from_ticks(0);
        runtime.initialize_start_epoch(now);
        runtime.configure(BmsConfig::Enabled(thresholds()));
        runtime.record_sample(BmsSample::new(
            Voltage::from_volts(2.0),
            Voltage::from_volts(4.5),
            BmsTemperature::from_degrees_celsius(-5),
            BmsTemperature::from_degrees_celsius(50),
            BmsTemperature::from_degrees_celsius(70),
            VescSeconds::from_seconds(1.0),
        ));
        runtime.refresh(now);
        assert_ne!(runtime.faults(), BmsFaults::empty());

        runtime.configure(BmsConfig::Disabled);
        runtime.refresh(now);
        assert_eq!(runtime.faults(), BmsFaults::empty());

        let restarted_at = SystemInstant::from_ticks(1);
        runtime.configure(BmsConfig::Enabled(thresholds()));
        runtime.refresh(restarted_at);
        runtime.record_sample(sample());
        runtime.refresh(restarted_at);
        assert_eq!(runtime.sample(), sample());
        assert_eq!(runtime.faults(), BmsFaults::empty());
    }

    #[test]
    fn enabling_bms_after_boot_resets_connection_grace_window() {
        let mut runtime = BmsRuntimeState::default();
        runtime.initialize_start_epoch(SystemInstant::from_ticks(0));

        let enabled_at = SystemInstant::from_ticks(100_000);
        runtime.configure(BmsConfig::Enabled(thresholds()));
        runtime.refresh(enabled_at);
        assert_eq!(runtime.faults(), BmsFaults::empty());

        runtime.refresh(SystemInstant::from_ticks(150_000));
        assert_eq!(runtime.faults(), BmsFaults::empty());

        runtime.refresh(SystemInstant::from_ticks(150_001));
        assert_eq!(runtime.faults(), BmsFaults::CONNECTION);
    }
}
