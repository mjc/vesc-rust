#[cfg(any(test, feature = "alloc"))]
use crate::leds;
use crate::rt_plot;
use crate::session::{Diagnostics, PendingConfigWrite, Reading};
use crate::{KeelShared, Worker, config_store, control::ControlState, feedback};
use vescpkg_rs::{Firmware, FirmwareEffects, Ratio, Voltage, WriteOutcome};

#[cfg(any(test, feature = "alloc"))]
pub(crate) fn status_led_snapshot(
    control: ControlState,
    reading: Option<Reading>,
    warning_active: bool,
    fault: bool,
    battery_fraction: Ratio,
) -> leds::StatusLedSnapshot {
    let footpads = reading.map_or(leds::FootpadState::None, |reading| {
        leds::FootpadState::from_adc(reading.adc)
    });
    if fault {
        return leds::StatusLedSnapshot::Fault;
    }
    match control {
        ControlState::Disarmed { .. } => leds::StatusLedSnapshot::Disarmed {
            footpads,
            battery: battery_fraction,
        },
        ControlState::Driving { .. } if warning_active => leds::StatusLedSnapshot::DrivingWarning,
        ControlState::Driving { mode, .. } => {
            leds::StatusLedSnapshot::DrivingNormal { mode, footpads }
        }
        ControlState::Braking { .. } | ControlState::ArmedIdle { .. } => {
            leds::StatusLedSnapshot::ArmedIdle {
                footpads,
                battery: battery_fraction,
            }
        }
    }
}

enum ServiceWork {
    Idle(Option<PendingConfigWrite>),
    Driving(Option<DrivingReading>),
}

struct DrivingReading {
    reading: crate::Reading,
    min_voltage: Voltage,
    max_voltage: Voltage,
}

impl Worker {
    // Run after motor publication. Each pass consumes at most one BMS update,
    // one idle save or driving warning, and one frame per indicator.
    pub(super) fn run_services(
        &mut self,
        shared: &KeelShared,
        fw: Firmware,
        io: &mut FirmwareEffects,
    ) {
        self.plot.set_enabled(shared.plot_enabled.is_set());
        let consumed_bms = if let Some((seq, sample)) = shared.unapplied_bms_sample() {
            shared.bms_latest.mark_applied(seq);
            self.bms.record_sample(sample, fw.clock().now());
            true
        } else {
            false
        };
        let warning_active = self.service_output(shared, fw, io, consumed_bms);
        self.update_indicators(shared, fw, io, warning_active);
    }

    fn service_output(
        &mut self,
        shared: &KeelShared,
        fw: Firmware,
        io: &mut FirmwareEffects,
        clear_bms_pending: bool,
    ) -> bool {
        let Some(perm) = self.session_perm.as_mut() else {
            return false;
        };
        let Some(work) = shared.session.with_mut(perm, |state| {
            if clear_bms_pending {
                state.bms_sample = None;
            }
            match state.control {
                ControlState::Driving { .. } => {
                    ServiceWork::Driving(state.reading().map(|reading| DrivingReading {
                        reading,
                        min_voltage: state.settings.min_voltage(),
                        max_voltage: state.settings.max_voltage(),
                    }))
                }
                ControlState::Braking { .. } => ServiceWork::Driving(None),
                ControlState::Disarmed { .. } | ControlState::ArmedIdle { .. } => {
                    ServiceWork::Idle(state.begin_config_save())
                }
            }
        }) else {
            return false;
        };

        match work {
            ServiceWork::Idle(pending) => {
                self.live_output = None;
                self.shutdown_guard = None;
                self.haptic.silence(fw.audio());
                if let Some(write) = pending {
                    self.save_config(shared, fw, io, write);
                }
                false
            }
            ServiceWork::Driving(snapshot) => {
                self.live_output = Some(fw.motor());
                if self.shutdown_guard.is_none() {
                    self.shutdown_guard = fw.inputs().inhibit_shutdown().ok();
                }
                let Some(snapshot) = snapshot else {
                    self.haptic.silence(fw.audio());
                    return false;
                };
                let stamp = fw.clock().now();
                let bms = self.bms.refresh(stamp);
                let reading = snapshot.reading;
                let current = reading.phase_current();
                let warning_conditions = feedback::WarningConditions {
                    pads: reading.frame.pads,
                    margin: reading.margin,
                    duty: reading.duty_ratio().abs(),
                    motor_temp: reading.motor_temp(),
                    fet_temp: reading.fet_temp(),
                    battery_voltage: reading.bus_voltage(),
                    min_voltage: snapshot.min_voltage,
                    max_voltage: snapshot.max_voltage,
                    current,
                    current_limit: reading.drive_current_limit,
                    bms: bms.warning_flags(),
                };
                let warning = feedback::HapticFeedback::select_warning_full(
                    &mut self.haptic,
                    warning_conditions,
                    stamp,
                );
                self.haptic
                    .update(warning, reading.wheel_speed(), stamp, fw.audio());
                warning.is_some()
            }
        }
    }

    fn update_indicators(
        &mut self,
        shared: &KeelShared,
        fw: Firmware,
        _io: &mut FirmwareEffects,
        warning_active: bool,
    ) {
        let stamp = fw.clock().now();
        let status = self.bms.refresh(stamp);
        let Some(perm) = self.session_perm.as_mut() else {
            return;
        };
        let Some(snapshot) = shared.session.with_mut(perm, |session| IndicatorSnapshot {
            control: session.control,
            reading: session.reading(),
            diagnostics: session.diagnostics,
            min_voltage: session.settings.min_voltage(),
            max_voltage: session.settings.max_voltage(),
        }) else {
            return;
        };
        let IndicatorSnapshot {
            control,
            reading,
            diagnostics,
            min_voltage,
            max_voltage,
        } = snapshot;
        let volts = reading.map_or(Voltage::ZERO, |reading| reading.volts);
        let voltage_fraction = if max_voltage > min_voltage {
            Ratio::clamped(
                (volts.as_volts() - min_voltage.as_volts())
                    / (max_voltage.as_volts() - min_voltage.as_volts()),
            )
        } else {
            Ratio::ZERO
        };
        let soc = fw.telemetry().battery_level().as_fraction();
        let target_battery = if soc.is_finite() {
            Ratio::clamped(soc)
        } else {
            voltage_fraction
        };
        self.battery_fraction = self.battery_fraction.lerp(target_battery, 0.1);
        let plot_sample = rt_plot::PlotSample {
            pitch: reading.map_or(crate::Angle::ZERO, |reading| reading.frame.sample.pitch),
            equilibrium: diagnostics.equilibrium,
            attitude: diagnostics.attitude,
            margin: diagnostics.margin,
            pushback: diagnostics.pushback,
        };
        let _ = self.plot.emit(fw.plot(), stamp, plot_sample);
        #[cfg(not(feature = "alloc"))]
        let _ = (control, warning_active, status);
        #[cfg(feature = "alloc")]
        let _ = self.leds.paint(
            status_led_snapshot(
                control,
                reading,
                warning_active,
                status.led_fault(),
                self.battery_fraction,
            ),
            stamp,
        );
    }
}

struct IndicatorSnapshot {
    control: ControlState,
    reading: Option<Reading>,
    diagnostics: Diagnostics,
    min_voltage: Voltage,
    max_voltage: Voltage,
}

impl Worker {
    fn save_config(
        &mut self,
        shared: &KeelShared,
        fw: Firmware,
        io: &mut FirmwareEffects,
        write: PendingConfigWrite,
    ) {
        let stored = config_store::persist(fw, io, write.settings());
        let outcome = if stored {
            WriteOutcome::Stored
        } else {
            WriteOutcome::Failed
        };
        if let (Some(perm), Some(mirrors)) = (self.session_perm.as_mut(), self.mirrors.as_mut()) {
            let _ = shared.session.with_mut(perm, |state| {
                state.finish_config_save(write, outcome);
                shared.sync_telemetry(state, mirrors);
            });
        }
    }
}
