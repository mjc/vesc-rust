use crate::package::RideData;
use crate::protocol::{FloatOutBoyChargingState, FloatOutBoyRunState};
use vescpkg_rs::SystemInstant;
use vescpkg_rs::TickDuration;
use vescpkg_rs::VescMessage;
use vescpkg_rs::{BatteryCurrent, BatteryVoltage, Current, Voltage};

// C map: `charging_state_request` expects magic 151 plus signed float16
// voltage/current with scale 10 at `third_party/float-out-boy/src/charging.c:37-63`.
#[derive(Debug, Clone, Copy, VescMessage)]
#[vesc_message(id = refloat_protocol::CHARGING_STATE_MAGIC, allow_trailing)]
pub(in crate::package) struct ChargingStateCommand {
    charging: u8,
    #[vesc_message(scale = 10.0, wire = i16)]
    voltage_volts: f32,
    #[vesc_message(scale = 10.0, wire = i16)]
    current_amps: f32,
}

pub(super) fn handle_command(payloads: &mut RideData, command: ChargingStateCommand) -> bool {
    // Float Out Boy v1.2.1 routes COMMAND_CHARGING_STATE at `third_party/float-out-boy/src/main.c:2267-2269`;
    // the command ID is defined in `third_party/float-out-boy/src/charging.h:25`.
    if command.charging != 0 && payloads.ride_state().run_state() == FloatOutBoyRunState::Running {
        return false;
    }

    apply_reading(
        payloads,
        (command.charging != 0).then(|| {
            (
                BatteryVoltage::new(Voltage::from_volts(command.voltage_volts)),
                BatteryCurrent::new(Current::from_amps(command.current_amps)),
            )
        }),
    );
    true
}

fn apply_reading(payloads: &mut RideData, reading: Option<(BatteryVoltage, BatteryCurrent)>) {
    let ride_state = payloads.ride_state().with_charging(match reading {
        Some(_) => FloatOutBoyChargingState::Charging,
        None => FloatOutBoyChargingState::NotCharging,
    });
    payloads.ride_state = ride_state;
    let (voltage, current) = reading.unwrap_or((
        BatteryVoltage::new(Voltage::ZERO),
        BatteryCurrent::new(Current::ZERO),
    ));
    payloads.charging_current = current;
    payloads.charging_voltage = voltage;
}

pub(super) fn timeout(payloads: &mut RideData, now: SystemInstant, last_update: SystemInstant) {
    let ride_state = payloads.ride_state();
    match ride_state.charging() {
        FloatOutBoyChargingState::NotCharging => return,
        FloatOutBoyChargingState::Charging => {}
    }
    if now.wrapping_duration_since(last_update) <= TickDuration::saturating_from_secs(5) {
        return;
    }

    payloads.set_ride_state(ride_state);
    apply_reading(payloads, None);
}

#[cfg(test)]
mod tests;
