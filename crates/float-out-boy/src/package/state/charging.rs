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
    match (command.charging, payloads.ride_state().run_state()) {
        (0, _) => disconnect(payloads),
        (_, FloatOutBoyRunState::Running) => return false,
        _ => {
            payloads.ride_state = payloads
                .ride_state()
                .with_charging(FloatOutBoyChargingState::Charging);
            payloads.charging_voltage =
                BatteryVoltage::new(Voltage::from_volts(command.voltage_volts));
            payloads.charging_current =
                BatteryCurrent::new(Current::from_amps(command.current_amps));
        }
    }
    true
}

fn disconnect(payloads: &mut RideData) {
    payloads.ride_state = payloads
        .ride_state()
        .with_charging(FloatOutBoyChargingState::NotCharging);
    payloads.charging_voltage = BatteryVoltage::new(Voltage::ZERO);
    payloads.charging_current = BatteryCurrent::new(Current::ZERO);
}

pub(super) fn timeout(payloads: &mut RideData, now: SystemInstant, last_update: SystemInstant) {
    if payloads.ride_state().charging() == FloatOutBoyChargingState::Charging
        && now.wrapping_duration_since(last_update) > TickDuration::saturating_from_secs(5)
    {
        disconnect(payloads);
    }
}

#[cfg(test)]
mod tests;
