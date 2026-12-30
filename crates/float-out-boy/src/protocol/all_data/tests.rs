use super::{FirmwareFaultWireCode, RideData, encode_float_out_boy_all_data_fault_response};
use crate::FloatOutBoyRunState;
use crate::protocol::FloatOutBoyRideState;

#[test]
fn fault_response_encodes_exact_wire_bytes() {
    let response =
        encode_float_out_boy_all_data_fault_response(FirmwareFaultWireCode::from_wire_code(5));

    assert_eq!(response, [101, 10, 69, 5]);
}

#[test]
fn telemetry_snapshot_updates_typed_ride_state_directly() {
    let ride_state = FloatOutBoyRideState::default().with_run_state(FloatOutBoyRunState::Ready);
    let payloads = RideData::default().with_ride_state(ride_state);

    assert_eq!(payloads.ride_state(), ride_state);
}
