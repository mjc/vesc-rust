//! Float Out Boy-specific host/device protocol.
//!
//! This module deliberately owns only FOB wire IDs, compatibility mappings,
//! payload types, and fixed-buffer encoding. It is not a generic VESC protocol
//! and does not own balance control, LEDs, package lifecycle, or allocation.

mod all_data;
mod footpad;
mod metadata;
pub(crate) use self::metadata::{InfoRequest, encode_info_response};
mod realtime;
mod realtime_encoder;
mod ride_state;
mod selected_realtime;
mod state;

pub use self::all_data::{
    FloatOutBoyAllDataLiveValues, encode_float_out_boy_all_data_fault_response,
};
pub use refloat_protocol::{
    Command as FloatOutBoyAppDataCommand, PACKAGE_ID as FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
};

#[must_use]
pub(crate) fn parse_all_data_mode(payload: &[u8]) -> Option<u8> {
    let &[mode] = payload else { return None };
    Some(mode)
}
pub use self::footpad::{
    FloatOutBoyFootpadAdcMapping, FloatOutBoyFootpadSample, FloatOutBoyFootpadState,
};
pub use self::metadata::write_float_out_boy_realtime_data_ids_response;
#[cfg(test)]
pub use self::metadata::{
    FLOAT_OUT_BOY_INFO_RESPONSE_V2_LEN, FLOAT_OUT_BOY_REALTIME_DATA_IDS_RESPONSE_LEN,
    encode_float_out_boy_info_response_into,
};
pub use vesc_protocol::buffer::{
    saturating_trunc_f32_to_i16, saturating_trunc_f32_to_u8, saturating_trunc_f32_to_u32,
    truncating_u64_to_u32,
};

pub use self::realtime::FloatOutBoyRealtimeMotorTemperatures;
pub(crate) use self::realtime::FloatOutBoyRealtimeSelectedData;
pub use self::realtime::{
    FLOAT_OUT_BOY_REALTIME_DATA_ITEMS, FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS,
    FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS, FloatOutBoyRealtimeDataHeader,
    FloatOutBoyRealtimeDataItem, FloatOutBoyRealtimeLiveValues, FloatOutBoyRealtimeMotorCurrents,
    FloatOutBoyRealtimePrecision, FloatOutBoyRealtimeRuntimeSetpoints,
    FloatOutBoyRealtimeSelectedRequest, FloatOutBoyRealtimeTail, counted_item_ids_len,
    realtime_value, write_counted_item_ids,
};
pub use self::realtime_encoder::encode_float_out_boy_get_realtime_data_response_into;
#[cfg(test)]
pub use self::realtime_encoder::encode_float_out_boy_realtime_data_response_into;
pub(crate) use self::realtime_encoder::encode_float_out_boy_realtime_data_response_ref_into;
pub use self::ride_state::FloatOutBoyRideState;
pub(crate) use self::selected_realtime::encode_float_out_boy_realtime_selected_response_ref_into;
#[cfg(test)]
pub use self::selected_realtime::{
    FLOAT_OUT_BOY_REALTIME_SELECTED_RESPONSE_CAPACITY,
    encode_float_out_boy_realtime_selected_response_into,
};
pub use self::state::{
    FloatOutBoyBeepReason, FloatOutBoyChargingState, FloatOutBoyDarkRideState,
    FloatOutBoyDataRecorderFlags, FloatOutBoyMode, FloatOutBoyRunState,
    FloatOutBoySetpointAdjustment, FloatOutBoyStopCondition, FloatOutBoyWheelSlipState,
    is_pushback,
};
