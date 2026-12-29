//! Float Out Boy-specific host/device protocol.
//!
//! This module deliberately owns only FOB wire IDs, compatibility mappings,
//! payload types, and fixed-buffer encoding. It is not a generic VESC protocol
//! and does not own balance control, LEDs, package lifecycle, or allocation.

mod all_data;
mod app_data;
mod footpad;
mod metadata;
mod realtime;
mod realtime_encoder;
mod ride_state;
mod selected_realtime;
mod state;

pub use self::all_data::{
    FloatOutBoyAllDataLiveValues, FloatOutBoyAllDataPayloads,
    encode_float_out_boy_all_data_fault_response,
};
#[cfg(test)]
pub use self::app_data::FloatOutBoyAllDataMode;
pub use self::app_data::{
    FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID, FloatOutBoyAllDataRequest, FloatOutBoyAppDataCommand,
};
pub use self::footpad::{
    FloatOutBoyFootpadAdcMapping, FloatOutBoyFootpadSample, FloatOutBoyFootpadState,
};
#[cfg(test)]
pub use self::metadata::{
    FLOAT_OUT_BOY_INFO_RESPONSE_V2_LEN, FLOAT_OUT_BOY_REALTIME_DATA_IDS_RESPONSE_LEN,
};
pub use self::metadata::{
    encode_float_out_boy_info_response, encode_float_out_boy_realtime_data_ids_response,
};
pub use vescpkg_rs::protocol_buffer::{
    FixedBuffer as FloatOutBoyPacket, saturating_trunc_f32_to_i16, saturating_trunc_f32_to_u8,
    saturating_trunc_f32_to_u32, truncating_u64_to_u32,
};

/// Convert a firmware radian angle to the degrees used by FOB app data.
#[must_use]
pub fn degrees(angle: vescpkg_rs::Angle) -> f32 {
    angle.as_degrees()
}

pub use self::realtime::FloatOutBoyRealtimeMotorTemperatures;
pub use self::realtime::{
    FLOAT_OUT_BOY_REALTIME_DATA_ITEMS, FLOAT_OUT_BOY_REALTIME_RECORDED_ITEMS,
    FLOAT_OUT_BOY_REALTIME_RUNTIME_ITEMS, FloatOutBoyRealtimeAtrAccelerationDiff,
    FloatOutBoyRealtimeAtrSpeedBoost, FloatOutBoyRealtimeAtrTransitionBoost,
    FloatOutBoyRealtimeControlLatency, FloatOutBoyRealtimeDataHeader, FloatOutBoyRealtimeDataItem,
    FloatOutBoyRealtimeLiveValues, FloatOutBoyRealtimeMotorCurrents, FloatOutBoyRealtimePrecision,
    FloatOutBoyRealtimeRuntimeSetpoints, FloatOutBoyRealtimeSelectedRequest,
    FloatOutBoyRealtimeTail, counted_item_ids_len, realtime_value, write_counted_item_ids,
};
#[cfg(test)]
pub use self::realtime_encoder::FloatOutBoyRealtimeDataResponse;
pub use self::realtime_encoder::{
    encode_float_out_boy_get_realtime_data_response_with_remote,
    encode_float_out_boy_realtime_data_response_with_runtime,
};
pub use self::ride_state::FloatOutBoyRideState;
#[cfg(test)]
pub use self::selected_realtime::FLOAT_OUT_BOY_REALTIME_SELECTED_RESPONSE_CAPACITY;
pub use self::selected_realtime::encode_float_out_boy_realtime_selected_response;
pub use self::state::{
    FloatOutBoyBeepReason, FloatOutBoyChargingState, FloatOutBoyDarkRideState,
    FloatOutBoyDataRecorderFlags, FloatOutBoyMode, FloatOutBoyRunState,
    FloatOutBoySetpointAdjustment, FloatOutBoyStopCondition, FloatOutBoyWheelSlipState,
    is_pushback,
};
