//! Host-only property checks for Float Out Boy's byte-oriented APIs.

use crate::config::{
    FLOAT_OUT_BOY_CONFIG_LEN, FLOAT_OUT_BOY_CONFIG_SIGNATURE_BYTES, FloatOutBoyConfigImage,
};
use crate::protocol::{
    FLOAT_OUT_BOY_INFO_RESPONSE_V2_LEN, FLOAT_OUT_BOY_REALTIME_DATA_IDS_RESPONSE_LEN,
    FLOAT_OUT_BOY_REALTIME_SELECTED_RESPONSE_CAPACITY, FloatOutBoyRealtimeSelectedRequest,
    encode_float_out_boy_info_response_into, write_float_out_boy_realtime_data_ids_response,
};
use proptest::prelude::*;

fn proptest_config() -> ProptestConfig {
    ProptestConfig {
        cases: 128,
        failure_persistence: None,
        ..ProptestConfig::default()
    }
}

#[test]
fn default_config_image_has_the_cutoff_signature_and_round_trips() {
    let image = FloatOutBoyConfigImage::defaults();
    assert_eq!(image.as_bytes().len(), FLOAT_OUT_BOY_CONFIG_LEN);
    assert_eq!(FLOAT_OUT_BOY_CONFIG_LEN, 282);
    assert_eq!(
        &image.as_bytes()[..4],
        &FLOAT_OUT_BOY_CONFIG_SIGNATURE_BYTES
    );

    let decoded = FloatOutBoyConfigImage::from_serialized(image.as_bytes())
        .expect("the valid default image must decode");
    assert_eq!(decoded.as_bytes(), image.as_bytes());
}

proptest! {
    #![proptest_config(proptest_config())]

    #[test]
    fn arbitrary_led_bytes_decode_without_panicking(led_bytes in prop::collection::vec(any::<u8>(), 67..=67)) {
        let mut image = FloatOutBoyConfigImage::defaults();
        let mut raw = *image.as_bytes();
        raw[180..247].copy_from_slice(&led_bytes);
        image.copy_from_bytes(&raw);

        // Invalid enum values and booleans are reported as a failed decode.
        let _ = image.led_configs();
    }
}

proptest! {
    #![proptest_config(proptest_config())]

    #[test]
    fn selected_realtime_request_parser_handles_arbitrary_payloads(payload in prop::collection::vec(any::<u8>(), 0..=64)) {
        let parsed = FloatOutBoyRealtimeSelectedRequest::parse(&payload);
        prop_assert_eq!(parsed.is_some(), payload.len() >= 5);
    }
}

proptest! {
    #![proptest_config(proptest_config())]

    #[test]
    fn config_deserialization_rejects_wrong_signatures_or_lengths(bytes in prop::collection::vec(any::<u8>(), 0..=400)) {
        let result = FloatOutBoyConfigImage::from_serialized(&bytes);
        if bytes.len() != FLOAT_OUT_BOY_CONFIG_LEN
            || bytes.get(..4) != Some(FLOAT_OUT_BOY_CONFIG_SIGNATURE_BYTES.as_slice())
        {
            prop_assert!(result.is_none());
        }
    }
}

proptest! {
    #![proptest_config(proptest_config())]

    #[test]
    fn info_codec_and_realtime_id_response_obey_wire_lengths(
        request in prop::collection::vec(any::<u8>(), 0..=32),
        mode in any::<u8>(),
        internal_leds in any::<bool>(),
        recorder in any::<bool>(),
        gnss in any::<bool>(),
    ) {
        let mut info_buf = [0_u8; FLOAT_OUT_BOY_INFO_RESPONSE_V2_LEN];
        let response_len = encode_float_out_boy_info_response_into(
            &request,
            mode,
            internal_leds,
            recorder,
            gnss,
            &mut info_buf,
        )
        .expect("info response fits");
        let expected_info_len = if request.first().copied().unwrap_or(1) == 1 {
            5
        } else {
            FLOAT_OUT_BOY_INFO_RESPONSE_V2_LEN
        };
        prop_assert_eq!(response_len, expected_info_len);
        prop_assert!(response_len <= FLOAT_OUT_BOY_REALTIME_SELECTED_RESPONSE_CAPACITY);

        let mut ids_buf = [0_u8; FLOAT_OUT_BOY_REALTIME_DATA_IDS_RESPONSE_LEN];
        let ids_len = write_float_out_boy_realtime_data_ids_response(&mut ids_buf)
            .expect("realtime IDs fit");
        prop_assert_eq!(ids_len, FLOAT_OUT_BOY_REALTIME_DATA_IDS_RESPONSE_LEN);
    }
}
