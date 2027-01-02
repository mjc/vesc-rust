use super::FloatOutBoyCustomConfig;
use crate::FloatOutBoyPackage;
use crate::config::FLOAT_OUT_BOY_CONFIG_LEN;
use crate::package::FloatOutBoyPackageState;
use crate::package::RideData;
use crate::package::test_support::{
    FloatOutBoyConfigTestBytes, current_custom_config, default_float_out_boy_config_bytes,
    editable_config_from_state, sample_all_data_payloads, sample_all_data_payloads_with_ride_state,
    set_custom_config,
};
use crate::protocol::{FloatOutBoyMode, FloatOutBoyRunState};
use vescpkg_rs::test_support::FirmwareTest;
use vescpkg_rs::{CustomConfigHandler, SystemInstant};

fn nondefault_float_out_boy_config() -> [u8; FLOAT_OUT_BOY_CONFIG_LEN] {
    let mut config = default_float_out_boy_config_bytes();
    config.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyStartupConfig::PITCH_TOLERANCE_FIELD,
            vescpkg_rs::Angle::from_degrees(7.0)
        ));
        assert!(config.set(
            crate::config::FloatOutBoyMetadataConfig::IS_DEFAULT_FIELD,
            false
        ));
    });
    config
}

#[test]
fn custom_config_xml_callback_returns_float_out_boy_settings_blob() {
    use std::io::Read;

    let expected = include_bytes!(concat!(env!("OUT_DIR"), "/settings.xml"));
    let bytes = <FloatOutBoyCustomConfig as CustomConfigHandler<
        crate::package::FloatOutBoyShared,
    >>::config_xml();
    let (size, compressed) = bytes.as_bytes().split_at(4);
    assert_eq!(
        u32::from_be_bytes(size.try_into().unwrap()) as usize,
        expected.len()
    );
    assert_eq!(compressed.first(), Some(&0x78));
    let mut decoded = Vec::new();
    flate2::read::ZlibDecoder::new(compressed)
        .read_to_end(&mut decoded)
        .unwrap();
    assert!(
        decoded.as_slice() == expected,
        "served settings differ from minified settings.xml"
    );

    let raw = include_str!("../../../conf/settings.xml");
    let xml = core::str::from_utf8(&decoded).expect("UTF-8 settings XML");
    assert!(xml.starts_with("<?xml"));
    assert!(xml.len() < raw.len() / 2);
    assert!(!xml.contains("<cDefine>"));
    assert!(!xml.contains("<!DOCTYPE HTML"));
    assert_eq!(
        xml.matches("<longName>").count(),
        raw.matches("<longName>").count()
    );
    assert_eq!(xml.matches("<ser>").count(), raw.matches("<ser>").count());
    assert_eq!(
        xml.matches("<enumNames>").count(),
        raw.matches("<enumNames>").count()
    );
    assert!(
        xml.contains("<description>&lt;b&gt;&lt;u&gt;Angle P (Proportional)&lt;/u&gt;&lt;/b&gt;")
    );
}

#[test]
fn custom_config_default_callback_returns_upstream_serialized_defaults() {
    let config = <FloatOutBoyCustomConfig as CustomConfigHandler<
        crate::package::FloatOutBoyShared,
    >>::default_config();

    // The pinned cutoff default `get_cfg` allocates a temporary config,
    // applies generated defaults, and serializes it at `third_party/float-out-boy/src/main.c:2339-2350`.
    // The generated format comes from `third_party/float-out-boy/src/Makefile:28-31`;
    // generated `conf/confparser.h:11-12` fixes signature/length, and
    // generated `conf/confparser.c:8-178,363-531` writes these bytes.
    assert_eq!(config, default_float_out_boy_config_bytes().as_slice());
    assert_eq!(&config[..4], &[0x19, 0x1a, 0x6c, 0x1b]);
}

#[test]
fn stateful_custom_config_current_callback_reads_runtime_slot_state() {
    let firmware = FirmwareTest::new();
    let package = firmware
        .start_package::<FloatOutBoyPackage>()
        .expect("Float Out Boy package must start in host tests");
    let mut incoming = default_float_out_boy_config_bytes();
    incoming.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyMetadataConfig::IS_DEFAULT_FIELD,
            false
        ));
    });
    assert_eq!(package.set_custom_config(&incoming), Ok(()));

    let current = package.get_custom_config(false);

    // C map: current `get_cfg` reads shared package state at
    // `third_party/float-out-boy/src/main.c:2347-2350`; the generic Rust callback
    // now supplies that state instead of Float Out Boy recovering firmware `ARG`.
    assert_eq!(current, incoming.to_vec());
}

#[test]
fn running_custom_config_set_applies_without_eeprom_writes() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let incoming = nondefault_float_out_boy_config();

    assert!(set_custom_config(&firmware, &mut state, &incoming));

    assert_eq!(
        current_custom_config(&firmware, &mut state),
        incoming.to_vec()
    );
    assert_eq!(firmware.eeprom_write_count(), 0);
    assert_eq!(firmware.float_setting_write_count(), 0);
}

#[test]
fn safely_stopped_custom_config_set_persists_immediately() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    state.initialize_time_epochs(SystemInstant::from_ticks(0));
    state.make_parked_for_test(SystemInstant::from_ticks(0));
    let incoming = nondefault_float_out_boy_config();

    assert!(set_custom_config(&firmware, &mut state, &incoming));

    let persisted = firmware
        .with_effects(|effects| effects.eeprom().read_image::<320>())
        .expect("a safely stopped custom-config set must persist immediately");
    assert_eq!(&persisted[..incoming.len()], &incoming);
    assert_eq!(firmware.eeprom_write_count(), 81);
}

#[test]
fn custom_config_current_callback_reads_state_serialized_config() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());

    // Upstream current `get_cfg` serializes `d->float_conf` from shared
    // package state at `third_party/float-out-boy/src/main.c:2347-2350`; `data_init` populates it
    // from EEPROM or generated defaults at `third_party/float-out-boy/src/main.c:1160-1185`.
    assert_eq!(
        current_custom_config(&firmware, &mut state),
        default_float_out_boy_config_bytes().to_vec()
    );
}

#[test]
fn custom_config_set_callback_stores_serialized_config_in_state() {
    let firmware = FirmwareTest::new();
    firmware.set_clock_ticks(1_500);
    let mut state = FloatOutBoyPackageState::new(RideData::default());
    state.idle_reminder.reset(SystemInstant::from_ticks(7));
    let mut incoming = default_float_out_boy_config_bytes();
    incoming[232] = crate::leds::FloatOutBoyLedMode::Internal.id();
    incoming.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyMetadataConfig::IS_DEFAULT_FIELD,
            false
        ));
    });

    assert!(set_custom_config(&firmware, &mut state, &incoming));
    let current = current_custom_config(&firmware, &mut state);

    // Upstream `set_cfg` deserializes into `d->float_conf` at
    // `third_party/float-out-boy/src/main.c:2368`; generated `conf/confparser.c:187-190` rejects a
    // bad signature before reading the field bytes.
    assert_eq!(current, incoming.to_vec());
    assert_eq!(
        state.idle_reminder,
        crate::package::state::IdleReminder::new(SystemInstant::from_ticks(1_500))
    );
    assert_eq!(state.internal_led_confirmation_start_for_test(), Some(0.15));
}

#[test]
fn custom_config_set_callback_rejects_bad_signature_like_float_out_boy() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let mut incoming = default_float_out_boy_config_bytes();
    incoming[0] ^= 0xff;

    assert!(!set_custom_config(&firmware, &mut state, &incoming));
    let current = current_custom_config(&firmware, &mut state);

    // C map: `third_party/float-out-boy/src/conf/confparser.c:187-190` rejects bad signatures before
    // any field storage.
    assert_eq!(current, default_float_out_boy_config_bytes().to_vec());
}

#[test]
fn custom_config_set_callback_rejects_zero_filter_time_constant_before_persistence() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let mut incoming = default_float_out_boy_config_bytes();
    incoming.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyBalanceConfig::ATR_FILTER_TIME_CONSTANT_FIELD,
            vescpkg_rs::VescSeconds::ZERO
        ));
    });

    assert!(!set_custom_config(&firmware, &mut state, &incoming));
    assert_ne!(FloatOutBoyPackageState::configured_loop_time_us(), u32::MAX);
    assert_eq!(
        current_custom_config(&firmware, &mut state),
        default_float_out_boy_config_bytes().to_vec()
    );
}

#[test]
fn custom_config_set_callback_rejects_full_input_deadband() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let mut incoming = default_float_out_boy_config_bytes();
    incoming.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyConfigImage::INPUT_TILT_DEADBAND_FIELD,
            vescpkg_rs::Ratio::from_ratio_const(1.0)
        ));
    });

    assert!(!set_custom_config(&firmware, &mut state, &incoming));
    let mut invalid_raw_deadband = default_float_out_boy_config_bytes();
    invalid_raw_deadband[103..105].copy_from_slice(&0xffff_u16.to_be_bytes());
    assert!(!set_custom_config(
        &firmware,
        &mut state,
        &invalid_raw_deadband
    ));
    assert_eq!(
        current_custom_config(&firmware, &mut state),
        default_float_out_boy_config_bytes().to_vec()
    );
}

#[test]
fn custom_config_set_callback_rejects_zero_runtime_divisors() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());

    for (offset, width) in [(153, 2), (155, 1), (250, 2), (254, 2), (258, 2)] {
        let mut incoming = default_float_out_boy_config_bytes();
        incoming[offset..offset + width].fill(0);
        assert!(
            !set_custom_config(&firmware, &mut state, &incoming),
            "offset {offset}"
        );
    }
}

#[test]
fn malformed_config_leaves_active_and_persisted_settings_untouched() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Normal,
    ));
    state.initialize_time_epochs(SystemInstant::from_ticks(0));
    state.make_parked_for_test(SystemInstant::from_ticks(0));
    let active = nondefault_float_out_boy_config();
    assert!(set_custom_config(&firmware, &mut state, &active));
    let writes = firmware.eeprom_write_count();

    assert!(!set_custom_config(&firmware, &mut state, &active[..275]));
    assert_eq!(state.serialized_config(), active);
    for (offset, value) in [(99, 3), (118, u8::MAX), (232, u8::MAX), (246, 2)] {
        let mut incoming = default_float_out_boy_config_bytes();
        incoming[offset] = value;
        assert!(
            !set_custom_config(&firmware, &mut state, &incoming),
            "offset {offset}"
        );
        assert_eq!(state.serialized_config(), active);
        assert_eq!(firmware.eeprom_write_count(), writes);
    }
}

#[test]
fn custom_config_set_callback_resets_is_default_flag_like_float_out_boy() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let mut incoming = default_float_out_boy_config_bytes();
    incoming.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyMetadataConfig::IS_DEFAULT_FIELD,
            true
        ));
    });

    assert!(set_custom_config(&firmware, &mut state, &incoming));

    // Upstream clears `d->float_conf.meta.is_default` for every config
    // write at `third_party/float-out-boy/src/main.c:2375-2377`; C map:
    // `third_party/float-out-boy/src/conf/confparser.c:179` serializes that flag as the final byte.
    let current = editable_config_from_state(&state);
    assert!(!current.metadata().is_default());
}

#[test]
fn custom_config_set_callback_keeps_package_enabled_while_running_like_float_out_boy() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads());
    let mut incoming = default_float_out_boy_config_bytes();
    incoming.edit_float_out_boy_config(|config| {
        assert!(config.set(
            crate::config::FloatOutBoyMetadataConfig::DISABLED_FIELD,
            true
        ));
    });

    assert!(set_custom_config(&firmware, &mut state, &incoming));

    // Upstream refuses to persist `disabled = true` while running at
    // `third_party/float-out-boy/src/main.c:2369-2372`; `disabled` is serialized at
    // `third_party/float-out-boy/src/conf/settings.xml:4064`.
    let current = editable_config_from_state(&state);
    assert!(!current.metadata().disabled());
}

#[test]
fn custom_config_set_callback_rejects_special_modes_like_float_out_boy() {
    let firmware = FirmwareTest::new();
    let mut state = FloatOutBoyPackageState::new(sample_all_data_payloads_with_ride_state(
        FloatOutBoyRunState::Ready,
        FloatOutBoyMode::Handtest,
    ));
    let mut incoming = default_float_out_boy_config_bytes();
    incoming[4] = 0x12;

    assert!(!set_custom_config(&firmware, &mut state, &incoming));
    let current = current_custom_config(&firmware, &mut state);

    // Upstream rejects VESC Tool config writes outside `MODE_NORMAL` at
    // `third_party/float-out-boy/src/main.c:2362-2365`, before storing to EEPROM or reconfiguring.
    assert_eq!(current, default_float_out_boy_config_bytes().to_vec());
}

#[test]
fn rejected_update_preserves_previously_valid_pending_image() {
    let firmware = FirmwareTest::new();
    let package = firmware
        .start_package::<FloatOutBoyPackage>()
        .expect("package starts");
    let incoming = nondefault_float_out_boy_config();
    assert_eq!(package.set_custom_config(&incoming), Ok(()));

    let mut invalid = incoming;
    invalid[0] ^= 0xff;
    assert!(package.set_custom_config(&invalid).is_err());
    assert_eq!(package.get_custom_config(false), incoming.to_vec());
}
