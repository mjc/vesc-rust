//! Wire order from VESC Tool's `parameters_appconf.xml`. Each version is
//! assembled at compile time. The image codec only sees the finished table.

use super::{APPCONF_SIGNATURE_LEN, AppConfFieldSpec, AppConfSchemaVersion, AppConfWireType};
use AppConfSchemaVersion::{V6_06, V7_00, V8_00, V8_00Scaled};
use AppConfWireType::{Bitfield, Bool, Double16, Double32Auto, Enum, I8, U8, U16, U32};

pub(super) const FW6: Layout<119> = layout(V6_06);
pub(super) const FW7: Layout<121> = layout(V7_00);
pub(super) const FW8: Layout<124> = layout(V8_00);

pub(super) struct Layout<const N: usize> {
    pub(super) fields: [AppConfFieldSpec; N],
    pub(super) imu_ahrs_offset: usize,
}

struct Builder<const N: usize> {
    fields: [AppConfFieldSpec; N],
    count: usize,
    offset: usize,
}

impl<const N: usize> Builder<N> {
    #[cfg_attr(
        not(test),
        expect(
            clippy::indexing_slicing,
            clippy::arithmetic_side_effects,
            reason = "Only used to build constants. Overflow or an out-of-bounds field fails compilation."
        )
    )]
    const fn push(&mut self, name: &'static str, wire_type: AppConfWireType) {
        self.fields[self.count] = AppConfFieldSpec {
            name,
            offset: self.offset,
            wire_type,
        };
        self.offset += wire_type.byte_len();
        self.count += 1;
    }
}

const fn layout<const N: usize>(version: AppConfSchemaVersion) -> Layout<N> {
    let mut fields = Builder {
        fields: [AppConfFieldSpec {
            name: "",
            offset: 0,
            wire_type: U8,
        }; N],
        count: 0,
        offset: APPCONF_SIGNATURE_LEN,
    };
    let (chuk_brake, extended_adc) = match version {
        V6_06 => (false, false),
        V7_00 => (true, false),
        V8_00 | V8_00Scaled => (true, true),
    };
    general(&mut fields, version);
    application(&mut fields, version);
    ppm(&mut fields);
    adc(&mut fields, extended_adc);
    fields.push("app_uart_baudrate", U32);
    chuk(&mut fields, chuk_brake);
    nrf(&mut fields);
    pas(&mut fields);
    let imu_ahrs_offset = imu(&mut fields, version);
    assert!(fields.count == N);
    assert!(fields.offset == version.byte_len());
    Layout {
        fields: fields.fields,
        imu_ahrs_offset,
    }
}

const CAN_STATUS: AppConfWireType = Bitfield {
    bits: &[
        "Status 1", "Status 2", "Status 3", "Status 4", "Status 5", "Status 6", "Unused", "Unused",
    ],
};
const THROTTLE_MODE: AppConfWireType = Enum {
    variants: &["Exponential", "Natural", "Polynomial"],
};
const SAFE_START: AppConfWireType = Enum {
    variants: &["Disabled", "Regular", "No Fault"],
};

const fn general<const N: usize>(fields: &mut Builder<N>, version: AppConfSchemaVersion) {
    const CAN_MODES: &[&str] = &["VESC", "UAVCAN", "Comm Bridge", "Unused", "UAVCAN and VESC"];

    fields.push("controller_id", U8);
    fields.push("timeout_msec", U32);
    fields.push("timeout_brake_current", Double32Auto);
    fields.push("can_status_rate_1", U16);
    fields.push("can_status_rate_2", U16);
    fields.push("can_status_msgs_r1", CAN_STATUS);
    fields.push("can_status_msgs_r2", CAN_STATUS);
    fields.push(
        "can_baud_rate",
        Enum {
            variants: &[
                "CAN_BAUD_125K",
                "CAN_BAUD_250K",
                "CAN_BAUD_500K",
                "CAN_BAUD_1M",
                "CAN_BAUD_10K",
                "CAN_BAUD_20K",
                "CAN_BAUD_50K",
                "CAN_BAUD_75K",
                "CAN_BAUD_100K",
            ],
        },
    );
    fields.push("pairing_done", Bool);
    fields.push("permanent_uart_enabled", Bool);
    fields.push(
        "shutdown_mode",
        Enum {
            variants: &[
                "ALWAYS_OFF",
                "ALWAYS_ON",
                "TOGGLE_BUTTON_ONLY",
                "OFF_AFTER_10S",
                "OFF_AFTER_1M",
                "OFF_AFTER_5M",
                "OFF_AFTER_10M",
                "OFF_AFTER_30M",
                "OFF_AFTER_1H",
                "OFF_AFTER_5H",
            ],
        },
    );
    fields.push(
        "can_mode",
        Enum {
            variants: match version {
                V6_06 => CAN_MODES.split_at(4).0,
                V7_00 | V8_00 | V8_00Scaled => CAN_MODES,
            },
        },
    );
    fields.push("uavcan_esc_index", U8);
    fields.push(
        "uavcan_raw_mode",
        Enum {
            variants: &[
                "Current Control",
                "Current No Reverse Brake",
                "Duty Cycle Control",
                "RPM Control",
            ],
        },
    );
    fields.push("uavcan_raw_rpm_max", Double32Auto);
    fields.push(
        "uavcan_status_current_mode",
        Enum {
            variants: &["Motor Current", "Input Current"],
        },
    );
}

const fn application<const N: usize>(fields: &mut Builder<N>, version: AppConfSchemaVersion) {
    const KILL_SWITCH_MODES: &[&str] = &[
        "Disabled",
        "PPM Low",
        "PPM High",
        "ADC2 Low",
        "ADC2 High",
        "ADC3 Low",
        "ADC3 High",
        "SWDIO Low",
        "SWDIO High",
        "SWCLK Low",
        "SWCLK High",
    ];

    fields.push("servo_out_enable", Bool);
    fields.push(
        "kill_sw_mode",
        Enum {
            variants: match version {
                V6_06 | V7_00 => KILL_SWITCH_MODES.split_at(5).0,
                V8_00 | V8_00Scaled => KILL_SWITCH_MODES,
            },
        },
    );
    fields.push(
        "app_to_use",
        Enum {
            variants: &[
                "No App",
                "PPM",
                "ADC",
                "UART",
                "PPM and UART",
                "ADC and UART",
                "Nunchuk (I2C, Nyko Kama)",
                "NRF",
                "Custom User App",
                "PAS",
                "ADC and PAS",
            ],
        },
    );
}

const fn ppm<const N: usize>(fields: &mut Builder<N>) {
    fields.push(
        "app_ppm_conf.ctrl_type",
        Enum {
            variants: &[
                "Off",
                "Current",
                "Current No Reverse",
                "Current No Reverse With Brake",
                "Duty Cycle",
                "Duty Cycle No Reverse",
                "PID Speed Control",
                "PID Speed Control No Reverse",
                "Current Hyst Reverse With Brake",
                "Current Smart Reverse",
                "PID Position Control: 180°",
                "PID Position Control: 360°",
            ],
        },
    );
    fields.push("app_ppm_conf.pid_max_erpm", Double32Auto);
    fields.push("app_ppm_conf.hyst", Double32Auto);
    fields.push("app_ppm_conf.pulse_start", Double32Auto);
    fields.push("app_ppm_conf.pulse_end", Double32Auto);
    fields.push("app_ppm_conf.pulse_center", Double32Auto);
    fields.push("app_ppm_conf.median_filter", Bool);
    fields.push("app_ppm_conf.safe_start", SAFE_START);
    fields.push("app_ppm_conf.throttle_exp", Double32Auto);
    fields.push("app_ppm_conf.throttle_exp_brake", Double32Auto);
    fields.push("app_ppm_conf.throttle_exp_mode", THROTTLE_MODE);
    fields.push("app_ppm_conf.ramp_time_pos", Double32Auto);
    fields.push("app_ppm_conf.ramp_time_neg", Double32Auto);
    fields.push("app_ppm_conf.multi_esc", Bool);
    fields.push("app_ppm_conf.tc", Bool);
    fields.push("app_ppm_conf.tc_max_diff", Double32Auto);
    fields.push("app_ppm_conf.max_erpm_for_dir", Double16 { scale: 1.0 });
    fields.push("app_ppm_conf.smart_rev_max_duty", Double32Auto);
    fields.push("app_ppm_conf.smart_rev_ramp_time", Double32Auto);
}

const fn adc<const N: usize>(fields: &mut Builder<N>, extended_adc: bool) {
    const BUTTONS: [&str; 8] = [
        "Enable Cruise Control",
        "Invert CC Button",
        "Invert Reverse Button",
        "Brake Priority",
        "Unused",
        "Unused",
        "Unused",
        "Unused",
    ];
    const LEGACY_BUTTONS: [&str; 8] = {
        let mut labels = BUTTONS;
        labels[3] = "Unused";
        labels
    };

    fields.push(
        "app_adc_conf.ctrl_type",
        Enum {
            variants: &[
                "Off",
                "Current",
                "Current Reverse Center",
                "Current Reverse Button",
                "Current Reverse ADC2 Brake Button",
                "Current Reverse Button Brake Center",
                "Current No Reverse Brake Center",
                "Current No Reverse Brake Button",
                "Current No Reverse Brake ADC2",
                "Duty Cycle",
                "Duty Cycle Reverse Center",
                "Duty Cycle Reverse Button",
                "PID Speed",
                "PID Speed Reverse Center",
                "PID Speed Reverse Button",
            ],
        },
    );
    fields.push("app_adc_conf.hyst", Double32Auto);
    fields.push("app_adc_conf.voltage_start", Double16 { scale: 1000.0 });
    fields.push("app_adc_conf.voltage_end", Double16 { scale: 1000.0 });
    fields.push("app_adc_conf.voltage_min", Double16 { scale: 1000.0 });
    fields.push("app_adc_conf.voltage_max", Double16 { scale: 1000.0 });
    fields.push("app_adc_conf.voltage_center", Double16 { scale: 1000.0 });
    fields.push("app_adc_conf.voltage2_start", Double16 { scale: 1000.0 });
    fields.push("app_adc_conf.voltage2_end", Double16 { scale: 1000.0 });
    fields.push("app_adc_conf.use_filter", Bool);
    fields.push("app_adc_conf.safe_start", SAFE_START);
    fields.push(
        "app_adc_conf.buttons",
        Bitfield {
            bits: if extended_adc {
                &BUTTONS
            } else {
                &LEGACY_BUTTONS
            },
        },
    );
    if extended_adc {
        fields.push(
            "app_adc_conf.redundant_throttle_diff",
            Double16 { scale: 1000.0 },
        );
    }
    fields.push("app_adc_conf.voltage_inverted", Bool);
    fields.push("app_adc_conf.voltage2_inverted", Bool);
    fields.push("app_adc_conf.throttle_exp", Double32Auto);
    fields.push("app_adc_conf.throttle_exp_brake", Double32Auto);
    fields.push("app_adc_conf.throttle_exp_mode", THROTTLE_MODE);
    fields.push("app_adc_conf.ramp_time_pos", Double32Auto);
    fields.push("app_adc_conf.ramp_time_neg", Double32Auto);
    fields.push("app_adc_conf.multi_esc", Bool);
    fields.push("app_adc_conf.tc", Bool);
    fields.push("app_adc_conf.tc_max_diff", Double32Auto);
    fields.push("app_adc_conf.update_rate_hz", U16);
    if extended_adc {
        fields.push("app_adc_conf.coast_brake_level", Double16 { scale: 1000.0 });
        fields.push("app_adc_conf.coast_brake_ramp_time", Double32Auto);
    }
}

const fn chuk<const N: usize>(fields: &mut Builder<N>, chuk_brake: bool) {
    fields.push(
        "app_chuk_conf.ctrl_type",
        Enum {
            variants: &[
                "Off",
                "Current",
                "Current No Reverse",
                "Current Bidirectional",
            ],
        },
    );
    fields.push("app_chuk_conf.hyst", Double32Auto);
    fields.push("app_chuk_conf.ramp_time_pos", Double32Auto);
    fields.push("app_chuk_conf.ramp_time_neg", Double32Auto);
    fields.push("app_chuk_conf.stick_erpm_per_s_in_cc", Double32Auto);
    fields.push("app_chuk_conf.throttle_exp", Double32Auto);
    fields.push("app_chuk_conf.throttle_exp_brake", Double32Auto);
    fields.push("app_chuk_conf.throttle_exp_mode", THROTTLE_MODE);
    fields.push("app_chuk_conf.multi_esc", Bool);
    fields.push("app_chuk_conf.tc", Bool);
    fields.push("app_chuk_conf.tc_max_diff", Double32Auto);
    fields.push("app_chuk_conf.use_smart_rev", Bool);
    fields.push("app_chuk_conf.smart_rev_max_duty", Double32Auto);
    fields.push("app_chuk_conf.smart_rev_ramp_time", Double32Auto);
    if chuk_brake {
        fields.push(
            "app_chuk_conf.coast_brake_level",
            Double16 { scale: 1000.0 },
        );
        fields.push("app_chuk_conf.coast_brake_ramp_time", Double32Auto);
    }
}

const fn nrf<const N: usize>(fields: &mut Builder<N>) {
    fields.push(
        "app_nrf_conf.speed",
        Enum {
            variants: &["250 Kbit/s", "1 MBit/s", "2 MBit/s"],
        },
    );
    fields.push(
        "app_nrf_conf.power",
        Enum {
            variants: &["-18 dBm", "-12 dBm", "-6 dBm", "0 dBm", "OFF"],
        },
    );
    fields.push(
        "app_nrf_conf.crc_type",
        Enum {
            variants: &["Disabled", "1 Byte", "2 Byte"],
        },
    );
    fields.push(
        "app_nrf_conf.retry_delay",
        Enum {
            variants: &[
                "250 µS", "500 µS", "750 µS", "1000 µS", "1250 µS", "1500 µS", "1750 µS",
                "2000 µS", "2250 µS", "2500 µS", "2750 µS", "3000 µS", "3250 µS", "3500 µS",
                "3750 µS", "4000 µS",
            ],
        },
    );
    fields.push("app_nrf_conf.retries", I8);
    fields.push("app_nrf_conf.channel", I8);
    fields.push("app_nrf_conf.address__0", U8);
    fields.push("app_nrf_conf.address__1", U8);
    fields.push("app_nrf_conf.address__2", U8);
    fields.push("app_nrf_conf.send_crc_ack", Bool);
}

const fn pas<const N: usize>(fields: &mut Builder<N>) {
    fields.push(
        "app_pas_conf.ctrl_type",
        Enum {
            variants: &["Off", "Cadence", "Constant Torque"],
        },
    );
    fields.push(
        "app_pas_conf.sensor_type",
        Enum {
            variants: &["Quadrature"],
        },
    );
    fields.push("app_pas_conf.current_scaling", Double16 { scale: 1000.0 });
    fields.push("app_pas_conf.pedal_rpm_start", Double16 { scale: 10.0 });
    fields.push("app_pas_conf.pedal_rpm_end", Double16 { scale: 10.0 });
    fields.push("app_pas_conf.invert_pedal_direction", Bool);
    fields.push("app_pas_conf.magnets", U16);
    fields.push("app_pas_conf.use_filter", Bool);
    fields.push("app_pas_conf.ramp_time_pos", Double16 { scale: 100.0 });
    fields.push("app_pas_conf.ramp_time_neg", Double16 { scale: 100.0 });
    fields.push("app_pas_conf.update_rate_hz", U16);
}

const fn imu<const N: usize>(fields: &mut Builder<N>, version: AppConfSchemaVersion) -> usize {
    const IMU_TYPES: &[&str] = &[
        "IMU_TYPE_OFF",
        "IMU_TYPE_INTERNAL",
        "IMU_TYPE_EXTERNAL_MPU9X50",
        "IMU_TYPE_EXTERNAL_ICM20948",
        "IMU_TYPE_EXTERNAL_BMI160",
        "IMU_TYPE_EXTERNAL_LSM6DS3",
        "IMU_TYPE_EXTERNAL_LSM6DSV32X",
    ];
    fields.push(
        "imu_conf.type",
        Enum {
            variants: match version {
                V6_06 | V7_00 => IMU_TYPES.split_at(6).0,
                V8_00 | V8_00Scaled => IMU_TYPES,
            },
        },
    );
    fields.push(
        "imu_conf.mode",
        Enum {
            variants: &[
                "AHRS_MODE_MADGWICK",
                "AHRS_MODE_MAHONY",
                "AHRS_MODE_MADGWICK_FUSION",
            ],
        },
    );
    fields.push(
        "imu_conf.filter",
        Enum {
            variants: &["IMU_FILTER_LOW", "IMU_FILTER_MEDIUM", "IMU_FILTER_HIGH"],
        },
    );
    fields.push("imu_conf.accel_lowpass_filter_x", Double16 { scale: 1.0 });
    fields.push("imu_conf.accel_lowpass_filter_y", Double16 { scale: 1.0 });
    fields.push("imu_conf.accel_lowpass_filter_z", Double16 { scale: 1.0 });
    fields.push("imu_conf.gyro_lowpass_filter", Double16 { scale: 1.0 });
    fields.push("imu_conf.sample_rate_hz", U16);
    fields.push("imu_conf.use_magnetometer", Bool);
    let imu_ahrs_offset = fields.offset;
    fields.push("imu_conf.accel_confidence_decay", Double32Auto);
    fields.push("imu_conf.mahony_kp", Double32Auto);
    fields.push("imu_conf.mahony_ki", Double32Auto);
    fields.push("imu_conf.madgwick_beta", Double32Auto);
    fields.push("imu_conf.rot_roll", Double32Auto);
    fields.push("imu_conf.rot_pitch", Double32Auto);
    fields.push("imu_conf.rot_yaw", Double32Auto);
    fields.push("imu_conf.accel_offsets__0", Double32Auto);
    fields.push("imu_conf.accel_offsets__1", Double32Auto);
    fields.push("imu_conf.accel_offsets__2", Double32Auto);
    fields.push("imu_conf.gyro_offsets__0", Double32Auto);
    fields.push("imu_conf.gyro_offsets__1", Double32Auto);
    fields.push("imu_conf.gyro_offsets__2", Double32Auto);
    imu_ahrs_offset
}
