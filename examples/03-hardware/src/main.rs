//! Layer 3 example: `LispBM` extensions, signature-checked EEPROM config,
//! leased GPIO pins, restrained FOC audio, and typed firmware clocks.
//!
//! Everything stays safe (`#![forbid(unsafe_code)]`), allocation-free, and
//! wired into the live package entrypoint.

#![cfg_attr(target_arch = "arm", no_std)]
#![cfg_attr(target_arch = "arm", no_main)]
#![deny(warnings)]
#![forbid(unsafe_code)]
#![forbid(unused_extern_crates)]
#![cfg_attr(
    not(test),
    deny(
        clippy::allow_attributes,
        clippy::allow_attributes_without_reason,
        clippy::arithmetic_side_effects,
        clippy::as_conversions,
        clippy::expect_used,
        clippy::indexing_slicing,
        clippy::mem_forget,
        clippy::missing_safety_doc,
        clippy::multiple_unsafe_ops_per_block,
        clippy::panic,
        clippy::todo,
        clippy::undocumented_unsafe_blocks,
        clippy::unimplemented,
        clippy::unreachable,
        clippy::unwrap_used
    )
)]

use vescpkg_rs::prelude::*;
use vescpkg_rs::{
    AppDataReplyBuffer, CustomConfigImage, DigitalOutputLevel, DigitalPin, Eeprom,
    EepromWordOffset, FocAudio, FocAudioError, Gpio, GpioError, GpioMode,
};

const CMD_CLOCK: u8 = 1;
const CMD_READ_CONFIG: u8 = 2;
const CMD_WRITE_CONFIG: u8 = 3;
const CMD_BEEP: u8 = 4;
const CMD_PULSE_GPIO: u8 = 5;

const CONFIG_LEN: usize = 8;
const CONFIG_SIGNATURE: [u8; 4] = *b"HW01";
const CONFIG_EEPROM_WORD: usize = 0;

const EXT_TRIPLE: ExtensionName = vescpkg_rs::extension_name!("ext-triple");
const EXT_HW_DIAG: ExtensionName = vescpkg_rs::extension_name!("ext-hw-diag");

#[derive(Debug, Clone, Copy, PartialEq, Eq, vescpkg_rs::VescMessage)]
#[vesc_message(id = CMD_CLOCK, endian = "le")]
struct ClockReply {
    system_ticks: u32,
    uptime_ms: u32,
    high_res_ticks: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, vescpkg_rs::VescMessage)]
#[vesc_message(id = CMD_READ_CONFIG, endian = "le")]
struct ConfigReply {
    present: u8,
    value: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, vescpkg_rs::VescMessage)]
#[vesc_message(id = CMD_WRITE_CONFIG, endian = "le")]
struct WriteConfigRequest {
    value: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct HardwareConfig(CustomConfigImage<CONFIG_LEN>);

impl HardwareConfig {
    const fn new(value: u32) -> Self {
        let [s0, s1, s2, s3] = CONFIG_SIGNATURE;
        let [v0, v1, v2, v3] = value.to_le_bytes();
        Self(CustomConfigImage::from_raw_bytes([
            s0, s1, s2, s3, v0, v1, v2, v3,
        ]))
    }

    fn from_serialized(bytes: &[u8]) -> Option<Self> {
        CustomConfigImage::from_serialized(bytes, CONFIG_SIGNATURE).map(Self)
    }

    const fn value(self) -> u32 {
        let [_, _, _, _, v0, v1, v2, v3] = *self.0.as_bytes();
        u32::from_le_bytes([v0, v1, v2, v3])
    }

    fn read_from(eeprom: Eeprom<'_>) -> Option<Self> {
        let bytes = eeprom
            .read_image_at::<CONFIG_LEN>(EepromWordOffset::from_index(CONFIG_EEPROM_WORD))
            .ok()?;
        Self::from_serialized(&bytes)
    }

    fn write_to(self, eeprom: Eeprom<'_>) -> bool {
        eeprom
            .write_image_at(
                EepromWordOffset::from_index(CONFIG_EEPROM_WORD),
                self.0.as_bytes(),
            )
            .is_ok()
    }
}

fn ext_triple(args: LispArgs<'_>) -> LispValue {
    args.extract::<(i32,)>()
        .and_then(|(value,)| value.checked_mul(3))
        .and_then(|value| LispValue::try_from_immediate_i28(value).ok())
        .unwrap_or_else(LispValue::error_value)
}

fn ext_hw_diag(_args: LispArgs<'_>) -> LispValue {
    LispValue::from(42_i16)
}

fn play_restrained_beep(audio: FocAudio) -> u8 {
    match audio.beep(
        Frequency::from_hertz(440.0),
        VescSeconds::from_seconds(0.05),
        Voltage::from_volts(0.5),
    ) {
        Ok(()) => 0,
        Err(FocAudioError::Unavailable) => 1,
        Err(_) => 2,
    }
}

fn pulse_display_pins(gpio: Gpio) -> Result<(), GpioError> {
    let mut data = gpio
        .acquire_digital(DigitalPin::HW_1)?
        .into_output(GpioMode::OpenDrainPullUp)?;
    let mut clock = gpio
        .acquire_digital(DigitalPin::HW_2)?
        .into_output(GpioMode::OpenDrainPullUp)?;
    data.write(DigitalOutputLevel::High)?;
    clock.write(DigitalOutputLevel::Low)?;
    clock.write(DigitalOutputLevel::High)
}

struct HardwarePackage;
struct HardwareAppData;

impl VescPackage for HardwarePackage {
    type Shared = ();
    type Imu = ();
    type AppData = HardwareAppData;
    type AppDataReply = AppDataReplyBuffer<16>;
    type CustomConfig = ();
    type StartTokens = ();

    fn init_payload(
        payload: &mut PayloadInit<'_, Self>,
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Result<(), PackageStartError> {
        payload.write_shared(());
        payload.write_app_data(HardwareAppData);
        Ok(())
    }

    fn start(ctx: &mut PackageStartContext<'_, Self>, (): ()) -> Result<(), PackageStartError> {
        ctx.register_extension_fn(EXT_TRIPLE, |(): &(), args, _| ext_triple(args))?;
        ctx.register_extension_fn(EXT_HW_DIAG, |(): &(), args, _| ext_hw_diag(args))?;
        Ok(())
    }
}

vescpkg_rs::vesc_package!(HardwarePackage);

impl AppDataHandler<()> for HardwareAppData {
    fn handle(
        &mut self,
        _shared: &(),
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
        fw: &Firmware,
        io: &mut FirmwareEffects,
    ) {
        let bytes = packet.as_bytes();
        match bytes {
            [CMD_CLOCK] => {
                let clock = fw.clock();
                let payload = ClockReply {
                    system_ticks: clock.now().as_ticks(),
                    uptime_ms: clock.now().since_wrap().as_millis(),
                    high_res_ticks: clock.high_res_now().as_ticks(),
                }
                .to_wire_bytes();
                let _ = reply.write_bytes(&payload);
            }
            [CMD_READ_CONFIG] => {
                let saved = HardwareConfig::read_from(io.eeprom()).map(HardwareConfig::value);
                let payload = match saved {
                    Some(value) => ConfigReply { present: 1, value },
                    None => ConfigReply {
                        present: 0,
                        value: 0,
                    },
                }
                .to_wire_bytes();
                let _ = reply.write_bytes(&payload);
            }
            [CMD_WRITE_CONFIG, ..] => {
                let Some(request) = WriteConfigRequest::decode(bytes) else {
                    return;
                };
                let ok = HardwareConfig::new(request.value).write_to(io.eeprom());
                let _ = reply.write_bytes(&[CMD_WRITE_CONFIG, u8::from(ok)]);
            }
            [CMD_BEEP] => {
                let status = play_restrained_beep(fw.audio());
                let _ = reply.write_bytes(&[CMD_BEEP, status]);
            }
            [CMD_PULSE_GPIO] => {
                let ok = pulse_display_pins(fw.gpio()).is_ok();
                let _ = reply.write_bytes(&[CMD_PULSE_GPIO, u8::from(ok)]);
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{
        CMD_BEEP, CMD_CLOCK, CMD_PULSE_GPIO, CMD_READ_CONFIG, CMD_WRITE_CONFIG, CONFIG_EEPROM_WORD,
        ClockReply, ConfigReply, HardwarePackage, WriteConfigRequest, ext_hw_diag, ext_triple,
    };
    use vescpkg_rs::EepromWordOffset;
    use vescpkg_rs::prelude::*;
    use vescpkg_rs::testing::FirmwareTest;

    #[test]
    fn clock_command_reports_typed_firmware_domains() {
        let fw = FirmwareTest::new();
        fw.set_clock_ticks(12_345);
        fw.set_timer_ticks(77);
        let pkg = fw.start_package::<HardwarePackage>().expect("start");

        let reply = pkg.dispatch_app_data(&[CMD_CLOCK]).expect("clock");
        assert_eq!(
            ClockReply::decode(reply.as_bytes().expect("reply")),
            Some(ClockReply {
                system_ticks: 12_345,
                uptime_ms: 1_234,
                high_res_ticks: 77,
            })
        );
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }

    #[test]
    fn eeprom_config_round_trips_and_handles_write_failures() {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<HardwarePackage>().expect("start");

        let initial = pkg.dispatch_app_data(&[CMD_READ_CONFIG]).expect("read");
        assert_eq!(
            ConfigReply::decode(initial.as_bytes().expect("reply")),
            Some(ConfigReply {
                present: 0,
                value: 0,
            })
        );

        let write_req = WriteConfigRequest { value: 0x1234_5678 }.to_wire_bytes();
        assert_eq!(
            pkg.dispatch_app_data(&write_req).expect("write").as_bytes(),
            Some(&[CMD_WRITE_CONFIG, 1][..])
        );
        let stored = pkg.dispatch_app_data(&[CMD_READ_CONFIG]).expect("read");
        assert_eq!(
            ConfigReply::decode(stored.as_bytes().expect("reply")),
            Some(ConfigReply {
                present: 1,
                value: 0x1234_5678,
            })
        );

        fw.fail_eeprom_write(EepromWordOffset::from_index(CONFIG_EEPROM_WORD + 1));
        let failing_req = WriteConfigRequest { value: 7 }.to_wire_bytes();
        assert_eq!(
            pkg.dispatch_app_data(&failing_req)
                .expect("write")
                .as_bytes(),
            Some(&[CMD_WRITE_CONFIG, 0][..])
        );
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }

    #[test]
    fn beep_and_gpio_leases_exercise_firmware_capabilities() {
        let fw = FirmwareTest::new();
        let pkg = fw.start_package::<HardwarePackage>().expect("start");

        assert_eq!(
            pkg.dispatch_app_data(&[CMD_BEEP]).expect("beep").as_bytes(),
            Some(&[CMD_BEEP, 0][..])
        );
        fw.set_audio_available(false);
        assert_eq!(
            pkg.dispatch_app_data(&[CMD_BEEP]).expect("beep").as_bytes(),
            Some(&[CMD_BEEP, 1][..])
        );

        // Two sequential GPIO pulses prove leases are released on drop.
        for _ in 0..2 {
            assert_eq!(
                pkg.dispatch_app_data(&[CMD_PULSE_GPIO])
                    .expect("gpio")
                    .as_bytes(),
                Some(&[CMD_PULSE_GPIO, 1][..])
            );
        }
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }

    #[test]
    fn lisp_extensions_validate_arguments_and_return_expected_values() {
        assert_eq!(
            ext_hw_diag(LispArgs::empty()),
            LispValue::try_from(42).unwrap()
        );
        assert_eq!(ext_triple(LispArgs::empty()), LispValue::error_value());
    }
}
