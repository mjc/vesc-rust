#![cfg(feature = "test-support")]
#![allow(clippy::float_cmp)]
//! Integration coverage for leased GPIO access.

use vescpkg_rs::{
    DigitalOutputLevel, DigitalPin, Firmware, FirmwareEffects, GpioError, GpioMode, NoAppDataReply,
    PackageStartContext, PackageStartError, PackageStopDisposition, PayloadInit, VescPackage,
};

struct GpioPackage;

impl VescPackage for GpioPackage {
    type Shared = ();
    type Imu = ();
    type AppData = ();
    type AppDataReply = NoAppDataReply;
    type CustomConfig = ();
    type StartTokens = ();

    fn init_payload(
        payload: &mut PayloadInit<'_, Self>,
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Result<(), PackageStartError> {
        payload.write_shared(());
        Ok(())
    }

    fn start(_ctx: &mut PackageStartContext<'_, Self>, (): ()) -> Result<(), PackageStartError> {
        Ok(())
    }
}

#[test]
fn gpio_leases_are_exclusive_and_release_on_drop() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let gpio = firmware.gpio();
    let ppm = gpio.acquire_digital(DigitalPin::PPM).expect("first lease");

    assert!(matches!(
        gpio.acquire_digital(DigitalPin::PPM),
        Err(GpioError::Busy)
    ));
    let mut ppm = ppm.into_output(GpioMode::Output).expect("output mode");
    ppm.write(DigitalOutputLevel::High).expect("write output");
    drop(ppm);

    assert!(gpio.acquire_digital(DigitalPin::PPM).is_ok());
}

#[test]
fn gpio_leases_reject_wrong_mode_and_cover_analog_ownership() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let gpio = firmware.gpio();
    let ppm = gpio
        .acquire_digital(DigitalPin::PPM)
        .expect("digital lease");

    assert!(matches!(
        ppm.into_output(GpioMode::Input),
        Err(GpioError::WrongMode)
    ));
    // Failed mode transition releases the lease immediately.
    let ppm = gpio
        .acquire_digital(DigitalPin::PPM)
        .expect("reacquire after failed mode transition");
    let ppm = ppm.into_input(GpioMode::InputPullUp).expect("input mode");
    assert!(!ppm.read());
    let mut ppm = ppm
        .into_output(GpioMode::Output)
        .expect("reconfigure output");
    ppm.write(DigitalOutputLevel::High).expect("output write");
    drop(ppm);

    let adc = gpio
        .acquire_analog(vescpkg_rs::AnalogPin::ADC1)
        .expect("analog lease");
    assert_eq!(adc.read().expect("ADC present").voltage().as_volts(), 1.2);
}

#[test]
fn analog_gpio_reports_the_firmware_absence_sentinel_as_none() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    firmware.set_analog_voltages(1.2, -1.0);
    let gpio = firmware.gpio();
    let adc2 = gpio
        .acquire_analog(vescpkg_rs::AnalogPin::ADC2)
        .expect("ADC2 lease");

    assert_eq!(adc2.read(), None);
}

#[test]
fn gpio_leases_cover_pull_and_open_drain_modes() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let gpio = firmware.gpio();
    let modes = [
        GpioMode::Input,
        GpioMode::InputPullDown,
        GpioMode::Output,
        GpioMode::OpenDrain,
        GpioMode::OpenDrainPullUp,
        GpioMode::OpenDrainPullDown,
    ];

    for mode in modes {
        let pin = gpio
            .acquire_digital(DigitalPin::HW_1)
            .expect("mode test lease");
        if matches!(mode, GpioMode::Input | GpioMode::InputPullDown) {
            let pin = pin.into_input(mode).expect("pinned input mode");
            assert!(!pin.read());
        } else {
            let mut pin = pin.into_output(mode).expect("pinned output mode");
            pin.write(DigitalOutputLevel::High)
                .expect("output mode write");
        }
    }
}

#[test]
fn package_stop_invalidates_retained_gpio_leases() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let gpio = firmware.gpio();
    let retained = gpio
        .acquire_digital(DigitalPin::HW_2)
        .expect("retained lease");
    let retained_analog = gpio
        .acquire_analog(vescpkg_rs::AnalogPin::ADC1)
        .expect("retained analog lease");
    let package = firmware
        .start_package::<GpioPackage>()
        .expect("start GPIO package");
    assert!(matches!(package.stop(), PackageStopDisposition::Drop));

    let replacement = gpio
        .acquire_digital(DigitalPin::HW_2)
        .expect("stop invalidated the retained lease");
    let replacement_analog = gpio
        .acquire_analog(vescpkg_rs::AnalogPin::ADC1)
        .expect("stop invalidated the retained analog lease");
    drop(replacement);
    drop(replacement_analog);
    drop(retained_analog);
    drop(retained);
}

#[test]
fn every_pinned_digital_pin_has_an_exclusive_safe_lease() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let gpio = firmware.gpio();
    let pins = [
        DigitalPin::COMM_RX,
        DigitalPin::COMM_TX,
        DigitalPin::SWDIO,
        DigitalPin::SWCLK,
        DigitalPin::HALL1,
        DigitalPin::HALL2,
        DigitalPin::HALL3,
        DigitalPin::HALL4,
        DigitalPin::HALL5,
        DigitalPin::HALL6,
        DigitalPin::PPM,
        DigitalPin::HW_1,
        DigitalPin::HW_2,
    ];

    for pin in pins {
        let lease = gpio
            .acquire_digital(pin)
            .expect("pin has a lease")
            .into_input(GpioMode::Input)
            .expect("input mode");
        assert!(!lease.read());
    }
}

#[cfg(feature = "embedded-hal")]
#[test]
fn digital_gpio_leases_implement_embedded_hal_input_and_output_pins() {
    use embedded_hal::digital::{Error as _, ErrorKind, InputPin, OutputPin, PinState};

    fn drive_output<P: OutputPin>(pin: &mut P) -> Result<(), P::Error> {
        pin.set_high()?;
        pin.set_low()?;
        pin.set_state(PinState::High)?;
        pin.set_state(PinState::Low)
    }

    fn sample_input<P: InputPin>(pin: &mut P) -> Result<(bool, bool), P::Error> {
        Ok((pin.is_high()?, pin.is_low()?))
    }

    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let gpio = firmware.gpio();

    assert_eq!(GpioError::Busy.kind(), ErrorKind::Other);
    assert_eq!(GpioError::WrongMode.kind(), ErrorKind::Other);
    assert_eq!(GpioError::FirmwareRejected.kind(), ErrorKind::Other);
    assert_eq!(GpioError::Unavailable.kind(), ErrorKind::Other);

    let mut out = gpio
        .acquire_digital(DigitalPin::PPM)
        .expect("output lease")
        .into_digital_output(vescpkg_rs::DigitalOutputMode::Output)
        .expect("output mode");
    drive_output(&mut out).expect("generic embedded-hal OutputPin drive");
    drop(out);

    let mut input = gpio
        .acquire_digital(DigitalPin::PPM)
        .expect("input lease")
        .into_digital_input(vescpkg_rs::DigitalInputMode::InputPullUp)
        .expect("input mode");
    let _: Result<bool, core::convert::Infallible> = input.is_high();
    let levels = sample_input(&mut input).expect("generic embedded-hal InputPin sample");
    assert_eq!(levels, (false, true));
    drop(input);

    let mut owned_out: vescpkg_rs::OwnedDigitalOutputPin = gpio
        .into_digital_output(DigitalPin::PPM, vescpkg_rs::DigitalOutputMode::Output)
        .expect("owned output pin");
    drive_output(&mut owned_out).expect("generic embedded-hal OutputPin drive on owned pin");
}

#[test]
fn owned_digital_output_pin_holds_exclusive_lease_until_dropped() {
    let firmware = vescpkg_rs::test_support::FirmwareTest::new();
    let gpio = firmware.gpio();
    firmware.clear_digital_writes();

    let mut owned: vescpkg_rs::OwnedDigitalOutputPin = gpio
        .into_digital_output(DigitalPin::PPM, vescpkg_rs::DigitalOutputMode::Output)
        .expect("owned digital output");

    assert!(matches!(
        gpio.acquire_digital(DigitalPin::PPM),
        Err(GpioError::Busy)
    ));
    owned
        .write(DigitalOutputLevel::High)
        .expect("drive owned high");
    assert_eq!(
        firmware.last_digital_write(),
        Some((DigitalPin::PPM, DigitalOutputLevel::High))
    );
    owned
        .write(DigitalOutputLevel::Low)
        .expect("drive owned low");
    assert_eq!(
        firmware.last_digital_write(),
        Some((DigitalPin::PPM, DigitalOutputLevel::Low))
    );
    assert_eq!(firmware.digital_write_count(), 2);

    drop(owned);
    assert!(gpio.acquire_digital(DigitalPin::PPM).is_ok());
}
