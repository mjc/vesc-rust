use std::process::ExitCode;

use super::{
    CustomAppDataArgs, CustomConfigArgs, DeviceArgs, FirmwareImuArgs, RawMessageArgs,
    write_file_atomically,
};
use crate::{deploy, package_transport};

pub(super) fn run_custom_config(command: CustomConfigArgs) -> ExitCode {
    let target = match command.device.try_into_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("custom config failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    match deploy::run_custom_config_probe(target, command.index) {
        Ok(config) => {
            if let Some(path) = command.output {
                match write_file_atomically(&path, &config) {
                    Ok(()) => {
                        println!(
                            "custom config index {}: wrote {} bytes to {}",
                            command.index,
                            config.len(),
                            path.display()
                        );
                        ExitCode::SUCCESS
                    }
                    Err(error) => {
                        eprintln!(
                            "custom config failed: could not write {}: {error}",
                            path.display()
                        );
                        ExitCode::FAILURE
                    }
                }
            } else if command.index == 0 {
                println!("custom config: {config:02x?}");
                ExitCode::SUCCESS
            } else {
                println!("custom config index {}: {config:02x?}", command.index);
                ExitCode::SUCCESS
            }
        }
        Err(error) => {
            eprintln!("custom config failed: {error}");
            ExitCode::from(1)
        }
    }
}

pub(super) fn run_raw_message(command: RawMessageArgs) -> ExitCode {
    const MAX_RAW_PACKET_LEN: usize = 512;
    if command.payload.len() + 1 > MAX_RAW_PACKET_LEN {
        eprintln!(
            "raw message failed: command plus payload must fit the 512-byte VESC packet limit"
        );
        return ExitCode::FAILURE;
    }
    let target = match command.device.try_into_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("raw message failed before sending: {error}");
            return ExitCode::FAILURE;
        }
    };
    let reply_command = command.reply_command.unwrap_or(command.command);
    match deploy::run_raw_message_probe(
        target,
        command.command,
        &command.payload,
        reply_command,
        std::time::Duration::from_millis(u64::from(command.timeout_ms)),
    ) {
        Ok(reply) => {
            let payload = reply.get(1..).unwrap_or_default();
            let hex = payload
                .iter()
                .map(|byte| format!("{byte:02x}"))
                .collect::<String>();
            println!("raw message reply command={reply_command} payload={hex}");
            ExitCode::SUCCESS
        }
        Err(error) if error.step() == package_transport::VescClientFailure::Disconnect => {
            eprintln!("raw message reply received, but disconnect failed: {error}");
            ExitCode::FAILURE
        }
        Err(error)
            if matches!(
                error.step(),
                package_transport::VescClientFailure::Write
                    | package_transport::VescClientFailure::ReplyTimeout
                    | package_transport::VescClientFailure::ProtocolDecode
            ) =>
        {
            eprintln!("raw message failed; device outcome is unknown: {error}");
            ExitCode::FAILURE
        }
        Err(error) => {
            eprintln!("raw message failed before request completion: {error}");
            ExitCode::FAILURE
        }
    }
}

pub(super) fn run_lisp_stats(command: DeviceArgs) -> ExitCode {
    let target = match command.try_into_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("lisp stats failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    match deploy::run_lisp_stats_probe(target) {
        Ok(stats) => {
            println!(
                "lisp stats: cpu={:.2}% heap={:.2}% memory={:.2}% stack={:.2}% result={}",
                stats.cpu_usage(),
                stats.heap_usage(),
                stats.memory_usage(),
                stats.stack_usage(),
                stats.result(),
            );
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("lisp stats failed: {error}");
            ExitCode::from(1)
        }
    }
}

pub(super) fn run_firmware_identity(command: DeviceArgs) -> ExitCode {
    let target = match command.try_into_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("firmware identity failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    match deploy::run_firmware_identity_probe(target) {
        Ok(info) => {
            let hardware_name = info
                .hw_name()
                .chars()
                .flat_map(char::escape_debug)
                .collect::<String>();
            let uuid = vescpkg_client::format_controller_uuid(info.uuid_bytes());
            println!(
                "firmware identity: {hardware_name} {}.{} controller_uuid={uuid}",
                info.major(),
                info.minor()
            );
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("firmware identity failed: {error}");
            ExitCode::FAILURE
        }
    }
}

pub(super) fn run_firmware_values(command: DeviceArgs) -> ExitCode {
    let target = match command.try_into_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("firmware values failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    match deploy::run_firmware_values_probe(target) {
        Ok(report) => {
            let version = report.firmware_version();
            let values = report.values();
            println!(
                "firmware {}.{} values: odometer={}m uptime={}ms",
                version.major(),
                version.minor(),
                values.odometer_meters(),
                values.uptime_ms(),
            );
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("firmware values failed: {error}");
            ExitCode::from(1)
        }
    }
}

pub(super) fn run_firmware_imu(command: FirmwareImuArgs) -> ExitCode {
    let action = match (command.set_live.as_deref(), command.store) {
        (None, _) => deploy::ImuAction::Read,
        (Some(&[kp, ki, decay]), false) => {
            deploy::ImuAction::SetLive(package_transport::FirmwareImuSettings::new(kp, ki, decay))
        }
        (Some(&[kp, ki, decay]), true) => {
            deploy::ImuAction::Store(package_transport::FirmwareImuSettings::new(kp, ki, decay))
        }
        (Some(_), _) => {
            eprintln!("firmware IMU failed: expected 3 float values for --set-live");
            return ExitCode::FAILURE;
        }
    };
    let target = match command.device.try_into_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("firmware IMU target failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    match deploy::run_firmware_imu_probe(target, action) {
        Ok(settings) => {
            let outcome = firmware_imu_outcome(action);
            println!(
                "firmware IMU {outcome}: mahony-kp={} mahony-ki={} acceleration-confidence-decay={}",
                settings.mahony_kp(),
                settings.mahony_ki(),
                settings.acceleration_confidence_decay(),
            );
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("firmware IMU operation failed: {error}");
            ExitCode::from(1)
        }
    }
}

const fn firmware_imu_outcome(action: deploy::ImuAction) -> &'static str {
    match action {
        deploy::ImuAction::Read => "read only",
        deploy::ImuAction::SetLive(_) => "accepted in RAM",
        deploy::ImuAction::Store(_) => "store request acknowledged; live readback matches",
    }
}

pub(super) fn run_custom_app_data(command: CustomAppDataArgs) -> ExitCode {
    let target = match command.device.try_into_target() {
        Ok(target) => target,
        Err(error) => {
            eprintln!("custom app-data failed: {error}");
            return ExitCode::FAILURE;
        }
    };
    match deploy::run_custom_app_data_probe(target, &command.payload) {
        Ok(report) => {
            let version = report.firmware_version();
            let response = report.response();
            println!(
                "custom app-data firmware={}.{} response: {response:02x?}",
                version.major(),
                version.minor()
            );
            ExitCode::SUCCESS
        }
        Err(error) => {
            eprintln!("custom app-data failed: {error}");
            ExitCode::from(1)
        }
    }
}

#[cfg(test)]
mod tests;
