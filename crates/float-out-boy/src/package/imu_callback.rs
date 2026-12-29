use super::FloatOutBoyPackageState;
use vescpkg_rs::ImuReadSample;

pub(super) struct FloatOutBoyImuRead;

impl vescpkg_rs::ImuReadHandler for FloatOutBoyImuRead {
    type State = FloatOutBoyPackageState;

    fn read(
        context: &mut vescpkg_rs::StatefulCallbackContext<'_, Self::State>,
        sample: ImuReadSample,
    ) {
        let firmware = context.firmware();
        let clock = firmware.clock();
        let imu = firmware.imu();
        let sampled_at = clock.high_res_now();
        let imu_ready = imu.is_ready();
        let attitude = (imu.pitch(), imu.roll());
        let motor = firmware.motor();
        let sample_snapshot = context.with_state_mut(|state| {
            state.handle_imu_callback_sample(sample, imu_ready, attitude, sampled_at, clock, &motor)
        });
        if let Some((timestamp, snapshot)) = sample_snapshot {
            let _ = context
                .with_shared_state(|shared| shared.sample_data_recorder(timestamp, snapshot));
        }
    }
}

vescpkg_rs::firmware_imu_read_callback!(FloatOutBoyImuRead);

/// Register Float Out Boy's concrete IMU read handler.
///
/// Upstream registers `imu_ref_callback` at `third_party/float-out-boy/src/main.c:2454`; that callback
/// maintains the balance filter used by `imu_update` at `third_party/float-out-boy/src/imu.c:35-41`.
pub fn register_float_out_boy_imu_callback(
    start: &mut vescpkg_rs::StatefulPackageStart<'_, FloatOutBoyPackageState>,
) -> Result<(), vescpkg_rs::PackageStartError> {
    start.register_imu_read_callback::<FloatOutBoyImuRead>()
}

#[cfg(test)]
mod tests;
