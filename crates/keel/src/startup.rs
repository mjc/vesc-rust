use crate::{Keel, KeelStartTokens, Worker, bms_guard};
use vescpkg_rs::{Firmware, PackageStartContext, PackageStartError};

#[cfg_attr(target_arch = "arm", inline(never))]
fn check_capabilities(fw: Firmware) -> Result<(), PackageStartError> {
    let capabilities = fw.capabilities();
    capabilities
        .motor()
        .map_err(|_| PackageStartError::LoaderUnavailable)?;
    capabilities
        .motor_telemetry()
        .map_err(|_| PackageStartError::LoaderUnavailable)?;
    capabilities
        .imu()
        .map_err(|_| PackageStartError::LoaderUnavailable)?;
    capabilities
        .settings()
        .map_err(|_| PackageStartError::LoaderUnavailable)?;
    Ok(())
}

#[cfg_attr(target_arch = "arm", inline(never))]
fn attach_startup_recorder(
    ctx: &mut PackageStartContext<'_, Keel>,
) -> Result<(), PackageStartError> {
    let shared = ctx.shared();
    let recorder = ctx.take_data_recorder_buffer();
    shared.trace.with_lock(ctx.effects(), |domain| {
        domain.trace.attach_recorder(recorder)?;
        if domain.trace.frozen() {
            shared.trace_frozen.set();
        } else {
            shared.trace_frozen.clear();
        }
        Ok(())
    })
}

pub(crate) fn start_package(
    ctx: &mut PackageStartContext<'_, Keel>,
    tokens: KeelStartTokens,
) -> Result<(), PackageStartError> {
    check_capabilities(ctx.firmware())?;
    attach_startup_recorder(ctx)?;

    ctx.spawn_worker::<Worker, 3584>(vescpkg_rs::thread_name!("Keel"), tokens.worker)?;
    ctx.register_extension::<bms_guard::ExtKeelBms>(vescpkg_rs::extension_name!("ext-keel-bms"))?;
    Ok(())
}
