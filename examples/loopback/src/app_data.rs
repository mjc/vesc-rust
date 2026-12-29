use vesc_protocol::ble_loopback::handle_loopback_frame;
use vescpkg_rs::prelude::*;

/// App-data handler for the BLE loopback protocol, registered by the package's
/// declarative `VescPackage::AppData` slot.
pub(crate) struct LoopbackAppData;

impl AppDataHandler<()> for LoopbackAppData {
    fn handle(
        &mut self,
        _shared: &(),
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
        fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) {
        let mut audio_response = [0_u8; vesc_protocol::audio_smoke::BEEP_RESPONSE_BYTES];
        match crate::audio::handle_audio_smoke_command(
            fw.capabilities().audio(),
            packet.as_bytes(),
            &mut audio_response,
        ) {
            Ok(Some(response_len)) => {
                if let Some(response) = audio_response.get(..response_len) {
                    let _ = reply.write_bytes(response);
                }
                return;
            }
            Ok(None) => {}
            Err(_) => return,
        }
        let now_ms = u64::from(fw.clock().now().since_wrap().as_millis());
        if let Ok((bytes, response_len)) = handle_loopback_frame(packet.as_bytes(), now_ms)
            && let Some(response) = bytes.get(..response_len)
        {
            let _ = reply.write_bytes(response);
        }
    }
}
