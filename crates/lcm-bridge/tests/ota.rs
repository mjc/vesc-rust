//! Host command regressions for buffered OTA uploads.

use lcm_bridge::{
    CMD_OTA_ARM, CMD_OTA_BEGIN, CMD_OTA_PAGE, CMD_OTA_STATUS, LcmBridgePackage, OtaState,
};
use lcm_protocol::recovery::{PAGE_SIZE, PAGES_PER_SLOT, SLOT_SIZE};
use vescpkg_rs::testing::FirmwareTest;

#[test]
fn out_of_order_upload_can_repair_a_crc_mismatch_without_restarting() {
    let fw = FirmwareTest::new();
    let package = fw.start_package::<LcmBridgePackage>().unwrap();
    let expect_reply = |packet: &[u8], expected: &[u8]| {
        let reply = package.dispatch_app_data(packet).expect("app data reply");
        assert_eq!(reply.as_bytes(), Some(expected), "command {}", packet[0]);
    };

    let expect_state = |state: OtaState| {
        let status = package.dispatch_app_data(&[CMD_OTA_STATUS]).unwrap();
        let bytes = status.as_bytes().unwrap();
        assert_eq!(bytes.len(), 14);
        assert_eq!(&bytes[..4], &[CMD_OTA_STATUS, state.as_u8(), 1, 0]);
    };

    expect_reply(&[CMD_OTA_BEGIN, 1, 2, 0, 0, 0], &[CMD_OTA_BEGIN, 0]);
    let mut image = [0; SLOT_SIZE];
    let mut packet = [0; 2 + PAGE_SIZE];
    packet[0] = CMD_OTA_PAGE;
    let (pages, remainder) = image.as_chunks_mut::<PAGE_SIZE>();
    assert!(remainder.is_empty());
    for (page, bytes) in pages.iter_mut().enumerate().rev() {
        let index = u8::try_from(page).unwrap();
        bytes.fill(index);
        packet[1] = index;
        packet[2..].copy_from_slice(bytes);
        if page == PAGES_PER_SLOT - 1 {
            packet[2] ^= 1;
        }
        expect_reply(&packet, &[CMD_OTA_PAGE, index]);
    }

    let [crc_hi, crc_lo] = lcm_protocol::crc(&image).to_be_bytes();
    let arm = [CMD_OTA_ARM, crc_hi, crc_lo];
    expect_reply(&arm, &[CMD_OTA_ARM, 3]); // CRC mismatch
    expect_state(OtaState::Loading);

    let last_page = u8::try_from(PAGES_PER_SLOT - 1).unwrap();
    packet[1] = last_page;
    packet[2..].copy_from_slice(&image[SLOT_SIZE - PAGE_SIZE..]);
    expect_reply(&packet, &[CMD_OTA_PAGE, last_page]);
    expect_reply(&arm, &[CMD_OTA_ARM, 0]);

    expect_state(OtaState::Armed);
    assert!(package.stop());
}
