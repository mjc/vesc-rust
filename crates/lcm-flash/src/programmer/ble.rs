//! BLE OTA updater via the `lcm-bridge` VESC package running on the ESC.

use anyhow::{Context, Result, bail, ensure};
use lcm_protocol::recovery::{BENCH_REBOOT_FRAME, ImageVersion, PAGE_SIZE, SlotId, Slots};
use std::{
    thread,
    time::{Duration, Instant},
};
use vesc_protocol::LeReader;
use vescpkg_client::{DeviceTarget, VescSession, open_vesc_session};

const CMD_SEND_RAW: u8 = 0x02;
const CMD_OTA_BEGIN: u8 = 0x10;
const CMD_OTA_PAGE: u8 = 0x11;
const CMD_OTA_ARM: u8 = 0x12;
const CMD_OTA_STATUS: u8 = 0x13;

const OTA_STATE_ARMED: u8 = 2;
const OTA_STATE_SENDING: u8 = 3;
const OTA_STATE_DONE: u8 = 4;
const OTA_STATE_ERROR: u8 = 5;

fn exchange(session: &mut VescSession, payload: &[u8]) -> Result<Vec<u8>> {
    session
        .app_data_exchange_with_timeout(payload, Duration::from_secs(3))
        .map_err(|err| anyhow::anyhow!("BLE app-data exchange failed: {err}"))
}

/// Upload one 4 KiB packaged slot to `lcm-bridge` via `target`, arm local UART
/// OTA, optionally trigger a bench reboot, and wait for the loader's `CONFIRM`
/// frame.
///
/// # Errors
///
/// Returns an error if connecting fails, the bridge rejects a command or
/// reports an error, or confirmation times out.
///
/// # Panics
///
/// Does not panic on well-formed bridge replies; status slice lengths are
/// checked before conversion.
pub fn update(
    target: &DeviceTarget,
    slot: SlotId,
    version: ImageVersion,
    images: &Slots,
    trigger_reboot: bool,
) -> Result<()> {
    let slot_bytes = &images[slot.index()];
    eprintln!("Connecting to VESC device {target:?}...");
    let mut session = open_vesc_session(target)
        .map_err(|err| anyhow::anyhow!("connect VESC device {target:?}: {err}"))?;

    // 1. Begin OTA session on VESC bridge
    let mut begin = [0u8; 6];
    begin[0] = CMD_OTA_BEGIN;
    begin[1] = slot.as_u8();
    begin[2..6].copy_from_slice(&version.to_le_bytes());
    let ack = exchange(&mut session, &begin).context("CMD_OTA_BEGIN")?;
    ensure!(
        ack == [CMD_OTA_BEGIN, 0],
        "bridge rejected CMD_OTA_BEGIN: {ack:02x?}"
    );

    // 2. Upload all 32 × 128-byte pages into VESC RAM over BLE
    let (pages, remainder) = slot_bytes.as_chunks::<PAGE_SIZE>();
    ensure!(
        remainder.is_empty(),
        "slot length must be a multiple of {PAGE_SIZE}"
    );
    let total_pages = pages.len();
    for (page, page_bytes) in pages.iter().enumerate() {
        let mut pkt = [0u8; 2 + PAGE_SIZE];
        pkt[0] = CMD_OTA_PAGE;
        pkt[1] = u8::try_from(page)?;
        pkt[2..].copy_from_slice(page_bytes);
        let ack = exchange(&mut session, &pkt).with_context(|| format!("CMD_OTA_PAGE {page}"))?;
        ensure!(
            ack == [CMD_OTA_PAGE, pkt[1]],
            "bridge rejected page {page}: {ack:02x?}"
        );
        if (page + 1).is_multiple_of(8) || page + 1 == total_pages {
            eprintln!("Uploaded {}/{total_pages} pages to VESC RAM...", page + 1);
        }
    }

    // 3. Arm local UART OTA with full-slot CRC-16 check
    let crc = lcm_protocol::crc(slot_bytes).to_be_bytes();
    let ack = exchange(&mut session, &[CMD_OTA_ARM, crc[0], crc[1]]).context("CMD_OTA_ARM")?;
    ensure!(
        ack == [CMD_OTA_ARM, 0],
        "bridge rejected CMD_OTA_ARM: {ack:02x?}"
    );
    eprintln!(
        "Armed VESC bridge for slot {} version {} (CRC-16 {}).",
        slot.as_u8(),
        version.get(),
        hex::encode(crc)
    );

    // 4. Trigger bench-ota app reboot into loader (only until loader starts polling!)
    if trigger_reboot {
        send_reboot_trigger(&mut session);
        eprintln!("Sent bench-ota reboot trigger to LCM over UART.");
        thread::sleep(Duration::from_millis(350));
    }

    // 5. Poll OTA status until CONFIRM arrives
    wait_for_confirm(&mut session, slot, version, trigger_reboot)
}

fn send_reboot_trigger(session: &mut VescSession) {
    let mut raw = [0u8; 1 + BENCH_REBOOT_FRAME.len()];
    raw[0] = CMD_SEND_RAW;
    raw[1..].copy_from_slice(&BENCH_REBOOT_FRAME);
    let _ = exchange(session, &raw);
}

fn wait_for_confirm(
    session: &mut VescSession,
    slot: SlotId,
    version: ImageVersion,
    trigger_reboot: bool,
) -> Result<()> {
    let start = Instant::now();
    let deadline = Duration::from_secs(20);
    let mut last_printed = (0xffu8, 0xffu8, 0xffu8);
    let mut reboot_attempts = 1u8;
    while start.elapsed() < deadline {
        let status = exchange(session, &[CMD_OTA_STATUS]).context("CMD_OTA_STATUS")?;
        ensure!(
            status.len() == 14 && status[0] == CMD_OTA_STATUS,
            "unexpected CMD_OTA_STATUS reply: {status:02x?}"
        );
        let state = status[1];
        let confirm_slot = status[2];
        let pages_sent = status[3];
        let req_slot = status[4];
        let req_page = status[5];
        let mut reader = LeReader::new(&status[6..]);
        let req_ver = reader
            .read_u32()
            .ok()
            .context("truncated CMD_OTA_STATUS req_ver")?;
        let confirm_ver = reader
            .read_u32()
            .ok()
            .context("truncated CMD_OTA_STATUS confirm_ver")?;
        if (state, pages_sent, req_page) != last_printed {
            eprintln!(
                "OTA state={state} pages_sent={pages_sent} last_req=(slot={req_slot}, page={req_page}, ver={req_ver}) confirm_ver={confirm_ver}"
            );
            last_printed = (state, pages_sent, req_page);
        }
        // If still armed with 0 pages sent, retry the reboot frame (in case the first missed the 25 ms RX window).
        if trigger_reboot && state == OTA_STATE_ARMED && pages_sent == 0 && reboot_attempts < 6 {
            send_reboot_trigger(session);
            reboot_attempts += 1;
            eprintln!("Retried bench-ota reboot trigger ({reboot_attempts}/6)...");
        }
        match state {
            OTA_STATE_DONE => {
                ensure!(
                    confirm_slot == slot.as_u8() && confirm_ver == version.get(),
                    "loader confirmed slot {confirm_slot} version {confirm_ver}, expected slot {} version {}",
                    slot.as_u8(),
                    version.get()
                );
                println!(
                    "BLE OTA complete! Loader committed slot {} version {} ({pages_sent} pages sent) and sent verified CONFIRM.",
                    slot.as_u8(),
                    version.get()
                );
                return Ok(());
            }
            OTA_STATE_ERROR => {
                bail!(
                    "bridge reported OTA error (expected slot {} v{}; loader requested slot {req_slot} page {req_page} current_ver={req_ver})",
                    slot.as_u8(),
                    version.get()
                );
            }
            OTA_STATE_ARMED | OTA_STATE_SENDING => {
                thread::sleep(Duration::from_millis(150));
            }
            other => bail!("unexpected bridge OTA state {other}"),
        }
    }
    bail!("timed out waiting for LCM loader CONFIRM over BLE")
}
