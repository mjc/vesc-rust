//! Layer 2 example: shared runtime state, periodic [`Worker`], and typed
//! [`vescpkg_rs::VescMessage`] wire codecs.
//!
//! The control worker is the only writer of the status snapshot and the
//! app-data handler is the only writer of the command snapshot. Each side
//! publishes through its own single-writer [`Seqlock`], so the periodic loop and
//! host commands never block one another.

#![no_std]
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

#[cfg(test)]
extern crate std;

use core::time::Duration;

use vescpkg_rs::prelude::*;
use vescpkg_rs::{AppDataReplyBuffer, Seqlock, WriterPerm};

/// Command byte that updates the requested setpoint (`[1, lo, hi]`).
pub const SETPOINT_COMMAND: u8 = 1;
/// Command byte that reads the shared worker state (`[2]`).
pub const STATUS_COMMAND: u8 = 2;
/// Command byte that updates the worker period in milliseconds (`[3, ms]`).
pub const PERIOD_COMMAND: u8 = 3;
/// Wire size of [`ControlLoopStatus`] in bytes.
pub const STATUS_BYTES: usize = ControlLoopStatus::WIRE_LEN;

/// Owned status returned by the worker example's app-data protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq, vescpkg_rs::VescMessage, vescpkg_rs::SeqlockField)]
#[vesc_message(id = STATUS_COMMAND, endian = "le")]
pub struct ControlLoopStatus {
    setpoint: i16,
    sampled_input: i16,
    output: i16,
    tick_count: u32,
}

impl ControlLoopStatus {
    /// Construct a status payload from its typed fields.
    #[must_use]
    pub const fn new(setpoint: i16, sampled_input: i16, output: i16, tick_count: u32) -> Self {
        Self {
            setpoint,
            sampled_input,
            output,
            tick_count,
        }
    }

    /// Return the requested setpoint.
    #[must_use]
    pub const fn setpoint(self) -> i16 {
        self.setpoint
    }

    /// Return the synthetic sampled input.
    #[must_use]
    pub const fn sampled_input(self) -> i16 {
        self.sampled_input
    }

    /// Return the computed, non-actuating output.
    #[must_use]
    pub const fn output(self) -> i16 {
        self.output
    }

    /// Return the number of completed loop ticks.
    #[must_use]
    pub const fn tick_count(self) -> u32 {
        self.tick_count
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, vescpkg_rs::VescMessage)]
#[vesc_message(id = SETPOINT_COMMAND, endian = "le")]
struct SetpointRequest {
    setpoint: i16,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, vescpkg_rs::VescMessage)]
#[vesc_message(id = SETPOINT_COMMAND)]
struct SetpointAck {
    status: u8,
}

/// Encode a setpoint command for host tests or callers (`[1, lo, hi]`).
#[must_use]
pub const fn encode_setpoint_command(setpoint: i16) -> [u8; 3] {
    let [lo, hi] = setpoint.to_le_bytes();
    [SETPOINT_COMMAND, lo, hi]
}

/// Encode a status request (`[2]`).
#[must_use]
pub const fn encode_status_command() -> [u8; 1] {
    [STATUS_COMMAND]
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, vescpkg_rs::SeqlockField)]
struct PeriodMs(u8);

impl PeriodMs {
    fn decode(packet: &[u8]) -> Option<Self> {
        match packet {
            [PERIOD_COMMAND, ms @ 10..=250] => Some(Self(*ms)),
            _ => None,
        }
    }
}

/// Host-written loop settings, published to the control worker.
#[derive(Debug, Clone, Copy, PartialEq, Eq, vescpkg_rs::SeqlockField)]
struct ControlCommand {
    period: PeriodMs,
    setpoint: i16,
}

impl Default for ControlCommand {
    fn default() -> Self {
        Self {
            period: PeriodMs(33),
            setpoint: 0,
        }
    }
}

/// Seqlock tag for the host command snapshot; its writer stays with the app-data handler.
pub struct CommandTag;

/// Seqlock tag for the loop status snapshot; its writer seeds the control worker.
pub struct StatusTag;

/// Lock-free state shared by the control worker and app-data commands.
pub struct ControlLoopShared {
    command: Seqlock<ControlCommand, CommandTag>,
    status: Seqlock<ControlLoopStatus, StatusTag>,
}

/// Control-loop state owned by the worker; only that worker mutates it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ControlLoopState {
    setpoint: i16,
    sampled_input: i16,
    output: i16,
    tick_count: u32,
}

impl Default for ControlLoopState {
    fn default() -> Self {
        Self::new()
    }
}

impl ControlLoopState {
    /// Create an idle, no-actuation control state.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            setpoint: 0,
            sampled_input: 0,
            output: 0,
            tick_count: 0,
        }
    }

    /// Return the requested setpoint.
    #[must_use]
    pub const fn setpoint(self) -> i16 {
        self.setpoint
    }

    /// Return the synthetic sampled input.
    #[must_use]
    pub const fn sampled_input(self) -> i16 {
        self.sampled_input
    }

    /// Return the computed, non-actuating control output.
    #[must_use]
    pub const fn output(self) -> i16 {
        self.output
    }

    /// Return the number of completed loop ticks.
    #[must_use]
    pub const fn tick_count(self) -> u32 {
        self.tick_count
    }

    /// Replace the requested setpoint without touching the sampled input.
    pub const fn set_setpoint(&mut self, setpoint: i16) {
        self.setpoint = setpoint;
    }

    /// Return this state as the wire status payload.
    #[must_use]
    pub const fn status(self) -> ControlLoopStatus {
        ControlLoopStatus::new(
            self.setpoint,
            self.sampled_input,
            self.output,
            self.tick_count,
        )
    }

    /// Advance one deliberately simple proportional step.
    pub fn tick(&mut self) {
        let error = i32::from(self.setpoint).saturating_sub(i32::from(self.sampled_input));
        self.sampled_input = self.sampled_input.saturating_add(saturating_i16(error / 2));
        self.output = saturating_i16(error);
        self.tick_count = self.tick_count.wrapping_add(1);
    }
}

fn saturating_i16(value: i32) -> i16 {
    i16::try_from(value).unwrap_or(if value.is_negative() {
        i16::MIN
    } else {
        i16::MAX
    })
}

/// Bounded worker that advances one non-actuating control-loop tick at a time.
pub struct ControlLoopWorker {
    state: ControlLoopState,
    command: ControlCommand,
    status: WriterPerm<StatusTag>,
}

impl Worker<ControlLoopShared> for ControlLoopWorker {
    type Seed = WriterPerm<StatusTag>;

    fn start(
        shared: &ControlLoopShared,
        status: Self::Seed,
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Option<Self> {
        Some(Self {
            state: ControlLoopState::new(),
            command: shared.command.read().unwrap_or_default(),
            status,
        })
    }

    fn step(
        &mut self,
        shared: &ControlLoopShared,
        _fw: &Firmware,
        io: &mut FirmwareEffects,
    ) -> Option<Duration> {
        self.command = shared.command.read().unwrap_or(self.command);
        self.state.set_setpoint(self.command.setpoint);
        self.state.tick();
        shared.status.write(&mut self.status, self.state.status());
        #[cfg(feature = "log-output")]
        {
            let mut log = vescpkg_rs::FirmwareLog::<24>::new();
            log.write_bytes(b"output=");
            log.write_i32(i32::from(self.state.output()));
            let _ = log.flush(io);
        }
        #[cfg(not(feature = "log-output"))]
        let _ = io;
        Some(Duration::from_millis(u64::from(self.command.period.0)))
    }
}

/// Bounded auxiliary worker demonstrating multiple threads sharing one state.
#[cfg(feature = "multi-worker")]
pub struct ControlLoopAuxWorker {
    ticks: u32,
}

#[cfg(feature = "multi-worker")]
impl ControlLoopAuxWorker {
    /// Return the number of completed auxiliary worker ticks.
    #[must_use]
    pub const fn ticks(&self) -> u32 {
        self.ticks
    }
}

#[cfg(feature = "multi-worker")]
impl Worker<ControlLoopShared> for ControlLoopAuxWorker {
    type Seed = ();

    fn start(
        _shared: &ControlLoopShared,
        (): (),
        fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Option<Self> {
        if let Ok(priority) = vescpkg_rs::ThreadPriority::try_new(-1) {
            let _ = fw.threads().set_priority(priority);
        }
        Some(Self { ticks: 0 })
    }

    fn step(
        &mut self,
        _shared: &ControlLoopShared,
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Option<Duration> {
        self.ticks = self.ticks.wrapping_add(1);
        Some(Duration::from_millis(100))
    }
}

/// Host command handler: the only writer of the command snapshot.
pub struct ControlLoopAppData {
    command: ControlCommand,
    command_perm: WriterPerm<CommandTag>,
}

impl ControlLoopAppData {
    fn handle_command(
        &mut self,
        shared: &ControlLoopShared,
        packet: &[u8],
        response: &mut [u8],
    ) -> Option<usize> {
        let &command = packet.first()?;
        match command {
            PERIOD_COMMAND => {
                if packet.len() != 2 {
                    return None;
                }
                let ack = response.get_mut(..2)?;
                let accepted = PeriodMs::decode(packet);
                if let Some(period) = accepted {
                    self.command.period = period;
                    shared.command.write(&mut self.command_perm, self.command);
                }
                ack.copy_from_slice(&[PERIOD_COMMAND, accepted.map_or(0, |period| period.0)]);
                Some(2)
            }
            SETPOINT_COMMAND => {
                let request = SetpointRequest::decode(packet)?;
                let written = SetpointAck { status: 0 }.encode(response)?;
                self.command.setpoint = request.setpoint;
                shared.command.write(&mut self.command_perm, self.command);
                Some(written)
            }
            STATUS_COMMAND => {
                if packet.len() != 1 {
                    return None;
                }
                shared.status.read()?.encode(response)
            }
            _ => None,
        }
    }
}

impl AppDataHandler<ControlLoopShared> for ControlLoopAppData {
    fn handle(
        &mut self,
        shared: &ControlLoopShared,
        packet: AppDataPacket<'_>,
        reply: &mut AppDataReply<'_>,
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) {
        let mut bytes = [0_u8; STATUS_BYTES];
        let Some(response_len) = self.handle_command(shared, packet.as_bytes(), &mut bytes) else {
            return;
        };
        let Some(response) = bytes.get(..response_len) else {
            return;
        };
        let _ = reply.write_bytes(response);
    }
}

/// VESC package entrypoint for the worker example.
pub struct ControlLoopPackage;

impl VescPackage for ControlLoopPackage {
    type Shared = ControlLoopShared;
    type Imu = ();
    type AppData = ControlLoopAppData;
    type AppDataReply = AppDataReplyBuffer<STATUS_BYTES>;
    type CustomConfig = ();
    type StartTokens = WriterPerm<StatusTag>;

    fn init_payload(
        payload: &mut PayloadInit<'_, Self>,
        _fw: &Firmware,
        _io: &mut FirmwareEffects,
    ) -> Result<Self::StartTokens, PackageStartError> {
        let command = ControlCommand::default();
        let (command_lock, command_perm) = Seqlock::new_pair(command);
        let (status_lock, status_perm) = Seqlock::new_pair(ControlLoopStatus::new(0, 0, 0, 0));
        payload.write_shared(ControlLoopShared {
            command: command_lock,
            status: status_lock,
        });
        payload.write_app_data(ControlLoopAppData {
            command,
            command_perm,
        });
        Ok(status_perm)
    }

    fn start(
        ctx: &mut PackageStartContext<'_, Self>,
        status: Self::StartTokens,
    ) -> Result<(), PackageStartError> {
        const STACK_BYTES: usize = 1_024;
        ctx.spawn_worker::<ControlLoopWorker, STACK_BYTES>(
            vescpkg_rs::thread_name!("Control Loop"),
            status,
        )?;
        #[cfg(feature = "multi-worker")]
        ctx.spawn_worker::<ControlLoopAuxWorker, STACK_BYTES>(
            vescpkg_rs::thread_name!("Control Aux"),
            (),
        )?;
        Ok(())
    }
}

vescpkg_rs::vesc_package!(ControlLoopPackage, library);

#[cfg(test)]
mod tests {
    use super::{
        ControlLoopPackage, ControlLoopState, ControlLoopStatus, ControlLoopWorker,
        SETPOINT_COMMAND, STATUS_BYTES, STATUS_COMMAND, StatusTag, encode_setpoint_command,
        encode_status_command,
    };
    use core::time::Duration;
    use vescpkg_rs::PackageStopDisposition;
    use vescpkg_rs::sync::{Seqlock, WriterPerm};
    use vescpkg_rs::test_support::{FirmwareTest, TestPackage};

    fn status_seed() -> WriterPerm<StatusTag> {
        // The harness worker publishes through the package's own status lock;
        // the seed only supplies the zero-sized writer capability.
        Seqlock::<ControlLoopStatus, StatusTag>::new_pair(ControlLoopStatus::new(0, 0, 0, 0)).1
    }

    #[test]
    fn period_command_validates_before_changing_the_worker_schedule() {
        let fw = FirmwareTest::new();
        let pkg = TestPackage::<ControlLoopPackage>::start(&fw).unwrap();
        {
            let mut worker = pkg
                .spawn_worker_harness::<ControlLoopWorker>(status_seed())
                .unwrap();
            for ms in [10, 250, 33] {
                let reply = pkg.dispatch_app_data(&[3, ms]).unwrap();
                assert_eq!(reply.as_bytes(), Some(&[3, ms][..]));
                for invalid in [9, 251] {
                    assert_eq!(
                        pkg.dispatch_app_data(&[3, invalid]).unwrap().as_bytes(),
                        Some(&[3, 0][..])
                    );
                    assert_eq!(worker.step(), Some(Duration::from_millis(u64::from(ms))));
                }
                for bad in [&[3][..], &[3, ms, 1]] {
                    assert_eq!(pkg.dispatch_app_data(bad).unwrap().as_bytes(), None);
                    assert_eq!(worker.step(), Some(Duration::from_millis(u64::from(ms))));
                }
            }
            #[cfg(feature = "log-output")]
            {
                let mut line = [0; 32];
                let len = fw.copy_last_log(&mut line);
                assert_eq!(&line[..len], b"output=0");
            }
        }
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }

    #[test]
    fn control_step_moves_sample_and_reports_error_output() {
        let mut state = ControlLoopState::new();
        state.set_setpoint(100);
        state.tick();

        assert_eq!(state.sampled_input(), 50);
        assert_eq!(state.output(), 100);
        assert_eq!(state.tick_count(), 1);
    }

    #[test]
    fn control_step_saturates_extreme_errors() {
        let mut state = ControlLoopState {
            setpoint: i16::MAX,
            sampled_input: i16::MIN,
            ..ControlLoopState::new()
        };
        state.tick();
        assert_eq!(state.output(), i16::MAX);

        state.setpoint = i16::MIN;
        state.sampled_input = i16::MAX;
        state.tick();
        assert_eq!(state.output(), i16::MIN);
    }

    #[test]
    fn command_decoder_rejects_malformed_requests() {
        let fw = FirmwareTest::new();
        let pkg = TestPackage::<ControlLoopPackage>::start(&fw).expect("start");
        let packets: [&[u8]; 3] = [&[1, 1], &[99], &[]];
        for packet in packets {
            let reply = pkg.dispatch_app_data(packet).expect("registered callback");
            assert_eq!(reply.as_bytes(), None);
        }
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }

    #[test]
    fn status_decoder_rejects_wrong_command_and_length() {
        assert_eq!(ControlLoopStatus::decode(&[STATUS_COMMAND]), None);
        let mut response = [0_u8; STATUS_BYTES];
        response[0] = SETPOINT_COMMAND;
        assert_eq!(ControlLoopStatus::decode(&response), None);
    }

    #[test]
    fn derived_status_round_trips_wire_bytes() {
        let status = ControlLoopStatus::new(-100, 50, -150, 42);
        let wire = status.to_wire_bytes();
        assert_eq!(ControlLoopStatus::decode(&wire), Some(status));
    }

    #[test]
    fn package_start_installs_the_shared_state_on_host() {
        let firmware = FirmwareTest::new();
        let package = TestPackage::<ControlLoopPackage>::start(&firmware)
            .expect("start control-loop package");

        let reply = package
            .dispatch_app_data(&encode_setpoint_command(120))
            .expect("dispatch setpoint");
        assert_eq!(reply.as_bytes(), Some(&[SETPOINT_COMMAND, 0][..]));
        assert_eq!(
            package
                .shared()
                .command
                .read()
                .map(|command| command.setpoint),
            Some(120)
        );
        assert_eq!(package.stop(), PackageStopDisposition::Drop);
    }

    #[test]
    fn firmware_test_dispatches_registered_command_and_advances_worker() {
        let fw = FirmwareTest::new();
        let pkg = TestPackage::<ControlLoopPackage>::start(&fw).expect("start");
        {
            let mut worker = pkg
                .spawn_worker_harness::<ControlLoopWorker>(status_seed())
                .expect("control worker");

            let command = encode_setpoint_command(100);
            let reply = pkg
                .dispatch_app_data(&command)
                .expect("registered callback");
            assert_eq!(reply.as_bytes(), Some(&[SETPOINT_COMMAND, 0][..]));

            fw.advance_us(33_000);
            assert_eq!(worker.step(), Some(Duration::from_millis(33)));

            let reply = pkg
                .dispatch_app_data(&encode_status_command())
                .expect("registered callback");
            let status = ControlLoopStatus::decode(reply.as_bytes().expect("status reply"))
                .expect("decode status");
            assert_eq!(status.setpoint(), 100);
            assert_eq!(status.sampled_input(), 50);
            assert_eq!(status.output(), 100);
            assert_eq!(status.tick_count(), 1);
        }
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }

    #[cfg(feature = "multi-worker")]
    #[test]
    fn firmware_test_runs_two_workers_on_shared_state_and_dispatches_commands() {
        let fw = FirmwareTest::new();
        let pkg = TestPackage::<ControlLoopPackage>::start(&fw).expect("start");
        {
            let mut worker = pkg
                .spawn_worker_harness::<ControlLoopWorker>(status_seed())
                .expect("control worker");
            let mut aux_worker = pkg
                .spawn_worker_harness::<super::ControlLoopAuxWorker>(())
                .expect("auxiliary worker");

            let reply = pkg
                .dispatch_app_data(&encode_setpoint_command(100))
                .expect("dispatch setpoint");
            assert_eq!(reply.as_bytes(), Some(&[SETPOINT_COMMAND, 0][..]));

            assert_eq!(worker.step(), Some(Duration::from_millis(33)));
            assert_eq!(aux_worker.step(), Some(Duration::from_millis(100)));
            assert_eq!(aux_worker.step(), Some(Duration::from_millis(100)));
            assert_eq!(aux_worker.inner().ticks(), 2);

            let reply = pkg
                .dispatch_app_data(&encode_status_command())
                .expect("dispatch status");
            let status = ControlLoopStatus::decode(reply.as_bytes().expect("status reply"))
                .expect("decode status");
            assert_eq!(status.setpoint(), 100);
            assert_eq!(status.sampled_input(), 50);
            assert_eq!(status.output(), 100);
            assert_eq!(status.tick_count(), 1);
        }
        assert_eq!(pkg.stop(), PackageStopDisposition::Drop);
    }
}
