use crate::control::ControlState;
use crate::session::{Diagnostics, Job, Output, Session};
use crate::{
    KeelShared, SystemInstant, bms_guard, config_store, feedback, leds, rt_plot, terminal_cmd,
};
use keel_core::lifecycle::{Decision, Rolling, Stop};
use vescpkg_rs::{Firmware, FirmwareEffects, FirmwareThreads, Ratio, Speed};

struct Acquisition {
    job: Option<Job>,
    dt: vescpkg_rs::VescSeconds,
    fault: vescpkg_rs::FirmwareFault,
}

struct Solution<'a> {
    job: &'a Job,
    decision: Decision,
    elapsed: vescpkg_rs::VescSeconds,
    diagnostics: Diagnostics,
}

pub(crate) struct Worker {
    pub(crate) generation: u32,
    pub(crate) last: u32,
    pub(crate) last_bms_seq: u32,
    pub(crate) rolling: Option<Rolling>,
    pub(crate) haptic: feedback::HapticFeedback,
    pub(crate) monitors: Option<feedback::RuntimeMonitors>,
    pub(crate) shutdown_guard: Option<vescpkg_rs::ShutdownInhibit>,
    pub(crate) loop_timing: vescpkg_rs::FixedRateLoopTiming,
    pub(crate) bms: bms_guard::BmsGuard,
    pub(crate) plot: rt_plot::RtPlot,
    pub(crate) leds: leds::StatusLeds,
    pub(crate) battery_fraction: Ratio,
    pub(crate) terminal:
        Option<vescpkg_rs::StatefulTerminalRegistration<crate::Keel, terminal_cmd::KeelTerminal>>,
    pub(crate) live_output: Option<vescpkg_rs::FirmwareMotorOutput>,
    pub(crate) firmware: Option<Firmware>,
    pub(crate) imu_signal: Option<vescpkg_rs::FallibleArc<vescpkg_rs::FirmwareSemaphore>>,
    pub(crate) session_perm: Option<vescpkg_rs::OwnerPerm<crate::channels::WorkerSessionTag>>,
    pub(crate) mirrors: Option<crate::channels::MirrorWriters>,
}

impl Default for Worker {
    fn default() -> Self {
        Self {
            generation: 0,
            last: 0,
            last_bms_seq: 0,
            rolling: None,
            haptic: feedback::HapticFeedback::new(),
            monitors: None,
            shutdown_guard: None,
            loop_timing: feedback::worker_loop_timing(),
            bms: bms_guard::BmsGuard::new(),
            plot: rt_plot::RtPlot::new(),
            leds: leds::StatusLeds::new(),
            battery_fraction: Ratio::ZERO,
            terminal: None,
            live_output: None,
            firmware: None,
            imu_signal: None,
            session_perm: None,
            mirrors: None,
        }
    }
}

impl Worker {
    pub(crate) fn take(
        &mut self,
        state: &mut Session,
        time: SystemInstant,
        motor: &impl Output,
    ) -> Option<Job> {
        state.watchdog_at(time, motor);
        let sample = state.sample_after(self.last)?;
        let reading = sample.value;
        let skipped = sample.missed;
        self.last = sample.sequence;
        // Drain the slot without giving a sample from a previous session a
        // new mode or new limits. The next publication is consecutive.
        if reading.config_generation != state.generation {
            return None;
        }
        state.timing.take(time, reading.frame.acquired, skipped);
        state.transient_timing_faults = match (skipped, state.control) {
            (0, _) | (_, ControlState::Disarmed { .. }) => 0,
            (1..=2, ControlState::Driving { .. }) => state
                .transient_timing_faults
                .saturating_add(u8::try_from(skipped).unwrap_or(u8::MAX)),
            (
                _,
                ControlState::ArmedIdle { .. }
                | ControlState::Driving { .. }
                | ControlState::Braking { .. },
            ) => 3,
        };
        if state.transient_timing_faults > 2 {
            state.timing.stop = keel_protocol::TimingStopCause::Skipped;
            state.lifecycle_stop(Stop::Timing, motor);
            return None;
        }
        if reading.frame.pads == crate::Pads::Released && state.control.has_live_output() {
            if let Some(sample) = state.bms_sample.take() {
                self.bms.record_sample(sample, time);
            }
            state.bms_brake_inhibited = self.bms.refresh(time).inhibits_braking();
        }
        if let ControlState::Braking { mode, brake } = state.control {
            state.refresh_rundown(mode, brake, &reading, time, motor);
            return None;
        }
        Some(Job {
            frame: reading.frame,
            generation: reading.config_generation,
            count: sample.sequence,
            mode: state.armed_mode(),
            settings: state.settings,
            margin: reading.margin,
            speed: reading.frame.sample.speed,
            duty: reading.duty,
            motor_temp: reading.motor_temp,
            fet_temp: reading.fet_temp,
        })
    }

    pub(crate) fn solve(&mut self, job: &Job, time: SystemInstant) -> Decision {
        if self.generation != job.generation {
            self.rolling = None;
            self.generation = job.generation;
        }
        // Firmware reports rotor travel relative to the pitching deck.
        // The callback keeps the raw wheel speed for its independent trip.
        let mut frame = job.frame;
        frame.sample.speed = Speed::from_meters_per_second(
            frame.sample.speed.as_meters_per_second()
                + job.settings.board().radius_m() * frame.sample.rate.as_radians_per_second(),
        );
        // Preview follows the same mount and release sequence. Session::finish
        // discards its output, and arming starts a new generation above.
        self.rolling
            .get_or_insert_with(|| Rolling::with_params(job.settings.board()))
            .tick(frame, time, job.margin)
    }

    fn acquire(&mut self, session: &mut Session, fw: Firmware) -> Option<Acquisition> {
        let last = self.last;
        let job = self.take(session, fw.clock().now(), &fw.motor());
        // Count each acquisition once, even if a callback fault invalidated the job.
        let reading = session.reading().filter(|_| last != self.last)?;
        Some(Acquisition {
            job,
            dt: reading.frame.sample.dt,
            fault: reading.firmware_fault,
        })
    }

    fn decide<'a>(&mut self, job: &'a Job, fw: Firmware) -> Solution<'a> {
        let start = fw.clock().high_res_now();
        let decision = self.solve(job, fw.clock().now());
        Solution {
            job,
            decision,
            elapsed: fw.clock().high_res_elapsed_since(start),
            diagnostics: self.diagnostics(job),
        }
    }

    fn process_job(&mut self, shared: &KeelShared, fw: Firmware, io: &mut FirmwareEffects) {
        let Some(mut perm) = self.session_perm.take() else {
            return;
        };
        let Some(mut mirrors) = self.mirrors.take() else {
            self.session_perm = Some(perm);
            return;
        };
        let bms_before = shared.latest_bms_sample();
        let sample = shared
            .session
            .with_mut(&mut perm, |session| {
                let acks = shared.ingest_panel_updates(session, &fw.motor());
                shared.sync_from_imu(session, io);
                let mut bms_seq_seen = None;
                if let Some(env) = bms_before
                    && env.seq != self.last_bms_seq
                {
                    session.bms_sample = Some(env.sample);
                    bms_seq_seen = Some(env.seq);
                }
                let acquired = self.acquire(session, fw);
                if let Some(seq) = bms_seq_seen
                    && session.bms_sample.is_none()
                {
                    self.last_bms_seq = seq;
                }
                if !session.trace_actions.is_empty() {
                    shared.try_drain_trace_events(session, io);
                }
                shared.sync_mirrors(session, &mut mirrors, acks);
                acquired
            })
            .flatten();
        let Some(sample) = sample else {
            self.session_perm = Some(perm);
            self.mirrors = Some(mirrors);
            return;
        };
        let stamp = fw.clock().now();
        let monitors = self.monitors.get_or_insert_with(|| {
            feedback::RuntimeMonitors::new(stamp, fw.settings().imu_sample_rate())
        });
        monitors.observe_fault(sample.fault, stamp);
        monitors.observe_sample(stamp, sample.dt);
        let observed_hz =
            vesc_protocol::buffer::saturating_trunc_f32_to_u32(monitors.observed_hz());
        let active_fault = monitors.active_fault_code();
        let events = u32::try_from(monitors.fault_record_count()).unwrap_or(u32::MAX);

        let solution = sample.job.as_ref().map(|job| self.decide(job, fw));
        let bms_after = shared.latest_bms_sample();
        self.live_output = shared
            .session
            .with_mut(&mut perm, |session| {
                // Consume any panel update or IMU trip published during `decide` before issuing output.
                let acks = shared.ingest_panel_updates(session, &fw.motor());
                shared.sync_from_imu(session, io);
                if let Some(env) = bms_after
                    && env.seq != self.last_bms_seq
                {
                    session.bms_sample = Some(env.sample);
                }
                if let Some(solution) = solution {
                    session.finish(
                        solution.job,
                        solution.decision,
                        fw.clock().now(),
                        solution.elapsed,
                        solution.diagnostics,
                        &fw.motor(),
                    );
                }
                if !session.trace_actions.is_empty() {
                    shared.try_drain_trace_events(session, io);
                }
                session.record_worker_metrics(observed_hz, active_fault, events);
                shared.sync_mirrors(session, &mut mirrors, acks);
                session.control.has_live_output().then(|| fw.motor())
            })
            .flatten();
        self.session_perm = Some(perm);
        self.mirrors = Some(mirrors);
    }

    pub(crate) fn diagnostics(&self, job: &Job) -> Diagnostics {
        let mut diagnostics = Diagnostics {
            speed: job.speed,
            duty: job.duty,
            motor_temp: job.motor_temp,
            fet_temp: job.fet_temp,
            margin: job.margin,
            ..Diagnostics::default()
        };
        if let Some(rolling) = &self.rolling {
            diagnostics.equilibrium = rolling.equilibrium_current();
            diagnostics.attitude = rolling.attitude_current();
            diagnostics.pushback = rolling.pushback();
            diagnostics.pitch_target = rolling.pitch_target();
            diagnostics.grade = rolling.estimated_grade();
        }
        diagnostics
    }
}

impl vescpkg_rs::Worker<KeelShared> for Worker {
    type Seed = crate::channels::WorkerSeed;

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn start(
        shared: &KeelShared,
        seed: Self::Seed,
        fw: &Firmware,
        io: &mut FirmwareEffects,
    ) -> Option<Self> {
        let mut self_ = Self::default();
        self_.session_perm = Some(seed.session);
        self_.mirrors = Some(seed.mirrors);
        let loaded = config_store::load_or_calibrate(*fw, io);
        if let (Some(perm), Some(mirrors)) = (self_.session_perm.as_mut(), self_.mirrors.as_mut()) {
            let _ = shared.session.with_mut(perm, |session| {
                session.apply_loaded_settings(loaded);
                shared.sync_mirrors(session, mirrors, crate::channels::PendingAcks::default());
            });
        }
        self_.firmware = Some(*fw);
        self_.monitors = Some(feedback::RuntimeMonitors::new(
            fw.clock().now(),
            fw.settings().imu_sample_rate(),
        ));
        self_.imu_signal = shared
            .imu_signal
            .as_ref()
            .and_then(vescpkg_rs::FallibleArc::try_clone);
        let _ = self_
            .leds
            .open(*fw, vescpkg_rs::stm32::ws2812::OutputPin::B6);
        self_.plot.set_enabled(false);
        self_.terminal = fw
            .terminal()
            .register_stateful::<crate::Keel, terminal_cmd::KeelTerminal>(
                c"keel",
                c"Keel Balance status, config, and plot",
                c"[status|config|plot on|plot off]",
            )
            .ok();
        Some(self_)
    }

    #[cfg_attr(target_arch = "arm", inline(never))]
    fn step(
        &mut self,
        shared: &KeelShared,
        fw: &Firmware,
        io: &mut FirmwareEffects,
    ) -> Option<core::time::Duration> {
        if fw.threads().should_terminate() {
            return None;
        }
        if let Some(sem) = &self.imu_signal
            && !shared.has_pending_sample(self.last)
        {
            let _ = sem.wait_timeout(vescpkg_rs::TickDuration::from_ticks(15));
            if fw.threads().should_terminate() {
                return None;
            }
        }
        self.process_job(shared, *fw, io);
        self.run_services(shared, *fw, io);
        if self.imu_signal.is_some() {
            Some(core::time::Duration::from_micros(100))
        } else {
            Some(feedback::next_worker_sleep(&self.loop_timing))
        }
    }
}

impl Drop for Worker {
    fn drop(&mut self) {
        if let Some(fw) = self.firmware {
            self.haptic.silence(fw.audio());
        }
        if let Some(motor) = self.live_output.take() {
            motor.release();
        }
        self.shutdown_guard = None;
        self.leds.close();
        self.terminal = None;
    }
}
