//! Read-only timing history. Record the same events during disarmed previews so
//! the bench can expose scheduler jitter without requesting motor output.
use super::wire::TimingReply;
use super::{SystemInstant, TickDuration};
use keel_core::lifecycle::Frame;
use keel_protocol::TimingStopCause;
use vesc_protocol::buffer::saturating_trunc_f32_to_u32;

const MAX_CALLBACK_GAP: TickDuration = TickDuration::from_ticks(30);
const MAX_WORKER_GAP: TickDuration = TickDuration::from_ticks(30);
const MAX_CLEAN_AGE: TickDuration = TickDuration::from_ticks(15);
const PERIOD_ERROR_THRESHOLD_US: f32 = 250.0;

#[derive(Default)]
pub(super) struct Timing {
    pub stop: TimingStopCause,
    pub max_callback: vescpkg_rs::VescSeconds,
    max_callback_gap: TickDuration,
    max_period_error_us: u32,
    period_errors: u32,
    max_wait: TickDuration,
    max_age: TickDuration,
    late: u32,
    skipped: u32,
    superseded: u32,
    max_worker_gap: TickDuration,
    worker_gaps: u32,
    callback_gaps: u32,
    min_callback_gap: Option<TickDuration>,
    max_sensor_period_us: u32,
    last_take: Option<SystemInstant>,
}

impl crate::channels::ImuTimingSnapshot {
    pub(crate) fn record_callback(&mut self, elapsed: vescpkg_rs::VescSeconds) {
        if elapsed > self.max_callback {
            self.max_callback = elapsed;
        }
    }

    pub(crate) fn acquire(&mut self, last: SystemInstant, frame: &Frame) {
        let gap = frame.acquired.wrapping_duration_since(last);
        let period_us = frame.sample.dt.as_seconds() * 1e6;
        let gap_us = gap.as_micros();
        let error = (period_us - f32::from(u16::try_from(gap_us).unwrap_or(u16::MAX))).abs();
        self.max_callback_gap = self.max_callback_gap.max(gap);
        let min_gap = if self.has_min_callback_gap {
            self.min_callback_gap.min(gap)
        } else {
            gap
        };
        self.min_callback_gap = min_gap;
        self.has_min_callback_gap = true;
        self.max_sensor_period_us = self
            .max_sensor_period_us
            .max(saturating_trunc_f32_to_u32(period_us));
        self.max_period_error_us = self
            .max_period_error_us
            .max(saturating_trunc_f32_to_u32(error));
        self.period_errors = self
            .period_errors
            .saturating_add(u32::from(error > PERIOD_ERROR_THRESHOLD_US));
        self.callback_gaps = self
            .callback_gaps
            .saturating_add(u32::from(gap > MAX_CALLBACK_GAP));
    }
}

impl Timing {
    #[cfg(test)]
    pub fn record_callback(&mut self, elapsed: vescpkg_rs::VescSeconds) {
        if elapsed > self.max_callback {
            self.max_callback = elapsed;
        }
    }

    pub fn merge_callback(&mut self, cb: &crate::channels::ImuTimingSnapshot) {
        self.max_callback = cb.max_callback;
        self.max_callback_gap = cb.max_callback_gap;
        self.max_period_error_us = cb.max_period_error_us;
        self.period_errors = cb.period_errors;
        self.callback_gaps = cb.callback_gaps;
        self.min_callback_gap = cb.has_min_callback_gap.then_some(cb.min_callback_gap);
        self.max_sensor_period_us = cb.max_sensor_period_us;
    }

    #[cfg(test)]
    pub fn acquire(&mut self, last: SystemInstant, frame: &Frame) {
        let gap = frame.acquired.wrapping_duration_since(last);
        let period_us = frame.sample.dt.as_seconds() * 1e6;
        // This includes dispatch jitter and 100 us timestamp quantization.
        // Keep the 250 us threshold as a diagnostic, never a stop condition.
        let gap_us = gap.as_micros();
        let error = (period_us - f32::from(u16::try_from(gap_us).unwrap_or(u16::MAX))).abs();
        self.max_callback_gap = self.max_callback_gap.max(gap);
        self.min_callback_gap = Some(self.min_callback_gap.unwrap_or(gap).min(gap));
        self.max_sensor_period_us = self
            .max_sensor_period_us
            .max(saturating_trunc_f32_to_u32(period_us));
        self.max_period_error_us = self
            .max_period_error_us
            .max(saturating_trunc_f32_to_u32(error));
        self.period_errors = self
            .period_errors
            .saturating_add(u32::from(error > PERIOD_ERROR_THRESHOLD_US));
        self.callback_gaps = self
            .callback_gaps
            .saturating_add(u32::from(gap > MAX_CALLBACK_GAP));
    }

    pub fn take(&mut self, now: SystemInstant, acquired: SystemInstant, skipped: u32) {
        self.skipped = self.skipped.saturating_add(skipped);
        self.max_wait = self.max_wait.max(now.wrapping_duration_since(acquired));
        if let Some(last) = self.last_take.replace(now) {
            let gap = now.wrapping_duration_since(last);
            self.max_worker_gap = self.max_worker_gap.max(gap);
            self.worker_gaps = self
                .worker_gaps
                .saturating_add(u32::from(gap > MAX_WORKER_GAP));
        }
    }

    pub fn finish(&mut self, age: TickDuration, superseded: bool) {
        self.max_age = self.max_age.max(age);
        self.late = self.late.saturating_add(u32::from(age > MAX_CLEAN_AGE));
        self.superseded = self.superseded.saturating_add(u32::from(superseded));
    }

    pub fn snapshot(&self) -> crate::channels::WorkerTimingSnapshot {
        crate::channels::WorkerTimingSnapshot {
            stop: self.stop.id(),
            max_wait: self.max_wait,
            max_age: self.max_age,
            late: self.late,
            skipped: self.skipped,
            superseded: self.superseded,
            max_worker_gap: self.max_worker_gap,
            worker_gaps: self.worker_gaps,
        }
    }

    #[cfg(test)]
    pub fn encode(&self, count: u32, armed: bool) -> [u8; 64] {
        encode_reply(
            self.snapshot(),
            crate::channels::ImuTimingSnapshot {
                max_callback: self.max_callback,
                max_callback_gap: self.max_callback_gap,
                max_period_error_us: self.max_period_error_us,
                period_errors: self.period_errors,
                callback_gaps: self.callback_gaps,
                has_min_callback_gap: self.min_callback_gap.is_some(),
                min_callback_gap: self.min_callback_gap.unwrap_or(TickDuration::ZERO),
                max_sensor_period_us: self.max_sensor_period_us,
            },
            count,
            armed,
        )
    }
}

pub(crate) fn encode_reply(
    worker: crate::channels::WorkerTimingSnapshot,
    cb: crate::channels::ImuTimingSnapshot,
    count: u32,
    armed: bool,
) -> [u8; 64] {
    TimingReply {
        armed,
        stop: worker.stop,
        count,
        max_callback_gap_ticks: cb.max_callback_gap.as_ticks(),
        max_period_error_us: cb.max_period_error_us,
        period_errors: cb.period_errors,
        max_wait_ticks: worker.max_wait.as_ticks(),
        max_age_ticks: worker.max_age.as_ticks(),
        late: worker.late,
        skipped: worker.skipped,
        superseded: worker.superseded,
        max_worker_gap_ticks: worker.max_worker_gap.as_ticks(),
        worker_gaps: worker.worker_gaps,
        callback_gaps: cb.callback_gaps,
        min_callback_gap_ticks: if cb.has_min_callback_gap {
            cb.min_callback_gap.as_ticks()
        } else {
            0
        },
        max_sensor_period_us: cb.max_sensor_period_us,
    }
    .to_wire_bytes()
}
