use super::*;
use crate::signal::{ActiveHigh, ActiveLow};
use core::convert::Infallible;
use embedded_hal::digital::{ErrorType, InputPin, OutputPin};
use lcm_core::{Adv2, Headlight, PintV};
use vesc_protocol::seal_short_frame;

struct FakePin {
    high: bool,
}

impl FakePin {
    fn new(high: bool) -> Self {
        Self { high }
    }
}

impl ErrorType for FakePin {
    type Error = Infallible;
}

impl InputPin for FakePin {
    fn is_high(&mut self) -> Result<bool, Self::Error> {
        Ok(self.high)
    }

    fn is_low(&mut self) -> Result<bool, Self::Error> {
        Ok(!self.high)
    }
}

impl OutputPin for FakePin {
    fn set_low(&mut self) -> Result<(), Self::Error> {
        self.high = false;
        Ok(())
    }

    fn set_high(&mut self) -> Result<(), Self::Error> {
        self.high = true;
        Ok(())
    }
}

#[derive(Default)]
struct FakeDelay {
    total_ms: u32,
}

impl DelayNs for FakeDelay {
    fn delay_ns(&mut self, ns: u32) {
        self.total_ms += ns.div_ceil(1_000_000);
    }

    fn delay_us(&mut self, us: u32) {
        self.total_ms += us.div_ceil(1_000);
    }

    fn delay_ms(&mut self, ms: u32) {
        self.total_ms += ms;
    }
}

#[derive(Default)]
struct FakePlatform {
    next_reply: Option<[u8; MAX_FRAME]>,
    next_reply_len: usize,
    pets: usize,
    headlight: Headlight,
    pixels: [[u8; 3]; 10],
}

impl FakePlatform {
    fn set_reply(&mut self, bytes: &[u8]) {
        let mut buf = [0u8; MAX_FRAME];
        buf[..bytes.len()].copy_from_slice(bytes);
        self.next_reply = Some(buf);
        self.next_reply_len = bytes.len();
    }
}

impl AppPlatform for FakePlatform {
    fn pet_watchdog(&mut self) {
        self.pets += 1;
    }

    fn exchange_frame(
        &mut self,
        _request: &[u8],
        rx: &mut [u8; MAX_FRAME],
        _timeout_ms: u32,
    ) -> Option<usize> {
        let buf = self.next_reply?;
        rx[..self.next_reply_len].copy_from_slice(&buf[..self.next_reply_len]);
        Some(self.next_reply_len)
    }

    fn set_headlights(&mut self, level: Headlight) {
        self.headlight = level;
    }

    fn show_pixels(&mut self, pixels: &[[u8; 3]; 10]) {
        self.pixels = *pixels;
    }
}

fn parked_reply() -> [u8; 20] {
    let mut frame = [0u8; 20];
    frame[2..17].copy_from_slice(&[36, 101, 24, 11, 0, 0, 0, 0, 0, 0, 2, 88, 90, 15, 50]);
    assert!(seal_short_frame(&mut frame));
    frame
}

fn test_io()
-> AppPeripherals<ActiveLow<FakePin>, ActiveLow<FakePin>, ActiveHigh<FakePin>, FakeDelay> {
    AppPeripherals {
        button: ActiveLow::new(FakePin::new(true)), // released (active-low)
        status_led: ActiveLow::new(FakePin::new(true)),
        buzzer: ActiveHigh::new(FakePin::new(false)),
        delay: FakeDelay::default(),
    }
}

#[test]
fn short_click_toggles_headlights_and_standby_bar_moves() {
    let mut app = App::<Adv2, false>::new();
    let mut plat = FakePlatform::default();
    let mut frame = [0u8; MAX_FRAME];
    let mut io = test_io();

    app.startup_chirp(&mut plat, &mut io.buzzer, &mut io.delay);
    assert_eq!(plat.pets, 1);
    assert_eq!(io.delay.total_ms, 40);
    assert!(!io.buzzer.inner().high);

    // Idle standby: headlights at 25%, first pixel lit, status LED on (active-low).
    assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);
    assert_eq!(plat.headlight.signed_percent(), 25);
    assert_eq!(plat.pixels[0], [0, 32, 24]);
    assert!(!io.status_led.inner().high);

    // Short press (2 ticks) then release toggles headlights off.
    io.button.inner_mut().high = false;
    assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);
    assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);
    io.button.inner_mut().high = true;
    assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);
    assert_eq!(plat.headlight.signed_percent(), 0);
}

#[test]
fn bench_ota_reboot_frame_triggers_soft_reset_only_when_enabled() {
    let mut plat = FakePlatform::default();
    plat.set_reply(&BENCH_REBOOT_FRAME);
    let mut frame = [0u8; MAX_FRAME];
    let mut io = test_io();

    let mut prod = App::<PintV, false>::new();
    assert_eq!(prod.step(&mut plat, &mut io, &mut frame), AppStep::Continue);

    let mut bench = App::<PintV, true>::new();
    assert_eq!(
        bench.step(&mut plat, &mut io, &mut frame),
        AppStep::SoftReset
    );
}

#[test]
fn guarded_shutdown_requires_31_parked_samples_after_release() {
    let mut app = App::<PintV, false>::new();
    let mut plat = FakePlatform::default();
    plat.set_reply(&parked_reply());
    let mut frame = [0u8; MAX_FRAME];
    let mut io = test_io();

    // One released sample arms shutdown hold.
    assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);
    io.button.inner_mut().high = false;
    for _ in 0..30 {
        assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);
    }
    assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Shutdown);
    assert_eq!(plat.pixels, [[0; 3]; 10]);
    assert!(!io.buzzer.inner().high);
}

fn riding_reply(duty: u8, erpm: i16, fault: u8, brightness: [u8; 3]) -> [u8; 20] {
    let mut frame = [0u8; 20];
    let [erpm_hi, erpm_lo] = erpm.to_be_bytes();
    let [ride, idle, bar] = brightness;
    // Refloat riding state 1 (forward/reverse decided by erpm sign).
    frame[2..17].copy_from_slice(&[
        36, 101, 24, 1, fault, duty, erpm_hi, erpm_lo, 0, 0, 2, 88, ride, idle, bar,
    ]);
    assert!(seal_short_frame(&mut frame));
    frame
}

#[test]
fn refloat_riding_telemetry_drives_headlights_bar_and_alarm_cadence() {
    let mut app = App::<PintV, false>::new();
    let mut plat = FakePlatform::default();
    let mut frame = [0u8; MAX_FRAME];
    let mut io = test_io();

    // High-duty reverse riding triggers negative headlight, 9 red pixels, and DANGER (0xF0F0) loop.
    plat.set_reply(&riding_reply(92, -1500, 0, [80, 15, 100]));
    let mut buzzer_states = [false; 20];
    for slot in &mut buzzer_states {
        assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);
        assert_eq!(plat.headlight.signed_percent(), -80);
        assert_eq!(plat.pixels[..9], [[255, 0, 0]; 9]);
        assert_eq!(plat.pixels[9], [0, 0, 0]);
        *slot = io.buzzer.inner().high;
    }
    let expected: [bool; 20] = core::array::from_fn(|i| (0xF0F0u16 & (0x8000 >> (i % 16))) != 0);
    assert_eq!(buzzer_states, expected);
}

#[test]
fn buzzer_sequencer_plays_all_melody_bitmasks_msb_first() {
    for pattern in [
        BuzzerPattern::ACK,
        BuzzerPattern::DANGER,
        BuzzerPattern::FAULT,
    ] {
        let mut melody = Some(ActiveMelody::new(pattern));
        let mut actual = 0u16;
        for _ in 0..16 {
            let active = melody.take().expect("melody should still be active");
            let (on, next) = active.step();
            actual = (actual << 1) | u16::from(on);
            melody = next;
        }
        assert_eq!(actual, pattern.0, "melody mismatch for {pattern:?}");
        assert!(melody.is_none());
    }

    let mut controller = BuzzerController::new();
    assert!(!controller.step(None, false));

    let mut danger = 0u16;
    for _ in 0..16 {
        danger = (danger << 1) | u16::from(controller.step(Some(AlarmTone::Danger), true));
    }
    assert_eq!(danger, BuzzerPattern::DANGER.0);
    assert!(!controller.step(None, false));
}

#[test]
fn short_click_plays_ack_melody_then_returns_silent() {
    let mut app = App::<PintV, false>::new();
    let mut plat = FakePlatform::default();
    let mut frame = [0u8; MAX_FRAME];
    let mut io = test_io();

    // Release observed on boot, then 1-tick press.
    assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);
    io.button.inner_mut().high = false;
    assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);

    // Release triggers headlight toggle + ACK (0xC000 -> [T, T, F, ...]).
    io.button.inner_mut().high = true;
    let mut bits = [false; 18];
    for slot in &mut bits {
        assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);
        *slot = io.buzzer.inner().high;
    }
    assert_eq!(plat.headlight.signed_percent(), 0);
    assert!(bits[0]);
    assert!(bits[1]);
    assert_eq!(bits[2..], [false; 16]);
}

#[test]
fn motor_fault_loops_fault_pattern_and_preempts_duty_danger() {
    let mut app = App::<PintV, false>::new();
    let mut plat = FakePlatform::default();
    let mut frame = [0u8; MAX_FRAME];
    let mut io = test_io();

    // Start in duty DANGER (0xF0F0).
    plat.set_reply(&riding_reply(92, 1500, 0, [80, 15, 100]));
    for i in 0..3 {
        assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);
        let expected = (0xF0F0u16 & (0x8000 >> i)) != 0;
        assert_eq!(io.buzzer.inner().high, expected);
    }

    // Short click during DANGER still toggles headlights without masking alarm tone.
    io.button.inner_mut().high = false;
    assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);
    io.button.inner_mut().high = true;
    assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);
    assert_eq!(plat.headlight.signed_percent(), 0);
    assert!(!io.buzzer.inner().high); // bit 4 of 0xF0F0

    // Motor fault preempts DANGER and loops FAULT (0xAAAF).
    plat.set_reply(&riding_reply(92, 1500, 5, [80, 15, 100]));
    let mut fault_bits = [false; 18];
    for slot in &mut fault_bits {
        assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);
        *slot = io.buzzer.inner().high;
    }
    let expected: [bool; 18] = core::array::from_fn(|i| (0xAAAFu16 & (0x8000 >> (i % 16))) != 0);
    assert_eq!(fault_bits, expected);

    // Clearing fault while duty stays >= 90% falls back to DANGER (0xF0F0).
    plat.set_reply(&riding_reply(92, 1500, 0, [80, 15, 100]));
    for i in 0..6 {
        assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);
        let expected = (0xF0F0u16 & (0x8000 >> i)) != 0;
        assert_eq!(io.buzzer.inner().high, expected);
    }

    // Clearing duty below hysteresis threshold silences buzzer immediately.
    plat.set_reply(&riding_reply(40, 1500, 0, [80, 15, 100]));
    assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);
    assert!(!io.buzzer.inner().high);
}

#[test]
fn stale_telemetry_falls_back_to_standby_bar_after_timeout() {
    let mut app = App::<PintV, false>::new();
    let mut plat = FakePlatform::default();
    let mut frame = [0u8; MAX_FRAME];
    let mut io = test_io();

    // Seed live riding telemetry first.
    plat.set_reply(&riding_reply(95, 1500, 0, [75, 15, 100]));
    assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);
    assert_eq!(plat.headlight.signed_percent(), 75);
    assert_eq!(plat.pixels[..9], [[255, 0, 0]; 9]);

    // Drop replies: 19 missed polls retain the last rendered telemetry.
    plat.next_reply = None;
    for _ in 0..(STALE_TIMEOUT_TICKS - 1) {
        assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);
        assert_eq!(plat.headlight.signed_percent(), 75);
        assert_eq!(plat.pixels[..9], [[255, 0, 0]; 9]);
    }

    // The 20th missed poll switches back to the soft standby bar and headlight level.
    assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);
    assert_eq!(plat.headlight, STANDBY_HEADLIGHT);
    assert!(!io.buzzer.inner().high);
    assert_eq!(
        plat.pixels
            .iter()
            .filter(|&&p| p == STANDBY_PIXEL_RGB)
            .count(),
        1
    );
    assert_eq!(plat.pixels.iter().filter(|&&p| p != [0; 3]).count(), 1);
}

fn disabled_reply() -> [u8; 8] {
    let mut frame = [0u8; 8];
    frame[2..5].copy_from_slice(&[36, 101, 24]);
    assert!(seal_short_frame(&mut frame));
    frame
}

#[test]
fn button_tracker_short_click_boundaries_and_startup_release() {
    // Immediate release on boot never emits a click.
    let mut tracker = ButtonTracker::new();
    assert_eq!(
        tracker.sample(false),
        ButtonSample {
            pressed: false,
            short_click: false,
        }
    );

    // 1-tick press emits a short click on release.
    assert!(!tracker.sample(true).short_click);
    assert!(tracker.sample(false).short_click);

    // SHORT_CLICK_MAX_TICKS - 1 (11) ticks still emits a short click.
    for _ in 0..(SHORT_CLICK_MAX_TICKS - 1) {
        assert!(!tracker.sample(true).short_click);
    }
    assert!(tracker.sample(false).short_click);

    // SHORT_CLICK_MAX_TICKS (12) ticks is no longer a short click.
    for _ in 0..SHORT_CLICK_MAX_TICKS {
        assert!(!tracker.sample(true).short_click);
    }
    assert!(!tracker.sample(false).short_click);
}

#[test]
fn button_tracker_ignores_button_held_across_startup() {
    for mut tracker in [ButtonTracker::new(), ButtonTracker::default()] {
        assert!(!tracker.sample(true).short_click);
        assert!(!tracker.sample(false).short_click);

        // Subsequent press and release after observing release emits a short click.
        assert!(!tracker.sample(true).short_click);
        assert!(tracker.sample(false).short_click);
    }
}

#[test]
fn explicit_disabled_reply_switches_to_standby_immediately() {
    let mut app = App::<PintV, false>::new();
    let mut plat = FakePlatform::default();
    let mut frame = [0u8; MAX_FRAME];
    let mut io = test_io();

    plat.set_reply(&riding_reply(95, 1500, 0, [75, 15, 100]));
    assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);
    assert_eq!(plat.headlight.signed_percent(), 75);
    assert_eq!(plat.pixels[..9], [[255, 0, 0]; 9]);

    plat.set_reply(&disabled_reply());
    assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);
    assert_eq!(plat.headlight, STANDBY_HEADLIGHT);
    assert!(!io.buzzer.inner().high);
    assert_eq!(
        plat.pixels
            .iter()
            .filter(|&&p| p == STANDBY_PIXEL_RGB)
            .count(),
        1
    );
    assert_eq!(plat.pixels.iter().filter(|&&p| p != [0; 3]).count(), 1);
}

#[test]
fn bench_missing_telemetry_shutdown_is_isolated_from_production() {
    let mut frame = [0u8; MAX_FRAME];

    // Missing telemetry (no reply): production stays alive; bench shuts down on tick 31.
    let mut prod = App::<PintV, false>::new();
    let mut bench = App::<PintV, true>::new();
    let mut plat = FakePlatform::default();
    let mut io_prod = test_io();
    let mut io_bench = test_io();

    assert_eq!(
        prod.step(&mut plat, &mut io_prod, &mut frame),
        AppStep::Continue
    );
    assert_eq!(
        bench.step(&mut plat, &mut io_bench, &mut frame),
        AppStep::Continue
    );
    io_prod.button.inner_mut().high = false;
    io_bench.button.inner_mut().high = false;
    for _ in 0..30 {
        assert_eq!(
            prod.step(&mut plat, &mut io_prod, &mut frame),
            AppStep::Continue
        );
        assert_eq!(
            bench.step(&mut plat, &mut io_bench, &mut frame),
            AppStep::Continue
        );
    }
    assert_eq!(
        prod.step(&mut plat, &mut io_prod, &mut frame),
        AppStep::Continue
    );
    assert_eq!(
        bench.step(&mut plat, &mut io_bench, &mut frame),
        AppStep::Shutdown
    );

    // Explicitly disabled Refloat reply behaves as Missing in both builds.
    let mut prod_dis = App::<PintV, false>::new();
    let mut bench_dis = App::<PintV, true>::new();
    let mut io_pd = test_io();
    let mut io_bd = test_io();
    plat.set_reply(&disabled_reply());
    assert_eq!(
        prod_dis.step(&mut plat, &mut io_pd, &mut frame),
        AppStep::Continue
    );
    assert_eq!(
        bench_dis.step(&mut plat, &mut io_bd, &mut frame),
        AppStep::Continue
    );
    io_pd.button.inner_mut().high = false;
    io_bd.button.inner_mut().high = false;
    for _ in 0..30 {
        assert_eq!(
            prod_dis.step(&mut plat, &mut io_pd, &mut frame),
            AppStep::Continue
        );
        assert_eq!(
            bench_dis.step(&mut plat, &mut io_bd, &mut frame),
            AppStep::Continue
        );
    }
    assert_eq!(
        prod_dis.step(&mut plat, &mut io_pd, &mut frame),
        AppStep::Continue
    );
    assert_eq!(
        bench_dis.step(&mut plat, &mut io_bd, &mut frame),
        AppStep::Shutdown
    );

    // Fresh unsafe telemetry prevents shutdown even on bench builds.
    let mut bench_unsafe = App::<PintV, true>::new();
    let mut io_bu = test_io();
    plat.set_reply(&riding_reply(20, 500, 0, [75, 15, 100]));
    assert_eq!(
        bench_unsafe.step(&mut plat, &mut io_bu, &mut frame),
        AppStep::Continue
    );
    io_bu.button.inner_mut().high = false;
    for _ in 0..35 {
        assert_eq!(
            bench_unsafe.step(&mut plat, &mut io_bu, &mut frame),
            AppStep::Continue
        );
    }
}

#[test]
fn production_shutdown_hold_requires_release_after_bad_parked_sample() {
    let parked = parked_reply();
    let mut bad_crc = parked;
    bad_crc[18] ^= 1;
    let mut pad_engaged = parked;
    pad_engaged[5] |= 0x10;
    assert!(seal_short_frame(&mut pad_engaged));

    for (reason, interruption) in [("bad CRC", bad_crc), ("engaged pad", pad_engaged)] {
        let mut app = App::<PintV, false>::new();
        let mut plat = FakePlatform::default();
        let mut frame = [0; MAX_FRAME];
        let mut io = test_io();

        plat.set_reply(&parked);
        assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);
        io.button.inner_mut().high = false;
        for _ in 0..30 {
            assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);
        }

        // A single invalid sample at the shutdown boundary cancels the hold.
        plat.set_reply(&interruption);
        assert_eq!(
            app.step(&mut plat, &mut io, &mut frame),
            AppStep::Continue,
            "{reason}"
        );
        plat.set_reply(&parked);
        for _ in 0..31 {
            assert_eq!(
                app.step(&mut plat, &mut io, &mut frame),
                AppStep::Continue,
                "hold resumed without release after {reason}"
            );
        }

        io.button.inner_mut().high = true;
        assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);
        io.button.inner_mut().high = false;
        for _ in 0..30 {
            assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Continue);
        }
        assert_eq!(app.step(&mut plat, &mut io, &mut frame), AppStep::Shutdown);
    }
}
