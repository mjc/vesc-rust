use super::*;
use core::convert::Infallible;
use embedded_hal::digital::{ErrorType, InputPin, OutputPin};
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
    headlight: i8,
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

    fn set_headlights(&mut self, level: i8) {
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

fn test_io() -> AppPeripherals<FakePin, FakePin, FakePin, FakeDelay> {
    AppPeripherals {
        button: FakePin::new(true), // released (active-low)
        status_led: FakePin::new(true),
        buzzer: FakePin::new(false),
        delay: FakeDelay::default(),
    }
}

#[test]
fn short_click_toggles_headlights_and_standby_bar_moves() {
    let mut app = App::<false>::new(false);
    let mut plat = FakePlatform::default();
    let mut frame = [0u8; MAX_FRAME];
    let mut io = test_io();

    app.startup_chirp(&mut plat, &mut io.buzzer, &mut io.delay);
    assert_eq!(plat.pets, 1);
    assert_eq!(io.delay.total_ms, 40);
    assert!(!io.buzzer.high);

    // Idle standby: headlights at 25%, first pixel lit, status LED on (active-low).
    assert_eq!(
        app.step(Board::Adv2, &mut plat, &mut io, &mut frame),
        AppStep::Continue
    );
    assert_eq!(plat.headlight, 25);
    assert_eq!(plat.pixels[0], [0, 32, 24]);
    assert!(!io.status_led.high);

    // Short press (2 ticks) then release toggles headlights off.
    io.button.high = false;
    assert_eq!(
        app.step(Board::Adv2, &mut plat, &mut io, &mut frame),
        AppStep::Continue
    );
    assert_eq!(
        app.step(Board::Adv2, &mut plat, &mut io, &mut frame),
        AppStep::Continue
    );
    io.button.high = true;
    assert_eq!(
        app.step(Board::Adv2, &mut plat, &mut io, &mut frame),
        AppStep::Continue
    );
    assert_eq!(plat.headlight, 0);
}

#[test]
fn bench_ota_reboot_frame_triggers_soft_reset_only_when_enabled() {
    let mut plat = FakePlatform::default();
    plat.set_reply(&BENCH_REBOOT_FRAME);
    let mut frame = [0u8; MAX_FRAME];
    let mut io = test_io();

    let mut prod = App::<false>::new(false);
    assert_eq!(
        prod.step(Board::PintV, &mut plat, &mut io, &mut frame),
        AppStep::Continue
    );

    let mut bench = App::<true>::new(false);
    assert_eq!(
        bench.step(Board::PintV, &mut plat, &mut io, &mut frame),
        AppStep::SoftReset
    );
}

#[test]
fn guarded_shutdown_requires_31_parked_samples_after_release() {
    let mut app = App::<false>::new(false);
    let mut plat = FakePlatform::default();
    plat.set_reply(&parked_reply());
    let mut frame = [0u8; MAX_FRAME];
    let mut io = test_io();

    // One released sample arms shutdown hold.
    assert_eq!(
        app.step(Board::PintV, &mut plat, &mut io, &mut frame),
        AppStep::Continue
    );
    io.button.high = false;
    for _ in 0..30 {
        assert_eq!(
            app.step(Board::PintV, &mut plat, &mut io, &mut frame),
            AppStep::Continue
        );
    }
    assert_eq!(
        app.step(Board::PintV, &mut plat, &mut io, &mut frame),
        AppStep::Shutdown
    );
    assert_eq!(plat.pixels, [[0; 3]; 10]);
    assert!(!io.buzzer.high);
}
