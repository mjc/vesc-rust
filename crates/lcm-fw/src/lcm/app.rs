//! LCM application entered from the loader with power latched, peripherals
//! configured (USART1, TIM1 PWM on PB4, WS2812 on PD4, lights PC6/PC7,
//! buzzer PA3), GPIO locked, and interrupts masked.
use super::hw::*;
use embedded_hal::delay::DelayNs;
use embedded_hal::digital::{InputPin, OutputPin, PinState};
use lcm_core::{Board, Display, Lights, Link, MAX_FRAME};
use lcm_fw::power::Shutdown;

// SAFETY: the packaging tool checks this marker immediately after the vectors.
#[used]
#[unsafe(link_section = ".marker")]
static MARKER: [u8; 8] = *b"PVAPP001";

const BOARD: Board = if cfg!(feature = "adv2") {
    Board::Adv2
} else {
    Board::PintV
};

// SAFETY: unique authenticated app entry in the linked slot.
#[unsafe(no_mangle)]
pub extern "C" fn Reset() -> ! {
    let mut link = Link::default();
    let mut display = Display::default();
    let mut frame = [0; MAX_FRAME];
    let mut shutdown = Shutdown::default();
    let mut button = PowerButton;
    let mut status_led = StatusLed;
    let mut buzz = Buzzer;
    let mut timer = SysTickDelay;
    let mut count = 0u8;
    let mut lights_on = true;
    let Ok(mut was_pressed) = button.is_low();
    let mut hold_ticks = 0u8;
    let mut stale = 20u8;
    let mut last_lights = Lights::default();

    // Brief startup chirp so boot is audible on hardware.
    pet_watchdog();
    let Ok(()) = buzz.set_high();
    timer.delay_ms(40);
    let Ok(()) = buzz.set_low();

    loop {
        pet_watchdog();
        // PA1 status LED is active-low: low turns it on.
        let Ok(()) = status_led.set_state(PinState::from(count >= 10));
        // The M0 has no divider. Wrap explicitly to keep the blink period cheap.
        count = if count == 19 { 0 } else { count + 1 };

        send(link.request(BOARD));
        let reply = receive(&mut frame, 25)
            .and_then(|n| frame.get(..n))
            .and_then(|bytes| {
                // Bench-only OTA trigger frame: [0x02, 5, 36, 0xf5, b'P', b'V', 0xfe, crc_hi, crc_lo, 0x03].
                #[cfg(feature = "bench-ota")]
                if bytes == [2, 5, 36, 0xf5, b'P', b'V', 0xfe, 0x56, 0xbc, 3] {
                    // Cortex-M0 SCB->AIRCR: VECTKEY=0x05FA, SYSRESETREQ=1<<2.
                    write(0xe000_ed0c, 0x05fa_0004);
                    loop {
                        core::hint::spin_loop()
                    }
                }
                link.receive(bytes).ok()
            });

        let Ok(btn) = button.is_low();
        if btn {
            hold_ticks = hold_ticks.saturating_add(1);
        } else {
            // Short click (1..12 ticks, ~50..900 ms) toggles headlights.
            if was_pressed && hold_ticks > 0 && hold_ticks < 12 {
                lights_on = !lights_on;
            }
            hold_ticks = 0;
        }
        was_pressed = btn;

        let telemetry = match reply {
            Some(Some(t)) => {
                stale = 0;
                last_lights = display.render(BOARD, &t);
                Some(t)
            }
            Some(None) => {
                stale = 20;
                last_lights = Lights::default();
                None
            }
            None => {
                stale = stale.saturating_add(1).min(20);
                None
            }
        };

        let should_off = if telemetry.is_some() {
            shutdown.sample(btn, telemetry.as_ref())
        } else {
            // On bench-ota without Refloat running, allow button hold to shut off cleanly.
            shutdown.sample_parked(btn, cfg!(feature = "bench-ota"))
        };
        if should_off {
            let Ok(()) = buzz.set_high();
            timer.delay_ms(50);
            let Ok(()) = buzz.set_low();
            ws2812_show(&[[0; 3]; 10]);
            off()
        }

        if stale < 20 {
            let hl = if lights_on { last_lights.headlight } else { 0 };
            set_headlights(hl);
            ws2812_show(&last_lights.pixels);
            let Ok(()) = buzz.set_state(PinState::from(last_lights.alarm && (count & 2 == 0)));
        } else {
            // No Refloat telemetry yet (idle / bench): soft standby bar + click-toggleable headlights.
            set_headlights(if lights_on { 25 } else { 0 });
            let mut bar = [[0u8; 3]; 10];
            bar[usize::from(count >> 1)] = [0, 32, 24];
            ws2812_show(&bar);
            let Ok(()) = buzz.set_low();
        }

        timer.delay_ms(51);
    }
}
