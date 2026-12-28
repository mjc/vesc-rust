use super::*;
use lcm_core::{Motion, RefloatState, Source};
const IDLE: Telemetry = Telemetry {
    source: Source::Refloat,
    motion: Motion::Parked { pitch: 0 },
    state: Some(RefloatState::Parked11),
    pads: 0,
    handtest: false,
    fault: 0,
    erpm: 0,
    input_centiamps: 0,
    decivolts: 600,
    brightness: None,
};

#[test]
fn requires_release_and_full_hold() {
    let mut guard = Shutdown::default();
    for _ in 0..40 {
        assert!(!guard.sample(true, Some(&IDLE)))
    }
    assert!(!guard.sample(false, Some(&IDLE)));
    for _ in 0..30 {
        assert!(!guard.sample(true, Some(&IDLE)))
    }
    assert!(guard.sample(true, Some(&IDLE)));
}

#[test]
fn unsafe_or_missing_sample_cancels_until_released() {
    for bad in [
        None,
        Some(Telemetry {
            state: Some(RefloatState::Running),
            ..IDLE
        }),
        Some(Telemetry {
            state: Some(RefloatState::ShutdownExcluded),
            ..IDLE
        }),
        Some(Telemetry {
            source: Source::Vesc,
            ..IDLE
        }),
        Some(Telemetry { erpm: -11, ..IDLE }),
        Some(Telemetry { pads: 1, ..IDLE }),
        Some(Telemetry {
            input_centiamps: -101,
            ..IDLE
        }),
        Some(Telemetry {
            handtest: true,
            ..IDLE
        }),
        Some(Telemetry {
            motion: Motion::Riding {
                duty: 1,
                inverted: false,
            },
            ..IDLE
        }),
    ] {
        let mut guard = Shutdown::default();
        guard.sample(false, None);
        for _ in 0..30 {
            assert!(!guard.sample(true, Some(&IDLE)))
        }
        assert!(!guard.sample(true, bad.as_ref()), "{bad:?}");
        for _ in 0..40 {
            assert!(!guard.sample(true, Some(&IDLE)))
        }
    }
}
