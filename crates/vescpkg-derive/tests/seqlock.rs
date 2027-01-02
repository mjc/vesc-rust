//! Field-atomic enum storage preserves only the selected payload on reads.
use vescpkg_rs::{Seqlock, SeqlockField};

#[derive(Debug, Clone, Copy, PartialEq, Eq, SeqlockField)]
enum Request {
    Off,
    Move(i32),
    Brake,
    Balance((u32, bool)),
}

#[test]
fn switching_variants_never_exposes_an_inactive_payload() {
    let (lock, mut writer) = Seqlock::<Request, ()>::new_pair(Request::Move(-5));
    assert_eq!(lock.try_read(), Some(Request::Move(-5)));
    for request in [
        Request::Balance((42, true)),
        Request::Brake,
        Request::Move(i32::MIN),
        Request::Off,
        Request::Balance((0, false)),
    ] {
        lock.write_ref(&mut writer, &request);
        assert_eq!(lock.try_read(), Some(request));
    }
}

#[test]
fn invalid_tag_decodes_to_the_unit_fallback() {
    let storage = Request::new_storage(&Request::Move(42));
    storage
        .first
        .store(u8::MAX, core::sync::atomic::Ordering::Relaxed);
    assert_eq!(Request::load_relaxed(&storage), Request::Off);
}

#[test]
fn generic_single_payload_does_not_require_a_default_enum() {
    #[derive(Debug, Clone, Copy, PartialEq, Eq, SeqlockField)]
    enum Update<T> {
        Pending,
        Ready(T),
    }

    let storage = Update::new_storage(&Update::Ready(77_u32));
    assert_eq!(Update::<u32>::load_relaxed(&storage), Update::Ready(77));
    Update::<u32>::store_relaxed(&storage, &Update::Pending);
    assert_eq!(Update::<u32>::load_relaxed(&storage), Update::Pending);
}
