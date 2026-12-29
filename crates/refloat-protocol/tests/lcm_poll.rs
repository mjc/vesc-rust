//! Independent ESC callback, VESC payload and UART fixtures.

use refloat_protocol::{
    Decivolts, EncodeError, FootpadState, LcmBrightness, LcmExtension, LcmFlags, LcmPollReply,
    LcmSample, RefloatState, Relay, encode_lcm_poll_app_data, encode_lcm_poll_reply,
    encode_lcm_poll_reply_frame_into,
};

#[test]
fn callback_payload_and_frame_have_exactly_one_header() {
    let sample = LcmSample::try_new(
        LcmFlags {
            state: RefloatState::RunningUpsideDown,
            footpad: FootpadState::Both,
            handtest: true,
        },
        7,
        100,
        -1500,
        -10,
        Decivolts::try_new(800).unwrap(),
        LcmExtension::Lighting {
            brightness: LcmBrightness::parse([100, 0, 50]).unwrap(),
            relay: Relay::try_new(&[36, 101, 24, 0]).unwrap(),
        },
    )
    .unwrap();
    let active = [
        2, 19, 36, 101, 24, 0xb4, 7, 100, 0xfa, 0x24, 0xff, 0xf6, 3, 32, 100, 0, 50, 36, 101, 24,
        0, 0xcd, 0xbb, 3,
    ];
    let disabled = [2, 3, 36, 101, 24, 0x3d, 0xe0, 3];
    for (reply, frame) in [
        (LcmPollReply::Active(sample), active.as_slice()),
        (LcmPollReply::Disabled, disabled.as_slice()),
    ] {
        let mut bytes = [0xaa; 25];
        for (expected, encode) in [
            (
                &frame[3..frame.len() - 3],
                encode_lcm_poll_app_data as fn(&LcmPollReply<'_>, &mut [u8]) -> _,
            ),
            (&frame[2..frame.len() - 3], encode_lcm_poll_reply),
            (frame, encode_lcm_poll_reply_frame_into),
        ] {
            let required = expected.len();
            bytes.fill(0xaa);
            for available in 0..required {
                assert_eq!(
                    encode(&reply, &mut bytes[..available]),
                    Err(EncodeError::BufferTooSmall {
                        required,
                        available
                    })
                );
                assert_eq!(bytes, [0xaa; 25]);
            }
            assert_eq!(encode(&reply, &mut bytes), Ok(required));
            assert_eq!(&bytes[..required], expected);
            assert_eq!(bytes[required], 0xaa);
        }
    }
}

#[test]
fn compact_callback_ends_after_voltage() {
    let sample = LcmSample::try_new(
        LcmFlags {
            state: RefloatState::FaultStartup,
            footpad: FootpadState::None,
            handtest: false,
        },
        0,
        180,
        i16::MIN,
        i16::MAX,
        Decivolts::MIN,
        LcmExtension::None,
    )
    .unwrap();
    let mut bytes = [0; 11];
    assert_eq!(
        encode_lcm_poll_app_data(&LcmPollReply::Active(sample), &mut bytes),
        Ok(11)
    );
    assert_eq!(bytes, [101, 24, 11, 0, 180, 0x80, 0, 0x7f, 0xff, 0, 1]);
}
