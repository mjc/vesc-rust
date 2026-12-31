#![forbid(unsafe_code)]

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub(crate) enum FootpadState {
    #[default]
    None = 0,
    Left = 1,
    Right = 2,
    Both = 3,
}

impl FootpadState {
    pub(crate) fn from_adc(adc: [vescpkg_rs::Voltage; 2]) -> Self {
        let left = super::inputs::pad_pressed(adc[0]);
        let right = super::inputs::pad_pressed(adc[1]);
        match (left, right) {
            (false, false) => Self::None,
            (true, false) => Self::Left,
            (false, true) => Self::Right,
            (true, true) => Self::Both,
        }
    }

    pub(crate) const fn bits(self) -> u8 {
        match self {
            Self::None => 0,
            Self::Left => 1,
            Self::Right => 2,
            Self::Both => 3,
        }
    }
}

pub(crate) const STATUS_BRIGHTNESS_PERCENT: u8 = 20;
#[cfg(any(test, feature = "alloc"))]
mod bar;
#[cfg(any(test, feature = "alloc"))]
pub(crate) use bar::StatusLedSnapshot;
#[cfg(feature = "alloc")]
pub(crate) use bar::StatusLeds;
#[cfg(test)]
pub(crate) use bar::{LED_COUNT, LedActivity, encode_status_bar};
