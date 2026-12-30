//! App-data protocol types re-exported from [`refloat_protocol`] with Float Out Boy aliases.

pub use refloat_protocol::{
    Command as FloatOutBoyAppDataCommand, PACKAGE_ID as FLOAT_OUT_BOY_APP_DATA_PACKAGE_ID,
};

/// Parse the single-byte all-data mode payload after a validated package and command header.
#[must_use]
pub(crate) fn parse_all_data_mode(payload: &[u8]) -> Option<u8> {
    let &[mode] = payload else { return None };
    Some(mode)
}

#[cfg(test)]
mod tests;
