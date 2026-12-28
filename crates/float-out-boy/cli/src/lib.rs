//! Host-side Float Out Boy companion helpers backed by [`refloat_protocol`].

pub mod realtime;

/// Error returned by the Float Out Boy host-side tools.
#[derive(Debug)]
pub enum FobError {
    /// Invalid CLI arguments or input data.
    InvalidInput(String),
    /// An underlying I/O failure.
    Io {
        /// Optional operation or path context.
        context: Option<String>,
        /// Underlying I/O error.
        source: std::io::Error,
    },
    /// An underlying VESC client transport or session failure.
    Client(vescpkg_client::VescClientError),
    /// Realtime command `31` reply classification rejection.
    RealtimeReply(realtime::RealtimeReplyError),
    /// Device target resolution failure from CLI device flags.
    DeviceTarget(String),
}

impl FobError {
    /// Construct an invalid-input diagnostic error.
    #[must_use]
    pub fn invalid_input(message: impl Into<String>) -> Self {
        Self::InvalidInput(message.into())
    }

    /// Wrap an I/O error with operation or path context while preserving `source()`.
    #[must_use]
    pub fn io(context: impl Into<String>, source: std::io::Error) -> Self {
        Self::Io {
            context: Some(context.into()),
            source,
        }
    }
}

impl std::fmt::Display for FobError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidInput(message) | Self::DeviceTarget(message) => f.write_str(message),
            Self::Io {
                context: Some(context),
                source,
            } => write!(f, "{context}: {source}"),
            Self::Io {
                context: None,
                source,
            } => source.fmt(f),
            Self::Client(source) => source.fmt(f),
            Self::RealtimeReply(source) => source.fmt(f),
        }
    }
}

impl std::error::Error for FobError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::InvalidInput(_) | Self::DeviceTarget(_) => None,
            Self::Io { source, .. } => Some(source),
            Self::Client(source) => Some(source),
            Self::RealtimeReply(source) => Some(source),
        }
    }
}

impl From<std::io::Error> for FobError {
    fn from(source: std::io::Error) -> Self {
        Self::Io {
            context: None,
            source,
        }
    }
}

impl From<vescpkg_client::VescClientError> for FobError {
    fn from(source: vescpkg_client::VescClientError) -> Self {
        Self::Client(source)
    }
}

impl From<realtime::RealtimeReplyError> for FobError {
    fn from(source: realtime::RealtimeReplyError) -> Self {
        Self::RealtimeReply(source)
    }
}

#[cfg(test)]
mod tests {
    use std::error::Error as _;

    use super::FobError;
    use vescpkg_client::{VescClientError, VescClientFailure};

    #[test]
    fn error_variants_preserve_source_chains() {
        fn has_source<T: std::error::Error + 'static>(err: &FobError) -> bool {
            err.source().is_some_and(<dyn std::error::Error>::is::<T>)
        }

        let io_err = FobError::io(
            "reading fixture",
            std::io::Error::new(std::io::ErrorKind::NotFound, "missing"),
        );
        assert!(has_source::<std::io::Error>(&io_err));

        let client_err = FobError::from(VescClientError::new(
            VescClientFailure::ReplyTimeout,
            "timed out",
        ));
        assert!(has_source::<VescClientError>(&client_err));
    }
}
