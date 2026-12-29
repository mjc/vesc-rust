//! Canonical VESC communication command identifiers.

/// Query firmware identity.
pub const COMM_FW_VERSION: u8 = 0;
/// Request standard motor-controller values.
pub const COMM_GET_VALUES: u8 = 4;
/// Store app configuration.
pub const COMM_SET_APPCONF: u8 = 16;
/// Read active app configuration.
pub const COMM_GET_APPCONF: u8 = 17;
/// Read default app configuration.
pub const COMM_GET_APPCONF_DEFAULT: u8 = 18;
/// Send a terminal command string.
pub const COMM_TERMINAL_CMD: u8 = 20;
/// Receive a text message from firmware.
pub const COMM_PRINT: u8 = 21;
/// Reboot the controller.
pub const COMM_REBOOT: u8 = 29;
/// Forward a command to a CAN node.
pub const COMM_FORWARD_CAN: u8 = 34;
/// Exchange custom application data.
pub const COMM_CUSTOM_APP_DATA: u8 = 36;
/// Request selected setup telemetry values.
pub const COMM_GET_VALUES_SETUP_SELECTIVE: u8 = 51;
/// Discover responding CAN nodes.
pub const COMM_PING_CAN: u8 = 62;
/// Request IMU telemetry.
pub const COMM_GET_IMU_DATA: u8 = 65;
/// Read a custom package configuration.
pub const COMM_GET_CUSTOM_CONFIG: u8 = 93;
/// Read the QML App UI payload.
pub const COMM_GET_QML_UI_APP: u8 = 118;
/// Erase the QML App UI payload.
pub const COMM_QMLUI_ERASE: u8 = 120;
/// Write a QML App UI chunk.
pub const COMM_QMLUI_WRITE: u8 = 121;
/// Write a Lisp code chunk.
pub const COMM_LISP_WRITE_CODE: u8 = 131;
/// Erase Lisp code.
pub const COMM_LISP_ERASE_CODE: u8 = 132;
/// Start or stop the Lisp VM.
pub const COMM_LISP_SET_RUNNING: u8 = 133;
/// Query Lisp runtime statistics.
pub const COMM_LISP_GET_STATS: u8 = 134;
/// Receive Lisp print output.
pub const COMM_LISP_PRINT: u8 = 135;
/// Evaluate a Lisp REPL command.
pub const COMM_LISP_REPL_CMD: u8 = 138;
/// Apply app configuration in RAM without storing it.
pub const COMM_SET_APPCONF_NO_STORE: u8 = 149;
