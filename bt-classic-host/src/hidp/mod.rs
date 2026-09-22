//! HIDP (HID Profile) protocol implementation.
//!
//! HIDP runs over two L2CAP channels:
//! - Control (PSM 0x0011): Commands, GET/SET_REPORT, handshakes
//! - Interrupt (PSM 0x0013): Unsolicited input reports (HID data)
//!
//! Message format: header byte (upper nibble = type, lower = param) + payload.
//!
//! For the Magic Trackpad 2 over Classic Bluetooth:
//! - Input reports arrive on the Interrupt channel as DATA messages (0xA1)
//! - Touch data uses Report ID 0x31 with 4-byte header + N*9-byte touch points
//! - Multitouch enable: SET_REPORT(Feature, 0xF1, {0x02, 0x01}) on Control channel
//!
//! For generic keyboards and mice (no SDP client, so no report descriptor):
//! - SET_PROTOCOL(Boot) on the Control channel selects the fixed boot layouts
//! - Keyboard input: DATA(0xA1) + Report ID 0x01 + [mods, reserved, key1..6]
//! - Mouse input: DATA(0xA1) + Report ID 0x02 + [buttons, x, y, (wheel)]
//! - Keyboard LEDs: DATA Output (0xA2) + Report ID 0x01 + [leds] on Interrupt

pub mod client;
pub mod types;

pub use client::{HidClient, HidReport, MAX_REPORT_SIZE};
pub use types::{
    HandshakeResult, MessageType, ReportType, PROTOCOL_BOOT, PROTOCOL_REPORT, PSM_HID_CONTROL,
    PSM_HID_INTERRUPT,
};
