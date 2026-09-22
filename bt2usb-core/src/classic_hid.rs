//! Classic Bluetooth HID helpers: Class of Device decoding and Boot Protocol
//! report parsing.
//!
//! Classic HID devices describe their input format in an SDP record that we
//! don't fetch (there is no SDP client in the firmware). Instead, generic
//! Classic devices are switched to the HID *Boot Protocol*, whose report
//! layout is fixed by the Bluetooth HID profile specification (v1.1 §7.11.5):
//!
//! - Report ID `1` — keyboard: `[modifiers, reserved, key1..key6]`
//! - Report ID `2` — mouse: `[buttons, x, y]` with an optional trailing wheel
//!
//! Unlike USB boot protocol, Bluetooth boot-mode reports *do* carry a Report
//! ID as their first byte.

/// Boot keyboard report payload length (after the Report ID).
pub const BOOT_KEYBOARD_LEN: usize = 8;

/// Boot keyboard report ID.
pub const BOOT_REPORT_ID_KEYBOARD: u8 = 0x01;
/// Boot mouse report ID.
pub const BOOT_REPORT_ID_MOUSE: u8 = 0x02;

/// Peripheral sub-kind derived from the Class of Device minor class.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PeripheralKind {
    /// Minor class bits 7:6 = 01 — keyboard.
    Keyboard,
    /// Minor class bits 7:6 = 10 — pointing device (mouse, trackpad).
    Pointing,
    /// Minor class bits 7:6 = 11 — combined keyboard and pointing device.
    Combo,
    /// Minor class bits 7:6 = 00 — gamepad, joystick, remote, etc.
    Other,
}

/// Check if a Bluetooth Class of Device (CoD) indicates a Peripheral (HID)
/// device. CoD is 3 bytes little-endian as delivered by HCI:
///
/// - `cod[0]` = bits 7:0 (format type + minor device class)
/// - `cod[1]` = bits 15:8 (low major service bits + major device class)
/// - `cod[2]` = bits 23:16 (major service class continued)
///
/// Major Device Class = bits 12:8 = `cod[1] & 0x1F`; `0x05` = Peripheral.
pub fn cod_is_peripheral(cod: &[u8]) -> bool {
    if cod.len() < 3 {
        return false;
    }
    (cod[1] & 0x1F) == 0x05
}

/// Decode the peripheral sub-kind from a CoD. Returns `None` if the device
/// is not in the Peripheral major class.
pub fn cod_peripheral_kind(cod: &[u8]) -> Option<PeripheralKind> {
    if !cod_is_peripheral(cod) {
        return None;
    }
    Some(match cod[0] & 0xC0 {
        0x40 => PeripheralKind::Keyboard,
        0x80 => PeripheralKind::Pointing,
        0xC0 => PeripheralKind::Combo,
        _ => PeripheralKind::Other,
    })
}

/// Whether a CoD describes a device with a keyboard (keyboard or combo).
pub fn cod_has_keyboard(cod: &[u8]) -> bool {
    matches!(
        cod_peripheral_kind(cod),
        Some(PeripheralKind::Keyboard) | Some(PeripheralKind::Combo)
    )
}

/// A parsed Boot Protocol input report.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum BootReport {
    /// Keyboard: `[modifiers, reserved, key1..key6]` — the USB boot layout.
    Keyboard([u8; BOOT_KEYBOARD_LEN]),
    /// Mouse: buttons bitmap, relative X/Y, optional wheel (0 if absent).
    Mouse {
        buttons: u8,
        x: i8,
        y: i8,
        wheel: i8,
    },
    /// A report we don't understand: (report ID, payload length).
    Unknown { report_id: u8, len: usize },
}

/// Parse a Boot Protocol input report as received on the HID interrupt
/// channel (after the HIDP header byte, so `data[0]` is the Report ID).
///
/// Tolerant of padding: a keyboard report longer than 8 payload bytes is
/// accepted and truncated, since some devices in Report Protocol still use
/// Report ID 1 with the boot layout followed by vendor extras.
pub fn parse_boot_report(data: &[u8]) -> BootReport {
    if data.is_empty() {
        return BootReport::Unknown {
            report_id: 0,
            len: 0,
        };
    }
    let report_id = data[0];
    let payload = &data[1..];
    match report_id {
        BOOT_REPORT_ID_KEYBOARD if payload.len() >= BOOT_KEYBOARD_LEN => {
            let mut kb = [0u8; BOOT_KEYBOARD_LEN];
            kb.copy_from_slice(&payload[..BOOT_KEYBOARD_LEN]);
            BootReport::Keyboard(kb)
        }
        BOOT_REPORT_ID_MOUSE if payload.len() >= 3 => BootReport::Mouse {
            buttons: payload[0],
            x: payload[1] as i8,
            y: payload[2] as i8,
            wheel: payload.get(3).copied().unwrap_or(0) as i8,
        },
        _ => BootReport::Unknown {
            report_id,
            len: payload.len(),
        },
    }
}
