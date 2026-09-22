use bt2usb_core::classic_hid::*;

// ============ Class of Device ============

// Magic Trackpad 2: CoD 0x002580 → LE bytes [0x80, 0x25, 0x00]
const COD_TRACKPAD: [u8; 3] = [0x80, 0x25, 0x00];
// Typical keyboard: CoD 0x002540 → LE bytes [0x40, 0x25, 0x00]
const COD_KEYBOARD: [u8; 3] = [0x40, 0x25, 0x00];
// Keyboard/pointing combo: CoD 0x0025C0
const COD_COMBO: [u8; 3] = [0xC0, 0x25, 0x00];
// Gamepad: CoD 0x002508
const COD_GAMEPAD: [u8; 3] = [0x08, 0x25, 0x00];
// Phone: CoD 0x5a020c → LE [0x0C, 0x02, 0x5A]
const COD_PHONE: [u8; 3] = [0x0C, 0x02, 0x5A];

#[test]
fn peripheral_major_class_detected() {
    assert!(cod_is_peripheral(&COD_TRACKPAD));
    assert!(cod_is_peripheral(&COD_KEYBOARD));
    assert!(!cod_is_peripheral(&COD_PHONE));
}

#[test]
fn short_cod_is_not_peripheral() {
    assert!(!cod_is_peripheral(&[0x40, 0x25]));
    assert!(!cod_is_peripheral(&[]));
    assert_eq!(cod_peripheral_kind(&[0x40]), None);
}

#[test]
fn peripheral_kind_from_minor_class() {
    assert_eq!(
        cod_peripheral_kind(&COD_KEYBOARD),
        Some(PeripheralKind::Keyboard)
    );
    assert_eq!(
        cod_peripheral_kind(&COD_TRACKPAD),
        Some(PeripheralKind::Pointing)
    );
    assert_eq!(cod_peripheral_kind(&COD_COMBO), Some(PeripheralKind::Combo));
    assert_eq!(
        cod_peripheral_kind(&COD_GAMEPAD),
        Some(PeripheralKind::Other)
    );
    assert_eq!(cod_peripheral_kind(&COD_PHONE), None);
}

#[test]
fn has_keyboard_covers_keyboard_and_combo() {
    assert!(cod_has_keyboard(&COD_KEYBOARD));
    assert!(cod_has_keyboard(&COD_COMBO));
    assert!(!cod_has_keyboard(&COD_TRACKPAD));
    assert!(!cod_has_keyboard(&COD_GAMEPAD));
    assert!(!cod_has_keyboard(&COD_PHONE));
}

// ============ Boot Protocol reports ============

#[test]
fn keyboard_report_parsed() {
    // Report ID 1, Left Shift, 'a' (0x04) pressed
    let data = [0x01, 0x02, 0x00, 0x04, 0, 0, 0, 0, 0];
    assert_eq!(
        parse_boot_report(&data),
        BootReport::Keyboard([0x02, 0x00, 0x04, 0, 0, 0, 0, 0])
    );
}

#[test]
fn keyboard_release_report_parsed() {
    let data = [0x01, 0, 0, 0, 0, 0, 0, 0, 0];
    assert_eq!(parse_boot_report(&data), BootReport::Keyboard([0; 8]));
}

#[test]
fn keyboard_report_with_trailing_bytes_truncated() {
    // Some devices append vendor bytes after the boot layout
    let data = [0x01, 0x00, 0x00, 0x05, 0x06, 0, 0, 0, 0, 0xAA, 0xBB];
    assert_eq!(
        parse_boot_report(&data),
        BootReport::Keyboard([0x00, 0x00, 0x05, 0x06, 0, 0, 0, 0])
    );
}

#[test]
fn short_keyboard_report_is_unknown() {
    let data = [0x01, 0x00, 0x00, 0x04];
    assert_eq!(
        parse_boot_report(&data),
        BootReport::Unknown {
            report_id: 1,
            len: 3
        }
    );
}

#[test]
fn mouse_report_three_bytes() {
    let data = [0x02, 0x01, 0xFF, 0x05];
    assert_eq!(
        parse_boot_report(&data),
        BootReport::Mouse {
            buttons: 1,
            x: -1,
            y: 5,
            wheel: 0
        }
    );
}

#[test]
fn mouse_report_with_wheel() {
    let data = [0x02, 0x00, 0x00, 0x00, 0xFE];
    assert_eq!(
        parse_boot_report(&data),
        BootReport::Mouse {
            buttons: 0,
            x: 0,
            y: 0,
            wheel: -2
        }
    );
}

#[test]
fn unknown_report_id_reported() {
    let data = [0x31, 0x01, 0x02];
    assert_eq!(
        parse_boot_report(&data),
        BootReport::Unknown {
            report_id: 0x31,
            len: 2
        }
    );
}

#[test]
fn empty_report_is_unknown() {
    assert_eq!(
        parse_boot_report(&[]),
        BootReport::Unknown {
            report_id: 0,
            len: 0
        }
    );
}
