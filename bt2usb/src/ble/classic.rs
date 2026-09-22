//! Classic Bluetooth task — connects to Classic HID devices.
//!
//! This module handles the full Classic BT connection lifecycle:
//! ACL → Auth → Encrypt → L2CAP → HIDP, then forwards received HID reports
//! to `HID_REPORT_CHANNEL` for USB translation.
//!
//! Two kinds of HID session are supported, chosen by the bond's profile:
//! - **Magic Trackpad 2** (`DeviceProfile::MagicTrackpad`): Report Protocol,
//!   multitouch enable via SET_REPORT, battery polling, raw 0x31 touch
//!   reports forwarded for PTP/MT2 passthrough.
//! - **Boot Protocol** (every other profile, `Keyboard` by default for
//!   keyboards): SET_PROTOCOL(Boot) so the device uses the fixed boot
//!   keyboard (Report ID 1) and boot mouse (Report ID 2) layouts, which we
//!   can parse without an SDP client. Keyboard LED state from the USB host
//!   is forwarded back as an Output report.
//!
//! Runs concurrently with the BLE slot tasks and connection manager on Core 0.

use core::cell::RefCell;
use core::sync::atomic::Ordering;

use bt_classic_host::hidp::ReportType;
use bt_classic_host::{ClassicRunner, HidClient, HostResources, L2capState};
use defmt::*;
use embassy_futures::select::{select, select4, Either, Either4};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::Mutex as BlockingMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Ticker, Timer};

use crate::classic_hid::{cod_has_keyboard, cod_is_peripheral, parse_boot_report, BootReport};

/// Bound on each HCI command issued during Classic init.
///
/// The BLE connection manager waits on `CLASSIC_INIT_DONE` before it touches
/// the controller, so a command the controller never answers used to stall
/// the whole device: init never finished, the gate never opened, the
/// manager's watchdog slot went stale and the chip reset — in a loop. Init is
/// best-effort now; a step that times out is logged and skipped.
const INIT_CMD_TIMEOUT: Duration = Duration::from_secs(2);

/// One-shot gate fired by `classic_bt_task` after it has (re)issued the
/// merged `SetEventMask`. The BLE connection manager awaits this signal
/// exactly once before it runs any scan or connect, so the mask update can
/// never race an in-flight `LE Create Connection`. Only one waiter (the
/// manager loop) consumes it; slot tasks are driven by the manager via
/// channel commands, so they inherit the gate transitively.
pub static CLASSIC_INIT_DONE: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Cache of devices seen in the most recent Classic Inquiry, keyed by BD
/// address: the Class of Device from every result type, plus the EIR name
/// when one was advertised. Consumed after a successful pair so the
/// human-readable name ends up in flash alongside the link key, and so a
/// brand-new device gets a sensible default profile (keyboard vs. trackpad)
/// from its CoD.
///
/// This is a simple ring of recent entries — small and static, not a
/// long-lived database. Scans overwrite older entries as needed.
const MAX_CACHED_DEVICES: usize = 8;

#[derive(Clone, Copy)]
struct CachedDevice {
    addr: [u8; 6],
    cod: [u8; 3],
    name: [u8; 32],
    name_len: u8,
}

static SCAN_DEVICE_CACHE: BlockingMutex<
    CriticalSectionRawMutex,
    RefCell<heapless::Vec<CachedDevice, MAX_CACHED_DEVICES>>,
> = BlockingMutex::new(RefCell::new(heapless::Vec::new()));

/// Record a scanned device. A result without a name never clears a name
/// cached from an earlier EIR result for the same address.
fn cache_scan_device(addr: &[u8; 6], cod: &[u8], name: &[u8; 32], name_len: u8) {
    let mut cod3 = [0u8; 3];
    if cod.len() >= 3 {
        cod3.copy_from_slice(&cod[..3]);
    }
    SCAN_DEVICE_CACHE.lock(|c| {
        let mut cache = c.borrow_mut();
        for entry in cache.iter_mut() {
            if entry.addr == *addr {
                entry.cod = cod3;
                if name_len > 0 {
                    entry.name = *name;
                    entry.name_len = name_len;
                }
                return;
            }
        }
        let entry = CachedDevice {
            addr: *addr,
            cod: cod3,
            name: *name,
            name_len,
        };
        if cache.push(entry).is_err() {
            // Evict oldest (index 0) when full
            cache.remove(0);
            let _ = cache.push(entry);
        }
    });
}

fn lookup_scan_device(addr: &[u8; 6]) -> Option<CachedDevice> {
    SCAN_DEVICE_CACHE.lock(|c| c.borrow().iter().find(|e| e.addr == *addr).copied())
}

use super::slots;
use super::FlashMutex;
use crate::ble_hid::{HidReportEvent, HidReportType, HID_REPORT_CHANNEL};
use crate::ble_state::{ClassicCommand, CLASSIC_CMD_CHANNEL};
use crate::bonding;
use crate::device_profile::DeviceProfile;

// ============ Link Key Storage ============

/// In-memory link key store for Classic BT, backed by flash persistence.
/// Populated from flash at startup; new keys persisted after connect().
struct MemoryLinkKeyStore {
    keys: heapless::Vec<(bt_hci::param::BdAddr, bt_classic_host::LinkKeyInfo), 10>,
}

impl MemoryLinkKeyStore {
    fn new() -> Self {
        Self {
            keys: heapless::Vec::new(),
        }
    }

    /// Populate from loaded flash bonds.
    fn load_from_flash(&mut self, bonds: &[bonding::StoredClassicBond]) {
        for bond in bonds {
            let addr = bt_hci::param::BdAddr::new(bond.addr);
            let key_info = bt_classic_host::LinkKeyInfo {
                key: bond.link_key,
                key_type: bond.key_type,
            };
            let _ = self.keys.push((addr, key_info));
        }
    }
}

impl bt_classic_host::LinkKeyStore for MemoryLinkKeyStore {
    fn load(&self, addr: &bt_hci::param::BdAddr) -> Option<bt_classic_host::LinkKeyInfo> {
        self.keys
            .iter()
            .find(|(a, _)| a.raw() == addr.raw())
            .map(|(_, k)| k.clone())
    }

    fn store(&mut self, addr: &bt_hci::param::BdAddr, key: bt_classic_host::LinkKeyInfo) {
        // Update existing or insert new
        for (a, k) in self.keys.iter_mut() {
            if a.raw() == addr.raw() {
                *k = key;
                return;
            }
        }
        let _ = self.keys.push((*addr, key));
    }

    fn remove(&mut self, addr: &bt_hci::param::BdAddr) {
        if let Some(pos) = self.keys.iter().position(|(a, _)| a.raw() == addr.raw()) {
            self.keys.swap_remove(pos);
        }
    }
}

// ============ Helpers ============

/// Pick the profile for a Classic device that has no stored bond yet.
///
/// Keyboards (and keyboard/pointing combos) per the scanned Class of Device
/// get the `Keyboard` profile so the session runs in Boot Protocol. Anything
/// else keeps the historical default, Magic Trackpad 2 — the only Classic
/// pointing device with a dedicated flow. A generic Classic mouse can be
/// switched to boot mode afterwards with `set-profile <addr> 0 --classic`.
fn default_profile_for_new_device(addr: &[u8; 6]) -> DeviceProfile {
    match lookup_scan_device(addr) {
        Some(dev) if cod_has_keyboard(&dev.cod) => DeviceProfile::Keyboard,
        _ => DeviceProfile::MagicTrackpad,
    }
}

/// Tear down the ACL link and wait (briefly) for the controller to confirm.
///
/// Without an explicit HCI Disconnect the peer keeps the link alive until
/// its supervision timeout, and our next CreateConnection to it fails with
/// "connection already exists" for several seconds.
async fn disconnect_link<C>(controller: &C, handle: bt_hci::param::ConnHandle)
where
    C: bt_hci::controller::Controller
        + bt_hci::controller::ControllerCmdSync<bt_hci::cmd::link_control::Disconnect>,
{
    use bt_hci::cmd::link_control::Disconnect;
    use bt_hci::param::DisconnectReason;

    if let Err(e) = controller
        .exec(&Disconnect::new(
            handle,
            DisconnectReason::RemoteUserTerminatedConn,
        ))
        .await
    {
        warn!(
            "[classic] HCI Disconnect failed: {:?}",
            defmt::Debug2Format(&e)
        );
        return;
    }

    // Drain events until DisconnectionComplete (or give up after 2s so a
    // lost controller can't wedge the reconnect loop).
    let wait = async {
        let mut rx = [0u8; 259];
        loop {
            let rx_ref = &mut rx[..];
            match controller.read(rx_ref).await {
                Ok(bt_hci::ControllerToHostPacket::Event(evt))
                    if evt.kind == bt_hci::event::EventKind::DisconnectionComplete =>
                {
                    break;
                }
                Ok(_) => {}
                Err(_) => Timer::after_millis(10).await,
            }
        }
    };
    match embassy_time::with_timeout(Duration::from_secs(2), wait).await {
        Ok(()) => info!("[classic] Link disconnected"),
        Err(_) => warn!("[classic] Timed out waiting for DisconnectionComplete"),
    }
}

/// Forward a parsed Boot Protocol report to the USB task.
fn forward_boot_report(report: BootReport) {
    let mut event = HidReportEvent::new();
    event.slot_index = crate::ble_hid::CLASSIC_SLOT_INDEX;
    match report {
        BootReport::Keyboard(kb) => {
            // USB boot keyboard layout, byte for byte: [mods, reserved, k1..k6]
            event.report_type = HidReportType::Keyboard;
            event.profile = DeviceProfile::Keyboard;
            event.report_id = 0x01;
            event.data[..kb.len()].copy_from_slice(&kb);
            event.len = kb.len();
        }
        BootReport::Mouse {
            buttons,
            x,
            y,
            wheel,
        } => {
            // Standard 4-byte mouse layout handled by the Generic translator.
            event.report_type = HidReportType::Mouse;
            event.profile = DeviceProfile::Generic;
            event.report_id = 0x02;
            event.data[0] = buttons;
            event.data[1] = x as u8;
            event.data[2] = y as u8;
            event.data[3] = wheel as u8;
            event.len = 4;
        }
        BootReport::Unknown { report_id, len } => {
            debug!(
                "[classic] Ignoring boot-mode report id=0x{:02x} len={}",
                report_id, len
            );
            return;
        }
    }
    if HID_REPORT_CHANNEL.try_send(event).is_err() {
        debug!("[classic] HID channel full, dropping boot report");
    }
}

// ============ Classic BT Task ============

/// Classic Bluetooth task — connects to Classic HID devices.
///
/// Runs the full connection lifecycle: ACL → Auth → Encrypt → L2CAP → HIDP.
/// Forwards received HID reports to HID_REPORT_CHANNEL for USB translation.
pub async fn classic_bt_task<C>(controller: &C, flash_mutex: &FlashMutex)
where
    C: bt_hci::controller::Controller
        + bt_hci::controller::ControllerCmdSync<bt_hci::cmd::controller_baseband::SetEventMask>
        + bt_hci::controller::ControllerCmdSync<bt_hci::cmd::link_control::CreateConnection>
        + bt_hci::controller::ControllerCmdSync<bt_hci::cmd::link_control::Disconnect>
        + bt_hci::controller::ControllerCmdSync<bt_hci::cmd::link_control::AuthenticationRequested>
        + bt_hci::controller::ControllerCmdSync<bt_hci::cmd::link_control::SetConnectionEncryption>
        + bt_hci::controller::ControllerCmdSync<bt_hci::cmd::link_control::LinkKeyRequestReply>
        + bt_hci::controller::ControllerCmdSync<
            bt_hci::cmd::link_control::LinkKeyRequestNegativeReply,
        > + bt_hci::controller::ControllerCmdSync<bt_hci::cmd::link_control::PinCodeRequestReply>
        + bt_hci::controller::ControllerCmdSync<bt_hci::cmd::link_control::IoCapabilityRequestReply>
        + bt_hci::controller::ControllerCmdSync<
            bt_hci::cmd::link_control::UserConfirmationRequestReply,
        > + bt_hci::controller::ControllerCmdSync<
            bt_hci::cmd::link_control::UserPasskeyRequestNegativeReply,
        > + bt_hci::controller::ControllerCmdSync<bt_classic_host::link_policy::WriteLinkPolicySettings>
        + bt_hci::controller::ControllerCmdSync<bt_classic_host::link_policy::SniffMode>
        + bt_hci::controller::ControllerCmdSync<bt_classic_host::link_policy::SniffSubrating>
        + bt_hci::controller::ControllerCmdSync<bt_classic_host::link_policy::WriteInquiryMode>
        + bt_hci::controller::ControllerCmdSync<bt_classic_host::link_policy::WriteSimplePairingMode>
        + bt_hci::controller::ControllerCmdSync<bt_hci::cmd::link_control::Inquiry>
        + bt_hci::controller::ControllerCmdSync<bt_hci::cmd::link_control::InquiryCancel>
        + bt_hci::controller::ControllerCmdSync<bt_hci::cmd::link_control::AcceptConnectionRequest>
        + bt_hci::controller::ControllerCmdSync<bt_hci::cmd::link_control::RejectConnectionRequest>
        + bt_hci::controller::ControllerCmdSync<bt_classic_host::link_policy::WriteScanEnable>
        + bt_hci::controller::ControllerCmdSync<bt_classic_host::link_policy::ExitSniffMode>,
{
    info!("[classic] Classic BT task started");

    // Wait just long enough for trouble-host to finish its own init HCI
    // sequence (including its SetEventMask). We only need to cover the
    // init burst — not "hope no BLE connection lands here" — because the
    // BLE connection manager gates on CLASSIC_INIT_DONE below, so no LE
    // Create Connection can run until we've issued the merged mask.
    Timer::after_millis(300).await;

    // --- Fix event mask: trouble-host's SetEventMask disables Classic auth events
    // (LinkKeyRequest, PinCodeRequest, AuthenticationComplete). Re-send with
    // Classic events enabled so the controller generates them during pairing.
    {
        use bt_hci::cmd::controller_baseband::SetEventMask;
        use bt_hci::param::EventMask;

        let mask = EventMask::new()
            // trouble-host's events
            .enable_le_meta(true)
            .enable_conn_request(true)
            .enable_conn_complete(true)
            .enable_hardware_error(true)
            .enable_disconnection_complete(true)
            .enable_encryption_change_v1(true)
            .enable_encryption_key_refresh_complete(true)
            // Classic auth events
            .enable_authentication_complete(true)
            .enable_link_key_request(true)
            .enable_link_key_notification(true)
            .enable_pin_code_request(true)
            .enable_io_capability_request(true)
            .enable_io_capability_response(true)
            .enable_user_confirmation_request(true)
            // Passkey Entry (DisplayOnly host vs. keyboard): the controller
            // hands us the passkey to show in UserPasskeyNotification.
            .enable_user_passkey_notification(true)
            .enable_user_passkey_request(true)
            .enable_simple_pairing_complete(true)
            .enable_mode_change(true)
            .enable_inquiry_complete(true)
            .enable_inquiry_result(true)
            // Required when WriteInquiryMode is set to 1 (RSSI) or 2 (EIR):
            // the controller still emits these events, but they're gated by
            // these mask bits. Without them inquiries return zero responses.
            .enable_inquiry_result_with_rssi(true)
            .enable_ext_inquiry_result(true)
            // Needed if we ever want to issue RemoteNameRequest as a fallback.
            .enable_remote_name_request_complete(true);

        match embassy_time::with_timeout(
            INIT_CMD_TIMEOUT,
            controller.exec(&SetEventMask::new(mask)),
        )
        .await
        {
            Ok(Ok(_)) => info!("[classic] Event mask updated with Classic events"),
            Ok(Err(e)) => warn!(
                "[classic] Failed to set event mask: {:?}",
                defmt::Debug2Format(&e)
            ),
            Err(_) => warn!("[classic] SetEventMask timed out"),
        }
    }

    // --- Enable Secure Simple Pairing (required for EIR) ---
    // The CYW43439 will not emit Extended Inquiry Result events unless SSP is
    // enabled, even after WriteInquiryMode(2). This was almost certainly the
    // missing piece in the previous "modes 1 and 2 return zero results" attempt.
    {
        use bt_classic_host::link_policy::WriteSimplePairingMode;
        match embassy_time::with_timeout(
            INIT_CMD_TIMEOUT,
            controller.exec(&WriteSimplePairingMode::new(1)),
        )
        .await
        {
            Ok(Ok(_)) => info!("[classic] Simple Pairing Mode enabled"),
            Ok(Err(e)) => warn!(
                "[classic] WriteSimplePairingMode failed: {:?}",
                defmt::Debug2Format(&e)
            ),
            Err(_) => warn!("[classic] WriteSimplePairingMode timed out"),
        }
    }

    // --- Switch inquiry result format to Extended Inquiry Result ---
    // Mode 0 = standard (no RSSI/EIR), Mode 1 = with RSSI, Mode 2 = EIR.
    // The existing ExtendedInquiryResult handler already parses EIR for the
    // device name (AD types 0x08/0x09), so once the controller starts emitting
    // these events scan results will include both RSSI and the device name.
    {
        use bt_classic_host::link_policy::WriteInquiryMode;
        match embassy_time::with_timeout(
            INIT_CMD_TIMEOUT,
            controller.exec(&WriteInquiryMode::new(2)),
        )
        .await
        {
            Ok(Ok(_)) => info!("[classic] Inquiry mode set to 2 (EIR)"),
            Ok(Err(e)) => warn!(
                "[classic] WriteInquiryMode(2) failed: {:?}",
                defmt::Debug2Format(&e)
            ),
            Err(_) => warn!("[classic] WriteInquiryMode timed out"),
        }
    }

    // --- Enable page scan so bonded devices can reconnect on their own ---
    // A Classic HID device with HIDReconnectInitiate (every keyboard) does
    // not sit page-scanning after a link loss: it sleeps, and when a key is
    // pressed it pages *the host*. Without page scan those pages go
    // unanswered and the keyboard never comes back. Page scan only — the
    // bridge does not need to be discoverable.
    {
        use bt_classic_host::link_policy::{WriteScanEnable, SCAN_ENABLE_PAGE};
        match embassy_time::with_timeout(
            INIT_CMD_TIMEOUT,
            controller.exec(&WriteScanEnable::new(SCAN_ENABLE_PAGE)),
        )
        .await
        {
            Ok(Ok(_)) => info!("[classic] Page scan enabled (connectable)"),
            Ok(Err(e)) => warn!(
                "[classic] WriteScanEnable failed: {:?}",
                defmt::Debug2Format(&e)
            ),
            Err(_) => warn!("[classic] WriteScanEnable timed out"),
        }
    }

    // Release the BLE manager: mask reconfiguration is done, so any LE
    // Create Connection from here on is safe. Do this unconditionally,
    // even on SetEventMask failure — otherwise BLE would deadlock waiting
    // on a gate that never opens.
    CLASSIC_INIT_DONE.signal(());

    // --- Create resources with flash-backed link key store ---
    let mut link_key_store = MemoryLinkKeyStore::new();
    {
        let mut f = flash_mutex.lock().await;
        let bonds = bonding::load_classic_bonds(&mut f).await;
        link_key_store.load_from_flash(&bonds);
    }
    info!(
        "[classic] Loaded {} link key(s) from flash",
        link_key_store.keys.len()
    );
    let link_keys = RefCell::new(link_key_store);
    let mut resources = HostResources::<1>::new();

    // --- Main Classic connection loop (reconnects on disconnect) ---
    'connect: loop {
        resources.reset();
        let mut runner = ClassicRunner::new(controller, &mut resources, &link_keys);

        // --- Resolve target address: auto-connect bond, or wait for command ---
        // `inbound` is true when the peer paged us and we accepted its
        // ConnectionRequest; false when we page the peer ourselves.
        let (target_addr, inbound) = {
            // Re-read classic bonds from flash each cycle so that clears/stores
            // take effect without a reboot.
            let auto_bond_info = {
                let mut f = flash_mutex.lock().await;
                let bonds = bonding::load_classic_bonds(&mut f).await;
                bonds
                    .iter()
                    .find(|b| b.auto_connect)
                    .map(|b| (b.addr, b.profile_id))
            };

            // Only the Magic Trackpad 2 is paged by us: it stays page-scannable
            // and does not reconnect on its own. Keyboards and other boot-mode
            // devices reconnect by paging the host, so for them we listen.
            let page_target = auto_bond_info.filter(|(_, profile_id)| {
                !DeviceProfile::from_id(*profile_id).uses_classic_boot_protocol()
            });

            if let Some((addr_bytes, profile_id)) = page_target {
                let addr = bt_hci::param::BdAddr::new(addr_bytes);
                info!(
                    "[classic] Auto-connecting to bonded device: {:?} (profile: {:?})",
                    addr,
                    DeviceProfile::from_id(profile_id)
                );
                (addr, false)
            } else {
                // Idle: wait for a Connect command from RPC, or for a bonded
                // device to page us (ConnectionRequest event).
                match auto_bond_info {
                    Some((addr_bytes, profile_id)) => info!(
                        "[classic] Bonded {:?} ({:?}) reconnects on its own; listening (press a key)",
                        addr_bytes,
                        DeviceProfile::from_id(profile_id)
                    ),
                    None => info!(
                        "[classic] No auto-connect Classic bond. Waiting for connect command..."
                    ),
                }
                loop {
                    let mut idle_rx = [0u8; 259];
                    match select(
                        CLASSIC_CMD_CHANNEL.receive(),
                        controller.read(&mut idle_rx[..]),
                    )
                    .await
                    {
                        Either::First(ClassicCommand::Connect { address }) => {
                            let addr = bt_hci::param::BdAddr::new(address);
                            info!("[classic] Connect command received for {:?}", addr);
                            break (addr, false);
                        }
                        Either::First(ClassicCommand::Scan) => {
                            info!("[classic] Starting Inquiry scan...");
                            crate::rpc_log::info("Classic Inquiry scan starting (~10s)...");

                            // GIAC LAP = 0x9E8B33, duration 23 (~29.4s), unlimited responses.
                            // Matches CLI's default 30s scan timeout.
                            match controller
                                .exec(&bt_hci::cmd::link_control::Inquiry::new(
                                    [0x33, 0x8B, 0x9E],
                                    23,
                                    0,
                                ))
                                .await
                            {
                                Ok(_) => {
                                    // Read Inquiry events until InquiryComplete or ScanStop.
                                    // With WriteInquiryMode(2) + WriteSimplePairingMode(1) issued
                                    // at task startup, the controller should emit
                                    // ExtendedInquiryResult events containing RSSI + EIR (name).
                                    let mut rx = [0u8; 259];
                                    let rx_ref = &mut rx[..];
                                    let mut inquiry_done = false;
                                    while !inquiry_done {
                                        match select(
                                            controller.read(rx_ref),
                                            CLASSIC_CMD_CHANNEL.receive(),
                                        )
                                        .await
                                        {
                                            Either::Second(ClassicCommand::ScanStop) => {
                                                info!("[classic] Inquiry cancelled by user");
                                                let _ = controller
                                                .exec(
                                                    &bt_hci::cmd::link_control::InquiryCancel::new(),
                                                )
                                                .await;
                                                crate::rpc_log::info("Classic Inquiry cancelled");
                                                inquiry_done = true;
                                            }
                                            Either::Second(cmd) => {
                                                // Non-stop command during inquiry — will be
                                                // handled after inquiry completes. Re-send it.
                                                let _ = CLASSIC_CMD_CHANNEL.try_send(cmd);
                                            }
                                            Either::First(read_result) => {
                                                match read_result {
                                                    Ok(bt_hci::ControllerToHostPacket::Event(
                                                        evt,
                                                    )) => {
                                                        match evt.kind {
                                                bt_hci::event::EventKind::InquiryComplete => {
                                                    info!("[classic] Inquiry complete");
                                                    crate::rpc_log::info(
                                                        "Classic Inquiry scan complete",
                                                    );
                                                    inquiry_done = true;
                                                }
                                                bt_hci::event::EventKind::InquiryResult => {
                                                    // Standard: per entry = 14 bytes (addr6+psrm1+reserved2+cod3+clock2)
                                                    let data = evt.data;
                                                    if !data.is_empty() {
                                                        let n = data[0] as usize;
                                                        for i in 0..n {
                                                            let off = 1 + i * 14;
                                                            if off + 14 <= data.len() {
                                                                let mut addr = [0u8; 6];
                                                                addr.copy_from_slice(&data[off..off + 6]);
                                                                // CoD at off+9 (after addr6+psrm1+reserved2)
                                                                let cod = &data[off + 9..off + 12];
                                                                let is_hid = cod_is_peripheral(cod);
                                                                info!("[classic] Found: {:02x} CoD={:02x} hid={}", addr, cod, is_hid);
                                                                cache_scan_device(&addr, cod, &[0u8; 32], 0);
                                                                let _ = crate::ble_state::BLE_EVENT_CHANNEL.try_send(
                                                                    crate::ble_state::BleEvent::ScanResult(
                                                                        crate::ble_state::ScanResultData {
                                                                            address: addr,
                                                                            addr_kind: 0,
                                                                            name: [0u8; 32],
                                                                            name_len: 0,
                                                                            rssi: -127,
                                                                            is_hid,
                                                                            transport_type: crate::ble_state::TransportType::Classic,
                                                                        },
                                                                    ),
                                                                );
                                                            }
                                                        }
                                                    }
                                                }
                                                bt_hci::event::EventKind::InquiryResultWithRssi => {
                                                    // With RSSI: per entry = 14 bytes (addr6+psrm1+reserved1+cod3+clock2+rssi1)
                                                    let data = evt.data;
                                                    if !data.is_empty() {
                                                        let n = data[0] as usize;
                                                        for i in 0..n {
                                                            let off = 1 + i * 14;
                                                            if off + 14 <= data.len() {
                                                                let mut addr = [0u8; 6];
                                                                addr.copy_from_slice(&data[off..off + 6]);
                                                                // CoD at off+8 (after addr6+psrm1+reserved1)
                                                                let cod = &data[off + 8..off + 11];
                                                                let is_hid = cod_is_peripheral(cod);
                                                                let rssi = data[off + 13] as i8;
                                                                info!("[classic] Found: {:02x} RSSI={} CoD={:02x} hid={}", addr, rssi, cod, is_hid);
                                                                cache_scan_device(&addr, cod, &[0u8; 32], 0);
                                                                let _ = crate::ble_state::BLE_EVENT_CHANNEL.try_send(
                                                                    crate::ble_state::BleEvent::ScanResult(
                                                                        crate::ble_state::ScanResultData {
                                                                            address: addr,
                                                                            addr_kind: 0,
                                                                            name: [0u8; 32],
                                                                            name_len: 0,
                                                                            rssi,
                                                                            is_hid,
                                                                            transport_type: crate::ble_state::TransportType::Classic,
                                                                        },
                                                                    ),
                                                                );
                                                            }
                                                        }
                                                    }
                                                }
                                                bt_hci::event::EventKind::ExtendedInquiryResult => {
                                                    // EIR: data[0]=num, data[1..7]=addr, data[7]=psrm,
                                                    // data[8]=reserved, data[9..12]=cod, data[12..14]=clock,
                                                    // data[14]=rssi, data[15..]=eir_data
                                                    let data = evt.data;
                                                    if data.len() >= 15 {
                                                        let mut addr = [0u8; 6];
                                                        addr.copy_from_slice(&data[1..7]);
                                                        // CoD at data[9..12]
                                                        let cod = &data[9..12];
                                                        let is_hid = cod_is_peripheral(cod);
                                                        let rssi = data[14] as i8;
                                                        // Parse EIR for device name
                                                        let mut name = [0u8; 32];
                                                        let mut name_len = 0u8;
                                                        if data.len() > 15 {
                                                            let eir = &data[15..];
                                                            let mut pos = 0;
                                                            while pos + 1 < eir.len() {
                                                                let len = eir[pos] as usize;
                                                                if len == 0 { break; }
                                                                let ad_type = eir[pos + 1];
                                                                if (ad_type == 0x08 || ad_type == 0x09) && len > 1 {
                                                                    let n = (len - 1).min(name.len());
                                                                    let end = (pos + 2 + n).min(eir.len());
                                                                    let actual = end - (pos + 2);
                                                                    name[..actual].copy_from_slice(&eir[pos + 2..end]);
                                                                    name_len = actual as u8;
                                                                }
                                                                pos += 1 + len;
                                                            }
                                                        }
                                                        info!(
                                                            "[classic] Found: {:02x} rssi={} name_len={} CoD={:02x} hid={}",
                                                            addr, rssi, name_len, cod, is_hid
                                                        );
                                                        cache_scan_device(&addr, cod, &name, name_len);
                                                        let _ = crate::ble_state::BLE_EVENT_CHANNEL.try_send(
                                                            crate::ble_state::BleEvent::ScanResult(
                                                                crate::ble_state::ScanResultData {
                                                                    address: addr,
                                                                    addr_kind: 0,
                                                                    name,
                                                                    name_len,
                                                                    rssi,
                                                                    is_hid,
                                                                    transport_type: crate::ble_state::TransportType::Classic,
                                                                },
                                                            ),
                                                        );
                                                    }
                                                }
                                                // NoCP is shared with BLE via the mux's "Both" dispatch
                                                // and shows up here as noise whenever a BLE link is active.
                                                bt_hci::event::EventKind::NumberOfCompletedPackets => {}
                                                other => {
                                                    info!(
                                                        "[classic] Inquiry: unhandled event {:?} len={}",
                                                        other, evt.data.len()
                                                    );
                                                }
                                            }
                                                    }
                                                    Ok(_) => {}
                                                    Err(_) => {
                                                        Timer::after_millis(10).await;
                                                    }
                                                } // match read_result
                                            } // Either::First
                                        } // match select
                                    } // while !inquiry_done
                                }
                                Err(e) => {
                                    warn!(
                                        "[classic] Inquiry failed: {:?}",
                                        defmt::Debug2Format(&e)
                                    );
                                    crate::rpc_log::error("Classic Inquiry failed");
                                }
                            }
                        }
                        Either::First(ClassicCommand::ClearBond { address }) => {
                            let addr = bt_hci::param::BdAddr::new(address);
                            use bt_classic_host::LinkKeyStore;
                            link_keys.borrow_mut().remove(&addr);
                            info!("[classic] ClearBond: dropped link key for {:?}", addr);
                        }
                        Either::First(ClassicCommand::ScanStop) => {}
                        Either::First(ClassicCommand::Disconnect) => {}
                        // Nothing connected; the new profile is read from
                        // flash when the next session starts.
                        Either::First(ClassicCommand::UpdateProfile { .. }) => {}
                        Either::Second(Ok(bt_hci::ControllerToHostPacket::Event(evt)))
                            if evt.kind == bt_hci::event::EventKind::ConnectionRequest =>
                        {
                            // [bdaddr(6), class_of_device(3), link_type(1)]
                            if evt.data.len() >= 10 {
                                let mut a = [0u8; 6];
                                a.copy_from_slice(&evt.data[0..6]);
                                let addr = bt_hci::param::BdAddr::new(a);
                                let link_type = evt.data[9];
                                let bonded = {
                                    use bt_classic_host::LinkKeyStore;
                                    link_keys.borrow().load(&addr).is_some()
                                };
                                // Only bonded peers on an ACL link get in; anyone
                                // else is told no (we're not discoverable, so this
                                // is rare — a device we un-bonded, typically).
                                if link_type == 0x01 && bonded {
                                    info!(
                                        "[classic] Inbound connection request from bonded {:?}",
                                        addr
                                    );
                                    crate::rpc_log::info("Bonded Classic device reconnecting");
                                    break (addr, true);
                                }
                                info!(
                                    "[classic] Rejecting inbound connection from {:?} (link_type={}, bonded={})",
                                    addr, link_type, bonded
                                );
                                use bt_hci::cmd::link_control::RejectConnectionRequest;
                                use bt_hci::param::RejectReason;
                                let reason = if bonded {
                                    RejectReason::LimitedResources
                                } else {
                                    RejectReason::UnacceptableBdAddr
                                };
                                if let Err(e) = controller
                                    .exec(&RejectConnectionRequest::new(addr, reason))
                                    .await
                                {
                                    warn!(
                                        "[classic] RejectConnectionRequest failed: {:?}",
                                        defmt::Debug2Format(&e)
                                    );
                                }
                            }
                        }
                        // Other events (NumberOfCompletedPackets from the BLE
                        // side, mode changes for links we don't own) are noise.
                        Either::Second(Ok(_)) => {}
                        Either::Second(Err(_)) => {
                            Timer::after_millis(10).await;
                        }
                    }
                }
            }
        };

        // --- Resolve the profile before connecting ---
        // Stored bond wins; a brand-new device gets a default from the CoD
        // seen during the scan (keyboard → Boot Protocol, else Magic Trackpad).
        let addr_bytes: [u8; 6] = target_addr.raw().try_into().unwrap_or([0u8; 6]);
        let mut classic_profile_id = {
            let mut f = flash_mutex.lock().await;
            let bonds = bonding::load_classic_bonds(&mut f).await;
            bonds
                .iter()
                .find(|b| b.addr == addr_bytes)
                .map(|b| b.profile_id)
                .unwrap_or_else(|| default_profile_for_new_device(&addr_bytes).to_id())
        };
        let has_link_key = {
            use bt_classic_host::LinkKeyStore;
            link_keys.borrow().load(&target_addr).is_some()
        };
        info!(
            "[classic] Target {:?} profile={:?} bonded={}",
            target_addr,
            DeviceProfile::from_id(classic_profile_id),
            has_link_key
        );
        if !has_link_key {
            crate::rpc_log::info(
                "Pairing: no PIN needed (Just Works). Keep the device in pairing mode.",
            );
        }

        // --- Connect with retry ---
        // The remote device may still think it's connected from a previous
        // session (link supervision timeout not yet expired). Retry a few
        // times with delays.
        //
        // Pairing normally uses "Just Works" (we declare NoInputNoOutput, so
        // no PIN is ever asked for). Some keyboards insist on MITM protection
        // and refuse that; if pairing itself is rejected we retry as a
        // DisplayOnly host, which makes the controller generate a 6-digit
        // passkey for the user to type on the keyboard. The passkey is
        // surfaced through `on_pairing_prompt` to the CLI/web UI.
        let handle = if inbound {
            // The bonded device paged us (a key press after link loss). Its
            // ConnectionRequest is accepted at HCI level here; the peer then
            // authenticates with the stored link key and encrypts. Bounded so
            // a peer that stalls half-way can't wedge the task.
            runner.set_io_capability(bt_hci::param::IoCapability::NoInputNoOutput);
            runner.set_pairing_prompt_handler(Some(on_pairing_prompt));
            let _ = crate::ble_state::BLE_EVENT_CHANNEL.try_send(
                crate::ble_state::BleEvent::StateChanged(
                    crate::protocol::ConnectionState::Connecting,
                ),
            );
            match embassy_time::with_timeout(Duration::from_secs(15), runner.accept(&target_addr))
                .await
            {
                Ok(Ok(h)) => {
                    info!("[classic] Inbound link encrypted! Handle={}", h.raw());
                    let _ = crate::ble_state::BLE_EVENT_CHANNEL
                        .try_send(crate::ble_state::BleEvent::PairingComplete);
                    h
                }
                Ok(Err(e)) => {
                    warn!(
                        "[classic] Inbound connection failed: {:?}",
                        defmt::Debug2Format(&e)
                    );
                    if let Some(h) = runner.active_handle() {
                        disconnect_link(controller, h).await;
                    }
                    Timer::after_secs(1).await;
                    continue 'connect;
                }
                Err(_) => {
                    warn!("[classic] Timed out waiting for inbound link to encrypt");
                    if let Some(h) = runner.active_handle() {
                        disconnect_link(controller, h).await;
                    }
                    continue 'connect;
                }
            }
        } else {
            const MAX_RETRIES: u8 = 5;
            let mut attempt = 0u8;
            let mut passkey_mode = false;
            loop {
                attempt += 1;
                runner.set_io_capability(if passkey_mode {
                    bt_hci::param::IoCapability::DisplayOnly
                } else {
                    bt_hci::param::IoCapability::NoInputNoOutput
                });
                runner.set_pairing_prompt_handler(Some(on_pairing_prompt));
                info!(
                    "[classic] Connecting (attempt {}/{}, passkey_mode={})",
                    attempt, MAX_RETRIES, passkey_mode
                );
                let _ = crate::ble_state::BLE_EVENT_CHANNEL.try_send(
                    crate::ble_state::BleEvent::StateChanged(
                        crate::protocol::ConnectionState::Connecting,
                    ),
                );
                match runner.connect(&target_addr).await {
                    Ok(h) => {
                        info!("[classic] Connected and encrypted! Handle={}", h.raw());
                        let _ = crate::ble_state::BLE_EVENT_CHANNEL
                            .try_send(crate::ble_state::BleEvent::PairingComplete);
                        break h;
                    }
                    Err(e) => {
                        warn!(
                            "[classic] Connection attempt {} failed: {:?}",
                            attempt,
                            defmt::Debug2Format(&e)
                        );
                        let pairing_refused = !has_link_key
                            && matches!(
                                e,
                                bt_classic_host::Error::AuthenticationFailed
                                    | bt_classic_host::Error::EncryptionFailed
                                    | bt_classic_host::Error::Disconnected
                            );
                        if pairing_refused && !passkey_mode {
                            passkey_mode = true;
                            info!("[classic] Pairing refused; switching to passkey entry");
                            crate::rpc_log::warn(
                                "Just Works pairing refused; retrying with passkey entry",
                            );
                        }
                        if attempt >= MAX_RETRIES {
                            warn!(
                                "[classic] All {} attempts failed, will retry in 30s",
                                MAX_RETRIES
                            );
                            let _ = crate::ble_state::BLE_EVENT_CHANNEL
                                .try_send(crate::ble_state::BleEvent::PairingFailed);
                            Timer::after_secs(30).await;
                            continue 'connect;
                        }
                        Timer::after_secs(5).await;
                    }
                }
            }
        };

        // --- Mark Classic device as connected for status reporting ---
        slots::set_classic_connected(&addr_bytes, classic_profile_id);

        // --- Persist link key to flash after successful connect ---
        {
            let key_info = {
                use bt_classic_host::LinkKeyStore;
                link_keys.borrow().load(&target_addr)
            };
            if let Some(ki) = key_info {
                let (scan_name, scan_name_len) = lookup_scan_device(&addr_bytes)
                    .map(|d| (d.name, d.name_len))
                    .unwrap_or(([0u8; 32], 0));
                let mut f = flash_mutex.lock().await;
                match bonding::store_classic_bond(
                    &mut f,
                    &addr_bytes,
                    &ki.key,
                    ki.key_type,
                    classic_profile_id,
                    true, // auto_connect on first pairing
                    &scan_name,
                    scan_name_len,
                )
                .await
                {
                    Ok(slot) => {
                        info!("[classic] Bond persisted to flash slot {}", slot);
                        let _ = crate::ble_state::BLE_EVENT_CHANNEL.try_send(
                            crate::ble_state::BleEvent::BondStored {
                                address: addr_bytes,
                                profile_id: classic_profile_id,
                            },
                        );
                    }
                    Err(_) => warn!("[classic] Failed to persist bond to flash"),
                }
            }
        }

        let profile = DeviceProfile::from_id(classic_profile_id);
        let boot_mode = profile.uses_classic_boot_protocol();

        // --- Link policy / sniff mode ---
        {
            use bt_classic_host::link_policy::{
                SniffMode, SniffSubrating, WriteLinkPolicySettings, LINK_POLICY_ENABLE_SNIFF,
            };

            // Enable sniff mode in link policy so the peripheral may enter it.
            match controller
                .exec(&WriteLinkPolicySettings::new(
                    handle,
                    LINK_POLICY_ENABLE_SNIFF,
                ))
                .await
            {
                Ok(_) => info!("[classic] Link policy: sniff enabled"),
                Err(e) => warn!(
                    "[classic] Failed to set link policy: {:?}",
                    defmt::Debug2Format(&e)
                ),
            }

            // Magic Trackpad 2 only: force a short sniff interval for steady
            // report delivery. Without sniff, BT Classic delivers HID reports
            // in bursts (3-5 reports per burst, 32-44ms gaps). Sniff mode
            // forces regular polling at ~91Hz (11.25ms interval), matching
            // the real MT2's native USB report rate.
            //
            // Keyboards and mice manage their own sniff schedule; forcing an
            // 11.25ms interval on a keyboard would only drain its battery.
            if !boot_mode {
                // Request sniff mode: ~91Hz (11.25ms = 18 slots of 0.625ms)
                // sniff_attempt=4: listen for 4 slots per sniff interval
                // sniff_timeout=1: minimal extra window after receiving
                match controller.exec(&SniffMode::new(handle, 18, 18, 4, 1)).await {
                    Ok(_) => info!("[classic] Sniff mode requested (interval=18 slots / 11.25ms)"),
                    Err(e) => warn!(
                        "[classic] Failed to request sniff mode: {:?}",
                        defmt::Debug2Format(&e)
                    ),
                }

                // Layer Sniff Subrating on top of the base sniff interval so the
                // link manager can stretch the effective interval during idle.
                // max_latency=800 slots = 500ms: the peer may skip up to ~44 base
                // sniff slots between listens when no data is flowing, cutting
                // peripheral radio-on time substantially. Traffic collapses the
                // subrating back to the base 11.25ms interval automatically, so
                // active-use latency is unchanged.
                match controller
                    .exec(&SniffSubrating::new(handle, 800, 0, 0))
                    .await
                {
                    Ok(_) => info!("[classic] Sniff subrating enabled (max_latency=800 / 500ms)"),
                    // Many HID peers (including the Magic Trackpad 2) don't implement
                    // sniff subrating; the base sniff interval still applies.
                    Err(e) => info!(
                        "[classic] Sniff subrating not supported by peer: {:?}",
                        defmt::Debug2Format(&e)
                    ),
                }
            } else {
                // Keyboards pick their own sniff interval. Offer sniff
                // subrating so an idle keyboard can stretch it (up to 500ms)
                // without changing the base interval; traffic collapses it
                // back automatically. Latency while typing is handled by
                // leaving sniff on input (see the report loop).
                match controller
                    .exec(&SniffSubrating::new(handle, 800, 0, 0))
                    .await
                {
                    Ok(_) => info!("[classic] Sniff subrating offered (max_latency=800 / 500ms)"),
                    Err(e) => info!(
                        "[classic] Sniff subrating not supported by peer: {:?}",
                        defmt::Debug2Format(&e)
                    ),
                }
            }
        }

        // --- Open L2CAP HID channels ---
        let mut l2cap = L2capState::<4>::new(handle);
        let mut hid = HidClient::new();

        if inbound {
            // A device that reconnects on its own also opens both HID
            // channels itself (HID profile: the reconnect initiator opens
            // L2CAP). Accept its requests instead of opening our own.
            l2cap.accept_psm(bt_classic_host::hidp::PSM_HID_CONTROL);
            l2cap.accept_psm(bt_classic_host::hidp::PSM_HID_INTERRUPT);
            info!("[classic] Waiting for the device to open its HID L2CAP channels...");
        } else if let Err(e) = hid.open_channels(&mut l2cap, controller).await {
            error!(
                "[classic] Failed to open HID channels: {:?}",
                defmt::Debug2Format(&e)
            );
            disconnect_link(controller, handle).await;
            slots::set_classic_disconnected();
            Timer::after_secs(5).await;
            continue 'connect;
        }

        // --- Run L2CAP event loop until HID channels are open ---
        info!("[classic] Waiting for HID channels to open...");
        let mut acl_buf = [0u8; 512];
        let mut setup_failed = false;
        let setup_deadline = Instant::now() + Duration::from_secs(10);
        loop {
            if inbound {
                hid.adopt_channels(&l2cap);
            }
            if hid.is_ready(&l2cap) {
                break;
            }
            if Instant::now() > setup_deadline {
                error!("[classic] Timeout waiting for HID channels");
                disconnect_link(controller, handle).await;
                setup_failed = true;
                break;
            }
            let mut rx = [0u8; 259];
            let rx_ref = &mut rx[..];
            // Bounded read so the deadline above is checked even when the
            // peer goes quiet without dropping the link.
            match embassy_time::with_timeout(Duration::from_millis(500), controller.read(rx_ref))
                .await
            {
                Ok(Ok(bt_hci::ControllerToHostPacket::Acl(_acl))) => {
                    // rx[0] = HCI type indicator (0x02); ACL header starts at rx[1]
                    let handle_and_flags = u16::from_le_bytes([rx[1], rx[2]]);
                    let data_len = u16::from_le_bytes([rx[3], rx[4]]) as usize;
                    let acl_data = &rx[5..5 + data_len.min(rx.len() - 5)];

                    if let Err(e) = l2cap
                        .process_acl(controller, handle_and_flags, acl_data, &mut acl_buf)
                        .await
                    {
                        warn!(
                            "[classic] L2CAP error during setup: {:?}",
                            defmt::Debug2Format(&e)
                        );
                    }
                }
                Ok(Ok(bt_hci::ControllerToHostPacket::Event(event)))
                    if event.kind == bt_hci::event::EventKind::DisconnectionComplete =>
                {
                    error!("[classic] Disconnected during HID channel setup");
                    setup_failed = true;
                    break;
                }
                Ok(Ok(_)) => {} // Ignore other non-ACL during channel setup
                Ok(Err(_)) => {
                    Timer::after_millis(10).await;
                }
                Err(_timeout) => {}
            }
        }
        if setup_failed {
            slots::set_classic_disconnected();
            Timer::after_secs(5).await;
            continue 'connect;
        }

        // --- Per-profile session setup ---
        if boot_mode {
            info!("[classic] HID channels open! Selecting Boot Protocol...");
            // Boot Protocol gives fixed keyboard/mouse report layouts we can
            // parse without the SDP HID descriptor. A device that lacks boot
            // mode answers with a HANDSHAKE error and stays in Report
            // Protocol; most keyboards use the same layout for Report ID 1
            // there too, so input still works.
            if let Err(e) = hid.set_protocol_boot(&l2cap, controller).await {
                warn!(
                    "[classic] SET_PROTOCOL(Boot) failed: {:?}",
                    defmt::Debug2Format(&e)
                );
            }
            crate::rpc_log::info("Classic HID device ready (boot protocol)");
        } else {
            info!("[classic] HID channels open! Activating multitouch...");

            // --- Activate Magic Trackpad 2 multitouch ---
            // BT Classic MT enable: SET_REPORT(Feature, report_id=0xF1, data={0x02, 0x01})
            // Matches the Linux kernel's magicmouse_bt_enable() exactly.
            if let Err(e) = hid
                .set_report(&l2cap, controller, ReportType::Feature, 0xF1, &[0x02, 0x01])
                .await
            {
                warn!(
                    "[classic] Failed to enable multitouch: {:?}",
                    defmt::Debug2Format(&e)
                );
            } else {
                info!("[classic] Multitouch enabled!");
            }

            // --- Initial battery probe (Report ID 0x90, Input) ---
            // Real MT2 responds with 2 bytes: [flags, capacity] — see the IF0 HID
            // descriptor in notes/magic-mouse (Power Device / Battery System collection).
            // Response arrives asynchronously on the control channel and is decoded
            // in the report loop below. Subsequent polls are driven by `battery_ticker`.
            if let Err(e) = hid
                .get_report(&l2cap, controller, ReportType::Input, 0x90)
                .await
            {
                warn!(
                    "[classic] Battery GET_REPORT failed: {:?}",
                    defmt::Debug2Format(&e)
                );
            }
        }

        // --- Main HID report loop ---
        info!("[classic] === CLASSIC HID SESSION ACTIVE ({}) ===", profile);
        let _ = crate::ble_state::BLE_EVENT_CHANNEL.try_send(
            crate::ble_state::BleEvent::StateChanged(crate::protocol::ConnectionState::Connected),
        );

        // Poll MT2 battery every 60s (matches hid-magicmouse.c USB_BATTERY_TIMEOUT_SEC).
        // Boot-mode devices have no battery report we can read; the tick is
        // ignored for them.
        let mut battery_ticker = Ticker::every(Duration::from_secs(60));

        // Whether we tear the link down ourselves (user command) vs. the
        // peer/controller dropping it.
        let mut local_disconnect = false;

        // Sniff tracking (boot-mode devices). A keyboard idling in sniff
        // delivers each key only at a sniff anchor point, which reads as
        // typing lag when its interval is long. Like Linux and Windows, we
        // leave sniff as soon as input arrives; the device re-enters it on
        // its own idle timer. `unsniff_pending` stops us re-issuing the
        // command on every packet until the ModeChange confirms it.
        let mut in_sniff = false;
        let mut unsniff_pending = false;

        let mut report = bt_classic_host::HidReport::new();
        loop {
            let mut rx = [0u8; 259];
            let rx_ref = &mut rx[..];
            match select4(
                controller.read(rx_ref),
                CLASSIC_CMD_CHANNEL.receive(),
                battery_ticker.next(),
                crate::ble_hid::KEYBOARD_LED_SIGNAL.wait(),
            )
            .await
            {
                Either4::Third(()) => {
                    if boot_mode {
                        continue;
                    }
                    // Periodic MT2 battery poll
                    if let Err(e) = hid
                        .get_report(&l2cap, controller, ReportType::Input, 0x90)
                        .await
                    {
                        warn!(
                            "[classic] Battery poll failed: {:?}",
                            defmt::Debug2Format(&e)
                        );
                    }
                    continue;
                }
                Either4::Fourth(leds) => {
                    // Host changed Caps/Num/Scroll Lock: mirror it on the
                    // keyboard's LEDs via a boot-protocol Output report.
                    if boot_mode {
                        if let Err(e) = hid
                            .send_output_report(&l2cap, controller, 0x01, &[leds])
                            .await
                        {
                            warn!(
                                "[classic] LED output report failed: {:?}",
                                defmt::Debug2Format(&e)
                            );
                        }
                    }
                    continue;
                }
                Either4::Second(ClassicCommand::Disconnect) => {
                    info!("[classic] Disconnect command received");
                    local_disconnect = true;
                    break;
                }
                Either4::Second(ClassicCommand::ClearBond { address }) => {
                    let addr = bt_hci::param::BdAddr::new(address);
                    use bt_classic_host::LinkKeyStore;
                    link_keys.borrow_mut().remove(&addr);
                    info!("[classic] ClearBond: dropped link key for {:?}", addr);
                    if addr.raw() == target_addr.raw() {
                        info!("[classic] ClearBond targets active device, disconnecting");
                        local_disconnect = true;
                        break;
                    }
                    continue;
                }
                Either4::Second(ClassicCommand::UpdateProfile {
                    address,
                    profile_id,
                }) => {
                    if address != addr_bytes {
                        continue;
                    }
                    let new_profile = DeviceProfile::from_id(profile_id);
                    classic_profile_id = profile_id;
                    slots::CLASSIC_PROFILE.store(profile_id, Ordering::Relaxed);
                    if new_profile.uses_classic_boot_protocol() != boot_mode {
                        // The HID session setup differs (boot vs. MT2 flow):
                        // reconnect so the new profile takes effect now.
                        info!(
                            "[classic] Profile changed to {:?}, reconnecting to apply",
                            new_profile
                        );
                        crate::rpc_log::info("Profile changed, reconnecting Classic device");
                        local_disconnect = true;
                        break;
                    }
                    continue;
                }
                Either4::Second(_) => {
                    // Ignore other commands (Scan/Connect/ScanStop) while connected
                    continue;
                }
                Either4::First(Ok(bt_hci::ControllerToHostPacket::Acl(_acl))) => {
                    // rx[0] = HCI type indicator (0x02); ACL header starts at rx[1]
                    let handle_and_flags = u16::from_le_bytes([rx[1], rx[2]]);
                    let data_len = u16::from_le_bytes([rx[3], rx[4]]) as usize;
                    let acl_data = &rx[5..5 + data_len.min(rx.len() - 5)];

                    match l2cap
                        .process_acl(controller, handle_and_flags, acl_data, &mut acl_buf)
                        .await
                    {
                        Ok(Some((channel_idx, data_len))) => {
                            // L2CAP data arrived on a HID channel
                            if !hid.process_data(channel_idx, &acl_buf[..data_len], &mut report) {
                                continue;
                            }
                            if boot_mode {
                                // Boot Protocol: Report ID 1 = keyboard, 2 = mouse.
                                if report.report_type == ReportType::Input {
                                    forward_boot_report(parse_boot_report(
                                        &report.data[..report.len],
                                    ));
                                }
                                if in_sniff && !unsniff_pending {
                                    // Input while sniffing: go active so the
                                    // rest of this burst isn't paced by the
                                    // sniff interval.
                                    use bt_classic_host::link_policy::ExitSniffMode;
                                    unsniff_pending = true;
                                    match controller.exec(&ExitSniffMode::new(handle)).await {
                                        Ok(_) => debug!("[classic] Exit sniff requested"),
                                        Err(e) => {
                                            debug!(
                                                "[classic] ExitSniffMode failed: {:?}",
                                                defmt::Debug2Format(&e)
                                            );
                                            unsniff_pending = false;
                                        }
                                    }
                                }
                                continue;
                            }

                            // Magic Trackpad 2 session.
                            // Report ID 0x31 = BT multitouch data (4-byte header + N*9 touch points)
                            // Other report IDs are status/control — log but don't forward yet.
                            let report_id = if report.len > 0 { report.data[0] } else { 0 };

                            if report_id == 0x31 && report.len >= 4 {
                                // Touch report — forward full BT report for reclocked passthrough
                                let n_fingers = (report.len - 4) / 9;
                                static MT2_LOG_COUNT: portable_atomic::AtomicU8 =
                                    portable_atomic::AtomicU8::new(0);
                                let log_n = MT2_LOG_COUNT.load(Ordering::Relaxed);
                                if log_n < 10 {
                                    MT2_LOG_COUNT.store(log_n + 1, Ordering::Relaxed);
                                    info!(
                                        "[classic] MT2 report #{}: fingers={} len={}",
                                        log_n, n_fingers, report.len
                                    );
                                }

                                let mut event = HidReportEvent::new();
                                event.report_type = HidReportType::Mouse;
                                event.profile = DeviceProfile::MagicTrackpad;
                                event.slot_index = crate::ble_hid::CLASSIC_SLOT_INDEX;
                                event.report_id = 0x31;
                                let copy_len = report.len.min(event.data.len());
                                event.data[..copy_len].copy_from_slice(&report.data[..copy_len]);
                                event.len = copy_len;
                                match HID_REPORT_CHANNEL.try_send(event) {
                                    Ok(()) => {}
                                    Err(_) => {
                                        debug!("[classic] HID channel full, dropping MT2 report");
                                    }
                                }
                            } else if report_id == 0x90 && report.len >= 3 {
                                // Battery report: [0x90, flags, capacity]
                                // flags bits: 0=AC present, 1=charging, 2=discharging
                                let flags = report.data[1];
                                let capacity = report.data[2];
                                info!(
                                    "[classic] Battery: capacity={} flags=0x{:02x}",
                                    capacity, flags
                                );
                                crate::ble_hid::update_classic_battery_level(capacity);
                            } else {
                                // Log non-touch reports for debugging
                                debug!(
                                    "[classic] HID report id=0x{:02x} len={} data={:02x}",
                                    report_id,
                                    report.len,
                                    &report.data[..report.len.min(16)]
                                );
                            }
                        }
                        Ok(None) => {} // Signaling or fragment, handled internally
                        Err(e) => {
                            warn!("[classic] L2CAP error: {:?}", defmt::Debug2Format(&e));
                        }
                    }
                }
                Either4::First(Ok(bt_hci::ControllerToHostPacket::Event(event))) => {
                    match event.kind {
                        // Handle disconnection during active session
                        bt_hci::event::EventKind::DisconnectionComplete => {
                            error!("[classic] Disconnected!");
                            break;
                        }
                        // [status(1), handle(2), current_mode(1), interval(2)]
                        // current_mode: 0 = Active, 1 = Hold, 2 = Sniff
                        bt_hci::event::EventKind::ModeChange if event.data.len() >= 6 => {
                            let status = event.data[0];
                            let evt_handle =
                                u16::from_le_bytes([event.data[1], event.data[2]]) & 0x0FFF;
                            if status == 0 && evt_handle == handle.raw() {
                                let mode = event.data[3];
                                let interval = u16::from_le_bytes([event.data[4], event.data[5]]);
                                in_sniff = mode == 0x02;
                                unsniff_pending = false;
                                info!(
                                    "[classic] Mode change: {} (interval={} slots)",
                                    if in_sniff { "sniff" } else { "active" },
                                    interval
                                );
                            }
                        }
                        _ => {}
                    }
                }
                Either4::First(Ok(_)) => {}
                Either4::First(Err(_)) => {
                    Timer::after_millis(1).await;
                }
            }
        }

        // Disconnected — clean up and reconnect
        if local_disconnect {
            disconnect_link(controller, handle).await;
        }
        warn!("[classic] Classic HID session ended, will reconnect...");
        slots::set_classic_disconnected();
        crate::ble_hid::clear_classic_battery_level();
        let _ =
            crate::ble_state::BLE_EVENT_CHANNEL.try_send(crate::ble_state::BleEvent::StateChanged(
                crate::protocol::ConnectionState::Disconnected,
            ));
        // Brief delay before reconnect attempt
        Timer::after_secs(2).await;
    } // end of main Classic connection loop
}

/// Called by the Classic host stack when pairing needs the user's help.
///
/// Forwards the prompt to the CLI/web UI over RPC (as a log line and a
/// structured `PairingPrompt` event) so the user knows what to type on the
/// keyboard being paired.
fn on_pairing_prompt(addr: &bt_hci::param::BdAddr, prompt: bt_classic_host::PairingPrompt) {
    use bt_classic_host::PairingPrompt;
    use core::fmt::Write as _;

    let address: [u8; 6] = addr.raw().try_into().unwrap_or([0u8; 6]);
    let mut msg = heapless::String::<80>::new();
    let (passkey, legacy_pin) = match prompt {
        PairingPrompt::PasskeyDisplay(passkey) => {
            info!("[classic] Passkey to type on the peer: {:06}", passkey);
            let _ = core::write!(
                msg,
                "Type passkey {:06} on the keyboard, then press Enter",
                passkey
            );
            (passkey, false)
        }
        PairingPrompt::LegacyPin(pin) => {
            info!("[classic] Legacy PIN pairing, PIN={}", pin);
            let _ = core::write!(
                msg,
                "Legacy pairing: type PIN {} on the keyboard, then Enter",
                pin
            );
            (pin.parse::<u32>().unwrap_or(0), true)
        }
    };
    crate::rpc_log::info(msg.as_str());
    let _ =
        crate::ble_state::BLE_EVENT_CHANNEL.try_send(crate::ble_state::BleEvent::PairingPrompt {
            address,
            passkey,
            legacy_pin,
        });
}
