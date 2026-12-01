//! RPC handler over USB HID vendor interface
//!
//! Decodes COBS-framed CBOR requests from the host, dispatches commands
//! to the BLE state machine, and encodes responses + events back.
//! Also forwards log events when a client subscribes.

use core::sync::atomic::Ordering::Relaxed;

use defmt::*;
use embassy_futures::select::{select, select4, Either, Either4};
use embassy_rp::peripherals::USB;
use embassy_rp::usb::Driver;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_usb::class::hid::{HidReader, HidWriter, ReadError, ReportId, RequestHandler};
use embassy_usb::control::OutResponse;
use portable_atomic::AtomicU32;

use crate::ble_state::{
    BleCommand, BleEvent, BLE_CMD_CHANNEL, BLE_EVENT_CHANNEL, BONDS_RESPONSE_CHANNEL,
    STATUS_RESPONSE_CHANNEL,
};
use crate::defmt_usb::DEFMT_CHANNEL;
use crate::framing::{self, FrameAccumulator, MAX_FRAME_SIZE, MAX_PAYLOAD_SIZE};
use crate::protocol::{self, ConnectionState, HEADER_SIZE, MSG_EVENT, MSG_REQUEST, MSG_RESPONSE};
use crate::rpc_log::LOG_CHANNEL;

const VERSION: &str = env!("CARGO_PKG_VERSION");

const RPC_REPORT_SIZE: usize = 64;
// Bound the whole frame so unread events cannot stop request processing.
const RPC_TX_TIMEOUT: embassy_time::Duration = embassy_time::Duration::from_millis(100);
static RPC_TX_TIMEOUTS: AtomicU32 = AtomicU32::new(0);
static RPC_CONTROL_QUEUE_FULL: AtomicU32 = AtomicU32::new(0);

/// Output reports sent with HID SET_REPORT on the control endpoint.
///
/// macOS HID clients use IOHIDDeviceSetReport for hidapi writes, while other
/// hosts commonly use the interrupt OUT endpoint. Both transports feed the
/// same RPC frame accumulator.
struct RpcControlReport {
    data: [u8; RPC_REPORT_SIZE],
    len: usize,
}

static RPC_CONTROL_REPORTS: Channel<CriticalSectionRawMutex, RpcControlReport, 4> = Channel::new();

/// Accept unnumbered RPC Output reports sent over the HID control endpoint.
pub struct RpcRequestHandler;

impl RpcRequestHandler {
    pub const fn new() -> Self {
        Self
    }
}

impl RequestHandler for RpcRequestHandler {
    fn set_report(&mut self, id: ReportId, data: &[u8]) -> OutResponse {
        if id != ReportId::Out(0) || data.is_empty() || data.len() > RPC_REPORT_SIZE {
            return OutResponse::Rejected;
        }

        let mut report = RpcControlReport {
            data: [0; RPC_REPORT_SIZE],
            len: data.len(),
        };
        report.data[..data.len()].copy_from_slice(data);

        match RPC_CONTROL_REPORTS.try_send(report) {
            Ok(()) => OutResponse::Accepted,
            Err(_) => {
                RPC_CONTROL_QUEUE_FULL.fetch_add(1, Relaxed);
                OutResponse::Rejected
            }
        }
    }
}

/// Read from either the interrupt OUT endpoint or a control SET_REPORT.
async fn read_rpc_report(
    reader: &mut HidReader<'static, Driver<'static, USB>, 64>,
    buf: &mut [u8; RPC_REPORT_SIZE],
) -> Result<usize, ReadError> {
    match select(reader.read(buf), RPC_CONTROL_REPORTS.receive()).await {
        Either::First(result) => result,
        Either::Second(report) => {
            buf[..report.len].copy_from_slice(&report.data[..report.len]);
            Ok(report.len)
        }
    }
}

/// Send a framed RPC message with a delimiter before and after the COBS body.
/// The leading delimiter allows the receiver to recover from a partial send.
async fn send_message(
    writer: &mut HidWriter<'static, Driver<'static, USB>, 64>,
    frame_buf: &mut [u8],
    message_type: u8,
    seq_id: u16,
    body: &[u8],
) {
    frame_buf[0] = 0;
    let len = 1 + framing::encode_frame(message_type, seq_id, body, &mut frame_buf[1..]);
    let result = embassy_time::with_timeout(RPC_TX_TIMEOUT, async {
        for chunk in frame_buf[..len].chunks(RPC_REPORT_SIZE) {
            let mut buf = [0; RPC_REPORT_SIZE];
            buf[..chunk.len()].copy_from_slice(chunk);
            writer.write(&buf).await?;
            crate::usb_hid::record_hid_write(crate::usb_hid::HID_IFACE_RPC, &buf, false);
        }
        Ok::<(), embassy_usb::driver::EndpointError>(())
    })
    .await;
    match result {
        Ok(Ok(())) => {}
        Ok(Err(err)) => warn!("HID TX error: {:?}", err),
        // A log here could generate another RPC event on a blocked endpoint.
        Err(_) => {
            RPC_TX_TIMEOUTS.fetch_add(1, Relaxed);
        }
    }
}

async fn send_response(
    writer: &mut HidWriter<'static, Driver<'static, USB>, 64>,
    seq_id: u16,
    cbor_buf: &[u8],
    frame_buf: &mut [u8],
    cbor_len: usize,
) {
    send_message(writer, frame_buf, MSG_RESPONSE, seq_id, &cbor_buf[..cbor_len]).await;
}

async fn send_event(
    writer: &mut HidWriter<'static, Driver<'static, USB>, 64>,
    cbor_buf: &[u8],
    frame_buf: &mut [u8],
    cbor_len: usize,
) {
    send_message(writer, frame_buf, MSG_EVENT, 0, &cbor_buf[..cbor_len]).await;
}

/// RPC handler task - decodes requests, dispatches to BLE, encodes responses + events
#[embassy_executor::task]
pub async fn rpc_task(
    mut writer: HidWriter<'static, Driver<'static, USB>, 64>,
    mut reader: HidReader<'static, Driver<'static, USB>, 64>,
) {
    info!("RPC task started (HID vendor interface)");

    let mut accumulator = FrameAccumulator::new();
    let mut rx_buf = [0u8; 64];
    let mut decoded_buf = [0u8; MAX_PAYLOAD_SIZE];
    let mut cbor_buf = [0u8; 256];
    let mut frame_buf = [0u8; MAX_FRAME_SIZE + 1];
    let mut last_state = ConnectionState::Disconnected;
    let mut log_subscribed = false;
    let mut log_min_level: u8 = 0;
    let mut defmt_subscribed = false;

    loop {
        match select4(
            read_rpc_report(&mut reader, &mut rx_buf),
            BLE_EVENT_CHANNEL.receive(),
            LOG_CHANNEL.receive(),
            DEFMT_CHANNEL.receive(),
        )
        .await
        {
            // ── HID RX: decode COBS frames and dispatch requests ──
            Either4::First(Ok(n)) if n > 0 => {
                let mut offset = 0;
                while offset < n {
                    let (consumed, frame) = accumulator.feed(&rx_buf[offset..n], &mut decoded_buf);
                    offset += consumed;

                    if let Some(decoded_len) = frame {
                        if decoded_len < HEADER_SIZE {
                            debug!("Frame too short: {} bytes", decoded_len);
                            continue;
                        }

                        let (msg_type, seq_id) = protocol::decode_header(&decoded_buf);
                        let cbor_body = &decoded_buf[HEADER_SIZE..decoded_len];

                        if msg_type == MSG_REQUEST {
                            match protocol::decode_request(cbor_body) {
                                Ok(request) => {
                                    debug!("RPC request: {:?}", request);

                                    // Handle subscription state changes
                                    if let protocol::Request::SubscribeLogs { level } = &request {
                                        log_subscribed = true;
                                        log_min_level = *level;
                                        info!("Log subscription: level >= {}", log_min_level);
                                    }
                                    if matches!(request, protocol::Request::UnsubscribeLogs) {
                                        log_subscribed = false;
                                        info!("Log subscription: off");
                                    }
                                    if matches!(request, protocol::Request::SubscribeDefmt) {
                                        defmt_subscribed = true;
                                        info!("Defmt subscription: on");
                                    }
                                    if matches!(request, protocol::Request::UnsubscribeDefmt) {
                                        defmt_subscribed = false;
                                        info!("Defmt subscription: off");
                                    }

                                    dispatch_request(
                                        &mut writer,
                                        seq_id,
                                        &request,
                                        last_state,
                                        &mut cbor_buf,
                                        &mut frame_buf,
                                    )
                                    .await;
                                }
                                Err(_) => {
                                    debug!("Failed to decode CBOR request");
                                    if let Ok(len) = protocol::encode_response_error(
                                        &mut cbor_buf,
                                        1,
                                        "invalid request",
                                    ) {
                                        send_response(
                                            &mut writer,
                                            seq_id,
                                            &cbor_buf,
                                            &mut frame_buf,
                                            len,
                                        )
                                        .await;
                                    }
                                }
                            }
                        }
                    }
                }
            }
            Either4::First(Ok(_)) => {} // 0-byte read, ignore
            Either4::First(Err(e)) => {
                warn!("HID read error: {:?}", e);
                // USB not configured or endpoint error — wait briefly before retrying
                embassy_time::Timer::after_millis(100).await;
            }

            // ── BLE events: encode and forward to host ──
            Either4::Second(event) => {
                let cbor_len = encode_ble_event(&event, &mut cbor_buf, &mut last_state);
                if cbor_len > 0 {
                    send_event(&mut writer, &cbor_buf, &mut frame_buf, cbor_len).await;
                }
            }

            // ── Log events: forward if subscribed ──
            Either4::Third(log_event) => {
                if log_subscribed && log_event.level >= log_min_level {
                    let msg = core::str::from_utf8(&log_event.message[..log_event.len as usize])
                        .unwrap_or("?");
                    if let Ok(len) = protocol::encode_event_log(&mut cbor_buf, log_event.level, msg)
                    {
                        send_event(&mut writer, &cbor_buf, &mut frame_buf, len).await;
                    }
                }
                // If not subscribed, the log event is silently discarded
            }

            // ── Defmt frames: forward if subscribed ──
            Either4::Fourth(defmt_frame) => {
                if defmt_subscribed {
                    if let Ok(len) = protocol::encode_event_defmt(
                        &mut cbor_buf,
                        &defmt_frame.data[..defmt_frame.len as usize],
                    ) {
                        send_event(&mut writer, &cbor_buf, &mut frame_buf, len).await;
                    }
                }
                // Always drain channel even when unsubscribed (prevents backpressure)
            }
        }
    }
}

/// Encode a BLE event into CBOR. Updates `last_state` for StateChanged events.
/// Returns the CBOR body length, or 0 on encoding failure.
fn encode_ble_event(
    event: &BleEvent,
    cbor_buf: &mut [u8],
    last_state: &mut ConnectionState,
) -> usize {
    match event {
        BleEvent::ScanResult(data) => {
            let name = core::str::from_utf8(&data.name[..data.name_len as usize]).unwrap_or("?");
            protocol::encode_event_scan_result(
                cbor_buf,
                &data.address,
                data.addr_kind,
                name,
                data.rssi,
                data.is_hid,
                data.transport_type.as_u8(),
            )
            .unwrap_or(0)
        }
        BleEvent::StateChanged(state) => {
            *last_state = *state;
            protocol::encode_event_connection_state(cbor_buf, *state, &[0; 6]).unwrap_or(0)
        }
        BleEvent::PairingComplete => {
            protocol::encode_event_pairing_status(cbor_buf, protocol::PairingState::Complete)
                .unwrap_or(0)
        }
        BleEvent::PairingFailed => {
            protocol::encode_event_pairing_status(cbor_buf, protocol::PairingState::Failed)
                .unwrap_or(0)
        }
        BleEvent::BondStored {
            address,
            profile_id,
        } => protocol::encode_event_bond_stored(cbor_buf, address, *profile_id).unwrap_or(0),
        BleEvent::BatteryLevel(level) => {
            protocol::encode_event_battery_level(cbor_buf, *level).unwrap_or(0)
        }
    }
}

/// Dispatch a decoded request: forward to BLE state machine and encode response.
async fn dispatch_request(
    writer: &mut HidWriter<'static, Driver<'static, USB>, 64>,
    seq_id: u16,
    request: &protocol::Request,
    last_state: ConnectionState,
    cbor_buf: &mut [u8],
    frame_buf: &mut [u8],
) {
    let cbor_len = match request {
        protocol::Request::GetStatus => {
            // Request status from BLE task (which has access to bonds and profile)
            let _ = BLE_CMD_CHANNEL.try_send(BleCommand::GetStatus);
            let detected_os =
                crate::usb_hid::DETECTED_OS.load(core::sync::atomic::Ordering::Relaxed);

            // Wait for response (with timeout)
            match embassy_time::with_timeout(
                embassy_time::Duration::from_millis(500),
                STATUS_RESPONSE_CHANNEL.receive(),
            )
            .await
            {
                Ok(status) => {
                    let wire_devs = status.connected_devices.map(|d| {
                        d.map(|d| protocol::ConnectedDevice {
                            address: d.address,
                            profile_id: d.profile_id,
                            battery_level: d.battery_level,
                            transport_type: d.transport_type.as_u8(),
                        })
                    });
                    protocol::encode_response_status(
                        cbor_buf,
                        last_state,
                        status.bonded_count,
                        status.active_profile,
                        status.active_device_set,
                        &status.active_device_address,
                        status.battery_level,
                        detected_os,
                        status.connected_count,
                        &wire_devs,
                    )
                    .unwrap_or(0)
                }
                Err(_) => {
                    // Timeout - use defaults
                    let empty_devs = [None, None, None, None];
                    protocol::encode_response_status(
                        cbor_buf,
                        last_state,
                        0,
                        0,
                        false,
                        &[0u8; 6],
                        0xFF,
                        detected_os,
                        0,
                        &empty_devs,
                    )
                    .unwrap_or(0)
                }
            }
        }

        protocol::Request::StartScan => {
            let _ = BLE_CMD_CHANNEL.try_send(BleCommand::StartScan);
            protocol::encode_response_ok(cbor_buf).unwrap_or(0)
        }

        protocol::Request::StopScan => {
            let _ = BLE_CMD_CHANNEL.try_send(BleCommand::StopScan);
            protocol::encode_response_ok(cbor_buf).unwrap_or(0)
        }

        protocol::Request::Connect {
            address,
            addr_kind,
            ignore_bond,
            transport_type,
        } => {
            if crate::ble_state::TransportType::from_u8(*transport_type)
                == crate::ble_state::TransportType::Classic
            {
                // Classic BT connect
                let _ = crate::ble_state::CLASSIC_CMD_CHANNEL
                    .try_send(crate::ble_state::ClassicCommand::Connect { address: *address });
            } else {
                // BLE connect
                let _ = BLE_CMD_CHANNEL.try_send(BleCommand::Connect {
                    address: *address,
                    addr_kind: *addr_kind,
                    ignore_bond: *ignore_bond,
                });
            }
            protocol::encode_response_ok(cbor_buf).unwrap_or(0)
        }

        protocol::Request::Disconnect { address } => {
            let _ = BLE_CMD_CHANNEL.try_send(BleCommand::Disconnect { address: *address });
            protocol::encode_response_ok(cbor_buf).unwrap_or(0)
        }

        protocol::Request::GetBonds => {
            // Request bonds from BLE task (which has flash access)
            let _ = BLE_CMD_CHANNEL.try_send(BleCommand::GetBonds);

            // Wait for response (with timeout)
            match embassy_time::with_timeout(
                embassy_time::Duration::from_millis(500),
                BONDS_RESPONSE_CHANNEL.receive(),
            )
            .await
            {
                Ok(bonds) => {
                    // Convert heapless types to slices for encoding
                    #[allow(clippy::type_complexity)]
                    let mut bond_refs: heapless::Vec<
                        ([u8; 6], u8, u8, &str, bool, u8),
                        20,
                    > = heapless::Vec::new();
                    for (addr, kind, profile, name, auto_connect, transport) in &bonds {
                        let _ = bond_refs.push((
                            *addr,
                            *kind,
                            *profile,
                            name.as_str(),
                            *auto_connect,
                            transport.as_u8(),
                        ));
                    }
                    protocol::encode_response_bonds(cbor_buf, bond_refs.as_slice()).unwrap_or(0)
                }
                Err(_) => protocol::encode_response_error(cbor_buf, 3, "timeout").unwrap_or(0),
            }
        }

        protocol::Request::ClearBonds => {
            let _ = BLE_CMD_CHANNEL.try_send(BleCommand::ClearBonds);
            protocol::encode_response_ok(cbor_buf).unwrap_or(0)
        }

        protocol::Request::SetProfile { .. } => {
            protocol::encode_response_error(cbor_buf, 2, "not implemented").unwrap_or(0)
        }

        protocol::Request::GetConfig => {
            let scroll = crate::usb_hid::MULTIPLIER_SCROLL.load(Relaxed);
            let pan = crate::usb_hid::MULTIPLIER_PAN.load(Relaxed);
            let x = crate::usb_hid::MULTIPLIER_X.load(Relaxed);
            let y = crate::usb_hid::MULTIPLIER_Y.load(Relaxed);
            let threshold = crate::usb_hid::SCROLL_THRESHOLD.load(Relaxed);
            let max_detents = crate::usb_hid::MAX_DETENTS_PER_EMIT.load(Relaxed);
            let smoothing = crate::usb_hid::SCROLL_SMOOTHING.load(Relaxed);
            protocol::encode_response_config(
                cbor_buf,
                scroll,
                pan,
                x,
                y,
                threshold,
                max_detents,
                smoothing,
            )
            .unwrap_or(0)
        }

        protocol::Request::SetConfig { key, value } => {
            use crate::usb_hid::*;
            let valid = match *key {
                CONFIG_KEY_SCROLL_MULT => {
                    MULTIPLIER_SCROLL.store(*value, Relaxed);
                    true
                }
                CONFIG_KEY_PAN_MULT => {
                    MULTIPLIER_PAN.store(*value, Relaxed);
                    true
                }
                CONFIG_KEY_X_MULT => {
                    MULTIPLIER_X.store(*value, Relaxed);
                    true
                }
                CONFIG_KEY_Y_MULT => {
                    MULTIPLIER_Y.store(*value, Relaxed);
                    true
                }
                CONFIG_KEY_SCROLL_THRESHOLD => {
                    SCROLL_THRESHOLD.store(*value, Relaxed);
                    true
                }
                CONFIG_KEY_MAX_DETENTS => {
                    MAX_DETENTS_PER_EMIT.store(*value, Relaxed);
                    true
                }
                CONFIG_KEY_SCROLL_SMOOTHING => {
                    SCROLL_SMOOTHING.store(*value, Relaxed);
                    true
                }
                _ => false,
            };
            if valid {
                // Persist to flash via Core 0
                let _ = BLE_CMD_CHANNEL.try_send(BleCommand::SetConfig {
                    key: *key,
                    value: *value,
                });
                protocol::encode_response_ok(cbor_buf).unwrap_or(0)
            } else {
                protocol::encode_response_error(cbor_buf, 2, "unknown config key").unwrap_or(0)
            }
        }

        protocol::Request::SubscribeLogs { .. } => {
            protocol::encode_response_ok(cbor_buf).unwrap_or(0)
        }

        protocol::Request::UnsubscribeLogs => protocol::encode_response_ok(cbor_buf).unwrap_or(0),

        protocol::Request::SubscribeDefmt => protocol::encode_response_ok(cbor_buf).unwrap_or(0),

        protocol::Request::UnsubscribeDefmt => protocol::encode_response_ok(cbor_buf).unwrap_or(0),

        protocol::Request::GetVersion => {
            protocol::encode_response_version(cbor_buf, VERSION).unwrap_or(0)
        }

        protocol::Request::GetHidActivity => {
            let mut entries: [protocol::HidActivityEntry; protocol::HID_ACTIVITY_IFACE_COUNT] =
                Default::default();
            for (i, entry) in entries.iter_mut().enumerate() {
                entry.last_write_ticks_us =
                    crate::usb_hid::HID_ACTIVITY_LAST_TICKS[i].load(Relaxed);
                entry.writes = crate::usb_hid::HID_ACTIVITY_WRITES[i].load(Relaxed);
                entry.last_report_id = crate::usb_hid::HID_ACTIVITY_LAST_REPORT_ID[i].load(Relaxed);
            }
            let now = embassy_time::Instant::now().as_ticks();
            let rpc_counters = [
                RPC_TX_TIMEOUTS.load(Relaxed),
                RPC_CONTROL_QUEUE_FULL.load(Relaxed),
            ];
            protocol::encode_response_hid_activity(cbor_buf, now, &entries, rpc_counters)
                .unwrap_or(0)
        }

        protocol::Request::SetActiveDevice { address, addr_kind } => {
            let _ = BLE_CMD_CHANNEL.try_send(BleCommand::SetActiveDevice {
                address: *address,
                addr_kind: *addr_kind,
            });
            protocol::encode_response_ok(cbor_buf).unwrap_or(0)
        }

        protocol::Request::ClearActiveDevice => {
            let _ = BLE_CMD_CHANNEL.try_send(BleCommand::ClearActiveDevice);
            protocol::encode_response_ok(cbor_buf).unwrap_or(0)
        }

        protocol::Request::UpdateBondProfile {
            address,
            profile_id,
            transport_type,
        } => {
            let _ = BLE_CMD_CHANNEL.try_send(BleCommand::UpdateBondProfile {
                address: *address,
                profile_id: *profile_id,
                transport_type: crate::ble_state::TransportType::from_u8(*transport_type),
            });
            protocol::encode_response_ok(cbor_buf).unwrap_or(0)
        }

        protocol::Request::AutoConnect => {
            let _ = BLE_CMD_CHANNEL.try_send(BleCommand::AutoConnect);
            protocol::encode_response_ok(cbor_buf).unwrap_or(0)
        }

        protocol::Request::Restart => {
            let _ = BLE_CMD_CHANNEL.try_send(BleCommand::Restart);
            protocol::encode_response_ok(cbor_buf).unwrap_or(0)
        }

        protocol::Request::EnterBootloader => {
            if BLE_CMD_CHANNEL.try_send(BleCommand::EnterBootloader).is_ok() {
                protocol::encode_response_ok(cbor_buf).unwrap_or(0)
            } else {
                protocol::encode_response_error(cbor_buf, 2, "BOOTSEL request queue full")
                    .unwrap_or(0)
            }
        }

        protocol::Request::SetForcedOs { os } => {
            // Write to flash (via Core 0) and update the scratch cache immediately
            let _ = BLE_CMD_CHANNEL.try_send(BleCommand::SetForcedOs { os: *os });
            crate::scratch::write_forced_os(*os as u32);
            protocol::encode_response_ok(cbor_buf).unwrap_or(0)
        }

        protocol::Request::ClearBond {
            address,
            transport_type,
        } => {
            // Drain any stale response so we don't pick up a previous result.
            while crate::ble_state::CLEAR_BOND_RESPONSE_CHANNEL
                .try_receive()
                .is_ok()
            {}
            let _ = BLE_CMD_CHANNEL.try_send(BleCommand::ClearBond {
                address: *address,
                transport_type: crate::ble_state::TransportType::from_u8(*transport_type),
            });
            match embassy_time::with_timeout(
                embassy_time::Duration::from_millis(2000),
                crate::ble_state::CLEAR_BOND_RESPONSE_CHANNEL.receive(),
            )
            .await
            {
                Ok(true) => protocol::encode_response_ok(cbor_buf).unwrap_or(0),
                Ok(false) => {
                    protocol::encode_response_error(cbor_buf, 1, "Bond not found").unwrap_or(0)
                }
                Err(_) => {
                    protocol::encode_response_error(cbor_buf, 2, "Clear bond timeout").unwrap_or(0)
                }
            }
        }

        protocol::Request::SetAutoConnect {
            address,
            enabled,
            transport_type,
        } => {
            let _ = BLE_CMD_CHANNEL.try_send(BleCommand::SetAutoConnect {
                address: *address,
                enabled: *enabled,
                transport_type: crate::ble_state::TransportType::from_u8(*transport_type),
            });
            protocol::encode_response_ok(cbor_buf).unwrap_or(0)
        }

        protocol::Request::FactoryReset => {
            let _ = BLE_CMD_CHANNEL.try_send(BleCommand::FactoryReset);
            protocol::encode_response_ok(cbor_buf).unwrap_or(0)
        }

        protocol::Request::ClassicScan => {
            let _ = crate::ble_state::CLASSIC_CMD_CHANNEL
                .try_send(crate::ble_state::ClassicCommand::Scan);
            protocol::encode_response_ok(cbor_buf).unwrap_or(0)
        }

        protocol::Request::ClassicScanStop => {
            let _ = crate::ble_state::CLASSIC_CMD_CHANNEL
                .try_send(crate::ble_state::ClassicCommand::ScanStop);
            protocol::encode_response_ok(cbor_buf).unwrap_or(0)
        }

        protocol::Request::ForceReprobe => {
            info!("Force reprobe requested via RPC");
            // Send OK response first, then reset
            let ok_len = protocol::encode_response_ok(cbor_buf).unwrap_or(0);
            if ok_len > 0 {
                send_response(writer, seq_id, cbor_buf, frame_buf, ok_len).await;
            }
            embassy_time::Timer::after_millis(50).await;
            crate::scratch::clear_for_reprobe();
            crate::system_reset();
        }
    };

    if cbor_len > 0 {
        send_response(writer, seq_id, cbor_buf, frame_buf, cbor_len).await;
    }
}
