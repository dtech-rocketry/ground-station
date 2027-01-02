mod lora;
mod packet;
mod pad;
mod radio;
mod tcp_server;
mod wifi;

use std::sync::mpsc;

use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::hal::delay::{Ets, FreeRtos};
use esp_idf_svc::hal::gpio::{PinDriver, Pull};
use esp_idf_svc::hal::peripherals::Peripherals;
use esp_idf_svc::hal::spi::{SpiConfig, SpiDeviceDriver, SpiDriver, SpiDriverConfig};
use esp_idf_svc::hal::units::FromValueType;
use esp_idf_svc::nvs::EspDefaultNvsPartition;

use packet::{Command, LinkQuality, TelemetryPacket};
use radio::Radio;

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();

    let peripherals = Peripherals::take()?;
    let sysloop = EspSystemEventLoop::take()?;
    let nvs = EspDefaultNvsPartition::take()?;

    // Wio-SX1262 for XIAO ESP32S3 pinout (not documented by Seeed for the
    // standalone board; confirmed against Meshtastic's seeed_xiao_s3 variant).
    let sck = peripherals.pins.gpio7;
    let miso = peripherals.pins.gpio8;
    let mosi = peripherals.pins.gpio9;
    let nss = peripherals.pins.gpio41;
    let reset_pin = peripherals.pins.gpio42;
    let busy_pin = peripherals.pins.gpio40;
    let dio1_pin = peripherals.pins.gpio39;
    let rf_enable_pin = peripherals.pins.gpio38;

    let spi_driver = SpiDriver::new(
        peripherals.spi2,
        sck,
        mosi,
        Some(miso),
        &SpiDriverConfig::new(),
    )?;
    let spi_device = SpiDeviceDriver::new(
        spi_driver,
        Some(nss),
        &SpiConfig::new().baudrate(2.MHz().into()),
    )?;

    // BUSY and DIO1 are actively driven push-pull outputs from the SX1262, no pull needed.
    let busy = PinDriver::input(busy_pin, Pull::Floating)?;
    let reset = PinDriver::output(reset_pin)?;
    let dio1 = PinDriver::input(dio1_pin, Pull::Floating)?;
    let mut rf_enable = PinDriver::output(rf_enable_pin)?;
    rf_enable.set_high()?; // power the module's RF front end

    let mut radio = Radio::new(spi_device, busy, reset, dio1, Ets);
    lora::init(&mut radio).map_err(|e| anyhow::anyhow!("LoRa radio init failed: {e:?}"))?;
    log::info!(
        "LoRa radio up: {}Hz SF{} BW-code {:#x} CR-code {:#x}",
        lora::FREQUENCY_HZ,
        lora::SPREADING_FACTOR,
        lora::BANDWIDTH_CODE,
        lora::CODING_RATE_CODE
    );

    let _wifi = wifi::start_access_point(peripherals.modem, sysloop, nvs)?;

    // Mirror telemetry CSV lines to the USB-Serial-JTAG port (IDF driver with a
    // TX ring buffer, non-blocking writes) so the launch laptop can read this
    // ground station directly over its USB-C cable - the rocket link stays LoRa.
    let mut usb_cfg = esp_idf_svc::sys::usb_serial_jtag_driver_config_t {
        tx_buffer_size: 4096,
        rx_buffer_size: 256,
    };
    let usb_telemetry = unsafe {
        esp_idf_svc::sys::usb_serial_jtag_driver_install(&mut usb_cfg) == esp_idf_svc::sys::ESP_OK
    };
    log::info!(
        "USB telemetry stream: {}",
        if usb_telemetry {
            "enabled (COM port, 115200)"
        } else {
            "unavailable"
        }
    );

    let (telemetry_tx, telemetry_rx) = mpsc::channel::<String>();
    let (pad_tx, pad_rx) = mpsc::sync_channel::<[u8; 52]>(1);
    let (command_tx, command_rx) = mpsc::channel::<Command>();

    std::thread::Builder::new()
        .stack_size(8192)
        .spawn(move || {
            if let Err(e) = tcp_server::run(telemetry_rx, command_tx, pad_tx) {
                log::error!("TCP server exited: {e:?}");
            }
        })?;

    let mut pending = None;
    let mut lines = pad::Lines::default();
    let mut rx_buf = [0u8; 255];
    loop {
        if let Ok(frame) = pad_rx.try_recv() {
            pending = Some((std::time::Instant::now(), frame));
        }
        if usb_telemetry {
            let mut input = [0u8; 80];
            let n = unsafe {
                esp_idf_svc::sys::usb_serial_jtag_read_bytes(
                    input.as_mut_ptr() as *mut core::ffi::c_void,
                    input.len() as u32,
                    0,
                )
            };
            for b in input.iter().take(n.max(0) as usize) {
                if let Some(frame) = lines.push(*b) {
                    pending = Some((std::time::Instant::now(), frame));
                }
            }
        }
        if let Ok(cmd) = command_rx.try_recv() {
            let frame = cmd.encode();
            match lora::transmit(&mut radio, &frame) {
                Ok(true) => log::info!("sent uplink command {cmd:?}"),
                Ok(false) => log::warn!("uplink command {cmd:?} timed out waiting for TxDone"),
                Err(e) => log::error!("uplink TX failed: {e:?}"),
            }
        }

        match lora::poll_rx(&mut radio, &mut rx_buf) {
            Ok(Some(pkt)) => {
                let len = pkt.len;
                let link = LinkQuality {
                    rssi_dbm: pkt.rssi_dbm,
                    snr_db: pkt.snr_db,
                };
                // High-rate v1/v2 compact binary frame (50 Hz): forwarded to the
                // bridge as a compact `$F,...` line; the 2 Hz ASCII telemetry keeps
                // carrying the full sensor set.
                if let Some(msg) = pad::downlink(&rx_buf[..len]) {
                    if msg.starts_with("DZ1B") {
                        if let Some((queued, frame)) = pending.take() {
                            if queued.elapsed().as_millis() < 1800 {
                                // Allow the FC to switch from TX to RX.
                                FreeRtos::delay_ms(4);
                                if !matches!(lora::transmit(&mut radio, &frame), Ok(true)) {
                                    log::warn!("Pad uplink TX not confirmed");
                                }
                            }
                        }
                    }
                    let line = format!("{msg}\n");
                    if usb_telemetry {
                        unsafe {
                            esp_idf_svc::sys::usb_serial_jtag_write_bytes(
                                line.as_ptr() as *const core::ffi::c_void,
                                line.len(),
                                0,
                            );
                        }
                    }
                    let _ = telemetry_tx.send(line);
                } else if let Some(fast) = packet::decode_fast(&rx_buf[..len]) {
                    let line = fast.to_line(Some(link));
                    if usb_telemetry {
                        unsafe {
                            esp_idf_svc::sys::usb_serial_jtag_write_bytes(
                                line.as_ptr() as *const core::ffi::c_void,
                                line.len(),
                                0,
                            );
                        }
                    }
                    let _ = telemetry_tx.send(line);
                } else {
                    // Downlink can be either the flight controller's 6-byte binary
                    // TelemetryPacket (Rust firmware) or the Arduino flight
                    // computer's ASCII `FC,...` telemetry line.
                    let decoded = TelemetryPacket::decode(&rx_buf[..len]).map(|t| (t, "binary"));
                    let ascii =
                        TelemetryPacket::decode_ascii_fc(&rx_buf[..len]).map(|t| (t, "ascii"));
                    if let Some((telemetry, kind)) = decoded.or(ascii) {
                        match telemetry.extras {
                        Some(x) => match x.sensors {
                            Some(s) => log::info!(
                                "telemetry ({kind}): state={} vbus={}mV alt={:.1}m gps={}/{} sats={} temp={:.1}C press={:.1}hPa rssi={:.1}dBm snr={:.2}dB",
                                telemetry.flight_state,
                                telemetry.vbus_mv,
                                x.altitude_m,
                                s.gps_fix,
                                s.gps_sats,
                                s.gps_view,
                                s.temp_c,
                                s.press_hpa,
                                link.rssi_dbm,
                                link.snr_db
                            ),
                            None => log::info!(
                                "telemetry ({kind}): state={} battery={}mV vbus={}mV pct={:?} alt={:.1}m peak={:.1}m accel={:.2}g t={}s rssi={:.1}dBm snr={:.2}dB",
                                telemetry.flight_state,
                                telemetry.battery_mv,
                                telemetry.vbus_mv,
                                telemetry.battery_percent,
                                x.altitude_m,
                                x.peak_m,
                                x.accel_g,
                                x.uptime_s,
                                link.rssi_dbm,
                                link.snr_db
                            ),
                        },
                        None => log::info!(
                            "telemetry ({kind}): state={} battery={}mV vbus={}mV pct={:?} rssi={:.1}dBm snr={:.2}dB",
                            telemetry.flight_state,
                            telemetry.battery_mv,
                            telemetry.vbus_mv,
                            telemetry.battery_percent,
                            link.rssi_dbm,
                            link.snr_db
                        ),
                    }
                        let mut line = telemetry.to_csv_line(Some(link));
                        if let Ok(text) = std::str::from_utf8(&rx_buf[..len]) {
                            let mut fields = text.split(',');
                            if fields.next() == Some("FC") {
                                let mode = match fields.nth(1) {
                                    Some("SIM") => "SIM",
                                    Some("LIVE") => "LIVE",
                                    _ => "UNKNOWN",
                                };
                                let fc = fields
                                    .nth(26)
                                    .filter(|v| {
                                        v.starts_with("fc-")
                                            && v.len() <= 24
                                            && v.bytes()
                                                .all(|b| b.is_ascii_alphanumeric() || b == b'-')
                                    })
                                    .unwrap_or("unknown");
                                let build = fields.next().filter(|v| v.len() == 12 && v.bytes().all(|c| c.is_ascii_hexdigit())).unwrap_or("local");
                                let station = option_env!("DARC_BUILD_ID").unwrap_or("local");
                                line = format!("$V,gs-2,{fc},{mode},{station},{build}\n{line}");
                            }
                        }
                        if usb_telemetry {
                            // 0 ticks: never block the LoRa RX loop if nobody is
                            // draining the USB port (bytes are dropped instead).
                            unsafe {
                                esp_idf_svc::sys::usb_serial_jtag_write_bytes(
                                    line.as_ptr() as *const core::ffi::c_void,
                                    line.len(),
                                    0,
                                );
                            }
                        }
                        let _ = telemetry_tx.send(line);
                    } else {
                        log::warn!("dropped {len}-byte packet: not a valid TelemetryPacket");
                    }
                }
            }
            Ok(None) => {}
            Err(e) => log::error!("LoRa RX poll failed: {e:?}"),
        }

        // NOTE: std::thread::sleep() ends up in newlib usleep(), which busy-waits
        // on ESP-IDF and starves IDLE0 -> task watchdog reset every ~5 s.
        // FreeRtos::delay_ms() blocks on vTaskDelay() and yields to the scheduler.
        // 1 ms poll (CONFIG_FREERTOS_HZ=1000): the FC sends compact frames every
        // ~20 ms / ASCII every 500 ms, so 1 ms polling never misses a packet.
        FreeRtos::delay_ms(1);
    }
}
