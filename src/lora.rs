//! LoRa link configuration and framing.
//!
//! These constants MUST match the values in the flight controller firmware's
//! own `lora.rs` exactly, or the two radios will not be able to hear each
//! other at all (SF/BW/CR mismatches don't degrade gracefully - they just
//! fail to demodulate).

use crate::radio::{irq, Radio};
use embedded_hal::delay::DelayNs;
use embedded_hal::digital::{InputPin, OutputPin};
use embedded_hal::spi::SpiDevice;

/// US915 ISM band, channel used by the flight controller.
pub const FREQUENCY_HZ: u32 = 915_000_000;
/// Spreading factor 6 - matches `FlightComputerSim` (`LORA_SF 6`): SF6 / 500 kHz /
/// CR 4/5 is ~3.4x the raw LoRa bitrate of the original SF7 / 4/8 link, fast
/// enough for the 50 Hz compact binary telemetry frames (~17 bytes).
pub const SPREADING_FACTOR: u8 = 6;
/// Register code for 500 kHz bandwidth (SX126x bandwidth table used by
/// RadioLib 8: 0x04=125 kHz, 0x05=250 kHz, 0x06=500 kHz).
pub const BANDWIDTH_CODE: u8 = 0x06;
/// Register code for coding rate 4/5 (SX126x datasheet table 13-16).
pub const CODING_RATE_CODE: u8 = 0x01;
/// Symbol time = 2^SF/BW = 64/500000 = 0.128 ms, far below the 16.38 ms
/// threshold where the datasheet requires low data rate optimization.
pub const LOW_DATA_RATE_OPTIMIZE: bool = false;

/// Preamble length in symbols. Not specified by the task - 8 is the common
/// default (RadioLib, Meshtastic, etc.) but VERIFY this matches the flight
/// controller's `lora.rs` if you see sync but failed decodes.
pub const PREAMBLE_LENGTH: u16 = 8;
/// Explicit header: packet carries its own length/CRC/CR, which is what lets
/// us accept the 6-byte telemetry packet and a shorter uplink command packet
/// on the same link without hardcoding a fixed length.
pub const HEADER_EXPLICIT: bool = true;
pub const CRC_ON: bool = true;
pub const INVERT_IQ: bool = false;

/// TX output power: maximum for the SX1262 (+22 dBm, ~158 mW). Matches the
/// flight computer's LORA_POWER_DBM 22. The PA config below (paDutyCycle 0x04,
/// hpMax 0x07) is the datasheet's +22 dBm setting.
pub const TX_POWER_DBM: i8 = 22;
const RAMP_40US: u8 = 0x02;

const TX_BASE_ADDR: u8 = 0x00;
const RX_BASE_ADDR: u8 = 0x80;

/// Downlink payloads: 6-byte binary TelemetryPacket, the short ASCII line
/// (~50 bytes) or the extended ASCII line with live sensor data (~140 bytes).
/// The SX1262 explicit-header payload-length field accepts up to 255 bytes.
pub const MAX_PAYLOAD_LEN: u8 = 255;

/// One received packet plus the link metrics reported by the SX1262.
#[derive(Debug, Clone, Copy)]
pub struct RxPacket {
    pub len: usize,
    pub rssi_dbm: f32,
    pub snr_db: f32,
}

pub type LoraResult<SpiE, BusyE, ResetE, T> =
    Result<T, crate::radio::RadioError<SpiE, BusyE, ResetE>>;

/// Runs the full SX1262 bring-up sequence: reset, standby, LoRa packet type,
/// RF frequency, PA/TX params, modulation + packet params matching the
/// constants above, IRQ routing to DIO1, then drops into continuous RX.
pub fn init<SPI, BUSY, RESET, DIO1, DELAY, SpiE, BusyE, ResetE>(
    radio: &mut Radio<SPI, BUSY, RESET, DIO1, DELAY>,
) -> LoraResult<SpiE, BusyE, ResetE, ()>
where
    SPI: SpiDevice<Error = SpiE>,
    BUSY: InputPin<Error = BusyE>,
    RESET: OutputPin<Error = ResetE>,
    DIO1: InputPin,
    DELAY: DelayNs,
{
    radio.reset_and_wait()?;
    radio.set_standby_rc()?;

    // Wio-SX1262 uses a 1.8V TCXO on DIO3 and routes the RF switch via DIO2
    // (confirmed against Meshtastic's seeed_xiao_s3 board definition, since
    // Seeed doesn't otherwise document the module's internal wiring).
    radio.set_dio3_as_tcxo_ctrl(0x02, 320)?; // 0x02 = 1.8V, 320 steps = 5ms settle
    radio.set_regulator_mode_dcdc()?;
    radio.calibrate_all()?;
    radio.calibrate_image_us915()?;
    radio.set_dio2_as_rf_switch(true)?;

    radio.set_packet_type_lora()?;
    radio.set_rf_frequency(FREQUENCY_HZ)?;
    radio.set_pa_config_sx1262()?;
    radio.set_tx_params(TX_POWER_DBM, RAMP_40US)?;
    radio.set_buffer_base_address(TX_BASE_ADDR, RX_BASE_ADDR)?;

    radio.set_modulation_params_lora(
        SPREADING_FACTOR,
        BANDWIDTH_CODE,
        CODING_RATE_CODE,
        LOW_DATA_RATE_OPTIMIZE,
    )?;
    radio.set_packet_params_lora(
        PREAMBLE_LENGTH,
        HEADER_EXPLICIT,
        MAX_PAYLOAD_LEN,
        CRC_ON,
        INVERT_IQ,
    )?;

    radio.set_dio_irq_params(
        irq::RX_DONE | irq::TX_DONE | irq::TIMEOUT | irq::CRC_ERROR | irq::HEADER_ERROR,
        irq::RX_DONE | irq::TX_DONE | irq::TIMEOUT | irq::CRC_ERROR | irq::HEADER_ERROR,
        0,
        0,
    )?;

    enter_rx(radio)
}

/// Put the radio into continuous RX. Call after every TX or RX-done/timeout
/// so the ground station spends as much time as possible listening.
pub fn enter_rx<SPI, BUSY, RESET, DIO1, DELAY, SpiE, BusyE, ResetE>(
    radio: &mut Radio<SPI, BUSY, RESET, DIO1, DELAY>,
) -> LoraResult<SpiE, BusyE, ResetE, ()>
where
    SPI: SpiDevice<Error = SpiE>,
    BUSY: InputPin<Error = BusyE>,
    RESET: OutputPin<Error = ResetE>,
    DIO1: InputPin,
    DELAY: DelayNs,
{
    radio.clear_irq_status(0xFFFF)?;
    radio.set_rx(0xFFFFFF)
}

/// Non-blocking poll: if DIO1 is high, inspect IRQ status and, on RxDone,
/// read the payload out of the buffer. Returns `Ok(None)` if nothing is
/// pending. On CRC/header error the packet is dropped and RX is restarted.
pub fn poll_rx<SPI, BUSY, RESET, DIO1, DELAY, SpiE, BusyE, ResetE>(
    radio: &mut Radio<SPI, BUSY, RESET, DIO1, DELAY>,
    out: &mut [u8; 255],
) -> LoraResult<SpiE, BusyE, ResetE, Option<RxPacket>>
where
    SPI: SpiDevice<Error = SpiE>,
    BUSY: InputPin<Error = BusyE>,
    RESET: OutputPin<Error = ResetE>,
    DIO1: InputPin,
    DELAY: DelayNs,
{
    if !radio.dio1.is_high().unwrap_or(false) {
        return Ok(None);
    }

    let status = radio.get_irq_status()?;
    radio.clear_irq_status(status)?;

    if status & irq::RX_DONE != 0 {
        if status & (irq::CRC_ERROR | irq::HEADER_ERROR) != 0 {
            enter_rx(radio)?;
            return Ok(None);
        }
        let (len, offset) = radio.get_rx_buffer_status()?;
        let len = len as usize;
        radio.read_buffer(offset, &mut out[..len])?;
        // RSSI/SNR are only valid while the packet is still latched, i.e.
        // before enter_rx() starts the next reception.
        let (rssi_dbm, snr_db) = radio.get_packet_status().unwrap_or((0.0, 0.0));
        enter_rx(radio)?;
        return Ok(Some(RxPacket {
            len,
            rssi_dbm,
            snr_db,
        }));
    }

    // TIMEOUT or anything else: just go back to listening.
    enter_rx(radio)?;
    Ok(None)
}

/// Transmit `data`, blocking (polling, not sleeping) until TxDone or timeout,
/// then resumes RX. `data.len()` must be <= MAX_PAYLOAD_LEN.
pub fn transmit<SPI, BUSY, RESET, DIO1, DELAY, SpiE, BusyE, ResetE>(
    radio: &mut Radio<SPI, BUSY, RESET, DIO1, DELAY>,
    data: &[u8],
) -> LoraResult<SpiE, BusyE, ResetE, bool>
where
    SPI: SpiDevice<Error = SpiE>,
    BUSY: InputPin<Error = BusyE>,
    RESET: OutputPin<Error = ResetE>,
    DIO1: InputPin,
    DELAY: DelayNs,
{
    radio.set_standby_rc()?;
    radio.set_packet_params_lora(
        PREAMBLE_LENGTH,
        HEADER_EXPLICIT,
        data.len() as u8,
        CRC_ON,
        INVERT_IQ,
    )?;
    radio.write_buffer(TX_BASE_ADDR, data)?;
    radio.clear_irq_status(0xFFFF)?;
    radio.set_tx(0)?; // no timeout

    let mut tx_ok = false;
    let start = std::time::Instant::now();
    while start.elapsed() < std::time::Duration::from_millis(80) {
        if radio.dio1.is_high().unwrap_or(false) {
            let status = radio.get_irq_status()?;
            radio.clear_irq_status(status)?;
            tx_ok = status & irq::TX_DONE != 0;
            break;
        }
    }

    radio.set_standby_rc()?;
    // Restore the RX-sized packet params before going back to listening.
    radio.set_packet_params_lora(
        PREAMBLE_LENGTH,
        HEADER_EXPLICIT,
        MAX_PAYLOAD_LEN,
        CRC_ON,
        INVERT_IQ,
    )?;
    enter_rx(radio)?;
    Ok(tx_ok)
}
