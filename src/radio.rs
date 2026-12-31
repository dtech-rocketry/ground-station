//! Low-level SX1262 (SX126x family) command interface over SPI.
//!
//! This talks to the chip at the raw command-byte level instead of pulling in
//! an external driver crate, because the SX126x protocol requires polling the
//! BUSY pin around every transaction (datasheet 13.2) and no actively
//! maintained embedded-hal-1.0-compatible crate handles that for us -
//! `sx1262` on crates.io pins embedded-hal to a pre-1.0 alpha, which Cargo
//! resolves as a *different* crate from the embedded-hal that esp-idf-hal
//! implements, so it can't be used with esp-idf-hal's SPI/GPIO types as-is.
//!
//! Byte layouts below are transcribed directly from the SX1261/2 datasheet
//! (section 13, "SPI Commands").

use embedded_hal::delay::DelayNs;
use embedded_hal::digital::{InputPin, OutputPin};
use embedded_hal::spi::{Operation, SpiDevice};

pub struct Radio<SPI, BUSY, RESET, DIO1, DELAY> {
    spi: SPI,
    busy: BUSY,
    reset: RESET,
    pub dio1: DIO1,
    delay: DELAY,
}

#[derive(Debug)]
pub enum RadioError<SpiE, BusyE, ResetE> {
    Spi(SpiE),
    Busy(BusyE),
    Reset(ResetE),
    /// BUSY never went low - the chip is unresponsive or wired wrong.
    BusyTimeout,
}

/// IRQ bit positions (datasheet table 13-29).
pub mod irq {
    pub const TX_DONE: u16 = 1 << 0;
    pub const RX_DONE: u16 = 1 << 1;
    pub const HEADER_ERROR: u16 = 1 << 4;
    pub const CRC_ERROR: u16 = 1 << 5;
    pub const TIMEOUT: u16 = 1 << 8;
}

impl<SPI, BUSY, RESET, DIO1, DELAY, SpiE, BusyE, ResetE> Radio<SPI, BUSY, RESET, DIO1, DELAY>
where
    SPI: SpiDevice<Error = SpiE>,
    BUSY: InputPin<Error = BusyE>,
    RESET: OutputPin<Error = ResetE>,
    DIO1: InputPin,
    DELAY: DelayNs,
{
    pub fn new(spi: SPI, busy: BUSY, reset: RESET, dio1: DIO1, delay: DELAY) -> Self {
        Self {
            spi,
            busy,
            reset,
            dio1,
            delay,
        }
    }

    /// Hardware reset + wait for the chip to come out of BUSY, per datasheet 9.2.
    pub fn reset_and_wait(&mut self) -> Result<(), RadioError<SpiE, BusyE, ResetE>> {
        self.reset.set_low().map_err(RadioError::Reset)?;
        self.delay.delay_ms(5);
        self.reset.set_high().map_err(RadioError::Reset)?;
        self.delay.delay_ms(10);
        self.wait_busy()
    }

    fn wait_busy(&mut self) -> Result<(), RadioError<SpiE, BusyE, ResetE>> {
        for _ in 0..2000 {
            if !self.busy.is_high().map_err(RadioError::Busy)? {
                return Ok(());
            }
            self.delay.delay_us(100);
        }
        Err(RadioError::BusyTimeout)
    }

    /// Write-only command: opcode followed by parameter bytes, no response payload.
    fn write_cmd(&mut self, opcode: u8, params: &[u8]) -> Result<(), RadioError<SpiE, BusyE, ResetE>> {
        self.wait_busy()?;
        self.spi
            .transaction(&mut [Operation::Write(&[opcode]), Operation::Write(params)])
            .map_err(RadioError::Spi)?;
        Ok(())
    }

    /// Read-type command: opcode (+ optional extra header bytes, e.g. a buffer
    /// offset), then `resp.len()` bytes are clocked back. embedded-hal's
    /// `Operation::Read` clocks out zero bytes while reading, which is exactly
    /// the NOP stuffing byte(s) the datasheet shows for these commands.
    fn read_cmd(
        &mut self,
        opcode: u8,
        header: &[u8],
        resp: &mut [u8],
    ) -> Result<(), RadioError<SpiE, BusyE, ResetE>> {
        self.wait_busy()?;
        self.spi
            .transaction(&mut [
                Operation::Write(&[opcode]),
                Operation::Write(header),
                Operation::Read(resp),
            ])
            .map_err(RadioError::Spi)?;
        Ok(())
    }

    pub fn write_buffer(&mut self, offset: u8, data: &[u8]) -> Result<(), RadioError<SpiE, BusyE, ResetE>> {
        self.wait_busy()?;
        self.spi
            .transaction(&mut [Operation::Write(&[0x0E, offset]), Operation::Write(data)])
            .map_err(RadioError::Spi)
    }

    pub fn read_buffer(&mut self, offset: u8, buf: &mut [u8]) -> Result<(), RadioError<SpiE, BusyE, ResetE>> {
        self.read_cmd(0x1E, &[offset, 0x00], buf)
    }

    pub fn set_standby_rc(&mut self) -> Result<(), RadioError<SpiE, BusyE, ResetE>> {
        self.write_cmd(0x80, &[0x00])
    }

    pub fn set_packet_type_lora(&mut self) -> Result<(), RadioError<SpiE, BusyE, ResetE>> {
        self.write_cmd(0x8A, &[0x01])
    }

    /// `freq_hz` -> PLL steps, FXTAL = 32MHz (datasheet 13.4.1): steps = freq * 2^25 / FXTAL
    pub fn set_rf_frequency(&mut self, freq_hz: u32) -> Result<(), RadioError<SpiE, BusyE, ResetE>> {
        let steps = ((freq_hz as u64) << 25) / 32_000_000;
        self.write_cmd(0x86, &(steps as u32).to_be_bytes())
    }

    /// PA config for SX1262 at max (+22dBm) output capability (datasheet 13.1.14 table).
    pub fn set_pa_config_sx1262(&mut self) -> Result<(), RadioError<SpiE, BusyE, ResetE>> {
        // [paDutyCycle, hpMax, deviceSel(0=SX1262), paLut(always 0x01)]
        self.write_cmd(0x95, &[0x04, 0x07, 0x00, 0x01])
    }

    pub fn set_tx_params(&mut self, power_dbm: i8, ramp_code: u8) -> Result<(), RadioError<SpiE, BusyE, ResetE>> {
        self.write_cmd(0x8E, &[power_dbm as u8, ramp_code])
    }

    pub fn set_buffer_base_address(&mut self, tx_base: u8, rx_base: u8) -> Result<(), RadioError<SpiE, BusyE, ResetE>> {
        self.write_cmd(0x8F, &[tx_base, rx_base])
    }

    /// LoRa modulation params (datasheet 13.4.5). `bw_code`/`cr_code` are the
    /// raw register codes, see constants in `lora.rs`.
    pub fn set_modulation_params_lora(
        &mut self,
        spreading_factor: u8,
        bw_code: u8,
        cr_code: u8,
        low_data_rate_optimize: bool,
    ) -> Result<(), RadioError<SpiE, BusyE, ResetE>> {
        self.write_cmd(
            0x8B,
            &[
                spreading_factor,
                bw_code,
                cr_code,
                low_data_rate_optimize as u8,
                0,
                0,
                0,
                0,
            ],
        )
    }

    /// LoRa packet params (datasheet 13.4.6).
    /// `header_explicit`: true = explicit/variable-length header, false = implicit/fixed-length.
    pub fn set_packet_params_lora(
        &mut self,
        preamble_len: u16,
        header_explicit: bool,
        payload_len: u8,
        crc_on: bool,
        invert_iq: bool,
    ) -> Result<(), RadioError<SpiE, BusyE, ResetE>> {
        let [p0, p1] = preamble_len.to_be_bytes();
        self.write_cmd(
            0x8C,
            &[
                p0,
                p1,
                if header_explicit { 0x00 } else { 0x01 },
                payload_len,
                crc_on as u8,
                invert_iq as u8,
                0,
                0,
                0,
            ],
        )
    }

    pub fn set_dio_irq_params(
        &mut self,
        irq_mask: u16,
        dio1_mask: u16,
        dio2_mask: u16,
        dio3_mask: u16,
    ) -> Result<(), RadioError<SpiE, BusyE, ResetE>> {
        let mut buf = [0u8; 8];
        buf[0..2].copy_from_slice(&irq_mask.to_be_bytes());
        buf[2..4].copy_from_slice(&dio1_mask.to_be_bytes());
        buf[4..6].copy_from_slice(&dio2_mask.to_be_bytes());
        buf[6..8].copy_from_slice(&dio3_mask.to_be_bytes());
        self.write_cmd(0x08, &buf)
    }

    /// Calibrate everything (datasheet 13.1.12). Normally only needed after
    /// reset - ROM bootup already calibrates, but doing it explicitly is cheap
    /// and matches common practice.
    pub fn calibrate_all(&mut self) -> Result<(), RadioError<SpiE, BusyE, ResetE>> {
        self.write_cmd(0x89, &[0x7F])
    }

    /// Image calibration for the 902-928MHz band (covers the US915 915MHz channel).
    pub fn calibrate_image_us915(&mut self) -> Result<(), RadioError<SpiE, BusyE, ResetE>> {
        self.write_cmd(0x98, &[0xE1, 0xE9])
    }

    pub fn set_dio2_as_rf_switch(&mut self, enable: bool) -> Result<(), RadioError<SpiE, BusyE, ResetE>> {
        self.write_cmd(0x9D, &[enable as u8])
    }

    /// `voltage_code`: 0x00=1.6V .. 0x07=3.3V (datasheet table 13-26). `delay_steps` in 15.625us steps.
    pub fn set_dio3_as_tcxo_ctrl(
        &mut self,
        voltage_code: u8,
        delay_steps: u32,
    ) -> Result<(), RadioError<SpiE, BusyE, ResetE>> {
        let d = delay_steps.to_be_bytes();
        self.write_cmd(0x97, &[voltage_code, d[1], d[2], d[3]])
    }

    pub fn set_regulator_mode_dcdc(&mut self) -> Result<(), RadioError<SpiE, BusyE, ResetE>> {
        self.write_cmd(0x96, &[0x01])
    }

    /// `timeout_steps`: 0 = single-shot, 0xFFFFFF = continuous, else 15.625us steps.
    pub fn set_rx(&mut self, timeout_steps: u32) -> Result<(), RadioError<SpiE, BusyE, ResetE>> {
        let t = timeout_steps.to_be_bytes();
        self.write_cmd(0x82, &[t[1], t[2], t[3]])
    }

    pub fn set_tx(&mut self, timeout_steps: u32) -> Result<(), RadioError<SpiE, BusyE, ResetE>> {
        let t = timeout_steps.to_be_bytes();
        self.write_cmd(0x83, &[t[1], t[2], t[3]])
    }

    /// Returns the 16-bit IRQ status (see the `irq` module for bit masks).
    pub fn get_irq_status(&mut self) -> Result<u16, RadioError<SpiE, BusyE, ResetE>> {
        let mut resp = [0u8; 3]; // status byte + 2 irq bytes
        self.read_cmd(0x12, &[], &mut resp)?;
        Ok(u16::from_be_bytes([resp[1], resp[2]]))
    }

    pub fn clear_irq_status(&mut self, mask: u16) -> Result<(), RadioError<SpiE, BusyE, ResetE>> {
        self.write_cmd(0x02, &mask.to_be_bytes())
    }

    /// Returns (payload_length, rx_start_buffer_pointer).
    pub fn get_rx_buffer_status(&mut self) -> Result<(u8, u8), RadioError<SpiE, BusyE, ResetE>> {
        let mut resp = [0u8; 3]; // status byte + len + pointer
        self.read_cmd(0x13, &[], &mut resp)?;
        Ok((resp[1], resp[2]))
    }

    /// SX126x GetPacketStatus (0x14) - valid after RxDone for the packet just
    /// received. Returns `(rssi_dbm, snr_db)`:
    /// rssiPkt is signed in -0.5 dBm steps, snrPkt is signed in 0.25 dB steps.
    /// Response: `[status, rssiPkt, snrPkt, signalRssiPkt]`.
    pub fn get_packet_status(&mut self) -> Result<(f32, f32), RadioError<SpiE, BusyE, ResetE>> {
        let mut resp = [0u8; 4];
        self.read_cmd(0x14, &[], &mut resp)?;
        let rssi_dbm = -(resp[1] as i8 as f32) / 2.0;
        let snr_db = (resp[2] as i8 as f32) / 4.0;
        Ok((rssi_dbm, snr_db))
    }
}
