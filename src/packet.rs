//! Wire formats for both directions of the link.

/// Link metrics reported by the SX1262 for the packet just received.
#[derive(Debug, Clone, Copy, Default)]
pub struct LinkQuality {
    /// Received signal strength in dBm (negative, e.g. -72.5).
    pub rssi_dbm: f32,
    /// Signal-to-noise ratio in dB (can be negative).
    pub snr_db: f32,
}

/// Live sensor values present only in the extended Arduino flight computer
/// telemetry (`FC,...,baro,temp,press,fix,sats,view,lat,lon,gps_alt,vsys,
/// imu_ok,bme_ok,pmu_ok,lora_ok,enc_count,motor_on`).
#[derive(Debug, Clone, Copy)]
pub struct SensorExtras {
    /// Barometric altitude above pad in metres (BME280, sampled even in IDLE).
    pub baro_m: f32,
    /// BME280 temperature in degrees Celsius.
    pub temp_c: f32,
    /// Barometric pressure in hPa.
    pub press_hpa: f32,
    /// NMEA GGA fix quality: 0 none, 1 GPS, 2 DGPS, ...
    pub gps_fix: u8,
    /// Satellites used in the NMEA solution.
    pub gps_sats: u8,
    /// Satellites in view (NMEA GSV).
    pub gps_view: u8,
    /// Latitude in decimal degrees (0 when no fix).
    pub lat: f32,
    /// Longitude in decimal degrees (0 when no fix).
    pub lon: f32,
    /// GPS altitude above mean sea level in metres.
    pub gps_alt_m: f32,
    /// PMU system rail voltage in millivolts (VSYS).
    pub vsys_mv: u16,
    pub imu_ok: bool,
    pub bme_ok: bool,
    pub pmu_ok: bool,
    pub lora_ok: bool,
    /// Quadrature encoder count.
    pub enc_count: i32,
    pub motor_on: bool,
    /// IMU attitude estimate in degrees (body-frame rotations: roll about X,
    /// pitch about Y, yaw about Z), relative to the boot/pad pose.
    pub roll_deg: f32,
    pub pitch_deg: f32,
    pub yaw_deg: f32,
}

/// Extra fields present in the Arduino flight computer's ASCII telemetry
/// (`FC,...`). The 6-byte binary packet from the Rust firmware does not carry
/// them, so they are `None` for binary packets.
#[derive(Debug, Clone, Copy)]
pub struct FlightExtras {
    pub altitude_m: f32,
    pub peak_m: f32,
    /// Vertical acceleration in g, with the 1 g baseline already removed.
    pub accel_g: f32,
    /// Flight-computer uptime in seconds.
    pub uptime_s: u32,
    /// Extended live-sensor block (present with the 26-field FC payload).
    pub sensors: Option<SensorExtras>,
}

/// High-rate compact binary telemetry frame (17-byte legacy or 22-byte v2, little-endian) sent by
/// the Arduino flight computer 50 times per second alongside the 2 Hz ASCII
/// telemetry::
///
/// `[0xFA, 0x57, state, uptime_ms u32, alt_dm i16, peak_dm i16, accel_mg i16,
///   roll i8, pitch i8, yaw i8, flags]`
///
/// `alt_dm` is barometric distance from the pad zero point in 0.1 m steps.
#[derive(Debug, Clone, Copy)]
pub struct FastFrame {
    pub flight_state: u8,
    pub uptime_ms: u32,
    pub altitude_m: f32,
    pub peak_m: f32,
    pub accel_g: f32,
    pub sequence: Option<u16>,
    pub roll_deg: f32,
    pub pitch_deg: f32,
    pub yaw_deg: f32,
    pub flags: u8,
}

#[path = "wire.rs"]
mod wire;

pub const FAST_FRAME_LEN: usize = 17;

pub fn decode_fast(bytes: &[u8]) -> Option<FastFrame> {
    let v2 = bytes.len() == wire::SIZE && bytes.starts_with(&wire::MAGIC);
    if !v2 && (bytes.len() != FAST_FRAME_LEN || !bytes.starts_with(&[0xfa, 0x57])) {
        return None;
    }
    let angle = |i: usize| {
        if v2 {
            ({
                let n = [wire::X, wire::Y, wire::Z][i];
                i16::from_le_bytes([bytes[n], bytes[n + 1]])
            }) as f32
                / 10.0
        } else {
            bytes[13 + i] as i8 as f32
        }
    };
    if bytes[wire::STATE] > 5 || (0..3).any(|i| angle(i).abs() > 180.0) {
        return None;
    }
    let uptime_ms = u32::from_le_bytes(bytes[wire::MS..wire::MS + 4].try_into().unwrap());
    let alt_dm = i16::from_le_bytes(bytes[wire::ALT..wire::ALT + 2].try_into().unwrap());
    let peak_dm = i16::from_le_bytes(bytes[wire::PEAK..wire::PEAK + 2].try_into().unwrap());
    let accel_mg = i16::from_le_bytes(bytes[wire::ACCEL..wire::ACCEL + 2].try_into().unwrap());
    Some(FastFrame {
        flight_state: bytes[wire::STATE],
        uptime_ms,
        altitude_m: alt_dm as f32 / 10.0,
        peak_m: peak_dm as f32 / 10.0,
        accel_g: accel_mg as f32 / 1000.0,
        roll_deg: angle(0),
        pitch_deg: angle(1),
        yaw_deg: angle(2),
        flags: bytes[if v2 { wire::FLAGS } else { 16 }],
        sequence: v2
            .then(|| u16::from_le_bytes(bytes[wire::SEQ..wire::SEQ + 2].try_into().unwrap())),
    })
}

impl FastFrame {
    /// High-rate line for the bridge (starts with `$F,`):
    /// `$F,<uptime_ms>,<state>,<alt_m>,<peak_m>,<accel_g>,<roll>,<pitch>,<yaw>,<rssi_dbm>,<snr_db>,<flags>`
    pub fn to_line(&self, link: Option<LinkQuality>) -> String {
        let l = link.unwrap_or_default();
        if let Some(seq) = self.sequence {
            return format!(
                "$F2,{},{},{:.1},{:.1},{:.3},{:.1},{:.1},{:.1},{:.1},{:.1},{},{}\n",
                self.uptime_ms,
                self.flight_state,
                self.altitude_m,
                self.peak_m,
                self.accel_g,
                self.roll_deg,
                self.pitch_deg,
                self.yaw_deg,
                l.rssi_dbm,
                l.snr_db,
                self.flags,
                seq
            );
        }
        format!(
            "$F,{},{},{:.1},{:.1},{:.3},{},{},{},{:.1},{:.1},{}\n",
            self.uptime_ms,
            self.flight_state,
            self.altitude_m,
            self.peak_m,
            self.accel_g,
            self.roll_deg,
            self.pitch_deg,
            self.yaw_deg,
            l.rssi_dbm,
            l.snr_db,
            self.flags
        )
    }
}

/// Downlink telemetry from the flight controller. Mirrors
/// `TelemetryPacket::to_bytes()` in the flight controller's firmware exactly:
/// `[flight_state, battery_mv_hi, battery_mv_lo, vbus_mv_hi, vbus_mv_lo, battery_percent_or_0xFF]`.
#[derive(Debug, Clone, Copy)]
pub struct TelemetryPacket {
    /// Raw flight-state enum value. The meaning of each number is defined by
    /// the flight controller firmware's FlightState enum, not duplicated
    /// here - keep the two in sync if that enum changes.
    pub flight_state: u8,
    pub battery_mv: u16,
    pub vbus_mv: u16,
    /// `None` when the firmware sends the 0xFF "unknown" sentinel.
    pub battery_percent: Option<u8>,
    /// Optional altitude/accel/sensor fields (ASCII telemetry only).
    pub extras: Option<FlightExtras>,
}

fn parse_flag(s: &str) -> Option<bool> {
    match s.trim() {
        "0" => Some(false),
        "1" => Some(true),
        _ => None,
    }
}

impl TelemetryPacket {
    pub const WIRE_LEN: usize = 6;

    pub fn decode(bytes: &[u8]) -> Option<Self> {
        if bytes.len() != Self::WIRE_LEN {
            return None;
        }
        let battery_percent = if bytes[5] == 0xFF {
            None
        } else {
            Some(bytes[5])
        };
        Some(Self {
            flight_state: bytes[0],
            battery_mv: u16::from_be_bytes([bytes[1], bytes[2]]),
            vbus_mv: u16::from_be_bytes([bytes[3], bytes[4]]),
            battery_percent,
            extras: None,
        })
    }

    /// Parses the ASCII telemetry line the Arduino flight computer
    /// (`FlightComputerSim.ino`) broadcasts over LoRa::
    ///
    /// `FC,<STATE>,<SRC>,<accel_g>,<alt_m>,<peak_m>,<vbat_V>,<vbus_V>,<soc>,<uptime_s>`
    ///
    /// optionally followed by the live-sensor extension::
    ///
    /// `,<baro_m>,<temp_C>,<press_hPa>,<gps_fix>,<gps_sats>,<gps_view>,<lat>,<lon>,<gps_alt_m>,<vsys_V>,<imu_ok>,<bme_ok>,<pmu_ok>,<lora_ok>,<enc_count>,<motor_on>`
    ///
    /// Mapped onto the same `TelemetryPacket` fields so the TCP stream has one
    /// format regardless of which downlink encoding arrived.
    pub fn decode_ascii_fc(bytes: &[u8]) -> Option<Self> {
        let text = core::str::from_utf8(bytes).ok()?.trim();
        let mut fields = text.split(',');
        if fields.next()? != "FC" {
            return None;
        }
        let state_name = fields.next()?;
        let _source = fields.next()?;
        let accel_g: f32 = fields.next()?.trim().parse().ok()?;
        let altitude_m: f32 = fields.next()?.trim().parse().ok()?;
        let peak_m: f32 = fields.next()?.trim().parse().ok()?;
        let vbat_v: f32 = fields.next()?.trim().parse().ok()?;
        let vbus_v: f32 = fields.next()?.trim().parse().ok()?;
        let soc: i32 = fields.next()?.trim().parse().ok()?;
        let uptime_s: u32 = fields
            .next()
            .and_then(|s| s.trim().parse().ok())
            .unwrap_or(0);

        let flight_state = match state_name {
            "IDLE" => 0,
            "ARMED" => 1,
            "BURN" => 2,
            "COAST" => 3,
            "DESCENT" => 4,
            "LANDED" => 5,
            _ => return None,
        };
        let battery_percent = if (0..=100).contains(&soc) {
            Some(soc as u8)
        } else {
            None
        };

        // Optional live-sensor block: only used when every field is present
        // and parses (older 10-field payloads simply have `sensors: None`).
        let s = {
            let baro_m: Option<f32> = fields.next().and_then(|v| v.trim().parse().ok());
            let temp_c: Option<f32> = fields.next().and_then(|v| v.trim().parse().ok());
            let press_hpa: Option<f32> = fields.next().and_then(|v| v.trim().parse().ok());
            let gps_fix: Option<u8> = fields.next().and_then(|v| v.trim().parse().ok());
            let gps_sats: Option<u8> = fields.next().and_then(|v| v.trim().parse().ok());
            let gps_view: Option<u8> = fields.next().and_then(|v| v.trim().parse().ok());
            let lat: Option<f32> = fields.next().and_then(|v| v.trim().parse().ok());
            let lon: Option<f32> = fields.next().and_then(|v| v.trim().parse().ok());
            let gps_alt_m: Option<f32> = fields.next().and_then(|v| v.trim().parse().ok());
            let vsys_v: Option<f32> = fields.next().and_then(|v| v.trim().parse().ok());
            let imu_ok: Option<bool> = fields.next().and_then(parse_flag);
            let bme_ok: Option<bool> = fields.next().and_then(parse_flag);
            let pmu_ok: Option<bool> = fields.next().and_then(parse_flag);
            let lora_ok: Option<bool> = fields.next().and_then(parse_flag);
            let enc_count: Option<i32> = fields.next().and_then(|v| v.trim().parse().ok());
            let motor_on: Option<bool> = fields.next().and_then(parse_flag);
            // Optional attitude block (appended by newer FC firmware).
            let roll_deg: f32 = fields
                .next()
                .and_then(|v| v.trim().parse().ok())
                .unwrap_or(0.0);
            let pitch_deg: f32 = fields
                .next()
                .and_then(|v| v.trim().parse().ok())
                .unwrap_or(0.0);
            let yaw_deg: f32 = fields
                .next()
                .and_then(|v| v.trim().parse().ok())
                .unwrap_or(0.0);
            match (
                baro_m, temp_c, press_hpa, gps_fix, gps_sats, gps_view, lat, lon, gps_alt_m,
                vsys_v, imu_ok, bme_ok, pmu_ok, lora_ok, enc_count, motor_on,
            ) {
                (
                    Some(baro_m),
                    Some(temp_c),
                    Some(press_hpa),
                    Some(gps_fix),
                    Some(gps_sats),
                    Some(gps_view),
                    Some(lat),
                    Some(lon),
                    Some(gps_alt_m),
                    Some(vsys_v),
                    Some(imu_ok),
                    Some(bme_ok),
                    Some(pmu_ok),
                    Some(lora_ok),
                    Some(enc_count),
                    Some(motor_on),
                ) => Some(SensorExtras {
                    baro_m,
                    temp_c,
                    press_hpa,
                    gps_fix,
                    gps_sats,
                    gps_view,
                    lat,
                    lon,
                    gps_alt_m,
                    vsys_mv: (vsys_v * 1000.0).round() as u16,
                    imu_ok,
                    bme_ok,
                    pmu_ok,
                    lora_ok,
                    enc_count,
                    motor_on,
                    roll_deg,
                    pitch_deg,
                    yaw_deg,
                }),
                _ => None,
            }
        };

        Some(Self {
            flight_state,
            battery_mv: (vbat_v * 1000.0).round() as u16,
            vbus_mv: (vbus_v * 1000.0).round() as u16,
            battery_percent,
            extras: Some(FlightExtras {
                altitude_m,
                peak_m,
                accel_g,
                uptime_s,
                sensors: s,
            }),
        })
    }

    /// One CSV line (newline-terminated) for the TCP telemetry stream.
    ///
    /// Layouts (all end with `,rssi_dbm,snr_db` for the GS link metrics):
    /// - binary packet: `flight_state,battery_mv,vbus_mv,battery_percent,rssi,snr`
    /// - short ASCII:   base 4 + `,alt_m,peak_m,accel_g,uptime_s,rssi,snr`
    /// - extended ASCII: base 4 + 4 core extra fields + 16 live-sensor columns + 3 attitude columns
    ///   `,baro_m,temp_c,press_hpa,gps_fix,gps_sats,gps_view,lat,lon,gps_alt_m,vsys_mv,imu_ok,bme_ok,pmu_ok,lora_ok,enc_count,motor_on,roll_deg,pitch_deg,yaw_deg`
    ///   + `,rssi_dbm,snr_db` (29 columns total)
    pub fn to_csv_line(&self, link: Option<LinkQuality>) -> String {
        let mut line = format!(
            "{},{},{},{}",
            self.flight_state,
            self.battery_mv,
            self.vbus_mv,
            self.battery_percent.map(i32::from).unwrap_or(-1)
        );
        if let Some(e) = self.extras {
            line.push_str(&format!(
                ",{:.2},{:.2},{:.3},{}",
                e.altitude_m, e.peak_m, e.accel_g, e.uptime_s
            ));
            if let Some(s) = e.sensors {
                line.push_str(&format!(
                    ",{:.2},{:.2},{:.2},{},{},{},{:.7},{:.7},{:.1},{},{},{},{},{},{},{},{:.1},{:.1},{:.1}",
                    s.baro_m,
                    s.temp_c,
                    s.press_hpa,
                    s.gps_fix,
                    s.gps_sats,
                    s.gps_view,
                    s.lat,
                    s.lon,
                    s.gps_alt_m,
                    s.vsys_mv,
                    s.imu_ok as u8,
                    s.bme_ok as u8,
                    s.pmu_ok as u8,
                    s.lora_ok as u8,
                    s.enc_count,
                    s.motor_on as u8,
                    s.roll_deg,
                    s.pitch_deg,
                    s.yaw_deg
                ));
            }
        }
        let l = link.unwrap_or_default();
        line.push_str(&format!(",{:.1},{:.2}\n", l.rssi_dbm, l.snr_db));
        line
    }
}

/// Uplink command to the flight controller: `[MAGIC, code, MAGIC ^ code]`.
///
/// This framing is NOT specified by the flight controller firmware we were
/// given - only the telemetry downlink layout was. You MUST add a matching
/// decoder on the flight controller side (or change these bytes to match
/// whatever it already expects) before relying on this for arming. Treat the
/// checksum as the minimum bar: a single-byte XOR will catch bit errors on
/// an otherwise-valid-CRC packet, but it is not a substitute for a real
/// arming confirmation/handshake if that matters for your safety case.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Command {
    Disarm,
    Arm,
    Ping,
}

const MAGIC: u8 = 0xC0;

impl Command {
    fn code(self) -> u8 {
        match self {
            Command::Disarm => 0x00,
            Command::Arm => 0x01,
            Command::Ping => 0x02,
        }
    }

    pub fn encode(self) -> [u8; 3] {
        let code = self.code();
        [MAGIC, code, MAGIC ^ code]
    }

    pub fn from_str(s: &str) -> Option<Self> {
        match s.trim().to_ascii_uppercase().as_str() {
            "ARM" => Some(Command::Arm),
            "DISARM" => Some(Command::Disarm),
            "PING" => Some(Command::Ping),
            _ => None,
        }
    }
}

#[test]
fn fast_vector() {
    let mut data = [
        250, 88, 2, 57, 48, 0, 0, 123, 0, 154, 0, 162, 254, 189, 6, 192, 249, 132, 3, 81, 255, 255,
    ];
    assert_eq!(
        decode_fast(&data).unwrap().to_line(None),
        "$F2,12345,2,12.3,15.4,-0.350,172.5,-160.0,90.0,0.0,0.0,81,65535\n"
    );
    assert!(decode_fast(&data[..21]).is_none());
    data[2] = 6;
    assert!(decode_fast(&data).is_none());
    assert!(
        decode_fast(&[0xfa, 0x57, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0])
            .unwrap()
            .sequence
            .is_none()
    );
}
