//! Wire formats for both directions of the link.

/// Extra fields only present in the Arduino flight computer's ASCII telemetry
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
    /// Optional altitude/accel fields (ASCII telemetry only).
    pub extras: Option<FlightExtras>,
}

impl TelemetryPacket {
    pub const WIRE_LEN: usize = 6;

    pub fn decode(bytes: &[u8]) -> Option<Self> {
        if bytes.len() != Self::WIRE_LEN {
            return None;
        }
        let battery_percent = if bytes[5] == 0xFF { None } else { Some(bytes[5]) };
        Some(Self {
            flight_state: bytes[0],
            battery_mv: u16::from_be_bytes([bytes[1], bytes[2]]),
            vbus_mv: u16::from_be_bytes([bytes[3], bytes[4]]),
            battery_percent,
            extras: None,
        })
    }

    /// Parses the ASCII telemetry line the Arduino flight computer
    /// (`FlightComputerSim.ino`) broadcasts over LoRa:
    /// `FC,<STATE>,<SRC>,<accel_g>,<alt_m>,<peak_m>,<vbat_V>,<vbus_V>,<soc>,<uptime_s>`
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
        let accel_g: f32 = fields.next()?.parse().ok()?;
        let altitude_m: f32 = fields.next()?.parse().ok()?;
        let peak_m: f32 = fields.next()?.parse().ok()?;
        let vbat_v: f32 = fields.next()?.parse().ok()?;
        let vbus_v: f32 = fields.next()?.parse().ok()?;
        let soc: i32 = fields.next()?.parse().ok()?;
        let uptime_s: u32 = fields.next().and_then(|s| s.trim().parse().ok()).unwrap_or(0);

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
            }),
        })
    }

    /// One CSV line (newline-terminated) for the TCP telemetry stream:
    /// `flight_state,battery_mv,vbus_mv,battery_percent` (-1 when unknown).
    /// When `extras` are available (ASCII telemetry) four more columns are
    /// appended: `,alt_m,peak_m,accel_g,uptime_s`.
    pub fn to_csv_line(&self) -> String {
        let base = format!(
            "{},{},{},{}",
            self.flight_state,
            self.battery_mv,
            self.vbus_mv,
            self.battery_percent.map(i32::from).unwrap_or(-1)
        );
        match self.extras {
            Some(e) => format!(
                "{base},{:.2},{:.2},{:.3},{}\n",
                e.altitude_m, e.peak_m, e.accel_g, e.uptime_s
            ),
            None => base + "\n",
        }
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
