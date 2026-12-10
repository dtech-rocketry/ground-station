//! Wire formats for both directions of the link.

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
        })
    }

    /// One CSV line (newline-terminated) for the TCP telemetry stream:
    /// `flight_state,battery_mv,vbus_mv,battery_percent`, -1 when unknown.
    pub fn to_csv_line(&self) -> String {
        format!(
            "{},{},{},{}\n",
            self.flight_state,
            self.battery_mv,
            self.vbus_mv,
            self.battery_percent.map(i32::from).unwrap_or(-1)
        )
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
