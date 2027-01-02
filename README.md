# ground-station

#### Hardware:
Seeed Studio XIAO ESP32S3 & Wio-SX1262 Meshtastic LoRa Dev Kit

## What this is

Firmware for the ground station side of a rocket flight controller link. It:

- Talks to the Wio-SX1262 radio over SPI, configured to match the flight
  controller's LoRa link: **915 MHz, SF6, 500 kHz BW, CR 4/5, +22 dBm**
  (constants at the top of `src/lora.rs`, matching the Arduino
  `FlightComputerSim` sketch - they lose packets silently if SF/BW/CR do not
  match). SF6 / 500 kHz / CR 4/5 is the fastest standard LoRa modulation on the
  SX1262 and +22 dBm is its maximum TX power; it carries the 50 Hz compact
  binary telemetry frames with plenty of margin (~3 ms airtime each).
- Decodes the 6-byte `TelemetryPacket` downlink
  (`[flight_state, battery_mv_hi, battery_mv_lo, vbus_mv_hi, vbus_mv_lo, battery_percent_or_0xFF]`),
  the Arduino flight computer's full ASCII downlink (29 fields: state, source,
  accel, distance from pad, peak, battery, 16 live-sensor fields, roll/pitch/yaw),
  and its 17-byte high-rate binary frame (`0xFA 0x57 …`, 50 Hz), streaming the
  decoded results to your computer as CSV / `$F` lines.
- Runs its own Wi-Fi access point (SSID `RocketGS`, see `src/wifi.rs`) so your
  laptop connects directly to the ground station with no router needed.
- Exposes a plain TCP socket on port `5005` for a PC-side script: telemetry
  flows out as CSV lines, and typed commands (`ARM`/`DISARM`/`PING`) go in
  and get relayed up to the rocket over LoRa.

## ⚠️ Before you fly: the uplink command framing is unverified

The task this was built from gave the **downlink** (`TelemetryPacket`) byte
layout exactly - that's decoded correctly against the spec. It did **not**
give an **uplink** (arm/disarm) command format, because that lives in the
flight controller's firmware repo, which wasn't available here.

`src/packet.rs::Command::encode()` currently sends `[0xC0, code, 0xC0 ^ code]`
(`code`: 0x00=disarm, 0x01=arm, 0x02=ping) as a placeholder. **You must either
add a matching decoder to the flight controller firmware, or change these
three bytes to whatever it already expects**, before an `ARM` command sent
from the ground station will do anything on the rocket. Don't assume this
framing is correct for a live arming signal without checking both sides.

Also double check `PREAMBLE_LENGTH` (`src/lora.rs`, currently `8`, a common
default) against the flight controller's `lora.rs` - everything else
(frequency/SF/BW/CR) was given explicitly and is hardcoded to match.

## Hardware wiring

The Wio-SX1262-for-XIAO board plugs directly onto the XIAO ESP32S3's castellated
header, so there's no wiring to do - this table is for reference / in case you
ever need to rewire it (pins confirmed against Meshtastic's `seeed_xiao_s3`
board definition, since Seeed doesn't document this for the standalone board):

| Signal                  | XIAO ESP32S3 GPIO |
|--------------------------|-------------------|
| SPI SCK                 | GPIO7             |
| SPI MISO                | GPIO8             |
| SPI MOSI                | GPIO9             |
| LoRa NSS (CS)           | GPIO41            |
| LoRa RESET              | GPIO42            |
| LoRa BUSY               | GPIO40            |
| LoRa DIO1 (IRQ)         | GPIO39            |
| RF front-end enable     | GPIO38            |

The SX1262 also needs its DIO2 wired internally as the RF switch control and
DIO3 as a 1.8V TCXO supply - both are configured by command in `lora.rs::init`,
not by GPIO wiring.

The added `.cargo/config.toml` pins the `xtensa-esp32s3-espidf` target, the
`ldproxy` linker (`cargo install ldproxy --locked`), `build-std` and
`ESP_IDF_VERSION = "v5.5.5"`. `libc` is pinned to `=0.2.191` in `Cargo.toml`
because 0.2.192 changed Xtensa `wchar_t` to 2 bytes and trips `esp-idf-sys`'s
compile-time libc/bindgen check. On Windows keep the project at a short path
(e.g. `C:\gs`) because `esp-idf-sys` rejects output paths over 88 characters.
The firmware logs over USB-Serial-JTAG (115200 baud on the XIAO USB port).

## Building

This is a `std` ESP-IDF Rust project (not `no_std`/embassy).

1. Install the `esp` Rust toolchain, `espflash`, and `ldproxy` if you haven't:
   ```
   cargo install espflash ldproxy
   # + the esp-rs toolchain installer (espup), see https://github.com/esp-rs/espup
   ```
2. Build (first run also downloads/builds the ESP-IDF SDK itself - this takes
   a while and needs a few GB of disk and a decent internet connection):
   ```
   cargo build --release
   ```
3. Flash + monitor over USB:
   ```
   cargo run --release
   ```

## Using it

1. Power the board. It brings up the LoRa radio, starts the `RocketGS`
   Wi-Fi AP (password `launchpad1`, see `src/wifi.rs` to change), and starts
   listening on LoRa.
2. On your computer, join the `RocketGS` Wi-Fi network.
3. Connect a TCP client to `192.168.71.1:5005` (ESP-IDF's default AP IP).
   For a quick manual test: `nc 192.168.71.1 5005`.
   The identical CSV telemetry lines are also mirrored on the XIAO's USB-C port
   (USB-Serial-JTAG driver, 115200 8N1, non-blocking writes) so a PC can read
   the ground station over its USB cable without joining the Wi-Fi AP
   (`launch-dashboard`'s `dashboard.py --serial COM9` uses this).
4. Every decoded telemetry packet arrives as one CSV line. There are three
   layouts depending on the downlink, and every line ends with the SX1262
   link metrics `rssi_dbm,snr_db` measured by this ground station for the
   packet just received:
   ```
   # 6-byte binary packet (Rust firmware)
   flight_state,battery_mv,vbus_mv,battery_percent,rssi_dbm,snr_db
   # short ASCII FC,... line (10 fields after FC) - legacy
   flight_state,battery_mv,vbus_mv,battery_percent,alt_m,peak_m,accel_g,uptime_s,rssi_dbm,snr_db
   # extended ASCII FC,... line (29 fields after FC) - current FlightComputerSim
   flight_state,battery_mv,vbus_mv,battery_percent,alt_m,peak_m,accel_g,uptime_s,
   baro_m,temp_c,press_hpa,gps_fix,gps_sats,gps_view,lat,lon,gps_alt_m,vsys_mv,
   imu_ok,bme_ok,pmu_ok,lora_ok,enc_count,motor_on,roll_deg,pitch_deg,yaw_deg,
   rssi_dbm,snr_db
   ```
   The first four columns are always present: `battery_percent` is `-1` when the
   firmware sent the "unknown" sentinel (`0xFF`/`-1`). The trailing live-sensor
   block (BME280 barometric altitude/temperature/pressure, NMEA GPS fix /
   satellites used & in view / lat / lon / MSL altitude, PMU VSYS, sensor-health
   flags, encoder count, motor state) is appended when the downlink is the
   extended Arduino `FC,...` telemetry. `rssi_dbm`/`snr_db` come from the SX1262
   `GetPacketStatus` command (RSSI in -0.5 dBm steps, SNR in 0.25 dB steps).
   `flight_state` is the raw byte from the flight controller's `FlightState`
   enum (`0 IDLE, 1 ARMED, 2 BURN, 3 COAST, 4 DESCENT, 5 LANDED`) - this ground
   station doesn't hardcode the meaning beyond the dashboard's display labels.
   `alt_m` is the barometric **distance from the pad zero point** (0 m after the
   flight computer's `calibrate` / `altitude 0`).
   ```
   # high-rate compact binary frame (17 bytes -> $F line, 50 Hz)
   $F,<uptime_ms>,<state>,<alt_m>,<peak_m>,<accel_g>,<roll>,<pitch>,<yaw>,<rssi_dbm>,<snr_db>,<flags>
   ```
   `flags`: bit0 IMU ok, bits1-2 GPS fix, bit4 LoRa ok, bit5 idle. The RX loop
   polls DIO1 every 1 ms (`CONFIG_FREERTOS_HZ=1000` in `sdkconfig.defaults`) so
   none of the 50 Hz frames are missed; the 2 Hz ASCII frame keeps carrying the
   full sensor set.
5. Send a command by writing one line, `ARM`, `DISARM`, or `PING`, newline-terminated.
   It's queued and transmitted over LoRa on the next pass through the main
   loop (see the warning above about the uplink framing).

Only one TCP client is served at a time; connecting a new one takes over.

## Launch dashboard compatibility

Accept legacy FA 57 and v2 FA 58 packets. Forward $F and $F2 respectively over
USB Serial/JTAG and TCP. Update the dashboard and receiver before updating
FlightComputerSim. The relay queues one DZ1Z request until the next beacon.
Only the dashboard and flight computer have the pairing key. Read the
telemetry-protocol fast v2 documentation for wire units and acknowledgement codes.

Run the host tests in .github/workflows/verify.yml plus a target release build.
Bench-test both transports with the motor disconnected before deployment.
A relay transmission alone does not confirm calibration.

## Receiver identification

The station prefixes each ASCII sensor line with a separate
`$V,gs-2,fc-2,LIVE` line. Unknown controller versions are reported as
`unknown`. The new bridge consumes this information and expires it along
with the slow sensor cache. Older bridges can ignore the prefix line.
These identifiers describe compatibility generations. They do not
authenticate the hardware or uniquely identify the firmware build.
The CI artifact contains an ESP-IDF ELF named by commit.

Keep src/wire.rs in sync with the generated telemetry-protocol bindings.

## Build IDs

The version line optionally appends the receiver and controller build IDs
in that order. CI sets DARC_BUILD_ID at compile time. An absent or
unrecognized ID displays as local. Legacy consumers must ignore additional
metadata fields or be updated before deploying this receiver.
