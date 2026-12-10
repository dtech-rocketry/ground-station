//! Plain TCP line protocol for a PC-side script.
//!
//! - Ground station -> PC: one CSV line per received telemetry packet
//!   (`TelemetryPacket::to_csv_line`), plus the occasional diagnostic line.
//! - PC -> ground station: one text command per line - `ARM`, `DISARM`, or `PING`.
//!
//! Only one client is served at a time; a new connection replaces the old one.

use std::io::{BufRead, BufReader, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::mpsc::{Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::thread;

use crate::packet::Command;

pub const PORT: u16 = 5005;

/// Runs forever, accepting one client connection at a time.
///
/// `telemetry_rx`: lines produced by the LoRa RX loop, forwarded to whichever
/// client is currently connected (dropped on the floor if nobody is).
/// `command_tx`: commands parsed from the connected client, forwarded to the
/// LoRa TX loop.
pub fn run(telemetry_rx: Receiver<String>, command_tx: Sender<Command>) -> anyhow::Result<()> {
    let current_writer: Arc<Mutex<Option<TcpStream>>> = Arc::new(Mutex::new(None));
    spawn_telemetry_forwarder(telemetry_rx, current_writer.clone());

    let listener = TcpListener::bind(("0.0.0.0", PORT))?;
    log::info!("TCP server listening on port {}", PORT);

    loop {
        let (stream, addr) = listener.accept()?;
        log::info!("ground control connected from {addr}");
        stream.set_nodelay(true).ok();

        *current_writer.lock().unwrap() = stream.try_clone().ok();
        handle_commands(stream, &command_tx);
        *current_writer.lock().unwrap() = None;

        log::info!("ground control at {addr} disconnected");
    }
}

/// Reads commands from the client until it disconnects or the socket errors.
fn handle_commands(stream: TcpStream, command_tx: &Sender<Command>) {
    let reader = BufReader::new(stream);
    for line in reader.lines() {
        let line = match line {
            Ok(l) => l,
            Err(_) => break,
        };
        match Command::from_str(&line) {
            Some(cmd) => {
                log::info!("queuing uplink command: {cmd:?}");
                if command_tx.send(cmd).is_err() {
                    break;
                }
            }
            None if line.trim().is_empty() => {}
            None => log::warn!("ignoring unrecognized command line: {line:?}"),
        }
    }
}

/// Owns `telemetry_rx` for the life of the program and writes each line to
/// whatever client is currently connected, if any.
fn spawn_telemetry_forwarder(telemetry_rx: Receiver<String>, current_writer: Arc<Mutex<Option<TcpStream>>>) {
    thread::spawn(move || {
        for line in telemetry_rx.iter() {
            let mut guard = current_writer.lock().unwrap();
            if let Some(stream) = guard.as_mut() {
                if stream.write_all(line.as_bytes()).is_err() {
                    *guard = None;
                }
            }
        }
    });
}
