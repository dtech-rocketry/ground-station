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

type SharedWriter = Arc<Mutex<Option<Arc<TcpStream>>>>;

/// Runs forever, accepting one client connection at a time.
///
/// `telemetry_rx`: lines produced by the LoRa RX loop, forwarded to whichever
/// client is currently connected (dropped on the floor if nobody is).
/// `command_tx`: commands parsed from the connected client, forwarded to the
/// LoRa TX loop.
pub fn run(
    telemetry_rx: Receiver<String>,
    command_tx: Sender<Command>,
    pad_tx: std::sync::mpsc::SyncSender<[u8; 52]>,
) -> anyhow::Result<()> {
    let current_writer: SharedWriter = Arc::new(Mutex::new(None));
    spawn_telemetry_forwarder(telemetry_rx, current_writer.clone());

    let listener = TcpListener::bind(("0.0.0.0", PORT))?;
    log::info!("TCP server listening on port {}", PORT);

    loop {
        let (stream, addr) = listener.accept()?;
        log::info!("ground control connected from {addr}");
        stream.set_nodelay(true).ok();

        // NOTE: do NOT use TcpStream::try_clone() here. On ESP-IDF it fails
        // (`try_clone() -> Err`), which silently left the forwarder without a
        // writer and the TCP client received nothing. Rust's std implements
        // Read/Write for `&TcpStream`, so a single socket in an Arc is shared
        // between the command reader (this thread) and the telemetry forwarder.
        let stream = Arc::new(stream);
        *current_writer.lock().unwrap() = Some(stream.clone());
        handle_commands(&stream, &command_tx, &pad_tx);
        *current_writer.lock().unwrap() = None;

        log::info!("ground control at {addr} disconnected");
    }
}

/// Reads commands from the client until it disconnects or the socket errors.
fn handle_commands(
    stream: &TcpStream,
    command_tx: &Sender<Command>,
    pad_tx: &std::sync::mpsc::SyncSender<[u8; 52]>,
) {
    let reader = BufReader::new(stream);
    for line in reader.lines() {
        let line = match line {
            Ok(l) => l,
            Err(_) => break,
        };
        if let Some(frame) = crate::pad::request(line.as_bytes()) {
            let _ = pad_tx.try_send(frame);
            continue;
        }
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
fn spawn_telemetry_forwarder(telemetry_rx: Receiver<String>, current_writer: SharedWriter) {
    thread::spawn(move || {
        for line in telemetry_rx.iter() {
            let mut guard = current_writer.lock().unwrap();
            if let Some(stream) = guard.as_ref() {
                let mut sock: &TcpStream = stream.as_ref();
                if let Err(e) = sock.write_all(line.as_bytes()) {
                    log::warn!("telemetry write to client failed: {e:?}");
                    *guard = None;
                }
            }
        }
    });
}
