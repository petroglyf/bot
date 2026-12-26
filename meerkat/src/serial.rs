//! Serial link to the Feather (`CircuitPython`). The wire format is specified in
//! `meerkat/FEATHER_PROTOCOL.md`; [`header_line`] and [`joints_line`] produce it.
//!
//! ASCII lines ending in `\n`:
//!
//! - `H <n> <name_0> ... <name_n-1>`: joint names in id order. Sent when the port opens
//!   and whenever the robot's joint model changes.
//! - `J <seq> <q_0> ... <q_n-1>`: joint positions (radians, or metres for prismatic
//!   joints), 4 decimals, one line per stream frame (30 Hz). A repeated `seq` means the
//!   robot's clock is paused.
//! - `# ...`: a comment; the Feather ignores it.
//!
//! And from the Feather:
//!
//! - `E <seq> <count_0> ... <count_n-1>`: raw motor encoder counts in joint-id order,
//!   `-` for a joint without a reading. Forwarded to `bot` (see [`parse_encoders`]),
//!   which converts them with the robot glb's encoder settings.
//!
//! The port reconnects by itself: unplug the Feather and plug it back in, and the header
//! is sent again. Lines the Feather prints are logged as `feather: ...`.

use std::io::{self, BufRead, BufReader, Write};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, RecvTimeoutError, SyncSender};
use std::sync::Arc;
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use bot::kits::remote::protocol::Encoders;

/// Default serial device (a USB-serial bridge). A `CircuitPython` board with native USB
/// usually appears as `/dev/ttyACM0` instead: pass `--serial`.
pub const DEFAULT_PORT: &str = "/dev/ttyUSB0";

/// Default baud rate. (Native-USB CDC ports ignore it.)
pub const DEFAULT_BAUD: u32 = 115_200;

/// How long to wait between attempts to open a missing port.
const RETRY: Duration = Duration::from_secs(1);

/// Something to send to the Feather.
#[derive(Clone, Debug, PartialEq)]
pub enum Message {
    /// The robot's joint names, in id order.
    Header(Vec<String>),
    /// One frame of joint positions.
    Joints { seq: u64, positions: Vec<f64> },
}

impl Message {
    /// The line this message becomes on the wire.
    #[must_use]
    pub fn line(&self) -> String {
        match self {
            Self::Header(names) => header_line(names),
            Self::Joints { seq, positions } => joints_line(*seq, positions),
        }
    }
}

/// `H <n> <names...>\n`. Whitespace inside a name becomes `_`, so names stay one token.
#[must_use]
pub fn header_line(names: &[String]) -> String {
    let mut line = format!("H {}", names.len());
    for name in names {
        line.push(' ');
        if name.is_empty() {
            line.push('_');
        }
        line.extend(
            name.chars()
                .map(|c| if c.is_whitespace() { '_' } else { c }),
        );
    }
    line.push('\n');
    line
}

/// `J <seq> <q...>\n`, 4 decimals per position.
#[must_use]
pub fn joints_line(seq: u64, positions: &[f64]) -> String {
    use std::fmt::Write as _;
    let mut line = format!("J {seq}");
    for q in positions {
        // Writing to a String can't fail.
        let _ = write!(line, " {q:.4}");
    }
    line.push('\n');
    line
}

/// The Feather's `E` line: `E <seq> <count_0> ... <count_n-1>`, `-` for no reading.
/// Returns `(seq, counts)`, or `None` if the line isn't a well-formed `E` line.
#[must_use]
pub fn parse_encoders(line: &str) -> Option<(u64, Vec<Option<i64>>)> {
    let mut fields = line.split_whitespace();
    if fields.next()? != "E" {
        return None;
    }
    let seq = fields.next()?.parse().ok()?;
    let counts = fields
        .map(|f| match f {
            "-" => Some(None),
            n => n.parse().ok().map(Some),
        })
        .collect::<Option<Vec<_>>>()?;
    Some((seq, counts))
}

/// Spawn the serial link. `port` is a device path, or `-` for stdout (testing).
/// Encoder readings from the Feather go to `encoders` (dropped if the channel is full,
/// so a stalled uplink never blocks reading the port).
///
/// # Errors
///
/// If the thread can't be spawned.
pub fn spawn(
    port: String,
    baud: u32,
    rx: Receiver<Message>,
    encoders: SyncSender<Encoders>,
    stop: Arc<AtomicBool>,
) -> io::Result<JoinHandle<()>> {
    thread::Builder::new()
        .name("serial".into())
        .spawn(move || run(&port, baud, &rx, &encoders, &stop))
}

fn run(
    port: &str,
    baud: u32,
    rx: &Receiver<Message>,
    encoders: &SyncSender<Encoders>,
    stop: &Arc<AtomicBool>,
) {
    let mut header: Option<String> = None;
    let mut last_error = String::new();
    while !stop.load(Ordering::Relaxed) {
        let mut out = match open(port, baud, encoders, stop) {
            Ok(out) => out,
            Err(e) => {
                if e != last_error {
                    eprintln!("serial: can't open {port}: {e} (retrying every {RETRY:?})");
                    last_error = e;
                }
                // Keep up with the stream while waiting, remembering the latest header.
                let until = Instant::now() + RETRY;
                while let Some(left) = until.checked_duration_since(Instant::now()) {
                    match rx.recv_timeout(left) {
                        Ok(Message::Header(names)) => header = Some(header_line(&names)),
                        Ok(Message::Joints { .. }) | Err(RecvTimeoutError::Timeout) => {}
                        Err(RecvTimeoutError::Disconnected) => return,
                    }
                }
                continue;
            }
        };
        last_error.clear();
        println!("serial: writing to {port}");

        let mut greeting = format!("# meerkat {}\n", env!("CARGO_PKG_VERSION"));
        if let Some(h) = &header {
            greeting.push_str(h);
        }
        if let Err(e) = out
            .write_all(greeting.as_bytes())
            .and_then(|()| out.flush())
        {
            eprintln!("serial: lost {port}: {e}");
            continue;
        }

        while !stop.load(Ordering::Relaxed) {
            let message = match rx.recv_timeout(Duration::from_millis(200)) {
                Ok(m) => m,
                Err(RecvTimeoutError::Timeout) => continue,
                Err(RecvTimeoutError::Disconnected) => return,
            };
            let line = message.line();
            if let Message::Header(_) = message {
                header = Some(line.clone());
            }
            if let Err(e) = out.write_all(line.as_bytes()).and_then(|()| out.flush()) {
                eprintln!("serial: lost {port}: {e}");
                break; // reopen
            }
        }
    }
}

/// Open the port for writing, and start reading what the Feather sends back.
fn open(
    port: &str,
    baud: u32,
    encoders: &SyncSender<Encoders>,
    stop: &Arc<AtomicBool>,
) -> Result<Box<dyn Write + Send>, String> {
    if port == "-" {
        return Ok(Box::new(io::stdout()));
    }
    match serialport::new(port, baud)
        .timeout(Duration::from_millis(100))
        .open()
    {
        Ok(device) => {
            if let Ok(reader) = device.try_clone() {
                spawn_reader(reader, encoders, stop);
            }
            Ok(Box::new(device))
        }
        // Some character devices can't take serial settings (a pty on macOS, for
        // example); USB-CDC ports like CircuitPython's ignore them anyway. Fall back to
        // plain reads and writes.
        Err(e) if is_char_device(port) => {
            let file = std::fs::OpenOptions::new()
                .read(true)
                .write(true)
                .open(port)
                .map_err(|e| e.to_string())?;
            eprintln!("serial: {port} takes no serial settings ({e}); using it as a plain device");
            if let Ok(reader) = file.try_clone() {
                spawn_reader(reader, encoders, stop);
            }
            Ok(Box::new(file))
        }
        Err(e) => Err(e.to_string()),
    }
}

#[cfg(unix)]
fn is_char_device(path: &str) -> bool {
    use std::os::unix::fs::FileTypeExt;
    std::fs::metadata(path).is_ok_and(|m| m.file_type().is_char_device())
}

#[cfg(not(unix))]
fn is_char_device(_path: &str) -> bool {
    false
}

fn spawn_reader(
    reader: impl io::Read + Send + 'static,
    encoders: &SyncSender<Encoders>,
    stop: &Arc<AtomicBool>,
) {
    let stop = Arc::clone(stop);
    let encoders = encoders.clone();
    let _ = thread::Builder::new()
        .name("serial-read".into())
        .spawn(move || read_feather(reader, &encoders, &stop));
}

/// Read the Feather's lines until the port goes away: `E` lines are forwarded as
/// encoder readings, everything else is logged.
fn read_feather(port: impl io::Read, encoders: &SyncSender<Encoders>, stop: &AtomicBool) {
    let mut reader = BufReader::new(port);
    let mut line = String::new();
    while !stop.load(Ordering::Relaxed) {
        match reader.read_line(&mut line) {
            Ok(0) => return, // closed
            Ok(_) => {
                if let Some((seq, counts)) = parse_encoders(&line) {
                    let reading = Encoders {
                        seq,
                        t_unix_us: bot::timer::now_unix_us(),
                        counts,
                    };
                    let _ = encoders.try_send(reading); // full: drop this frame
                } else {
                    println!("feather: {}", line.trim_end());
                }
                line.clear();
            }
            // A timeout keeps any partial line in `line` for the next read.
            Err(e) if e.kind() == io::ErrorKind::TimedOut => {}
            Err(_) => return,
        }
    }
}
