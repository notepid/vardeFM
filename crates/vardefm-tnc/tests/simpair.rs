//! End to end: two host applications talk over the VARA TCP interface through
//! `sim-pair` (two VardeFM modems and a simulated FM link).
//!
//! Set VARDEFM_SIM_VERBOSE=1 to print every transmission.

use std::io::{Read, Write};
use std::net::{SocketAddr, TcpStream};
use std::sync::mpsc::{channel, Receiver, RecvTimeoutError};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};
use vardefm_dsp::prng::Prng;
use vardefm_sim::Fading;
use vardefm_tnc::simpair::{SimPair, SimPairConfig};

const TIMEOUT: Duration = Duration::from_secs(240);

/// A minimal host application.
struct Host {
    name: &'static str,
    cmd: TcpStream,
    data: TcpStream,
    lines: Receiver<String>,
    seen: Vec<String>,
    rx: Arc<Mutex<Vec<u8>>>,
}

impl Host {
    fn connect(name: &'static str, (cmd_addr, data_addr): (SocketAddr, SocketAddr)) -> Self {
        let cmd = TcpStream::connect(cmd_addr).unwrap();
        let data = TcpStream::connect(data_addr).unwrap();
        let (tx, lines) = channel();
        let mut r = cmd.try_clone().unwrap();
        thread::spawn(move || {
            let mut buf = [0u8; 1024];
            let mut line = Vec::new();
            while let Ok(n) = r.read(&mut buf) {
                if n == 0 {
                    break;
                }
                for &b in &buf[..n] {
                    if b == b'\r' {
                        let _ = tx.send(String::from_utf8_lossy(&line).into_owned());
                        line.clear();
                    } else {
                        line.push(b);
                    }
                }
            }
        });
        let rx = Arc::new(Mutex::new(Vec::new()));
        let (rx2, mut d) = (rx.clone(), data.try_clone().unwrap());
        thread::spawn(move || {
            let mut buf = [0u8; 4096];
            while let Ok(n) = d.read(&mut buf) {
                if n == 0 {
                    break;
                }
                rx2.lock().unwrap().extend_from_slice(&buf[..n]);
            }
        });
        // Give the modem's acceptor threads a moment to register both sockets.
        thread::sleep(Duration::from_millis(100));
        Self { name, cmd, data, lines, seen: Vec::new(), rx }
    }

    fn send(&mut self, line: &str) {
        self.cmd.write_all(format!("{line}\r").as_bytes()).unwrap();
    }

    /// Wait for a line starting with `prefix`, skipping (but recording) others.
    fn expect(&mut self, prefix: &str) -> String {
        let deadline = Instant::now() + TIMEOUT;
        loop {
            let left = deadline.saturating_duration_since(Instant::now());
            match self.lines.recv_timeout(left) {
                Ok(l) => {
                    self.seen.push(l.clone());
                    if l.starts_with(prefix) {
                        return l;
                    }
                }
                Err(RecvTimeoutError::Timeout) | Err(RecvTimeoutError::Disconnected) => {
                    panic!("{}: no '{prefix}' line; saw {:?}", self.name, self.seen)
                }
            }
        }
    }

    /// The modem's reply to the last command (OK or WRONG), skipping
    /// asynchronous lines such as IAMALIVE, BUSY and BUFFER.
    fn reply(&mut self) -> String {
        loop {
            let l = self.expect("");
            if l == "OK" || l == "WRONG" {
                return l;
            }
        }
    }

    fn command(&mut self, line: &str) {
        self.send(line);
        assert_eq!(self.reply(), "OK", "{}: {line}", self.name);
    }

    fn write(&mut self, bytes: &[u8]) {
        self.data.write_all(bytes).unwrap();
    }

    fn wait_rx(&self, n: usize) -> Vec<u8> {
        let deadline = Instant::now() + TIMEOUT;
        loop {
            let got = self.rx.lock().unwrap().clone();
            if got.len() >= n {
                return got;
            }
            assert!(Instant::now() < deadline, "{}: received only {} of {n} bytes", self.name, got.len());
            thread::sleep(Duration::from_millis(20));
        }
    }
}

fn payload(n: usize, seed: u32) -> Vec<u8> {
    // All 256 byte values (CR and 0x00 included), then pseudo-random bytes.
    let mut rng = Prng::new(seed);
    (0..n).map(|i| if i < 256 { i as u8 } else { rng.next_u32() as u8 }).collect()
}

/// Simulated time runs 20x faster than real time: fast enough for CI, slow
/// enough that host reaction times (milliseconds) stay realistic.
fn sim(mode: &str, cnr: Option<f32>, ppm: f32, seed: u64) -> SimPair {
    sim_fading(mode, cnr, ppm, seed, None)
}

fn sim_fading(mode: &str, cnr: Option<f32>, ppm: f32, seed: u64, fading: Option<Fading>) -> SimPair {
    SimPair::start(SimPairConfig {
        mode: mode.into(),
        cnr_db: cnr,
        fading,
        ppm,
        seed,
        speed: 20.0,
        a_port: 0,
        b_port: 0,
        verbose: std::env::var("VARDEFM_SIM_VERBOSE").is_ok(),
        ..SimPairConfig::default()
    })
    .unwrap()
}

/// Full session: connect A->B, 10 kB each way, graceful disconnect.
fn session(mode: &str, cnr: Option<f32>, ppm: f32, seed: u64) {
    session_fading(mode, cnr, ppm, seed, None);
}

fn session_fading(mode: &str, cnr: Option<f32>, ppm: f32, seed: u64, fading: Option<Fading>) {
    session_with(mode, cnr, ppm, seed, fading, 10_000);
}

/// Full session with `bytes` each way. Returns the simulated seconds the transfer took.
fn session_with(mode: &str, cnr: Option<f32>, ppm: f32, seed: u64, fading: Option<Fading>, bytes: usize) -> f64 {
    let sp = sim_fading(mode, cnr, ppm, seed, fading);
    let mut a = Host::connect("A", sp.addrs[0]);
    let mut b = Host::connect("B", sp.addrs[1]);

    b.command("MYCALL LA2BBB");
    b.command("LISTEN ON");
    a.command("PUBLIC ON"); // Pat sends these at start-up
    a.command("COMPRESSION TEXT");
    a.command("MYCALL LA1AAA");
    a.command("LISTEN OFF");
    a.send("VERSION");
    assert_eq!(a.reply(), "OK");
    assert!(a.expect("VERSION ").starts_with("VERSION VardeFM"));

    a.command("CONNECT LA1AAA LA2BBB");
    let bw = if mode == "wide" { "WIDE" } else { "NARROW" };
    assert_eq!(a.expect("CONNECTED"), format!("CONNECTED LA1AAA LA2BBB {bw}"));
    b.expect("PENDING");
    assert_eq!(b.expect("CONNECTED"), format!("CONNECTED LA1AAA LA2BBB {bw}"));
    let t0 = sp.stats();

    // Like a BBS: the server (B) sends first, the client answers.
    let (to_a, to_b) = (payload(bytes, seed as u32), payload(bytes, seed as u32 + 1));
    b.write(&to_a);
    a.wait_rx(1);
    a.write(&to_b);
    assert_eq!(a.wait_rx(to_a.len()), to_a, "A received corrupted data");
    assert_eq!(b.wait_rx(to_b.len()), to_b, "B received corrupted data");
    a.expect("BUFFER 0");
    let t1 = sp.stats();

    a.command("DISCONNECT");
    a.expect("DISCONNECTED");
    b.expect("DISCONNECTED");
    let t2 = sp.stats();

    let secs = t1.now - t0.now;
    let air = (t1.airtime[0] - t0.airtime[0], t1.airtime[1] - t0.airtime[1]);
    println!(
        "{mode} cnr={cnr:?} ppm={ppm} fading={} seed={seed}: 2 x {} kB in {secs:.1} s ({:.0} bit/s total), airtime A {:.1} s / B {:.1} s, \
         bursts {}, disconnect {:.1} s",
        fading.map_or("none".into(), |f| f.to_string()),
        bytes / 1000,
        2.0 * bytes as f64 * 8.0 / secs,
        air.0,
        air.1,
        t1.bursts[0] + t1.bursts[1] - t0.bursts[0] - t0.bursts[1],
        t2.now - t1.now
    );
    for h in [&a, &b] {
        assert!(!h.seen.iter().any(|l| l == "WRONG"), "{}: got WRONG", h.name);
        assert!(h.seen.iter().any(|l| l == "PTT ON") && h.seen.iter().any(|l| l == "PTT OFF"));
    }
    sp.stop();
    secs
}

#[test]
fn narrow_clean_channel() {
    session("narrow", Some(30.0), 0.0, 1);
}

#[test]
fn narrow_weak_signal_with_clock_error() {
    session("narrow", Some(12.0), 80.0, 2);
}

#[test]
fn wide_moderate_signal() {
    session("wide", Some(24.0), -50.0, 3);
}

#[test]
fn narrow_mobile_fading() {
    // A mobile path: every burst fades (Rayleigh, 20 Hz Doppler) at 30 dB mean CNR.
    // Some bursts are lost or partly decoded; ARQ and rate adaptation must still
    // deliver every byte intact.
    session_fading("narrow", Some(30.0), 0.0, 5, Some(Fading::rayleigh(20.0)));
}

/// Soak test of the ARQ on a mobile path: 50 kB each way under Rayleigh fading, which
/// loses random codewords and whole bursts, over `SEEDS` seeds (default 8). Every
/// byte must arrive intact.
/// `cargo test --release -p vardefm-tnc --test simpair fading_soak -- --ignored --nocapture`
/// Environment: `SEEDS`, `CNR` (mean, default 22 dB), `FADING` (default rayleigh:20),
/// `MODE` (narrow or wide).
#[test]
#[ignore]
fn fading_soak() {
    let var = |k: &str, d: &str| std::env::var(k).unwrap_or_else(|_| d.into());
    let seeds: u64 = var("SEEDS", "8").parse().expect("SEEDS");
    let cnr: f32 = var("CNR", "22").parse().expect("CNR");
    let fading: Fading = var("FADING", "rayleigh:20").parse().expect("FADING");
    let mode = var("MODE", "narrow");
    assert!(mode == "narrow" || mode == "wide", "MODE must be narrow or wide");
    let mut secs: Vec<f64> =
        (0..seeds).map(|s| session_with(&mode, Some(cnr), 0.0, 100 + s, Some(fading), 50_000)).collect();
    secs.sort_by(f64::total_cmp);
    println!(
        "{mode} {fading} at {cnr} dB: {seeds} sessions, transfer time min {:.0} s, median {:.0} s, max {:.0} s",
        secs[0],
        secs[secs.len() / 2],
        secs[secs.len() - 1]
    );
}

#[test]
fn connect_to_nobody_fails_in_bounded_time() {
    let sp = sim("narrow", Some(30.0), 0.0, 4);
    let mut a = Host::connect("A", sp.addrs[0]);
    a.command("MYCALL LA1AAA");
    let t0 = sp.stats().now;
    a.command("CONNECT LA1AAA LA9ZZZ");
    a.expect("DISCONNECTED");
    let t = sp.stats().now - t0;
    assert!(t < 30.0, "gave up after {t:.1} s");
    assert!(!a.seen.iter().any(|l| l.starts_with("CONNECTED")));
    sp.stop();
}

/// HamBBS regression: DISCONNECT sent right after a data write (no wait for
/// BUFFER 0) must still deliver every byte written before it. Simulation runs as
/// fast as possible, the worst case for the race between the two sockets.
/// Between sessions, DISCONNECT and ABORT for the ended link must be ignored.
#[test]
fn disconnect_right_after_write_delivers_everything() {
    let sp = SimPair::start(SimPairConfig {
        mode: "wide".into(),
        cnr_db: Some(35.0),
        seed: 6,
        speed: 0.0,
        a_port: 0,
        b_port: 0,
        verbose: std::env::var("VARDEFM_SIM_VERBOSE").is_ok(),
        ..SimPairConfig::default()
    })
    .unwrap();
    let mut a = Host::connect("A", sp.addrs[0]);
    let mut b = Host::connect("B", sp.addrs[1]);
    b.command("MYCALL LA2BBB");
    b.command("LISTEN ON");
    a.command("MYCALL LA1AAA");
    let mut expected = Vec::new();
    for (round, size) in [1usize, 700, 3000, 5000, 64].into_iter().enumerate() {
        a.command("CONNECT LA1AAA LA2BBB");
        a.expect("CONNECTED");
        b.expect("CONNECTED");
        let data = payload(size, 100 + round as u32);
        expected.extend_from_slice(&data);
        a.write(&data);
        a.send("DISCONNECT"); // immediately, no BUFFER wait
        assert_eq!(a.reply(), "OK");
        a.expect("DISCONNECTED");
        b.expect("DISCONNECTED");
        let got = b.wait_rx(expected.len());
        assert_eq!(got, expected, "round {round}: B is missing data");

        // Stale commands for the ended link: OK, and nothing else happens.
        let mark = a.seen.len();
        a.command("DISCONNECT");
        a.command("ABORT");
        thread::sleep(Duration::from_millis(50));
        while let Ok(l) = a.lines.try_recv() {
            a.seen.push(l);
        }
        assert!(
            !a.seen[mark..].iter().any(|l| l == "DISCONNECTED" || l == "WRONG"),
            "round {round}: stale DISCONNECT/ABORT had an effect: {:?}",
            &a.seen[mark..]
        );
    }
    sp.stop();
}

/// Every write to the data port is followed by a BUFFER report, so a host can
/// wait for a report newer than its last write before disconnecting. Here every write
/// changes the length; a write that leaves it as last reported is covered by the link's
/// `write_is_reported_even_when_the_buffer_length_is_unchanged`.
#[test]
fn buffer_report_follows_every_write() {
    let sp = sim("narrow", Some(30.0), 0.0, 7);
    let mut a = Host::connect("A", sp.addrs[0]);
    let mut b = Host::connect("B", sp.addrs[1]);
    b.command("MYCALL LA2BBB");
    b.command("LISTEN ON");
    a.command("MYCALL LA1AAA");
    a.command("CONNECT LA1AAA LA2BBB");
    a.expect("CONNECTED");
    for i in 0..5 {
        a.write(&payload(10, i));
        let l = a.expect("BUFFER ");
        let n: usize = l[7..].parse().unwrap();
        assert!(n > 0, "write {i}: report after the write still says {l}");
        // Wait for the acknowledgement's report before the next write, so that no
        // report is in flight when it goes out and the one we see is its own. (A
        // fixed drain delay raced the ack on slow CI runners.)
        a.expect("BUFFER 0");
    }
    sp.stop();
}

#[test]
fn wrong_commands_and_abort() {
    let sp = sim("narrow", Some(30.0), 0.0, 5);
    let mut a = Host::connect("A", sp.addrs[0]);
    let mut b = Host::connect("B", sp.addrs[1]);
    a.send("FOO BAR");
    assert_eq!(a.reply(), "WRONG");
    for bad in [
        "CONNECT LA1AAA LA2BBB VIA",
        "CONNECT LA1AAA LA2BBB VIA LA3AAA LA3BBB LA3CCC",
        "CONNECT LA1AAA LA2BBB VIA LA3AAA LA3BBB LA3CCC LA3DDD",
    ] {
        a.send(bad);
        assert_eq!(a.reply(), "WRONG", "{bad}");
    }
    b.command("MYCALL LA2BBB");
    b.command("LISTEN ON");
    a.command("MYCALL LA1AAA");
    a.command("CONNECT LA1AAA LA2BBB");
    a.expect("CONNECTED");
    b.expect("CONNECTED");
    a.command("ABORT");
    a.expect("DISCONNECTED");
    b.expect("DISCONNECTED");
    sp.stop();
}

#[test]
fn connect_via_digipeater() {
    via_digipeater(Some(30.0), None, 6);
}

#[test]
fn digipeater_under_fading() {
    // Each hop fades on its own (Rayleigh, 20 Hz): codewords the digipeater loses go
    // on as void segments, and the end stations must resend them through it.
    via_digipeater(Some(24.0), Some(Fading::rayleigh(20.0)), 7);
}

fn via_digipeater(cnr: Option<f32>, fading: Option<Fading>, seed: u64) {
    // A and B cannot hear each other; LA3DDD sits between them.
    let sp = SimPair::start(SimPairConfig {
        cnr_db: cnr,
        fading,
        seed,
        speed: 20.0,
        a_port: 0,
        b_port: 0,
        verbose: std::env::var("VARDEFM_SIM_VERBOSE").is_ok(),
        digis: vec!["LA3DDD".into()],
        ..SimPairConfig::default()
    })
    .unwrap();
    let mut a = Host::connect("A", sp.addrs[0]);
    let mut b = Host::connect("B", sp.addrs[1]);
    b.command("MYCALL LA2BBB");
    b.command("LISTEN ON");
    a.command("MYCALL LA1AAA");

    // Directly, B is out of range.
    a.command("CONNECT LA1AAA LA2BBB");
    a.expect("DISCONNECTED");

    a.command("CONNECT LA1AAA LA2BBB via la3ddd");
    assert_eq!(a.expect("CONNECTED"), "CONNECTED LA1AAA LA2BBB NARROW");
    b.expect("PENDING");
    assert_eq!(b.expect("CONNECTED"), "CONNECTED LA1AAA LA2BBB NARROW");

    let (to_a, to_b) = (payload(4_000, 60), payload(4_000, 61));
    b.write(&to_a);
    a.wait_rx(1);
    a.write(&to_b);
    assert_eq!(a.wait_rx(to_a.len()), to_a, "A received corrupted data");
    assert_eq!(b.wait_rx(to_b.len()), to_b, "B received corrupted data");
    a.expect("BUFFER 0");

    a.command("DISCONNECT");
    a.expect("DISCONNECTED");
    b.expect("DISCONNECTED");
    let st = sp.stats();
    assert!(st.bursts[1] > 0, "the digipeater repeated nothing");
    println!(
        "via digipeater, fading {}: {:.0} s, airtime A {:.1} s / D1 {:.1} s / B {:.1} s",
        fading.map_or("none".into(), |f| f.to_string()),
        st.now,
        st.airtime[0],
        st.airtime[1],
        st.airtime[2]
    );
    sp.stop();
}

#[test]
fn start_refuses_bad_digipeater_settings() {
    let cfg = |digis: &[&str], hop_margin_s: f64| SimPairConfig {
        a_port: 0,
        b_port: 0,
        verbose: false,
        digis: digis.iter().map(|d| d.to_string()).collect(),
        hop_margin_s,
        ..SimPairConfig::default()
    };
    let refused = |c: SimPairConfig| SimPair::start(c).err().map(|e| e.to_string());
    assert_eq!(refused(cfg(&["LA3A", "LA3B", "LA3C"], 0.5)).as_deref(), Some("at most two digipeaters"));
    for same in [&["LA3DDD", "LA3DDD"], &["LA3DDD", "la3ddd"]] {
        assert_eq!(refused(cfg(same, 0.5)).as_deref(), Some("each digipeater needs its own call sign"));
    }
    for (padded, shown) in [(" LA3DDD", "\" LA3DDD\""), ("LA3DDD ", "\"LA3DDD \""), ("", "\"\"")] {
        let why = format!("digipeater {shown}: not a valid call sign");
        assert_eq!(refused(cfg(&["LA3DDD", padded], 0.5)), Some(why));
    }
    for margin in [-1.0, 10.5, f64::NAN] {
        assert_eq!(refused(cfg(&["LA3DDD"], margin)).as_deref(), Some("hop margin must be from 0 to 10 seconds"));
    }
    assert!(refused(cfg(&["LA3DDD", "LA4EEE"], 10.0)).is_none());
}

#[test]
fn start_refuses_a_doppler_at_or_above_fs_over_2() {
    let fading = Some("rayleigh:30000".parse::<Fading>().unwrap());
    let err =
        SimPair::start(SimPairConfig { a_port: 0, b_port: 0, verbose: false, fading, ..SimPairConfig::default() })
            .err()
            .expect("started with a 30 kHz Doppler");
    assert_eq!(err.kind(), std::io::ErrorKind::InvalidInput);
    assert!(err.to_string().contains("fs/2"), "{err}");
}

#[test]
fn start_refuses_a_tilt_the_simulator_does_not_model() {
    let cfg = SimPairConfig { a_port: 0, b_port: 0, verbose: false, tx_tilt: 7.0, ..SimPairConfig::default() };
    let err = SimPair::start(cfg).err().expect("started with a tilt of 7 dB/octave");
    assert_eq!(err.kind(), std::io::ErrorKind::InvalidInput);
    assert!(err.to_string().contains("TX tilt"), "{err}");
}

#[test]
fn start_refuses_a_keyup_not_shorter_than_txdelay() {
    for (keyup_s, txdelay_s) in [(0.1, 0.1), (f32::INFINITY, 0.1), (f32::NAN, 0.1), (0.05, f32::NAN)] {
        let cfg =
            SimPairConfig { a_port: 0, b_port: 0, verbose: false, keyup_s, txdelay_s, ..SimPairConfig::default() };
        let err = SimPair::start(cfg).err().expect("started with keyup >= txdelay");
        assert_eq!(
            err.to_string(),
            "txdelay must be longer than the key-up delay",
            "keyup {keyup_s}, txdelay {txdelay_s}"
        );
    }
}
