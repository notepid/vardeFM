//! One VardeFM station: link + modulator + receiver, speaking the VARA host protocol.
//!
//! The station is driven from outside: feed it host input and received audio, ask
//! it what to transmit, and collect its host output. It has no threads or clock.

use crate::host::{parse, Command};
use crate::VERSION;
use std::sync::Arc;
use vardefm_link::{Link, LinkConfig, LinkEvent, LinkView, Node, TxInfo, Wait};
use vardefm_modem::{Header, Modem, Receiver, RxEvent};

/// Output for the host application.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum HostOut {
    /// A command-port line (without the CR).
    Line(String),
    /// Bytes for the data port.
    Data(Vec<u8>),
}

/// A burst that has just been keyed up.
pub struct TxStart {
    pub audio: Vec<f32>,
    pub header: Header,
    pub info: TxInfo,
    pub seconds: f32,
    /// A digipeater repeat of another station's burst.
    pub repeat: bool,
}

const IAMALIVE_S: f64 = 60.0;

pub struct Station {
    pub name: String,
    modem: Arc<Modem>,
    /// The link and, if set, the digipeater.
    node: Node,
    rx: Receiver,
    out: Vec<HostOut>,
    transmitting: bool,
    busy_reported: bool,
    last_alive: f64,
    bandwidth: &'static str,
}

impl Station {
    pub fn new(name: &str, modem: Arc<Modem>, cfg: LinkConfig, seed: u32) -> Self {
        let bandwidth = if modem.ofdm.p.name == "wide" { "WIDE" } else { "NARROW" };
        Self {
            name: name.to_string(),
            node: Node::new(Link::new(modem.clone(), cfg, seed)),
            rx: Receiver::new(modem.clone()),
            modem,
            out: Vec::new(),
            transmitting: false,
            busy_reported: false,
            last_alive: 0.0,
            bandwidth,
        }
    }

    pub fn modem(&self) -> &Arc<Modem> {
        &self.modem
    }

    pub fn link_config(&self) -> &LinkConfig {
        self.node.link.config()
    }

    /// Repeat the bursts of sessions routed through any of `calls` (none: off).
    /// Works without a host and alongside our own sessions.
    pub fn set_digi(&mut self, calls: &[String]) {
        self.node.set_digi(calls);
    }

    fn line(&mut self, s: impl Into<String>) {
        self.out.push(HostOut::Line(s.into()));
    }

    /// One line from the command port.
    pub fn host_line(&mut self, now: f64, line: &str) {
        let Ok(cmd) = parse(line) else {
            self.line("WRONG");
            return;
        };
        match cmd {
            Command::MyCall(calls) => {
                self.node.link.set_mycalls(calls);
                self.line("OK");
            }
            Command::Listen(on) => {
                self.node.link.set_listen(on);
                self.line("OK");
            }
            Command::Connect { source, target, via } => match self.node.link.connect(now, &source, &target, &via) {
                Ok(()) => self.line("OK"),
                Err(()) => self.line("WRONG"),
            },
            Command::Disconnect => {
                self.line("OK");
                self.node.link.disconnect(now);
            }
            Command::Abort => {
                self.line("OK");
                self.node.link.abort(now);
            }
            Command::Version => {
                self.line("OK");
                self.line(format!("VERSION {VERSION}"));
            }
            Command::Ignored => self.line("OK"),
        }
    }

    /// Bytes from the data port (dropped when not connected).
    pub fn host_data(&mut self, data: &[u8]) {
        self.node.link.send_data(data);
    }

    /// The host closed the command port: drop any session.
    pub fn host_closed(&mut self, now: f64) {
        self.node.link.abort(now);
    }

    /// Periodic housekeeping (IAMALIVE).
    pub fn tick(&mut self, now: f64) {
        if now - self.last_alive >= IAMALIVE_S {
            self.last_alive = now;
            self.line("IAMALIVE");
        }
    }

    /// If the link wants to transmit, key up and return the audio.
    /// Call only while not transmitting.
    pub fn poll_tx(&mut self, now: f64) -> Option<TxStart> {
        debug_assert!(!self.transmitting);
        let (burst, repeat) = self.node.poll(now, self.rx.busy())?;
        let audio = self.modem.modulate(&burst);
        self.transmitting = true;
        self.rx.reset();
        self.line("PTT ON");
        Some(TxStart {
            seconds: audio.len() as f32 / self.modem.fs(),
            audio,
            info: if repeat {
                TxInfo {
                    kind: burst.header.kind,
                    level: burst.header.level,
                    ncw: burst.payload.len(),
                    ..TxInfo::default()
                }
            } else {
                self.node.link.last_tx().clone()
            },
            header: burst.header,
            repeat,
        })
    }

    /// The burst returned by `poll_tx` has been fully transmitted.
    pub fn tx_done(&mut self, now: f64) {
        self.transmitting = false;
        self.line("PTT OFF");
        self.node.tx_done(now);
    }

    pub fn transmitting(&self) -> bool {
        self.transmitting
    }

    /// The busy state last reported to the host (`BUSY ON` / `BUSY OFF`). While we
    /// transmit the receiver hears nothing, so this keeps the state from before.
    pub fn busy(&self) -> bool {
        self.busy_reported
    }

    /// Samples the receiver has been given so far. [`RxBurst::end_sample`] counts in
    /// these, which skip the audio heard while transmitting.
    pub fn rx_position(&self) -> u64 {
        self.rx.position()
    }

    /// Time of receiver sample `sample` (as in [`RxMiss::start_sample`]) on the caller's
    /// clock, which reads `end_s` at `rx_position()`. The receiver's clock stops while we
    /// transmit, so a sample's time cannot be read off its index alone.
    ///
    /// [`RxMiss::start_sample`]: vardefm_modem::RxMiss::start_sample
    pub fn rx_time(&self, sample: u64, end_s: f64) -> f64 {
        let end = self.rx_position();
        debug_assert!(sample <= end, "sample {sample} is past the receiver's position {end}");
        end_s - end.saturating_sub(sample) as f64 / self.modem.fs() as f64
    }

    /// Where the link stands, for monitoring.
    pub fn link_view(&self) -> LinkView {
        self.node.link.view()
    }

    /// The waits the link has decided on since the last call, for the log.
    pub fn take_waits(&mut self) -> Vec<Wait> {
        self.node.link.take_waits()
    }

    /// Received audio. Returns the bursts decoded and the detections given up (for
    /// logging).
    pub fn rx_audio(&mut self, now: f64, samples: &[f32]) -> Vec<RxEvent> {
        if self.transmitting {
            return Vec::new();
        }
        let events = self.rx.push(samples);
        for b in events.iter().filter_map(RxEvent::burst) {
            self.node.on_burst(now, b);
        }
        let busy = self.rx.busy();
        if busy != self.busy_reported {
            self.busy_reported = busy;
            self.line(if busy { "BUSY ON" } else { "BUSY OFF" });
        }
        events
    }

    /// Everything for the host since the last call, in order.
    pub fn take_output(&mut self) -> Vec<HostOut> {
        for e in self.node.link.take_events() {
            let o = match e {
                LinkEvent::Pending => HostOut::Line("PENDING".into()),
                LinkEvent::CancelPending => HostOut::Line("CANCELPENDING".into()),
                LinkEvent::Connected { source, destination } => {
                    HostOut::Line(format!("CONNECTED {source} {destination} {}", self.bandwidth))
                }
                LinkEvent::Disconnected => HostOut::Line("DISCONNECTED".into()),
                LinkEvent::Buffer(n) => HostOut::Line(format!("BUFFER {n}")),
                LinkEvent::Data(d) => HostOut::Data(d),
            };
            self.out.push(o);
        }
        std::mem::take(&mut self.out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use vardefm_modem::{Burst, Kind, OfdmParams};

    const CHUNK: usize = 480;

    /// Parameters of both the station under test and the station it hears.
    fn params() -> OfdmParams {
        OfdmParams::narrow()
    }

    fn station() -> Station {
        Station::new("A", Arc::new(Modem::new(params(), 0.15)), LinkConfig::default(), 1)
    }

    fn lines(st: &mut Station) -> Vec<String> {
        st.take_output()
            .into_iter()
            .filter_map(|o| match o {
                HostOut::Line(l) => Some(l),
                HostOut::Data(_) => None,
            })
            .collect()
    }

    /// Silence, then a burst from another station starting at `BURST_AT`, then
    /// silence; whole chunks.
    fn air() -> Vec<f32> {
        let other = Modem::new(params(), 0.15);
        let level = 2;
        let header = Header { kind: Kind::Data, session: 0x33, level, ncw: 1, ..Header::default() };
        let burst = other.modulate(&Burst { header, payload: vec![vec![0x5a; Modem::payload_bytes(level)]] });
        let mut air = vec![0.0f32; BURST_AT];
        air.extend(&burst);
        air.resize(air.len().div_ceil(CHUNK) * CHUNK + 300 * CHUNK, 0.0);
        air
    }

    const BURST_AT: usize = 20 * CHUNK;

    /// `busy()` follows the BUSY lines, and a decoded burst's `end_sample` is on the
    /// `rx_position()` clock: after the burst's start, and at most ncp/2 past what has
    /// been heard when it is returned (a burst is returned once its last FFT window is in).
    #[test]
    fn busy_follows_the_busy_lines() {
        let mut st = station();
        let air = air();
        let (mut on, mut off, mut decoded) = (false, false, 0);
        for (step, chunk) in air.chunks(CHUNK).enumerate() {
            for b in st.rx_audio(step as f64 * 0.01, chunk).iter().filter_map(RxEvent::burst) {
                decoded += 1;
                assert!(
                    b.end_sample <= st.rx_position() + (params().ncp / 2) as u64,
                    "step {step}: ends at {} after {}",
                    b.end_sample,
                    st.rx_position()
                );
                assert!(b.end_sample > BURST_AT as u64, "ends at {}, before the burst", b.end_sample);
            }
            for l in lines(&mut st) {
                match l.as_str() {
                    "BUSY ON" => on = true,
                    "BUSY OFF" => off = true,
                    _ => {}
                }
            }
            assert_eq!(st.busy(), on && !off, "step {step}");
        }
        assert!(on && off, "never busy, or busy to the end");
        assert_eq!(decoded, 1);
        assert_eq!(st.rx_position(), air.len() as u64);
    }

    /// Audio heard while transmitting is not given to the receiver, so `rx_position()`
    /// stands still and `busy()` keeps the state last reported. The audio is the burst
    /// that `busy_follows_the_busy_lines` shows raising BUSY when we are not transmitting.
    #[test]
    fn transmitting_holds_rx_position_and_busy() {
        let mut st = station();
        st.host_line(0.0, "MYCALL LA1AAA");
        st.host_line(0.0, "CONNECT LA1AAA LA2BBB");
        let silence = [0.0f32; CHUNK];
        let mut now = 0.0;
        while st.poll_tx(now).is_none() {
            st.rx_audio(now, &silence);
            now += 0.01;
            assert!(now < 30.0, "never keyed up");
        }
        let (pos, busy) = (st.rx_position(), st.busy());
        assert!(!busy);
        for chunk in air().chunks(CHUNK) {
            assert!(st.rx_audio(now, chunk).is_empty());
        }
        assert_eq!((st.rx_position(), st.busy()), (pos, busy));
        assert_eq!(st.link_view().state, vardefm_link::LinkState::Connecting);
    }

    /// A request heard in part before we key up is lost, even if the rest is heard after
    /// our own burst. So a station cannot decode a call from the station it is calling
    /// while its own request is on the air (PROTOCOL.md 3.1, crossed calls). The request is
    /// at -50 dBFS, under the busy detector: a louder one raises BUSY as it starts, and
    /// then we do not key up over it.
    #[test]
    fn transmitting_drops_a_half_received_request() {
        let mut other = station();
        other.host_line(0.0, "MYCALL LA2BBB");
        other.host_line(0.0, "CONNECT LA2BBB LA1AAA");
        let call = other.poll_tx(0.0).expect("a call is sent at once").audio;
        let rms = (call.iter().map(|x| x * x).sum::<f32>() / call.len() as f32).sqrt();
        let mut air = vec![0.0f32; BURST_AT];
        air.extend(call.iter().map(|x| x * 10f32.powf(-50.0 / 20.0) / rms));
        air.resize(air.len().div_ceil(CHUNK) * CHUNK + 30 * CHUNK, 0.0);
        // Hears the call, and sends its own before chunk `key_up`, if any. Returns the
        // chunk in which it first heard the channel busy, and its host's lines.
        let hear = |key_up: Option<usize>| {
            let mut st = station();
            st.host_line(0.0, "MYCALL LA1AAA");
            st.host_line(0.0, "LISTEN ON");
            let mut busy_at = None;
            for (step, chunk) in air.chunks(CHUNK).enumerate() {
                let now = step as f64 * 0.01;
                if key_up == Some(step) {
                    st.host_line(now, "CONNECT LA1AAA LA2BBB");
                    assert!(st.poll_tx(now).is_some(), "did not key up");
                    st.tx_done(now);
                }
                st.rx_audio(now, chunk);
                if st.busy() {
                    busy_at.get_or_insert(step);
                }
            }
            (busy_at, lines(&mut st))
        };
        let answered = |lines: &[String]| lines.iter().any(|l| l.starts_with("CONNECTED"));
        let (busy_at, heard) = hear(None);
        assert!(answered(&heard), "the call does not decode: {heard:?}");
        // The last moment at which a new call still goes out over the other's.
        let busy_at = busy_at.expect("never busy");
        assert!(busy_at > BURST_AT / CHUNK + 10, "nothing of the burst heard before chunk {busy_at}");
        let (_, heard) = hear(Some(busy_at));
        assert!(!answered(&heard), "decoded a call across our own transmission: {heard:?}");
    }

    /// Two stations connect, send data and disconnect, on one sample clock. An answer
    /// (to a ConnectReq, to a burst with data, to a Disc) keys up `turnaround_s` after
    /// the burst it answers was decoded, and a burst is decoded at most ncp/2 before its
    /// last sample, so the gap from the end of that burst is at least `turnaround_s`
    /// less ncp/2. Any burst, an answer or one started on a clear channel, keys up only
    /// after the other station has dropped its PTT (`txtail_s`) and its radio has had
    /// `KEYUP_S` to switch back to receive.
    #[test]
    fn a_burst_after_the_peers_keys_up_after_its_ptt_tail() {
        // A radio's switch from transmit to receive, as the FM channel simulator's
        // default key-up delay.
        const KEYUP_S: f64 = 0.05;
        let link = LinkConfig::default();
        let txtail_s = crate::EngineConfig::default().txtail_s as f64;
        for params in [OfdmParams::narrow(), OfdmParams::wide()] {
            let mode = params.name;
            let fs = params.fs as f64;
            let answer_gap_s = link.turnaround_s - (params.ncp / 2) as f64 / fs;
            let modem = Arc::new(Modem::new(params, 0.15));
            let mut st =
                [Station::new("A", modem.clone(), link.clone(), 1), Station::new("B", modem.clone(), link.clone(), 2)];
            st[0].host_line(0.0, "MYCALL LA1AAA");
            st[1].host_line(0.0, "MYCALL LA2BBB");
            st[1].host_line(0.0, "LISTEN ON");
            st[0].host_line(0.0, "CONNECT LA1AAA LA2BBB");
            let tail = (txtail_s * fs) as usize;
            // Per station: the audio on the air and the sample it started at.
            let mut tx: [Option<(Vec<f32>, usize)>; 2] = [None, None];
            // Per station: the sample just past its last burst's audio.
            let mut last_end: [Option<(usize, Header)>; 2] = [None, None];
            // Each reply: the header of the burst it answers, and the gap in seconds.
            let mut gaps: Vec<(Header, f64)> = Vec::new();
            let (mut delivered, mut closing, mut closed) = (Vec::new(), false, false);
            let mut t = 0;
            while !closed {
                assert!(t < 60 * fs as usize, "{mode}: session not closed, gaps {gaps:?}");
                if delivered.len() == 100 && !closing {
                    st[0].host_line(t as f64 / fs, "DISCONNECT");
                    closing = true;
                }
                let now = (t + CHUNK) as f64 / fs;
                for i in 0..2 {
                    let mut heard = [0.0f32; CHUNK];
                    if let Some((audio, start)) = &tx[1 - i] {
                        for (k, x) in heard.iter_mut().enumerate() {
                            *x = (t + k).checked_sub(*start).and_then(|j| audio.get(j)).copied().unwrap_or(0.0);
                        }
                    }
                    st[i].rx_audio(now, &heard);
                }
                for i in 0..2 {
                    if let Some((audio, start)) = &tx[i] {
                        if t + CHUNK >= start + audio.len() + tail {
                            st[i].tx_done(now);
                            tx[i] = None;
                        }
                    }
                    if tx[i].is_none() {
                        if let Some(x) = st[i].poll_tx(now) {
                            let start = t + CHUNK;
                            // A reply: the other station's last burst ended after ours.
                            if let Some((other, h)) =
                                last_end[1 - i].filter(|&(e, _)| last_end[i].is_none_or(|(own, _)| e > own))
                            {
                                gaps.push((h, (start - other) as f64 / fs));
                            }
                            last_end[i] = Some((start + x.audio.len(), x.header));
                            tx[i] = Some((x.audio, start));
                        }
                    }
                }
                for i in 0..2 {
                    for o in st[i].take_output() {
                        match o {
                            HostOut::Line(l) if i == 0 && l.starts_with("CONNECTED") => st[0].host_data(&[0x5a; 100]),
                            HostOut::Line(l) if i == 0 && l == "DISCONNECTED" => closed = true,
                            HostOut::Data(d) if i == 1 => delivered.extend(d),
                            _ => {}
                        }
                    }
                }
                t += CHUNK;
            }
            let answered = |h: &Header| h.ncw > 0 || h.kind == Kind::Disc;
            // Bursts with codewords and header-only bursts are decoded on different paths.
            for (what, with_codewords) in [("codewords", true), ("header only", false)] {
                assert!(
                    gaps.iter().any(|(h, _)| answered(h) && (h.ncw > 0) == with_codewords),
                    "{mode}: no answer to a burst with {what}, gaps {gaps:?}"
                );
            }
            for &(h, g) in &gaps {
                let at = format!("{mode}: {g} s after {:?} with {} codewords, gaps {gaps:?}", h.kind, h.ncw);
                assert!(g >= txtail_s + KEYUP_S, "{at}");
                if answered(&h) {
                    assert!(g >= answer_gap_s, "{at}");
                }
            }
        }
    }
}
