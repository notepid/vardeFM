//! VardeFM ARQ link layer.
//!
//! A pure state machine: the caller passes in the current time, received bursts,
//! host commands and whether the channel is busy. It asks [`Node::poll`] what to
//! transmit, and reads host notifications from [`Link::take_events`]. A [`Node`] is a
//! [`Link`] with the radio's side of it: bursts in, bursts out.
//!
//! # Protocol summary
//! - **Connect:** the caller sends `ConnectReq` (session id + call signs) and the
//!   called station answers `ConnectAck`. Requests are retried
//!   `connect_attempts` times.
//! - **Data:** a byte stream in each direction, numbered by byte offset. Each
//!   payload codeword carries one segment: `offset (24 bits) | length (8 bits) | data`.
//! - **Acknowledgements:** every burst carries `ack_offset`, the next byte expected
//!   from the peer, plus a bitmap of which codewords of the peer's last burst
//!   decoded. A sender resends everything not covered by either.
//! - **Turns:** after receiving a burst that carried data (or a POLL), a station
//!   answers after `turnaround_s`. Its answer carries acks and any data of its
//!   own. If neither side has anything to send, the link goes quiet. A station
//!   that then gets data from its host starts a burst once the channel is clear.
//!   After `ConnectAck`, the called station may send first; the caller waits one
//!   response period for it.
//! - **Rate adaptation:** each burst names the speed level the peer should use
//!   next. It is chosen from the measured SNR (normalized for the per-level
//!   transmit drive) and stepped down after codeword failures or timeouts.
//! - **Disconnect:** after the host's DISCONNECT, once all sent data is
//!   acknowledged, the station sends `Disc` and the peer answers `DiscAck`. Both
//!   then report DISCONNECTED.
//! - **Digipeaters:** a session may run through up to two digipeaters
//!   ([`Digipeater`]), which repeat each burst. Every burst of such a session is
//!   marked routed in its header; direct sessions' bursts are not, and are never
//!   repeated. The endpoints accept only the copy that has passed every digipeater,
//!   and wait longer for answers.

mod commands;
mod digi;
mod node;
mod rx;
mod session;
mod timing;
mod tx;
mod wire;
pub use digi::Digipeater;
pub use node::Node;

use std::collections::{BTreeMap, VecDeque};
use std::sync::Arc;
use vardefm_dsp::prng::Prng;
use vardefm_modem::{Burst, Header, Kind, Modem, RxBurst, FLAG_ROUTED, FLAG_UP, LEVELS};
use wire::parse_calls;

/// Estimated SNR (dB, as reported by the receiver) on a burst sent at each level, at
/// which that level decodes reliably in the FM channel simulator (see the
/// `level_table` benchmark). Each level has its own transmit drive, so a burst
/// measured at one level is normalized to the drive of another before comparing.
///
/// Each value is the highest SNR of any burst at that level with a failed codeword,
/// or the lowest SNR from which every burst decoded fully if higher, rounded up to
/// 0.5 dB, in the worse of the two modes. So with the margin, a level is only
/// requested at least 1 dB above every failure seen. Below about 10 dB the SNR
/// estimate falls fast with CNR (FM threshold), so the low levels' values are small
/// or negative; level 0's is never used.
pub const SNR_THRESHOLDS_DB: [f32; 7] = [-2.0, 1.5, 4.5, 7.0, 11.0, 15.0, 18.0];
const SNR_MARGIN_DB: f32 = 1.0;

/// Highest level whose threshold (plus margin) the SNR would reach, given `snr_db`
/// measured on a burst sent at `rx_level`. Each level has its own drive and clipping
/// floor, so the SNR is first predicted for that level ([`Modem::predict_snr_db`]).
pub fn level_by_snr(modem: &Modem, snr_db: f32, rx_level: u8) -> u8 {
    SNR_THRESHOLDS_DB
        .iter()
        .enumerate()
        .rposition(|(l, &t)| modem.predict_snr_db(snr_db, rx_level, l as u8) >= t + SNR_MARGIN_DB)
        .unwrap_or(0) as u8
}

const SEGMENT_HEADER: usize = 4;
/// Largest random back-off before a burst we start (a routed retry's is spread wider).
const RETRY_BACKOFF_S: f64 = 0.4;
/// How much longer the called station of a direct session waits before a Data retry than
/// the caller does, in retry slots (see [`Link::retry_slot_s`]): enough for the caller's
/// retry, with its random back-off, to have been heard as a busy channel, also when the
/// caller's burst was the longer one. The called station's wait for an answer then runs
/// out under that burst and restarts only `BUSY_RECHECK_S` after the channel clears,
/// while the caller waits its whole `response_timeout_s`.
const CALLED_RETRY_SLOTS: f64 = 3.0;
/// Shortest retry slot. A slot is longer than the time from one station's decision to
/// send until the other hears the channel busy. It does not cover the random back-off
/// that each retry also has: see [`Link::retry_slot_s`].
const RETRY_SLOT_S: f64 = 0.7;
/// Time allowed, beyond our own leader, for the other station's busy detector and its
/// last look at the channel before it keys up.
const BUSY_LAG_S: f64 = 0.4;
/// A direct session's Data retries wait a random number of slots below this, from the
/// second retry on: one entry per retry, the last for all later ones.
const RETRY_SLOTS: [u32; 3] = [2, 4, 8];
/// Largest random addition to the wait between connect requests.
const CONNECT_JITTER_S: f64 = 0.5;
/// While the channel is busy, a burst that is due is put off by this much, again and
/// again until the channel is clear.
const BUSY_RECHECK_S: f64 = 0.3;
/// Most Discs a session sends when it closes by DISCONNECT.
const MAX_DISC_TRIES: u32 = 4;
/// Largest `hop_margin_s`. A digipeater does not know the end stations' margin, so the
/// lifetimes of its sessions are sized for this one.
pub const MAX_HOP_MARGIN_S: f64 = 10.0;
const OFFSET_MOD: u64 = 1 << 24;
/// Segment length byte of a codeword a digipeater could not decode (a real segment
/// holds at most 242 bytes). The receiver treats it as a failed codeword.
const VOID_LEN: u8 = 0xff;

#[derive(Clone, Debug, PartialEq)]
pub struct LinkConfig {
    /// Gap between receiving a burst and answering it.
    pub turnaround_s: f64,
    /// How long to wait for the peer to start answering before retrying.
    /// The wait is extended while the channel is busy.
    pub response_timeout_s: f64,
    pub connect_attempts: u32,
    /// Consecutive unanswered bursts before the link is declared lost.
    pub max_retries: u32,
    /// Delay between DISCONNECT and closing, so data written just before it
    /// (on the separate data socket) is still sent.
    pub disconnect_grace_s: f64,
    /// Probe a silent link after this long.
    pub keepalive_s: f64,
    /// Level used until the peer asks for another.
    pub start_level: u8,
    pub max_level: u8,
    /// Extra wait per digipeater hop, beyond airtime and turnaround: a digipeater's
    /// decoding time and the delay before its transmitter is up. From 0 to
    /// [`MAX_HOP_MARGIN_S`].
    pub hop_margin_s: f64,
    /// Give up once a busy channel has held back a burst we want to start (a connect
    /// request, a retry, data, a keepalive or a Disc) this long, with no progress: none
    /// of our own link's bursts went out and we accepted none from the peer. A quiet
    /// moment too short for the burst to go out does not count as progress, nor does a
    /// digipeater repeat. Without this a carrier or other stations' traffic could keep a
    /// dead session, or a connect attempt, open forever. A dropped session's Disc goes
    /// out once the channel is quiet, in case the peer is there but we cannot decode it,
    /// unless the channel stays busy for this long again. An ABORT's Disc is dropped the
    /// same way, once a busy channel has held it back this long (see [`Link::abort`]).
    ///
    /// The link raises a smaller value to a floor chosen to cover an exchange with the
    /// peer through the session's digipeaters (the longest burst plus two of the called
    /// station's longest retry waits), so that the peer's own bursts and their repeats do
    /// not trigger it; 0 means "use the floor". `f64::INFINITY` turns the drop off for a
    /// session or a connect attempt, but not for an ABORT's Disc: that is then dropped
    /// once a busy channel has held it back for the floor.
    /// [`Link::new`] panics on a negative or NaN value.
    pub busy_timeout_s: f64,
}

impl Default for LinkConfig {
    fn default() -> Self {
        Self {
            turnaround_s: 0.2,
            response_timeout_s: 1.2,
            connect_attempts: 5,
            max_retries: 8,
            disconnect_grace_s: 0.3,
            keepalive_s: 30.0,
            start_level: 1,
            max_level: LEVELS.len() as u8 - 1,
            hop_margin_s: 0.5,
            busy_timeout_s: 60.0,
        }
    }
}

/// Notifications for the host application.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LinkEvent {
    Pending,
    CancelPending,
    /// `source` is the calling station.
    Connected {
        source: String,
        destination: String,
    },
    Disconnected,
    /// Bytes queued for transmission and not yet acknowledged.
    Buffer(usize),
    Data(Vec<u8>),
}

/// What the last transmitted burst contained (for logging).
#[derive(Clone, Debug, Default)]
pub struct TxInfo {
    pub kind: Kind,
    pub level: u8,
    pub ncw: usize,
    /// Payload bytes in this burst, including resent bytes.
    pub bytes: usize,
    pub resent_bytes: usize,
    /// Consecutive retry number (0 = first attempt).
    pub retry: u32,
}

#[derive(Clone, Debug, Default)]
pub struct LinkStats {
    pub bursts_sent: u64,
    pub retries: u64,
    pub payload_bytes_sent: u64,
    pub bytes_resent: u64,
    pub bytes_delivered: u64,
    pub codewords_received: u64,
    pub codewords_failed: u64,
}

/// The digipeaters of a session, in order from the calling station.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
struct Route {
    digis: Vec<String>,
    caller: bool,
}

impl Route {
    fn hops(&self) -> u8 {
        self.digis.len() as u8
    }

    /// Flags for our bursts. A routed session marks every burst routed, not yet
    /// repeated, with UP from the called station. Direct sessions set none, as
    /// released versions do.
    fn out_flags(&self) -> u8 {
        match (self.digis.is_empty(), self.caller) {
            (true, _) => 0,
            (false, true) => FLAG_ROUTED,
            (false, false) => FLAG_ROUTED | FLAG_UP,
        }
    }

    /// True if a burst is the peer's, after every digipeater. On a routed session this
    /// drops copies heard directly or part way along the path, our own echoes, and
    /// direct bursts that reuse the id. A direct session takes only unrouted bursts
    /// without UP, as every version sends them: a routed caller's burst heard directly,
    /// or a copy repeated by a digipeater, is not the peer's.
    fn accepts(&self, h: &Header) -> bool {
        if self.digis.is_empty() {
            !h.routed() && !h.up()
        } else {
            h.routed() && h.up() == self.caller && h.hop() == self.hops()
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Phase {
    /// Nothing to do until something happens.
    Idle,
    /// Transmit a burst of `kind` at time `at`. `initiated`: we start the exchange
    /// ourselves (not answering the peer), or it is a retry: give way if the channel
    /// turns busy.
    Respond { at: f64, kind: Kind, initiated: bool },
    /// Our burst is on the air. `initiated` as for `Respond`.
    Sending { kind: Kind, retry: bool, initiated: bool },
    /// Waiting for the peer. `retry`: resend if it does not answer.
    Wait { deadline: f64, retry: bool },
}

struct Session {
    id: u8,
    local: String,
    remote: String,
    route: Route,
    /// Airtime of our last burst, seconds.
    last_tx_s: f64,
    // Transmit side: tx_buf holds every byte from tx_base that is not yet
    // cumulatively acknowledged. `delivered` lists ranges the peer has received
    // out of order; `in_flight` the ranges sent in our last burst, by codeword.
    tx_base: u64,
    tx_buf: VecDeque<u8>,
    delivered: Vec<(u64, u64)>,
    in_flight: Vec<(u64, u64)>,
    /// Highest byte offset ever sent (anything below it is a resend).
    sent_high: u64,
    burst_id: u8,
    // Receive side.
    rx_next: u64,
    rx_ooo: BTreeMap<u64, Vec<u8>>,
    ack_burst: u8,
    ack_bitmap: u32,
    /// Level the peer asked us to use.
    peer_level: u8,
    /// Level we ask the peer to use.
    req_level: u8,
    phase: Phase,
    retries: u32,
    /// A Data retry of ours found the channel busy when it was due and went back to
    /// listening, and we have neither sent nor decoded a burst since.
    gave_way: bool,
    /// Where the retry slots begin in the wait before the burst we are about to start
    /// (they end at `Phase::Respond::at`). `INFINITY` if that wait has none.
    slots_from: f64,
    closing: Option<f64>,
    disc_tries: u32,
    /// We have sent a burst of this session, so the peer may have heard of it: the
    /// caller from the start (its ConnectReq), the called station once its ConnectAck
    /// goes out. ABORT before that ends the session without a Disc.
    answered: bool,
    last_heard: f64,
    /// Called station: until then, unless the caller has sent a burst of the session,
    /// the caller may have missed our ConnectAck and still be retrying its ConnectReq.
    /// Our retries then send the ConnectAck again instead of Data. After it, a caller
    /// that missed the ConnectAck has given up. `NEG_INFINITY` once answered, and for
    /// the caller.
    ack_until: f64,
    /// Called station: the end of the caller's call window, from its first ConnectReq.
    /// Unlike `ack_until` it is kept once answered. `NEG_INFINITY` for the caller.
    call_until: f64,
}

/// A recently closed session. While idle, a Disc of it is answered with a DiscAck (the
/// peer missed ours). An aborted one is answered more widely, for a while (PROTOCOL 3.3);
/// it is kept apart (`Link::aborted`), so that a later session ending does not end that.
struct Closed {
    id: u8,
    route: Route,
    /// Aborted sessions only: while it is open, whatever our state, a burst of the
    /// session gets an answer in its slot, a Disc a DiscAck and anything else a Disc.
    /// `None` for a session that was not aborted, and once the window has closed.
    window: Option<AnswerWindow>,
    /// The calls its ConnectReq and ConnectAck carry.
    calls: Calls,
    /// Our Disc for the session. It acks only what had reached the host at the close,
    /// with an empty bitmap, so the peer does not take data we threw away as delivered.
    disc: Header,
}

impl Closed {
    fn of(s: &Session) -> Closed {
        let disc = Header {
            kind: Kind::Disc,
            session: s.id,
            req_level: s.req_level,
            burst_id: (s.burst_id + 1) % 8,
            ack_burst: s.ack_burst,
            ack_offset: (s.rx_next % OFFSET_MOD) as u32,
            flags: s.route.out_flags(),
            ..Header::default()
        };
        Closed { id: s.id, route: s.route.clone(), window: None, calls: s.calls(), disc }
    }

    /// True if the session is answered at `now`.
    fn answered(&self, now: f64) -> bool {
        self.window.is_some_and(|w| now <= w.until)
    }

    /// True if `rx` is a burst of this session from the peer: by id, hop count and
    /// direction. Most bursts carry no call signs, so the digipeaters' names are not
    /// checked.
    fn owns(&self, rx: &RxBurst) -> bool {
        self.id == rx.header.session && self.route.accepts(&rx.header)
    }

    /// True if the calls `rx` carries, as a ConnectReq or ConnectAck, are this session's.
    fn is_own_call(&self, rx: &RxBurst) -> bool {
        self.calls.carried_by(rx)
    }
}

/// The calls of a session's ConnectReq and ConnectAck, normalised: caller, called
/// station, and the path as listed from the caller.
#[derive(Clone, Debug, PartialEq)]
struct Calls {
    caller: String,
    called: String,
    path: Vec<String>,
}

impl Calls {
    /// True if these are the calls parsed from a ConnectReq or ConnectAck.
    fn are(&self, src: &str, dst: &str, path: &[String]) -> bool {
        self.caller == src && self.called == dst && self.path == path
    }

    /// True if `rx` is a ConnectReq or ConnectAck carrying these calls.
    fn carried_by(&self, rx: &RxBurst) -> bool {
        parse_calls(rx).is_some_and(|(src, dst, path)| self.are(&src, &dst, &path))
    }

    /// The calls of a call the other way: called station and caller swapped, the path
    /// reversed.
    fn reversed(self) -> Calls {
        let mut path = self.path;
        path.reverse();
        Calls { caller: self.called, called: self.caller, path }
    }
}

/// How long an aborted session is answered. It closes early on the peer's DiscAck, or
/// once we answer the peer's own Disc: the peer has closed. Otherwise it closes at
/// `until`, first the peer's link-lost horizon ([`Link::peer_horizon_s`]): by then the
/// peer has given up, and a station that reuses the id and route for a new session must
/// not get our Disc. For the same reason it also closes when we hear a new session start
/// on the id (see [`Link::on_closed_burst`]).
#[derive(Clone, Copy, Debug)]
struct AnswerWindow {
    until: f64,
    /// How many more of the session's bursts may push `until` out. A peer that cannot
    /// hear us gives up after `max_retries` + 1 unanswered bursts; one more is a margin.
    /// Without a limit, a station we cannot tell from the peer (one that reuses the id,
    /// hop count and direction, its connect bursts unheard) would keep the answers going
    /// for as long as it sends.
    extends_left: u32,
}

/// An answer due in its slot at `at` for a closed session: the aborted one if
/// `aborted`, else the last one closed otherwise. It goes busy channel or not.
#[derive(Clone, Copy, Debug)]
struct ClosedAnswer {
    at: f64,
    kind: Kind,
    aborted: bool,
}

/// The ABORT's Disc, due at `at`: `None` while the burst we had on the air at the ABORT
/// has not ended yet (`tx_done` sets it). It gives way to a busy channel and to our new session's
/// traffic. `held`: since when a busy channel has held it back. A quiet gap does not end
/// that, unless the Disc could have gone in it but for our live session.
#[derive(Clone, Copy, Debug)]
struct AbortDisc {
    at: Option<f64>,
    held: Option<f64>,
}

/// A burst of a closed session on the air.
#[derive(Clone, Copy, Debug)]
enum ClosedOnAir {
    /// Our answer to one of its bursts, other than a Disc.
    Answer,
    /// Our Disc, then `wait` for its DiscAck.
    Disc { wait: f64 },
    /// The session's own burst, on the air at the ABORT, then `wait` for its answer.
    SessionBurst { wait: f64 },
}

/// A call the host aborted: until `until`, the end of the call window, the caller may
/// still be retrying its ConnectReq, and that is not taken as a new call.
struct Refused {
    id: u8,
    calls: Calls,
    until: f64,
}

impl Refused {
    /// The refusal for an aborted session, if any. Only a called station refuses
    /// anything. A caller's would never match anyway (a ConnectReq's route is never a
    /// caller's), but it is not left to that, nor to a caller's `call_until` being
    /// `NEG_INFINITY`.
    fn of(s: &Session) -> Option<Refused> {
        (!s.route.caller).then(|| Refused { id: s.id, calls: s.calls(), until: s.call_until })
    }
}

enum State {
    Idle,
    Connecting {
        session: u8,
        mycall: String,
        target: String,
        digis: Vec<String>,
        attempts: u32,
        next_tx: f64,
        sending: bool,
    },
    Connected(Box<Session>),
}

pub struct Link {
    modem: Arc<Modem>,
    cfg: LinkConfig,
    mycalls: Vec<String>,
    listen: bool,
    state: State,
    events: Vec<LinkEvent>,
    last_buffer: usize,
    /// Report BUFFER at the next `take_events` even if unchanged (after host data).
    force_buffer: bool,
    rng: Prng,
    /// A Disc for a session a busy channel ended, and the time after which it is too late
    /// to send. It goes out once the channel is quiet, so that it is not lost under the
    /// carrier. Dropped if a new session starts first, or once it is too late: the peer
    /// has given up by then, and a late Disc could end its next session if that one got
    /// the same id.
    parting: Option<(f64, Burst)>,
    /// The last session that closed otherwise than by ABORT: while idle, its Disc is
    /// still answered.
    closed: Option<Closed>,
    /// The last session the host aborted, whose bursts are still answered for a while
    /// (its [`AnswerWindow`]), and its Disc while idle after that. Kept apart from
    /// `closed`, so another session ending does not end the answers; a later aborted
    /// session replaces it.
    aborted: Option<Closed>,
    /// The answer due for a closed session, if any.
    closed_answer: Option<ClosedAnswer>,
    /// The aborted session's Disc, if it is still to go. Kept apart from
    /// `closed_answer`, so an answer to another closed session does not lose it.
    abort_disc: Option<AbortDisc>,
    /// The burst on the air is a closed session's.
    closed_on_air: Option<ClosedOnAir>,
    /// Until then we may get the closed session's answer to our Disc (its DiscAck), and
    /// start no burst of our own, so as not to key up into it. Its DiscAck ends the wait.
    closed_wait: f64,
    /// The last call the host aborted, so its caller's retries are not taken as a new
    /// call. Kept apart from `closed`, so another session ending does not lift it; a
    /// later aborted call replaces it.
    refused: Option<Refused>,
    /// When each session id was last heard on the channel, in any burst.
    heard_ids: [f64; 256],
    /// Longest burst any level can send, seconds.
    max_burst_s: f64,
    /// Since when something we want to send has been held back by a busy channel. Only
    /// progress restarts it: a burst of our own link going out, or one from the peer
    /// accepted. A quiet moment does not, as it may be too short for the burst to go out.
    /// It is cleared whenever nothing waits to be sent, and while the channel is clear and
    /// only a closed session holds our burst back (`closed_holds`).
    held_since: Option<f64>,
    /// When `poll` last ran.
    polled_at: f64,
    /// The channel was clear when `poll` last ran, and `poll` has not been skipped
    /// since (see `unpolled`).
    polled_clear: bool,
    last_tx: TxInfo,
    pub stats: LinkStats,
}

/// True if `s` can be a `hop_margin_s`: from 0 to [`MAX_HOP_MARGIN_S`].
pub fn valid_hop_margin(s: f64) -> bool {
    (0.0..=MAX_HOP_MARGIN_S).contains(&s)
}

fn norm_call(c: &str) -> String {
    c.trim().to_ascii_uppercase()
}

impl Link {
    /// Panics if `cfg.busy_timeout_s` is negative or NaN.
    pub fn new(modem: Arc<Modem>, cfg: LinkConfig, seed: u32) -> Self {
        assert!(
            cfg.busy_timeout_s >= 0.0,
            "LinkConfig::busy_timeout_s must be 0 or more (or infinite), got {}",
            cfg.busy_timeout_s
        );
        let max_burst_s =
            (0..LEVELS.len() as u8).map(|l| modem.burst_seconds(l, modem.max_ncw(l)) as f64).fold(0.0, f64::max);
        Self {
            max_burst_s,
            modem,
            cfg,
            mycalls: Vec::new(),
            listen: false,
            state: State::Idle,
            events: Vec::new(),
            last_buffer: 0,
            force_buffer: false,
            rng: Prng::new(seed),
            parting: None,
            closed: None,
            aborted: None,
            closed_answer: None,
            abort_disc: None,
            closed_on_air: None,
            closed_wait: f64::NEG_INFINITY,
            refused: None,
            heard_ids: [f64::NEG_INFINITY; 256],
            held_since: None,
            polled_at: f64::NEG_INFINITY,
            polled_clear: false,
            last_tx: TxInfo::default(),
            stats: LinkStats::default(),
        }
    }

    pub fn config(&self) -> &LinkConfig {
        &self.cfg
    }

    pub fn set_mycalls(&mut self, calls: Vec<String>) {
        self.mycalls = calls;
    }

    pub fn set_listen(&mut self, on: bool) {
        self.listen = on;
    }

    pub fn is_connected(&self) -> bool {
        matches!(self.state, State::Connected(_))
    }

    /// No session, no connect attempt, and nothing left to send. False while a closed
    /// session's burst (an ABORT's Disc, or an answer) is still to be sent, though the
    /// host has already had its DISCONNECTED ([`LinkEvent::Disconnected`]). An aborted
    /// session still being answered does not count: nothing is due until its peer sends.
    pub fn is_idle(&self) -> bool {
        matches!(self.state, State::Idle)
            && self.closed_answer.is_none()
            && self.abort_disc.is_none()
            && self.closed_on_air.is_none()
    }

    pub fn last_tx(&self) -> &TxInfo {
        &self.last_tx
    }

    pub fn take_events(&mut self) -> Vec<LinkEvent> {
        let buf = match &self.state {
            State::Connected(s) => s.tx_buf.len(),
            _ => 0,
        };
        // Take the flag first: behind `||` it would stay set when the length changed,
        // and the next call would send a second report with nothing new.
        let forced = std::mem::take(&mut self.force_buffer);
        if buf != self.last_buffer || forced {
            self.last_buffer = buf;
            self.events.push(LinkEvent::Buffer(buf));
        }
        std::mem::take(&mut self.events)
    }
}

#[cfg(test)]
mod tests;
