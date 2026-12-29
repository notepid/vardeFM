//! Link tests over a fake channel: bursts take their real airtime, collide when
//! two stations a receiver hears transmit at once (or the receiver itself does),
//! and can lose whole bursts or single codewords. Stations may hear only some of
//! the others, and may run a digipeater.

use super::wire::{calls_payload, parse_calls_payload};
use super::*;
use invariants::{Invariant, Limits, Violation};
use vardefm_modem::{Burst, OfdmParams, RxBurst, FLAG_POLL, MAX_DIGIS};

mod abort;
mod abort_connect;
mod abort_refused;
mod busy;
mod connect;
mod dead;
mod direct;
mod events;
mod invariants;
mod routed;
mod timing;
mod together;
mod view;
mod waits;

const DT: f64 = 0.01;

/// A station on the fake channel. `node` is the shipped link and digipeater.
struct Peer {
    name: String,
    node: Node,
    /// (start, end, burst, from the digipeater) while transmitting.
    tx: Option<(f64, f64, Burst, bool)>,
    host_rx: Vec<u8>,
    events: Vec<LinkEvent>,
    /// Stop receiving and transmitting (station switched off).
    dead: bool,
}

/// Stations on a fake channel, and the log the invariant checker reads.
///
/// A test acts as a station's host only through `connect`, `try_connect`, `write`,
/// `disconnect` and `abort`, and hands a link a burst only through `inject`. A call made
/// on a link directly is missing from the log. The check on drop then fails, often as a
/// Prefix breach with 0 bytes written, or passes if the log never shows the call's effect.
struct Net {
    nodes: Vec<Peer>,
    /// `hears[to][from]`.
    hears: Vec<Vec<bool>>,
    modem: Arc<Modem>,
    now: f64,
    /// Bursts on their way: (deliver_at, to, burst, start, end, from).
    air: Vec<(f64, usize, Burst, f64, f64, usize)>,
    /// Every transmission still relevant for collisions and busy: (from, start, end).
    history: Vec<(usize, f64, f64)>,
    rng: Prng,
    burst_loss: f64,
    cw_loss: f64,
    airtime: f64,
    /// Every burst a station's own link sent (repeats left out): (from, start, end, kind).
    sent: Vec<(usize, f64, f64, Kind)>,
    /// (from, to): the next burst `to` would receive from `from` is lost. It is still on
    /// the air, so `to` hears the channel busy, but nothing decodes.
    lose_next: Option<(usize, usize)>,
    /// The header of each burst in `sent`: (from, start, header).
    sent_headers: Vec<(usize, f64, Header)>,
    /// Everything that happened on the air and at the hosts, in time order.
    log: Vec<Event>,
    /// Events before this index have been handed out by `next_event` and its kin, or
    /// were passed by stepping the clock by other means.
    cursor: usize,
    /// How long after a station keys up the others hear the channel busy: its
    /// transmitter delay plus the busy detector's own time.
    key_up_s: f64,
    /// How long the others still hear the channel busy after a transmission ends.
    tail_s: f64,
    /// Carriers with no burst in them: (from, start, end). See `carrier`.
    carriers: Vec<(usize, f64, f64)>,
    /// Invariants this scenario switches off, with the reason.
    skipped: Vec<(Invariant, &'static str)>,
}

/// `Net::key_up_s` unless a test sets another.
const KEY_UP_S: f64 = 0.6;

const A: usize = 0;

/// How long after a burst ends the fake channel delivers it.
const AIR_DELAY_S: f64 = 0.02;

/// The sender `net.inject` names for a burst from a station that is not in the `Net`.
const STRANGER: usize = usize::MAX;

/// What the event log records. Within one 10 ms step the order is fixed: transmissions
/// ending, by station index; deliveries, in the order the bursts arrive (the random
/// draws follow that order, so it stays); transmissions starting, by station index;
/// then what is left for the hosts: the BUFFER reports. Each call `Net` makes on a
/// station (or the test makes through `Net`) is followed at once by the host events the
/// call produced. Host events from a call the test makes on a link directly, past
/// `Net`, are logged before the next call `Net` makes on that station, or at the end of
/// the step, with no cause.
#[derive(Clone, Debug)]
enum Event {
    /// A station keyed up. `repeat`: a digipeater repeat. `initiated`: the link started
    /// the burst itself, as opposed to answering the peer. `busy`: what `Net` passed to
    /// `Node::poll`. `info`: the link's `TxInfo`, `None` for a repeat.
    Keyed {
        t: f64,
        from: usize,
        header: Header,
        repeat: bool,
        initiated: bool,
        busy: bool,
        info: Option<TxInfo>,
        end: f64,
    },
    /// A station occupies the channel from `start` to `end` with nothing that decodes
    /// (`net.carrier`). `t` is when the test asked for it; `start` may be before or after.
    Carrier { t: f64, from: usize, start: f64, end: f64 },
    /// Its burst ended.
    Unkeyed { t: f64, from: usize },
    /// A burst was handed to a station's `Node::on_burst`. `codewords_ok`: those the link
    /// can use (a digipeater's void codewords count as failed, as the link counts them).
    /// `injected`: by `net.inject`, not from the air; `from` is then the station the
    /// test names as its sender.
    Heard { t: f64, to: usize, from: usize, header: Header, codewords_ok: usize, injected: bool },
    /// A burst on its way to a station did not get there.
    Lost { t: f64, to: usize, from: usize, header: Header, why: Lost },
    /// The link told its host something. `session`: on `Connected`, the session id.
    /// `cause`: the log index of the event whose call produced it (a `Heard`, `Keyed`,
    /// `Unkeyed` or `HostIn` at that station), `None` for a poll that sent nothing and
    /// for a call past `Net`.
    Host { t: f64, at: usize, event: LinkEvent, session: Option<u8>, cause: Option<usize> },
    /// The test, as host, told the link something, and whether the link took it.
    HostIn { t: f64, at: usize, input: HostInput, accepted: bool },
}

/// Why a burst did not get to a station, in the order the checks run.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Lost {
    Scripted,
    Off,
    Collision,
    Random,
}

#[derive(Clone, Debug, PartialEq)]
enum HostInput {
    Connect { target: String, via: Vec<String> },
    Data(Vec<u8>),
    Disconnect,
    Abort,
}

impl Event {
    fn t(&self) -> f64 {
        match *self {
            Event::Keyed { t, .. }
            | Event::Carrier { t, .. }
            | Event::Unkeyed { t, .. }
            | Event::Heard { t, .. }
            | Event::Lost { t, .. }
            | Event::Host { t, .. }
            | Event::HostIn { t, .. } => t,
        }
    }
}

/// A station keyed up a burst of `kind` (its own or a repeat).
fn keyed(from: usize, kind: Kind) -> impl Fn(&Event) -> bool {
    move |e| matches!(e, Event::Keyed { from: f, header, .. } if *f == from && header.kind == kind)
}

/// A station keyed up a burst of `kind` that it started itself: not an answer, and not
/// a repeat.
fn started(from: usize, kind: Kind) -> impl Fn(&Event) -> bool {
    move |e| {
        matches!(e, Event::Keyed { from: f, header, initiated: true, repeat: false, .. }
            if *f == from && header.kind == kind)
    }
}

/// A burst of `kind` was handed to station `to`.
fn heard(to: usize, kind: Kind) -> impl Fn(&Event) -> bool {
    move |e| matches!(e, Event::Heard { to: t, header, .. } if *t == to && header.kind == kind)
}

/// Station `at`'s link told its host `event`.
fn host(at: usize, event: LinkEvent) -> impl Fn(&Event) -> bool {
    move |e| matches!(e, Event::Host { at: a, event: ev, .. } if *a == at && *ev == event)
}

/// Station `at`'s host sent ABORT.
fn aborted(at: usize) -> impl Fn(&Event) -> bool {
    move |e| matches!(e, Event::HostIn { at: a, input: HostInput::Abort, .. } if *a == at)
}

/// A burst as a receiver decodes it, at a good SNR.
fn rx(header: Header, payload: Vec<Option<Vec<u8>>>) -> RxBurst {
    RxBurst { header, payload, snr_db: 30.0, end_sample: 0, level: Default::default() }
}

impl Net {
    /// Two stations that hear each other: A (LA1AAA) and B (LA2BBB-1, listening).
    fn new(seed: u32, burst_loss: f64, cw_loss: f64) -> Self {
        Self::build(seed, burst_loss, cw_loss, &[], LinkConfig::default())
    }

    /// A, the digipeaters `digis` in order, then B. Each station hears only its
    /// neighbours along the chain.
    fn chain(seed: u32, cw_loss: f64, digis: &[&str], cfg: LinkConfig) -> Self {
        Self::build(seed, 0.0, cw_loss, digis, cfg)
    }

    fn build(seed: u32, burst_loss: f64, cw_loss: f64, digis: &[&str], cfg: LinkConfig) -> Self {
        let modem = Arc::new(Modem::new(OfdmParams::narrow(), 0.1));
        let count = digis.len() + 2;
        let mut nodes: Vec<Peer> = (0..count)
            .map(|i| Peer {
                name: String::new(),
                node: Node::new(Link::new(modem.clone(), cfg.clone(), seed + i as u32)),
                tx: None,
                host_rx: Vec::new(),
                events: Vec::new(),
                dead: false,
            })
            .collect();
        nodes[A].name = "A".into();
        nodes[A].node.link.set_mycalls(vec!["LA1AAA".into()]);
        for (i, d) in digis.iter().enumerate() {
            nodes[i + 1].name = format!("D{}", i + 1);
            nodes[i + 1].node.set_digi(&[d.to_string()]);
        }
        let b = count - 1;
        nodes[b].name = "B".into();
        nodes[b].node.link.set_mycalls(vec!["LA2BBB-1".into()]);
        nodes[b].node.link.set_listen(true);
        let hears = (0..count).map(|to| (0..count).map(|from| to.abs_diff(from) == 1).collect()).collect();
        Self::of(nodes, hears, modem, seed, burst_loss, cw_loss)
    }

    /// Stations A, B, C... with the call signs `calls`, all listening, that all hear
    /// each other.
    fn open(seed: u32, burst_loss: f64, calls: &[&str]) -> Self {
        let modem = Arc::new(Modem::new(OfdmParams::narrow(), 0.1));
        let nodes: Vec<Peer> = calls
            .iter()
            .enumerate()
            .map(|(i, call)| {
                let mut node = Node::new(Link::new(modem.clone(), LinkConfig::default(), seed + i as u32));
                node.link.set_mycalls(vec![call.to_string()]);
                node.link.set_listen(true);
                let name = char::from(b'A' + i as u8).to_string();
                Peer { name, node, tx: None, host_rx: Vec::new(), events: Vec::new(), dead: false }
            })
            .collect();
        let hears = (0..calls.len()).map(|to| (0..calls.len()).map(|from| to != from).collect()).collect();
        Self::of(nodes, hears, modem, seed, burst_loss, 0.0)
    }

    fn of(
        nodes: Vec<Peer>,
        hears: Vec<Vec<bool>>,
        modem: Arc<Modem>,
        seed: u32,
        burst_loss: f64,
        cw_loss: f64,
    ) -> Self {
        Self {
            nodes,
            hears,
            modem,
            now: 0.0,
            air: Vec::new(),
            history: Vec::new(),
            rng: Prng::new(seed + 99),
            burst_loss,
            cw_loss,
            airtime: 0.0,
            sent: Vec::new(),
            lose_next: None,
            sent_headers: Vec::new(),
            log: Vec::new(),
            cursor: 0,
            key_up_s: KEY_UP_S,
            tail_s: 0.25,
            carriers: Vec::new(),
            skipped: Vec::new(),
        }
    }

    fn b(&self) -> usize {
        self.nodes.len() - 1
    }

    fn chance(&mut self, p: f64) -> bool {
        (self.rng.next_u32() as f64 / u32::MAX as f64) < p
    }

    /// True if `to` cannot receive a burst from `from` over `[a, b]`: it transmitted
    /// itself, or heard another station at the same time.
    fn collided(&self, to: usize, from: usize, a: f64, b: f64) -> bool {
        let sent = self.history.iter().chain(&self.carriers);
        sent.into_iter().any(|&(g, s, e)| g != from && (g == to || self.hears[to][g]) && s < b && e > a)
    }

    fn busy(&self, i: usize) -> bool {
        // Hear a station from a while after key-up until the squelch tail ends.
        let heard = |delay: f64| {
            move |&(g, s, e): &(usize, f64, f64)| {
                self.hears[i][g] && self.now >= s + delay && self.now < e + self.tail_s
            }
        };
        self.history.iter().any(heard(self.key_up_s)) || self.carriers.iter().any(heard(0.1))
    }

    fn trace(&self) -> bool {
        std::env::var("LINK_TRACE").is_ok()
    }

    /// Advance the clock one step. Events of the steps passed this way are not handed
    /// out by `next_event` and its kin.
    fn step(&mut self) {
        self.tick();
        self.cursor = self.log.len();
    }

    /// Before a call on station `i`'s node: logs, with no cause, the host events a call
    /// past `Net` left.
    fn before_call(&mut self, i: usize) {
        let events = std::mem::take(&mut self.nodes[i].node.link.events);
        self.log_host(i, events, None);
    }

    /// After a call on station `i`'s node: logs the host events the call produced, so
    /// that they are in order and `Host.session` is read from the state they left.
    /// `cause`: the event the call logged, if any.
    fn after_call(&mut self, i: usize, cause: Option<usize>) {
        let events = std::mem::take(&mut self.nodes[i].node.link.events);
        self.log_host(i, events, cause);
    }

    /// Hands host events to station `at`'s host and logs them, as caused by `cause`.
    fn log_host(&mut self, at: usize, events: Vec<LinkEvent>, cause: Option<usize>) {
        let n = &mut self.nodes[at];
        for e in events {
            if let LinkEvent::Data(d) = &e {
                n.host_rx.extend_from_slice(d);
            }
            let session = match (&e, &n.node.link.state) {
                (LinkEvent::Connected { .. }, State::Connected(s)) => Some(s.id),
                _ => None,
            };
            self.log.push(Event::Host { t: self.now, at, event: e.clone(), session, cause });
            n.events.push(e);
        }
    }

    /// Whether station `i` started the burst it just keyed up itself: from the burst
    /// first, then from its link's state after `poll`. An ended session's burst is an
    /// answer if one was due when `poll` ran (`answer_due`), else its own Disc. Any
    /// other burst sent while the link is not `Sending` panics.
    fn initiated(&self, i: usize, header: &Header, repeat: bool, answer_due: bool) -> bool {
        if repeat {
            return false;
        }
        if self.nodes[i].node.link.dead.on_air() {
            return !answer_due;
        }
        if header.kind == Kind::ConnectReq {
            return true;
        }
        let state = &self.nodes[i].node.link.state;
        if let State::Connected(s) = state {
            if let Phase::Sending { initiated, .. } = s.phase {
                return initiated;
            }
        }
        panic!("{} sent a {:?} while not sending", self.nodes[i].name, header.kind)
    }

    fn tick(&mut self) {
        self.now += DT;
        let now = self.now;
        // Finish transmissions.
        for i in 0..self.nodes.len() {
            if self.nodes[i].tx.as_ref().is_some_and(|t| now >= t.1) {
                let (start, end, ..) = self.nodes[i].tx.take().unwrap();
                self.before_call(i);
                self.nodes[i].node.tx_done(now);
                self.airtime += end - start;
                let cause = Some(self.log.len());
                self.log.push(Event::Unkeyed { t: now, from: i });
                self.after_call(i, cause);
            }
        }
        // Deliver.
        let mut arrived = Vec::new();
        self.air.retain(|a| {
            if a.0 <= now {
                arrived.push(a.clone());
                false
            } else {
                true
            }
        });
        for (_, to, burst, start, end, from) in arrived {
            let scripted = self.lose_next == Some((from, to));
            if scripted {
                self.lose_next = None;
            }
            // In this order, each checked only if the ones before did not decide: the
            // random draw is made only then, as before the log existed.
            let why = if scripted {
                Some(Lost::Scripted)
            } else if self.nodes[to].dead {
                Some(Lost::Off)
            } else if self.collided(to, from, start, end) {
                Some(Lost::Collision)
            } else if self.chance(self.burst_loss) {
                Some(Lost::Random)
            } else {
                None
            };
            if let Some(why) = why {
                if self.trace() {
                    eprintln!("{now:7.2} lost burst {}->{}", self.nodes[from].name, self.nodes[to].name);
                }
                self.log.push(Event::Lost { t: now, to, from, header: burst.header, why });
                continue;
            }
            let payload = burst
                .payload
                .iter()
                .map(|cw| if self.chance(self.cw_loss) { None } else { Some(cw.clone()) })
                .collect();
            self.hand_over(to, from, &rx(burst.header, payload), false);
        }
        self.history.retain(|&(_, _, e)| e + 30.0 > now);
        // Poll for new transmissions.
        for i in 0..self.nodes.len() {
            if self.nodes[i].dead || self.nodes[i].tx.is_some() {
                continue;
            }
            let busy = self.busy(i);
            // An ended session's answer due now goes in this poll (see `initiated`).
            let answer_due = self.nodes[i].node.link.dead.answer_due(now);
            self.before_call(i);
            let polled = self.nodes[i].node.poll(now, busy);
            let Some((b, digi)) = polled else {
                self.after_call(i, None);
                continue;
            };
            let dur = self.modem.burst_seconds(b.header.level, b.header.ncw as usize) as f64;
            if self.trace() {
                eprintln!(
                    "{now:7.2} {} TX {:?} ncw={} lvl={} id={} ack={}/{} bm={:b} up={} hop={} {:.2}s",
                    self.nodes[i].name,
                    b.header.kind,
                    b.header.ncw,
                    b.header.level,
                    b.header.burst_id,
                    b.header.ack_burst,
                    b.header.ack_offset,
                    b.header.bitmap,
                    b.header.up(),
                    b.header.hop(),
                    dur
                );
            }
            let end = now + dur;
            for to in 0..self.nodes.len() {
                if self.hears[to][i] {
                    self.air.push((end + AIR_DELAY_S, to, b.clone(), now, end, i));
                }
            }
            self.history.push((i, now, end));
            if !digi {
                self.sent.push((i, now, end, b.header.kind));
                self.sent_headers.push((i, now, b.header));
            }
            let initiated = self.initiated(i, &b.header, digi, answer_due);
            let info = (!digi).then(|| self.nodes[i].node.link.last_tx().clone());
            let cause = Some(self.log.len());
            self.log.push(Event::Keyed { t: now, from: i, header: b.header, repeat: digi, initiated, busy, info, end });
            self.nodes[i].tx = Some((now, end, b, digi));
            self.after_call(i, cause);
        }
        // What is left: the BUFFER reports, which `take_events` makes.
        for at in 0..self.nodes.len() {
            let events = self.nodes[at].node.link.take_events();
            self.log_host(at, events, None);
        }
    }

    /// Hands `rx` to station `to`'s node and logs it as heard from `from`, with the
    /// codewords it could use as the link counts them.
    fn hand_over(&mut self, to: usize, from: usize, rx: &RxBurst, injected: bool) {
        let usable = |n: &Net| {
            let s = &n.nodes[to].node.link.stats;
            s.codewords_received - s.codewords_failed
        };
        self.before_call(to);
        let before = usable(self);
        self.nodes[to].node.on_burst(self.now, rx);
        let codewords_ok = (usable(self) - before) as usize;
        let cause = Some(self.log.len());
        self.log.push(Event::Heard { t: self.now, to, from, header: rx.header, codewords_ok, injected });
        self.after_call(to, cause);
    }

    /// Hands a burst straight to station `to`, past the air, as if from `from` (or from a
    /// station not in the `Net`: [`STRANGER`]).
    fn inject(&mut self, to: usize, from: usize, rx: &RxBurst) {
        self.hand_over(to, from, rx, true);
    }

    /// Station `from` occupies the channel from `start` to `end` with nothing that
    /// decodes: it counts for busy and for collisions. It is not a station keying up:
    /// the others hear it 0.1 s after `start`, whatever `key_up_s` is.
    fn carrier(&mut self, from: usize, start: f64, end: f64) {
        assert!(start <= end, "carrier from {start} to {end}: ends before it starts");
        self.carriers.push((from, start, end));
        self.log.push(Event::Carrier { t: self.now, from, start, end });
    }

    /// Runs `f` on station `at`'s link as its host, and logs `input`. `f` returns
    /// whether the link took the input, which is returned.
    fn host_input(&mut self, at: usize, input: HostInput, f: impl FnOnce(&mut Link, f64) -> bool) -> bool {
        self.before_call(at);
        let accepted = f(&mut self.nodes[at].node.link, self.now);
        let cause = Some(self.log.len());
        self.log.push(Event::HostIn { t: self.now, at, input, accepted });
        self.after_call(at, cause);
        accepted
    }

    /// CONNECT from station `at`'s host, which must be taken.
    fn connect(&mut self, at: usize, mycall: &str, target: &str, digis: &[&str]) {
        let ok = self.try_connect(at, mycall, target, digis);
        assert!(ok, "{}: CONNECT refused", self.nodes[at].name);
    }

    /// CONNECT from station `at`'s host. Returns whether the link took it.
    fn try_connect(&mut self, at: usize, mycall: &str, target: &str, digis: &[&str]) -> bool {
        let input = HostInput::Connect { target: target.into(), via: via(digis) };
        self.host_input(at, input, |link, now| link.connect(now, mycall, target, &via(digis)).is_ok())
    }

    /// Data from station `at`'s host. `Link::send_data` returns nothing, so whether the
    /// link took the data is read from what it did: it marks a BUFFER report due for
    /// every write it takes, an empty one too. A report already due is put back after.
    fn write(&mut self, at: usize, bytes: &[u8]) {
        self.host_input(at, HostInput::Data(bytes.to_vec()), |link, _| {
            let due = std::mem::take(&mut link.force_buffer);
            link.send_data(bytes);
            let accepted = link.force_buffer;
            link.force_buffer |= due;
            accepted
        });
    }

    /// DISCONNECT from station `at`'s host.
    fn disconnect(&mut self, at: usize) {
        self.host_input(at, HostInput::Disconnect, |link, now| {
            link.disconnect(now);
            true
        });
    }

    /// ABORT from station `at`'s host.
    fn abort(&mut self, at: usize) {
        self.host_input(at, HostInput::Abort, |link, now| {
            link.abort(now);
            true
        });
    }

    /// The next event not yet handed out, stepping the clock while there is none; `None`
    /// once `limit` seconds have passed since `start` without one.
    fn pull(&mut self, start: f64, limit: f64) -> Option<Event> {
        assert!(self.cursor <= self.log.len(), "the log was cut short under the cursor");
        while self.cursor == self.log.len() {
            if self.now - start >= limit {
                return None;
            }
            self.tick();
        }
        self.cursor += 1;
        Some(self.log[self.cursor - 1].clone())
    }

    /// The next event not yet handed out, stepping the clock while there is none.
    /// Panics after `limit` seconds without one.
    fn next_event(&mut self, limit: f64) -> Event {
        let start = self.now;
        self.pull(start, limit).unwrap_or_else(|| panic!("no event within {limit} s, at t={:.2}", self.now))
    }

    /// The next event, which must satisfy `pred`.
    fn expect_next(&mut self, limit: f64, pred: impl Fn(&Event) -> bool) -> Event {
        let e = self.next_event(limit);
        if !pred(&e) {
            let from = self.cursor.saturating_sub(9);
            panic!("unexpected event:\n{}", self.describe(&self.log[from..self.cursor]));
        }
        e
    }

    /// The first event from here on that satisfies `pred`, within `limit` seconds. The
    /// events passed on the way stay in the log, and are printed if none comes.
    fn expect(&mut self, limit: f64, pred: impl Fn(&Event) -> bool) -> Event {
        let (start, from) = (self.now, self.cursor);
        loop {
            match self.pull(start, limit) {
                Some(e) if pred(&e) => return e,
                Some(_) => {}
                None => {
                    let from = from.max(self.log.len().saturating_sub(40));
                    let seen = self.describe(&self.log[from..]);
                    panic!("no such event within {limit} s, at t={:.2}; since then:\n{seen}", self.now);
                }
            }
        }
    }

    /// Station `i`'s name, or "stranger" for [`STRANGER`].
    fn name(&self, i: usize) -> &str {
        self.nodes.get(i).map_or("stranger", |n| n.name.as_str())
    }

    /// `events`, one per line, with station names.
    fn describe(&self, events: &[Event]) -> String {
        let name = |i: usize| self.name(i);
        let burst = |h: &Header| format!("{:?} s={} ncw={} lvl={} hop={}", h.kind, h.session, h.ncw, h.level, h.hop());
        let line = |e: &Event| -> String {
            let what = match e {
                Event::Keyed { from, header, repeat, initiated, busy, info, end, .. } => format!(
                    "{} keyed {} until {end:.2}{}{}{}{}",
                    name(*from),
                    burst(header),
                    if *repeat { " repeat" } else { "" },
                    if *initiated { " initiated" } else { "" },
                    if *busy { " busy" } else { "" },
                    info.as_ref().map_or(String::new(), |i| format!(" retry={}", i.retry))
                ),
                Event::Carrier { from, start, end, .. } => {
                    format!("{} carrier from {start:.2} until {end:.2}", name(*from))
                }
                Event::Unkeyed { from, .. } => format!("{} unkeyed", name(*from)),
                Event::Heard { to, from, header, codewords_ok, injected, .. } => format!(
                    "{} heard {} from {} ({codewords_ok} ok){}",
                    name(*to),
                    burst(header),
                    name(*from),
                    if *injected { " injected" } else { "" }
                ),
                Event::Lost { to, from, header, why, .. } => {
                    format!("{} lost {} from {}: {why:?}", name(*to), burst(header), name(*from))
                }
                Event::Host { at, event, session, .. } => match event {
                    LinkEvent::Data(d) => format!("{} host <- Data({} bytes)", name(*at), d.len()),
                    _ => format!(
                        "{} host <- {event:?}{}",
                        name(*at),
                        session.map_or(String::new(), |s| format!(" s={s}"))
                    ),
                },
                Event::HostIn { at, input, accepted, .. } => {
                    let input = match input {
                        HostInput::Data(d) => format!("Data({} bytes)", d.len()),
                        HostInput::Connect { target, via } => format!("Connect {target} via {via:?}"),
                        other => format!("{other:?}"),
                    };
                    format!("{} host -> {input}{}", name(*at), if *accepted { "" } else { " (refused)" })
                }
            };
            format!("{:8.2} {what}", e.t())
        };
        let lines: Vec<String> = events.iter().map(line).collect();
        if lines.is_empty() {
            "(no events)".into()
        } else {
            lines.join("\n")
        }
    }

    /// Run until `done` or `limit` seconds pass. Returns the time taken.
    fn run_until(&mut self, limit: f64, mut done: impl FnMut(&Net) -> bool) -> f64 {
        let start = self.now;
        while !done(self) {
            assert!(self.now - start < limit, "timed out after {limit} s at t={:.1}", self.now);
            self.step();
        }
        self.cursor = self.log.len();
        self.now - start
    }

    fn has(&self, i: usize, e: &LinkEvent) -> bool {
        self.nodes[i].events.contains(e)
    }

    /// Sets who hears whom: station `to` hears `from` if `f(to, from)`.
    fn set_hears(&mut self, f: impl Fn(usize, usize) -> bool) {
        for (to, row) in self.hears.iter_mut().enumerate() {
            for (from, h) in row.iter_mut().enumerate() {
                *h = f(to, from);
            }
        }
    }

    /// Nobody is transmitting.
    fn air_clear(&self) -> bool {
        self.nodes.iter().all(|x| x.tx.is_none())
    }

    fn both_connected(&self) -> bool {
        self.nodes[A].node.link.is_connected() && self.nodes[self.b()].node.link.is_connected()
    }

    fn both_idle(&self) -> bool {
        self.nodes[A].node.link.is_idle() && self.nodes[self.b()].node.link.is_idle()
    }

    /// Switches `invariant` off for this scenario, for the reason `why`. The check panics
    /// if nothing breaks it, so a skip goes once its cause is fixed.
    fn skip(&mut self, invariant: Invariant, why: &'static str) {
        self.skipped.push((invariant, why));
    }

    /// Checks the log so far against every invariant not switched off, and panics with
    /// what broke them. `Drop` calls it.
    fn check_invariants(&self) {
        self.check_log(None);
    }

    /// Runs until every link of a station switched on is idle and nothing is on the air
    /// or on its way, then checks the log as a finished scenario: also that every session
    /// has ended at both ends (stations switched off are exempt), and every accepted
    /// CONNECT ended.
    fn settle(&mut self, limit: f64) {
        self.run_until(limit, |n| {
            n.air_clear() && n.air.is_empty() && n.nodes.iter().all(|x| x.dead || x.node.link.is_idle())
        });
        let off: Vec<bool> = self.nodes.iter().map(|x| x.dead).collect();
        self.check_log(Some(&off));
    }

    fn check_log(&self, settled: Option<&[bool]>) {
        let skipped = |i: Invariant| self.skipped.iter().any(|&(s, _)| s == i);
        if self.trace() {
            for (i, why) in &self.skipped {
                eprintln!("invariant {i:?} switched off: {why}");
            }
        }
        let limits: Vec<Limits> = self.nodes.iter().map(|x| Limits::from(&x.node.link.cfg)).collect();
        let all = invariants::check(&self.log, &limits, settled);
        for (i, why) in &self.skipped {
            assert!(
                all.iter().any(|v| v.invariant == *i),
                "invariant {i:?} switched off ({why}), but nothing broke it: remove the skip"
            );
        }
        let found: Vec<Violation> = all.into_iter().filter(|v| !skipped(v.invariant)).collect();
        if found.is_empty() {
            return;
        }
        let name = |i: usize| self.name(i);
        let report: Vec<String> = found
            .iter()
            .map(|v| {
                let around = &self.log[v.index.saturating_sub(8)..(v.index + 1).min(self.log.len())];
                format!("invariant {:?} at {}: {}\n{}", v.invariant, name(v.station), v.what, self.describe(around))
            })
            .collect();
        panic!(
            "{} invariant breach(es):\n{}\n\n{}",
            found.len(),
            report.join("\n\n"),
            "If the test calls a link's connect, send_data, disconnect or abort itself, or hands \
             it a burst, the log misses that call: use net.connect, write, disconnect, abort or \
             inject instead."
        );
    }
}

impl Drop for Net {
    fn drop(&mut self) {
        if !std::thread::panicking() {
            self.check_invariants();
        }
    }
}

fn data(n: usize, seed: u32) -> Vec<u8> {
    // Every byte value, including CR and 0x00, in pseudo-random order.
    let mut rng = Prng::new(seed);
    (0..n).map(|i| if i < 256 { i as u8 } else { rng.next_u32() as u8 }).collect()
}

fn session(burst_loss: f64, cw_loss: f64, seed: u32) {
    let mut net = Net::new(seed, burst_loss, cw_loss);
    net.connect(0, "LA1AAA", "LA2BBB-1", &[]);
    net.run_until(60.0, |n| n.nodes[0].node.link.is_connected() && n.nodes[1].node.link.is_connected());
    assert!(net.has(0, &LinkEvent::Connected { source: "LA1AAA".into(), destination: "LA2BBB-1".into() }));
    assert!(net.has(1, &LinkEvent::Connected { source: "LA1AAA".into(), destination: "LA2BBB-1".into() }));
    assert!(net.has(1, &LinkEvent::Pending));

    let (a, b) = (data(10_000, seed), data(10_000, seed + 7));
    net.write(1, &b[..300]); // banner first
    let t = net.run_until(600.0, |n| n.nodes[0].host_rx.len() >= 300);
    assert!(t < 60.0);
    net.write(1, &b[300..]);
    net.write(0, &a);
    let t = net.run_until(900.0, |n| n.nodes[0].host_rx.len() >= b.len() && n.nodes[1].host_rx.len() >= a.len());
    assert_eq!(net.nodes[0].host_rx, b);
    assert_eq!(net.nodes[1].host_rx, a);
    net.run_until(60.0, |n| n.has(0, &LinkEvent::Buffer(0)) && n.has(1, &LinkEvent::Buffer(0)));

    net.disconnect(0);
    net.settle(60.0);
    for node in &net.nodes[..2] {
        assert_eq!(node.events.iter().filter(|e| **e == LinkEvent::Disconnected).count(), 1);
    }
    println!(
        "loss {burst_loss}/{cw_loss}: 20 kB in {t:.0} s, airtime {:.0} s, retries {}/{}, resent {}/{} bytes",
        net.airtime,
        net.nodes[0].node.link.stats.retries,
        net.nodes[1].node.link.stats.retries,
        net.nodes[0].node.link.stats.bytes_resent,
        net.nodes[1].node.link.stats.bytes_resent
    );
}

fn via(digis: &[&str]) -> Vec<String> {
    digis.iter().map(|s| s.to_string()).collect()
}

/// Connect A to B through `net`'s digipeaters, move 10 kB each way, disconnect.
fn routed_session(mut net: Net, digis: &[&str], seed: u32) -> f64 {
    let b = net.b();
    net.connect(A, "LA1AAA", "LA2BBB-1", digis);
    net.run_until(120.0, |n| n.both_connected());
    let connected = LinkEvent::Connected { source: "LA1AAA".into(), destination: "LA2BBB-1".into() };
    assert!(net.has(A, &connected) && net.has(b, &connected));

    let (da, db) = (data(10_000, seed), data(10_000, seed + 7));
    net.write(b, &db);
    net.write(A, &da);
    let t = net.run_until(3000.0, |n| n.nodes[A].host_rx.len() >= db.len() && n.nodes[b].host_rx.len() >= da.len());
    assert_eq!(net.nodes[A].host_rx, db);
    assert_eq!(net.nodes[b].host_rx, da);

    net.run_until(300.0, |n| n.has(A, &LinkEvent::Buffer(0)) && n.has(b, &LinkEvent::Buffer(0)));
    net.disconnect(A);
    net.settle(300.0);
    for i in [A, b] {
        assert_eq!(net.nodes[i].events.iter().filter(|e| **e == LinkEvent::Disconnected).count(), 1);
    }
    let repeats: Vec<u64> = net.nodes[1..b].iter().map(|n| n.node.repeats()).collect();
    println!(
        "via {digis:?}: 20 kB in {t:.0} s, airtime {:.0} s, retries {}/{}, repeats {repeats:?}",
        net.airtime, net.nodes[A].node.link.stats.retries, net.nodes[b].node.link.stats.retries
    );
    assert!(repeats.iter().all(|&r| r > 0), "every digipeater relayed");
    t
}

/// A Data burst asking for an answer, with UP and the raw 2-bit route field `route`
/// (0 = direct, else 1 + digipeater repeats).
fn probe(session: u8, up: bool, route: u8) -> RxBurst {
    let flags = FLAG_POLL | if up { FLAG_UP } else { 0 } | route << 2;
    rx(Header { kind: Kind::Data, session, flags, ..Header::default() }, Vec::new())
}

/// Runs `net` for `s` seconds.
fn pass(net: &mut Net, s: f64) {
    let end = net.now + s;
    net.run_until(s + 1.0, |n| n.now >= end);
}

/// A quiet direct session of A's with `cfg`, B then switched off, that A ABORTs; both of
/// A's Discs have gone out. Returns the session's id, and when the ABORT was.
fn aborted_alone(seed: u32, cfg: LinkConfig) -> (Net, u8, f64) {
    let mut net = quiet_session_with(seed, &[], cfg);
    let id = session_id(&net);
    net.nodes[1].dead = true;
    let t0 = net.now;
    net.abort(A);
    pass(&mut net, 3.0);
    assert_eq!(sent_since(&net, t0), [(Kind::Disc, id); 2], "the abort's Discs did not go");
    (net, id, t0)
}

/// Kind and session of each burst A's own link has sent since `t`.
fn sent_since(net: &Net, t: f64) -> Vec<(Kind, u8)> {
    net.sent_headers.iter().filter(|s| s.0 == A && s.1 >= t).map(|s| (s.2.kind, s.2.session)).collect()
}

/// A burst of `kind` from the peer of a direct session `session`.
pub(crate) fn from_peer(kind: Kind, session: u8) -> RxBurst {
    rx(Header { kind, ..probe(session, false, 0).header }, Vec::new())
}

/// Every (UP, route field) a burst can carry, except `own`.
fn all_but(own: (bool, u8)) -> Vec<(bool, u8)> {
    [false, true].into_iter().flat_map(|up| (0..4).map(move |r| (up, r))).filter(|&c| c != own).collect()
}

/// A ConnectReq or ConnectAck naming `digis`, with UP and the raw route field.
pub(crate) fn connect_burst(
    kind: Kind,
    session: u8,
    calls: (&str, &str),
    digis: &[&str],
    up: bool,
    route: u8,
) -> RxBurst {
    let flags = if up { FLAG_UP } else { 0 } | route << 2;
    let header = Header { kind, session, ncw: 1, flags, ..Header::default() };
    rx(header, vec![Some(calls_payload(calls.0, calls.1, &via(digis)))])
}

/// A quiet session through `digis`, with the far end of `who` then switched off.
/// `act` makes `who` start sending; returns the (start, end) of each burst of `kind`
/// it sent until it gave up.
fn unanswered_bursts(
    digis: &[&str],
    seed: u32,
    who: usize,
    kind: Kind,
    act: impl Fn(&mut Net, usize),
) -> Vec<(f64, f64)> {
    let mut net = Net::chain(seed, 0.0, digis, LinkConfig::default());
    let (who, other) = if who == A { (A, net.b()) } else { (net.b(), A) };
    net.connect(A, "LA1AAA", "LA2BBB-1", digis);
    net.run_until(120.0, |n| n.both_connected());
    // Past the time the caller could still be retrying its ConnectReq: until then a
    // called station not yet answered retries with its ConnectAck, not Data.
    let window = net.nodes[A].node.link.connect_window_s(digis.len() as u8);
    let quiet = net.now + window.max(20.0);
    net.run_until(window + 30.0, |n| n.now >= quiet);
    net.nodes[other].dead = true;
    let from = net.now;
    act(&mut net, who);
    net.run_until(1200.0, |n| n.nodes[who].node.link.is_idle());
    net.settle(60.0);
    net.sent.iter().filter(|s| s.0 == who && s.1 >= from && s.3 == kind).map(|s| (s.1, s.2)).collect()
}

/// Bursts of `kind` that station `who`'s own link sent from `since` on: (start, end).
fn sent_by(net: &Net, who: usize, kind: Kind, since: f64) -> Vec<(f64, f64)> {
    net.sent.iter().filter(|s| s.0 == who && s.3 == kind && s.1 >= since).map(|s| (s.1, s.2)).collect()
}

/// How many times station `who`'s host has been told DISCONNECTED.
fn disconnects(net: &Net, who: usize) -> usize {
    net.nodes[who].events.iter().filter(|e| **e == LinkEvent::Disconnected).count()
}

/// Like [`Net::run_until`], but returns whether `done` came within `limit` seconds
/// instead of failing, so that a test can say what went wrong.
fn run_for(net: &mut Net, limit: f64, mut done: impl FnMut(&Net) -> bool) -> bool {
    let start = net.now;
    while !done(net) {
        if net.now - start >= limit {
            return false;
        }
        net.step();
    }
    true
}

/// A session between A and B through `digis`, connected, then quiet: past the time the
/// caller could still be retrying its ConnectReq, and nothing on the air. Keepalives
/// are far off, so none goes out during a test.
fn quiet_session(seed: u32, digis: &[&str]) -> Net {
    quiet_session_with(seed, digis, LinkConfig::default())
}

/// As `quiet_session`, with `cfg` (its `keepalive_s` is set to 600 s).
fn quiet_session_with(seed: u32, digis: &[&str], cfg: LinkConfig) -> Net {
    settled_session(seed, digis, LinkConfig { keepalive_s: 600.0, ..cfg })
}

/// As `quiet_session_with`, but `cfg` is used as it is, so keepalives may fall due.
fn settled_session(seed: u32, digis: &[&str], cfg: LinkConfig) -> Net {
    let mut net = Net::chain(seed, 0.0, digis, cfg);
    net.connect(A, "LA1AAA", "LA2BBB-1", digis);
    net.run_until(120.0, |n| n.both_connected());
    let window = net.nodes[A].node.link.connect_window_s(digis.len() as u8);
    let quiet = net.now + window.max(20.0);
    net.run_until(window + 60.0, |n| n.now >= quiet && n.air_clear());
    net
}

/// Adds a station C (LA9CCC-1) that hears only station `neighbour`, which hears only it
/// besides its own neighbours. Returns its index. `Net::b` and the helpers built on it
/// no longer find B after this: keep B's index from before.
fn add_caller(net: &mut Net, seed: u32, neighbour: usize) -> usize {
    let cfg = LinkConfig { keepalive_s: 600.0, ..LinkConfig::default() };
    let mut link = Link::new(net.modem.clone(), cfg, seed + 50);
    link.set_mycalls(vec!["LA9CCC-1".into()]);
    net.nodes.push(Peer {
        name: "C".into(),
        node: Node::new(link),
        tx: None,
        host_rx: Vec::new(),
        events: Vec::new(),
        dead: false,
    });
    let c = net.nodes.len() - 1;
    for row in &mut net.hears {
        row.push(false);
    }
    net.hears.push(vec![false; c + 1]);
    net.hears[c][neighbour] = true;
    net.hears[neighbour][c] = true;
    c
}

/// A ABORTs its session with B through `digis`; B closes on A's Disc, but neither of its
/// DiscAcks reaches A, so A still answers the session. Returns the net once all is quiet,
/// with A's old session id.
fn aborted_with_a_lost_disc_ack(seed: u32, digis: &[&str]) -> (Net, u8) {
    let mut net = quiet_session(seed, digis);
    let b = net.b();
    let id = session_id(&net);
    // The next bursts from B to its neighbour towards A, the DiscAcks to A's two Discs,
    // are lost.
    net.lose_next = Some((b, b - 1));
    let t0 = net.now;
    net.abort(A);
    net.run_until(30.0, |n| n.lose_next.is_none());
    net.lose_next = Some((b, b - 1));
    net.run_until(60.0, |n| n.now >= t0 + 20.0 && n.nodes.iter().all(|x| x.tx.is_none()));
    assert_eq!((disconnects(&net, A), disconnects(&net, b)), (1, 1), "via {digis:?}: not both closed");
    assert_eq!(sent_by(&net, b, Kind::DiscAck, t0).len(), 2, "via {digis:?}: B's DiscAcks");
    assert!(net.nodes[A].node.link.dead.until(id).is_some(), "via {digis:?}: A stopped answering");
    (net, id)
}

/// The session id A uses.
fn session_id(net: &Net) -> u8 {
    let State::Connected(s) = &net.nodes[A].node.link.state else { panic!("A is not connected") };
    s.id
}

/// Hands A a burst of its session `id` from B now, and returns whether A answers with a
/// Disc of that session in the answer slot. Runs until that Disc is over.
fn answered_with_a_disc(net: &mut Net, id: u8) -> bool {
    let t = net.now;
    let turnaround = net.nodes[A].node.link.config().turnaround_s;
    net.inject(A, 1, &probe(id, false, 0));
    pass(net, turnaround + 2.0 * DT);
    let got = sent_since(net, t) == [(Kind::Disc, id)];
    pass(net, 1.0);
    got
}
