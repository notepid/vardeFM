//! Link tests over a fake channel: bursts take their real airtime, collide when
//! two stations a receiver hears transmit at once (or the receiver itself does),
//! and can lose whole bursts or single codewords. Stations may hear only some of
//! the others, and may run a digipeater.

use super::wire::{calls_payload, parse_calls_payload};
use super::*;
use vardefm_modem::{OfdmParams, RxBurst, FLAG_POLL, MAX_DIGIS};

mod abort;
mod abort_connect;
mod abort_refused;
mod busy;
mod connect;
mod direct;
mod routed;
mod together;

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
    /// How long after a station keys up the others hear the channel busy: its
    /// transmitter delay plus the busy detector's own time.
    key_up_s: f64,
    /// How long the others still hear the channel busy after a transmission ends.
    tail_s: f64,
    /// Carriers with no burst in them: (from, start, end). See `carrier`.
    carriers: Vec<(usize, f64, f64)>,
}

/// `Net::key_up_s` unless a test sets another.
const KEY_UP_S: f64 = 0.6;

const A: usize = 0;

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

    /// Stations with the call signs `calls`, all listening, that all hear each other.
    fn open(seed: u32, burst_loss: f64, calls: &[&str]) -> Self {
        let modem = Arc::new(Modem::new(OfdmParams::narrow(), 0.1));
        let nodes: Vec<Peer> = calls
            .iter()
            .enumerate()
            .map(|(i, call)| {
                let mut node = Node::new(Link::new(modem.clone(), LinkConfig::default(), seed + i as u32));
                node.link.set_mycalls(vec![call.to_string()]);
                node.link.set_listen(true);
                Peer { name: call.to_string(), node, tx: None, host_rx: Vec::new(), events: Vec::new(), dead: false }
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
            key_up_s: KEY_UP_S,
            tail_s: 0.25,
            carriers: Vec::new(),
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

    /// A carrier at station `from` over `[start, end]`, with no burst in it. It is not a
    /// station keying up: the others hear it 0.1 s after `start`, whatever `key_up_s` is.
    fn carrier(&mut self, from: usize, start: f64, end: f64) {
        self.carriers.push((from, start, end));
    }

    fn trace(&self) -> bool {
        std::env::var("LINK_TRACE").is_ok()
    }

    fn step(&mut self) {
        self.now += DT;
        let now = self.now;
        // Finish transmissions.
        for i in 0..self.nodes.len() {
            if self.nodes[i].tx.as_ref().is_some_and(|t| now >= t.1) {
                let (start, end, ..) = self.nodes[i].tx.take().unwrap();
                self.nodes[i].node.tx_done(now);
                self.airtime += end - start;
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
            let lost = self.lose_next == Some((from, to));
            if lost {
                self.lose_next = None;
            }
            if lost || self.nodes[to].dead || self.collided(to, from, start, end) || self.chance(self.burst_loss) {
                if self.trace() {
                    eprintln!("{now:7.2} lost burst {}->{}", self.nodes[from].name, self.nodes[to].name);
                }
                continue;
            }
            let payload = burst
                .payload
                .iter()
                .map(|cw| if self.chance(self.cw_loss) { None } else { Some(cw.clone()) })
                .collect();
            let rx = RxBurst { header: burst.header, payload, snr_db: 30.0, end_sample: 0, level: Default::default() };
            self.nodes[to].node.on_burst(now, &rx);
        }
        self.history.retain(|&(_, _, e)| e + 30.0 > now);
        // Poll for new transmissions.
        for i in 0..self.nodes.len() {
            if self.nodes[i].dead || self.nodes[i].tx.is_some() {
                continue;
            }
            let busy = self.busy(i);
            let Some((b, digi)) = self.nodes[i].node.poll(now, busy) else { continue };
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
                    self.air.push((end + 0.02, to, b.clone(), now, end, i));
                }
            }
            self.history.push((i, now, end));
            if !digi {
                self.sent.push((i, now, end, b.header.kind));
                self.sent_headers.push((i, now, b.header));
            }
            self.nodes[i].tx = Some((now, end, b, digi));
        }
        for n in &mut self.nodes {
            for e in n.node.link.take_events() {
                if let LinkEvent::Data(d) = &e {
                    n.host_rx.extend_from_slice(d);
                }
                n.events.push(e);
            }
        }
    }

    /// Run until `done` or `limit` seconds pass. Returns the time taken.
    fn run_until(&mut self, limit: f64, mut done: impl FnMut(&Net) -> bool) -> f64 {
        let start = self.now;
        while !done(self) {
            assert!(self.now - start < limit, "timed out after {limit} s at t={:.1}", self.now);
            self.step();
        }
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

    fn both_connected(&self) -> bool {
        self.nodes[A].node.link.is_connected() && self.nodes[self.b()].node.link.is_connected()
    }

    fn both_idle(&self) -> bool {
        self.nodes[A].node.link.is_idle() && self.nodes[self.b()].node.link.is_idle()
    }
}

fn data(n: usize, seed: u32) -> Vec<u8> {
    // Every byte value, including CR and 0x00, in pseudo-random order.
    let mut rng = Prng::new(seed);
    (0..n).map(|i| if i < 256 { i as u8 } else { rng.next_u32() as u8 }).collect()
}

fn session(burst_loss: f64, cw_loss: f64, seed: u32) {
    let mut net = Net::new(seed, burst_loss, cw_loss);
    net.nodes[0].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    net.run_until(60.0, |n| n.nodes[0].node.link.is_connected() && n.nodes[1].node.link.is_connected());
    assert!(net.has(0, &LinkEvent::Connected { source: "LA1AAA".into(), destination: "LA2BBB-1".into() }));
    assert!(net.has(1, &LinkEvent::Connected { source: "LA1AAA".into(), destination: "LA2BBB-1".into() }));
    assert!(net.has(1, &LinkEvent::Pending));

    let (a, b) = (data(10_000, seed), data(10_000, seed + 7));
    net.nodes[1].node.link.send_data(&b[..300]); // banner first
    let t = net.run_until(600.0, |n| n.nodes[0].host_rx.len() >= 300);
    assert!(t < 60.0);
    net.nodes[1].node.link.send_data(&b[300..]);
    net.nodes[0].node.link.send_data(&a);
    let t = net.run_until(900.0, |n| n.nodes[0].host_rx.len() >= b.len() && n.nodes[1].host_rx.len() >= a.len());
    assert_eq!(net.nodes[0].host_rx, b);
    assert_eq!(net.nodes[1].host_rx, a);
    net.run_until(60.0, |n| n.has(0, &LinkEvent::Buffer(0)) && n.has(1, &LinkEvent::Buffer(0)));

    net.nodes[0].node.link.disconnect(net.now);
    net.run_until(60.0, |n| n.nodes[0].node.link.is_idle() && n.nodes[1].node.link.is_idle());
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
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &via(digis)).unwrap();
    net.run_until(120.0, |n| n.both_connected());
    let connected = LinkEvent::Connected { source: "LA1AAA".into(), destination: "LA2BBB-1".into() };
    assert!(net.has(A, &connected) && net.has(b, &connected));

    let (da, db) = (data(10_000, seed), data(10_000, seed + 7));
    net.nodes[b].node.link.send_data(&db);
    net.nodes[A].node.link.send_data(&da);
    let t = net.run_until(3000.0, |n| n.nodes[A].host_rx.len() >= db.len() && n.nodes[b].host_rx.len() >= da.len());
    assert_eq!(net.nodes[A].host_rx, db);
    assert_eq!(net.nodes[b].host_rx, da);

    net.run_until(300.0, |n| n.has(A, &LinkEvent::Buffer(0)) && n.has(b, &LinkEvent::Buffer(0)));
    net.nodes[A].node.link.disconnect(net.now);
    net.run_until(300.0, |n| n.both_idle());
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
    let header = Header { kind: Kind::Data, session, flags, ..Header::default() };
    RxBurst { header, payload: Vec::new(), snr_db: 30.0, end_sample: 0, level: Default::default() }
}

/// Every (UP, route field) a burst can carry, except `own`.
fn all_but(own: (bool, u8)) -> Vec<(bool, u8)> {
    [false, true].into_iter().flat_map(|up| (0..4).map(move |r| (up, r))).filter(|&c| c != own).collect()
}

/// A ConnectReq or ConnectAck naming `digis`, with UP and the raw route field.
fn connect_burst(kind: Kind, session: u8, calls: (&str, &str), digis: &[&str], up: bool, route: u8) -> RxBurst {
    let flags = if up { FLAG_UP } else { 0 } | route << 2;
    let header = Header { kind, session, ncw: 1, flags, ..Header::default() };
    let payload = vec![Some(calls_payload(calls.0, calls.1, &via(digis)))];
    RxBurst { header, payload, snr_db: 30.0, end_sample: 0, level: Default::default() }
}

/// A quiet session through `digis`, with the far end of `who` then switched off.
/// `act` makes `who` start sending; returns the (start, end) of each burst of `kind`
/// it sent until it gave up.
fn unanswered_bursts(
    digis: &[&str],
    seed: u32,
    who: usize,
    kind: Kind,
    act: impl Fn(&mut Link, f64),
) -> Vec<(f64, f64)> {
    let mut net = Net::chain(seed, 0.0, digis, LinkConfig::default());
    let (who, other) = if who == A { (A, net.b()) } else { (net.b(), A) };
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &via(digis)).unwrap();
    net.run_until(120.0, |n| n.both_connected());
    // Past the time the caller could still be retrying its ConnectReq: until then a
    // called station not yet answered retries with its ConnectAck, not Data.
    let window = net.nodes[A].node.link.connect_window_s(digis.len() as u8);
    let quiet = net.now + window.max(20.0);
    net.run_until(window + 30.0, |n| n.now >= quiet);
    net.nodes[other].dead = true;
    let from = net.now;
    act(&mut net.nodes[who].node.link, from);
    net.run_until(1200.0, |n| n.nodes[who].node.link.is_idle());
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
    let cfg = LinkConfig { keepalive_s: 600.0, ..cfg };
    let mut net = Net::chain(seed, 0.0, digis, cfg);
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &via(digis)).unwrap();
    net.run_until(120.0, |n| n.both_connected());
    let window = net.nodes[A].node.link.connect_window_s(digis.len() as u8);
    let quiet = net.now + window.max(20.0);
    net.run_until(window + 60.0, |n| n.now >= quiet && n.nodes.iter().all(|x| x.tx.is_none()));
    net
}
