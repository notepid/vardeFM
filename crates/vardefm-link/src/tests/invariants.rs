//! The link's invariants, checked over an event log. They read the log only: no
//! topology and no link state, so another harness that writes the same log (one with
//! modem audio, say) can use them as they are, if it records each host event's `cause`.
//!
//! A session at a station runs from its host's `Connected` to the next `Disconnected`
//! there. A session's partner is the next `Connected` at another station that names the
//! same caller, called station and session id, with no other `Connected` of that triple
//! between them. The log does not say which station was called, so their order is not
//! checked. A session with no partner (a half-open one) is checked on its own side only.

use super::*;
use std::collections::HashMap;

/// The eight invariants, in the order of the plan.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Invariant {
    /// Invariant 1: What a host receives is a prefix of what the peer's host wrote in that session
    ///    and the link took.
    Prefix,
    /// Invariant 2: No burst a link starts itself goes out on a busy channel.
    GivesWay,
    /// Invariant 3: Retries, connect attempts and Discs are bounded.
    BoundedRetry,
    /// Invariant 4: A link's own bursts use and request no level above its `max_level`.
    LevelCap,
    /// Invariant 5: The host is told things in a legal order.
    HostOrder,
    /// Invariant 6: Once all is quiet, every session has ended at both ends.
    BothClose,
    /// Invariant 7: A host's data comes from its own session's peer.
    Isolation,
    /// Invariant 8: A link sends nothing outside its session or connect attempt but what a
    /// session of its own that has ended calls for.
    QuietIdle,
}

/// What a station's link is configured to stay within: from its `LinkConfig`, which is
/// public, not from link state.
#[derive(Clone, Copy, Debug)]
pub(super) struct Limits {
    pub(super) max_retries: u32,
    pub(super) connect_attempts: u32,
    pub(super) max_level: u8,
}

impl From<&LinkConfig> for Limits {
    fn from(cfg: &LinkConfig) -> Self {
        Self { max_retries: cfg.max_retries, connect_attempts: cfg.connect_attempts, max_level: cfg.max_level }
    }
}

/// One breach: which invariant, at which event of the log (the log's length for a check
/// at its end), at which station.
#[derive(Debug)]
pub(super) struct Violation {
    pub(super) invariant: Invariant,
    pub(super) index: usize,
    pub(super) station: usize,
    pub(super) what: String,
}

/// Checks `log` against every invariant. `limits[i]` is station `i`'s. With `settled`,
/// the caller says the log is over: every station switched on has gone idle, and no
/// burst is on the air or on its way, so the checks that need an end run too (6, and
/// in 5 that every accepted CONNECT ends). Stations marked in `settled` (switched off)
/// are exempt from those.
pub(super) fn check(log: &[Event], limits: &[Limits], settled: Option<&[bool]>) -> Vec<Violation> {
    let sessions = host_sessions(log);
    let mut out = Vec::new();
    prefix(log, &sessions, &mut out);
    gives_way(log, &mut out);
    bounded_retry(log, limits, &mut out);
    level_cap(log, limits, &mut out);
    host_order(log, limits.len(), settled, &mut out);
    if let Some(exempt) = settled {
        both_close(log, &sessions, exempt, &mut out);
    }
    isolation(log, &sessions, &mut out);
    quiet_idle(log, &sessions, limits.len(), &mut out);
    out.sort_by_key(|v| v.index);
    out
}

fn breach(out: &mut Vec<Violation>, invariant: Invariant, index: usize, station: usize, what: String) {
    out.push(Violation { invariant, index, station, what });
}

/// A session at one station, from its host's `Connected` (log index `start`) to the
/// `Disconnected` that ends it (`end`, if any). `peer`: its partner, an index into the
/// list of sessions.
struct HostSession {
    at: usize,
    start: usize,
    end: Option<usize>,
    peer: Option<usize>,
}

impl HostSession {
    /// Whether log index `i` falls inside the session.
    fn holds(&self, i: usize) -> bool {
        self.start < i && self.end.is_none_or(|e| i < e)
    }
}

/// Every host session in `log`, paired as the module comment says.
fn host_sessions(log: &[Event]) -> Vec<HostSession> {
    let mut out: Vec<HostSession> = Vec::new();
    let mut open: HashMap<usize, usize> = HashMap::new();
    // The latest unpaired `Connected` of each (caller, called station, id).
    let mut waiting: HashMap<(String, String, Option<u8>), usize> = HashMap::new();
    for (i, e) in log.iter().enumerate() {
        let Event::Host { at, event, session, .. } = e else { continue };
        match event {
            LinkEvent::Connected { source, destination } => {
                let me = out.len();
                let key = (source.clone(), destination.clone(), *session);
                let peer = match waiting.remove(&key) {
                    Some(j) if out[j].at != *at => Some(j),
                    _ => None,
                };
                match peer {
                    Some(j) => out[j].peer = Some(me),
                    None => {
                        waiting.insert(key, me);
                    }
                }
                out.push(HostSession { at: *at, start: i, end: None, peer });
                open.insert(*at, me);
            }
            LinkEvent::Disconnected => {
                if let Some(j) = open.remove(at) {
                    out[j].end = Some(i);
                }
            }
            _ => {}
        }
    }
    out
}

/// What a station's host has been told and has asked for, as far as the log shows.
#[derive(Clone, Copy, Default)]
struct HostState {
    /// Between `Connected` and the `Disconnected` that ends it.
    open: bool,
    /// An accepted CONNECT not yet ended by `Connected` or `Disconnected`.
    connecting: bool,
    /// The session id of the latest `Connected`.
    id: Option<u8>,
    /// The session id of the connect attempt's ConnectReqs, once one has gone out.
    req: Option<u8>,
    /// The latest host event was `Pending`: the `Connected` after it is a called
    /// station's.
    pending: bool,
    /// The open session has been answered: this station is the caller, or its link has
    /// sent a burst of the session.
    answered: bool,
}

impl HostState {
    /// Whether a burst of the station's own link with `header` belongs to its session or
    /// its connect attempt.
    fn sends(&self, header: &Header) -> bool {
        self.open && self.id == Some(header.session) || self.connecting && header.kind == Kind::ConnectReq
    }
}

/// Moves the stations' `HostState` past `e`.
fn follow(states: &mut [HostState], e: &Event) {
    match e {
        Event::HostIn { at, input: HostInput::Connect { .. }, accepted: true, .. } => {
            states[*at].connecting = true;
            states[*at].req = None;
        }
        Event::Keyed { from, header, repeat: false, .. } if header.kind == Kind::ConnectReq => {
            states[*from].req = Some(header.session)
        }
        Event::Keyed { from, header, repeat: false, .. }
            if states[*from].open && states[*from].id == Some(header.session) =>
        {
            states[*from].answered = true
        }
        Event::Host { at, event: LinkEvent::Pending, .. } => states[*at].pending = true,
        Event::Host { at, event: LinkEvent::Connected { .. }, session, .. } => {
            let s = &mut states[*at];
            s.open = true;
            s.connecting = false;
            s.id = *session;
            s.answered = !s.pending;
            s.pending = false;
        }
        Event::Host { at, event: LinkEvent::Disconnected, .. } => {
            let s = &mut states[*at];
            if s.open {
                s.open = false;
            } else {
                s.connecting = false;
            }
        }
        _ => {}
    }
}

/// Invariant 1: For each paired session, the bytes its host receives are a prefix of the bytes the
/// peer's host wrote in the peer's session and the link took.
fn prefix(log: &[Event], sessions: &[HostSession], out: &mut Vec<Violation>) {
    let within = |s: &HostSession| (s.start + 1..s.end.unwrap_or(log.len())).map(move |i| (i, &log[i]));
    for s in sessions {
        let Some(p) = s.peer.map(|p| &sessions[p]) else { continue };
        let written: Vec<u8> = within(p)
            .filter_map(|(_, e)| match e {
                Event::HostIn { at, input: HostInput::Data(d), accepted: true, .. } if *at == p.at => Some(d),
                _ => None,
            })
            .flatten()
            .copied()
            .collect();
        let mut got = 0;
        for (i, e) in within(s) {
            let Event::Host { at, event: LinkEvent::Data(d), .. } = e else { continue };
            if *at != s.at {
                continue;
            }
            if written.get(got..got + d.len()) != Some(d.as_slice()) {
                let what = format!(
                    "host got bytes {got}..{} that are not what station {}'s host wrote there ({} bytes written)",
                    got + d.len(),
                    p.at,
                    written.len()
                );
                breach(out, Invariant::Prefix, i, s.at, what);
                break;
            }
            got += d.len();
        }
    }
}

/// Invariant 2: No `Keyed` event has both `initiated` and `busy`.
fn gives_way(log: &[Event], out: &mut Vec<Violation>) {
    for (i, e) in log.iter().enumerate() {
        if let Event::Keyed { from, header, initiated: true, busy: true, .. } = e {
            breach(out, Invariant::GivesWay, i, *from, format!("started a {:?} on a busy channel", header.kind));
        }
    }
}

/// Invariant 3: A session burst's retry count is at most `max_retries`, a ConnectReq's below
/// `connect_attempts`. After a DISCONNECT the session sends at most `MAX_DISC_TRIES`
/// Discs. What goes out once it has ended is for invariant 8.
fn bounded_retry(log: &[Event], limits: &[Limits], out: &mut Vec<Violation>) {
    let mut states = vec![HostState::default(); limits.len()];
    // Discs of the open session since its DISCONNECT.
    let mut closing: Vec<Option<u32>> = vec![None; limits.len()];
    for (i, e) in log.iter().enumerate() {
        match e {
            Event::Keyed { from, header, repeat: false, info, .. } => {
                let lim = limits[*from];
                if let Some(info) = info {
                    let (ok, limit) = if header.kind == Kind::ConnectReq {
                        (info.retry < lim.connect_attempts, format!("connect_attempts {}", lim.connect_attempts))
                    } else {
                        (info.retry <= lim.max_retries, format!("max_retries {}", lim.max_retries))
                    };
                    if !ok {
                        let what = format!("{:?} with retry {}, beyond {limit}", header.kind, info.retry);
                        breach(out, Invariant::BoundedRetry, i, *from, what);
                    }
                }
                if let (Kind::Disc, true, Some(discs)) = (header.kind, states[*from].sends(header), &mut closing[*from])
                {
                    *discs += 1;
                    if *discs > MAX_DISC_TRIES {
                        let what = format!("Disc number {discs} after DISCONNECT");
                        breach(out, Invariant::BoundedRetry, i, *from, what);
                    }
                }
            }
            Event::HostIn { at, input: HostInput::Disconnect, accepted: true, .. } if states[*at].open => {
                closing[*at].get_or_insert(0);
            }
            Event::Host { at, event: LinkEvent::Connected { .. } | LinkEvent::Disconnected, .. } => closing[*at] = None,
            _ => {}
        }
        follow(&mut states, e);
    }
}

/// Invariant 4: A link's own bursts have `level` and `req_level` at most its `max_level`.
fn level_cap(log: &[Event], limits: &[Limits], out: &mut Vec<Violation>) {
    for (i, e) in log.iter().enumerate() {
        let Event::Keyed { from, header, repeat: false, .. } = e else { continue };
        let max = limits[*from].max_level;
        if header.level > max || header.req_level > max {
            let what = format!(
                "{:?} at level {}, asking for {}, above max_level {max}",
                header.kind, header.level, header.req_level
            );
            breach(out, Invariant::LevelCap, i, *from, what);
        }
    }
}

/// Invariant 5: Per station: `Pending` is followed at once by `Connected`; no second `Connected`
/// before a `Disconnected`; `Data` and `Buffer(n > 0)` only during a session; each
/// `Disconnected` ends a session or an accepted CONNECT (so a CONNECT ends in at most
/// one); with `settled`, every accepted CONNECT has ended.
fn host_order(log: &[Event], stations: usize, settled: Option<&[bool]>, out: &mut Vec<Violation>) {
    let mut states = vec![HostState::default(); stations];
    for (i, e) in log.iter().enumerate() {
        if let Event::Host { at, event, .. } = e {
            let s = states[*at];
            let bad = match event {
                LinkEvent::Pending => {
                    let next = log.get(i + 1);
                    let ok =
                        matches!(next, Some(Event::Host { at: a, event: LinkEvent::Connected { .. }, .. }) if a == at);
                    (!ok).then_some("Pending not followed at once by Connected")
                }
                LinkEvent::Connected { .. } if s.open => Some("a second Connected before a Disconnected"),
                LinkEvent::Data(_) if !s.open => Some("Data outside a session"),
                LinkEvent::Buffer(n) if *n > 0 && !s.open => Some("Buffer(n > 0) outside a session"),
                LinkEvent::Disconnected if !s.open && !s.connecting => {
                    Some("Disconnected with no session and no CONNECT to end")
                }
                _ => None,
            };
            if let Some(what) = bad {
                breach(out, Invariant::HostOrder, i, *at, what.into());
            }
        }
        follow(&mut states, e);
    }
    if let Some(exempt) = settled {
        for (at, s) in states.iter().enumerate() {
            if s.connecting && !exempt[at] {
                let what = "an accepted CONNECT ended in neither Connected nor Disconnected".into();
                breach(out, Invariant::HostOrder, log.len(), at, what);
            }
        }
    }
}

/// Invariant 6: Every `Connected` has its `Disconnected`. Only for a log that is over.
fn both_close(log: &[Event], sessions: &[HostSession], exempt: &[bool], out: &mut Vec<Violation>) {
    for s in sessions.iter().filter(|s| s.end.is_none() && !exempt[s.at]) {
        let what = format!("session still open at the end of the log (t={:.2})", log.last().map_or(0.0, Event::t));
        breach(out, Invariant::BothClose, s.start, s.at, what);
    }
}

/// Invariant 7: Every `Data` event at a station was caused by a burst it heard, and that burst was
/// sent by the session's peer, directly or as the last digipeater's repeat of the
/// peer's burst.
fn isolation(log: &[Event], sessions: &[HostSession], out: &mut Vec<Violation>) {
    for (i, e) in log.iter().enumerate() {
        let Event::Host { at, event: LinkEvent::Data(_), .. } = e else { continue };
        let heard = cause(e).filter(|&j| matches!(&log[j], Event::Heard { to, .. } if to == at));
        let Some(j) = heard else {
            breach(out, Invariant::Isolation, i, *at, "Data that no burst heard there caused".into());
            continue;
        };
        // Data outside a session is for invariant 5; a half-open session has no peer.
        let session = sessions.iter().find(|s| s.at == *at && s.holds(i));
        let Some(peer) = session.and_then(|s| s.peer).map(|p| sessions[p].at) else { continue };
        match origin(log, j) {
            Some(o) if o == peer => {}
            Some(o) => {
                let what = format!("Data from a burst sent by station {o}, not by the session's peer {peer}");
                breach(out, Invariant::Isolation, i, *at, what);
            }
            None => {
                let what = "Data from a repeat whose original is not in the log".into();
                breach(out, Invariant::Isolation, i, *at, what);
            }
        }
    }
}

/// The log index of the event that caused the host event `e`, as the harness recorded it.
fn cause(e: &Event) -> Option<usize> {
    match e {
        Event::Host { cause, .. } => *cause,
        _ => None,
    }
}

/// The station that first sent the burst heard at `log[j]`, following digipeater repeats
/// back: a repeat's original is the burst the digipeater heard last with the same header
/// and a lower hop count (two lower when the path names that digipeater twice). An injected
/// burst has no original: its sender is the one the test names.
fn origin(log: &[Event], mut j: usize) -> Option<usize> {
    loop {
        let Event::Heard { from, header, injected, .. } = &log[j] else { unreachable!("origin of a non-Heard event") };
        if header.hop() == 0 || *injected {
            return Some(*from);
        }
        let (from, hop) = (*from, header.hop());
        j = log[..j].iter().rposition(
            |e| matches!(e, Event::Heard { to, header: h, .. } if *to == from && h.hop() < hop && same_burst(h, header)),
        )?;
    }
}

/// The same burst, whatever its hop count.
fn same_burst(a: &Header, b: &Header) -> bool {
    let (mut a, mut b) = (*a, *b);
    a.set_hop(0);
    b.set_hop(0);
    a == b
}

/// `Disc`s a station may start itself for an ended session (PROTOCOL 3.3, rule 1).
const OWN_DISCS: u8 = 2;

/// What a station may still send for a session or connect attempt of its own.
#[derive(Clone, Copy, Default)]
struct Owed {
    ended: bool,
    /// Sends nothing once ended: the peer has never heard this station, or has sent its
    /// DiscAck since the end.
    silent: bool,
    /// The peer has closed: only its Disc is answered.
    peer_closed: bool,
    /// The answer to the peer's last burst, not yet sent.
    answer: Option<Kind>,
    /// A second Disc may follow the answer: to an ack, or on a routed session.
    again: bool,
    /// Discs sent before the end.
    discs: u32,
    /// Discs the station may still start itself after the end.
    own: u8,
}

/// Invariant 8: Every burst of a link's own belongs to its session or connect attempt, or to one
/// that has ended (PROTOCOL 3.3), whatever the link does by then. For one that has ended
/// a link sends:
/// - one answer for each burst of it heard, from its peer if it had a partner: a
///   `DiscAck` for a `Disc`, a `Disc` for anything else but a connect burst. Once the
///   peer has sent a `Disc`, or the session ended on its `DiscAck`, only a `Disc` is
///   answered; after a later `DiscAck`, nothing.
/// - two `Disc`s of its own after the end of a session, before any answer, and two for
///   each `ConnectAck` heard since the end, unless an answer goes first. One on an ABORT
///   after a DISCONNECT's `Disc`, and one after a `Disc` that answered an ack, or any
///   burst of a routed session. None once the peer has closed.
///
/// Nothing at all for a session never answered. Looser than the link: the log does not
/// tell a link loss from the busy timeout, so a `Disc` after a link loss passes; a burst
/// heard before the end counts as unanswered though it asked for no answer; and neither
/// the time an ended session is kept nor how many are kept is checked.
fn quiet_idle(log: &[Event], sessions: &[HostSession], stations: usize, out: &mut Vec<Violation>) {
    let mut states = vec![HostState::default(); stations];
    let mut owed: HashMap<(usize, u8), Owed> = HashMap::new();
    for (i, e) in log.iter().enumerate() {
        match e {
            Event::Keyed { from, header, repeat: false, initiated, .. } => {
                let key = (*from, header.session);
                if states[*from].sends(header) {
                    let o = owed.entry(key).or_default();
                    if o.ended {
                        *o = Owed::default();
                    }
                    o.answer = None;
                    o.discs += u32::from(header.kind == Kind::Disc);
                } else {
                    let ok = owed.get_mut(&key).filter(|o| o.ended && !o.silent).is_some_and(|o| {
                        let own = std::mem::take(&mut o.own);
                        if *initiated {
                            o.own = own.saturating_sub(1);
                            own > 0 && header.kind == Kind::Disc
                        } else {
                            o.own = u8::from(o.again && header.kind == Kind::Disc);
                            o.answer.take() == Some(header.kind)
                        }
                    });
                    if !ok {
                        let what = format!("{:?} s={} that nothing called for", header.kind, header.session);
                        breach(out, Invariant::QuietIdle, i, *from, what);
                    }
                }
            }
            Event::Heard { to, header, .. } => {
                let id = Some(header.session);
                let of_id = |s: &&HostSession| matches!(&log[s.start], Event::Host { session, .. } if *session == id);
                let session = sessions.iter().rev().filter(of_id).find(|s| s.at == *to && s.start < i);
                let peer = session.and_then(|s| s.peer).map(|p| sessions[p].at);
                // A digipeater's repeat of the station's own burst is not the peer's.
                let sender = origin(log, i);
                let from_peer = sender != Some(*to) && peer.is_none_or(|p| sender == Some(p));
                if let Some(o) = owed.get_mut(&(*to, header.session)).filter(|_| from_peer) {
                    match header.kind {
                        Kind::Disc => {
                            o.peer_closed = true;
                            o.own = 0;
                            o.answer = Some(Kind::DiscAck);
                        }
                        Kind::DiscAck => o.silent |= o.ended,
                        Kind::ConnectReq => {}
                        _ if o.peer_closed => {}
                        Kind::ConnectAck if o.ended => o.own = OWN_DISCS,
                        Kind::ConnectAck => {}
                        _ => {
                            o.answer = Some(Kind::Disc);
                            o.again = header.routed() || header.ncw == 0 && header.flags & FLAG_POLL == 0;
                        }
                    }
                }
            }
            Event::Host { at, event: LinkEvent::Connected { .. }, session: Some(id), .. } => {
                owed.insert((*at, *id), Owed::default());
            }
            Event::Host { at, event: LinkEvent::Disconnected, .. } => {
                let s = states[*at];
                let id = if s.open { s.id } else { s.req };
                if let Some(o) = id.and_then(|id| owed.get_mut(&(*at, id))) {
                    let by = cause(e).map(|j| &log[j]);
                    let on_disc = matches!(by, Some(Event::Heard { header, .. })
                        if matches!(header.kind, Kind::Disc | Kind::DiscAck));
                    let on_abort = matches!(by, Some(Event::HostIn { input: HostInput::Abort, .. }));
                    o.ended = true;
                    o.silent = s.open && !s.answered;
                    o.peer_closed |= on_disc;
                    o.own = match () {
                        _ if !s.open || o.peer_closed => 0,
                        _ if on_abort && o.discs > 0 => 1,
                        _ => OWN_DISCS,
                    };
                }
            }
            _ => {}
        }
        follow(&mut states, e);
    }
}

mod checks {
    //! Each invariant against hand-built logs: one it must pass, and ones it must fail.

    use super::*;

    const B1: usize = 1;
    const C: usize = 2;
    const ID: u8 = 7;
    const LIMITS: Limits = Limits { max_retries: 8, connect_attempts: 5, max_level: 5 };

    fn h(kind: Kind) -> Header {
        Header { kind, session: ID, ..Header::default() }
    }

    fn key(from: usize, header: Header, initiated: bool) -> Event {
        let info = Some(TxInfo { kind: header.kind, ..TxInfo::default() });
        Event::Keyed { t: 0.0, from, header, repeat: false, initiated, busy: false, info, end: 0.0 }
    }

    fn repeat(from: usize, header: Header) -> Event {
        Event::Keyed { t: 0.0, from, header, repeat: true, initiated: false, busy: false, info: None, end: 0.0 }
    }

    fn hear(to: usize, from: usize, header: Header) -> Event {
        Event::Heard { t: 0.0, to, from, header, codewords_ok: header.ncw as usize, injected: false }
    }

    fn tell(at: usize, event: LinkEvent) -> Event {
        Event::Host { t: 0.0, at, event, session: None, cause: None }
    }

    fn connected(at: usize) -> Event {
        let event = LinkEvent::Connected { source: "LA1AAA".into(), destination: "LA2BBB-1".into() };
        Event::Host { t: 0.0, at, event, session: Some(ID), cause: None }
    }

    fn input(at: usize, input: HostInput) -> Event {
        Event::HostIn { t: 0.0, at, input, accepted: true }
    }

    fn data(d: &[u8]) -> LinkEvent {
        LinkEvent::Data(d.to_vec())
    }

    /// A direct session between A and B, with a third station C that hears nothing of
    /// it: A calls, writes "hi", disconnects.
    fn session() -> Vec<Event> {
        vec![
            input(A, HostInput::Connect { target: "LA2BBB-1".into(), via: Vec::new() }),
            key(A, h(Kind::ConnectReq), true),
            hear(B1, A, h(Kind::ConnectReq)),
            tell(B1, LinkEvent::Pending),
            connected(B1),
            key(B1, h(Kind::ConnectAck), false),
            hear(A, B1, h(Kind::ConnectAck)),
            connected(A),
            input(A, HostInput::Data(b"hi".to_vec())),
            tell(A, LinkEvent::Buffer(2)),
            key(A, h(Kind::Data), true),
            hear(B1, A, h(Kind::Data)),
            tell(B1, data(b"hi")),
            key(B1, h(Kind::Data), false),
            hear(A, B1, h(Kind::Data)),
            tell(A, LinkEvent::Buffer(0)),
            input(A, HostInput::Disconnect),
            key(A, h(Kind::Disc), true),
            hear(B1, A, h(Kind::Disc)),
            key(B1, h(Kind::DiscAck), false),
            tell(B1, LinkEvent::Disconnected),
            hear(A, B1, h(Kind::DiscAck)),
            tell(A, LinkEvent::Disconnected),
        ]
    }

    /// The session, ended by an ABORT at A instead.
    fn aborted() -> Vec<Event> {
        let mut log = session();
        log.truncate(at(&log, |e| matches!(e, Event::HostIn { at: A, input: HostInput::Disconnect, .. })));
        log.extend([input(A, HostInput::Abort), tell(A, LinkEvent::Disconnected)]);
        log
    }

    /// Index of the first event in `log` that satisfies `pred`.
    fn at(log: &[Event], pred: impl Fn(&Event) -> bool) -> usize {
        log.iter().position(pred).expect("no such event")
    }

    /// `log` with each host event's cause set to the last event before it that is not a
    /// host event at the same station, as `Net` would log it.
    fn caused(log: &[Event]) -> Vec<Event> {
        let mut log = log.to_vec();
        for i in 0..log.len() {
            let Event::Host { at, .. } = log[i] else { continue };
            let found = log[..i].iter().rposition(|e| !matches!(e, Event::Host { at: a, .. } if *a == at));
            if let Event::Host { cause, .. } = &mut log[i] {
                *cause = found;
            }
        }
        log
    }

    fn found(log: &[Event], stations: usize, settled: bool) -> Vec<Violation> {
        let exempt = vec![false; stations];
        check(&caused(log), &vec![LIMITS; stations], settled.then_some(exempt.as_slice()))
    }

    fn passes(log: &[Event], stations: usize) {
        let v = found(log, stations, true);
        let lines: Vec<String> = v.iter().map(|v| format!("{:?} at {}: {}", v.invariant, v.station, v.what)).collect();
        assert!(v.is_empty(), "{lines:#?}");
    }

    /// `log` breaks `invariant` at station `station`, and no other invariant.
    fn fails(log: &[Event], stations: usize, invariant: Invariant, station: usize) {
        let v = found(log, stations, true);
        assert!(v.iter().any(|v| v.invariant == invariant && v.station == station), "{invariant:?} not found: {v:#?}");
        assert!(v.iter().all(|v| v.invariant == invariant), "other invariants failed too: {v:#?}");
    }

    #[test]
    fn a_clean_session_passes() {
        passes(&session(), 3);
    }

    #[test]
    fn prefix_fails_on_bytes_the_peer_did_not_write() {
        let mut log = session();
        let i = at(&log, |e| matches!(e, Event::Host { event: LinkEvent::Data(_), .. }));
        log[i] = tell(B1, data(b"hx"));
        fails(&log, 3, Invariant::Prefix, B1);
        // More than was written.
        log[i] = tell(B1, data(b"hi!"));
        fails(&log, 3, Invariant::Prefix, B1);
    }

    #[test]
    fn gives_way_fails_on_a_burst_started_on_a_busy_channel() {
        let mut log = session();
        let i = at(&log, |e| matches!(e, Event::Keyed { from: A, header, .. } if header.kind == Kind::Data));
        let Event::Keyed { busy, .. } = &mut log[i] else { unreachable!() };
        *busy = true;
        fails(&log, 3, Invariant::GivesWay, A);
        // An answer may go out on a busy channel.
        let mut log = session();
        let i = at(&log, |e| matches!(e, Event::Keyed { from: B1, header, .. } if header.kind == Kind::Data));
        let Event::Keyed { busy, .. } = &mut log[i] else { unreachable!() };
        *busy = true;
        passes(&log, 3);
    }

    fn with_retry(log: &mut [Event], kind: Kind, retry: u32) {
        let i = at(log, |e| matches!(e, Event::Keyed { from: A, header, .. } if header.kind == kind));
        let Event::Keyed { info: Some(info), .. } = &mut log[i] else { unreachable!() };
        info.retry = retry;
    }

    #[test]
    fn bounded_retry_fails_beyond_the_configured_retries() {
        let mut log = session();
        with_retry(&mut log, Kind::Data, LIMITS.max_retries);
        passes(&log, 3);
        with_retry(&mut log, Kind::Data, LIMITS.max_retries + 1);
        fails(&log, 3, Invariant::BoundedRetry, A);

        let mut log = session();
        with_retry(&mut log, Kind::ConnectReq, LIMITS.connect_attempts - 1);
        passes(&log, 3);
        with_retry(&mut log, Kind::ConnectReq, LIMITS.connect_attempts);
        fails(&log, 3, Invariant::BoundedRetry, A);
    }

    /// The session, but A never hears B's DiscAck: A sends `extra` more Discs, closes
    /// once they are used up, then sends `after` Discs.
    fn with_discs(extra: usize, after: usize) -> Vec<Event> {
        let mut log = session();
        log.truncate(at(&log, |e| matches!(e, Event::Heard { to: A, header, .. } if header.kind == Kind::DiscAck)));
        log.extend((0..extra).map(|_| key(A, h(Kind::Disc), true)));
        log.push(tell(A, LinkEvent::Disconnected));
        log.extend((0..after).map(|_| key(A, h(Kind::Disc), true)));
        log
    }

    #[test]
    fn bounded_retry_fails_on_a_fifth_disc() {
        passes(&with_discs(MAX_DISC_TRIES as usize - 1, 0), 3);
        fails(&with_discs(MAX_DISC_TRIES as usize, 0), 3, Invariant::BoundedRetry, A);
    }

    #[test]
    fn level_cap_fails_above_max_level() {
        let mut log = session();
        let i = at(&log, |e| matches!(e, Event::Keyed { from: A, header, .. } if header.kind == Kind::Data));
        let Event::Keyed { header, .. } = &mut log[i] else { unreachable!() };
        header.level = LIMITS.max_level;
        header.req_level = LIMITS.max_level;
        passes(&log, 3);
        let Event::Keyed { header, .. } = &mut log[i] else { unreachable!() };
        header.level = LIMITS.max_level + 1;
        fails(&log, 3, Invariant::LevelCap, A);
        let Event::Keyed { header, .. } = &mut log[i] else { unreachable!() };
        header.level = 0;
        header.req_level = LIMITS.max_level + 1;
        fails(&log, 3, Invariant::LevelCap, A);
        // A repeat carries another station's level.
        let mut log = session();
        log.push(repeat(C, Header { level: LIMITS.max_level + 1, ..h(Kind::Data) }));
        passes(&log, 3);
    }

    #[test]
    fn host_order_fails_on_events_out_of_order() {
        // Pending, then not Connected at once.
        let mut log = session();
        let i = at(&log, |e| matches!(e, Event::Host { event: LinkEvent::Pending, .. }));
        log.insert(i + 1, key(C, h(Kind::Data), true));
        let v = found(&log, 3, true);
        assert!(v.iter().any(|v| v.invariant == Invariant::HostOrder && v.station == B1), "{v:#?}");

        // A second Connected.
        let mut log = session();
        let i = at(&log, |e| matches!(e, Event::Host { at: A, event: LinkEvent::Connected { .. }, .. }));
        log.insert(i + 1, connected(A));
        let v = found(&log, 3, true);
        assert!(v.iter().any(|v| v.invariant == Invariant::HostOrder && v.station == A), "{v:#?}");

        // Data and a BUFFER report after the session.
        let mut log = session();
        log.push(tell(A, LinkEvent::Buffer(0)));
        passes(&log, 3);
        log.push(tell(A, LinkEvent::Buffer(3)));
        fails(&log, 3, Invariant::HostOrder, A);
        let mut log = session();
        log.push(hear(A, B1, h(Kind::Data)));
        log.push(tell(A, data(b"x")));
        fails(&log, 3, Invariant::HostOrder, A);

        // A Disconnected with nothing to end.
        let mut log = session();
        log.push(tell(A, LinkEvent::Disconnected));
        fails(&log, 3, Invariant::HostOrder, A);
    }

    #[test]
    fn host_order_allows_a_second_disconnected_for_a_waiting_connect() {
        // ABORT during the session; a CONNECT then waits for its Disc and is dropped.
        let mut log = aborted();
        log.extend([
            key(A, h(Kind::Disc), true),
            input(A, HostInput::Connect { target: "LA2BBB-1".into(), via: Vec::new() }),
            input(A, HostInput::Abort),
            tell(A, LinkEvent::Disconnected),
            hear(B1, A, h(Kind::Disc)),
            key(B1, h(Kind::DiscAck), false),
            tell(B1, LinkEvent::Disconnected),
            hear(A, B1, h(Kind::DiscAck)),
        ]);
        passes(&log, 3);
    }

    #[test]
    fn host_order_fails_on_a_connect_that_never_ends_once_settled() {
        let log = vec![
            input(A, HostInput::Connect { target: "LA2BBB-1".into(), via: Vec::new() }),
            key(A, h(Kind::ConnectReq), true),
        ];
        assert!(found(&log, 3, false).is_empty());
        fails(&log, 3, Invariant::HostOrder, A);
        let mut log = log;
        log.push(tell(A, LinkEvent::Disconnected));
        passes(&log, 3);
    }

    #[test]
    fn both_close_fails_on_a_session_left_open_once_settled() {
        let mut log = session();
        log.pop();
        assert!(found(&log, 3, false).is_empty());
        fails(&log, 3, Invariant::BothClose, A);
        let v = check(&caused(&log), &[LIMITS; 3], Some(&[true, false, false]));
        assert!(v.is_empty(), "a station switched off is exempt: {v:#?}");
    }

    #[test]
    fn isolation_fails_on_data_from_another_station() {
        let mut log = session();
        let i = at(&log, |e| matches!(e, Event::Heard { to: B1, header, .. } if header.kind == Kind::Data));
        log[i] = hear(B1, C, h(Kind::Data));
        fails(&log, 3, Invariant::Isolation, B1);
        // With nothing heard just before it.
        log.remove(i);
        fails(&log, 3, Invariant::Isolation, B1);
    }

    /// A host event logged with no cause (a call past `Net`) is not taken to come from
    /// the burst logged before it.
    #[test]
    fn isolation_fails_on_data_with_no_recorded_cause() {
        let mut log = caused(&session());
        let i = at(&log, |e| matches!(e, Event::Host { event: LinkEvent::Data(_), .. }));
        let Event::Host { cause, .. } = &mut log[i] else { unreachable!() };
        *cause = None;
        let v = check(&log, &[LIMITS; 3], None);
        assert!(v.iter().any(|v| v.invariant == Invariant::Isolation && v.station == B1), "{v:#?}");
    }

    /// A routed session A - D1 - B (stations 0, 1, 2), and a station E (3) that D1 hears:
    /// A writes "hi", which reaches B through D1.
    fn routed(sender: usize) -> Vec<Event> {
        let routed = |hop| {
            let mut h = h(Kind::Data);
            h.set_hop(hop);
            h
        };
        vec![
            connected(2),
            connected(A),
            input(A, HostInput::Data(b"hi".to_vec())),
            key(A, routed(0), true),
            hear(1, sender, routed(0)),
            repeat(1, routed(1)),
            hear(2, 1, routed(1)),
            tell(2, data(b"hi")),
        ]
    }

    #[test]
    fn isolation_follows_repeats_back_to_the_sender() {
        let v = found(&routed(A), 4, false);
        assert!(v.is_empty(), "{v:#?}");
        let v = found(&routed(3), 4, false);
        assert!(v.iter().any(|v| v.invariant == Invariant::Isolation && v.station == 2), "{v:#?}");
        // A repeat with no original.
        let mut log = routed(A);
        log.remove(4);
        let v = found(&log, 4, false);
        assert!(v.iter().any(|v| v.invariant == Invariant::Isolation && v.station == 2), "{v:#?}");
    }

    #[test]
    fn quiet_idle_fails_on_a_burst_from_an_idle_link() {
        let mut log = session();
        log.push(key(A, h(Kind::Data), true));
        fails(&log, 3, Invariant::QuietIdle, A);
        // A station that never had a session.
        let mut log = session();
        log.push(key(C, h(Kind::Disc), true));
        fails(&log, 3, Invariant::QuietIdle, C);
    }

    #[test]
    fn quiet_idle_allows_a_disc_ack_only_to_a_repeated_disc() {
        let mut log = session();
        log.push(key(B1, h(Kind::DiscAck), false));
        fails(&log, 3, Invariant::QuietIdle, B1);
        let mut log = session();
        log.push(hear(B1, A, h(Kind::Disc)));
        log.push(key(B1, h(Kind::DiscAck), false));
        passes(&log, 3);
        // Not for another session's Disc.
        let mut log = session();
        log.push(hear(B1, A, Header { session: ID + 1, ..h(Kind::Disc) }));
        log.push(key(B1, Header { session: ID + 1, ..h(Kind::DiscAck) }, false));
        fails(&log, 3, Invariant::QuietIdle, B1);
    }

    #[test]
    fn quiet_idle_allows_one_disc_ack_for_each_repeated_disc() {
        let mut log = session();
        log.push(hear(B1, A, h(Kind::Disc)));
        log.push(key(B1, h(Kind::DiscAck), false));
        log.push(key(B1, h(Kind::DiscAck), false));
        fails(&log, 3, Invariant::QuietIdle, B1);
        let mut log = session();
        for _ in 0..2 {
            log.push(hear(B1, A, h(Kind::Disc)));
            log.push(key(B1, h(Kind::DiscAck), false));
        }
        passes(&log, 3);
    }

    #[test]
    fn quiet_idle_takes_a_disc_ack_only_to_the_closed_session_peers_disc() {
        let mut log = session();
        log.push(hear(B1, C, h(Kind::Disc)));
        log.push(key(B1, h(Kind::DiscAck), false));
        fails(&log, 3, Invariant::QuietIdle, B1);
    }

    /// A session on the id of one that was aborted unanswered is checked as any other.
    #[test]
    fn a_new_session_on_an_ended_sessions_id_is_checked() {
        let mut log = vec![
            hear(B1, A, h(Kind::ConnectReq)),
            tell(B1, LinkEvent::Pending),
            connected(B1),
            input(B1, HostInput::Abort),
            tell(B1, LinkEvent::Disconnected),
        ];
        log.extend(session());
        passes(&log, 3);
        // After that session, a Data burst from B's idle link.
        let mut more = log.clone();
        more.push(key(B1, h(Kind::Data), true));
        fails(&more, 3, Invariant::QuietIdle, B1);
    }

    /// The caller has never heard a station that aborts before its first burst, so that
    /// station sends nothing.
    #[test]
    fn quiet_idle_fails_on_any_burst_after_an_abort_of_a_session_never_answered() {
        let log = vec![
            hear(B1, A, h(Kind::ConnectReq)),
            tell(B1, LinkEvent::Pending),
            connected(B1),
            input(B1, HostInput::Abort),
            tell(B1, LinkEvent::Disconnected),
            key(B1, h(Kind::Data), true),
            key(B1, h(Kind::Disc), true),
            key(B1, h(Kind::Disc), true),
        ];
        let v = found(&log, 3, true);
        let quiet: Vec<usize> =
            v.iter().filter(|v| v.invariant == Invariant::QuietIdle && v.station == B1).map(|v| v.index).collect();
        assert_eq!(quiet, [5, 6, 7], "{v:#?}");
    }

    #[test]
    fn quiet_idle_allows_two_own_discs_only_while_the_peer_has_not_closed() {
        // A's session ended on B's DiscAck.
        let mut log = session();
        log.push(key(A, h(Kind::Disc), true));
        fails(&log, 3, Invariant::QuietIdle, A);
        // A's Discs ran out unanswered.
        passes(&with_discs(0, 2), 3);
        fails(&with_discs(0, 3), 3, Invariant::QuietIdle, A);
        // An ABORT: two, or one after a DISCONNECT's Disc.
        let mut log = aborted();
        log.push(key(A, h(Kind::Disc), true));
        assert!(found(&log, 3, false).is_empty());
        let i = at(&log, |e| matches!(e, Event::HostIn { input: HostInput::Abort, .. }));
        log.splice(i..i, [input(A, HostInput::Disconnect), key(A, h(Kind::Disc), true)]);
        assert!(found(&log, 3, false).is_empty());
        assert_eq!(quiet_breaches(log, vec![key(A, h(Kind::Disc), true)]), [0]);
    }

    /// The breaches of `log` followed by `more`, which must all be of invariant 8 at A:
    /// their places in `more`.
    fn quiet_breaches(mut log: Vec<Event>, more: Vec<Event>) -> Vec<usize> {
        let from = log.len();
        log.extend(more);
        let v = found(&log, 3, false);
        assert!(v.iter().all(|v| v.invariant == Invariant::QuietIdle && v.station == A), "{v:#?}");
        v.iter().map(|v| v.index - from).collect()
    }

    #[test]
    fn quiet_idle_allows_one_answer_for_each_burst_of_an_ended_session() {
        let late = || hear(A, B1, Header { flags: FLAG_POLL, ..h(Kind::Data) });
        let disc = || key(A, h(Kind::Disc), false);
        assert_eq!(quiet_breaches(aborted(), vec![late(), disc(), late(), disc()]), []);
        assert_eq!(quiet_breaches(aborted(), vec![late(), disc(), disc()]), [2]);
        // The answer takes the place of A's own Disc.
        assert_eq!(quiet_breaches(aborted(), vec![late(), disc(), key(A, h(Kind::Disc), true)]), [2]);
        // One more goes after the answer to an ack, which the peer does not send again.
        let own = || key(A, h(Kind::Disc), true);
        let ack = hear(A, B1, h(Kind::Data));
        assert_eq!(quiet_breaches(aborted(), vec![ack, disc(), own(), own()]), [3]);
        // Also after the answer to data on a routed session.
        let mut routed = Header { flags: FLAG_POLL, ..h(Kind::Data) };
        routed.set_hop(0);
        assert_eq!(quiet_breaches(aborted(), vec![hear(A, B1, routed), disc(), own(), own()]), [3]);
        // An answer of the wrong kind.
        assert_eq!(quiet_breaches(aborted(), vec![late(), key(A, h(Kind::DiscAck), false)]), [1]);
        // Once B has closed, only its Disc is answered.
        let closed = vec![hear(A, B1, h(Kind::Disc)), key(A, h(Kind::DiscAck), false), late(), disc()];
        assert_eq!(quiet_breaches(aborted(), closed), [3]);
        // Nothing after B's DiscAck.
        assert_eq!(quiet_breaches(aborted(), vec![hear(A, B1, h(Kind::DiscAck)), late(), disc()]), [2]);
    }

    /// The rules for an ended session hold during a later one on another id too.
    #[test]
    fn quiet_idle_checks_an_ended_session_during_a_later_one() {
        let other = |kind| Header { session: ID + 1, ..h(kind) };
        let mut log = aborted();
        let event = LinkEvent::Connected { source: "LA1AAA".into(), destination: "LA9CCC".into() };
        log.extend([
            input(A, HostInput::Connect { target: "LA9CCC".into(), via: Vec::new() }),
            key(A, other(Kind::ConnectReq), true),
            hear(A, C, other(Kind::ConnectAck)),
            Event::Host { t: 0.0, at: A, event, session: Some(ID + 1), cause: None },
            key(A, other(Kind::Data), true),
        ]);
        let answered = vec![hear(A, B1, h(Kind::Data)), key(A, h(Kind::Disc), false)];
        assert_eq!(quiet_breaches(log.clone(), answered), []);
        let twice = vec![hear(A, B1, h(Kind::Data)), key(A, h(Kind::Disc), false), key(A, h(Kind::Disc), false)];
        assert_eq!(quiet_breaches(log, twice), [2]);
    }

    /// A connect attempt that has ended sends a Disc of its own for a late ConnectAck, and
    /// none without one.
    #[test]
    fn quiet_idle_allows_a_disc_for_a_late_connect_ack() {
        let log = vec![
            input(A, HostInput::Connect { target: "LA2BBB-1".into(), via: Vec::new() }),
            key(A, h(Kind::ConnectReq), true),
            input(A, HostInput::Abort),
            tell(A, LinkEvent::Disconnected),
        ];
        let late = vec![hear(A, B1, h(Kind::ConnectAck)), key(A, h(Kind::Disc), true)];
        assert_eq!(quiet_breaches(log.clone(), late), []);
        assert_eq!(quiet_breaches(log.clone(), vec![key(A, h(Kind::Disc), true)]), [0]);
        // A digipeater's repeats of A's own bursts call for nothing and end nothing.
        let hop1 = |kind| {
            let mut h = h(kind);
            h.set_hop(1);
            h
        };
        let echo = vec![
            hear(A, B1, h(Kind::ConnectAck)),
            key(A, h(Kind::Disc), true),
            hear(C, A, h(Kind::Disc)),
            repeat(C, hop1(Kind::Disc)),
            hear(A, C, hop1(Kind::Disc)),
            hear(A, B1, h(Kind::Data)),
            key(A, h(Kind::Disc), false),
            hear(A, C, hop1(Kind::Disc)),
            key(A, h(Kind::DiscAck), false),
        ];
        assert_eq!(quiet_breaches(log, echo), [8]);
    }
}
