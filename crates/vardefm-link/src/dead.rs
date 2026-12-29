//! Sessions that have ended (PROTOCOL 3.3). Every way a session ends leaves an entry in
//! one small table, and one rule answers a later burst of any entry, in our answer slot.
//! The link asks the table at three points: a burst heard (`on_rx`), a chance to send
//! (`poll`), and the end of our burst (`tx_done`). It also holds back the bursts we
//! start ourselves (`holds`).

use super::wire::parse_calls;
use super::{Calls, Phase, Route, Session, OFFSET_MOD, RETRY_BACKOFF_S};
use vardefm_modem::{Burst, Header, Kind, RxBurst, FLAG_POLL};

/// Most entries kept. A new entry evicts the oldest.
const MAX_ENTRIES: usize = 4;

/// How a session ended.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum End {
    /// The host's ABORT.
    Abort,
    /// The Disc exchange is done (our Disc and the peer's DiscAck, or the peer's Disc and
    /// our DiscAck), or the host's DISCONNECT ended a connect attempt.
    Closed,
    /// A busy channel held our bursts back for the busy timeout.
    Dropped,
    /// Retries used up: the link is lost, or a connect attempt is out of tries.
    Lost,
}

/// What an entry still answers.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Answers {
    /// Every burst, by the answer rule.
    All,
    /// Only a repeat of the peer's Disc, with a DiscAck: the peer has closed.
    Disc,
    /// Nothing: a call aborted before our ConnectAck went out, or an entry whose id a
    /// connect burst of another session has used. Only its refusal and its wait count.
    Nothing,
}

/// An entry's times, fixed when it is made: the configuration and the route do not
/// change after it (see `Link::lifetime`).
#[derive(Clone, Copy, Debug)]
pub(crate) struct Lifetime {
    /// The peer's link-lost horizon from the end (`Link::peer_horizon_s`).
    pub(crate) horizon_s: f64,
    /// How far each answered burst moves the expiry out (`Link::peer_retries_s`).
    pub(crate) retries_s: f64,
    /// How many answered bursts may move it out. A peer that cannot hear us gives up
    /// after `max_retries` + 1 unanswered bursts; one more is a margin. Without a limit,
    /// a station we cannot tell from the peer would keep the entry for as long as it sends.
    pub(crate) extends: u32,
    /// Wait after a Disc of our own: for the DiscAck, and on a direct session with the
    /// caller as the peer also until we would hear its retry (`peer_retry_s`). If its burst
    /// met one of ours, that retry would meet the second Disc. A called peer retries later,
    /// after the second Disc.
    pub(crate) disc_wait_s: f64,
    /// Wait after an answer Disc that no second one follows: until we would hear a direct
    /// peer's retry. A ConnectReq of ours sooner than that would meet the retry.
    pub(crate) peer_retry_s: f64,
    /// Wait after an answer Disc before the second: time for a DiscAck only. The peer's
    /// burst has just ended, and its retry comes after a wait like `disc_wait_s`: a second
    /// Disc then would meet the retry. A Disc of our own takes `disc_wait_s` instead: the
    /// peer may be sending a burst we cannot hear, and both Discs must not meet it.
    pub(crate) disc_again_s: f64,
    /// Wait after the peer's ConnectAck for its first burst, as a caller that takes the
    /// ConnectAck waits.
    pub(crate) peer_first_s: f64,
    /// How long a busy channel may hold back our own Disc.
    pub(crate) busy_limit_s: f64,
}

/// Our own Disc for an entry, due from `at`. `held`: since when a busy channel has held
/// it back; a clear channel resets it. `again`: if nothing of the entry is heard after
/// it, one more goes. A quiet peer that missed the only Disc would stay in the session
/// until its keepalive, and ignore a new call from us meanwhile.
#[derive(Clone, Copy, Debug)]
struct Own {
    at: f64,
    held: Option<f64>,
    again: bool,
}

impl Own {
    fn first(at: f64) -> Self {
        Own { at, held: None, again: true }
    }
}

/// An answer of `kind`, due in its slot: from `at` to one turnaround after it, busy
/// channel or not. `again`: a Disc that one more follows if nothing is heard, as after the
/// first Disc of our own (see `answer_again`).
#[derive(Clone, Copy, Debug)]
struct Due {
    at: f64,
    kind: Kind,
    again: bool,
}

/// True if a second Disc follows an answer Disc over `route`. `asks`: the peer's burst
/// asked for an answer. If not (an ack), the peer does not send it again and falls quiet if
/// the Disc is lost. If it did, a direct peer's retry gets the next Disc: we wait for it
/// (`Lifetime::peer_retry_s`). A routed peer's retry comes too late to wait for.
fn answer_again(route: &Route, asks: bool) -> bool {
    !asks || route.hops() > 0
}

struct Entry {
    /// Tells entries apart in `on_air`, whatever was evicted meanwhile.
    key: u32,
    id: u8,
    route: Route,
    calls: Calls,
    /// Our Disc for the session. It acks only what had reached the host at the end, with
    /// an empty bitmap, so the peer does not take data we threw away as delivered.
    disc: Header,
    answers: Answers,
    life: Lifetime,
    until: f64,
    extends_left: u32,
    /// Until then a ConnectReq with the entry's calls is a retry of a call we aborted.
    refuse_until: f64,
    /// Until then we start no burst of our own: the answer wait after the session's last
    /// burst or after our Disc to it, over its route, set when that burst ends. A later
    /// end does not shorten it. The peer's DiscAck ends it with the entry.
    wait_until: f64,
    due: Option<Due>,
    own: Option<Own>,
}

/// A burst of an entry on the air, and the wait that follows it. `again`: a second Disc
/// of our own is due when the wait ends.
#[derive(Clone, Copy, Debug)]
struct OnAir {
    key: u32,
    wait: f64,
    again: bool,
}

pub(crate) struct Dead {
    turnaround_s: f64,
    /// Oldest first.
    entries: Vec<Entry>,
    on_air: Option<OnAir>,
    next_key: u32,
    /// The longest wait of an evicted entry, or of one gone while its burst was on the
    /// air: eviction does not shorten a wait (rule 4).
    gone_wait: f64,
}

impl Dead {
    pub(crate) fn new(turnaround_s: f64) -> Self {
        Dead { turnaround_s, entries: Vec::new(), on_air: None, next_key: 0, gone_wait: f64::NEG_INFINITY }
    }

    fn add(&mut self, id: u8, route: Route, calls: Calls, disc: Header, life: Lifetime, now: f64) -> &mut Entry {
        if self.entries.len() == MAX_ENTRIES {
            let e = self.entries.remove(0);
            self.gone_wait = self.gone_wait.max(e.wait_until);
        }
        self.next_key = self.next_key.wrapping_add(1);
        self.entries.push(Entry {
            key: self.next_key,
            id,
            route,
            calls,
            disc,
            answers: Answers::All,
            life,
            until: now + life.horizon_s,
            extends_left: life.extends,
            refuse_until: f64::NEG_INFINITY,
            wait_until: f64::NEG_INFINITY,
            due: None,
            own: None,
        });
        self.entries.last_mut().unwrap()
    }

    /// The session `s` has ended. `after_tx_s`: the wait after its burst on the air, if
    /// any (`Link::after_tx_s`).
    pub(crate) fn on_end(&mut self, now: f64, s: &Session, end: End, life: Lifetime, after_tx_s: f64) {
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
        let e = self.add(s.id, s.route.clone(), s.calls(), disc, life, now);
        let key = e.key;
        // Only a called station refuses anything: a caller's own aborted call is never
        // retried at it.
        if end == End::Abort && !s.route.caller {
            e.refuse_until = s.call_until;
            e.until = e.until.max(s.call_until);
        }
        // An ABORT before our ConnectAck went out: the caller has never heard us.
        if !s.answered {
            e.answers = Answers::Nothing;
            e.until = s.call_until;
            return;
        }
        // The peer has closed: its Disc, which our DiscAck answers (due, or on the air),
        // or its DiscAck to our Disc, was its last burst, but for a Disc that crossed
        // ours. A later burst on the id is another session's.
        let disc_ack =
            matches!(s.phase, Phase::Respond { kind: Kind::DiscAck, .. } | Phase::Sending { kind: Kind::DiscAck, .. });
        if disc_ack || end == End::Closed {
            e.answers = Answers::Disc;
        }
        let mut on_air = None;
        match (end, s.phase) {
            (End::Dropped, _) => e.own = Some(Own { held: Some(now), ..Own::first(now) }),
            (End::Abort, phase) => {
                // The session's next burst goes as the Disc, at its own time.
                let at = match phase {
                    Phase::Respond { at, kind: Kind::DiscAck, .. } => {
                        e.due = Some(Due { at, kind: Kind::DiscAck, again: false });
                        Some(at)
                    }
                    // A repeated ConnectAck: the caller is still connecting, and would
                    // ignore a Disc. Its ConnectReq retries are refused (we are the
                    // called station).
                    Phase::Respond { kind: Kind::ConnectAck, initiated: false, .. } => None,
                    // Our own Disc stays as a fallback, in case the answer misses its slot.
                    Phase::Respond { at, initiated: false, .. } => {
                        e.due = Some(Due { at, kind: Kind::Disc, again: answer_again(&s.route, s.peer_asks) });
                        Some(at)
                    }
                    // A direct session's Data retry may be waiting out its retry slots,
                    // which the Disc does not have.
                    Phase::Respond { at, .. } if s.route.hops() == 0 => Some(at.min(now + RETRY_BACKOFF_S)),
                    Phase::Respond { at, .. } => Some(at),
                    Phase::Sending { .. } => {
                        on_air = Some(OnAir { key, wait: after_tx_s, again: false });
                        Some(now)
                    }
                    // A retry keeps clear of the peer's retries too, and so may wait longer
                    // than the answer can take. There is no retry any more.
                    Phase::Wait { deadline, retry, recheck } => {
                        e.wait_until = if retry { s.answer_by } else { deadline }.max(recheck);
                        Some(now)
                    }
                    Phase::Idle => Some(now),
                };
                // None once the peer has closed. After a DISCONNECT's Disc one goes, not two:
                // that Disc counts as the first.
                if e.answers == Answers::All {
                    e.own = at.map(|at| Own { again: s.disc_tries == 0, ..Own::first(at) });
                }
            }
            (End::Closed | End::Lost, _) => {}
        }
        self.on_air = on_air.or(self.on_air);
    }

    /// A connect attempt whose ConnectReqs went out has ended (#86): a late ConnectAck gets
    /// a Disc (see `on_rx`), and no Disc goes without one: no called station may be there.
    /// `on_air`: the wait after the ConnectReq on the air, if one is. Otherwise
    /// `wait_until`: when the next ConnectReq could go, as the last one's wait runs until then.
    pub(crate) fn on_connect_end(
        &mut self,
        now: f64,
        id: u8,
        calls: Calls,
        life: Lifetime,
        on_air: Option<f64>,
        wait_until: f64,
    ) {
        let route = Route { digis: calls.path.clone(), caller: true };
        let disc = Header { kind: Kind::Disc, session: id, flags: route.out_flags(), ..Header::default() };
        let e = self.add(id, route, calls, disc, life, now);
        e.wait_until = wait_until;
        let key = e.key;
        if let Some(wait) = on_air {
            self.on_air = Some(OnAir { key, wait, again: false });
        }
    }

    /// Handles a burst of an entry, if `rx` is one, and returns true. A burst of our live
    /// session `live` on the same id is the live session's.
    pub(crate) fn on_rx(&mut self, now: f64, rx: &RxBurst, live: Option<u8>) -> bool {
        self.entries.retain(|e| now <= e.until);
        let h = rx.header;
        // A connect burst on an entry's id that carries other calls or another path, over any
        // route: a new session may have started on the id, and our Disc would end it. The
        // entry answers nothing more, but keeps its refusal and its wait. One whose calls we
        // could not read changes nothing: it may be a copy or a repeat of the session's own.
        if matches!(h.kind, Kind::ConnectReq | Kind::ConnectAck) && parse_calls(rx).is_some() {
            for e in self.entries.iter_mut().filter(|e| e.id == h.session && !e.calls.carried_by(rx)) {
                e.answers = Answers::Nothing;
                e.due = None;
                e.own = None;
            }
        }
        if live == Some(h.session) {
            return false;
        }
        // A ConnectReq belongs to the entry whose calls it carries, not to a newer entry of
        // another caller on the id: that would hide the refusal.
        let ours = |e: &Entry| {
            let kind_ok = match h.kind {
                Kind::ConnectReq => e.calls.carried_by(rx),
                // Only a caller gets one. Its calls may be unreadable: see above.
                Kind::ConnectAck => e.route.caller,
                _ => true,
            };
            e.id == h.session && e.route.accepts(&h) && kind_ok
        };
        let Some(i) = self.entries.iter().rposition(ours) else {
            return false;
        };
        let e = &mut self.entries[i];
        let kind = match (h.kind, e.answers) {
            (Kind::ConnectReq, _) if now < e.refuse_until => return true,
            // A new call from the entry's caller.
            (Kind::ConnectReq, _) => {
                self.entries.remove(i);
                return false;
            }
            (_, Answers::Nothing) => return false,
            // The peer has closed.
            (Kind::DiscAck, _) => {
                self.entries.remove(i);
                return true;
            }
            (Kind::Disc, _) => {
                e.answers = Answers::Disc;
                e.own = None;
                Kind::DiscAck
            }
            (_, Answers::Disc) => return false,
            // The peer is still in the session, and stays for its retries at most.
            _ => {
                if e.extends_left > 0 {
                    e.extends_left -= 1;
                    e.until = e.until.max(now + e.life.retries_s);
                }
                Kind::Disc
            }
        };
        // The called station may speak right after its ConnectAck. A Disc in the slot would
        // meet that burst, and again after each repeat of the ConnectAck. So our own Disc
        // goes if the station stays quiet; if it speaks, its burst is answered instead.
        if h.kind == Kind::ConnectAck {
            let at = now + e.life.peer_first_s;
            e.until = e.until.max(at + self.turnaround_s);
            e.own = Some(Own::first(at));
            return true;
        }
        // The entry lasts until the answer's slot has passed.
        let at = now + self.turnaround_s;
        e.until = e.until.max(at + self.turnaround_s);
        let asks = h.ncw > 0 || h.flags & FLAG_POLL != 0;
        e.due = Some(Due { at, kind, again: kind == Kind::Disc && answer_again(&e.route, asks) });
        true
    }

    /// True while an entry holds back a burst we would start ourselves: an answer or our
    /// own Disc is still to go, or an entry's wait runs.
    pub(crate) fn holds(&self, now: f64) -> bool {
        self.to_go() || self.waits(now)
    }

    /// True while an answer or our own Disc is still to go.
    fn to_go(&self) -> bool {
        self.entries.iter().any(|e| e.due.is_some() || e.own.is_some())
    }

    fn waits(&self, now: f64) -> bool {
        now < self.gone_wait || self.entries.iter().any(|e| now < e.wait_until)
    }

    /// A burst to send now for an entry. `live_quiet`: our live session, if any, has
    /// nothing on hand that our own Disc would get in the way of.
    ///
    /// An answer goes in its slot, busy channel or not, and is dropped once its slot has
    /// passed. Our own Disc goes once the channel is clear, no entry waits and no answer
    /// is due; an answer Disc to its entry takes its place, and that of the second (but
    /// see `Due::again`). It is dropped once a busy channel has held it back for `busy_limit_s`, or with its entry.
    pub(crate) fn poll(&mut self, now: f64, busy: bool, live_quiet: bool) -> Option<Burst> {
        // A second burst would take `on_air` from the first, and its wait with it.
        debug_assert!(self.on_air.is_none(), "polled while an ended session's burst is on the air");
        self.entries.retain(|e| now <= e.until);
        let turnaround = self.turnaround_s;
        for e in &mut self.entries {
            e.due = e.due.filter(|d| now - d.at <= turnaround);
        }
        let first = (self.entries.iter_mut().filter(|e| e.due.is_some_and(|d| d.at <= now)))
            .min_by(|a, b| a.due.unwrap().at.total_cmp(&b.due.unwrap().at));
        if let Some(e) = first {
            let Due { kind, again, .. } = e.due.take().unwrap();
            let wait = if kind == Kind::Disc {
                e.own = None;
                if again {
                    e.life.disc_again_s
                } else {
                    e.life.peer_retry_s
                }
            } else {
                0.0
            };
            let (key, header) = (e.key, Header { kind, ..e.disc });
            return Some(self.send(key, header, wait, again));
        }
        let waits = self.entries.iter().any(|e| e.due.is_some()) || self.waits(now);
        let mut out = None;
        for e in &mut self.entries {
            let Some(own) = e.own.as_mut().filter(|o| now >= o.at) else { continue };
            if !busy {
                own.held = None;
                if !waits && live_quiet && out.is_none() {
                    out = Some((e.key, e.disc, e.life.disc_wait_s, own.again));
                    e.own = None;
                }
            } else if now - *own.held.get_or_insert(now) > e.life.busy_limit_s {
                e.own = None;
            }
        }
        out.map(|(key, header, wait, again)| self.send(key, header, wait, again))
    }

    fn send(&mut self, key: u32, header: Header, wait: f64, again: bool) -> Burst {
        self.on_air = Some(OnAir { key, wait, again });
        Burst { header, payload: Vec::new() }
    }

    /// Our burst has ended. Returns true if it was an entry's: the live session's timers
    /// are not its.
    pub(crate) fn tx_done(&mut self, now: f64) -> bool {
        let Some(a) = self.on_air.take() else { return false };
        match self.entries.iter_mut().find(|e| e.key == a.key) {
            Some(e) => {
                e.wait_until = e.wait_until.max(now + a.wait);
                // The wait goes with the entry, so the entry lasts as long.
                e.until = e.until.max(e.wait_until);
                if a.again {
                    let at = now + a.wait;
                    e.own = Some(Own { at, held: None, again: false });
                    e.until = e.until.max(at + self.turnaround_s);
                }
            }
            None => self.gone_wait = self.gone_wait.max(now + a.wait),
        }
        true
    }

    /// True while a burst of an entry is still to go or on the air.
    pub(crate) fn pending(&self) -> bool {
        self.to_go() || self.on_air.is_some()
    }

    /// True if an answer is due now, and goes at the next `poll`.
    #[cfg(test)]
    pub(crate) fn answer_due(&self, now: f64) -> bool {
        self.entries.iter().any(|e| e.due.is_some_and(|d| now >= d.at && now - d.at <= self.turnaround_s))
    }

    /// True if the burst on the air is an entry's.
    #[cfg(test)]
    pub(crate) fn on_air(&self) -> bool {
        self.on_air.is_some()
    }

    /// The expiry of the newest entry for session `id`, if it answers every burst.
    #[cfg(test)]
    pub(crate) fn until(&self, id: u8) -> Option<f64> {
        self.entries.iter().rev().find(|e| e.id == id && e.answers == Answers::All).map(|e| e.until)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tests::{connect_burst, from_peer};

    const TURNAROUND: f64 = 0.3;

    /// A table with an entry for each of `ids`, connect attempts of ours that ended at 0 s.
    fn table(ids: &[u8]) -> Dead {
        let mut dead = Dead::new(TURNAROUND);
        let life = Lifetime {
            horizon_s: 100.0,
            retries_s: 50.0,
            extends: 3,
            disc_wait_s: 1.2,
            disc_again_s: 0.8,
            peer_retry_s: 1.6,
            peer_first_s: 1.2,
            busy_limit_s: 60.0,
        };
        for &id in ids {
            let calls = Calls { caller: "LA1AAA".into(), called: "LA2BBB".into(), path: Vec::new() };
            dead.on_connect_end(0.0, id, calls, life, None, f64::NEG_INFINITY);
        }
        dead
    }

    /// What `dead` sends at `now` on a clear channel, put on the air until `now` + 0.2 s.
    fn sent(dead: &mut Dead, now: f64) -> Option<(Kind, u8)> {
        let b = dead.poll(now, false, true)?;
        dead.tx_done(now + 0.2);
        Some((b.header.kind, b.header.session))
    }

    #[test]
    fn answers_to_two_entries_do_not_drop_each_other() {
        let mut dead = table(&[5, 7]);
        assert!(dead.on_rx(1.0, &from_peer(Kind::Disc, 7), None));
        assert!(dead.on_rx(1.1, &from_peer(Kind::Data, 5), None));
        assert_eq!(sent(&mut dead, 1.0 + TURNAROUND), Some((Kind::DiscAck, 7)));
        assert_eq!(sent(&mut dead, 1.1 + TURNAROUND + 0.2), Some((Kind::Disc, 5)));
    }

    #[test]
    fn a_new_entry_evicts_the_oldest() {
        let mut dead = table(&[1, 2, 3, 4, 5]);
        assert!(!dead.on_rx(1.0, &from_peer(Kind::Data, 1), None), "the oldest entry was kept");
        assert!(dead.on_rx(1.0, &from_peer(Kind::Data, 2), None));
    }

    #[test]
    fn eviction_does_not_shorten_a_wait() {
        let mut dead = table(&[1]);
        dead.entries[0].wait_until = 10.0;
        let mut more = table(&[2, 3, 4, 5]);
        for e in more.entries.drain(..) {
            dead.add(e.id, e.route, e.calls, e.disc, e.life, 0.0);
        }
        assert!(dead.holds(9.0), "the evicted entry's wait was dropped");
        assert!(!dead.holds(10.0));
        assert!(!dead.on_rx(9.0, &from_peer(Kind::Data, 1), None), "the oldest entry was kept");
    }

    #[test]
    fn a_burst_just_before_expiry_is_still_answered() {
        let mut dead = table(&[5]);
        let t = 100.0 - 0.1;
        assert!(dead.on_rx(t, &from_peer(Kind::Disc, 5), None));
        assert_eq!(sent(&mut dead, t + TURNAROUND), Some((Kind::DiscAck, 5)));
    }

    /// Also once its extensions are used up, an entry lasts until the Disc that a
    /// ConnectAck calls for has gone.
    #[test]
    fn a_connect_ack_just_before_expiry_still_gets_a_disc() {
        let mut dead = table(&[5]);
        dead.entries[0].extends_left = 0;
        let t = 100.0 - 0.1;
        let ack = connect_burst(Kind::ConnectAck, 5, ("LA1AAA", "LA2BBB"), &[], false, 0);
        assert!(dead.on_rx(t, &ack, None));
        assert_eq!(sent(&mut dead, t + 1.2), Some((Kind::Disc, 5)));
    }

    /// Also once its extensions are used up, an entry lasts until the wait after its
    /// answer has run out.
    #[test]
    fn expiry_does_not_shorten_the_wait_after_an_answer() {
        let mut dead = table(&[5]);
        dead.entries[0].extends_left = 0;
        let t = 100.0 - 0.1;
        assert!(dead.on_rx(t, &from_peer(Kind::Data, 5), None));
        assert_eq!(sent(&mut dead, t + TURNAROUND), Some((Kind::Disc, 5)));
        let wait_ends = t + TURNAROUND + 0.2 + 1.6;
        assert_eq!(sent(&mut dead, wait_ends - 0.1), None);
        assert!(dead.holds(wait_ends - 0.1), "the wait ended with the entry");
        assert!(!dead.holds(wait_ends + 0.1));
    }

    /// A table with one entry, for session 5, whose own Disc is due at 1.2 s: its
    /// ConnectAck came at 0 s.
    fn own_disc_due() -> Dead {
        let mut dead = table(&[5]);
        assert!(dead.on_rx(0.0, &connect_burst(Kind::ConnectAck, 5, ("LA1AAA", "LA2BBB"), &[], false, 0), None));
        dead
    }

    /// A first Disc of our own that goes just before expiry is still followed by the second.
    #[test]
    fn the_second_disc_goes_though_the_entry_would_expire() {
        let mut dead = own_disc_due();
        assert_eq!(sent(&mut dead, 99.9), Some((Kind::Disc, 5)));
        assert_eq!(sent(&mut dead, 99.9 + 0.2 + 1.2 + 0.01), Some((Kind::Disc, 5)));
    }

    /// The busy limit counts one stretch of busy channel. A clear channel ends the stretch,
    /// even if the live session keeps the Disc back then.
    #[test]
    fn a_clear_channel_restarts_the_busy_limit_of_our_own_disc() {
        let mut dead = own_disc_due();
        assert!(dead.poll(2.0, true, true).is_none());
        assert!(dead.poll(10.0, false, false).is_none());
        assert!(dead.poll(63.0, true, true).is_none());
        assert_eq!(sent(&mut dead, 64.0), Some((Kind::Disc, 5)));
    }

    /// The wait after a Disc of our own is the full one. After an answer it is short if a
    /// second Disc follows (to an ack, or on a routed session), else it covers the peer's retry.
    #[test]
    fn the_wait_after_a_disc_depends_on_whether_another_follows() {
        let ends = |dead: &Dead| (0..500).map(|i| i as f64 * 0.01).find(|&t| !dead.waits(t)).unwrap();
        let (again, full, retry) = (0.8, 1.2, 1.6);
        let mut own = own_disc_due();
        assert_eq!(sent(&mut own, 1.2), Some((Kind::Disc, 5)));
        assert!((ends(&own) - (1.4 + full)).abs() < 0.02, "first Disc of our own");
        assert_eq!(sent(&mut own, 2.61), Some((Kind::Disc, 5)));
        assert!((ends(&own) - (2.81 + full)).abs() < 0.02, "second Disc of our own");
        for (asks, wait) in [(true, retry), (false, again)] {
            let mut dead = table(&[5]);
            let mut burst = from_peer(Kind::Data, 5);
            if !asks {
                burst.header.flags &= !FLAG_POLL;
            }
            assert!(dead.on_rx(0.0, &burst, None));
            assert_eq!(sent(&mut dead, TURNAROUND), Some((Kind::Disc, 5)));
            assert!((ends(&dead) - (TURNAROUND + 0.2 + wait)).abs() < 0.02, "answer, peer asks {asks}");
            assert_eq!(dead.to_go(), !asks, "peer asks {asks}: a second Disc");
        }
    }

    /// Our own Disc would make another entry's answer miss its slot.
    #[test]
    fn our_own_disc_waits_for_another_entrys_answer() {
        let mut dead = table(&[5, 7]);
        assert!(dead.on_rx(0.0, &connect_burst(Kind::ConnectAck, 5, ("LA1AAA", "LA2BBB"), &[], false, 0), None));
        assert!(dead.on_rx(1.0, &from_peer(Kind::Disc, 7), None));
        assert_eq!(sent(&mut dead, 1.25), None);
        assert_eq!(sent(&mut dead, 1.0 + TURNAROUND), Some((Kind::DiscAck, 7)));
        assert_eq!(sent(&mut dead, 1.6), Some((Kind::Disc, 5)));
    }

    #[test]
    fn another_call_on_the_id_keeps_the_wait() {
        let mut dead = own_disc_due();
        assert_eq!(sent(&mut dead, 1.2), Some((Kind::Disc, 5)));
        assert!(!dead.on_rx(1.5, &connect_burst(Kind::ConnectReq, 5, ("LA3CCC", "LA4DDD"), &[], true, 0), None));
        assert!(dead.holds(1.4 + 1.2 - 0.05), "the wait for the DiscAck was dropped");
        assert!(!dead.holds(1.4 + 1.2 + 0.05), "our second Disc was kept");
    }

    #[test]
    fn another_call_on_the_id_drops_our_own_disc() {
        let mut dead = own_disc_due();
        assert!(!dead.on_rx(0.5, &connect_burst(Kind::ConnectReq, 5, ("LA3CCC", "LA4DDD"), &[], true, 0), None));
        assert_eq!(sent(&mut dead, 2.0), None, "our Disc went into the new session");
        assert!(!dead.holds(2.0));
    }
}
