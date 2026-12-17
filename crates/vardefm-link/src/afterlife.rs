//! What is left of sessions that have ended: the ABORT's one Disc, answers to a closed
//! session's late bursts, the parting Disc of a session the busy timeout dropped, and the
//! refusal of an aborted call's retries. It lives apart from the live session in
//! `State`, and the link asks it at three points: a burst heard (`on_rx`), a chance to
//! send (`poll`), and the end of our burst (`tx_done`).

use super::{Calls, Phase, Session, OFFSET_MOD, RETRY_BACKOFF_S};
use vardefm_modem::{Burst, Header, Kind, RxBurst};

/// A recently closed session.
pub(crate) struct Closed {
    pub(crate) id: u8,
    pub(crate) route: super::Route,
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
        Closed { id: s.id, route: s.route.clone(), calls: s.calls(), disc }
    }

    /// True if `rx` is a burst of this session from the peer: by id, hop count and
    /// direction. Most bursts carry no call signs, so the digipeaters' names are not
    /// checked.
    fn owns(&self, rx: &RxBurst) -> bool {
        self.id == rx.header.session && self.route.accepts(&rx.header)
    }
}

/// A session the host aborted. While its window is open, whatever our state, a burst of
/// the session gets an answer in its slot, a Disc a DiscAck and anything else a Disc
/// (PROTOCOL 3.3). After that its Disc is still answered while idle.
pub(crate) struct Aborted {
    pub(crate) closed: Closed,
    /// `None` once the window has closed, or if the peer had closed at the ABORT.
    pub(crate) window: Option<AnswerWindow>,
    timing: AbortTiming,
}

impl Aborted {
    /// True if the session is answered at `now`.
    pub(crate) fn answered(&self, now: f64) -> bool {
        self.window.is_some_and(|w| now <= w.until)
    }
}

/// Timing of an aborted session, worked out from its route at the ABORT.
#[derive(Clone, Copy, Debug)]
pub(crate) struct AbortTiming {
    /// The peer's link-lost horizon from the ABORT (`Link::peer_horizon_s`).
    pub(crate) horizon_s: f64,
    /// How far each burst of the peer pushes the window out (`Link::peer_retries_s`).
    pub(crate) retries_s: f64,
    /// How many of the peer's bursts may push the window out.
    pub(crate) extends: u32,
    /// Wait for the DiscAck after our Disc.
    pub(crate) disc_wait_s: f64,
    /// How long a busy channel may hold back our Disc: the route's busy timeout, or its
    /// floor if that is turned off.
    pub(crate) busy_limit_s: f64,
    /// Wait after the session's burst on the air at the ABORT (`Link::after_tx_s`).
    pub(crate) after_tx_s: f64,
}

/// How long an aborted session is answered. It closes early on the peer's DiscAck, or
/// once we answer the peer's own Disc: the peer has closed. Otherwise it closes at
/// `until`, first the peer's link-lost horizon: by then the peer has given up, and a
/// station that reuses the id and route for a new session must not get our Disc. For
/// the same reason it also closes when we hear a new session start on the id (see
/// [`Afterlife::on_rx`]).
#[derive(Clone, Copy, Debug)]
pub(crate) struct AnswerWindow {
    pub(crate) until: f64,
    /// How many more of the session's bursts may push `until` out. A peer that cannot
    /// hear us gives up after `max_retries` + 1 unanswered bursts; one more is a margin.
    /// Without a limit, a station we cannot tell from the peer (one that reuses the id,
    /// hop count and direction, its connect bursts unheard) would keep the answers going
    /// for as long as it sends.
    extends_left: u32,
}

/// An answer to a closed session, due in its slot: from `at` to one turnaround after
/// it. It goes busy channel or not. Its header is fixed when it is made, so a session
/// closed or aborted meanwhile does not change whom it goes to. `wait`: the wait for the
/// DiscAck, if it is a Disc.
#[derive(Clone, Copy, Debug)]
struct Due {
    at: f64,
    header: Header,
    wait: f64,
}

impl Due {
    /// An answer of `kind` to the aborted session `a`.
    fn to_aborted(a: &Aborted, at: f64, kind: Kind) -> Due {
        Due { at, header: Header { kind, ..a.closed.disc }, wait: a.timing.disc_wait_s }
    }
}

/// The ABORT's Disc, due at `at`: `None` while the burst we had on the air at the ABORT
/// has not ended yet (`tx_done` sets it). It gives way to a busy channel and to our new
/// session's traffic. `held`: since when a busy channel has held it back. A quiet gap
/// does not end that, unless the Disc could have gone in it but for our live session.
#[derive(Clone, Copy, Debug)]
struct AbortDisc {
    at: Option<f64>,
    held: Option<f64>,
}

/// A burst of a closed session on the air.
#[derive(Clone, Copy, Debug)]
enum OnAir {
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

pub(crate) struct Afterlife {
    turnaround_s: f64,
    /// A Disc for a session a busy channel ended, and the time after which it is too late
    /// to send. It goes out once the channel is quiet, so that it is not lost under the
    /// carrier. Dropped if a new session starts first, or once it is too late: the peer
    /// has given up by then, and a late Disc could end its next session if that one got
    /// the same id.
    parting: Option<(f64, Burst)>,
    /// The last session that closed otherwise than by ABORT: while idle, its Disc is
    /// still answered.
    closed: Option<Closed>,
    /// The last session the host aborted. Kept apart from `closed`, so another session
    /// ending does not end the answers; a later aborted session replaces it.
    pub(crate) aborted: Option<Aborted>,
    /// An answer to `aborted`.
    abort_answer: Option<Due>,
    /// A DiscAck to `closed`'s repeated Disc. Kept apart from `abort_answer`, so neither
    /// session's answer, nor the end of the aborted session's answers, drops the other's.
    closed_answer: Option<Due>,
    /// Kept apart from `abort_answer`, which it waits for.
    abort_disc: Option<AbortDisc>,
    on_air: Option<OnAir>,
    /// Until then the aborted session's DiscAck may come, and we start no burst of our
    /// own, so as not to key up into it. Its DiscAck ends the wait.
    wait_until: f64,
    /// The last call the host aborted, so its caller's retries are not taken as a new
    /// call. Kept apart from `closed`, so another session ending does not lift it; a
    /// later aborted call replaces it.
    refused: Option<Refused>,
}

impl Afterlife {
    pub(crate) fn new(turnaround_s: f64) -> Self {
        Afterlife {
            turnaround_s,
            parting: None,
            closed: None,
            aborted: None,
            abort_answer: None,
            closed_answer: None,
            abort_disc: None,
            on_air: None,
            wait_until: f64::NEG_INFINITY,
            refused: None,
        }
    }

    /// True while a burst of a closed session is still to go or on the air.
    pub(crate) fn pending(&self) -> bool {
        self.abort_answer.is_some()
            || self.closed_answer.is_some()
            || self.abort_disc.is_some()
            || self.on_air.is_some()
    }

    /// True while a closed session holds back a burst we would start ourselves: a burst
    /// of it is still to go or on the air, or the aborted session's DiscAck may still be
    /// coming.
    pub(crate) fn holds(&self, now: f64) -> bool {
        self.pending() || now < self.wait_until
    }

    /// The live session `s` has closed (not by ABORT).
    pub(crate) fn on_close(&mut self, s: &Session) {
        self.closed = Some(Closed::of(s));
    }

    /// Sets up the one Disc and the answers for the aborted session `s`, which the peer
    /// has heard of.
    pub(crate) fn on_abort(&mut self, s: &Session, now: f64, t: AbortTiming) {
        // The session's next burst goes as the Disc, at its own time: an answer
        // due in its slot, one we were about to start when it was due, a retry once
        // its wait has run out. A DiscAck due stays a DiscAck: the peer is closing.
        // A burst on the air ends first, then the wait the session would have kept
        // after it, also after a burst that asks for no answer: the peer, or a
        // digipeater's repeat of our ConnectAck, comes next. If the peer has had a Disc
        // already (DISCONNECT's), none of our own goes, but an answer due still goes as
        // a Disc: the peer's burst shows it missed DISCONNECT's. An answer due keeps our
        // own Disc as a fallback, in case the answer misses its slot.
        let disc = s.disc_tries == 0;
        // Our DiscAck to the peer's Disc is due or on the air: the peer has closed,
        // and the session is not answered after it.
        let peer_closed =
            matches!(s.phase, Phase::Respond { kind: Kind::DiscAck, .. } | Phase::Sending { kind: Kind::DiscAck, .. });
        let window = (!peer_closed).then_some(AnswerWindow { until: now + t.horizon_s, extends_left: t.extends });
        let aborted = Aborted { closed: Closed::of(s), window, timing: t };
        let answer = |at: f64, kind| Some(Due::to_aborted(&aborted, at, kind));
        let own = |at: Option<f64>| Some(AbortDisc { at, held: None });
        // A wait for an earlier aborted session's DiscAck stays: our Disc must not key
        // up into it.
        (self.abort_answer, self.abort_disc) = match s.phase {
            Phase::Respond { at, kind: Kind::DiscAck, .. } => (answer(at, Kind::DiscAck), None),
            // A repeated ConnectAck: the caller is still connecting, and would ignore a
            // Disc. It goes on retrying its ConnectReq, which is refused (`refuse`).
            Phase::Respond { kind: Kind::ConnectAck, initiated: false, .. } => (None, None),
            Phase::Respond { at, initiated: false, .. } => {
                (answer(at, Kind::Disc), if disc { own(Some(at)) } else { None })
            }
            // A direct session's Data retry may be waiting out its retry slots,
            // which the Disc does not have: it goes after the plain back-off at
            // the latest.
            Phase::Respond { at, .. } if disc => {
                let at = if s.route.hops() == 0 { at.min(now + RETRY_BACKOFF_S) } else { at };
                (None, own(Some(at)))
            }
            Phase::Respond { .. } => (None, None),
            Phase::Sending { kind, .. } => {
                self.on_air = Some(OnAir::SessionBurst { wait: t.after_tx_s });
                (None, if disc && kind != Kind::DiscAck { own(None) } else { None })
            }
            Phase::Wait { deadline, .. } if !disc => {
                self.wait_until = self.wait_until.max(deadline);
                (None, None)
            }
            Phase::Wait { deadline, .. } => (None, own(Some(deadline))),
            Phase::Idle => (None, if disc { own(Some(now)) } else { None }),
        };
        self.aborted = Some(aborted);
    }

    /// Refuses the caller's retries of an aborted session's call, if it was a call to us.
    /// A caller's own abort leaves an earlier refusal in place. Only a called station
    /// refuses anything. A caller's refusal would never match anyway (a ConnectReq's
    /// route is never a caller's), but it is not left to that, nor to a caller's
    /// `call_until` being `NEG_INFINITY`.
    pub(crate) fn refuse(&mut self, s: &Session) {
        if !s.route.caller {
            self.refused = Some(Refused { id: s.id, calls: s.calls(), until: s.call_until });
        }
    }

    /// True if a ConnectReq on `id` with these calls is a retry of a call we aborted,
    /// within its call window.
    pub(crate) fn refuses(&self, id: u8, src: &str, dst: &str, path: &[String], now: f64) -> bool {
        self.refused.as_ref().is_some_and(|r| r.id == id && r.calls.are(src, dst, path) && now < r.until)
    }

    /// Keeps `disc`, the Disc of a session the busy timeout drops, to send once the
    /// channel is quiet, until `until`.
    pub(crate) fn set_parting(&mut self, until: f64, disc: Option<Burst>) {
        self.parting = disc.map(|b| (until, b));
    }

    /// Handles a burst of a closed session, if `rx` is one, and returns true. Its Disc
    /// gets a DiscAck in its slot: while idle, or while the aborted session is
    /// answered. While it is, a DiscAck ends our wait for one, and anything else gets a
    /// Disc. Neither a ConnectReq, which is a call (see `refuses`), nor a burst of our
    /// live session `live` if it has the same id.
    pub(crate) fn on_rx(&mut self, now: f64, rx: &RxBurst, live: Option<u8>) -> bool {
        let h = rx.header;
        // A new session starting on the aborted id, over any route: a ConnectReq or
        // ConnectAck that is not our old session's (another caller, called station or
        // path; or calls we could not decode). Our Discs would end it, so the answers end
        // here. The old caller's retries of its call are ours, and change nothing.
        let connect = matches!(h.kind, Kind::ConnectReq | Kind::ConnectAck);
        let new_session = self
            .aborted
            .as_ref()
            .is_some_and(|a| connect && a.closed.id == h.session && a.answered(now) && !a.closed.calls.carried_by(rx));
        if new_session {
            self.end_answers();
        }
        if h.kind == Kind::ConnectReq || live == Some(h.session) {
            return false;
        }
        let at = now + self.turnaround_s;
        if let Some(a) = self.aborted.as_mut().filter(|a| a.closed.owns(rx)) {
            let answered = a.answered(now);
            match h.kind {
                // The peer has closed.
                Kind::DiscAck if answered => {
                    self.end_answers();
                    return true;
                }
                // The peer is closing: answer its Disc. Our own Disc is no longer needed.
                Kind::Disc if answered || live.is_none() => {
                    a.window = None;
                    self.abort_answer = Some(Due::to_aborted(a, at, Kind::DiscAck));
                    self.abort_disc = None;
                    return true;
                }
                // The peer is still in the session, and stays for its retries at most.
                _ if answered => {
                    let retries = a.timing.retries_s;
                    if let Some(w) = a.window.as_mut().filter(|w| w.extends_left > 0) {
                        w.extends_left -= 1;
                        w.until = w.until.max(now + retries);
                    }
                    // Our own Disc, if still to go, stays until the answer goes.
                    self.abort_answer = Some(Due::to_aborted(a, at, Kind::Disc));
                    return true;
                }
                _ => {}
            }
        }
        if let Some(c) = self.closed.as_ref().filter(|c| h.kind == Kind::Disc && live.is_none() && c.owns(rx)) {
            // A DiscAck: no wait follows it.
            self.closed_answer = Some(Due { at, header: Header { kind: Kind::DiscAck, ..c.disc }, wait: 0.0 });
            return true;
        }
        false
    }

    /// Ends the aborted session's answers, with any answer or wait for one still pending.
    /// An answer due to `closed` stays.
    fn end_answers(&mut self) {
        if let Some(a) = self.aborted.as_mut() {
            a.window = None;
        }
        self.abort_answer = None;
        self.abort_disc = None;
        self.wait_until = f64::NEG_INFINITY;
    }

    /// A burst to send now for a closed session, or the parting Disc. `live`: there is a
    /// session or a connect attempt. `live_quiet`: it has nothing on hand that the
    /// ABORT's Disc would get in the way of.
    ///
    /// An answer goes in its slot, busy channel or not, and is dropped once its slot has
    /// passed: the peer is no longer listening for it. While one is due, the ABORT's
    /// Disc waits. That Disc waits for a clear channel, and for `live_quiet`. It is
    /// dropped once a busy channel has held it back for `busy_limit_s`, as the parting
    /// Disc is, or once the session is no longer answered. The parting Disc goes on a
    /// clear channel while there is no live session, and not while a closed session
    /// holds our bursts back (`holds`): it would take an answer's slot, or key up into
    /// the aborted session's DiscAck.
    pub(crate) fn poll(&mut self, now: f64, busy: bool, live: bool, live_quiet: bool) -> Option<Burst> {
        // A new session, or a Disc too late to send, drops the parting Disc.
        if live || self.parting.as_ref().is_some_and(|&(until, _)| now > until) {
            self.parting = None;
        }
        if let Some(b) = self.closed_burst(now, busy, live_quiet) {
            return Some(b);
        }
        if busy || self.holds(now) {
            return None;
        }
        self.parting.take().map(|(_, b)| b)
    }

    fn closed_burst(&mut self, now: f64, busy: bool, live_quiet: bool) -> Option<Burst> {
        let turnaround = self.turnaround_s;
        for due in [&mut self.abort_answer, &mut self.closed_answer] {
            if due.is_some_and(|d| now - d.at > turnaround) {
                *due = None;
            }
        }
        // The earlier answer first.
        let closed_first = self.closed_answer.is_some_and(|c| self.abort_answer.is_none_or(|a| c.at < a.at));
        let first = if closed_first { &mut self.closed_answer } else { &mut self.abort_answer };
        if let Some(d) = *first {
            if now < d.at {
                return None;
            }
            *first = None;
            if !closed_first {
                // The answer is the aborted session's Disc (or DiscAck): no other goes.
                self.abort_disc = None;
            }
            return Some(self.send(d.header, d.wait));
        }
        let d = self.abort_disc?;
        let a = self.aborted.as_ref()?;
        if !a.answered(now) || d.held.is_some_and(|t| now - t > a.timing.busy_limit_s) {
            self.abort_disc = None;
            return None;
        }
        if d.at.is_none_or(|at| now < at) || now < self.wait_until {
            return None;
        }
        let (header, wait) = (a.closed.disc, a.timing.disc_wait_s);
        let held = &mut self.abort_disc.as_mut()?.held;
        if busy {
            held.get_or_insert(now);
            return None;
        }
        if !live_quiet {
            // The channel is clear: it is our live session that holds the Disc back now.
            *held = None;
            return None;
        }
        self.abort_disc = None;
        Some(self.send(header, wait))
    }

    /// Puts a closed session's burst on the air. `disc_wait`: the wait for the DiscAck,
    /// if it is a Disc.
    fn send(&mut self, header: Header, disc_wait: f64) -> Burst {
        self.on_air = Some(if header.kind == Kind::Disc { OnAir::Disc { wait: disc_wait } } else { OnAir::Answer });
        Burst { header, payload: Vec::new() }
    }

    /// Our burst has ended. Returns true if it was a closed session's: the live
    /// session's timers are not its.
    pub(crate) fn tx_done(&mut self, now: f64) -> bool {
        let Some(on_air) = self.on_air.take() else { return false };
        match on_air {
            OnAir::Answer => {}
            // Our Disc: wait for its DiscAck, over the route of the session it was sent
            // for (a later ABORT may have replaced that session meanwhile).
            OnAir::Disc { wait } => self.wait_until = now + wait,
            // The session's own burst, on the air at the ABORT: the Disc follows its
            // answer wait, unless the answer comes first (and takes the Disc to its
            // slot).
            OnAir::SessionBurst { wait } => {
                self.wait_until = now + wait;
                if let Some(d) = self.abort_disc.as_mut().filter(|d| d.at.is_none()) {
                    d.at = Some(now + wait);
                }
            }
        }
        true
    }

    /// True if a closed session's answer is due now, and goes at the next `poll`.
    #[cfg(test)]
    pub(crate) fn answer_due(&self, now: f64) -> bool {
        [self.abort_answer, self.closed_answer].iter().flatten().any(|d| now >= d.at && now - d.at <= self.turnaround_s)
    }

    /// True if the burst on the air is a closed session's.
    #[cfg(test)]
    pub(crate) fn on_air(&self) -> bool {
        self.on_air.is_some()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tests::from_peer;
    use crate::Route;

    const TURNAROUND: f64 = 0.3;

    fn closed(id: u8) -> Closed {
        Closed {
            id,
            route: Route { digis: Vec::new(), caller: true },
            calls: Calls { caller: "LA1AAA".into(), called: "LA2BBB".into(), path: Vec::new() },
            disc: Header { kind: Kind::Disc, session: id, ..Header::default() },
        }
    }

    /// Idle, with `aborted` answered until 100 s and `closed` the last session closed
    /// otherwise.
    fn afterlife(aborted: u8, closed_id: u8) -> Afterlife {
        let mut af = Afterlife::new(TURNAROUND);
        let timing = AbortTiming {
            horizon_s: 100.0,
            retries_s: 50.0,
            extends: 3,
            disc_wait_s: 1.2,
            busy_limit_s: 60.0,
            after_tx_s: 0.0,
        };
        let window = Some(AnswerWindow { until: 100.0, extends_left: 3 });
        af.aborted = Some(Aborted { closed: closed(aborted), window, timing });
        af.closed = Some(closed(closed_id));
        af
    }

    /// What `af`, idle on a clear channel, sends at `now`.
    fn sent(af: &mut Afterlife, now: f64) -> Option<(Kind, u8)> {
        af.poll(now, false, false, true).map(|b| (b.header.kind, b.header.session))
    }

    #[test]
    fn the_abort_disc_still_goes_if_the_answer_that_replaced_it_misses_its_slot() {
        let mut af = afterlife(5, 7);
        af.abort_disc = Some(AbortDisc { at: Some(0.0), held: None });
        assert!(af.on_rx(0.0, &from_peer(Kind::Data, 5), None));
        assert_eq!(sent(&mut af, 1.0), Some((Kind::Disc, 5)), "no Disc after the answer missed its slot");
    }

    #[test]
    fn the_abort_disc_does_not_go_while_a_disc_ack_may_come() {
        let mut af = afterlife(5, 7);
        af.abort_disc = Some(AbortDisc { at: Some(0.0), held: None });
        af.wait_until = 2.0;
        assert_eq!(sent(&mut af, 1.0), None, "the Disc keyed into the earlier DiscAck");
        assert_eq!(sent(&mut af, 2.0), Some((Kind::Disc, 5)));
    }

    #[test]
    fn the_parting_disc_waits_for_an_answer_due_and_for_the_disc_ack() {
        let mut af = afterlife(5, 7);
        let parting =
            Burst { header: Header { kind: Kind::Disc, session: 9, ..Header::default() }, payload: Vec::new() };
        af.set_parting(50.0, Some(parting));
        assert!(af.on_rx(0.0, &from_peer(Kind::Data, 5), None));
        assert_eq!(sent(&mut af, 0.1), None, "the parting Disc took the answer's slot");
        assert_eq!(sent(&mut af, TURNAROUND), Some((Kind::Disc, 5)));
        let end = TURNAROUND + 0.4;
        assert!(af.tx_done(end));
        assert_eq!(sent(&mut af, end + 1.0), None, "the parting Disc keyed into the DiscAck");
        assert_eq!(sent(&mut af, end + 1.3), Some((Kind::Disc, 9)));
    }

    #[test]
    fn answers_to_the_aborted_and_the_closed_session_do_not_drop_each_other() {
        let mut af = afterlife(5, 7);
        assert!(af.on_rx(0.0, &from_peer(Kind::Disc, 7), None));
        assert!(af.on_rx(0.1, &from_peer(Kind::Data, 5), None));
        assert_eq!(sent(&mut af, TURNAROUND), Some((Kind::DiscAck, 7)));
        assert!(af.tx_done(TURNAROUND + 0.2));
        assert_eq!(sent(&mut af, TURNAROUND + 0.2), Some((Kind::Disc, 5)));
    }

    #[test]
    fn the_end_of_the_aborted_sessions_answers_keeps_the_closed_sessions() {
        let mut af = afterlife(5, 7);
        assert!(af.on_rx(0.0, &from_peer(Kind::Disc, 7), None));
        assert!(af.on_rx(0.1, &from_peer(Kind::DiscAck, 5), None));
        assert_eq!(sent(&mut af, TURNAROUND), Some((Kind::DiscAck, 7)));
    }

    #[test]
    fn an_answer_goes_to_its_own_session_after_a_later_close() {
        let mut af = afterlife(5, 7);
        assert!(af.on_rx(0.0, &from_peer(Kind::Disc, 7), None));
        af.closed = Some(closed(8));
        assert_eq!(sent(&mut af, TURNAROUND), Some((Kind::DiscAck, 7)));
    }
}
