//! Host commands (CONNECT, DISCONNECT, ABORT, data), the choice of session id, the Disc
//! burst, and how a session ends.

use super::{
    digi, norm_call, AbortDisc, AnswerWindow, Closed, ClosedAnswer, Link, LinkEvent, Phase, Refused, Session, State,
    RETRY_BACKOFF_S,
};
use vardefm_modem::{Burst, Header, Kind, MAX_DIGIS};

impl Link {
    /// Start a connection, through the digipeaters `via` (in order, at most two).
    /// Fails during a session or a connect attempt. Right after ABORT it starts at once,
    /// but its ConnectReq waits while the aborted session's Disc is still to go, or that
    /// Disc's answer may still come (see `closed_holds`).
    #[allow(clippy::result_unit_err)]
    pub fn connect(&mut self, now: f64, mycall: &str, target: &str, via: &[String]) -> Result<(), ()> {
        if via.len() > MAX_DIGIS || !matches!(self.state, State::Idle) {
            return Err(());
        }
        let session = self.pick_session_id(now);
        self.state = State::Connecting {
            session,
            mycall: norm_call(mycall),
            target: norm_call(target),
            digis: via.iter().map(|c| norm_call(c)).collect(),
            attempts: 0,
            next_tx: now,
            sending: false,
        };
        Ok(())
    }

    /// How long a caller avoids a session id after hearing it, so it does not share an id
    /// with a session it can hear (issue #27): as long as a digipeater keeps an idle
    /// session, and three of the longest keepalive intervals (a routed session's), so a
    /// quiet session's id is not freed.
    pub(crate) fn heard_id_s(&self) -> f64 {
        digi::IDLE_EXPIRY_S.max(3.0 * self.keepalive_s(MAX_DIGIS as u8))
    }

    /// A random non-zero session id not heard in the last [`Self::heard_id_s`]. If every
    /// id has been heard, any non-zero id.
    fn pick_session_id(&mut self, now: f64) -> u8 {
        let keep = self.heard_id_s();
        let free: Vec<u8> = (1..=255).filter(|&id| now - self.heard_ids[id as usize] > keep).collect();
        let n = self.rng.next_u32();
        if free.is_empty() {
            (n % 255 + 1) as u8
        } else {
            free[n as usize % free.len()]
        }
    }

    /// Graceful close: send everything still queued, then close the session.
    pub fn disconnect(&mut self, now: f64) {
        match &mut self.state {
            State::Idle => {}
            State::Connecting { .. } => self.close(),
            State::Connected(s) => {
                s.closing.get_or_insert(now);
            }
        }
    }

    /// Hard stop. The host is told DISCONNECTED at once, and the link is free for a new
    /// call, incoming or outgoing. A session's one `Disc` still goes out, so the peer does
    /// not wait for a timeout: in our answer slot after the peer's next burst, or on a
    /// clear channel, giving way to a busy channel and to our new session's bursts. Any
    /// later burst of the session gets an answer in its slot (see [`Closed`]): if the
    /// peer missed the Disc and is still sending, it hears one then; if it is quiet, it
    /// hears one at its next keepalive. That lasts until the peer has closed, or would have
    /// declared the link lost (see [`AnswerWindow`]).
    pub fn abort(&mut self, now: f64) {
        match std::mem::replace(&mut self.state, State::Idle) {
            State::Idle => {}
            state @ State::Connecting { .. } => {
                self.state = state;
                self.close();
            }
            // A session we never answered (our ConnectAck has not gone out): the caller
            // has never heard us, so there is no one to send a Disc to, nor to answer.
            State::Connected(s) if !s.answered => {
                self.refuse(&s);
                self.held_since = None;
                self.events.push(LinkEvent::Disconnected);
            }
            State::Connected(s) => {
                // The session's next burst goes as the Disc, at its own time: an answer
                // due in its slot, one we were about to start when it was due, a retry once
                // its wait has run out. A DiscAck due stays a DiscAck: the peer is closing.
                // A burst on the air ends first, then the wait the session would have kept
                // after it (`after_tx_s`), also after a burst that asks for no answer: the
                // peer, or a digipeater's repeat of our ConnectAck, comes next. If the peer
                // has had a Disc already (DISCONNECT's), none of our own goes, but an answer
                // due still goes as a Disc: the peer's burst shows it missed DISCONNECT's.
                let disc = s.disc_tries == 0;
                // Our DiscAck to the peer's Disc is due or on the air: the peer has closed,
                // and the session is not answered after it.
                let peer_closed = matches!(
                    s.phase,
                    Phase::Respond { kind: Kind::DiscAck, .. } | Phase::Sending { kind: Kind::DiscAck, .. }
                );
                let answer = |at: f64, kind| Some(ClosedAnswer { at, kind, aborted: true });
                let own = |at: Option<f64>| Some(AbortDisc { at, held: None });
                self.closed_wait = f64::NEG_INFINITY;
                (self.closed_answer, self.abort_disc) = match s.phase {
                    Phase::Respond { at, kind: Kind::DiscAck, .. } => (answer(at, Kind::DiscAck), None),
                    Phase::Respond { at, initiated: false, .. } => (answer(at, Kind::Disc), None),
                    // A direct session's Data retry may be waiting out its retry slots,
                    // which the Disc does not have: it goes after the plain back-off at
                    // the latest.
                    Phase::Respond { at, .. } if disc => {
                        let at = if s.route.hops() == 0 { at.min(now + RETRY_BACKOFF_S) } else { at };
                        (None, own(Some(at)))
                    }
                    Phase::Respond { .. } => (None, None),
                    Phase::Sending { kind, .. } => {
                        self.closed_on_air = Some((None, self.after_tx_s(&s)));
                        (None, if disc && kind != Kind::DiscAck { own(None) } else { None })
                    }
                    Phase::Wait { deadline, .. } if !disc => {
                        self.closed_wait = deadline;
                        (None, None)
                    }
                    Phase::Wait { deadline, .. } => (None, own(Some(deadline))),
                    Phase::Idle => (None, if disc { own(Some(now)) } else { None }),
                };
                // We have used the id until now: a new session must not pick it.
                self.heard_ids[s.id as usize] = now;
                let mut closed = Closed::of(&s);
                if !peer_closed {
                    closed.window = Some(AnswerWindow {
                        until: now + self.peer_horizon_s(&s.route),
                        extends_left: self.cfg.max_retries + 2,
                    });
                }
                self.aborted = Some(closed);
                self.refuse(&s);
                self.held_since = None;
                self.events.push(LinkEvent::Disconnected);
            }
        }
    }

    /// Refuses the caller's retries of an aborted session's call, if it was a call to us.
    /// A caller's own abort leaves an earlier refusal in place.
    fn refuse(&mut self, s: &Session) {
        if let Some(r) = Refused::of(s) {
            self.refused = Some(r);
        }
    }

    /// Bytes from the host's data port. Ignored when not connected. Like VARA,
    /// data written after DISCONNECT is still sent (until our Disc goes out).
    /// Every accepted write is followed by a BUFFER report, so a host can tell
    /// that a report is newer than its write.
    pub fn send_data(&mut self, data: &[u8]) {
        if let State::Connected(s) = &mut self.state {
            if s.disc_tries == 0 {
                s.tx_buf.extend(data);
                self.force_buffer = true;
            }
        }
    }

    /// A one-off `Disc` for the current session, if connected.
    pub(crate) fn disc_burst(&self) -> Option<Burst> {
        let State::Connected(s) = &self.state else { return None };
        Some(Burst {
            header: Header { kind: Kind::Disc, session: s.id, flags: s.route.out_flags(), ..Header::default() },
            payload: Vec::new(),
        })
    }

    pub(crate) fn close(&mut self) {
        if let State::Connected(s) = &self.state {
            self.closed = Some(Closed::of(s));
            // An answer due for the session closed before this one would go out with this
            // one's header, so it is dropped. Such an answer is made only while idle, so
            // this needs a session taken and closed within one turnaround: a defensive
            // guard, with no test. What is due for the aborted session stays.
            if self.closed_answer.is_some_and(|a| !a.aborted) {
                self.closed_answer = None;
            }
        }
        self.state = State::Idle;
        self.held_since = None;
        self.events.push(LinkEvent::Disconnected);
    }
}
