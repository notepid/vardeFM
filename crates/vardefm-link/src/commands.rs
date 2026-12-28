//! Host commands (CONNECT, DISCONNECT, ABORT, data), the choice of session id, the Disc
//! burst, and how a session ends.

use super::{
    digi, norm_call, valid_call, Closed, Link, LinkEvent, Phase, QueuedConnect, Refused, Session, State,
    RETRY_BACKOFF_S,
};
use vardefm_modem::{Burst, Header, Kind, MAX_DIGIS};

impl Link {
    /// Start a connection, through the digipeaters `via` (in order, at most two).
    /// Fails if a call sign is not a [`valid_call`]: no station answers a request naming
    /// one. Fails during a session or a connect attempt. While an aborted session's Disc is
    /// being repeated, the attempt waits until that ends (accepted, not started); a
    /// second CONNECT meanwhile fails.
    #[allow(clippy::result_unit_err)]
    pub fn connect(&mut self, now: f64, mycall: &str, target: &str, via: &[String]) -> Result<(), ()> {
        if via.len() > MAX_DIGIS || ![mycall, target].into_iter().chain(via.iter().map(String::as_str)).all(valid_call)
        {
            return Err(());
        }
        let q = QueuedConnect { mycall: norm_call(mycall), target: norm_call(target), via: via.to_vec() };
        match self.state {
            State::Idle => self.start_connect(now, q),
            State::Aborting(_) if self.queued_connect.is_none() => self.queued_connect = Some(q),
            _ => return Err(()),
        }
        Ok(())
    }

    fn start_connect(&mut self, now: f64, q: QueuedConnect) {
        let session = self.pick_session_id(now);
        self.state = State::Connecting {
            session,
            mycall: q.mycall,
            target: q.target,
            digis: q.via.iter().map(|c| norm_call(c)).collect(),
            attempts: 0,
            next_tx: now,
            recheck: f64::NEG_INFINITY,
            sending: false,
        };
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
            State::Aborting(_) => self.drop_queued_connect(),
            State::Connecting { .. } => self.close(now),
            State::Connected(s) => {
                s.closing.get_or_insert(now);
            }
        }
    }

    /// Hard stop. The host is told DISCONNECTED at once. A session's `Disc` still goes
    /// out, so the peer does not wait for a timeout: in our answer slot after the peer's
    /// next burst, or on a clear channel, repeated until the peer's DiscAck
    /// ([`State::Aborting`]). An ABORT then only drops a CONNECT waiting for that.
    pub fn abort(&mut self, now: f64) {
        match std::mem::replace(&mut self.state, State::Idle) {
            State::Idle => {}
            State::Aborting(s) => {
                self.state = State::Aborting(s);
                self.drop_queued_connect();
            }
            state @ State::Connecting { .. } => {
                self.state = state;
                self.close(now);
            }
            // A session we never answered (our ConnectAck has not gone out): the caller
            // has never heard us, so there is no one to send a Disc to.
            State::Connected(s) if !s.answered => {
                self.refuse(&s);
                self.state = State::Connected(s);
                self.close(now);
            }
            State::Connected(mut s) => {
                // Only the Disc is left to send: due at once (no grace for host data).
                // The Discs a DISCONNECT has already sent count: MAX_DISC_TRIES in all.
                s.tx_buf.clear();
                s.in_flight.clear();
                s.closing = Some(now - self.cfg.disconnect_grace_s);
                s.retries = 0;
                // The Disc's ack offset covers what reached the host before the ABORT; its
                // bitmap is empty, so the peer takes nothing past that offset (data we
                // held out of order, now thrown away) as delivered.
                s.ack_bitmap = 0;
                // An answer still due goes as the Disc, in its slot. A burst we were about
                // to start goes as the Disc at its own time, still giving way to a busy
                // channel. The abort has its own deadline from the ABORT, whatever happens
                // meanwhile (our Discs, the peer's bursts); a busy timer already running
                // does not shorten it.
                s.abort_until = now + self.abort_s(&s.route);
                // A direct session's Data retry may be waiting out its slots, which the
                // Disc does not have: it goes after the plain back-off at the latest.
                if let Phase::Respond { at, initiated: true, .. } = &mut s.phase {
                    if s.route.hops() == 0 {
                        *at = at.min(now + RETRY_BACKOFF_S);
                    }
                }
                // We have used the id until now: a new session must not pick it.
                self.heard_ids[s.id as usize] = now;
                self.closed = Some(Closed::of(&s));
                self.refuse(&s);
                self.state = State::Aborting(s);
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

    /// Drops a CONNECT waiting for an aborted session's Disc exchange, and tells the
    /// host, as for a connect attempt that ends.
    fn drop_queued_connect(&mut self) {
        if self.queued_connect.take().is_some() {
            self.events.push(LinkEvent::Disconnected);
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

    /// A one-off `Disc` for the current session: if connected, or aborted with no Disc
    /// sent yet (the peer has had none).
    pub(crate) fn disc_burst(&self) -> Option<Burst> {
        let s = match &self.state {
            State::Connected(s) => s,
            State::Aborting(s) if s.disc_tries == 0 => s,
            _ => return None,
        };
        Some(Burst {
            header: Header { kind: Kind::Disc, session: s.id, flags: s.route.out_flags(), ..Header::default() },
            payload: Vec::new(),
        })
    }

    pub(crate) fn close(&mut self, now: f64) {
        if matches!(self.state, State::Aborting(_)) {
            self.end_abort(now);
            return;
        }
        if let State::Connected(s) = &self.state {
            self.closed = Some(Closed::of(s));
        }
        self.state = State::Idle;
        self.held_since = None;
        self.events.push(LinkEvent::Disconnected);
    }

    /// The aborted session's Disc exchange is over (DiscAck, the peer's own Disc
    /// answered, tries used up, or a busy channel held it back too long). The host
    /// already has its DISCONNECTED. A queued CONNECT starts here and now, so the link
    /// is never idle with a CONNECT still waiting: a ConnectReq, DISCONNECT, ABORT or
    /// CONNECT that comes before the next `poll` finds it under way.
    fn end_abort(&mut self, now: f64) {
        self.state = State::Idle;
        self.held_since = None;
        if let Some(q) = self.queued_connect.take() {
            self.start_connect(now, q);
        }
    }
}
