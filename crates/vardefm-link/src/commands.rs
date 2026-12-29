//! Host commands (CONNECT, DISCONNECT, ABORT, data), the choice of session id, and how
//! a session ends.

use super::{digi, norm_call, Calls, End, Link, LinkEvent, Route, State};
use vardefm_modem::MAX_DIGIS;

impl Link {
    /// Start a connection, through the digipeaters `via` (in order, at most two).
    /// Fails during a session or a connect attempt. Right after ABORT it starts at once,
    /// but its ConnectReq waits while the aborted session's Disc is still to go, or that
    /// Disc's answer may still come (see `Dead::holds`).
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
            recheck: f64::NEG_INFINITY,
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
    pub(crate) fn pick_session_id(&mut self, now: f64) -> u8 {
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
            State::Connecting { .. } => self.close(now, End::Closed),
            State::Connected(s) => {
                s.closing.get_or_insert(now);
            }
        }
    }

    /// Hard stop. The host is told DISCONNECTED at once, and the link is free for a new
    /// call, incoming or outgoing. A session's `Disc` still goes out, so the peer does
    /// not wait for a timeout: in our answer slot after the peer's next burst, or on a
    /// clear channel, giving way to a busy channel and to a new session's answers and
    /// waits. A new session's own bursts wait for it. Any later burst of the session gets
    /// an answer in its slot (see `Dead`), as for every session that has ended.
    pub fn abort(&mut self, now: f64) {
        if !matches!(self.state, State::Idle) {
            self.close(now, End::Abort);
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

    /// Ends the session or connect attempt, and tells the host. Every end of a session,
    /// and of a connect attempt whose ConnectReqs went out (unless it ran out of tries),
    /// leaves an entry in `dead`.
    pub(crate) fn close(&mut self, now: f64, end: End) {
        match std::mem::replace(&mut self.state, State::Idle) {
            State::Connected(s) => {
                let life = self.lifetime(&s.route);
                let after_tx_s = self.after_tx_s(&s).min(self.response_wait(s.route.hops(), s.last_tx_s));
                self.dead.on_end(now, &s, end, life, after_tx_s);
                // We have used the id until now: a new session must not pick it.
                self.heard_ids[s.id as usize] = now;
            }
            State::Connecting { session, mycall, target, digis, attempts, sending, next_tx, recheck }
                if attempts > 0 && end != End::Lost =>
            {
                let route = Route { digis, caller: true };
                let life = self.lifetime(&route);
                let on_air = sending.then(|| self.connect_wait_s(route.hops()));
                let wait_until = if sending { f64::NEG_INFINITY } else { next_tx.max(recheck) };
                let calls = Calls { caller: mycall, called: target, path: route.digis };
                self.dead.on_connect_end(now, session, calls, life, on_air, wait_until);
                self.heard_ids[session as usize] = now;
            }
            _ => {}
        }
        self.held_since = None;
        self.events.push(LinkEvent::Disconnected);
    }
}
