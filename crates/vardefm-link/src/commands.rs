//! Host commands (CONNECT, DISCONNECT, ABORT, data), the choice of session id, the Disc
//! burst, and how a session ends.

use super::{digi, norm_call, Link, LinkEvent, State};
use vardefm_modem::{Burst, Header, Kind, MAX_DIGIS};

impl Link {
    /// Start a connection, through the digipeaters `via` (in order, at most two).
    /// Fails during a session or a connect attempt. Right after ABORT it starts at once,
    /// but its ConnectReq waits while the aborted session's Disc is still to go, or that
    /// Disc's answer may still come (see `Afterlife::holds`).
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
    /// later burst of the session gets an answer in its slot (see `Afterlife`): if the
    /// peer missed the Disc and is still sending, it hears one then; if it is quiet, it
    /// hears one at its next keepalive. That lasts until the peer has closed, or would have
    /// declared the link lost (see `AnswerWindow`).
    pub fn abort(&mut self, now: f64) {
        match std::mem::replace(&mut self.state, State::Idle) {
            State::Idle => {}
            state @ State::Connecting { .. } => {
                self.state = state;
                self.close();
            }
            State::Connected(s) => {
                // A session we never answered (our ConnectAck has not gone out): the
                // caller has never heard us, so there is no one to send a Disc to, nor to
                // answer.
                if s.answered {
                    self.after.on_abort(&s, now, self.abort_timing(&s));
                    // We have used the id until now: a new session must not pick it.
                    self.heard_ids[s.id as usize] = now;
                }
                self.after.refuse(&s);
                self.held_since = None;
                self.events.push(LinkEvent::Disconnected);
            }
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
            self.after.on_close(s);
        }
        self.state = State::Idle;
        self.held_since = None;
        self.events.push(LinkEvent::Disconnected);
    }
}
