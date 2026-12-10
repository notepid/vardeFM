//! Transmit: which burst goes out when, and what follows once it has been sent.

use super::wire::calls_payload;
use super::{
    ClosedAnswer, ClosedOnAir, Link, Phase, Route, State, TxInfo, BUSY_RECHECK_S, CONNECT_JITTER_S, MAX_DISC_TRIES,
    RETRY_BACKOFF_S,
};
use vardefm_modem::{Burst, Header, Kind, FLAG_POLL};

impl Link {
    /// True if there is a burst we would start ourselves as soon as the channel is quiet
    /// (or once its time comes): a connect request, a retry, data, a keepalive or a
    /// Disc. Answers to the peer go out whether the channel is busy or not. A wait with
    /// no retry pending ends in `Phase::Idle`, so it holds back what `Idle` would start.
    fn wants_to_send(&self, now: f64, keepalive: f64) -> bool {
        match &self.state {
            State::Idle => false,
            State::Connecting { sending, .. } => !sending,
            State::Connected(s) => match s.phase {
                Phase::Sending { .. } => false,
                Phase::Wait { retry: true, .. } => true,
                Phase::Respond { initiated, .. } => initiated,
                Phase::Wait { retry: false, .. } | Phase::Idle => {
                    s.closing.is_some() || s.has_data() || s.keepalive_due(now, keepalive)
                }
            },
        }
    }

    /// `poll` is not being called for a while, though the link is not transmitting: the
    /// station's digipeater has the radio. What the channel does until the next `poll`
    /// is not known.
    pub(crate) fn unpolled(&mut self) {
        self.polled_clear = false;
    }

    /// Called regularly while not transmitting. Returns a burst to transmit now.
    pub(crate) fn poll(&mut self, now: f64, busy: bool) -> Option<Burst> {
        let polled_at = std::mem::replace(&mut self.polled_at, now);
        let was_clear = std::mem::replace(&mut self.polled_clear, !busy);
        // A new session, or a Disc too late to send, drops the parting Disc.
        if !matches!(self.state, State::Idle) || self.parting.as_ref().is_some_and(|&(until, _)| now > until) {
            self.parting = None;
        }
        if let Some(b) = self.closed_burst(now, busy) {
            return Some(b);
        }
        if !busy {
            if let Some((_, b)) = self.parting.take() {
                self.note_one_off(b.header.kind);
                return Some(b);
            }
        }
        let cfg = self.cfg.clone();
        let backoff = self.rand_s(RETRY_BACKOFF_S);
        let holds = self.closed_holds(now);
        let slot_s = self.retry_slot_s();
        let (keepalive, busy_timeout) = match &self.state {
            State::Connected(s) => (self.keepalive_s(s.route.hops()), self.busy_timeout_s(s.route.hops())),
            State::Connecting { digis, .. } => (cfg.keepalive_s, self.busy_timeout_s(digis.len() as u8)),
            State::Idle => (cfg.keepalive_s, f64::INFINITY),
        };
        // A clear channel on which only the closed session holds our burst back
        // (`closed_holds`) is not a busy channel: that wait ends by itself, at the peer's
        // DiscAck or link-lost horizon.
        if !self.wants_to_send(now, keepalive) || holds && !busy {
            self.held_since = None;
        } else if busy {
            self.held_since.get_or_insert(now);
        } else if let (Some(held), State::Connected(s)) = (&mut self.held_since, &self.state) {
            // The retry slots of a direct session are our own choice, not the channel
            // holding us back: the time we spend in them on a clear channel does not
            // count. The time the channel is busy during them does, and so does any time
            // we do not know about: only the time between two polls that both found the
            // channel clear is left out.
            if let (true, Phase::Respond { at, initiated: true, .. }) = (was_clear, s.phase) {
                *held += (now.min(at) - polled_at.max(s.slots_from)).max(0.0);
            }
        }
        // A busy channel holds back everything we would start ourselves: a connect
        // request, retries, data, keepalives, a pending Disc. If it has held something
        // back this long with no progress, give up rather than wait for the channel
        // forever. A peer we hear but cannot decode is no progress.
        if self.held_since.is_some_and(|t| now - t > busy_timeout) {
            // Tell the peer, in case it is there but we cannot decode it under the carrier.
            // The Disc is too late after the busy timeout again: not so late that it could
            // end a later session that got the same id.
            self.parting = self.disc_burst().map(|b| (now + busy_timeout, b));
            self.close();
            return None;
        }
        match &mut self.state {
            State::Idle => None,
            State::Connecting { session, mycall, target, digis, attempts, next_tx, sending } => {
                if *sending {
                    return None;
                }
                if busy {
                    *next_tx = next_tx.max(now + BUSY_RECHECK_S);
                    return None;
                }
                // Not while the closed session's Disc is still to go or its DiscAck may
                // come: the ConnectReq would key up into it.
                if now < *next_tx || holds {
                    return None;
                }
                if *attempts >= cfg.connect_attempts {
                    self.close();
                    return None;
                }
                *attempts += 1;
                *sending = true;
                let flags = Route { digis: digis.clone(), caller: true }.out_flags();
                let burst = Burst {
                    header: Header {
                        kind: Kind::ConnectReq,
                        session: *session,
                        level: 0,
                        ncw: 1,
                        req_level: cfg.start_level,
                        flags,
                        ..Header::default()
                    },
                    payload: vec![calls_payload(mycall, target, digis)],
                };
                self.last_tx = TxInfo { kind: Kind::ConnectReq, ncw: 1, retry: *attempts - 1, ..TxInfo::default() };
                self.stats.bursts_sent += 1;
                Some(burst)
            }
            State::Connected(s) => {
                // Advance timers.
                match s.phase {
                    Phase::Sending { .. } => return None,
                    Phase::Wait { deadline, retry } => {
                        if busy {
                            s.phase = Phase::Wait { deadline: deadline.max(now + BUSY_RECHECK_S), retry };
                            return None;
                        }
                        if now < deadline {
                            return None;
                        }
                        if retry {
                            s.retries += 1;
                            self.stats.retries += 1;
                            if s.retries > cfg.max_retries || (s.closing.is_some() && s.disc_tries >= MAX_DISC_TRIES) {
                                self.close();
                                return None;
                            }
                            // Unanswered: the peer may not have decoded us. Step down.
                            s.peer_level = s.peer_level.saturating_sub(1);
                            // A called station not yet answered sends its ConnectAck again: the
                            // caller takes nothing else as the answer to its request.
                            let kind = if s.closing.is_some() && s.disc_tries > 0 {
                                Kind::Disc
                            } else if now < s.ack_until {
                                Kind::ConnectAck
                            } else {
                                Kind::Data
                            };
                            // Through digipeaters, both ends may retry while a repeat is
                            // on the air; a wider spread keeps them from colliding again.
                            // On any route, a busy channel is most likely the peer's burst
                            // (its retry, or coming through a digipeater), so the retry
                            // gives way to it and answers it instead. Without that, two ends
                            // that retry together collide on every retry: their waits
                            // differ by less than a burst.
                            let hops = s.route.hops();
                            let mut at = now + backoff * Self::retry_spread(hops);
                            s.slots_from = f64::INFINITY;
                            // On a direct session the two ends can start within the time
                            // it takes to hear each other, where giving way does not help:
                            // see `direct_retry_wait`. Not for a ConnectAck, which the
                            // caller may be waiting for with its request's own timer, nor
                            // for a DISCONNECT's Disc: the session is ending.
                            if hops == 0 && kind == Kind::Data {
                                let (caller, retry, draw) = (s.route.caller, s.retries, self.rng.next_u32());
                                s.slots_from = at;
                                at += Self::direct_retry_wait(slot_s, caller, retry, draw);
                            }
                            s.phase = Phase::Respond { at, kind, initiated: true };
                        } else {
                            s.phase = Phase::Idle;
                        }
                        return None;
                    }
                    Phase::Respond { at, .. } if now < at => return None,
                    Phase::Respond { .. } => {}
                    Phase::Idle => {
                        if busy {
                            return None;
                        }
                        let ready_to_close =
                            s.closing.is_some_and(|t| now >= t + cfg.disconnect_grace_s) && s.tx_buf.is_empty();
                        if ready_to_close {
                            s.phase = Phase::Respond { at: now, kind: Kind::Disc, initiated: true };
                        } else if s.has_data() || s.keepalive_due(now, keepalive) {
                            // Start a burst on a quiet channel, after a short random wait.
                            let mut at = now + 0.05 + backoff * 0.5;
                            s.slots_from = f64::INFINITY;
                            // A retry that gave way to a busy channel, with nothing from the
                            // peer since: the channel was another station's, or the peer's
                            // burst was lost. Every station that gave way sees the channel
                            // clear at the same moment, and an answer to the burst that just
                            // ended is not heard yet. So wait a slot for that answer, then as
                            // for the next retry. Not while the caller may still be waiting
                            // for our ConnectAck: the sooner this burst fails, the sooner
                            // the ConnectAck goes again.
                            if s.route.hops() == 0 && s.gave_way && now >= s.ack_until {
                                let (caller, retry, draw) = (s.route.caller, s.retries + 1, self.rng.next_u32());
                                s.slots_from = at;
                                at += slot_s + Self::direct_retry_wait(slot_s, caller, retry, draw);
                            }
                            s.phase = Phase::Respond { at, kind: Kind::Data, initiated: true };
                        }
                        return None;
                    }
                }
                let Phase::Respond { kind, initiated, .. } = s.phase else { return None };
                // A burst we start ourselves waits for the closed session, as a ConnectReq
                // does. Answers to our peer go in their slot.
                if initiated && holds {
                    return None;
                }
                if busy && initiated {
                    // Someone else started talking; go back to listening.
                    s.gave_way = kind == Kind::Data && s.retries > 0;
                    s.phase = Phase::Idle;
                    return None;
                }
                let retry = s.retries;
                let (burst, info) = s.build(kind, &self.modem, now, keepalive);
                s.last_tx_s = self.modem.burst_seconds(burst.header.level, burst.payload.len()) as f64;
                let needs_reply = matches!(kind, Kind::Disc)
                    || burst.header.ncw > 0 && kind == Kind::Data
                    || burst.header.flags & FLAG_POLL != 0;
                if kind == Kind::Disc {
                    s.disc_tries += 1;
                }
                s.answered = true;
                s.gave_way = false;
                s.phase = Phase::Sending { kind, retry: needs_reply, initiated };
                self.stats.bursts_sent += 1;
                self.stats.payload_bytes_sent += info.bytes as u64;
                self.stats.bytes_resent += info.resent_bytes as u64;
                self.last_tx = TxInfo { retry, ..info };
                Some(burst)
            }
        }
    }

    /// Called when the burst returned by `poll` has finished transmitting.
    pub(crate) fn tx_done(&mut self, now: f64) {
        // A burst of a closed session: our live session's timers are not its. That
        // includes the held-back timer: the live session's own burst is still waiting for
        // the channel.
        if let Some(on_air) = self.closed_on_air.take() {
            match on_air {
                ClosedOnAir::Answer => {}
                // Our Disc: wait for its DiscAck, over the route of the session it was sent
                // for (a later ABORT may have replaced that session meanwhile).
                ClosedOnAir::Disc { wait } => self.closed_wait = now + wait,
                // The session's own burst, on the air at the ABORT: the Disc follows its
                // answer wait, unless the answer comes first (and takes the Disc to its
                // slot).
                ClosedOnAir::SessionBurst { wait } => {
                    self.closed_wait = now + wait;
                    if let Some(d) = self.abort_disc.as_mut().filter(|d| d.at.is_none()) {
                        d.at = Some(now + wait);
                    }
                }
            }
            return;
        }
        self.held_since = None;
        // The retry jitter is drawn only while connecting.
        let jitter = if matches!(self.state, State::Connecting { .. }) { self.rand_s(CONNECT_JITTER_S) } else { 0.0 };
        let wait = match &self.state {
            State::Connecting { digis, .. } => self.connect_wait_s(digis.len() as u8),
            State::Connected(s) => self.after_tx_s(s),
            State::Idle => 0.0,
        };
        match &mut self.state {
            State::Connecting { next_tx, sending, .. } => {
                *sending = false;
                *next_tx = now + wait + jitter;
            }
            State::Connected(s) => {
                if let Phase::Sending { kind, retry, .. } = s.phase {
                    match kind {
                        Kind::DiscAck => {
                            self.close();
                        }
                        Kind::ConnectAck => {
                            // We may speak first. Through digipeaters, only once they have
                            // repeated the ConnectAck: our burst would collide with a repeat.
                            s.phase = if wait > 0.0 {
                                Phase::Wait { deadline: now + wait, retry: false }
                            } else {
                                Phase::Idle
                            };
                        }
                        _ => s.phase = Phase::Wait { deadline: now + wait, retry },
                    }
                }
            }
            State::Idle => {}
        }
    }

    /// True while a closed session holds back a burst we would start ourselves: its
    /// Disc or an answer is still to go, or the burst on the air is its, or the aborted
    /// session's DiscAck may still be coming.
    fn closed_holds(&self, now: f64) -> bool {
        self.closed_answer.is_some()
            || self.abort_disc.is_some()
            || self.closed_on_air.is_some()
            || now < self.closed_wait
    }

    /// A closed session's burst, if one is due and may go now. An answer goes in its
    /// slot, busy channel or not, and is dropped once its slot has passed: the peer is no
    /// longer listening for it. While one is due, the ABORT's Disc waits. That Disc waits
    /// for a clear channel, and for our live session to have nothing on hand. It is
    /// dropped once a busy channel has held it back for the route's busy timeout
    /// (`busy_floor_s` if that is turned off), as the parting Disc of a session that the
    /// busy timeout drops is, or once the session is no longer answered.
    fn closed_burst(&mut self, now: f64, busy: bool) -> Option<Burst> {
        if let Some(a) = self.closed_answer {
            if now < a.at {
                return None;
            }
            self.closed_answer = None;
            let c = if a.aborted { self.aborted.as_ref() } else { self.closed.as_ref() };
            if let Some(c) = c.filter(|_| self.in_slot(a, now)) {
                let (header, hops) = (Header { kind: a.kind, ..c.disc }, c.route.hops());
                return Some(self.closed_send(header, hops));
            }
        }
        let d = self.abort_disc?;
        let c = self.aborted.as_ref()?;
        let hops = c.route.hops();
        let limit =
            || Some(self.busy_timeout_s(hops)).filter(|t| t.is_finite()).unwrap_or_else(|| self.busy_floor_s(hops));
        if !c.answered(now) || d.held.is_some_and(|t| now - t > limit()) {
            self.abort_disc = None;
            return None;
        }
        if d.at.is_none_or(|at| now < at) {
            return None;
        }
        let header = c.disc;
        let idle = match &self.state {
            State::Connected(s) => matches!(s.phase, Phase::Idle | Phase::Respond { initiated: true, .. }),
            _ => true,
        };
        let held = self.abort_disc.as_mut().map(|d| &mut d.held)?;
        if busy {
            held.get_or_insert(now);
            return None;
        }
        if !idle {
            // The channel is clear: it is our live session that holds the Disc back now.
            *held = None;
            return None;
        }
        self.abort_disc = None;
        Some(self.closed_send(header, hops))
    }

    /// True if `now` is within the slot of the closed session's answer `a`: from its time
    /// to one turnaround after it. Past that the peer no longer listens for it.
    fn in_slot(&self, a: ClosedAnswer, now: f64) -> bool {
        now >= a.at && now - a.at <= self.cfg.turnaround_s
    }

    /// True if a closed session's answer is due now, and goes at the next `poll`.
    #[cfg(test)]
    pub(crate) fn closed_answer_due(&self, now: f64) -> bool {
        self.closed_answer.is_some_and(|a| self.in_slot(a, now))
    }

    /// Puts a closed session's burst on the air, through `hops` digipeaters.
    fn closed_send(&mut self, header: Header, hops: u8) -> Burst {
        self.closed_on_air = Some(if header.kind == Kind::Disc {
            ClosedOnAir::Disc { wait: self.response_wait(hops, self.disc_s()) }
        } else {
            ClosedOnAir::Answer
        });
        self.note_one_off(header.kind);
        Burst { header, payload: Vec::new() }
    }

    /// Notes a burst that goes outside the live session (a parting Disc, a closed
    /// session's burst) as sent.
    fn note_one_off(&mut self, kind: Kind) {
        self.last_tx = TxInfo { kind, ..TxInfo::default() };
        self.stats.bursts_sent += 1;
    }
}
