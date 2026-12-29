//! Transmit: which burst goes out when, and what follows once it has been sent.

use super::wire::calls_payload;
use super::{
    End, Link, Phase, Route, State, TxInfo, Wait, WaitReason, BUSY_RECHECK_S, CONNECT_JITTER_S, RETRY_BACKOFF_S,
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

    /// True if the timer of the next burst we would start ourselves has run out. With
    /// `wants_to_send`, a burst that only the channel holds back. False if the link
    /// gives up instead: that sends nothing.
    fn timer_done(&self, now: f64, keepalive: f64) -> bool {
        let grace = self.cfg.disconnect_grace_s;
        match &self.state {
            State::Idle => false,
            State::Connecting { next_tx, attempts, .. } => now >= *next_tx && !self.cfg.out_of_attempts(*attempts),
            State::Connected(s) => match s.phase {
                Phase::Sending { .. } => false,
                Phase::Wait { deadline, retry: true, .. } => now >= deadline && !s.out_of_retries(self.cfg.max_retries),
                Phase::Wait { deadline, retry: false, .. } => now >= deadline && s.would_start(now, keepalive, grace),
                Phase::Respond { at, .. } => now >= at,
                Phase::Idle => s.would_start(now, keepalive, grace),
            },
        }
    }

    /// True if the channel, busy since `since`, may be the peer's burst we wait for,
    /// still on the air: it went busy before the wait for that burst to begin ran out,
    /// and has not been busy longer than that burst and its repeats by digipeaters last.
    fn may_be_awaited_burst(&self, now: f64, since: f64) -> bool {
        let (until, hops) = match &self.state {
            State::Connecting { next_tx, digis, sending: false, .. } => (*next_tx, digis.len() as u8),
            State::Connected(s) => match s.phase {
                Phase::Wait { deadline, .. } => (deadline, s.route.hops()),
                _ => return false,
            },
            _ => return false,
        };
        let repeat = self.max_burst_s + self.cfg.turnaround_s + self.cfg.hop_margin_s;
        since < until && now - since <= self.max_burst_s + hops as f64 * repeat
    }

    /// `poll` is not being called for a while, though the link is not transmitting: the
    /// station's digipeater has the radio. What the channel does until the next `poll`
    /// is not known.
    pub(crate) fn unpolled(&mut self) {
        self.polled_clear = false;
        self.end_busy_stretch();
    }

    /// Forget the stretch of busy channel `poll` last saw: our own burst, or one our
    /// digipeater repeats, comes between it and whatever busy channel `poll` sees next.
    fn end_busy_stretch(&mut self) {
        self.busy_since = None;
        self.put_off = false;
    }

    /// Called regularly while not transmitting. Returns a burst to transmit now.
    pub(crate) fn poll(&mut self, now: f64, busy: bool) -> Option<Burst> {
        let polled_at = std::mem::replace(&mut self.polled_at, now);
        let was_clear = std::mem::replace(&mut self.polled_clear, !busy);
        // A burst the live session would start (`initiated: true`) counts as quiet: it waits
        // for our own Disc (`Dead::holds`), so the two would block each other.
        let live_quiet = match &self.state {
            State::Connected(s) => matches!(s.phase, Phase::Idle | Phase::Respond { initiated: true, .. }),
            _ => true,
        };
        if let Some(b) = self.dead.poll(now, busy, live_quiet) {
            self.last_tx = TxInfo { kind: b.header.kind, ..TxInfo::default() };
            self.stats.bursts_sent += 1;
            return Some(b);
        }
        let cfg = self.cfg.clone();
        let backoff = self.rand_s(RETRY_BACKOFF_S);
        // An ended session holds back what we would start ourselves (`Dead::holds`): a
        // ConnectReq, or the live session's own burst. Its own Disc has its own gate
        // (`Dead::poll`).
        let held = self.dead.holds(now);
        let slot_s = self.retry_slot_s();
        let (keepalive, busy_timeout) = match &self.state {
            State::Connected(s) => (self.keepalive_s(s.route.hops()), self.busy_timeout_s(s.route.hops())),
            State::Connecting { digis, .. } => (cfg.keepalive_s, self.busy_timeout_s(digis.len() as u8)),
            State::Idle => (cfg.keepalive_s, f64::INFINITY),
        };
        // A clear channel on which only an ended session holds our burst back is not a
        // busy channel: that wait ends by itself.
        if !self.wants_to_send(now, keepalive) || !busy && held {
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
            // Our Disc tells the peer, in case it is there but we cannot decode it under the
            // carrier (see `Dead`).
            self.close(now, End::Dropped);
            return None;
        }
        // One report for each stretch of busy channel, however often it puts the burst off.
        // None while the busy channel may be the burst we wait for: the wait only covers
        // its start, so a long one is still on the air when the wait runs out. None while
        // an ended session holds the burst back too: a clear channel would not let it go.
        if !busy {
            self.end_busy_stretch();
        } else {
            let since = *self.busy_since.get_or_insert(now);
            if !self.put_off
                && !held
                && self.wants_to_send(now, keepalive)
                && self.timer_done(now, keepalive)
                && !self.may_be_awaited_burst(now, since)
            {
                self.put_off = true;
                self.waits.push(Wait { at_s: now, wait_s: None, reason: WaitReason::Busy });
            }
        }
        match &mut self.state {
            State::Idle => None,
            State::Connecting { session, mycall, target, digis, attempts, next_tx, recheck, sending } => {
                if *sending {
                    return None;
                }
                if busy {
                    *recheck = now + BUSY_RECHECK_S;
                    return None;
                }
                if now < next_tx.max(*recheck) || held {
                    return None;
                }
                if cfg.out_of_attempts(*attempts) {
                    self.close(now, End::Lost);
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
                    Phase::Wait { deadline, retry, recheck } => {
                        if busy {
                            s.phase = Phase::Wait { deadline, retry, recheck: now + BUSY_RECHECK_S };
                            return None;
                        }
                        if now < deadline.max(recheck) {
                            return None;
                        }
                        if retry {
                            let give_up = s.out_of_retries(cfg.max_retries);
                            s.retries += 1;
                            self.stats.retries += 1;
                            if give_up {
                                self.close(now, End::Lost);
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
                            let mut slots = 0;
                            // On a direct session the two ends can start within the time
                            // it takes to hear each other, where giving way does not help:
                            // see `direct_retry_slots`. Not for a ConnectAck, which the
                            // caller may be waiting for with its request's own timer, nor
                            // for a DISCONNECT's Disc: the session is ending.
                            if hops == 0 && kind == Kind::Data {
                                let (caller, retry, draw) = (s.route.caller, s.retries, self.rng.next_u32());
                                s.slots_from = at;
                                slots = Self::direct_retry_slots(caller, retry, draw);
                                at += slots as f64 * slot_s;
                            }
                            let reason = WaitReason::Backoff { slots };
                            self.waits.push(Wait { at_s: now, wait_s: Some(at - now), reason });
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
                        if s.ready_to_close(now, cfg.disconnect_grace_s) {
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
                                let slots = 1 + Self::direct_retry_slots(caller, retry, draw);
                                at += slots as f64 * slot_s;
                                let reason = WaitReason::Backoff { slots };
                                self.waits.push(Wait { at_s: now, wait_s: Some(at - now), reason });
                            }
                            s.phase = Phase::Respond { at, kind: Kind::Data, initiated: true };
                        }
                        return None;
                    }
                }
                let Phase::Respond { kind, initiated, .. } = s.phase else { return None };
                if busy && initiated {
                    // Someone else started talking; go back to listening.
                    s.gave_way = kind == Kind::Data && s.retries > 0;
                    s.phase = Phase::Idle;
                    return None;
                }
                // Answers to our peer go in their slot.
                if initiated && held {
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
        self.end_busy_stretch();
        // A burst of an ended session: our live session's timers are not its. That
        // includes the held-back timer: the live session's own burst is still waiting for
        // the channel.
        if self.dead.tx_done(now) {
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
        let answer_s = match &self.state {
            State::Connected(s) => self.response_wait(s.route.hops(), s.last_tx_s),
            _ => 0.0,
        };
        match &mut self.state {
            State::Connecting { next_tx, recheck, sending, .. } => {
                *sending = false;
                *next_tx = now + wait + jitter;
                *recheck = f64::NEG_INFINITY;
                self.waits.push(Wait { at_s: now, wait_s: Some(wait + jitter), reason: WaitReason::ConnectRetry });
            }
            State::Connected(s) => {
                s.answer_by = now + wait.min(answer_s);
                if let Phase::Sending { kind, retry, .. } = s.phase {
                    match kind {
                        Kind::DiscAck => self.close(now, End::Closed),
                        Kind::ConnectAck => {
                            // We may speak first. Through digipeaters, only once they have
                            // repeated the ConnectAck: our burst would collide with a repeat.
                            s.phase = if wait > 0.0 {
                                let reason = WaitReason::DigiEcho;
                                self.waits.push(Wait { at_s: now, wait_s: Some(wait), reason });
                                Phase::Wait { deadline: now + wait, retry: false, recheck: f64::NEG_INFINITY }
                            } else {
                                Phase::Idle
                            };
                        }
                        _ => {
                            let reason = if retry { WaitReason::Answer } else { WaitReason::PeerTurn };
                            self.waits.push(Wait { at_s: now, wait_s: Some(wait), reason });
                            s.phase = Phase::Wait { deadline: now + wait, retry, recheck: f64::NEG_INFINITY };
                        }
                    }
                }
            }
            State::Idle => {}
        }
    }
}
