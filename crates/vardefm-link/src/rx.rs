//! Receive: what a decoded burst does to the link.

use super::session::{expand, merge};
use super::wire::{has_void, parse_calls, without_voids};
use super::{level_by_snr, norm_call, ClosedAnswer, Link, LinkEvent, Phase, Route, Session, State, SEGMENT_HEADER};
use std::collections::{BTreeMap, VecDeque};
use vardefm_modem::{Kind, RxBurst, FLAG_POLL};

impl Link {
    fn level_for(&self, rx: &RxBurst) -> u8 {
        let by_snr = level_by_snr(&self.modem, rx.snr_db, rx.header.level);
        let failed = rx.payload.iter().any(|p| p.is_none());
        let cap = if failed { rx.header.level.saturating_sub(1) } else { u8::MAX };
        by_snr.min(cap).min(self.cfg.max_level)
    }

    /// Handle a decoded burst.
    pub(crate) fn on_burst(&mut self, now: f64, rx: &RxBurst) {
        let voided;
        let rx = if has_void(rx) {
            voided = without_voids(rx);
            &voided
        } else {
            rx
        };
        let h = rx.header;
        self.heard_ids[h.session as usize] = now;
        self.stats.codewords_received += rx.payload.len() as u64;
        self.stats.codewords_failed += rx.payload.iter().filter(|p| p.is_none()).count() as u64;
        let req = self.level_for(rx);
        let turnaround = self.cfg.turnaround_s;
        if self.on_closed_burst(now, rx) {
            return;
        }

        match &mut self.state {
            State::Idle => {
                if h.kind == Kind::ConnectReq {
                    self.on_connect_req(now, rx, req);
                }
            }
            State::Connecting { session, mycall, target, digis, .. } => {
                let route = Route { digis: digis.clone(), caller: true };
                if h.session != *session || !route.accepts(&h) {
                    return;
                }
                // Only a ConnectAck naming our request answers it. Other bursts carry no
                // call signs: one with our id may be another session's that uses the same
                // id. If the called station's ConnectAck is lost, it sends it again.
                let accepted = h.kind == Kind::ConnectAck
                    && parse_calls(rx).is_some_and(|(s, d, v)| s == *mycall && d == *target && v == *digis);
                if !accepted {
                    return;
                }
                let (id, local, remote) = (*session, mycall.clone(), target.clone());
                self.events.push(LinkEvent::Connected { source: local.clone(), destination: remote.clone() });
                // Let the called station speak first.
                let wait = self.response_wait(route.hops(), 0.0);
                let mut s = self.new_session(id, local, remote, route, now, req, h.req_level);
                s.phase = Phase::Wait { deadline: now + wait, retry: false };
                self.state = State::Connected(Box::new(s));
            }
            State::Connected(s) => {
                // A call from our peer to us under a new id: the peer has left our session
                // (it aborted it and its one Disc did not reach us, or its host gave up on
                // it). The session is over; the call is taken as when idle.
                if h.kind == Kind::ConnectReq && h.session != s.id {
                    // Everything must match: the caller is our peer, it calls our call sign,
                    // and over our session's path (listed from the caller, so reversed if we
                    // called). A call over another path leaves the session alone.
                    let path: Vec<String> = if s.route.caller {
                        s.route.digis.iter().rev().cloned().collect()
                    } else {
                        s.route.digis.clone()
                    };
                    let rejoin = parse_calls(rx).is_some_and(|(src, dst, digis)| {
                        src == s.remote
                            && dst == norm_call(&s.local)
                            && digis == path
                            && Route { digis, caller: false }.accepts(&h)
                    });
                    if rejoin {
                        self.close();
                        self.on_connect_req(now, rx, req);
                    }
                    return;
                }
                if h.session != s.id || !s.route.accepts(&h) {
                    return;
                }
                match h.kind {
                    Kind::ConnectReq if !s.route.caller => {
                        // Our ConnectAck was lost; send it again. Only to our caller: a
                        // request naming other stations or another path is another
                        // caller's that happens to use our session id.
                        let ours = parse_calls(rx).is_some_and(|(src, dst, digis)| {
                            src == s.remote && dst == norm_call(&s.local) && digis == s.route.digis
                        });
                        if !ours {
                            return;
                        }
                        s.last_heard = now;
                        self.held_since = None;
                        s.phase = Phase::Respond { at: now + turnaround, kind: Kind::ConnectAck, initiated: false };
                    }
                    Kind::ConnectReq | Kind::ConnectAck => {}
                    _ => self.on_session_burst(now, rx, req),
                }
            }
        }
    }

    fn on_connect_req(&mut self, now: f64, rx: &RxBurst, req: u8) {
        let Some((src, dst, digis)) = parse_calls(rx) else { return };
        let route = Route { digis, caller: false };
        // A routed request counts only once it has passed every digipeater, and its header
        // must agree with its payload: a VFM1 request unrouted, a VFM2 one routed.
        if !self.listen || !route.accepts(&rx.header) {
            return;
        }
        let Some(local) = self.mycalls.iter().find(|c| norm_call(c) == dst).cloned() else { return };
        // The caller of a call we aborted, still retrying within its call window.
        let aborted = self.refused.as_ref().is_some_and(|r| {
            r.id == rx.header.session
                && r.remote == src
                && norm_call(&r.local) == dst
                && r.route == route
                && now < r.until
        });
        if aborted {
            return;
        }
        self.events.push(LinkEvent::Pending);
        self.events.push(LinkEvent::Connected { source: src.clone(), destination: local.clone() });
        // The caller has not heard us yet, so its requested level is just a default.
        // Our own measurement of its request is a better guess (same radio path).
        let window = self.connect_window_s(route.hops());
        let mut s = self.new_session(rx.header.session, local, src, route, now, req, req);
        s.ack_until = now + window;
        s.call_until = now + window;
        s.phase = Phase::Respond { at: now + self.cfg.turnaround_s, kind: Kind::ConnectAck, initiated: false };
        self.state = State::Connected(Box::new(s));
    }

    #[allow(clippy::too_many_arguments)]
    fn new_session(
        &self,
        id: u8,
        local: String,
        remote: String,
        route: Route,
        now: f64,
        req: u8,
        peer_req: u8,
    ) -> Session {
        let answered = route.caller;
        Session {
            id,
            local,
            remote,
            route,
            last_tx_s: 0.0,
            tx_base: 0,
            tx_buf: VecDeque::new(),
            delivered: Vec::new(),
            in_flight: Vec::new(),
            sent_high: 0,
            burst_id: 0,
            rx_next: 0,
            rx_ooo: BTreeMap::new(),
            ack_burst: 0,
            ack_bitmap: 0,
            peer_level: peer_req.min(self.cfg.max_level),
            req_level: req,
            phase: Phase::Idle,
            retries: 0,
            gave_way: false,
            slots_from: f64::INFINITY,
            closing: None,
            disc_tries: 0,
            answered,
            last_heard: now,
            ack_until: f64::NEG_INFINITY,
            call_until: f64::NEG_INFINITY,
        }
    }

    fn on_session_burst(&mut self, now: f64, rx: &RxBurst, req: u8) {
        let h = rx.header;
        let turnaround = self.cfg.turnaround_s;
        self.held_since = None;
        let State::Connected(s) = &mut self.state else { return };
        s.last_heard = now;
        s.ack_until = f64::NEG_INFINITY;
        s.retries = 0;
        s.gave_way = false;
        s.peer_level = h.req_level.min(self.cfg.max_level);
        s.req_level = req;

        // Acknowledgements for our data.
        if h.ack_burst == s.burst_id {
            for (i, r) in s.in_flight.iter().enumerate() {
                if h.bitmap & (1 << i) != 0 {
                    s.delivered.push(*r);
                }
            }
            s.in_flight.clear();
            s.delivered = merge(std::mem::take(&mut s.delivered));
        }
        let acked = expand(h.ack_offset, s.tx_base);
        if acked > s.tx_base && acked <= s.tx_base + s.tx_buf.len() as u64 {
            s.tx_buf.drain(..(acked - s.tx_base) as usize);
            s.tx_base = acked;
        }
        s.delivered.retain(|&(_, end)| end > s.tx_base);

        // Data from the peer.
        let mut delivered = Vec::new();
        let mut bitmap = 0u32;
        for (i, cw) in rx.payload.iter().enumerate() {
            let Some(cw) = cw else { continue };
            bitmap |= 1 << i;
            let off = u32::from_be_bytes([0, cw[0], cw[1], cw[2]]);
            let len = (cw[3] as usize).min(cw.len() - SEGMENT_HEADER);
            let start = expand(off, s.rx_next);
            let data = &cw[SEGMENT_HEADER..SEGMENT_HEADER + len];
            if start + len as u64 > s.rx_next && len > 0 {
                // A resend at another level can start at the same offset and hold more
                // bytes. We acknowledge it, so the sender will not send those bytes
                // again: keep the longer copy.
                let kept = s.rx_ooo.entry(start).or_default();
                if data.len() > kept.len() {
                    *kept = data.to_vec();
                }
            }
        }
        while let Some((&start, _)) = s.rx_ooo.iter().next() {
            if start > s.rx_next {
                break;
            }
            let data = s.rx_ooo.remove(&start).unwrap();
            let end = start + data.len() as u64;
            if end > s.rx_next {
                delivered.extend_from_slice(&data[(s.rx_next - start) as usize..]);
                s.rx_next = end;
            }
        }
        s.ack_burst = h.burst_id;
        s.ack_bitmap = bitmap;

        match h.kind {
            Kind::Disc => {
                s.phase = Phase::Respond { at: now + turnaround, kind: Kind::DiscAck, initiated: false };
            }
            Kind::DiscAck => {
                if s.closing.is_some() {
                    self.stats.bytes_delivered += delivered.len() as u64;
                    if !delivered.is_empty() {
                        self.events.push(LinkEvent::Data(delivered));
                    }
                    self.close();
                    return;
                }
            }
            _ => {
                let has_data = s.has_data();
                s.phase = if h.ncw > 0 || h.flags & FLAG_POLL != 0 || has_data {
                    Phase::Respond { at: now + turnaround, kind: Kind::Data, initiated: false }
                } else {
                    Phase::Idle
                };
            }
        }
        self.stats.bytes_delivered += delivered.len() as u64;
        if !delivered.is_empty() {
            self.events.push(LinkEvent::Data(delivered));
        }
    }

    /// Handles a burst of a closed session, if `rx` is one, and returns true. Its Disc
    /// gets a DiscAck in its slot: while idle, or while the aborted session is
    /// answered. While it is, a DiscAck ends our wait for one, and anything else gets a
    /// Disc. Neither a ConnectReq, which is a call (see `refused`), nor a burst of our
    /// live session if it has the same id.
    fn on_closed_burst(&mut self, now: f64, rx: &RxBurst) -> bool {
        let h = rx.header;
        let live = match &self.state {
            State::Idle => None,
            State::Connecting { session, .. } => Some(*session),
            State::Connected(s) => Some(s.id),
        };
        // A new session starting on the aborted id, over any route: a ConnectReq or
        // ConnectAck that is not our old session's (another caller, called station or
        // path; or calls we could not decode). Our Discs would end it, so the answers end
        // here. The old caller's retries of its call are ours, and change nothing. Our
        // old peer calling us again uses a new id: that is the redial rule, not this one.
        let connect = matches!(h.kind, Kind::ConnectReq | Kind::ConnectAck);
        let new_session = self
            .aborted
            .as_ref()
            .is_some_and(|c| connect && c.id == h.session && c.answered(now) && !c.is_own_call(rx));
        if new_session {
            self.end_answers();
        }
        if h.kind == Kind::ConnectReq || live == Some(h.session) {
            return false;
        }
        let at = now + self.cfg.turnaround_s;
        let answer = |kind, aborted| Some(ClosedAnswer { at, kind, aborted });
        let retries = self.aborted.as_ref().map_or(0.0, |c| self.peer_retries_s(&c.route));
        if let Some(c) = self.aborted.as_mut().filter(|c| c.owns(rx)) {
            let answered = c.answered(now);
            match h.kind {
                // The peer has closed.
                Kind::DiscAck if answered => {
                    self.end_answers();
                    return true;
                }
                // The peer is closing: answer its Disc. Our own Disc is no longer needed.
                Kind::Disc if answered || live.is_none() => {
                    c.window = None;
                    self.closed_answer = answer(Kind::DiscAck, true);
                    self.abort_disc = None;
                    return true;
                }
                // The peer is still in the session, and stays for its retries at most.
                _ if answered => {
                    if let Some(w) = c.window.as_mut().filter(|w| w.extends_left > 0) {
                        w.extends_left -= 1;
                        w.until = w.until.max(now + retries);
                    }
                    self.closed_answer = answer(Kind::Disc, true);
                    self.abort_disc = None;
                    return true;
                }
                _ => {}
            }
        }
        if h.kind == Kind::Disc && live.is_none() && self.closed.as_ref().is_some_and(|c| c.owns(rx)) {
            self.closed_answer = answer(Kind::DiscAck, false);
            return true;
        }
        false
    }

    /// Ends the aborted session's answers, with any answer or wait for one still pending.
    fn end_answers(&mut self) {
        if let Some(c) = self.aborted.as_mut() {
            c.window = None;
        }
        self.closed_answer = None;
        self.abort_disc = None;
        self.closed_wait = f64::NEG_INFINITY;
    }
}
