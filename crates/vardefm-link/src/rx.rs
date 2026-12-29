//! Receive: what a decoded burst does to the link.

use super::session::{expand, merge};
use super::wire::{has_void, parse_calls, without_voids};
use super::{level_by_snr, norm_call, Link, LinkEvent, Phase, Route, Session, State, Wait, WaitReason, SEGMENT_HEADER};
use std::collections::{BTreeMap, VecDeque};
use vardefm_modem::{Burst, Header, Kind, RxBurst, FLAG_POLL};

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

        match &mut self.state {
            State::Idle => {
                if h.kind == Kind::ConnectReq {
                    self.on_connect_req(now, rx, req);
                } else if h.kind == Kind::Disc {
                    // Peer did not hear our DiscAck: answer again.
                    if let Some(c) = &self.closed {
                        if c.id == h.session && c.route.accepts(&h) {
                            self.oneshot = Some(Burst {
                                header: Header {
                                    kind: Kind::DiscAck,
                                    session: h.session,
                                    flags: c.route.out_flags(),
                                    ..Header::default()
                                },
                                payload: Vec::new(),
                            });
                        }
                    }
                }
            }
            State::Connecting { session, mycall, target, digis, .. } => {
                if h.kind == Kind::ConnectReq {
                    self.on_crossed_call(now, rx, req);
                    return;
                }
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
                self.waits.push(Wait { at_s: now, wait_s: Some(wait), reason: WaitReason::PeerFirst });
                let mut s = self.new_session(id, local, remote, route, now, req, h.req_level);
                s.phase = Phase::Wait { deadline: now + wait, retry: false, recheck: f64::NEG_INFINITY };
                self.state = State::Connected(Box::new(s));
            }
            State::Connected(s) | State::Aborting(s) => {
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

    /// Caller, called station and route of a ConnectReq we may answer: we listen, and a
    /// routed request has passed every digipeater. Its header must agree with its payload:
    /// a VFM1 request unrouted, a VFM2 one routed.
    fn incoming_call(&self, rx: &RxBurst) -> Option<(String, String, Route)> {
        let (src, dst, digis) = parse_calls(rx)?;
        let route = Route { digis, caller: false };
        (self.listen && route.accepts(&rx.header)).then_some((src, dst, route))
    }

    fn on_connect_req(&mut self, now: f64, rx: &RxBurst, req: u8) {
        let Some((src, dst, route)) = self.incoming_call(rx) else { return };
        let Some(local) = self.mycalls.iter().find(|c| norm_call(c) == dst).cloned() else { return };
        // The caller of a call we aborted, still retrying within its call window.
        let aborted = self.refused.as_ref().is_some_and(|r| {
            r.call.id == rx.header.session
                && r.call.remote == src
                && norm_call(&r.call.local) == dst
                && r.call.route == route
                && now < r.until
        });
        if aborted {
            return;
        }
        self.answer_call(now, rx.header.session, local, src, route, req);
    }

    /// A ConnectReq while we are calling. If it is our target calling us, we answer it like
    /// any other call, and our own call ends. There is no tie-break: neither station can
    /// know what the other has decoded. That the two do not both answer rests on
    /// [`Node::on_burst`](crate::Node::on_burst) not getting a request that overlaps ours,
    /// and, through digipeaters, on each repeating a request before it can take in another
    /// ([`Node::set_digi`](crate::Node::set_digi)).
    ///
    /// Not when we call our own call sign: through a digipeater, its repeat of our request
    /// looks like the target calling us.
    ///
    /// Not with LISTEN OFF: a host may hang up on a session it did not start (Pat does).
    /// Not over another path: hearing the request does not show that our answer would get
    /// back, and our own call may be on the only path that works. `refused` is not checked:
    /// our host is now asking for a session with this station.
    ///
    /// The host is told DISCONNECTED for its own call first. Otherwise Pat takes the
    /// CONNECTED for the answer to its CONNECT as well as for an incoming call, and may
    /// wait for the other station to start, which waits for us.
    fn on_crossed_call(&mut self, now: f64, rx: &RxBurst, req: u8) {
        let State::Connecting { mycall, target, digis: ours, .. } = &self.state else { return };
        let Some((src, dst, route)) = self.incoming_call(rx) else { return };
        let crossed = mycall != target && src == *target && dst == *mycall && route.digis.iter().rev().eq(ours);
        if !crossed {
            return;
        }
        self.events.push(LinkEvent::Disconnected);
        self.answer_call(now, rx.header.session, dst, src, route, req);
    }

    /// Becomes the called station of session `id`, and answers `remote`'s ConnectReq.
    fn answer_call(&mut self, now: f64, id: u8, local: String, remote: String, route: Route, req: u8) {
        self.events.push(LinkEvent::Pending);
        self.events.push(LinkEvent::Connected { source: remote.clone(), destination: local.clone() });
        // The caller has not heard us yet, so its requested level is just a default.
        // Our own measurement of its request is a better guess (same radio path).
        let window = self.connect_window_s(route.hops());
        let mut s = self.new_session(id, local, remote, route, now, req, req);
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
            abort_until: f64::INFINITY,
        }
    }

    fn on_session_burst(&mut self, now: f64, rx: &RxBurst, req: u8) {
        let h = rx.header;
        let turnaround = self.cfg.turnaround_s;
        let aborting = matches!(self.state, State::Aborting(_));
        self.held_since = None;
        let (State::Connected(s) | State::Aborting(s)) = &mut self.state else { return };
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

        // Data from the peer. After ABORT it is neither kept nor acked: the Disc acks only
        // what was acked before, so the peer does not take data we threw away as
        // delivered.
        let mut delivered = Vec::new();
        if !aborting {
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
        }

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
                    self.close(now);
                    return;
                }
            }
            // Aborted: answer whatever the peer sent with the Disc, in our slot.
            _ if aborting => {
                s.phase = Phase::Respond { at: now + turnaround, kind: Kind::Disc, initiated: false };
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
}
