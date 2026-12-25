//! One session: when its keepalive is due, what is still to send, and building a burst
//! from it.

use super::wire::calls_payload;
use super::{norm_call, Calls, Session, TxInfo, MAX_DISC_TRIES, OFFSET_MOD, SEGMENT_HEADER};
use vardefm_modem::{Burst, Header, Kind, Modem, FLAG_POLL};

/// How many keepalive intervals a station waits for its peer before a keepalive: half
/// as long again on the called side, so the two ends do not send theirs together.
pub(crate) fn keepalive_factor(caller: bool) -> f64 {
    if caller {
        1.0
    } else {
        1.5
    }
}

impl Session {
    /// True once the peer has been quiet long enough for a keepalive.
    pub(crate) fn keepalive_due(&self, now: f64, keepalive: f64) -> bool {
        now - self.last_heard > keepalive * keepalive_factor(self.route.caller)
    }

    /// The calls of the session's ConnectReq and ConnectAck.
    pub(crate) fn calls(&self) -> Calls {
        let (local, remote) = (norm_call(&self.local), norm_call(&self.remote));
        let (caller, called) = if self.route.caller { (local, remote) } else { (remote, local) };
        Calls { caller, called, path: self.route.digis.clone() }
    }

    /// True if the host's DISCONNECT has had its grace time and everything sent is
    /// acknowledged: the Disc may go.
    pub(crate) fn ready_to_close(&self, now: f64, grace_s: f64) -> bool {
        self.closing.is_some_and(|t| now >= t + grace_s) && self.tx_buf.is_empty()
    }

    /// True if, with nothing else going on, we would start a burst now: data, a
    /// keepalive or the Disc.
    pub(crate) fn would_start(&self, now: f64, keepalive: f64, grace_s: f64) -> bool {
        self.has_data() || self.keepalive_due(now, keepalive) || self.ready_to_close(now, grace_s)
    }

    /// True if the retry now due is one too many: the link gives up instead of sending it.
    pub(crate) fn out_of_retries(&self, max_retries: u32) -> bool {
        self.retries >= max_retries || (self.closing.is_some() && self.disc_tries >= MAX_DISC_TRIES)
    }

    /// True if there are bytes the peer has not received.
    pub(crate) fn has_data(&self) -> bool {
        let covered: u64 = self.delivered.iter().map(|(a, b)| b - a.max(&self.tx_base)).sum();
        (self.tx_buf.len() as u64) > covered
    }

    /// Byte ranges to send, in order, skipping ranges the peer already has.
    fn pending_ranges(&self) -> Vec<(u64, u64)> {
        let mut out = Vec::new();
        let mut pos = self.tx_base;
        let end = self.tx_base + self.tx_buf.len() as u64;
        let mut d = self.delivered.clone();
        d.sort_unstable();
        for (a, b) in d {
            if a > pos {
                out.push((pos, a.min(end)));
            }
            pos = pos.max(b);
        }
        if pos < end {
            out.push((pos, end));
        }
        out
    }

    pub(crate) fn build(&mut self, kind: Kind, modem: &Modem, now: f64, keepalive: f64) -> (Burst, TxInfo) {
        self.burst_id = (self.burst_id + 1) % 8;
        let level = if kind == Kind::ConnectAck { 0 } else { self.peer_level };
        let mut payload = Vec::new();
        if kind == Kind::ConnectAck {
            payload.push(calls_payload(&self.remote, &self.local, &self.route.digis));
        }
        let mut info = TxInfo { kind, level, ..TxInfo::default() };
        self.in_flight.clear();
        if kind == Kind::Data {
            let cw_bytes = Modem::payload_bytes(level);
            let cap = cw_bytes - SEGMENT_HEADER;
            let max = modem.max_ncw(level);
            'outer: for (a, b) in self.pending_ranges() {
                let mut pos = a;
                while pos < b {
                    if payload.len() >= max {
                        break 'outer;
                    }
                    let len = ((b - pos) as usize).min(cap);
                    let off = (pos % OFFSET_MOD) as u32;
                    let mut cw = Vec::with_capacity(cw_bytes);
                    cw.extend_from_slice(&off.to_be_bytes()[1..]);
                    cw.push(len as u8);
                    let i = (pos - self.tx_base) as usize;
                    cw.extend(self.tx_buf.range(i..i + len));
                    cw.resize(cw_bytes, 0);
                    payload.push(cw);
                    self.in_flight.push((pos, pos + len as u64));
                    info.bytes += len;
                    info.resent_bytes += (self.sent_high.min(pos + len as u64)).saturating_sub(pos) as usize;
                    self.sent_high = self.sent_high.max(pos + len as u64);
                    pos += len as u64;
                }
            }
        }
        info.ncw = payload.len();
        let poll = kind == Kind::Data && payload.is_empty() && now - self.last_heard > keepalive;
        let header = Header {
            kind,
            session: self.id,
            level: if payload.is_empty() { 0 } else { level },
            ncw: payload.len() as u8,
            req_level: self.req_level,
            burst_id: self.burst_id,
            ack_burst: self.ack_burst,
            ack_offset: (self.rx_next % OFFSET_MOD) as u32,
            bitmap: self.ack_bitmap,
            flags: (if poll { FLAG_POLL } else { 0 }) | self.route.out_flags(),
        };
        (Burst { header, payload }, info)
    }
}

/// Sort and merge overlapping or touching ranges.
pub(crate) fn merge(mut r: Vec<(u64, u64)>) -> Vec<(u64, u64)> {
    r.sort_unstable();
    let mut out: Vec<(u64, u64)> = Vec::with_capacity(r.len());
    for (a, b) in r {
        match out.last_mut() {
            Some(last) if a <= last.1 => last.1 = last.1.max(b),
            _ => out.push((a, b)),
        }
    }
    out
}

/// Expand a 24-bit wrapped offset to the 64-bit value closest to `near`.
pub(crate) fn expand(off: u32, near: u64) -> u64 {
    let base = near - near % OFFSET_MOD;
    let cands = [base.wrapping_sub(OFFSET_MOD), base, base + OFFSET_MOD];
    cands.into_iter().map(|c| c.wrapping_add(off as u64)).min_by_key(|&c| c.abs_diff(near)).unwrap()
}
