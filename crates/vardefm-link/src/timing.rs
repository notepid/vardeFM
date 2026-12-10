//! How long the link waits: a random time, answer and retry waits, keepalives, and the
//! busy timeout, and how long an aborted session's peer may stay in it.

use super::{Link, Phase, Route, Session, BUSY_RECHECK_S, CONNECT_JITTER_S, RETRY_BACKOFF_S};
use vardefm_modem::Kind;

impl Link {
    pub(crate) fn rand_s(&mut self, max: f64) -> f64 {
        (self.rng.next_u32() as f64 / u32::MAX as f64) * max
    }

    /// Extra time an answer takes through `hops` digipeaters: each repeats our burst
    /// (`own_s`) and then the answer (at most `reply_s`), after its turnaround.
    pub(crate) fn relay_s(&self, hops: u8, own_s: f64, reply_s: f64) -> f64 {
        hops as f64 * (own_s + reply_s + 2.0 * self.cfg.turnaround_s + self.cfg.hop_margin_s)
    }

    /// Longest time a caller keeps retrying its ConnectReq through `hops` digipeaters:
    /// `connect_attempts` periods of a connect burst, the wait after it and the jitter,
    /// plus the time one of our longest bursts can hold the retry back: the burst, the
    /// busy detector's hang time after it (taken as at most one recheck) and the recheck.
    /// Assumes the caller uses our `connect_attempts` and `response_timeout_s`. If the
    /// window ends too soon, the caller's next ConnectReq is still answered.
    pub(crate) fn connect_window_s(&self, hops: u8) -> f64 {
        let held_back = self.max_burst_s + 2.0 * BUSY_RECHECK_S;
        let period = self.connect_s() + self.connect_wait_s(hops) + CONNECT_JITTER_S + held_back;
        self.cfg.connect_attempts as f64 * period
    }

    /// Airtime of a ConnectReq or ConnectAck.
    pub(crate) fn connect_s(&self) -> f64 {
        self.modem.burst_seconds(0, 1) as f64
    }

    /// Wait after a ConnectReq through `hops` digipeaters before retrying it, not counting
    /// the jitter.
    pub(crate) fn connect_wait_s(&self, hops: u8) -> f64 {
        let connect_s = self.connect_s();
        self.cfg.response_timeout_s + self.relay_s(hops, connect_s, connect_s)
    }

    /// Wait after our burst of `own_s` before retrying.
    pub(crate) fn response_wait(&self, hops: u8, own_s: f64) -> f64 {
        self.cfg.response_timeout_s + self.relay_s(hops, own_s, self.max_burst_s)
    }

    /// How long the session starts nothing itself after its burst on the air
    /// (`Phase::Sending`) ends: the wait for the peer's answer, or for the peer to speak
    /// next. 0 if no burst is on the air, and after a DiscAck, which ends the session.
    pub(crate) fn after_tx_s(&self, s: &Session) -> f64 {
        let Phase::Sending { kind, retry, initiated } = s.phase else { return 0.0 };
        let hops = s.route.hops();
        match kind {
            Kind::DiscAck => 0.0,
            // Time for every digipeater to repeat our ConnectAck: after it we may speak
            // first, but our burst would collide with a repeat.
            Kind::ConnectAck => hops as f64 * (self.connect_s() + self.cfg.turnaround_s + self.cfg.hop_margin_s),
            // A burst we started ourselves, or a retry, may have met one of the peer's.
            // Not a Disc: the digipeaters forget a session soon after its DiscAck, so
            // a Disc resent much later would no longer be repeated. A Disc and the
            // peer's burst can still meet, but the Disc is tried only 4 times.
            _ if retry && initiated && kind != Kind::Disc => self.retry_wait(hops, s.route.caller, s.last_tx_s),
            _ => self.response_wait(hops, s.last_tx_s),
        }
    }

    /// Retries are spread by a random 0..RETRY_BACKOFF_S s times this. Through
    /// digipeaters a retry has further to go, so the spread is wider.
    pub(crate) fn retry_spread(hops: u8) -> f64 {
        1.0 + 2.0 * hops as f64
    }

    /// Wait before resending a burst of `own_s` that we started ourselves (not an answer
    /// to the peer), or a retry. On a routed session the two ends do not hear each other:
    /// if both send at once, both bursts can be lost at a digipeater, and with equal
    /// timers every retry would meet there again. So the called station waits out the
    /// caller's longest retry period (counted from the start of a burst, with its random
    /// spread), plus the time the caller's retry takes to reach it through every
    /// digipeater. After each such collision the called station's next burst starts at
    /// least that reach later, relative to the caller's, than its last one did, so it soon
    /// hears the caller's retry coming through and answers it.
    pub(crate) fn retry_wait(&self, hops: u8, caller: bool, own_s: f64) -> f64 {
        if hops == 0 || caller {
            return self.response_wait(hops, own_s);
        }
        let caller_period =
            self.max_burst_s + self.response_wait(hops, self.max_burst_s) + RETRY_BACKOFF_S * Self::retry_spread(hops);
        let reach = hops as f64 * (self.max_burst_s + self.cfg.turnaround_s + self.cfg.hop_margin_s);
        caller_period - own_s + reach
    }

    /// Keepalive interval: on a routed session, long enough that a probe never goes
    /// out while an answer may still be on its way, even the called station's retry
    /// after its longest wait.
    pub(crate) fn keepalive_s(&self, hops: u8) -> f64 {
        if hops == 0 {
            self.cfg.keepalive_s
        } else {
            self.cfg.keepalive_s.max(2.0 * self.retry_wait(hops, false, 0.0))
        }
    }

    /// How long a busy channel may hold back a burst we want to start before we give up:
    /// the configured value, but at least `busy_floor_s`. `f64::INFINITY` turns the drop
    /// off.
    pub(crate) fn busy_timeout_s(&self, hops: u8) -> f64 {
        self.cfg.busy_timeout_s.max(self.busy_floor_s(hops))
    }

    /// The least busy timeout through `hops` digipeaters: the peer's longest burst plus
    /// two of the called station's longest retry waits, a floor chosen to cover the
    /// channel staying busy from our burst's repeats through the peer's answer and its
    /// repeats before we decode the answer.
    pub(crate) fn busy_floor_s(&self, hops: u8) -> f64 {
        self.max_burst_s + 2.0 * self.retry_wait(hops, false, 0.0)
    }

    /// How long the peer of an aborted session through `route` may still be in it, from
    /// the ABORT, if it missed our Disc: until it declares the link lost. A quiet peer
    /// first waits out its keepalive interval, `keepalive_s(hops)` (half as long again if
    /// it is the called station), then sends [`Self::peer_retries_s`] worth of unanswered
    /// bursts. Assumes the peer uses our settings.
    pub(crate) fn peer_horizon_s(&self, route: &Route) -> f64 {
        let keepalive = self.keepalive_s(route.hops()) * if route.caller { 1.5 } else { 1.0 };
        keepalive + self.peer_retries_s(route)
    }

    /// How long the peer of a session through `route` keeps sending after a burst of its
    /// that we heard, if it hears nothing from us:
    ///
    /// `(max_retries + 2) × (max_burst_s + retry_wait(hops, peer's role, max_burst_s) +
    /// RETRY_BACKOFF_S × retry_spread(hops))`
    ///
    /// That is `max_retries` + 1 periods of its longest burst, its wait and its random
    /// backoff before it declares the link lost, plus one more period as a margin (a busy
    /// channel can stretch its waits).
    pub(crate) fn peer_retries_s(&self, route: &Route) -> f64 {
        let hops = route.hops();
        let period = self.max_burst_s
            + self.retry_wait(hops, !route.caller, self.max_burst_s)
            + RETRY_BACKOFF_S * Self::retry_spread(hops);
        (self.cfg.max_retries + 2) as f64 * period
    }
}
