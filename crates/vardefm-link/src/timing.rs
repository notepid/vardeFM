//! How long the link waits: a random time, answer and retry waits, keepalives, and the
//! busy and abort deadlines.

use super::digi::REPEAT_DELAY_S;
use super::{
    Link, Route, BUSY_LAG_S, BUSY_RECHECK_S, CALLED_RETRY_SLOTS, CONNECT_JITTER_S, MAX_DISC_TRIES, RETRY_BACKOFF_S,
    RETRY_SLOTS, RETRY_SLOT_S,
};

impl Link {
    pub(crate) fn rand_s(&mut self, max: f64) -> f64 {
        (self.rng.next_u32() as f64 / u32::MAX as f64) * max
    }

    /// Extra time an answer takes through `hops` digipeaters: each repeats our burst
    /// (`own_s`) and then the answer (at most `reply_s`), each after `REPEAT_DELAY_S`.
    pub(crate) fn relay_s(&self, hops: u8, own_s: f64, reply_s: f64) -> f64 {
        hops as f64 * (own_s + reply_s + 2.0 * REPEAT_DELAY_S + self.cfg.hop_margin_s)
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

    /// Retries are spread by a random 0..RETRY_BACKOFF_S s times this. Through
    /// digipeaters a retry has further to go, so the spread is wider.
    pub(crate) fn retry_spread(hops: u8) -> f64 {
        1.0 + 2.0 * hops as f64
    }

    /// Length of a retry slot on a direct session. A station that keys up is heard as a
    /// busy channel only after its leader has started and the other station's busy
    /// detector has reacted. Two stations that decide to send within that time of each
    /// other collide, so retries are moved apart by whole slots, each longer than that
    /// time. The peer's leader is taken to be as long as ours, as we cannot know it: if
    /// it is longer than `RETRY_SLOT_S - BUSY_LAG_S` and than ours, a slot is shorter
    /// than the time to hear the peer.
    ///
    /// Each retry also keeps its random back-off of up to `RETRY_BACKOFF_S`, so two
    /// retries one slot apart start between `slot - RETRY_BACKOFF_S` and
    /// `slot + RETRY_BACKOFF_S` apart: closer than 0.6 s for 28 % of the draws, with the
    /// shortest slot. A slot that covered the back-off, or no back-off on these retries,
    /// would rule that out for stations heard after 0.6 s. But the back-off is what
    /// parts two stations that drew the same slot and hear each other sooner, and the
    /// link simulation is worse without it for those (three stations at 0.1 s: 16 s
    /// becomes 21 s) by more than it gains at 0.6 s (34 s becomes 31 s); the longer slot
    /// gains as much there, but costs the called station 1.2 s more on every retry, and
    /// takes 21 s instead of 14 s when a called station and another session's caller
    /// start together.
    pub(crate) fn retry_slot_s(&self) -> f64 {
        RETRY_SLOT_S.max(self.modem.txdelay as f64 + BUSY_LAG_S)
    }

    /// Retry slots (each `retry_slot_s`) to wait before a direct session's Data retry
    /// number `retry` (1 = the first), on top of the random back-off; `draw` is a random
    /// number. If both ends start a burst within a slot of each other, neither hears
    /// the other in time, and both would retry after the same wait and collide again,
    /// every time. So the called station always waits a few slots longer than the
    /// caller: the caller's retry is on the air by then, and the called station answers
    /// it instead. If the retry fails as well, something else is wrong (a third
    /// station, a burst lost, a peer without this rule), so from the second retry on
    /// both ends also wait a random number of slots, from a range that doubles twice.
    ///
    /// The roles order the two ends only at the same retry number. An end counts from
    /// the last burst it decoded, so after a lost answer the caller can be at its third
    /// or a later retry with the called station at its first, and the caller's random
    /// slots then include the called station's `CALLED_RETRY_SLOTS`. Slots of their own
    /// for each role (even for the caller, odd for the called station) would rule that
    /// out, at twice the caller's random wait; in the link simulation at 25 % burst loss
    /// they made no difference to the time or to the sessions lost.
    pub(crate) fn direct_retry_slots(caller: bool, retry: u32, draw: u32) -> u32 {
        let role = if caller { 0 } else { CALLED_RETRY_SLOTS };
        let random = match retry.checked_sub(2) {
            None => 0,
            Some(i) => (draw as u64 * RETRY_SLOTS[(i as usize).min(RETRY_SLOTS.len() - 1)] as u64) >> 32,
        };
        role + random as u32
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
        let reach = hops as f64 * (self.max_burst_s + REPEAT_DELAY_S + self.cfg.hop_margin_s);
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

    /// How long an abort may last from the ABORT: the busy timeout for its route, or the
    /// longest an unanswered abort takes on a clear channel if that is longer. That
    /// clear-channel case is the rest of our longest burst and its answer wait, then
    /// `MAX_DISC_TRIES` Discs, each after a backoff and followed by its wait for a
    /// DiscAck. With the busy timeout turned off, the abort still ends, at the
    /// clear-channel case (the host already has its DISCONNECTED, so only our Disc is
    /// left, and that must not wait forever). The route's floor stands in for an infinite
    /// busy timeout only as a guard: with today's timing the clear-channel case is always
    /// longer (`with_the_busy_timeout_off_the_abort_deadline_is_the_clear_channel_case`).
    pub(crate) fn abort_s(&self, route: &Route) -> f64 {
        let hops = route.hops();
        let answer =
            self.response_wait(hops, self.max_burst_s).max(self.retry_wait(hops, route.caller, self.max_burst_s));
        let disc = self.modem.burst_seconds(0, 0) as f64;
        let backoff = RETRY_BACKOFF_S * Self::retry_spread(hops);
        let clear =
            self.max_burst_s + answer + MAX_DISC_TRIES as f64 * (backoff + disc + self.response_wait(hops, disc));
        let busy = self.busy_timeout_s(hops);
        let busy = if busy.is_finite() { busy } else { self.busy_floor_s(hops) };
        busy.max(clear)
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
}
