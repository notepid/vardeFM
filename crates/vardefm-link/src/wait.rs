//! Waits the link chooses before a burst of its own, reported for the log.

use super::Link;
use std::collections::VecDeque;
use std::fmt;

/// Most waits kept for `Link::take_waits`; older ones are dropped. Not every caller
/// drains them.
const MAX_WAITS: usize = 256;

/// The link decided to hold back its next burst of its own. Only for the log: nothing
/// reads these back, and the host protocol does not carry them. See [`Link::take_waits`].
#[derive(Clone, Debug, PartialEq)]
pub struct Wait {
    /// When the wait was decided, on the caller's clock.
    pub at_s: f64,
    /// Planned length, s. A wait for the peer ends sooner if the peer's burst comes in.
    /// `None` for [`WaitReason::Busy`], which lasts until the channel is clear.
    pub wait_s: Option<f64>,
    pub reason: WaitReason,
}

/// Why the link waits. Not reported: the turnaround before every answer
/// (`LinkConfig::turnaround_s`) and the short random wait before a burst started on a
/// quiet channel, both short and before nearly every burst; and a closed session's
/// last Disc held back by a busy channel, as no session is left to report it for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WaitReason {
    /// The caller, after the ConnectAck: the called station may speak first.
    PeerFirst,
    /// After a burst that needs an answer: retry if none comes, or give up after the
    /// last retry.
    Answer,
    /// After a burst that needs no answer: the peer may speak.
    PeerTurn,
    /// After a connect request: send it again if no ConnectAck comes, or give up after
    /// the last attempt.
    ConnectRetry,
    /// After our ConnectAck on a routed session: every digipeater repeats it first.
    DigiEcho,
    /// Random back-off before a retry, plus `slots` retry slots on a direct session
    /// (see `Link::direct_retry_slots`).
    Backoff { slots: u32 },
    /// A burst that is due is put off because the channel is busy. Not while the busy
    /// channel may still be the peer's burst we wait for: a wait covers only that
    /// burst's start. Not when the link gives up instead of sending.
    Busy,
}

impl fmt::Display for WaitReason {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            Self::PeerFirst => f.write_str("let the called station speak first"),
            Self::Answer => f.write_str("answer, else retry or give up"),
            Self::PeerTurn => f.write_str("peer's turn"),
            Self::ConnectRetry => f.write_str("ConnectAck, else connect again or give up"),
            Self::DigiEcho => f.write_str("digipeaters repeat the ConnectAck"),
            Self::Backoff { slots: 0 } => f.write_str("retry back-off"),
            Self::Backoff { slots: 1 } => f.write_str("retry back-off, 1 slot"),
            Self::Backoff { slots } => write!(f, "retry back-off, {slots} slots"),
            Self::Busy => f.write_str("channel busy"),
        }
    }
}

/// `wait  1.20 s: answer, else retry or give up`, or `wait until clear: channel busy`.
impl fmt::Display for Wait {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self.wait_s {
            Some(s) => write!(f, "wait {s:5.2} s: {}", self.reason),
            None => write!(f, "wait until clear: {}", self.reason),
        }
    }
}

/// The waits not yet taken, at most `MAX_WAITS`.
#[derive(Debug, Default)]
pub(crate) struct Waits(VecDeque<Wait>);

impl Waits {
    pub(crate) fn push(&mut self, wait: Wait) {
        if self.0.len() == MAX_WAITS {
            self.0.pop_front();
        }
        self.0.push_back(wait);
    }
}

impl Link {
    /// The waits decided since the last call, oldest first. Only the latest `MAX_WAITS`
    /// are kept: a caller that wants them all drains them often.
    pub fn take_waits(&mut self) -> Vec<Wait> {
        std::mem::take(&mut self.waits.0).into()
    }
}
