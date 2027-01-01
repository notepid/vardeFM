//! ABORT: the Disc exchange of an aborted session, its count and its deadline.

use super::*;

#[test]
fn abort_tells_the_peer() {
    let mut net = Net::new(7, 0.0, 0.0);
    net.connect(0, "LA1AAA", "LA2BBB-1", &[]);
    net.run_until(60.0, |n| n.nodes[0].node.link.is_connected() && n.nodes[1].node.link.is_connected());
    net.abort(0);
    assert!(net.nodes[0].events.last() == Some(&LinkEvent::Disconnected), "no DISCONNECTED at the ABORT");
    let t = net.run_until(10.0, |n| n.nodes[1].node.link.is_idle());
    assert!(t < 5.0);
    net.settle(60.0);
}

#[test]
fn abort_reaches_the_peer_through_a_digipeater() {
    let digis = ["LA3DDD"];
    let mut net = Net::chain(43, 0.0, &digis, LinkConfig::default());
    net.connect(A, "LA1AAA", "LA2BBB-1", &digis);
    net.run_until(120.0, |n| n.both_connected());
    let quiet = net.now + 20.0;
    net.run_until(30.0, |n| n.now >= quiet);
    net.abort(A);
    assert!(net.nodes[A].events.last() == Some(&LinkEvent::Disconnected), "no DISCONNECTED at the ABORT");
    // One Disc, repeated once: well before B would miss A by itself.
    let t = net.run_until(30.0, |n| n.nodes[n.b()].node.link.is_idle());
    assert!(t < 5.0, "took {t} s");
    net.settle(60.0);
}

fn overlaps(a: (f64, f64), b: (f64, f64)) -> bool {
    a.0 < b.1 && b.0 < a.1
}

/// ABORT while A owes B an answer: A has decoded B's burst, and its answer is due
/// `turnaround_s` later. The Disc goes in that slot, as the answer would have, and B
/// answers DiscAck and closes. A's host is told DISCONNECTED once, at the ABORT; a
/// second ABORT or a DISCONNECT then changes nothing.
fn abort_after_the_peers_burst(digis: &[&str], seed: u32) {
    let mut net = quiet_session(seed, digis);
    let b = net.b();
    net.write(b, &data(100, seed));
    // B's data reaches A (through the digipeaters' repeats). A now owes an answer.
    net.expect(120.0, heard(A, Kind::Data));
    let State::Connected(s) = &net.nodes[A].node.link.state else { panic!("via {digis:?}: A not connected") };
    let Phase::Respond { at: slot, initiated: false, .. } = s.phase else {
        panic!("via {digis:?}: A does not owe B an answer")
    };
    let t0 = net.now;
    net.abort(A);
    // In order: the host hears at once, and the Disc goes out as A's answer, in its slot.
    net.expect(1.0, aborted(A));
    // Host events are logged right after the call that caused them, so DISCONNECTED as
    // the very next event is the check that A's host was told by the ABORT itself.
    net.expect_next(1.0, host(A, LinkEvent::Disconnected));
    let disc = net.expect_next(1.0, keyed(A, Kind::Disc));
    assert!(matches!(disc, Event::Keyed { initiated: false, .. }), "via {digis:?}: the Disc was not A's answer");
    assert!(
        (disc.t() - slot).abs() <= 2.0 * DT,
        "via {digis:?}: Disc at {:.2}, A's answer slot at {slot:.2} (ABORT at {t0:.2})",
        disc.t()
    );
    let closed = net.expect(10.0, host(b, LinkEvent::Disconnected));
    assert!(closed.t() - t0 < 10.0, "via {digis:?}: B took {:.1} s to close", closed.t() - t0);
    // Settle, then count: a Disc after B has closed is one too many as well.
    let settled = net.now + 30.0;
    net.run_until(60.0, |n| n.now >= settled);
    let discs = sent_by(&net, A, Kind::Disc, t0).len();
    assert_eq!(discs, 1, "via {digis:?}: A sent {discs} Discs, but B answered the first");
    // A second ABORT and a DISCONNECT: no second DISCONNECTED, nothing sent.
    let t1 = net.now;
    net.abort(A);
    net.disconnect(A);
    net.run_until(30.0, |n| n.now >= t1 + 20.0);
    assert!(!net.sent.iter().any(|s| s.0 == A && s.1 >= t1), "via {digis:?}: A sent after a second ABORT");
    assert_eq!(disconnects(&net, A), 1, "via {digis:?}: A's host told DISCONNECTED twice");
    assert_eq!(disconnects(&net, b), 1, "via {digis:?}");
    assert!(!net.nodes[A].node.link.is_connected() && !net.nodes[b].node.link.is_connected());
}

#[test]
fn abort_after_the_peers_burst_sends_the_disc_in_our_answer_slot() {
    abort_after_the_peers_burst(&[], 201);
}

#[test]
fn abort_after_the_peers_burst_sends_the_disc_in_our_answer_slot_through_a_digipeater() {
    abort_after_the_peers_burst(&["LA3DDD"], 202);
}

/// ABORT just after A's own burst, while B is about to answer it (direct). The Disc
/// must not go into B's answer, or B, transmitting, never hears it and only drops the
/// session after its retries. It follows the answer in A's slot. If `lose_reply`, A
/// hears B's answer as a busy channel but cannot decode it: the Disc then goes once
/// the channel is clear and A's wait for the answer has run out.
fn abort_just_after_our_burst(seed: u32, lose_reply: bool) {
    let mut net = quiet_session(seed, &[]);
    let b = net.b();
    let turnaround = net.nodes[A].node.link.config().turnaround_s;
    net.write(A, &data(100, seed));
    net.run_until(60.0, |n| n.nodes[A].tx.is_some());
    net.run_until(60.0, |n| n.nodes[A].tx.is_none());
    if lose_reply {
        net.lose_next = Some((b, A));
    }
    let wait_until = match &net.nodes[A].node.link.state {
        State::Connected(s) => match s.phase {
            Phase::Wait { deadline, .. } => deadline,
            _ => panic!("A is not waiting for B's answer"),
        },
        _ => panic!("A is not connected"),
    };
    let t0 = net.now;
    net.abort(A);
    let what = if lose_reply { "lost answer" } else { "answer heard" };
    let b_closed = run_for(&mut net, 10.0, |n| n.has(b, &LinkEvent::Disconnected));
    let reply = *sent_by(&net, b, Kind::Data, t0).first().unwrap_or_else(|| panic!("{what}: B did not answer"));
    let discs = sent_by(&net, A, Kind::Disc, t0);
    assert!(!discs.is_empty(), "{what}: no Disc");
    for d in &discs {
        assert!(!overlaps(*d, reply), "{what}: Disc at {d:.2?} into B's answer at {reply:.2?}");
    }
    if lose_reply {
        assert!(discs[0].0 >= reply.1, "{what}: Disc at {:.2} before B's answer ended at {:.2}", discs[0].0, reply.1);
        assert!(
            discs[0].0 >= wait_until - DT,
            "{what}: Disc at {:.2}, before A's wait for the answer ran out at {wait_until:.2}",
            discs[0].0
        );
    } else {
        // B's answer reaches A 0.02 s after it ends (the fake channel's delay).
        let slot = reply.1 + 0.02 + turnaround;
        assert!(
            discs[0].0 >= slot - 2.0 * DT && discs[0].0 <= slot + 3.0 * DT,
            "{what}: Disc at {:.2}, A's answer slot at {slot:.2}",
            discs[0].0
        );
    }
    assert!(b_closed, "{what}: B still connected 10 s after A's ABORT");
    let settled = net.now + 30.0;
    net.run_until(60.0, |n| n.now >= settled);
    assert_eq!((disconnects(&net, A), disconnects(&net, b)), (1, 1), "{what}");
}

/// ABORT before A has finished sending. B stays on and answers the whole burst.
/// Even through a digipeater the Disc belongs in A's slot after that answer.
#[test]
fn abort_during_our_burst_waits_for_the_live_peers_answer() {
    for digis in [&[][..], &["LA3DDD"][..]] {
        for fraction in [0.0, 0.5, 0.9] {
            let mut net = quiet_session(205, digis);
            let b = net.b();
            net.write(A, &data(5000, 205));
            net.run_until(30.0, |n| n.nodes[A].tx.is_some());
            let tx = net.nodes[A].tx.as_ref().unwrap();
            assert_eq!(tx.2.header.kind, Kind::Data);
            let at = tx.0 + fraction * (tx.1 - tx.0);
            net.run_until(10.0, |n| n.now >= at);
            assert!(net.nodes[A].tx.is_some(), "ABORT must fall inside A's burst");
            let t0 = net.now;
            net.abort(A);

            // A also hears the digipeater repeat its own data before B replies.
            net.expect(30.0, keyed(b, Kind::Data));
            let reply = net.expect(30.0, heard(A, Kind::Data));
            net.settle(60.0);
            let case = format!("via {digis:?}, ABORT at {fraction}");
            let discs = sent_by(&net, A, Kind::Disc, t0);
            assert_eq!(discs.len(), 1, "{case}: Discs at {discs:.2?}");
            let slot = reply.t() + net.nodes[A].node.link.config().turnaround_s;
            assert!((discs[0].0 - slot).abs() <= 2.0 * DT, "{case}: Disc at {:.2}, slot at {slot:.2}", discs[0].0);
            for &(from, start, end, _) in &net.sent {
                if from == b && start >= t0 {
                    assert!(!overlaps(discs[0], (start, end)), "{case}: Disc overlaps B at {start:.2}");
                }
            }
            assert_eq!((disconnects(&net, A), disconnects(&net, b)), (1, 1), "{case}");
        }
    }
}

#[test]
fn abort_just_after_our_burst_waits_for_the_peers_answer() {
    abort_just_after_our_burst(203, false);
}

#[test]
fn abort_just_after_our_burst_whose_answer_is_lost_sends_the_disc_on_a_clear_channel() {
    abort_just_after_our_burst(204, true);
}

/// An ABORT whose Disc is never answered (B switched off) sends 4 Discs, spaced as
/// DISCONNECT's are: each waits `response_wait` for a DiscAck, then up to
/// RETRY_BACKOFF_S more. Then A sends nothing more, and its host hears DISCONNECTED
/// only the once.
#[test]
fn an_unanswered_abort_disc_is_sent_four_times() {
    let mut net = quiet_session(207, &[]);
    let b = net.b();
    net.nodes[b].dead = true;
    let t0 = net.now;
    net.abort(A);
    net.run_until(60.0, |n| n.now >= t0 + 40.0);
    let discs = sent_by(&net, A, Kind::Disc, t0);
    assert_eq!(discs.len(), 4, "A's Discs at {discs:.2?}");
    let link = &net.nodes[A].node.link;
    let disc_s = link.modem.burst_seconds(0, 0) as f64;
    let lo = disc_s + link.response_wait(0, disc_s);
    let hi = lo + RETRY_BACKOFF_S;
    for w in discs.windows(2) {
        let gap = w[1].0 - w[0].0;
        assert!(gap >= lo - DT && gap <= hi + 3.0 * DT, "Discs {gap:.2} s apart, want {lo:.2}..{hi:.2}: {discs:.2?}");
    }
    // DISCONNECT, for comparison, also sends its Disc 4 times.
    let by_disconnect = unanswered_bursts(&[], 207, A, Kind::Disc, |net, i| net.disconnect(i));
    assert_eq!(by_disconnect.len(), discs.len(), "DISCONNECT's Discs at {by_disconnect:.2?}");
    assert!(!net.sent.iter().any(|s| s.0 == A && s.1 > discs[3].1), "A sent after its last Disc");
    assert_eq!(disconnects(&net, A), 1);
}

/// `is_idle` means nothing in progress and nothing left to send. After ABORT the host
/// hears DISCONNECTED at once, but the link is not idle while its Disc is still to be
/// sent or repeated. It is idle once the Disc exchange ends (here, after all 4 Discs
/// went unanswered).
#[test]
fn is_idle_only_once_the_abort_disc_exchange_ends() {
    let mut net = quiet_session(343, &[]);
    let b = net.b();
    net.nodes[b].dead = true;
    let t0 = net.now;
    net.abort(A);
    assert!(net.nodes[A].events.last() == Some(&LinkEvent::Disconnected), "no DISCONNECTED at the ABORT");
    assert!(!net.nodes[A].node.link.is_idle(), "idle at the ABORT, with its Disc still to be sent");
    // After the first Disc, while A waits for its DiscAck.
    net.run_until(30.0, |n| n.now >= t0 + 1.5);
    assert_eq!(sent_by(&net, A, Kind::Disc, t0).len(), 1, "A's first Disc");
    assert!(!net.nodes[A].node.link.is_idle(), "idle with its Disc repeats still to come");
    net.run_until(60.0, |n| n.nodes[A].node.link.is_idle());
    assert!(matches!(net.nodes[A].node.link.state, State::Idle), "is_idle() before the abort ended");
    assert_eq!(sent_by(&net, A, Kind::Disc, t0).len(), 4, "idle before all 4 Discs went");
    assert_eq!(disconnects(&net, A), 1);
    net.settle(60.0);
}

/// ABORT on a channel jammed for longer than the busy timeout: the Disc gives way to the
/// carrier like any burst we start, and the abort ends at the busy timeout. No Disc
/// had gone, so A sends the one parting Disc a session dropped at the busy timeout
/// gets, once the carrier ends (within the busy timeout again), and B closes on it.
#[test]
fn a_jammed_channel_ends_the_abort_and_its_disc_follows_the_carrier() {
    let mut net = quiet_session(208, &[]);
    let b = net.b();
    let t0 = net.now;
    let timeout = net.nodes[A].node.link.busy_timeout_s(0);
    let end = t0 + timeout + 5.0;
    // B's carrier, from just before the ABORT: A hears the channel busy, B hears nothing.
    net.carrier(b, t0 - 0.2, end);
    net.abort(A);
    net.run_until(200.0, |n| n.now >= t0 + timeout - 1.0);
    assert!(matches!(net.nodes[A].node.link.state, State::Aborting(_)), "the abort ended before the busy timeout");
    net.run_until(200.0, |n| n.now >= t0 + timeout + 1.0);
    assert!(matches!(net.nodes[A].node.link.state, State::Idle), "the abort did not end at the busy timeout");
    net.run_until(200.0, |n| n.now >= end + 30.0);
    let discs = sent_by(&net, A, Kind::Disc, t0);
    let into: Vec<_> = discs.iter().filter(|d| d.0 < end).collect();
    assert!(into.is_empty(), "Disc into the carrier (until {end:.2}): {into:.2?}");
    assert_eq!(discs.len(), 1, "A sent no Disc, or more than one, after the carrier: {discs:.2?}");
    assert_eq!((disconnects(&net, A), disconnects(&net, b)), (1, 1));
}

/// A session through `digis` with `busy_timeout_s` infinite (the drop turned off), and
/// the deadline an ABORT of it would get with `busy_timeout_s` 0 instead: the
/// clear-channel case, as with it infinite.
fn session_with_the_busy_timeout_off(seed: u32, digis: &[&str]) -> (Net, f64) {
    let cfg = LinkConfig { busy_timeout_s: f64::INFINITY, ..LinkConfig::default() };
    let mut net = quiet_session_with(seed, digis, cfg);
    let link = &mut net.nodes[A].node.link;
    let State::Connected(s) = &link.state else { panic!("A is not connected") };
    let route = s.route.clone();
    link.cfg.busy_timeout_s = 0.0;
    let deadline = link.abort_s(&route);
    link.cfg.busy_timeout_s = f64::INFINITY;
    (net, deadline)
}

/// With the busy timeout turned off, ABORT on a jammed channel still ends, at the
/// deadline `busy_timeout_s` 0 gives, and the CONNECT waiting for it starts then. No
/// Disc goes into the carrier, and the parting Disc is dropped as the CONNECT starts:
/// when the carrier ends, the ConnectReq goes out, and no Disc, then or later.
#[test]
fn with_the_busy_timeout_off_a_jammed_abort_ends_and_the_waiting_connect_starts() {
    let (mut net, deadline) = session_with_the_busy_timeout_off(351, &[]);
    let b = net.b();
    let t0 = net.now;
    // Within the parting Disc's window (the deadline again), so only the CONNECT's start
    // can drop it.
    let end = t0 + deadline + 5.0;
    // B's carrier, from just before the ABORT: A hears the channel busy, B hears nothing.
    net.carrier(b, t0 - 0.2, end);
    net.abort(A);
    net.connect(A, "LA1AAA", "LA2BBB-1", &[]);
    net.run_until(200.0, |n| n.now >= t0 + deadline - 1.0);
    assert!(matches!(net.nodes[A].node.link.state, State::Aborting(_)), "the abort ended before its deadline");
    net.run_until(200.0, |n| n.now >= t0 + deadline + 1.0);
    assert!(
        matches!(net.nodes[A].node.link.state, State::Connecting { .. }),
        "the waiting CONNECT did not start at the abort's deadline ({deadline:.1} s after the ABORT)"
    );
    net.run_until(200.0, |n| n.now >= end + 10.0);
    let discs = sent_by(&net, A, Kind::Disc, t0);
    assert!(discs.is_empty(), "A's Discs at {discs:.2?}, carrier until {end:.2}");
    let reqs = sent_by(&net, A, Kind::ConnectReq, t0);
    assert!(
        !reqs.is_empty() && reqs[0].0 >= end,
        "A's ConnectReqs at {reqs:.2?}: none after the carrier (until {end:.2}), or one into it"
    );
    assert_eq!(disconnects(&net, A), 1);
}

/// With the busy timeout turned off, a jammed abort with no CONNECT waiting ends at its
/// deadline, and its parting Disc follows a carrier that ends within that deadline
/// again: once, and B closes on it.
#[test]
fn with_the_busy_timeout_off_the_parting_disc_follows_a_short_carrier() {
    let (mut net, deadline) = session_with_the_busy_timeout_off(352, &[]);
    let b = net.b();
    let t0 = net.now;
    let end = t0 + deadline + 5.0;
    net.carrier(b, t0 - 0.2, end);
    net.abort(A);
    net.run_until(200.0, |n| n.now >= t0 + deadline + 1.0);
    assert!(matches!(net.nodes[A].node.link.state, State::Idle), "the abort did not end at its deadline");
    net.run_until(200.0, |n| n.now >= end + 30.0);
    let discs = sent_by(&net, A, Kind::Disc, t0);
    assert!(discs.len() == 1 && discs[0].0 >= end, "A's Discs at {discs:.2?}, carrier until {end:.2}");
    assert_eq!((disconnects(&net, A), disconnects(&net, b)), (1, 1));
}

/// As above, but the carrier outlasts the parting Disc's window (the abort's deadline
/// again): the Disc is dropped, not sent whenever the channel next goes quiet, where it
/// could end a later session that got the same id.
#[test]
fn with_the_busy_timeout_off_the_parting_disc_expires() {
    let (mut net, deadline) = session_with_the_busy_timeout_off(353, &[]);
    let b = net.b();
    let t0 = net.now;
    let end = t0 + 2.0 * deadline + 5.0;
    net.carrier(b, t0 - 0.2, end);
    net.abort(A);
    net.run_until(300.0, |n| n.now >= end + 30.0);
    let discs = sent_by(&net, A, Kind::Disc, t0);
    assert!(discs.is_empty(), "A's Discs at {discs:.2?}, carrier until {end:.2}");
    assert!(matches!(net.nodes[A].node.link.state, State::Idle));
    assert_eq!(disconnects(&net, A), 1);
}

/// Every Disc of an abort counts toward the 4, the ones sent in an answer slot too.
/// Here B never hears A, so it keeps retrying its data, and A answers each retry it
/// decodes: still 4 Discs at most, then the abort ends.
#[test]
fn abort_discs_in_answer_slots_count_toward_the_four() {
    let mut net = quiet_session(304, &[]);
    let b = net.b();
    net.set_hears(|to, from| to != from && !(to == b && from == A));
    net.write(b, &data(100, 304));
    // A hears B's burst: a Disc on a clear channel now would go into it.
    net.run_until(30.0, |n| n.nodes[b].tx.is_some() && n.busy(A));
    let t0 = net.now;
    net.abort(A);
    net.run_until(120.0, |n| n.now >= t0 + 90.0);
    let discs = sent_by(&net, A, Kind::Disc, t0);
    let b_bursts = sent_by(&net, b, Kind::Data, t0).len();
    assert!(b_bursts > 4, "B sent only {b_bursts} bursts: the test needs more than 4");
    assert_eq!(discs.len(), 4, "A's Discs at {discs:.2?}, answering {b_bursts} bursts of B");
    assert!(matches!(net.nodes[A].node.link.state, State::Idle), "the abort did not end after 4 Discs");
}

/// ABORT during a DISCONNECT keeps the Discs DISCONNECT has already sent, including
/// one on the air at the ABORT: never more than 4 in all. B is switched off.
#[test]
fn abort_during_a_disconnect_sends_no_more_than_four_discs_in_all() {
    let mut net = quiet_session(305, &[]);
    let b = net.b();
    net.nodes[b].dead = true;
    let t0 = net.now;
    net.disconnect(A);
    // ABORT while DISCONNECT's second Disc is on the air.
    net.run_until(30.0, |n| sent_by(n, A, Kind::Disc, t0).len() == 2 && n.nodes[A].tx.is_some());
    net.abort(A);
    net.run_until(60.0, |n| n.now >= t0 + 50.0);
    let discs = sent_by(&net, A, Kind::Disc, t0);
    assert_eq!(discs.len(), 4, "Discs of DISCONNECT and then ABORT at {discs:.2?}");
    assert_eq!(disconnects(&net, A), 1);
}

/// ABORT while a burst we started waits out its random start (`Respond` with
/// `initiated`): the Disc goes at that time, not at once, so it keeps the spread that
/// stops two ends from starting together.
#[test]
fn abort_keeps_the_start_time_of_a_burst_we_were_about_to_start() {
    let mut net = quiet_session(306, &[]);
    net.write(A, &data(100, 306));
    let starting = |n: &Net| {
        matches!(&n.nodes[A].node.link.state,
            State::Connected(s) if matches!(s.phase, Phase::Respond { initiated: true, .. }))
    };
    net.run_until(30.0, starting);
    let State::Connected(s) = &net.nodes[A].node.link.state else { unreachable!() };
    let Phase::Respond { at, .. } = s.phase else { unreachable!() };
    let t0 = net.now;
    assert!(at - t0 > 3.0 * DT, "start at {at:.2}, too close to {t0:.2} for the test");
    net.abort(A);
    net.run_until(30.0, |n| !sent_by(n, A, Kind::Disc, t0).is_empty());
    let disc = sent_by(&net, A, Kind::Disc, t0)[0];
    assert!((disc.0 - at).abs() <= 2.0 * DT, "Disc at {:.2}, the burst was due at {at:.2} (ABORT at {t0:.2})", disc.0);
}

/// After ABORT, the peer's data is not acknowledged: the Disc's ack offset is what had
/// reached the host before the ABORT, and its bitmap is empty, so the peer does not
/// count as delivered data we threw away. Nor does `bytes_delivered`. B's data burst is
/// on the air at the ABORT, and A answers it with the Disc.
#[test]
fn abort_disc_acks_only_what_was_acked_before_the_abort() {
    let mut net = quiet_session(307, &[]);
    let b = net.b();
    net.write(b, &data(100, 307));
    // A hears B's burst: a Disc on a clear channel now would go into it.
    net.run_until(30.0, |n| n.nodes[b].tx.is_some() && n.busy(A));
    let State::Connected(s) = &net.nodes[A].node.link.state else { panic!("A is not connected") };
    let acked = ((s.rx_next % OFFSET_MOD) as u32, s.ack_burst);
    let delivered = net.nodes[A].node.link.stats.bytes_delivered;
    let t0 = net.now;
    net.abort(A);
    net.run_until(30.0, |n| n.has(b, &LinkEvent::Disconnected));
    let (_, at, h) = *net
        .sent_headers
        .iter()
        .find(|&&(from, at, h)| from == A && at >= t0 && h.kind == Kind::Disc)
        .expect("A sent no Disc");
    let on_air = net
        .sent
        .iter()
        .any(|&(from, start, end, k)| from == b && k == Kind::Data && start <= t0 && end > t0 && end < at);
    assert!(on_air, "B's data was not on the air at the ABORT, ending before the Disc");
    assert_eq!((h.ack_offset, h.ack_burst), acked, "the Disc acks data received after the ABORT");
    assert_eq!(h.bitmap, 0, "the Disc's bitmap acks data received after the ABORT");
    assert_eq!(net.nodes[A].node.link.stats.bytes_delivered, delivered, "data after the ABORT counted as delivered");
}

/// ABORT while A's DiscAck to B's Disc is due: the DiscAck goes, not a Disc, and that
/// ends the abort. Both ends close, A's host hears DISCONNECTED once.
#[test]
fn abort_while_a_disc_ack_is_due_sends_the_disc_ack() {
    let mut net = quiet_session(308, &[]);
    let b = net.b();
    net.disconnect(b);
    let acking = |n: &Net| {
        matches!(&n.nodes[A].node.link.state,
            State::Connected(s) if matches!(s.phase, Phase::Respond { kind: Kind::DiscAck, .. }))
    };
    net.run_until(30.0, acking);
    let t0 = net.now;
    net.abort(A);
    net.run_until(30.0, |n| n.has(b, &LinkEvent::Disconnected));
    let settled = net.now + 20.0;
    net.run_until(30.0, |n| n.now >= settled);
    assert_eq!(sent_by(&net, A, Kind::DiscAck, t0).len(), 1, "A's DiscAck");
    assert!(sent_by(&net, A, Kind::Disc, t0).is_empty(), "A sent a Disc after the peer's");
    assert!(matches!(net.nodes[A].node.link.state, State::Idle));
    assert_eq!((disconnects(&net, A), disconnects(&net, b)), (1, 1));
}

/// ABORT on the called station while its ConnectAck is due: we have never answered,
/// so the caller has never heard us. The session ends at once, with no ConnectAck and
/// no Disc, and the host hears DISCONNECTED once for it. B stops listening, so the
/// caller's retries are not taken as a new call.
#[test]
fn abort_before_our_connect_ack_ends_at_once_without_a_disc() {
    let mut net = Net::chain(309, 0.0, &[], LinkConfig::default());
    let b = net.b();
    net.connect(A, "LA1AAA", "LA2BBB-1", &[]);
    let acking = |n: &Net| {
        matches!(&n.nodes[b].node.link.state,
            State::Connected(s) if matches!(s.phase, Phase::Respond { kind: Kind::ConnectAck, .. }))
    };
    net.run_until(30.0, acking);
    let t0 = net.now;
    let ev0 = net.nodes[b].events.len();
    net.abort(b);
    net.nodes[b].node.link.set_listen(false);
    assert!(matches!(net.nodes[b].node.link.state, State::Idle), "the abort did not end at once");
    // Until the caller's attempts are over.
    net.run_until(120.0, |n| n.nodes[A].node.link.is_idle());
    assert!(sent_by(&net, b, Kind::ConnectAck, t0).is_empty(), "B sent its ConnectAck after ABORT");
    let discs = sent_by(&net, b, Kind::Disc, t0);
    assert!(discs.is_empty(), "B's Discs at {discs:.2?}, but the caller never heard B");
    let told = net.nodes[b].events[ev0..].iter().filter(|e| **e == LinkEvent::Disconnected).count();
    assert_eq!(told, 1, "B's host told DISCONNECTED {told} times");
    net.settle(60.0);
}

/// ABORT on the called station just after its ConnectAck went out: the caller may have
/// heard it, so the usual Disc rules apply. The Disc goes on the clear channel, the
/// caller (now connected) answers DiscAck, and both ends close.
#[test]
fn abort_after_our_connect_ack_sends_the_disc() {
    let mut net = Net::chain(311, 0.0, &[], LinkConfig::default());
    let b = net.b();
    net.connect(A, "LA1AAA", "LA2BBB-1", &[]);
    net.run_until(30.0, |n| !sent_by(n, b, Kind::ConnectAck, 0.0).is_empty() && n.nodes[b].tx.is_none());
    let t0 = net.now;
    net.abort(b);
    net.run_until(30.0, |n| n.has(A, &LinkEvent::Disconnected));
    let discs = sent_by(&net, b, Kind::Disc, t0);
    assert_eq!(discs.len(), 1, "B's Discs at {discs:.2?}");
    assert_eq!(sent_by(&net, A, Kind::DiscAck, t0).len(), 1, "A's DiscAck");
    let settled = net.now + 20.0;
    net.run_until(30.0, |n| n.now >= settled);
    assert!(matches!(net.nodes[b].node.link.state, State::Idle), "B's abort did not end");
    assert_eq!((disconnects(&net, A), disconnects(&net, b)), (1, 1));
}

/// The peer's own Disc while A's Disc is repeated (B cannot hear A): A answers it with
/// a DiscAck in its slot, and that ends the abort: no Disc after it.
#[test]
fn the_peers_disc_while_aborting_is_answered_and_ends_the_abort() {
    let mut net = quiet_session(310, &[]);
    let b = net.b();
    net.set_hears(|to, from| to != from && !(to == b && from == A));
    let t0 = net.now;
    net.abort(A);
    net.run_until(30.0, |n| !sent_by(n, A, Kind::Disc, t0).is_empty() && n.nodes[A].tx.is_none());
    net.disconnect(b);
    net.run_until(60.0, |n| !sent_by(n, A, Kind::DiscAck, t0).is_empty());
    let turnaround = net.nodes[A].node.link.config().turnaround_s;
    let peer_disc = *sent_by(&net, b, Kind::Disc, t0).last().expect("B sent no Disc");
    let ack = sent_by(&net, A, Kind::DiscAck, t0)[0];
    let slot = peer_disc.1 + 0.02 + turnaround;
    assert!(ack.0 >= slot - 2.0 * DT && ack.0 <= slot + 3.0 * DT, "DiscAck at {:.2}, slot at {slot:.2}", ack.0);
    let t = net.now;
    net.run_until(60.0, |n| n.now >= t + 40.0);
    let late: Vec<_> = sent_by(&net, A, Kind::Disc, ack.1);
    assert!(late.is_empty(), "A's Discs after its DiscAck: {late:.2?}");
    assert!(matches!(net.nodes[A].node.link.state, State::Idle));
    assert_eq!(disconnects(&net, A), 1);
}

/// The abort ends at the session's busy timeout at the latest, counted from the ABORT:
/// Discs that go out in short gaps of a jammed channel do not restart it. B is switched
/// off, and the carrier drops for 1 s every 20 s.
#[test]
fn the_abort_ends_at_the_busy_timeout_though_discs_go_out_in_gaps() {
    let mut net = quiet_session(323, &[]);
    let b = net.b();
    net.nodes[b].dead = true;
    let t0 = net.now;
    for k in 0..10 {
        let start = t0 - 0.2 + 20.0 * k as f64;
        net.carrier(b, start, start + 19.0);
    }
    let timeout = net.nodes[A].node.link.busy_timeout_s(0);
    net.abort(A);
    net.run_until(300.0, |n| n.now >= t0 + 150.0);
    let discs = sent_by(&net, A, Kind::Disc, t0);
    assert!(!discs.is_empty(), "no Disc went out in the gaps");
    let late: Vec<_> = discs.iter().filter(|d| d.0 > t0 + timeout + DT).collect();
    assert!(late.is_empty(), "Discs after the busy timeout ({timeout:.0} s from the ABORT at {t0:.2}): {late:.2?}");
    assert!(matches!(net.nodes[A].node.link.state, State::Idle));
    assert_eq!(disconnects(&net, A), 1);
}

/// The abort ends at the busy timeout on a jammed channel after its first Disc went out:
/// no parting Disc follows the carrier, since the peer has had one. B cannot hear A.
#[test]
fn a_jammed_channel_after_the_first_abort_disc_sends_no_parting_disc() {
    let mut net = quiet_session(324, &[]);
    let b = net.b();
    net.set_hears(|to, from| to != from && !(to == b && from == A));
    let t0 = net.now;
    net.abort(A);
    net.run_until(30.0, |n| !sent_by(n, A, Kind::Disc, t0).is_empty() && n.nodes[A].tx.is_none());
    let start = net.now;
    let end = t0 + net.nodes[A].node.link.busy_timeout_s(0) + 5.0;
    net.carrier(b, start, end);
    net.run_until(200.0, |n| n.now >= end + 30.0);
    let discs = sent_by(&net, A, Kind::Disc, t0);
    assert_eq!(discs.len(), 1, "A's Discs at {discs:.2?}, carrier from {start:.2} to {end:.2}");
    assert!(matches!(net.nodes[A].node.link.state, State::Idle));
    assert_eq!(disconnects(&net, A), 1);
}

/// The Disc's ack bitmap is empty after ABORT, even right after the peer's data burst
/// that set it: the peer must not take any data past the ack offset (held out of order,
/// then thrown away) as delivered. The ack offset (what reached the host) and the burst
/// stay as they were.
#[test]
fn the_abort_disc_carries_an_empty_bitmap() {
    let mut net = quiet_session(325, &[]);
    let b = net.b();
    net.write(b, &data(100, 325));
    let got = |n: &Net| matches!(&n.nodes[A].node.link.state, State::Connected(s) if s.ack_bitmap != 0);
    net.run_until(30.0, got);
    let State::Connected(s) = &net.nodes[A].node.link.state else { unreachable!() };
    let before = ((s.rx_next % OFFSET_MOD) as u32, s.ack_burst);
    let t0 = net.now;
    net.abort(A);
    net.run_until(30.0, |n| n.has(b, &LinkEvent::Disconnected));
    let (_, _, h) = *net
        .sent_headers
        .iter()
        .find(|&&(from, at, h)| from == A && at >= t0 && h.kind == Kind::Disc)
        .expect("A sent no Disc");
    assert_eq!(h.bitmap, 0, "the Disc acks the data burst A had just decoded");
    assert_eq!((h.ack_offset, h.ack_burst), before, "the Disc's ack offset or burst changed");
}

/// With the smallest busy timeout (0: the route's floor, about 6.8 s direct), an ABORT
/// on a clear channel still sends all 4 Discs, and the abort then ends. B is switched
/// off. The 4th Disc starts about 5.6 s after the ABORT, before the floor, so this does
/// not show that the deadline is above the floor: the long-burst test below does.
#[test]
fn abort_with_the_smallest_busy_timeout_still_sends_four_discs() {
    let mut net = quiet_session_with(330, &[], LinkConfig { busy_timeout_s: 0.0, ..LinkConfig::default() });
    let b = net.b();
    net.nodes[b].dead = true;
    let floor = net.nodes[A].node.link.busy_timeout_s(0);
    let t0 = net.now;
    net.abort(A);
    net.run_until(60.0, |n| n.now >= t0 + 40.0);
    let discs = sent_by(&net, A, Kind::Disc, t0);
    assert_eq!(discs.len(), 4, "A's Discs at {discs:.2?} (ABORT at {t0:.2}, busy timeout {floor:.2} s)");
    assert!(matches!(net.nodes[A].node.link.state, State::Idle), "the abort did not end");
    assert_eq!(disconnects(&net, A), 1);
}

/// As above, with the ABORT just as a long data burst of ours starts: the Disc waits
/// for the rest of it and for its answer, and the 4 Discs still all go. They run past
/// the busy timeout (the floor), so they all go only because the abort's deadline is
/// the clear-channel case, which is longer.
#[test]
fn abort_at_the_start_of_a_long_burst_still_sends_four_discs() {
    let mut net = quiet_session_with(331, &[], LinkConfig { busy_timeout_s: 0.0, ..LinkConfig::default() });
    let b = net.b();
    net.nodes[b].dead = true;
    net.write(A, &data(5000, 331));
    net.run_until(30.0, |n| n.nodes[A].tx.is_some());
    let t0 = net.now;
    let burst = *net.sent.iter().rfind(|&&(from, ..)| from == A).unwrap();
    net.abort(A);
    net.run_until(60.0, |n| n.now >= t0 + 40.0);
    let discs = sent_by(&net, A, Kind::Disc, t0);
    assert_eq!(discs.len(), 4, "A's Discs at {discs:.2?}, after its burst {burst:.2?} (ABORT at {t0:.2})");
    let floor = net.nodes[A].node.link.busy_timeout_s(0);
    assert!(
        discs[3].0 > t0 + floor,
        "the last Disc starts {:.2} s after the ABORT, within the floor ({floor:.2} s): this no longer tests \
         that the deadline is above the floor",
        discs[3].0 - t0
    );
    assert_eq!(disconnects(&net, A), 1);
}

/// A busy channel holds A's data back for most of the busy timeout, then A ABORTs: the
/// abort's deadline runs from the ABORT, so the busy time before it does not count. The
/// channel clears after the busy timeout from the data, and all 4 Discs go. B is
/// switched off.
#[test]
fn a_busy_timer_running_before_abort_does_not_shorten_it() {
    let mut net = quiet_session(333, &[]);
    let b = net.b();
    net.nodes[b].dead = true;
    let timeout = net.nodes[A].node.link.busy_timeout_s(0);
    let start = net.now;
    let end = start + timeout + 2.0;
    net.carrier(b, start - 0.2, end);
    net.write(A, &data(100, 333));
    net.run_until(120.0, |n| n.now >= start + timeout - 10.0);
    assert!(sent_by(&net, A, Kind::Data, start).is_empty(), "A's data went out into the carrier");
    let t0 = net.now;
    net.abort(A);
    net.run_until(120.0, |n| n.now >= end + 30.0);
    let discs = sent_by(&net, A, Kind::Disc, t0);
    assert_eq!(
        discs.len(),
        4,
        "A's Discs at {discs:.2?} (data held back from {start:.2}, ABORT at {t0:.2}, carrier until {end:.2})"
    );
    assert!(discs[0].0 >= end, "Disc into the carrier");
    assert_eq!(disconnects(&net, A), 1);
}

/// ABORT on a clear channel with host data still queued: the Disc goes at once, not
/// after the DISCONNECT grace and not after a Data burst's random start delay (0.05 s
/// and more, the `Phase::Idle` branch of `poll`). The bound is that 0.05 s rather than a
/// turnaround: a Disc held back as Data would be has a random delay, and often starts
/// within a turnaround anyway. No Data goes out after the ABORT. B is switched off.
#[test]
fn the_abort_disc_goes_at_once_even_with_data_queued() {
    for (digis, seed) in
        [(&[][..], 360), (&[][..], 361), (&[][..], 362), (&["LA3DDD"][..], 363), (&["LA3DDD"][..], 364)]
    {
        let mut net = quiet_session(seed, digis);
        let b = net.b();
        net.nodes[b].dead = true;
        let t0 = net.now;
        net.write(A, &data(300, seed));
        net.abort(A);
        net.run_until(30.0, |n| !sent_by(n, A, Kind::Disc, t0).is_empty());
        let discs = sent_by(&net, A, Kind::Disc, t0);
        assert!(
            discs.first().is_some_and(|d| d.0 < t0 + 0.05),
            "via {digis:?}: A's first Disc at {:.2?}, ABORT at {t0:.2}",
            discs.first()
        );
        let sent = sent_by(&net, A, Kind::Data, t0);
        assert!(sent.is_empty(), "via {digis:?}: A sent Data after the ABORT: {sent:.2?}");
    }
}
