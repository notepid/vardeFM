//! ABORT: the Discs of an aborted session, and the answers to its later bursts.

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
        let slot = reply.1 + AIR_DELAY_S + turnaround;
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

#[test]
fn abort_just_after_our_burst_waits_for_the_peers_answer() {
    abort_just_after_our_burst(203, false);
}

#[test]
fn abort_just_after_our_burst_whose_answer_is_lost_sends_the_disc_on_a_clear_channel() {
    abort_just_after_our_burst(204, true);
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

/// A carrier from the end of the abort's first Disc until past the busy timeout: the
/// second Disc is dropped, and does not go after the carrier. B cannot hear A.
#[test]
fn a_channel_jammed_after_the_first_abort_disc_drops_the_second() {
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

/// An ABORT whose Disc is never answered (B switched off) sends it twice and nothing
/// more, and A's host hears DISCONNECTED only the once. DISCONNECT, by contrast, sends
/// its Disc 4 times.
#[test]
fn an_unanswered_abort_sends_two_discs() {
    let mut net = quiet_session(207, &[]);
    let b = net.b();
    net.nodes[b].dead = true;
    let t0 = net.now;
    net.abort(A);
    net.run_until(60.0, |n| n.now >= t0 + 40.0);
    let discs = sent_by(&net, A, Kind::Disc, t0);
    assert_eq!(discs.len(), 2, "A's Discs at {discs:.2?}");
    assert!(!net.sent.iter().any(|s| s.0 == A && s.1 > discs[1].1), "A sent after its Discs");
    assert!(net.nodes[A].node.link.is_idle());
    assert_eq!(disconnects(&net, A), 1);
}

/// `is_idle` means nothing in progress and nothing left to send. After ABORT the host
/// hears DISCONNECTED at once, but the link is not idle while a Disc is still to be
/// sent. Once both have gone, it is.
#[test]
fn is_idle_once_the_abort_discs_have_gone() {
    let mut net = quiet_session(343, &[]);
    let b = net.b();
    net.nodes[b].dead = true;
    let t0 = net.now;
    net.abort(A);
    assert!(net.nodes[A].events.last() == Some(&LinkEvent::Disconnected), "no DISCONNECTED at the ABORT");
    assert!(!net.nodes[A].node.link.is_idle(), "idle at the ABORT, with its Disc still to be sent");
    net.run_until(30.0, |n| !sent_by(n, A, Kind::Disc, t0).is_empty() && n.nodes[A].tx.is_none());
    assert!(!net.nodes[A].node.link.is_idle(), "idle after the first Disc, with the second still to be sent");
    net.run_until(30.0, |n| sent_by(n, A, Kind::Disc, t0).len() == 2 && n.nodes[A].tx.is_none());
    assert!(net.nodes[A].node.link.is_idle(), "not idle once the Discs have gone");
    assert_eq!(disconnects(&net, A), 1);
}

/// ABORT while a busy channel puts off the end of a wait for the peer's answer: the busy
/// channel may be that answer, not decoded yet when the channel clears, so the Disc still
/// waits out `BUSY_RECHECK_S`. The same for a ConnectReq's answer.
#[test]
fn the_abort_keeps_the_recheck_after_a_busy_channel() {
    for connecting in [false, true] {
        let mut net = if connecting { Net::new(344, 0.0, 0.0) } else { quiet_session(344, &[]) };
        net.nodes[1].dead = true;
        let t0 = net.now;
        if connecting {
            net.connect(A, "LA1AAA", "LA2BBB-1", &[]);
        } else {
            net.write(A, &data(100, 344));
        }
        net.run_until(30.0, |n| n.sent.iter().any(|s| s.0 == A && s.1 >= t0) && n.nodes[A].tx.is_none());
        // Busy from inside the answer wait to well past its end.
        net.carrier(1, net.now, net.now + 5.0);
        pass(&mut net, 1.0);
        net.run_until(10.0, |n| !n.busy(A));
        let clear = net.now;
        net.abort(A);
        net.connect(A, "LA1AAA", "LA2BBB-1", &[]);
        net.run_until(5.0, |n| !sent_since(n, clear).is_empty());
        let kind = if connecting { Kind::ConnectReq } else { Kind::Disc };
        assert_eq!(sent_since(&net, clear)[0].0, kind);
        let after = net.now - clear;
        // The last busy poll was one step before `clear`.
        assert!(
            after > BUSY_RECHECK_S - 2.0 * DT && after < BUSY_RECHECK_S + 2.0 * DT,
            "connecting {connecting}: {kind:?} {after:.2} s after the channel cleared"
        );
    }
}

/// ABORT on a jammed channel: the Disc gives way to the carrier like any burst we start,
/// and goes once it ends, within the busy timeout. B closes on it.
#[test]
fn the_abort_disc_waits_out_a_carrier() {
    let mut net = quiet_session(208, &[]);
    let b = net.b();
    let t0 = net.now;
    let end = t0 + net.nodes[A].node.link.busy_timeout_s(0) - 5.0;
    // B's carrier, from just before the ABORT: A hears the channel busy, B hears nothing.
    net.carrier(b, t0 - 0.2, end);
    net.abort(A);
    net.run_until(200.0, |n| n.now >= end + 30.0);
    let discs = sent_by(&net, A, Kind::Disc, t0);
    assert!(discs.len() == 1 && discs[0].0 >= end, "A's Discs at {discs:.2?}, carrier until {end:.2}");
    assert_eq!((disconnects(&net, A), disconnects(&net, b)), (1, 1));
}

/// As above, but the carrier outlasts the busy timeout: the Disc is dropped then, as the
/// own Disc of a session the busy timeout drops is, and the link is idle. It is not
/// sent whenever the channel next goes quiet. With the busy timeout turned off, the
/// route's floor stands in for it. B is switched off, so it sends nothing A would
/// answer.
#[test]
fn the_abort_disc_is_dropped_at_the_busy_timeout() {
    for (seed, busy_timeout_s) in [(353, LinkConfig::default().busy_timeout_s), (354, f64::INFINITY)] {
        let mut net = quiet_session_with(seed, &[], LinkConfig { busy_timeout_s, ..LinkConfig::default() });
        let b = net.b();
        net.nodes[b].dead = true;
        let link = &net.nodes[A].node.link;
        let limit = if busy_timeout_s.is_finite() { link.busy_timeout_s(0) } else { link.busy_floor_s(0) };
        let t0 = net.now;
        let end = t0 + limit + 10.0;
        net.carrier(b, t0 - 0.2, end);
        net.abort(A);
        net.run_until(limit + 10.0, |n| n.now >= t0 + limit - 1.0);
        assert!(!net.nodes[A].node.link.is_idle(), "busy timeout {busy_timeout_s}: the Disc went before {limit:.1} s");
        net.run_until(10.0, |n| n.now >= t0 + limit + 1.0);
        assert!(net.nodes[A].node.link.is_idle(), "busy timeout {busy_timeout_s}: the Disc kept after {limit:.1} s");
        net.run_until(60.0, |n| n.now >= end + 30.0);
        let discs = sent_by(&net, A, Kind::Disc, t0);
        assert!(discs.is_empty(), "busy timeout {busy_timeout_s}: A's Discs at {discs:.2?}, carrier until {end:.2}");
        assert_eq!(disconnects(&net, A), 1);
    }
}

/// After ABORT, every burst of the aborted session that A decodes gets a Disc, in A's
/// answer slot. Here B never hears A, so it keeps retrying its data until it gives up,
/// and A answers each retry; it sends nothing else.
#[test]
fn every_burst_of_the_aborted_session_is_answered_with_a_disc() {
    let mut net = quiet_session(304, &[]);
    let b = net.b();
    net.set_hears(|to, from| to != from && !(to == b && from == A));
    net.write(b, &data(100, 304));
    // A hears B's burst: a Disc on a clear channel now would go into it.
    net.run_until(30.0, |n| n.nodes[b].tx.is_some() && n.busy(A));
    let t0 = net.now;
    net.abort(A);
    net.run_until(200.0, |n| disconnects(n, b) > 0);
    let settled = net.now + 10.0;
    net.run_until(30.0, |n| n.now >= settled);
    let turnaround = net.nodes[A].node.link.config().turnaround_s;
    let b_bursts: Vec<(f64, f64)> = net.sent.iter().filter(|s| s.0 == b && s.2 > t0).map(|s| (s.1, s.2)).collect();
    let discs = sent_by(&net, A, Kind::Disc, t0);
    assert!(b_bursts.len() > 4, "B sent only {} bursts: the test needs more", b_bursts.len());
    assert_eq!(discs.len(), b_bursts.len(), "A's Discs at {discs:.2?}, B's bursts at {b_bursts:.2?}");
    for (d, bb) in discs.iter().zip(&b_bursts) {
        let slot = bb.1 + AIR_DELAY_S + turnaround;
        assert!(d.0 >= slot - 2.0 * DT && d.0 <= slot + 3.0 * DT, "Disc at {d:.2?}, slot at {slot:.2}");
    }
    let other: Vec<_> = net.sent.iter().filter(|s| s.0 == A && s.1 >= t0 && s.3 != Kind::Disc).collect();
    assert!(other.is_empty(), "A sent {other:.2?}");
    assert!(net.nodes[A].node.link.is_idle());
}

/// ABORT during a DISCONNECT, while its second Disc is on the air: the peer has had a
/// Disc already, so no more go. B is switched off.
#[test]
fn abort_during_a_disconnect_sends_no_more_discs() {
    let mut net = quiet_session(305, &[]);
    let b = net.b();
    net.nodes[b].dead = true;
    let t0 = net.now;
    net.disconnect(A);
    net.run_until(30.0, |n| sent_by(n, A, Kind::Disc, t0).len() == 2 && n.nodes[A].tx.is_some());
    net.abort(A);
    net.run_until(60.0, |n| n.now >= t0 + 50.0);
    let discs = sent_by(&net, A, Kind::Disc, t0);
    assert_eq!(discs.len(), 2, "Discs of DISCONNECT and then ABORT at {discs:.2?}");
    assert!(net.nodes[A].node.link.is_idle());
    assert_eq!(disconnects(&net, A), 1);
}

/// ABORT during a DISCONNECT, between its first Disc's answer wait and the retry: the
/// peer has had a Disc already, so the retry that was due does not go either. B is
/// switched off.
#[test]
fn abort_before_a_disconnect_retry_sends_no_more_discs() {
    let mut net = quiet_session(305, &[]);
    let b = net.b();
    net.nodes[b].dead = true;
    let t0 = net.now;
    net.disconnect(A);
    let retry_due = |n: &Net| {
        matches!(&n.nodes[A].node.link.state,
            State::Connected(s) if s.disc_tries > 0
                && matches!(s.phase, Phase::Respond { kind: Kind::Disc, initiated: true, .. }))
    };
    assert!(run_for(&mut net, 30.0, retry_due), "A never had a Disc retry due");
    assert_eq!(sent_by(&net, A, Kind::Disc, t0).len(), 1);
    net.abort(A);
    net.run_until(60.0, |n| n.now >= t0 + 50.0);
    let discs = sent_by(&net, A, Kind::Disc, t0);
    assert_eq!(discs.len(), 1, "Discs of DISCONNECT and then ABORT at {discs:.2?}");
    assert!(net.nodes[A].node.link.is_idle());
    assert_eq!(disconnects(&net, A), 1);
}

/// ABORT during a DISCONNECT, with an answer due to the peer's data: B cannot hear A,
/// so it missed DISCONNECT's Disc and keeps sending. The answer goes as a Disc in its
/// slot, as it would for a burst heard after the ABORT.
#[test]
fn abort_during_a_disconnect_answers_the_peers_burst_with_a_disc() {
    let mut net = quiet_session(306, &[]);
    let b = net.b();
    net.set_hears(|to, from| to != from && !(to == b && from == A));
    let t0 = net.now;
    net.disconnect(A);
    net.run_until(30.0, |n| !sent_by(n, A, Kind::Disc, t0).is_empty() && n.nodes[A].tx.is_none());
    net.write(b, &data(200, 306));
    let due = |n: &Net| {
        matches!(&n.nodes[A].node.link.state,
            State::Connected(s) if matches!(s.phase, Phase::Respond { initiated: false, .. }))
    };
    assert!(run_for(&mut net, 30.0, due), "A never had an answer due to B's data");
    let heard = *sent_by(&net, b, Kind::Data, t0).last().expect("B sent no data");
    net.abort(A);
    net.run_until(10.0, |n| sent_by(n, A, Kind::Disc, heard.1).len() == 1);
    let turnaround = net.nodes[A].node.link.config().turnaround_s;
    let slot = heard.1 + AIR_DELAY_S + turnaround;
    let disc = sent_by(&net, A, Kind::Disc, heard.1);
    assert!(!disc.is_empty(), "no Disc after B's data");
    assert!(disc[0].0 <= slot + 3.0 * DT, "Disc at {:.2}, slot at {slot:.2}", disc[0].0);
}

/// The peer's own Disc after ABORT (B cannot hear A, so it missed A's Disc): A answers
/// it with a DiscAck in its slot, and sends no Disc after it.
#[test]
fn the_peers_disc_after_abort_is_answered_with_a_disc_ack() {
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
    let slot = peer_disc.1 + AIR_DELAY_S + turnaround;
    assert!(ack.0 >= slot - 2.0 * DT && ack.0 <= slot + 3.0 * DT, "DiscAck at {:.2}, slot at {slot:.2}", ack.0);
    let t = net.now;
    net.run_until(60.0, |n| n.now >= t + 40.0);
    let late: Vec<_> = sent_by(&net, A, Kind::Disc, ack.1);
    assert!(late.is_empty(), "A's Discs after its DiscAck: {late:.2?}");
    assert!(matches!(net.nodes[A].node.link.state, State::Idle));
    assert_eq!(disconnects(&net, A), 1);
}

/// ABORT on a channel jammed by a carrier that drops for 1 s every 20 s: the first Disc
/// goes in the first gap, the second in the next, and no more. B is switched off.
#[test]
fn the_abort_discs_go_in_the_first_two_gaps_of_a_jammed_channel() {
    let mut net = quiet_session(323, &[]);
    let b = net.b();
    net.nodes[b].dead = true;
    let t0 = net.now;
    for k in 0..10 {
        let start = t0 - 0.2 + 20.0 * k as f64;
        net.carrier(b, start, start + 19.0);
    }
    net.abort(A);
    net.run_until(300.0, |n| n.now >= t0 + 150.0);
    let discs = sent_by(&net, A, Kind::Disc, t0);
    // The first gap: from the end of the squelch tail to the next key-up.
    let gap = (t0 + 18.8 + 0.25, t0 + 19.8 + 0.1);
    let in_gap = |k: usize| discs[k].0 >= gap.0 + 20.0 * k as f64 - DT && discs[k].0 < gap.1 + 20.0 * k as f64;
    assert!(discs.len() == 2 && in_gap(0) && in_gap(1), "A's Discs at {discs:.2?}, the first gap {gap:.2?}");
    assert!(net.nodes[A].node.link.is_idle());
    assert_eq!(disconnects(&net, A), 1);
}

/// ABORT just as a long data burst of ours starts: the first Disc waits for the rest of
/// it and for its answer wait, then goes. B is switched off.
#[test]
fn abort_at_the_start_of_a_long_burst_sends_the_disc_after_its_answer_wait() {
    let mut net = quiet_session(331, &[]);
    let b = net.b();
    net.nodes[b].dead = true;
    net.write(A, &data(5000, 331));
    net.run_until(30.0, |n| n.nodes[A].tx.is_some());
    let t0 = net.now;
    let burst = *net.sent.iter().rfind(|&&(from, ..)| from == A).unwrap();
    net.abort(A);
    net.run_until(60.0, |n| n.now >= t0 + 40.0);
    let discs = sent_by(&net, A, Kind::Disc, t0);
    let due = burst.2 + net.nodes[A].node.link.response_wait(0, burst.2 - burst.1);
    assert!(
        discs.len() == 2 && discs[0].0 >= due - DT && discs[0].0 <= due + 3.0 * DT,
        "A's Discs at {discs:.2?}, after its burst {burst:.2?}: due at {due:.2}"
    );
    assert_eq!(disconnects(&net, A), 1);
}

/// A busy channel holds A's data back for most of the busy timeout, then A ABORTs: the
/// Discs wait for the carrier, which ends after the busy timeout from the data, and
/// then go. B is switched off.
#[test]
fn a_busy_timer_running_before_abort_does_not_drop_its_disc() {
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
    assert!(
        discs.len() == 2 && discs[0].0 >= end,
        "A's Discs at {discs:.2?} (data held back from {start:.2}, ABORT at {t0:.2}, carrier until {end:.2})"
    );
    assert_eq!(disconnects(&net, A), 1);
}

/// How long an aborted session is answered (`Link::peer_horizon_s`): the peer's
/// keepalive interval (half as long again for a called peer) plus its retries and, direct,
/// their retry slots. Literal figures for the defaults, narrow mode, direct, so a timing
/// change that moves it shows here.
#[test]
fn the_answer_window_is_the_peers_link_lost_horizon() {
    let link = Link::new(Arc::new(Modem::new(OfdmParams::narrow(), 0.1)), LinkConfig::default(), 1);
    for (caller, want) in [(true, 148.8), (false, 117.0)] {
        let route = Route { digis: Vec::new(), caller };
        let got = link.peer_horizon_s(&route);
        assert!((got - want).abs() < 0.1, "we called {caller}: {got:.2} s, not {want} s");
    }
}

/// With the default keepalive, a quiet peer that missed both Discs hears one at its
/// next keepalive, inside the answer window, and closes then. A called B and stays quiet;
/// A's Discs are lost on their last hop to B. Direct and through one and two digipeaters.
#[test]
fn a_quiet_peer_that_missed_the_discs_closes_at_its_next_keepalive() {
    for (seed, digis) in [(421, &[][..]), (422, &["LA3DDD"][..]), (423, &["LA3A", "LA3B"][..])] {
        let mut net = settled_session(seed, digis, LinkConfig::default());
        let b = net.b();
        net.lose_next = Some((b - 1, b));
        let id = session_id(&net);
        let t0 = net.now;
        net.abort(A);
        let until = net.nodes[A].node.link.dead.until(id).expect("the aborted session is not answered");
        net.run_until(30.0, |n| n.lose_next.is_none());
        net.lose_next = Some((b - 1, b));
        let left = until - net.now;
        let closed = run_for(&mut net, left, |n| disconnects(n, b) == 1);
        assert!(closed, "via {digis:?}: B still connected when the window closed at {until:.1}");
        let b_sent: Vec<_> = net.sent.iter().filter(|x| x.0 == b && x.1 >= t0).map(|x| (x.1, x.3)).collect();
        assert!(!b_sent.is_empty() && b_sent[0].1 != Kind::DiscAck, "via {digis:?}: B sent {b_sent:.1?}");
        net.run_until(30.0, |n| n.nodes.iter().all(|x| x.tx.is_none()));
        let discs = sent_by(&net, A, Kind::Disc, t0);
        assert_eq!(discs.len(), 3, "via {digis:?}: A's Discs at {discs:.2?}");
    }
}

/// The ABORT's Disc is dropped once the answer window is over, even if the busy timeout
/// would still allow it: a Disc sent after that could land in a later session on the
/// same id. A busy timeout longer than the window, and a carrier that outlasts the
/// window but not the busy timeout. B is switched off.
#[test]
fn the_abort_disc_is_dropped_when_the_answers_end() {
    let cfg = LinkConfig { busy_timeout_s: 600.0, ..LinkConfig::default() };
    let mut net = settled_session(424, &[], cfg);
    let b = net.b();
    net.nodes[b].dead = true;
    let id = session_id(&net);
    let t0 = net.now;
    net.abort(A);
    let until = net.nodes[A].node.link.dead.until(id).unwrap();
    assert!(until - t0 < 300.0, "window {:.1} s", until - t0);
    let end = until + 30.0;
    net.carrier(b, t0 - 0.2, end);
    net.run_until(end - t0 + 60.0, |n| n.now >= end + 30.0);
    let discs = sent_by(&net, A, Kind::Disc, t0);
    assert!(discs.is_empty(), "A's Discs at {discs:.2?}, window until {until:.1}, carrier until {end:.1}");
    assert!(net.nodes[A].node.link.is_idle());
}

/// A burst of the aborted session gets a Disc in A's answer slot whatever A is doing:
/// here A is already calling another station. Each such burst keeps the window open for
/// the peer's retries; once it is over, a burst with the old id and route gets nothing.
#[test]
fn the_aborted_session_is_answered_while_connecting_and_only_for_a_while() {
    let (mut net, id, t0) = aborted_alone(411, LinkConfig::default());
    net.connect(A, "LA1AAA", "LA9ZZZ", &[]);
    let turnaround = net.nodes[A].node.link.config().turnaround_s;
    let t = net.now;
    net.inject(A, 1, &probe(id, false, 0));
    pass(&mut net, turnaround / 2.0);
    assert!(sent_since(&net, t).is_empty(), "answered before its slot");
    pass(&mut net, turnaround / 2.0 + 2.0 * DT);
    assert_eq!(sent_since(&net, t), [(Kind::Disc, id)], "no answer in the slot");
    // The CONNECT ends; a burst of the aborted session after the window gets nothing.
    pass(&mut net, 1.0);
    net.abort(A);
    // The peer's horizon from the ABORT outlasts its retries after the burst at `t`.
    let route = Route { digis: Vec::new(), caller: true };
    let link = &net.nodes[A].node.link;
    let until = t0 + link.peer_horizon_s(&route);
    assert!(until >= t + link.peer_retries_s(&route), "the window did not cover the peer's retries");
    assert_eq!(link.dead.until(id), Some(until));
    net.run_until(until, |n| n.now >= until + 1.0);
    let late = net.now;
    net.inject(A, 1, &probe(id, false, 0));
    pass(&mut net, 5.0);
    assert!(sent_since(&net, late).is_empty(), "answered after the window");
    assert!(net.nodes[A].node.link.is_idle());
}

/// The peer's DiscAck ends the aborted session's entry: a burst with its id and route
/// after it gets nothing, though the entry has not expired. So does the peer's own Disc,
/// once answered, but for a repeat of that Disc, which still gets a DiscAck.
#[test]
fn the_peers_disc_ack_or_disc_ends_the_answers() {
    for kind in [Kind::DiscAck, Kind::Disc] {
        let (mut net, id, _) = aborted_alone(413, LinkConfig::default());
        let mut answer = |kind| {
            let t = net.now;
            net.inject(A, 1, &from_peer(kind, id));
            pass(&mut net, 5.0);
            sent_since(&net, t)
        };
        let ack = if kind == Kind::Disc { vec![(Kind::DiscAck, id)] } else { Vec::new() };
        assert_eq!(answer(kind), ack, "to {kind:?}");
        assert_eq!(answer(Kind::Data), [], "to a later burst after {kind:?}");
        assert_eq!(answer(Kind::Disc), ack, "to a Disc after {kind:?}");
    }
}

/// As above; then a third station C calls B with the same session id and route, while
/// A's answer window is still open. A hears C's ConnectReq (or its repeat), which is not
/// its old session's, and stops answering: none of A's Discs goes into C's session, and C
/// and B stay connected. Without the rule, B's ConnectAck would get A's Disc.
#[test]
fn a_new_session_on_the_aborted_id_ends_the_answers() {
    for (seed, digis) in [(431, &[][..]), (432, &["LA3DDD"][..])] {
        let (mut net, id) = aborted_with_a_lost_disc_ack(seed, digis);
        let b = net.b();
        // Direct, everyone hears everyone. Through the digipeater, C sits beside A: it
        // hears only the digipeater, and the digipeater hears it.
        let c = add_caller(&mut net, seed, 1);
        if digis.is_empty() {
            net.set_hears(|to, from| to != from);
        }
        let t = net.now;
        net.connect(c, "LA9CCC-1", "LA2BBB-1", digis);
        let State::Connecting { session, .. } = &mut net.nodes[c].node.link.state else {
            panic!("C is not connecting")
        };
        *session = id;
        let connected = |n: &Net| {
            n.nodes[c].node.link.is_connected()
                && matches!(&n.nodes[b].node.link.state, State::Connected(s) if s.remote == "LA9CCC-1")
        };
        assert!(run_for(&mut net, 60.0, connected), "via {digis:?}: C and B did not connect");
        let req = sent_by(&net, c, Kind::ConnectReq, t)[0].0;
        let sent = data(300, seed);
        net.write(c, &sent);
        let ok = run_for(&mut net, 120.0, |n| n.nodes[b].host_rx == sent);
        let discs = sent_by(&net, A, Kind::Disc, req);
        assert!(discs.is_empty(), "via {digis:?}: A's Discs at {discs:.2?} into C's session from {req:.2}");
        assert!(ok && connected(&net), "via {digis:?}: C's data did not reach B, or the session ended");
        assert_eq!((disconnects(&net, b), disconnects(&net, c)), (1, 0), "via {digis:?}");
    }
}

/// The same sequence with no new call: the old session's own ConnectAck, repeated, does
/// not end the answers, and a later burst of the old session still gets A's Disc.
#[test]
fn the_aborted_sessions_own_connect_bursts_keep_the_answers() {
    for (seed, digis) in [(433, &[][..]), (434, &["LA3DDD"][..])] {
        let (mut net, id) = aborted_with_a_lost_disc_ack(seed, digis);
        // B, closed, would answer A's Disc with a DiscAck, which ends the answers.
        let b = net.b();
        net.nodes[b].dead = true;
        // As B's bursts arrive at A: direct (route field 0), or repeated once (2) and
        // UP, as bursts to the caller are.
        let (up, route) = if digis.is_empty() { (false, 0) } else { (true, 2) };
        let t = net.now;
        let ack = connect_burst(Kind::ConnectAck, id, ("LA1AAA", "LA2BBB-1"), digis, up, route);
        net.inject(A, b, &ack);
        net.run_until(20.0, |n| n.now >= t + 15.0);
        net.inject(A, b, &probe(id, up, route));
        net.run_until(20.0, |n| n.now >= t + 18.0);
        // Two of A's own after the ConnectAck, and the answer to the later burst.
        let discs = sent_by(&net, A, Kind::Disc, t);
        assert_eq!(discs.len(), 3, "via {digis:?}: A's Discs at {discs:.2?}");
    }
}

/// ABORT while our DiscAck to the peer's Disc is due: the peer has closed. The DiscAck
/// goes in its slot, and the session is not answered after it.
#[test]
fn an_abort_with_a_disc_ack_due_leaves_nothing_to_answer() {
    let mut net = quiet_session(415, &[]);
    let id = session_id(&net);
    net.nodes[1].dead = true;
    let t0 = net.now;
    let turnaround = net.nodes[A].node.link.config().turnaround_s;
    net.inject(A, 1, &from_peer(Kind::Disc, id));
    pass(&mut net, turnaround / 2.0);
    net.abort(A);
    pass(&mut net, turnaround / 2.0 + 2.0 * DT);
    assert_eq!(sent_since(&net, t0), [(Kind::DiscAck, id)], "in the slot");
    pass(&mut net, 10.0);
    net.inject(A, 1, &probe(id, false, 0));
    pass(&mut net, 5.0);
    assert_eq!(sent_since(&net, t0), [(Kind::DiscAck, id)], "after a later burst of the session");
}

/// An answer to the aborted session whose slot is taken by our live session's answer
/// is dropped: it does not go after that burst, when the peer no longer listens for it.
/// A takes C's call right after ABORT; C's burst and then B's arrive 0.05 s apart, so
/// A's answer to C is due first and is still on the air through B's slot.
#[test]
fn an_answer_that_missed_its_slot_is_dropped() {
    let (mut net, id, _) = aborted_alone(416, LinkConfig::default());
    let other = id % 255 + 1;
    net.nodes[A].node.link.set_listen(true);
    let turnaround = net.nodes[A].node.link.config().turnaround_s;
    let t = net.now;
    net.inject(A, STRANGER, &connect_burst(Kind::ConnectReq, other, ("LA9ZZZ", "LA1AAA"), &[], false, 0));
    pass(&mut net, 5.0);
    assert_eq!(sent_since(&net, t), [(Kind::ConnectAck, other)]);
    let t = net.now;
    net.inject(A, STRANGER, &probe(other, false, 0));
    pass(&mut net, 0.05);
    net.inject(A, 1, &probe(id, false, 0));
    pass(&mut net, 5.0);
    let live = sent_by(&net, A, Kind::Data, t)[0];
    assert!(live.1 > t + 0.05 + 2.0 * turnaround, "the answer to C is too short for this test");
    assert_eq!(sent_since(&net, t), [(Kind::Data, other)], "the answer to B went after its slot");
}

/// The ABORT's Discs survive an answer to another closed session. A closes a session
/// with B gracefully, calls B again, and aborts the new session under a carrier. B's
/// late repeat of the first session's Disc gets A's DiscAck in its slot; the ABORT's
/// Discs still go once the channel is clear.
#[test]
fn an_answer_to_another_closed_session_keeps_the_abort_disc() {
    let mut net = quiet_session(432, &[]);
    let first = session_id(&net);
    net.disconnect(A);
    run_for(&mut net, 60.0, |n| !n.nodes[A].node.link.is_connected() && n.nodes.iter().all(|x| x.tx.is_none()));
    net.connect(A, "LA1AAA", "LA2BBB-1", &[]);
    let quiet = net.now + 20.0;
    run_for(&mut net, 120.0, |n| n.both_connected() && n.now >= quiet && n.nodes.iter().all(|x| x.tx.is_none()));
    let second = session_id(&net);
    assert_ne!(first, second);
    net.nodes[1].dead = true;
    let t0 = net.now;
    net.carrier(1, t0 - 1.0, t0 + 4.0);
    net.abort(A);
    pass(&mut net, 1.0);
    net.inject(A, 1, &from_peer(Kind::Disc, first));
    pass(&mut net, 2.0);
    assert_eq!(sent_since(&net, t0), [(Kind::DiscAck, first)], "under the carrier");
    pass(&mut net, 5.0);
    assert_eq!(sent_since(&net, t0), [(Kind::DiscAck, first), (Kind::Disc, second), (Kind::Disc, second)]);
}

/// A ConnectReq or ConnectAck on the aborted id whose calls cannot be read counts as a
/// new session's, and ends the answers, even when it was in fact the old session's own
/// ConnectAck repeat. Taking it for ours would put our Disc into another station's new
/// session; ending early costs our old peer no more than its link-lost timeout.
#[test]
fn an_unreadable_connect_burst_on_the_aborted_id_ends_the_answers() {
    let (mut net, id, _) = aborted_alone(417, LinkConfig::default());
    let mut ack = connect_burst(Kind::ConnectAck, id, ("LA1AAA", "LA2BBB-1"), &[], false, 0);
    ack.payload = vec![None];
    let t = net.now;
    net.inject(A, 1, &ack);
    pass(&mut net, 5.0);
    assert!(sent_since(&net, t).is_empty(), "the unreadable ConnectAck got a Disc");
    net.inject(A, 1, &probe(id, false, 0));
    pass(&mut net, 5.0);
    assert!(sent_since(&net, t).is_empty(), "a later burst of the session got a Disc");
}

/// ABORT while A's ack of B's data is on the air. That burst asks for no answer, but B
/// has more data and sends it one turnaround after the ack. The Disc must not go the
/// moment the ack ends, into B's next burst: it waits as the session would have, and
/// goes in A's answer slot after B's burst. B closes on it.
#[test]
fn abort_during_our_ack_does_not_send_the_disc_into_the_peers_next_burst() {
    let mut net = quiet_session(420, &[]);
    let b = net.b();
    net.write(b, &data(5000, 420));
    let acking = |n: &Net| {
        matches!(&n.nodes[A].node.link.state,
            State::Connected(s) if matches!(s.phase, Phase::Sending { kind: Kind::Data, retry: false, .. }))
    };
    net.run_until(60.0, acking);
    let t0 = net.now;
    net.abort(A);
    let b_closed = run_for(&mut net, 10.0, |n| n.has(b, &LinkEvent::Disconnected));
    let discs = sent_by(&net, A, Kind::Disc, t0);
    let b_bursts = sent_by(&net, b, Kind::Data, t0);
    assert!(!discs.is_empty() && !b_bursts.is_empty(), "A's Discs at {discs:.2?}, B's bursts at {b_bursts:.2?}");
    for d in &discs {
        let into: Vec<_> = b_bursts.iter().filter(|x| overlaps(*d, **x)).collect();
        assert!(into.is_empty(), "Disc at {d:.2?} into B's burst at {into:.2?}");
    }
    assert!(b_closed, "B still connected 10 s after A's ABORT");
    assert_eq!(discs.len(), 1, "A's Discs at {discs:.2?}");
}

/// ABORT on the called station while its ConnectAck is on the air, through a digipeater.
/// The Disc must not go the moment the ConnectAck ends, into the digipeater's repeat of
/// it (the digipeater, transmitting, would never hear the Disc): it waits for the
/// repeat, as the session's first burst would have. The caller closes on it.
#[test]
fn abort_during_our_connect_ack_does_not_send_the_disc_into_its_repeat() {
    let mut net = Net::chain(421, 0.0, &["LA3DDD"], LinkConfig::default());
    let b = net.b();
    net.connect(A, "LA1AAA", "LA2BBB-1", &["LA3DDD"]);
    let acking = |n: &Net| {
        matches!(&n.nodes[b].node.link.state,
            State::Connected(s) if matches!(s.phase, Phase::Sending { kind: Kind::ConnectAck, .. }))
    };
    net.run_until(30.0, acking);
    let t0 = net.now;
    net.abort(b);
    let a_closed = run_for(&mut net, 15.0, |n| n.has(A, &LinkEvent::Disconnected));
    let discs = sent_by(&net, b, Kind::Disc, t0);
    assert!(!discs.is_empty(), "B sent no Disc");
    let repeats: Vec<(f64, f64)> = net.history.iter().filter(|h| h.0 == 1 && h.2 > t0).map(|h| (h.1, h.2)).collect();
    for d in &discs {
        let into: Vec<_> = repeats.iter().filter(|x| overlaps(*d, **x)).collect();
        assert!(into.is_empty(), "Disc at {d:.2?} into the digipeater's burst at {into:.2?}");
    }
    assert!(a_closed, "A still connected 15 s after B's ABORT");
}

/// The aborted session is still answered after a later session has come and gone: A
/// aborts, takes LA9ZZZ's call, and that session ends on LA9ZZZ's Disc. A burst of the
/// aborted session after that still gets A's Disc, and LA9ZZZ's repeated Disc still gets
/// a DiscAck.
#[test]
fn the_aborted_session_is_still_answered_after_a_later_session_ends() {
    let (mut net, id, _) = aborted_alone(422, LinkConfig::default());
    let other = id % 255 + 1;
    net.nodes[A].node.link.set_listen(true);
    let mut answer = |from, rx: RxBurst| {
        let t = net.now;
        net.inject(A, from, &rx);
        pass(&mut net, 5.0);
        (sent_since(&net, t), matches!(net.nodes[A].node.link.state, State::Idle))
    };
    let call = connect_burst(Kind::ConnectReq, other, ("LA9ZZZ", "LA1AAA"), &[], false, 0);
    assert_eq!(answer(STRANGER, call), (vec![(Kind::ConnectAck, other)], false));
    let disc = || from_peer(Kind::Disc, other);
    assert_eq!(answer(STRANGER, disc()), (vec![(Kind::DiscAck, other)], true), "LA9ZZZ ends its session");
    // The aborted session's peer, quiet until now, sends its keepalive.
    assert_eq!(answer(1, probe(id, false, 0)), (vec![(Kind::Disc, id)], true));
    // LA9ZZZ missed the DiscAck and sends its Disc again.
    assert_eq!(answer(STRANGER, disc()), (vec![(Kind::DiscAck, other)], true));
}

/// The ABORT's Discs, held back by a busy channel, still go after a later session has
/// come and gone meanwhile.
#[test]
fn the_abort_disc_still_goes_after_a_later_session_ends() {
    let mut net = quiet_session(423, &[]);
    let id = session_id(&net);
    let other = id % 255 + 1;
    net.nodes[1].dead = true;
    net.nodes[A].node.link.set_listen(true);
    let t0 = net.now;
    net.carrier(1, t0 - 1.0, t0 + 10.0);
    net.abort(A);
    pass(&mut net, 0.5);
    // LA9ZZZ calls under the carrier, and ends its session at once.
    net.inject(A, STRANGER, &connect_burst(Kind::ConnectReq, other, ("LA9ZZZ", "LA1AAA"), &[], false, 0));
    pass(&mut net, 4.0);
    net.inject(A, STRANGER, &from_peer(Kind::Disc, other));
    pass(&mut net, 3.0);
    let under = [(Kind::ConnectAck, other), (Kind::DiscAck, other)];
    assert_eq!(sent_since(&net, t0), under, "under the carrier");
    pass(&mut net, 8.0);
    assert_eq!(sent_since(&net, t0), [under[0], under[1], (Kind::Disc, id), (Kind::Disc, id)]);
}

/// The ABORT's Disc is dropped only when a busy channel has held it back for the busy
/// timeout. Here the carrier ends just before that, while our new session owes its peer
/// an answer: the Disc waits for that exchange on the clear channel, and then goes.
#[test]
fn the_abort_disc_is_not_dropped_while_only_our_new_session_holds_it_back() {
    let mut net = quiet_session_with(425, &[], LinkConfig { busy_timeout_s: 0.0, ..LinkConfig::default() });
    let id = session_id(&net);
    let other = id % 255 + 1;
    net.nodes[1].dead = true;
    net.nodes[A].node.link.set_listen(true);
    let t0 = net.now;
    let limit = net.nodes[A].node.link.busy_timeout_s(0);
    // Clear, with the squelch tail, 0.2 s before the busy timeout.
    let end = t0 + limit - 0.2 - net.tail_s;
    net.carrier(1, t0 - 1.0, end);
    net.abort(A);
    pass(&mut net, 0.5);
    // LA9ZZZ calls under the carrier.
    net.inject(A, STRANGER, &connect_burst(Kind::ConnectReq, other, ("LA9ZZZ", "LA1AAA"), &[], false, 0));
    // As the carrier ends, LA9ZZZ's burst arrives, and A answers it.
    net.run_until(limit, |n| n.now >= end);
    assert_eq!(sent_since(&net, t0), [(Kind::ConnectAck, other)], "under the carrier");
    net.inject(A, STRANGER, &probe(other, false, 0));
    pass(&mut net, 6.0);
    let sent = sent_since(&net, end);
    assert_eq!(sent.first(), Some(&(Kind::Data, other)), "A did not answer LA9ZZZ first: {sent:?}");
    assert!(sent.contains(&(Kind::Disc, id)), "the ABORT's Disc never went on the clear channel: {sent:?}");
}

/// Each burst of the aborted session keeps the answers going for the peer's retries
/// after it, past the window set at the ABORT, and no longer.
#[test]
fn each_burst_of_the_aborted_session_extends_the_answers() {
    let (mut net, id, _) = aborted_alone(446, LinkConfig::default());
    let link = &net.nodes[A].node.link;
    let until = link.dead.until(id).unwrap();
    let retries = link.peer_retries_s(&Route { digis: Vec::new(), caller: true });
    let mut answered = |t: f64| {
        net.run_until(1000.0, |n| n.now >= t);
        answered_with_a_disc(&mut net, id)
    };
    let late = until - 5.0;
    assert!(answered(late), "a burst inside the window got no Disc");
    let extended = late + retries - 5.0;
    assert!(extended > until + 10.0, "the retries are too short for this test");
    assert!(answered(extended), "a burst within the retries after the last one got no Disc");
    assert!(!answered(extended + retries + 5.0), "a burst after the retries got a Disc");
}

/// The answers are extended for `max_retries` + 2 bursts at most: a station that keeps
/// sending on the aborted id, each burst within the retries after the last, is answered
/// until the window those bursts set runs out, and no longer.
#[test]
fn the_answers_are_extended_for_max_retries_plus_two_bursts() {
    let (mut net, id, _) = aborted_alone(452, LinkConfig::default());
    let link = &net.nodes[A].node.link;
    let extends = link.config().max_retries + 2;
    let until = link.dead.until(id).unwrap();
    let retries = link.peer_retries_s(&Route { digis: Vec::new(), caller: true });
    let mut answered = |t: f64| {
        net.run_until(1000.0, |n| n.now >= t);
        answered_with_a_disc(&mut net, id)
    };
    // Each burst comes 5 s before the window the last one set runs out.
    let mut t = until - 5.0;
    for k in 0..extends {
        assert!(answered(t), "burst {k} got no Disc");
        t += retries - 5.0;
    }
    // The extensions are used up: this burst is answered, but does not extend.
    assert!(answered(t), "the burst after the last extension got no Disc");
    assert!(!answered(t + retries - 5.0), "a burst past the last extended window got a Disc");
}

/// A ConnectAck on the aborted id with the session's own calls but over another path is
/// a new session's: it ends the answers. Direct and through one digipeater.
#[test]
fn a_connect_burst_over_another_path_ends_the_answers() {
    for (seed, digis, other) in [(447, &[][..], &["LA3DDD"][..]), (448, &["LA3DDD"][..], &[][..])] {
        let (mut net, id) = aborted_with_a_lost_disc_ack(seed, digis);
        let b = net.b();
        net.nodes[b].dead = true;
        let (up, route) = if digis.is_empty() { (false, 0) } else { (true, 2) };
        let t = net.now;
        let ack = connect_burst(Kind::ConnectAck, id, ("LA1AAA", "LA2BBB-1"), other, up, route);
        net.inject(A, b, &ack);
        net.run_until(5.0, |n| n.now >= t + 2.0);
        net.inject(A, b, &probe(id, up, route));
        net.run_until(5.0, |n| n.now >= t + 4.0);
        let discs = sent_by(&net, A, Kind::Disc, t);
        assert!(discs.is_empty(), "via {digis:?}: A's Discs at {discs:.2?}");
    }
}
