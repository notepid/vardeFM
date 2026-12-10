//! ABORT: the one Disc of an aborted session, and the answers to its later bursts.

use super::*;

#[test]
fn abort_tells_the_peer() {
    let mut net = Net::new(7, 0.0, 0.0);
    net.nodes[0].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    net.run_until(60.0, |n| n.nodes[0].node.link.is_connected() && n.nodes[1].node.link.is_connected());
    net.nodes[0].node.link.abort(net.now);
    assert!(net.nodes[0].node.link.events.contains(&LinkEvent::Disconnected), "no DISCONNECTED at the ABORT");
    let t = net.run_until(10.0, |n| n.nodes[1].node.link.is_idle());
    assert!(t < 5.0);
}

#[test]
fn abort_reaches_the_peer_through_a_digipeater() {
    let digis = ["LA3DDD"];
    let mut net = Net::chain(43, 0.0, &digis, LinkConfig::default());
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &via(&digis)).unwrap();
    net.run_until(120.0, |n| n.both_connected());
    let quiet = net.now + 20.0;
    net.run_until(30.0, |n| n.now >= quiet);
    net.nodes[A].node.link.abort(net.now);
    assert!(net.nodes[A].node.link.events.contains(&LinkEvent::Disconnected), "no DISCONNECTED at the ABORT");
    // One Disc, repeated once: well before B would miss A by itself.
    let t = net.run_until(30.0, |n| n.nodes[n.b()].node.link.is_idle());
    assert!(t < 5.0, "took {t} s");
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
    net.nodes[A].node.link.send_data(&data(100, seed));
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
    net.nodes[A].node.link.abort(t0);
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
    net.nodes[A].node.link.send_data(&data(100, 306));
    let starting = |n: &Net| {
        matches!(&n.nodes[A].node.link.state,
            State::Connected(s) if matches!(s.phase, Phase::Respond { initiated: true, .. }))
    };
    net.run_until(30.0, starting);
    let State::Connected(s) = &net.nodes[A].node.link.state else { unreachable!() };
    let Phase::Respond { at, .. } = s.phase else { unreachable!() };
    let t0 = net.now;
    assert!(at - t0 > 3.0 * DT, "start at {at:.2}, too close to {t0:.2} for the test");
    net.nodes[A].node.link.abort(t0);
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
    net.nodes[b].node.link.send_data(&data(100, 307));
    // A hears B's burst: a Disc on a clear channel now would go into it.
    net.run_until(30.0, |n| n.nodes[b].tx.is_some() && n.busy(A));
    let State::Connected(s) = &net.nodes[A].node.link.state else { panic!("A is not connected") };
    let acked = ((s.rx_next % OFFSET_MOD) as u32, s.ack_burst);
    let delivered = net.nodes[A].node.link.stats.bytes_delivered;
    let t0 = net.now;
    net.nodes[A].node.link.abort(t0);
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
    net.nodes[b].node.link.disconnect(net.now);
    let acking = |n: &Net| {
        matches!(&n.nodes[A].node.link.state,
            State::Connected(s) if matches!(s.phase, Phase::Respond { kind: Kind::DiscAck, .. }))
    };
    net.run_until(30.0, acking);
    let t0 = net.now;
    net.nodes[A].node.link.abort(t0);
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
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    let acking = |n: &Net| {
        matches!(&n.nodes[b].node.link.state,
            State::Connected(s) if matches!(s.phase, Phase::Respond { kind: Kind::ConnectAck, .. }))
    };
    net.run_until(30.0, acking);
    let t0 = net.now;
    let ev0 = net.nodes[b].events.len();
    net.nodes[b].node.link.abort(t0);
    net.nodes[b].node.link.set_listen(false);
    assert!(matches!(net.nodes[b].node.link.state, State::Idle), "the abort did not end at once");
    // Until the caller's attempts are over.
    net.run_until(120.0, |n| n.nodes[A].node.link.is_idle());
    assert!(sent_by(&net, b, Kind::ConnectAck, t0).is_empty(), "B sent its ConnectAck after ABORT");
    let discs = sent_by(&net, b, Kind::Disc, t0);
    assert!(discs.is_empty(), "B's Discs at {discs:.2?}, but the caller never heard B");
    let told = net.nodes[b].events[ev0..].iter().filter(|e| **e == LinkEvent::Disconnected).count();
    assert_eq!(told, 1, "B's host told DISCONNECTED {told} times");
}

/// ABORT on the called station just after its ConnectAck went out: the caller may have
/// heard it, so the usual Disc rules apply. The Disc goes on the clear channel, the
/// caller (now connected) answers DiscAck, and both ends close.
#[test]
fn abort_after_our_connect_ack_sends_the_disc() {
    let mut net = Net::chain(311, 0.0, &[], LinkConfig::default());
    let b = net.b();
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    net.run_until(30.0, |n| !sent_by(n, b, Kind::ConnectAck, 0.0).is_empty() && n.nodes[b].tx.is_none());
    let t0 = net.now;
    net.nodes[b].node.link.abort(t0);
    net.run_until(30.0, |n| n.has(A, &LinkEvent::Disconnected));
    let discs = sent_by(&net, b, Kind::Disc, t0);
    assert_eq!(discs.len(), 1, "B's Discs at {discs:.2?}");
    assert_eq!(sent_by(&net, A, Kind::DiscAck, t0).len(), 1, "A's DiscAck");
    let settled = net.now + 20.0;
    net.run_until(30.0, |n| n.now >= settled);
    assert!(matches!(net.nodes[b].node.link.state, State::Idle), "B's abort did not end");
    assert_eq!((disconnects(&net, A), disconnects(&net, b)), (1, 1));
}

/// A jammed channel after the abort's Disc went out: nothing more goes after the
/// carrier, since the peer has had the Disc. B cannot hear A.
#[test]
fn a_jammed_channel_after_the_first_abort_disc_sends_no_parting_disc() {
    let mut net = quiet_session(324, &[]);
    let b = net.b();
    net.set_hears(|to, from| to != from && !(to == b && from == A));
    let t0 = net.now;
    net.nodes[A].node.link.abort(t0);
    net.run_until(30.0, |n| !sent_by(n, A, Kind::Disc, t0).is_empty() && n.nodes[A].tx.is_none());
    let start = net.now;
    let end = t0 + net.nodes[A].node.link.busy_timeout_s(0) + 5.0;
    net.history.push((b, start, end));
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
    net.nodes[b].node.link.send_data(&data(100, 325));
    let got = |n: &Net| matches!(&n.nodes[A].node.link.state, State::Connected(s) if s.ack_bitmap != 0);
    net.run_until(30.0, got);
    let State::Connected(s) = &net.nodes[A].node.link.state else { unreachable!() };
    let before = ((s.rx_next % OFFSET_MOD) as u32, s.ack_burst);
    let t0 = net.now;
    net.nodes[A].node.link.abort(t0);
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
        net.nodes[A].node.link.send_data(&data(300, seed));
        net.nodes[A].node.link.abort(t0);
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

/// An ABORT whose Disc is never answered (B switched off) sends that one Disc and
/// nothing more, and A's host hears DISCONNECTED only the once. DISCONNECT, by
/// contrast, sends its Disc 4 times.
#[test]
fn an_unanswered_abort_sends_one_disc() {
    let mut net = quiet_session(207, &[]);
    let b = net.b();
    net.nodes[b].dead = true;
    let t0 = net.now;
    net.nodes[A].node.link.abort(t0);
    net.run_until(60.0, |n| n.now >= t0 + 40.0);
    let discs = sent_by(&net, A, Kind::Disc, t0);
    assert_eq!(discs.len(), 1, "A's Discs at {discs:.2?}");
    assert!(!net.sent.iter().any(|s| s.0 == A && s.1 > discs[0].1), "A sent after its Disc");
    assert!(net.nodes[A].node.link.is_idle());
    assert_eq!(disconnects(&net, A), 1);
}

/// `is_idle` means nothing in progress and nothing left to send. After ABORT the host
/// hears DISCONNECTED at once, but the link is not idle while its Disc is still to be
/// sent. Once it has gone, it is.
#[test]
fn is_idle_once_the_abort_disc_has_gone() {
    let mut net = quiet_session(343, &[]);
    let b = net.b();
    net.nodes[b].dead = true;
    let t0 = net.now;
    net.nodes[A].node.link.abort(t0);
    assert!(net.nodes[A].node.link.events.contains(&LinkEvent::Disconnected), "no DISCONNECTED at the ABORT");
    assert!(!net.nodes[A].node.link.is_idle(), "idle at the ABORT, with its Disc still to be sent");
    net.run_until(30.0, |n| !sent_by(n, A, Kind::Disc, t0).is_empty() && n.nodes[A].tx.is_none());
    assert!(net.nodes[A].node.link.is_idle(), "not idle once the Disc has gone");
    assert_eq!(disconnects(&net, A), 1);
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
    net.history.push((b, t0 - 0.2, end));
    net.nodes[A].node.link.abort(t0);
    net.run_until(200.0, |n| n.now >= end + 30.0);
    let discs = sent_by(&net, A, Kind::Disc, t0);
    assert!(discs.len() == 1 && discs[0].0 >= end, "A's Discs at {discs:.2?}, carrier until {end:.2}");
    assert_eq!((disconnects(&net, A), disconnects(&net, b)), (1, 1));
}

/// As above, but the carrier outlasts the busy timeout: the Disc is dropped then, as the
/// parting Disc of a session the busy timeout drops is, and the link is idle. It is not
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
        net.history.push((b, t0 - 0.2, end));
        net.nodes[A].node.link.abort(t0);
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
    net.nodes[b].node.link.send_data(&data(100, 304));
    // A hears B's burst: a Disc on a clear channel now would go into it.
    net.run_until(30.0, |n| n.nodes[b].tx.is_some() && n.busy(A));
    let t0 = net.now;
    net.nodes[A].node.link.abort(t0);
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
    net.nodes[A].node.link.disconnect(t0);
    net.run_until(30.0, |n| sent_by(n, A, Kind::Disc, t0).len() == 2 && n.nodes[A].tx.is_some());
    net.nodes[A].node.link.abort(net.now);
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
    net.nodes[A].node.link.disconnect(t0);
    let retry_due = |n: &Net| {
        matches!(&n.nodes[A].node.link.state,
            State::Connected(s) if s.disc_tries > 0
                && matches!(s.phase, Phase::Respond { kind: Kind::Disc, initiated: true, .. }))
    };
    assert!(run_for(&mut net, 30.0, retry_due), "A never had a Disc retry due");
    assert_eq!(sent_by(&net, A, Kind::Disc, t0).len(), 1);
    net.nodes[A].node.link.abort(net.now);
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
    net.nodes[A].node.link.disconnect(t0);
    net.run_until(30.0, |n| !sent_by(n, A, Kind::Disc, t0).is_empty() && n.nodes[A].tx.is_none());
    net.nodes[b].node.link.send_data(&data(200, 306));
    let due = |n: &Net| {
        matches!(&n.nodes[A].node.link.state,
            State::Connected(s) if matches!(s.phase, Phase::Respond { initiated: false, .. }))
    };
    assert!(run_for(&mut net, 30.0, due), "A never had an answer due to B's data");
    let heard = *sent_by(&net, b, Kind::Data, t0).last().expect("B sent no data");
    net.nodes[A].node.link.abort(net.now);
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
    net.nodes[A].node.link.abort(t0);
    net.run_until(30.0, |n| !sent_by(n, A, Kind::Disc, t0).is_empty() && n.nodes[A].tx.is_none());
    net.nodes[b].node.link.disconnect(net.now);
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

/// ABORT on a channel jammed by a carrier that drops for 1 s every 20 s: the one Disc
/// goes in the first gap, and no more. B is switched off.
#[test]
fn the_abort_disc_goes_once_in_the_first_gap_of_a_jammed_channel() {
    let mut net = quiet_session(323, &[]);
    let b = net.b();
    net.nodes[b].dead = true;
    let t0 = net.now;
    for k in 0..10 {
        let start = t0 - 0.2 + 20.0 * k as f64;
        net.history.push((b, start, start + 19.0));
    }
    net.nodes[A].node.link.abort(t0);
    net.run_until(300.0, |n| n.now >= t0 + 150.0);
    let discs = sent_by(&net, A, Kind::Disc, t0);
    // The first gap: from the end of the squelch tail to the next key-up.
    let gap = (t0 + 18.8 + 0.25, t0 + 19.8 + 0.1);
    assert!(
        discs.len() == 1 && discs[0].0 >= gap.0 - DT && discs[0].0 < gap.1,
        "A's Discs at {discs:.2?}, the first gap {gap:.2?}"
    );
    assert!(net.nodes[A].node.link.is_idle());
    assert_eq!(disconnects(&net, A), 1);
}

/// ABORT just as a long data burst of ours starts: the Disc waits for the rest of it and
/// for its answer wait, then goes. B is switched off.
#[test]
fn abort_at_the_start_of_a_long_burst_sends_the_disc_after_its_answer_wait() {
    let mut net = quiet_session(331, &[]);
    let b = net.b();
    net.nodes[b].dead = true;
    net.nodes[A].node.link.send_data(&data(5000, 331));
    net.run_until(30.0, |n| n.nodes[A].tx.is_some());
    let t0 = net.now;
    let burst = *net.sent.iter().rfind(|&&(from, ..)| from == A).unwrap();
    net.nodes[A].node.link.abort(t0);
    net.run_until(60.0, |n| n.now >= t0 + 40.0);
    let discs = sent_by(&net, A, Kind::Disc, t0);
    let due = burst.2 + net.nodes[A].node.link.response_wait(0, burst.2 - burst.1);
    assert!(
        discs.len() == 1 && discs[0].0 >= due - DT && discs[0].0 <= due + 3.0 * DT,
        "A's Discs at {discs:.2?}, after its burst {burst:.2?}: due at {due:.2}"
    );
    assert_eq!(disconnects(&net, A), 1);
}

/// A busy channel holds A's data back for most of the busy timeout, then A ABORTs: the
/// Disc waits for the carrier, which ends after the busy timeout from the data, and
/// then goes. B is switched off.
#[test]
fn a_busy_timer_running_before_abort_does_not_drop_its_disc() {
    let mut net = quiet_session(333, &[]);
    let b = net.b();
    net.nodes[b].dead = true;
    let timeout = net.nodes[A].node.link.busy_timeout_s(0);
    let start = net.now;
    let end = start + timeout + 2.0;
    net.history.push((b, start - 0.2, end));
    net.nodes[A].node.link.send_data(&data(100, 333));
    net.run_until(120.0, |n| n.now >= start + timeout - 10.0);
    assert!(sent_by(&net, A, Kind::Data, start).is_empty(), "A's data went out into the carrier");
    let t0 = net.now;
    net.nodes[A].node.link.abort(t0);
    net.run_until(120.0, |n| n.now >= end + 30.0);
    let discs = sent_by(&net, A, Kind::Disc, t0);
    assert!(
        discs.len() == 1 && discs[0].0 >= end,
        "A's Discs at {discs:.2?} (data held back from {start:.2}, ABORT at {t0:.2}, carrier until {end:.2})"
    );
    assert_eq!(disconnects(&net, A), 1);
}

/// The aborted session's answer window (`AnswerWindow::until`) at the ABORT: the peer's
/// keepalive interval (half as long again for a called peer) plus its retries. Literal
/// figures for the defaults, narrow mode, direct, so a timing change that moves it shows
/// here.
#[test]
fn the_answer_window_is_the_peers_link_lost_horizon() {
    let link = Link::new(Arc::new(Modem::new(OfdmParams::narrow(), 0.1)), LinkConfig::default(), 1);
    for (caller, want) in [(true, 104.7), (false, 89.7)] {
        let route = Route { digis: Vec::new(), caller };
        let got = link.peer_horizon_s(&route);
        assert!((got - want).abs() < 0.1, "we called {caller}: {got:.2} s, not {want} s");
    }
}

/// With the default keepalive, a quiet peer that missed the one Disc hears one at its
/// next keepalive, inside the answer window, and closes then. A called B and stays quiet;
/// A's Disc is lost on its last hop to B. Direct and through one and two digipeaters.
#[test]
fn a_quiet_peer_that_missed_the_disc_closes_at_its_next_keepalive() {
    for (seed, digis) in [(421, &[][..]), (422, &["LA3DDD"][..]), (423, &["LA3A", "LA3B"][..])] {
        let mut net = settled_session(seed, digis, LinkConfig::default());
        let b = net.b();
        net.lose_next = Some((b - 1, b));
        let t0 = net.now;
        net.nodes[A].node.link.abort(t0);
        let until = net.nodes[A].node.link.aborted.as_ref().and_then(|c| c.window).map(|w| w.until);
        let until = until.expect("the answer window did not open");
        let closed = run_for(&mut net, until - t0, |n| disconnects(n, b) == 1);
        assert!(closed, "via {digis:?}: B still connected when the window closed at {until:.1}");
        let b_sent: Vec<_> = net.sent.iter().filter(|x| x.0 == b && x.1 >= t0).map(|x| (x.1, x.3)).collect();
        assert!(!b_sent.is_empty() && b_sent[0].1 != Kind::DiscAck, "via {digis:?}: B sent {b_sent:.1?}");
        net.run_until(30.0, |n| n.nodes.iter().all(|x| x.tx.is_none()));
        let discs = sent_by(&net, A, Kind::Disc, t0);
        assert_eq!(discs.len(), 2, "via {digis:?}: A's Discs at {discs:.2?}");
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
    let t0 = net.now;
    net.nodes[A].node.link.abort(t0);
    let until = net.nodes[A].node.link.aborted.as_ref().and_then(|c| c.window).map(|w| w.until).unwrap();
    assert!(until - t0 < 300.0, "window {:.1} s", until - t0);
    let end = until + 30.0;
    net.history.push((b, t0 - 0.2, end));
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
    let mut net = quiet_session(411, &[]);
    let id = session_id(&net);
    let t0 = net.now;
    let link = &mut net.nodes[A].node.link;
    let turnaround = link.config().turnaround_s;
    link.abort(t0);
    let disc = link.poll(t0, false).expect("the abort's Disc did not go");
    assert_eq!(disc.header.kind, Kind::Disc);
    link.tx_done(t0 + link.modem.burst_seconds(0, 0) as f64);
    link.connect(t0 + 1.0, "LA1AAA", "LA9ZZZ", &[]).unwrap();
    let t = t0 + 1.0;
    link.on_burst(t, &probe(id, false, 0));
    assert!(link.poll(t + turnaround / 2.0, false).is_none(), "answered before its slot");
    let answer = link.poll(t + turnaround, false).expect("no answer in the slot");
    assert_eq!((answer.header.kind, answer.header.session), (Kind::Disc, id));
    link.tx_done(t + turnaround + link.modem.burst_seconds(0, 0) as f64);
    // The CONNECT ends; a burst of the aborted session after the window gets nothing.
    link.abort(t + 5.0);
    let until = link.aborted.as_ref().unwrap().window.unwrap().until;
    assert!(until >= t + link.peer_retries_s(&Route::default()), "the window did not cover the peer's retries");
    let late = until + 1.0;
    link.on_burst(late, &probe(id, false, 0));
    assert!(link.poll(late + turnaround, false).is_none(), "answered after the window");
    assert!(link.is_idle());
}

/// The peer's DiscAck ends the aborted session's answers: a burst with its id and route
/// after it gets no Disc, though the window has not run out. So does the peer's own
/// Disc, once answered; a repeat of that Disc still gets a DiscAck while idle.
#[test]
fn the_peers_disc_ack_or_disc_ends_the_answers() {
    for kind in [Kind::DiscAck, Kind::Disc] {
        let mut net = quiet_session(413, &[]);
        let id = session_id(&net);
        let t0 = net.now;
        let link = &mut net.nodes[A].node.link;
        let turnaround = link.config().turnaround_s;
        link.abort(t0);
        assert!(link.poll(t0, false).is_some_and(|b| b.header.kind == Kind::Disc), "{kind:?}: no Disc");
        let t = t0 + link.modem.burst_seconds(0, 0) as f64;
        link.tx_done(t);
        let from_b = |kind, at: f64| {
            (at, RxBurst { header: Header { kind, ..probe(id, false, 0).header }, ..probe(id, false, 0) })
        };
        let (at, rx) = from_b(kind, t + 0.5);
        link.on_burst(at, &rx);
        if kind == Kind::Disc {
            let ack = link.poll(at + turnaround, false).expect("the peer's Disc got no DiscAck");
            assert_eq!(ack.header.kind, Kind::DiscAck);
            link.tx_done(at + turnaround + 0.4);
        }
        let later = t + 10.0;
        link.on_burst(later, &probe(id, false, 0));
        assert!(link.poll(later + turnaround, false).is_none(), "{kind:?}: a later burst still got a Disc");
        let (at, rx) = from_b(Kind::Disc, later + 5.0);
        link.on_burst(at, &rx);
        let ack = link.poll(at + turnaround, false).expect("a repeated Disc got no DiscAck while idle");
        assert_eq!(ack.header.kind, Kind::DiscAck, "{kind:?}");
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
        let link = &mut net.nodes[c].node.link;
        link.connect(t, "LA9CCC-1", "LA2BBB-1", &via(digis)).unwrap();
        let State::Connecting { session, .. } = &mut link.state else { panic!("C is not connecting") };
        *session = id;
        let connected = |n: &Net| {
            n.nodes[c].node.link.is_connected()
                && matches!(&n.nodes[b].node.link.state, State::Connected(s) if s.remote == "LA9CCC-1")
        };
        assert!(run_for(&mut net, 60.0, connected), "via {digis:?}: C and B did not connect");
        let req = sent_by(&net, c, Kind::ConnectReq, t)[0].0;
        let sent = data(300, seed);
        net.nodes[c].node.link.send_data(&sent);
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
        net.nodes[A].node.on_burst(t, &ack);
        net.run_until(5.0, |n| n.now >= t + 2.0);
        net.nodes[A].node.on_burst(net.now, &probe(id, up, route));
        net.run_until(5.0, |n| n.now >= t + 4.0);
        let discs = sent_by(&net, A, Kind::Disc, t);
        assert_eq!(discs.len(), 2, "via {digis:?}: A's Discs at {discs:.2?}");
    }
}

/// ABORT while our DiscAck to the peer's Disc is due: the peer has closed. The DiscAck
/// goes in its slot, and the session is not answered after it.
#[test]
fn an_abort_with_a_disc_ack_due_leaves_nothing_to_answer() {
    let mut net = quiet_session(415, &[]);
    let id = session_id(&net);
    let t0 = net.now;
    let link = &mut net.nodes[A].node.link;
    let turnaround = link.config().turnaround_s;
    let disc = RxBurst { header: Header { kind: Kind::Disc, ..probe(id, false, 0).header }, ..probe(id, false, 0) };
    link.on_burst(t0, &disc);
    link.abort(t0 + turnaround / 2.0);
    let ack = link.poll(t0 + turnaround, false).expect("no DiscAck in the slot");
    assert_eq!(ack.header.kind, Kind::DiscAck);
    link.tx_done(t0 + turnaround + link.modem.burst_seconds(0, 0) as f64);
    let later = t0 + 10.0;
    link.on_burst(later, &probe(id, false, 0));
    assert!(link.poll(later + turnaround, false).is_none(), "a later burst of the session got a Disc");
}

/// An answer to the aborted session whose slot is taken by our live session's answer
/// is dropped: it does not go after that burst, when the peer no longer listens for it.
/// A takes C's call right after ABORT; C's burst and then B's arrive 0.05 s apart, so
/// A's answer to C is due first and is still on the air through B's slot.
#[test]
fn an_answer_that_missed_its_slot_is_dropped() {
    let mut net = quiet_session(416, &[]);
    let id = session_id(&net);
    let other = id % 255 + 1;
    let t0 = net.now;
    let link = &mut net.nodes[A].node.link;
    link.set_listen(true);
    let turnaround = link.config().turnaround_s;
    let disc_s = link.modem.burst_seconds(0, 0) as f64;
    link.abort(t0);
    assert!(link.poll(t0, false).is_some_and(|b| b.header.kind == Kind::Disc), "no Disc");
    link.tx_done(t0 + disc_s);
    let t = t0 + 5.0;
    link.on_burst(t, &connect_burst(Kind::ConnectReq, other, ("LA9ZZZ", "LA1AAA"), &[], false, 0));
    assert!(link.poll(t + turnaround, false).is_some_and(|b| b.header.kind == Kind::ConnectAck), "no ConnectAck");
    link.tx_done(t + turnaround + 2.0);
    let t = t0 + 10.0;
    link.on_burst(t, &probe(other, false, 0));
    link.on_burst(t + 0.05, &probe(id, false, 0));
    let live = link.poll(t + turnaround, false).expect("no answer to C");
    assert_eq!((live.header.kind, live.header.session), (Kind::Data, other));
    let end = t + turnaround + link.modem.burst_seconds(live.header.level, live.header.ncw as usize) as f64;
    assert!(end > t + 0.05 + 2.0 * turnaround, "the answer to C is too short for this test");
    link.tx_done(end);
    let after = link.poll(end, false);
    assert!(!matches!(after, Some(b) if b.header.session == id), "the answer to B went after its slot");
}

/// The ABORT's Disc survives an answer to another closed session. A closes a session
/// with B gracefully, calls B again, and aborts the new session under a carrier. B's
/// late repeat of the first session's Disc gets A's DiscAck in its slot; the ABORT's
/// Disc still goes once the channel is clear.
#[test]
fn an_answer_to_another_closed_session_keeps_the_abort_disc() {
    let mut net = quiet_session(432, &[]);
    let first = session_id(&net);
    let now = net.now;
    net.nodes[A].node.link.disconnect(now);
    run_for(&mut net, 60.0, |n| !n.nodes[A].node.link.is_connected() && n.nodes.iter().all(|x| x.tx.is_none()));
    net.nodes[A].node.link.connect(net.now, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    let quiet = net.now + 20.0;
    run_for(&mut net, 120.0, |n| n.both_connected() && n.now >= quiet && n.nodes.iter().all(|x| x.tx.is_none()));
    let second = session_id(&net);
    assert_ne!(first, second);
    let t0 = net.now;
    let link = &mut net.nodes[A].node.link;
    let turnaround = link.config().turnaround_s;
    link.abort(t0);
    assert!(link.poll(t0, true).is_none(), "the Disc went into a busy channel");
    let mut disc = probe(first, false, 0);
    disc.header.kind = Kind::Disc;
    let t = t0 + 1.0;
    link.on_burst(t, &disc);
    let ack = link.poll(t + turnaround, true).expect("the first session's Disc got no answer");
    assert_eq!((ack.header.kind, ack.header.session), (Kind::DiscAck, first));
    link.tx_done(t + turnaround + link.modem.burst_seconds(0, 0) as f64);
    let own = link.poll(t + 2.0, false).expect("the ABORT's Disc was lost");
    assert_eq!((own.header.kind, own.header.session), (Kind::Disc, second));
}

/// A ConnectReq or ConnectAck on the aborted id whose calls cannot be read counts as a
/// new session's, and ends the answers, even when it was in fact the old session's own
/// ConnectAck repeat. Taking it for ours would put our Disc into another station's new
/// session; ending early costs our old peer no more than its link-lost timeout.
#[test]
fn an_unreadable_connect_burst_on_the_aborted_id_ends_the_answers() {
    let mut net = quiet_session(417, &[]);
    let id = session_id(&net);
    let t0 = net.now;
    let link = &mut net.nodes[A].node.link;
    let turnaround = link.config().turnaround_s;
    link.abort(t0);
    assert!(link.poll(t0, false).is_some_and(|b| b.header.kind == Kind::Disc), "no Disc");
    link.tx_done(t0 + link.modem.burst_seconds(0, 0) as f64);
    let mut ack = connect_burst(Kind::ConnectAck, id, ("LA1AAA", "LA2BBB-1"), &[], false, 0);
    ack.payload = vec![None];
    let t = t0 + 5.0;
    link.on_burst(t, &ack);
    assert!(link.poll(t + turnaround, false).is_none(), "the unreadable ConnectAck got a Disc");
    link.on_burst(t + 2.0, &probe(id, false, 0));
    assert!(link.poll(t + 2.0 + turnaround, false).is_none(), "a later burst of the session got a Disc");
}

/// ABORT while A's ack of B's data is on the air. That burst asks for no answer, but B
/// has more data and sends it one turnaround after the ack. The Disc must not go the
/// moment the ack ends, into B's next burst: it waits as the session would have, and
/// goes in A's answer slot after B's burst. B closes on it.
#[test]
fn abort_during_our_ack_does_not_send_the_disc_into_the_peers_next_burst() {
    let mut net = quiet_session(420, &[]);
    let b = net.b();
    net.nodes[b].node.link.send_data(&data(5000, 420));
    let acking = |n: &Net| {
        matches!(&n.nodes[A].node.link.state,
            State::Connected(s) if matches!(s.phase, Phase::Sending { kind: Kind::Data, retry: false, .. }))
    };
    net.run_until(60.0, acking);
    let t0 = net.now;
    net.nodes[A].node.link.abort(t0);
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
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &via(&["LA3DDD"])).unwrap();
    let acking = |n: &Net| {
        matches!(&n.nodes[b].node.link.state,
            State::Connected(s) if matches!(s.phase, Phase::Sending { kind: Kind::ConnectAck, .. }))
    };
    net.run_until(30.0, acking);
    let t0 = net.now;
    net.nodes[b].node.link.abort(t0);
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
    let mut net = quiet_session(422, &[]);
    let id = session_id(&net);
    let other = id % 255 + 1;
    let t0 = net.now;
    let link = &mut net.nodes[A].node.link;
    link.set_listen(true);
    let turnaround = link.config().turnaround_s;
    let disc_s = link.modem.burst_seconds(0, 0) as f64;
    link.abort(t0);
    assert!(link.poll(t0, false).is_some_and(|b| b.header.kind == Kind::Disc), "no Disc");
    link.tx_done(t0 + disc_s);
    // LA9ZZZ calls, and A answers.
    let t = t0 + 5.0;
    link.on_burst(t, &connect_burst(Kind::ConnectReq, other, ("LA9ZZZ", "LA1AAA"), &[], false, 0));
    let ack = link.poll(t + turnaround, false).expect("no ConnectAck");
    assert_eq!(ack.header.kind, Kind::ConnectAck);
    link.tx_done(t + turnaround + 2.0);
    // LA9ZZZ ends its session.
    let disc =
        |id| RxBurst { header: Header { kind: Kind::Disc, ..probe(id, false, 0).header }, ..probe(id, false, 0) };
    let t = t + 5.0;
    link.on_burst(t, &disc(other));
    let ack = link.poll(t + turnaround, false).expect("LA9ZZZ's Disc got no DiscAck");
    assert_eq!((ack.header.kind, ack.header.session), (Kind::DiscAck, other));
    link.tx_done(t + turnaround + disc_s);
    assert!(matches!(link.state, State::Idle), "LA9ZZZ's session did not end");
    // The aborted session's peer, quiet until now, sends its keepalive.
    let t = t + 5.0;
    link.on_burst(t, &probe(id, false, 0));
    let answer = link.poll(t + turnaround, false).expect("the aborted session's burst got no answer");
    assert_eq!((answer.header.kind, answer.header.session), (Kind::Disc, id));
    link.tx_done(t + turnaround + disc_s);
    // LA9ZZZ missed the DiscAck and sends its Disc again.
    let t = t + 5.0;
    link.on_burst(t, &disc(other));
    let ack = link.poll(t + turnaround, false).expect("LA9ZZZ's repeated Disc got no DiscAck");
    assert_eq!((ack.header.kind, ack.header.session), (Kind::DiscAck, other));
}

/// The ABORT's Disc, held back by a busy channel, still goes after a later session has
/// come and gone meanwhile.
#[test]
fn the_abort_disc_still_goes_after_a_later_session_ends() {
    let mut net = quiet_session(423, &[]);
    let id = session_id(&net);
    let other = id % 255 + 1;
    let t0 = net.now;
    let link = &mut net.nodes[A].node.link;
    link.set_listen(true);
    let turnaround = link.config().turnaround_s;
    let disc_s = link.modem.burst_seconds(0, 0) as f64;
    link.abort(t0);
    assert!(link.poll(t0, true).is_none(), "the Disc went into a busy channel");
    // LA9ZZZ calls under the carrier, and ends its session at once.
    let t = t0 + 0.5;
    link.on_burst(t, &connect_burst(Kind::ConnectReq, other, ("LA9ZZZ", "LA1AAA"), &[], false, 0));
    assert!(link.poll(t + turnaround, true).is_some_and(|b| b.header.kind == Kind::ConnectAck), "no ConnectAck");
    link.tx_done(t + turnaround + 2.0);
    let disc =
        RxBurst { header: Header { kind: Kind::Disc, ..probe(other, false, 0).header }, ..probe(other, false, 0) };
    let t = t + 3.0;
    link.on_burst(t, &disc);
    assert!(link.poll(t + turnaround, true).is_some_and(|b| b.header.kind == Kind::DiscAck), "no DiscAck");
    link.tx_done(t + turnaround + disc_s);
    // The carrier ends.
    let t = t + 1.0;
    let sent = link.poll(t, false).expect("the ABORT's Disc never went");
    assert_eq!((sent.header.kind, sent.header.session), (Kind::Disc, id));
}

/// The ABORT's Disc is dropped only when a busy channel has held it back for the busy
/// timeout. Here the carrier ends just before that, while our new session owes its peer
/// an answer: the Disc waits for that exchange on the clear channel, and then goes.
#[test]
fn the_abort_disc_is_not_dropped_while_only_our_new_session_holds_it_back() {
    let mut net = quiet_session_with(425, &[], LinkConfig { busy_timeout_s: 0.0, ..LinkConfig::default() });
    let id = session_id(&net);
    let other = id % 255 + 1;
    let t0 = net.now;
    let link = &mut net.nodes[A].node.link;
    link.set_listen(true);
    let turnaround = link.config().turnaround_s;
    let limit = link.busy_timeout_s(0);
    link.abort(t0);
    assert!(link.poll(t0, true).is_none(), "the Disc went into a busy channel");
    // LA9ZZZ calls under the carrier.
    let t = t0 + 0.5;
    link.on_burst(t, &connect_burst(Kind::ConnectReq, other, ("LA9ZZZ", "LA1AAA"), &[], false, 0));
    assert!(link.poll(t + turnaround, true).is_some_and(|b| b.header.kind == Kind::ConnectAck), "no ConnectAck");
    link.tx_done(t + turnaround + 2.0);
    // The carrier lasts until just before the busy timeout. As it ends, LA9ZZZ's burst
    // arrives, and A answers it.
    let mut t = t0 + 3.0;
    while t < t0 + limit - 0.5 {
        assert!(link.poll(t, true).is_none(), "A sent into the carrier");
        t += 0.25;
    }
    link.on_burst(t, &probe(other, false, 0));
    let mut sent = Vec::new();
    while t < t0 + limit + 5.0 {
        t += 0.05;
        if let Some(b) = link.poll(t, false) {
            sent.push((b.header.kind, b.header.session));
            t += link.modem.burst_seconds(b.header.level, b.header.ncw as usize) as f64;
            link.tx_done(t);
        }
    }
    assert_eq!(sent.first(), Some(&(Kind::Data, other)), "A did not answer LA9ZZZ first: {sent:?}");
    assert!(sent.contains(&(Kind::Disc, id)), "the ABORT's Disc never went on the clear channel: {sent:?}");
}

/// Each burst of the aborted session keeps the answers going for the peer's retries
/// after it, past the window set at the ABORT, and no longer.
#[test]
fn each_burst_of_the_aborted_session_extends_the_answers() {
    let mut net = quiet_session(446, &[]);
    let id = session_id(&net);
    let t0 = net.now;
    let link = &mut net.nodes[A].node.link;
    let disc_s = link.modem.burst_seconds(0, 0) as f64;
    link.abort(t0);
    assert!(link.poll(t0, false).is_some_and(|b| b.header.kind == Kind::Disc), "no Disc");
    link.tx_done(t0 + disc_s);
    let until = link.aborted.as_ref().unwrap().window.unwrap().until;
    let retries = link.peer_retries_s(&link.aborted.as_ref().unwrap().route);
    let answered = |link: &mut Link, t: f64| answered_with_a_disc(link, id, t);
    let late = until - 5.0;
    assert!(answered(link, late), "a burst inside the window got no Disc");
    let extended = late + retries - 5.0;
    assert!(extended > until + 10.0, "the retries are too short for this test");
    assert!(answered(link, extended), "a burst within the retries after the last one got no Disc");
    assert!(!answered(link, extended + retries + 5.0), "a burst after the retries got a Disc");
}

/// The answers are extended for `max_retries` + 2 bursts at most: a station that keeps
/// sending on the aborted id, each burst within the retries after the last, is answered
/// until the window those bursts set runs out, and no longer.
#[test]
fn the_answers_are_extended_for_max_retries_plus_two_bursts() {
    let mut net = quiet_session(452, &[]);
    let id = session_id(&net);
    let t0 = net.now;
    let link = &mut net.nodes[A].node.link;
    let extends = link.config().max_retries + 2;
    let disc_s = link.modem.burst_seconds(0, 0) as f64;
    link.abort(t0);
    assert!(link.poll(t0, false).is_some_and(|b| b.header.kind == Kind::Disc), "no Disc");
    link.tx_done(t0 + disc_s);
    let until = link.aborted.as_ref().unwrap().window.unwrap().until;
    let retries = link.peer_retries_s(&link.aborted.as_ref().unwrap().route);
    let answered = |link: &mut Link, t: f64| answered_with_a_disc(link, id, t);
    // Each burst comes 5 s before the window the last one set runs out.
    let mut t = until - 5.0;
    for k in 0..extends {
        assert!(answered(link, t), "burst {k} got no Disc");
        t += retries - 5.0;
    }
    // The extensions are used up: this burst is answered, but does not extend.
    assert!(answered(link, t), "the burst after the last extension got no Disc");
    let t = t + retries - 5.0;
    assert!(!answered(link, t), "a burst past the last extended window got a Disc");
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
        net.nodes[A].node.on_burst(t, &ack);
        net.run_until(5.0, |n| n.now >= t + 2.0);
        net.nodes[A].node.on_burst(net.now, &probe(id, up, route));
        net.run_until(5.0, |n| n.now >= t + 4.0);
        let discs = sent_by(&net, A, Kind::Disc, t);
        assert!(discs.is_empty(), "via {digis:?}: A's Discs at {discs:.2?}");
    }
}

/// Hands `link` a burst of session `id` at `t`, and returns whether it answered with a
/// Disc of that session in the answer slot (which then goes on the air).
fn answered_with_a_disc(link: &mut Link, id: u8, t: f64) -> bool {
    let turnaround = link.config().turnaround_s;
    let disc_s = link.modem.burst_seconds(0, 0) as f64;
    link.on_burst(t, &probe(id, false, 0));
    let got = link.poll(t + turnaround, false);
    if got.is_some() {
        link.tx_done(t + turnaround + disc_s);
    }
    got.is_some_and(|b| b.header.kind == Kind::Disc && b.header.session == id)
}
