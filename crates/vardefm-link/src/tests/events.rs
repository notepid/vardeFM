//! The harness itself: the event log, and stepping by event.

use super::*;

fn connected(e: &Event) -> Option<u8> {
    match e {
        Event::Host { event: LinkEvent::Connected { .. }, session, .. } => *session,
        _ => None,
    }
}

/// A direct session from CONNECT to the end of an ABORT, event by event.
#[test]
fn the_log_follows_a_direct_session_in_order() {
    let mut net = Net::new(7, 0.0, 0.0);
    let b = net.b();
    net.connect(A, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    let e = net.expect_next(1.0, |e| {
        matches!(e, Event::HostIn { at: A, input: HostInput::Connect { .. }, accepted: true, .. })
    });
    assert_eq!(e.t(), 0.0);
    let e = net.expect_next(1.0, keyed(A, Kind::ConnectReq));
    let Event::Keyed { header, repeat: false, initiated: true, busy: false, info: Some(info), end, .. } = e else {
        panic!("{e:?}")
    };
    assert_eq!(info.retry, 0);
    net.expect_next(5.0, |e| matches!(e, Event::Unkeyed { from: A, t, .. } if *t >= end));
    let e = net.expect_next(1.0, heard(b, Kind::ConnectReq));
    assert!(matches!(e, Event::Heard { from: A, codewords_ok: 1, injected: false, .. }), "{e:?}");
    net.expect_next(1.0, host(b, LinkEvent::Pending));
    let e = net.expect_next(1.0, |e| connected(e).is_some());
    assert!(matches!(e, Event::Host { at, .. } if at == b));
    assert_eq!(connected(&e), Some(header.session));
    // The ConnectAck answers: not initiated, and sent though the channel is still busy.
    let e = net.expect_next(1.0, keyed(b, Kind::ConnectAck));
    assert!(matches!(e, Event::Keyed { initiated: false, busy: true, info: Some(_), .. }), "{e:?}");
    net.expect(5.0, heard(A, Kind::ConnectAck));
    let e = net.expect_next(1.0, |e| connected(e).is_some());
    assert!(matches!(e, Event::Host { at: A, .. }) && connected(&e) == Some(header.session));

    net.write(A, &data(300, 7));
    net.expect_next(
        1.0,
        |e| matches!(e, Event::HostIn { at: A, input: HostInput::Data(d), accepted: true, .. } if d.len() == 300),
    );
    net.expect_next(1.0, host(A, LinkEvent::Buffer(300)));
    let e = net.expect_next(5.0, keyed(A, Kind::Data));
    assert!(matches!(e, Event::Keyed { initiated: true, busy: false, .. }), "{e:?}");
    net.expect(5.0, host(b, LinkEvent::Data(data(300, 7))));
    net.expect(5.0, host(A, LinkEvent::Buffer(0)));

    net.abort(A);
    net.write(A, b"late");
    // Each input is followed at once by the host events it caused.
    net.expect_next(1.0, |e| matches!(e, Event::HostIn { at: A, input: HostInput::Abort, accepted: true, .. }));
    net.expect_next(1.0, host(A, LinkEvent::Disconnected));
    net.expect_next(1.0, |e| matches!(e, Event::HostIn { at: A, input: HostInput::Data(_), accepted: false, .. }));
    net.expect_next(5.0, keyed(A, Kind::Disc));
    net.expect(5.0, keyed(b, Kind::DiscAck));
    net.expect(5.0, heard(A, Kind::DiscAck));
    net.expect_next(1.0, |e| matches!(e, Event::AbortEnded { at: A, .. }));
    assert!(net.both_idle());
}

/// Each reason a burst does not get through is logged as such.
#[test]
fn lost_bursts_are_logged_with_their_reason() {
    let lost = |why: Lost| move |e: &Event| matches!(e, Event::Lost { why: w, .. } if *w == why);
    // Scripted.
    let mut net = Net::new(8, 0.0, 0.0);
    let b = net.b();
    net.lose_next = Some((A, b));
    net.connect(A, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    let e = net.expect(5.0, lost(Lost::Scripted));
    assert!(matches!(e, Event::Lost { to, from: A, header, .. } if to == b && header.kind == Kind::ConnectReq));
    // Collision: a carrier at B while A's request is on the air.
    let mut net = Net::new(9, 0.0, 0.0);
    net.connect(A, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    net.expect(1.0, keyed(A, Kind::ConnectReq));
    net.carrier(b, net.now, net.now + 0.5);
    net.expect(5.0, lost(Lost::Collision));
    // Off.
    let mut net = Net::new(10, 0.0, 0.0);
    net.nodes[b].dead = true;
    net.connect(A, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    net.expect(5.0, lost(Lost::Off));
    // Random.
    let mut net = Net::new(11, 1.0, 0.0);
    net.connect(A, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    net.expect(5.0, lost(Lost::Random));
}

/// A repeat is logged as such, with no `TxInfo`, and is never initiated.
#[test]
fn a_digipeater_repeat_is_logged_as_a_repeat() {
    let mut net = Net::chain(12, 0.0, &["LA3DDD"], LinkConfig::default());
    net.connect(A, "LA1AAA", "LA2BBB-1", &["LA3DDD"]).unwrap();
    net.expect(5.0, heard(1, Kind::ConnectReq));
    let e = net.expect(5.0, keyed(1, Kind::ConnectReq));
    assert!(matches!(e, Event::Keyed { repeat: true, initiated: false, info: None, .. }), "{e:?}");
}

/// `inject` and `carrier` go into the log. A DiscAck to a closed session's repeated
/// Disc goes out from an idle link, and is an answer, not initiated.
#[test]
fn injected_bursts_and_carriers_are_logged() {
    let mut net = quiet_session(13, &[]);
    let b = net.b();
    net.disconnect(A);
    net.expect(10.0, host(b, LinkEvent::Disconnected));
    net.run_until(10.0, |n| n.both_idle() && n.nodes.iter().all(|x| x.tx.is_none()));
    let Some(Event::Keyed { header: disc, .. }) = net.log.iter().find(|e| keyed(A, Kind::Disc)(e)).cloned() else {
        panic!("no Disc")
    };
    let rx = RxBurst { header: disc, payload: Vec::new(), snr_db: 30.0, end_sample: 0, level: Default::default() };
    net.inject(b, A, &rx);
    let e = net.expect_next(1.0, heard(b, Kind::Disc));
    assert!(matches!(e, Event::Heard { from: A, injected: true, .. }), "{e:?}");
    let e = net.expect_next(1.0, keyed(b, Kind::DiscAck));
    assert!(matches!(e, Event::Keyed { initiated: false, info: Some(_), .. }), "{e:?}");
    assert!(net.nodes[b].node.link.is_idle());

    let (start, end) = (net.now + 5.0, net.now + 6.0);
    net.carrier(A, start, end);
    let now = net.now;
    let e = net.expect(1.0, |e| matches!(e, Event::Carrier { .. }));
    assert!(matches!(e, Event::Carrier { t, from: A, start: s, end: e } if t == now && s == start && e == end));
}

/// Stepping the clock by other means than `next_event` and its kin passes the events
/// of those steps, so `expect` only finds what comes after.
#[test]
fn run_until_passes_the_events_it_steps_over() {
    let mut net = Net::new(14, 0.0, 0.0);
    net.connect(A, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    net.run_until(60.0, |n| n.both_connected());
    net.write(A, b"hello");
    let e = net.next_event(1.0);
    assert!(matches!(e, Event::HostIn { at: A, input: HostInput::Data(_), .. }), "{e:?}");
    net.step();
    assert_eq!(net.cursor, net.log.len());
}

/// The panic message of `f`, which must panic.
fn panic_message(f: impl FnOnce()) -> String {
    let err = std::panic::catch_unwind(std::panic::AssertUnwindSafe(f)).expect_err("did not panic");
    err.downcast_ref::<String>().cloned().or_else(|| err.downcast_ref::<&str>().map(|s| s.to_string())).unwrap()
}

/// Stepping by event fails within its limit, and says what happened meanwhile.
#[test]
fn stepping_by_event_fails_with_the_events_it_saw() {
    // Nothing happens on an idle net.
    let msg = panic_message(|| {
        Net::new(15, 0.0, 0.0).next_event(1.0);
    });
    assert!(msg.contains("no event within 1 s"), "{msg}");
    let msg = panic_message(|| {
        Net::new(15, 0.0, 0.0).expect(1.0, |_| true);
    });
    assert!(msg.contains("no such event within 1 s") && msg.contains("(no events)"), "{msg}");
    // The wrong next event: it is printed, with the ones before it.
    let msg = panic_message(|| {
        let mut net = Net::new(15, 0.0, 0.0);
        net.connect(A, "LA1AAA", "LA2BBB-1", &[]).unwrap();
        net.expect_next(1.0, |_| true);
        net.expect_next(1.0, keyed(A, Kind::Data));
    });
    assert!(msg.contains("unexpected event"), "{msg}");
    assert!(msg.contains("A host -> Connect LA2BBB-1") && msg.contains("A keyed ConnectReq"), "{msg}");
    // No matching event: the ones passed on the way are printed.
    let msg = panic_message(|| {
        let mut net = Net::new(15, 0.0, 0.0);
        net.connect(A, "LA1AAA", "LA2BBB-1", &[]).unwrap();
        net.expect(5.0, keyed(A, Kind::Data));
    });
    assert!(msg.contains("no such event within 5 s"), "{msg}");
    assert!(msg.contains("A keyed ConnectReq") && msg.contains("B heard ConnectReq"), "{msg}");
}

/// When several reasons apply, the first in the order of the checks is logged:
/// scripted, switched off, collision, random.
#[test]
fn a_lost_burst_is_logged_with_the_first_reason_that_applies() {
    let why = |net: &mut Net| match net.expect(5.0, |e| matches!(e, Event::Lost { .. })) {
        Event::Lost { why, .. } => why,
        _ => unreachable!(),
    };
    // (seed, burst loss, script the loss, switch B off, carrier at B): the reason.
    let cases = [
        (16, 0.0, true, true, false, Lost::Scripted),
        (17, 0.0, false, true, true, Lost::Off),
        (18, 1.0, false, false, true, Lost::Collision),
    ];
    for (seed, burst_loss, scripted, off, carrier, want) in cases {
        let mut net = Net::new(seed, burst_loss, 0.0);
        let b = net.b();
        if scripted {
            net.lose_next = Some((A, b));
        }
        net.nodes[b].dead = off;
        net.connect(A, "LA1AAA", "LA2BBB-1", &[]).unwrap();
        net.expect(1.0, keyed(A, Kind::ConnectReq));
        if carrier {
            net.carrier(b, net.now, net.now + 0.5);
        }
        assert_eq!(why(&mut net), want, "seed {seed}");
        if scripted {
            assert_eq!(net.lose_next, None, "seed {seed}: a scripted loss is used once");
        }
    }
}

/// Retries carry their number in `info`, the connect requests' too, and are initiated.
#[test]
fn retries_are_numbered_in_the_log() {
    let retries = |log: &[Event], from: usize, kind: Kind| -> Vec<u32> {
        log.iter()
            .filter_map(|e| match e {
                Event::Keyed { from: f, header, initiated: true, info: Some(i), .. }
                    if *f == from && header.kind == kind =>
                {
                    Some(i.retry)
                }
                _ => None,
            })
            .collect()
    };
    let cfg = LinkConfig::default();
    let mut net = Net::new(19, 0.0, 0.0);
    let b = net.b();
    net.nodes[b].dead = true;
    net.connect(A, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    net.expect(120.0, host(A, LinkEvent::Disconnected));
    assert_eq!(retries(&net.log, A, Kind::ConnectReq), (0..cfg.connect_attempts).collect::<Vec<_>>());

    let mut net = quiet_session(19, &[]);
    let b = net.b();
    net.nodes[b].dead = true;
    let from = net.log.len();
    net.write(A, b"anyone?");
    net.expect(300.0, host(A, LinkEvent::Disconnected));
    assert_eq!(retries(&net.log[from..], A, Kind::Data), (0..=cfg.max_retries).collect::<Vec<_>>());
}

/// An unanswered abort ends once its Discs are used up: after the last of them, and
/// the host hears nothing more.
#[test]
fn abort_ended_is_logged_when_the_discs_are_used_up() {
    let mut net = quiet_session(20, &[]);
    let b = net.b();
    net.nodes[b].dead = true;
    let from = net.log.len();
    net.abort(A);
    net.expect(60.0, |e| matches!(e, Event::AbortEnded { at: A, .. }));
    let discs = net.log[from..].iter().filter(|e| keyed(A, Kind::Disc)(e)).count();
    assert_eq!(discs, MAX_DISC_TRIES as usize);
    let last_disc = net.log[from..].iter().rposition(|e| keyed(A, Kind::Disc)(e)).unwrap();
    let ended = net.log[from..].iter().position(|e| matches!(e, Event::AbortEnded { .. })).unwrap();
    assert!(last_disc < ended, "the abort ended before its last Disc");
    assert!(net.nodes[A].node.link.is_idle());
    let t = net.now;
    net.run_until(10.0, |n| n.now > t + 5.0);
    assert_eq!(disconnects(&net, A), 1);
}

/// An abort held back by a busy channel ends at its deadline, with no Disc sent. Its
/// parting Disc goes out once the channel is clear, and is initiated: the link is idle
/// by then.
#[test]
fn abort_ended_is_logged_at_the_deadline_and_the_parting_disc_is_initiated() {
    let mut net = quiet_session(21, &[]);
    let b = net.b();
    net.nodes[b].dead = true;
    let route = Route { digis: Vec::new(), caller: true };
    let deadline = net.nodes[A].node.link.abort_s(&route);
    let t0 = net.now;
    net.carrier(b, t0 - 0.2, t0 + deadline + 5.0);
    net.abort(A);
    let ended = net.expect(deadline + 1.0, |e| matches!(e, Event::AbortEnded { at: A, .. }));
    assert!(!net.log.iter().any(|e| keyed(A, Kind::Disc)(e) && e.t() >= t0), "a Disc went out under the carrier");
    assert!(ended.t() >= t0 + deadline, "ended {:.2} s after the ABORT", ended.t() - t0);
    let e = net.expect(30.0, keyed(A, Kind::Disc));
    assert!(matches!(e, Event::Keyed { initiated: true, busy: false, info: Some(_), .. }), "{e:?}");
    assert!(e.t() >= t0 + deadline + 5.0, "the parting Disc went out under the carrier");
    assert!(net.nodes[A].node.link.is_idle());
}

/// A DiscAck still owed to a closed session goes out first when the host's CONNECT has
/// already put the link in `Connecting`: it is an answer, the ConnectReq after it is not.
#[test]
fn a_disc_ack_sent_while_connecting_is_not_initiated() {
    let mut net = quiet_session(22, &[]);
    let b = net.b();
    net.disconnect(A);
    net.run_until(10.0, |n| n.both_idle() && n.nodes.iter().all(|x| x.tx.is_none()));
    let Some(Event::Keyed { header: disc, .. }) = net.log.iter().find(|e| keyed(A, Kind::Disc)(e)).cloned() else {
        panic!("no Disc")
    };
    let rx = RxBurst { header: disc, payload: Vec::new(), snr_db: 30.0, end_sample: 0, level: Default::default() };
    net.inject(b, A, &rx);
    net.connect(b, "LA2BBB-1", "LA1AAA", &[]).unwrap();
    assert!(matches!(net.nodes[b].node.link.state, State::Connecting { .. }));
    let e = net.expect(1.0, keyed(b, Kind::DiscAck));
    assert!(matches!(e, Event::Keyed { initiated: false, .. }), "{e:?}");
    let e = net.expect(5.0, keyed(b, Kind::ConnectReq));
    assert!(matches!(e, Event::Keyed { initiated: true, .. }), "{e:?}");
}

/// Host events are logged right after the call that caused them, and `Host.session` is
/// read then: a call ABORTed before the next step keeps its session id in the log.
#[test]
fn host_events_follow_the_call_that_caused_them() {
    let mut net = Net::new(30, 0.0, 0.0);
    let b = net.b();
    net.step();
    net.inject(b, A, &connect_burst(Kind::ConnectReq, 42, ("LA1AAA", "LA2BBB-1"), &[], false, 0));
    net.expect_next(1.0, heard(b, Kind::ConnectReq));
    net.expect_next(1.0, host(b, LinkEvent::Pending));
    let e = net.expect_next(1.0, |e| connected(e).is_some());
    assert!(matches!(e, Event::Host { at, session: Some(42), .. } if at == b), "{e:?}");
    net.abort(b);
    net.expect_next(1.0, |e| matches!(e, Event::HostIn { input: HostInput::Abort, .. }));
    net.expect_next(1.0, host(b, LinkEvent::Disconnected));
}

/// An abort that ends when its DiscAck has gone out (both ends aborted, so each answers
/// the other's Disc) is logged right after that burst ends.
#[test]
fn abort_ended_is_logged_after_a_disc_ack_goes_out() {
    let mut net = quiet_session(30, &[]);
    let b = net.b();
    net.abort(A);
    net.abort(b);
    let end = |at: usize| move |e: &Event| matches!(e, Event::AbortEnded { at: x, .. } if *x == at);
    let mut after_ack = false;
    for at in [A, b] {
        net.run_until(60.0, |n| !n.aborting(at));
        let i = net.log.iter().position(end(at)).expect("no AbortEnded");
        let prev = &net.log[i - 1];
        let ack_ended = matches!(prev, Event::Unkeyed { from, .. } if *from == at)
            && net.log[..i]
                .iter()
                .rev()
                .find(|e| matches!(e, Event::Keyed { from, .. } if *from == at))
                .is_some_and(|e| keyed(at, Kind::DiscAck)(e));
        after_ack |= ack_ended;
    }
    assert!(after_ack, "neither abort ended on its own DiscAck:\n{}", net.describe(..));
}

/// Data written after DISCONNECT is taken until the first Disc goes out, then refused.
#[test]
fn data_is_refused_once_the_disc_has_gone_out() {
    let mut net = quiet_session(31, &[]);
    let accepted =
        |net: &mut Net| match net.expect(1.0, |e| matches!(e, Event::HostIn { input: HostInput::Data(_), .. })) {
            Event::HostIn { accepted, .. } => accepted,
            _ => unreachable!(),
        };
    net.disconnect(A);
    net.write(A, b"before");
    assert!(accepted(&mut net), "data after DISCONNECT, before the Disc, refused");
    net.expect(30.0, keyed(A, Kind::Disc));
    assert!(net.nodes[A].node.link.is_connected());
    net.write(A, b"after");
    assert!(!accepted(&mut net), "data after the Disc taken");
}

/// `codewords_ok` counts the codewords the link can use: not those lost on the air, nor
/// those a digipeater marked void.
#[test]
fn codewords_ok_counts_only_usable_codewords() {
    let mut net = quiet_session(32, &[]);
    let b = net.b();
    let State::Connected(s) = &net.nodes[b].node.link.state else { panic!("B not connected") };
    let header = Header { kind: Kind::Data, session: s.id, ncw: 3, level: 1, ..Header::default() };
    let cw = || vec![0u8; Modem::payload_bytes(1)];
    let payload = vec![Some(cw()), None, Some(super::wire::void_codeword(1))];
    let rx = RxBurst { header, payload, snr_db: 30.0, end_sample: 0, level: Default::default() };
    net.inject(b, A, &rx);
    let e = net.expect(1.0, heard(b, Kind::Data));
    assert!(matches!(e, Event::Heard { codewords_ok: 1, .. }), "{e:?}");
    // On the air: every codeword lost.
    let mut net = Net::new(33, 0.0, 1.0);
    net.connect(A, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    let e = net.expect(5.0, heard(b, Kind::ConnectReq));
    assert!(matches!(e, Event::Heard { codewords_ok: 0, .. }), "{e:?}");
}
