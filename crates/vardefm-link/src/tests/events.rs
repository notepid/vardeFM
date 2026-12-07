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
    net.expect_next(1.0, |e| matches!(e, Event::HostIn { at: A, input: HostInput::Abort, accepted: true, .. }));
    net.expect_next(1.0, |e| matches!(e, Event::HostIn { at: A, input: HostInput::Data(_), accepted: false, .. }));
    net.expect_next(1.0, host(A, LinkEvent::Disconnected));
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
    let e = net.expect(5.0, |e| matches!(e, Event::Carrier { .. }));
    assert!(matches!(e, Event::Carrier { t, from: A, end: e, .. } if t == start && e == end));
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
