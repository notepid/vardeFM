//! An aborted call: its caller's retries are refused, other calls are not.

use super::*;

/// The called station's session id, once B has taken A's call.
fn called_id(net: &Net) -> u8 {
    match &net.nodes[net.b()].node.link.state {
        State::Connected(s) => s.id,
        _ => panic!("B has no session"),
    }
}

/// B, listening, takes A's call and ABORTs it while its ConnectAck is due, so the caller
/// never heard B. A keeps retrying its ConnectReq for its call window: B, still
/// listening, does not take those retries as a new call, and sends nothing.
#[test]
fn an_aborted_call_is_not_taken_again_while_listening() {
    let mut net = Net::chain(320, 0.0, &[], LinkConfig::default());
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
    net.run_until(200.0, |n| n.nodes[A].node.link.is_idle() || n.both_connected());
    let again: Vec<_> = net.nodes[b].events[ev0..]
        .iter()
        .filter(|e| matches!(e, LinkEvent::Connected { .. } | LinkEvent::Pending))
        .collect();
    assert!(again.is_empty(), "B took the aborted call again: {again:?}");
    let sent: Vec<_> = net.sent.iter().filter(|&&(from, start, ..)| from == b && start >= t0).collect();
    assert!(sent.is_empty(), "B sent after its ABORT: {sent:.2?}");
}

/// As above, but B's ConnectAck went out and was lost, so the caller, still connecting,
/// retries. B sends its ABORT's one Disc (which a station still connecting ignores),
/// does not answer the retries, and does not take the call again.
#[test]
fn an_aborted_call_is_not_taken_again_after_its_discs() {
    let cfg = LinkConfig { connect_attempts: 10, ..LinkConfig::default() };
    let mut net = Net::chain(321, 0.0, &[], cfg);
    let b = net.b();
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    net.lose_next = Some((b, A));
    // Until B's ConnectAck has ended and been lost on its way to A.
    net.run_until(30.0, |n| n.lose_next.is_none() && n.nodes[b].tx.is_none());
    assert_eq!(sent_by(&net, b, Kind::ConnectAck, 0.0).len(), 1, "the lost burst was not B's ConnectAck");
    let t0 = net.now;
    let ev0 = net.nodes[b].events.len();
    net.nodes[b].node.link.abort(t0);
    net.run_until(300.0, |n| n.nodes[A].node.link.is_idle() || n.both_connected());
    let discs = sent_by(&net, b, Kind::Disc, t0);
    assert_eq!(discs.len(), 1, "B's Discs at {discs:.2?}");
    let again: Vec<_> = net.nodes[b].events[ev0..]
        .iter()
        .filter(|e| matches!(e, LinkEvent::Connected { .. } | LinkEvent::Pending))
        .collect();
    assert!(again.is_empty(), "B took the aborted call again: {again:?}");
    assert!(sent_by(&net, b, Kind::ConnectAck, t0).is_empty(), "B sent a ConnectAck after ABORT");
}

/// B ABORTs A's call before answering it. Within the call window a ConnectReq with the
/// aborted id is ignored, but a new call from the same caller (a new id) connects; so
/// does the aborted id once the window is over.
#[test]
fn after_an_aborted_call_a_new_call_still_connects() {
    let mut net = Net::chain(322, 0.0, &[], LinkConfig::default());
    let b = net.b();
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    let acking = |n: &Net| {
        matches!(&n.nodes[b].node.link.state,
            State::Connected(s) if matches!(s.phase, Phase::Respond { kind: Kind::ConnectAck, .. }))
    };
    net.run_until(30.0, acking);
    let id = called_id(&net);
    let t0 = net.now;
    let window = net.nodes[b].node.link.connect_window_s(0);
    net.nodes[b].node.link.abort(t0);
    let connected = |link: &mut Link, now: f64, id: u8| {
        let ev0 = link.events.len();
        link.on_burst(now, &connect_burst(Kind::ConnectReq, id, ("LA1AAA", "LA2BBB-1"), &[], false, 0));
        let took = link.events[ev0..].iter().any(|e| matches!(e, LinkEvent::Connected { .. }));
        if took {
            link.abort(now);
        }
        took
    };
    let link = &mut net.nodes[b].node.link;
    assert!(!connected(link, t0 + 1.0, id), "the aborted id was taken again within the call window");
    assert!(connected(link, t0 + window + 1.0, id), "the aborted id was still refused after the call window");
    let other = id.wrapping_add(1).max(1);
    assert!(connected(link, t0 + window + 2.0, other), "a new call (id {other}) from the same caller did not connect");
}

/// B, listening as `mycalls`, takes A's direct call to LA2BBB-1 and ABORTs it while its
/// ConnectAck is due, so A never heard B. Returns the net, the aborted session id and
/// the time of the ABORT.
fn aborted_call(seed: u32, mycalls: &[&str]) -> (Net, u8, f64) {
    let mut net = Net::chain(seed, 0.0, &[], LinkConfig::default());
    let b = net.b();
    net.nodes[b].node.link.set_mycalls(mycalls.iter().map(|c| c.to_string()).collect());
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    let acking = |n: &Net| {
        matches!(&n.nodes[b].node.link.state,
            State::Connected(s) if matches!(s.phase, Phase::Respond { kind: Kind::ConnectAck, .. }))
    };
    net.run_until(30.0, acking);
    let id = called_id(&net);
    let t0 = net.now;
    net.nodes[b].node.link.abort(t0);
    (net, id, t0)
}

/// Hands B's link `req` at `now`, and returns whether B took it as a new call, from
/// `source` to `destination`.
fn takes_call(net: &mut Net, now: f64, req: &RxBurst, source: &str, destination: &str) -> bool {
    let b = net.b();
    let link = &mut net.nodes[b].node.link;
    let ev0 = link.events.len();
    link.on_burst(now, req);
    link.events[ev0..]
        .iter()
        .any(|e| matches!(e, LinkEvent::Connected { source: s, destination: d } if s == source && d == destination))
}

/// The refusal of an aborted call outlasts another session: B aborts A's call, then
/// takes LA9ZZZ's call, which ends at once on LA9ZZZ's Disc. Within A's call window,
/// A's retry of the aborted call is still refused. A is switched off, so only the
/// retry handed to B arrives.
#[test]
fn an_aborted_call_stays_refused_after_another_session_ends() {
    let (mut net, id, t0) = aborted_call(380, &["LA2BBB-1"]);
    let b = net.b();
    net.nodes[A].dead = true;
    let other = id % 255 + 1;
    let call = connect_burst(Kind::ConnectReq, other, ("LA9ZZZ", "LA2BBB-1"), &[], false, 0);
    net.run_until(10.0, |n| n.now >= t0 + 1.0);
    let now = net.now;
    assert!(takes_call(&mut net, now, &call, "LA9ZZZ", "LA2BBB-1"), "LA9ZZZ's call was refused");
    let disc = Header { kind: Kind::Disc, session: other, ..Header::default() };
    let disc = RxBurst { header: disc, payload: Vec::new(), snr_db: 30.0, end_sample: 0, level: Default::default() };
    net.nodes[b].node.link.on_burst(net.now, &disc);
    net.run_until(10.0, |n| matches!(n.nodes[b].node.link.state, State::Idle));
    let window = net.nodes[b].node.link.connect_window_s(0);
    assert!(net.now < t0 + window, "LA9ZZZ's session ended {:.2} s after the ABORT, past the window", net.now - t0);
    let retry = connect_burst(Kind::ConnectReq, id, ("LA1AAA", "LA2BBB-1"), &[], false, 0);
    let now = net.now;
    assert!(
        !takes_call(&mut net, now, &retry, "LA1AAA", "LA2BBB-1"),
        "A's retry of the aborted call {id} was taken {:.2} s after the ABORT, after LA9ZZZ's session ended",
        now - t0
    );
}

/// The refusal of an aborted call outlasts our own aborted call: B aborts A's call,
/// then calls LA9ZZZ and ABORTs that session once connected. Within A's call window,
/// A's retry of the aborted call is still refused. A is switched off, and LA9ZZZ never
/// answers the Discs.
#[test]
fn an_aborted_call_stays_refused_after_our_own_aborted_call() {
    let (mut net, id, t0) = aborted_call(390, &["LA2BBB-1"]);
    let b = net.b();
    net.nodes[A].dead = true;
    net.run_until(10.0, |n| n.now >= t0 + 1.0);
    let t1 = net.now;
    net.nodes[b].node.link.connect(t1, "LA2BBB-1", "LA9ZZZ", &[]).unwrap();
    let State::Connecting { session, .. } = &net.nodes[b].node.link.state else { panic!("B not connecting") };
    let other = *session;
    assert_ne!(other, id);
    net.run_until(10.0, |n| n.now >= t1 + 1.5);
    let ack = connect_burst(Kind::ConnectAck, other, ("LA2BBB-1", "LA9ZZZ"), &[], false, 0);
    let now = net.now;
    net.nodes[b].node.link.on_burst(now, &ack);
    assert!(
        matches!(&net.nodes[b].node.link.state, State::Connected(s) if s.route.caller),
        "B did not connect to LA9ZZZ as the caller"
    );
    let now = net.now;
    net.nodes[b].node.link.abort(now);
    net.run_until(30.0, |n| matches!(n.nodes[b].node.link.state, State::Idle));
    let window = net.nodes[b].node.link.connect_window_s(0);
    let now = net.now;
    assert!(now < t0 + window, "B's own abort ended {:.2} s after the first ABORT, past the window", now - t0);
    let retry = connect_burst(Kind::ConnectReq, id, ("LA1AAA", "LA2BBB-1"), &[], false, 0);
    assert!(
        !takes_call(&mut net, now, &retry, "LA1AAA", "LA2BBB-1"),
        "A's retry of the aborted call {id} was taken {:.2} s after its ABORT, after B's own aborted call",
        now - t0
    );
}

// The refusal of an aborted call is for that call only. Each test below changes one
// of the things it matches (our call sign, the caller, the route) and keeps the
// aborted session id, within the caller's call window: that is a new call, and
// connects.

#[test]
fn a_call_to_our_other_call_sign_with_the_aborted_id_connects() {
    let (mut net, id, t0) = aborted_call(332, &["LA2BBB-1", "LA2BBB-2"]);
    let req = connect_burst(Kind::ConnectReq, id, ("LA1AAA", "LA2BBB-2"), &[], false, 0);
    assert!(
        takes_call(&mut net, t0 + 1.0, &req, "LA1AAA", "LA2BBB-2"),
        "a call to LA2BBB-2 with the aborted id {id} was refused"
    );
}

#[test]
fn a_call_from_another_caller_with_the_aborted_id_connects() {
    let (mut net, id, t0) = aborted_call(340, &["LA2BBB-1"]);
    let req = connect_burst(Kind::ConnectReq, id, ("LA9ZZZ", "LA2BBB-1"), &[], false, 0);
    assert!(
        takes_call(&mut net, t0 + 1.0, &req, "LA9ZZZ", "LA2BBB-1"),
        "LA9ZZZ's call with the aborted id {id} was refused"
    );
}

#[test]
fn a_call_over_another_route_with_the_aborted_id_connects() {
    let (mut net, id, t0) = aborted_call(341, &["LA2BBB-1"]);
    // As it arrives through one digipeater, repeated once (route field 2).
    let req = connect_burst(Kind::ConnectReq, id, ("LA1AAA", "LA2BBB-1"), &["LA3DDD"], false, 2);
    assert!(
        takes_call(&mut net, t0 + 1.0, &req, "LA1AAA", "LA2BBB-1"),
        "the aborted caller's call via LA3DDD with the aborted id {id} was refused"
    );
    // The same call made direct is the aborted call's retry, and is refused.
    let mut net = aborted_call(341, &["LA2BBB-1"]).0;
    let direct = connect_burst(Kind::ConnectReq, id, ("LA1AAA", "LA2BBB-1"), &[], false, 0);
    assert!(!takes_call(&mut net, t0 + 1.0, &direct, "LA1AAA", "LA2BBB-1"), "the aborted call was taken again");
}

/// A called station whose peer starts a new call to it, under a new id and over the
/// session's path, takes that call: the peer has left the old session. A ConnectReq with
/// a new id from anyone else, to another of our call signs, or over another path,
/// changes nothing.
#[test]
fn a_new_call_from_our_peer_ends_our_session() {
    let mut net = quiet_session(412, &[]);
    let b = net.b();
    net.nodes[b].node.link.set_mycalls(vec!["LA2BBB-1".into(), "LA2BBB-2".into()]);
    let old = called_id(&net);
    let other = old % 255 + 1;
    let now = net.now;
    for (src, dst, digis, route) in [
        ("LA9ZZZ", "LA2BBB-1", &[][..], 0),
        ("LA1AAA", "LA2BBB-2", &[][..], 0),
        // Through a digipeater, as it arrives once repeated (route field 2).
        ("LA1AAA", "LA2BBB-1", &["LA3DDD"][..], 2),
    ] {
        let req = connect_burst(Kind::ConnectReq, other, (src, dst), digis, false, route);
        assert!(!takes_call(&mut net, now, &req, src, dst), "{src} to {dst} via {digis:?} was taken");
        assert_eq!(called_id(&net), old, "{src} to {dst} via {digis:?} ended the session");
    }
    let req = connect_burst(Kind::ConnectReq, other, ("LA1AAA", "LA2BBB-1"), &[], false, 0);
    assert!(takes_call(&mut net, now, &req, "LA1AAA", "LA2BBB-1"), "our peer's new call was not taken");
    assert_eq!(called_id(&net), other);
    assert_eq!(net.nodes[b].node.link.events.iter().filter(|e| **e == LinkEvent::Disconnected).count(), 1);
}

/// With LISTEN off, our peer's new call still ends the session, as the peer has left it,
/// but is not taken.
#[test]
fn a_new_call_from_our_peer_ends_our_session_with_listen_off() {
    let mut net = quiet_session(413, &[]);
    let b = net.b();
    net.nodes[b].node.link.set_listen(false);
    let other = called_id(&net) % 255 + 1;
    let req = connect_burst(Kind::ConnectReq, other, ("LA1AAA", "LA2BBB-1"), &[], false, 0);
    let link = &mut net.nodes[b].node.link;
    let ev0 = link.events.len();
    link.on_burst(net.now, &req);
    let events = &link.events[ev0..];
    assert_eq!(events, [LinkEvent::Disconnected], "events on the redial: {events:?}");
    assert!(matches!(link.state, State::Idle));
}

/// As above, from the caller's side, through two digipeaters: the peer's new call lists
/// the path from the peer, so it must be ours reversed. The path in our order is another
/// path, and changes nothing.
#[test]
fn a_new_call_from_the_called_peer_must_come_over_our_path_reversed() {
    let digis = ["LA3DDD", "LA4EEE"];
    let mut net = quiet_session(414, &digis);
    net.nodes[A].node.link.set_listen(true);
    let old = session_id(&net);
    let other = old % 255 + 1;
    let now = net.now;
    let take = |net: &mut Net, path: &[&str]| {
        let link = &mut net.nodes[A].node.link;
        let ev0 = link.events.len();
        // As it arrives once both digipeaters have repeated it (route field 3).
        link.on_burst(now, &connect_burst(Kind::ConnectReq, other, ("LA2BBB-1", "LA1AAA"), path, false, 3));
        link.events[ev0..].iter().any(|e| matches!(e, LinkEvent::Connected { .. }))
    };
    assert!(!take(&mut net, &digis), "the call over our path in our order was taken");
    assert_eq!(session_id(&net), old, "the call over our path in our order ended the session");
    assert!(take(&mut net, &["LA4EEE", "LA3DDD"]), "the call over our path reversed was not taken");
    let State::Connected(s) = &net.nodes[A].node.link.state else { panic!("A is not connected") };
    assert_eq!((s.id, s.route.caller), (other, false));
}

/// A redial over our path reversed counts only as it arrives after every digipeater: a
/// copy heard directly from the caller, or after the first digipeater, is not the
/// peer's call to us, and leaves the session alone.
#[test]
fn a_redial_heard_part_way_along_the_path_changes_nothing() {
    let digis = ["LA3DDD", "LA4EEE"];
    let mut net = quiet_session(449, &digis);
    net.nodes[A].node.link.set_listen(true);
    let old = session_id(&net);
    let other = old % 255 + 1;
    let now = net.now;
    for route in [0, 1, 2] {
        let link = &mut net.nodes[A].node.link;
        link.on_burst(
            now,
            &connect_burst(Kind::ConnectReq, other, ("LA2BBB-1", "LA1AAA"), &["LA4EEE", "LA3DDD"], false, route),
        );
        assert_eq!(session_id(&net), old, "route field {route}: the redial ended the session");
    }
}

/// The redial rule cannot be set off by a request older than the session it would end.
/// A's host gives up a call just as its ConnectReq has gone out, and calls again under
/// a new id. A digipeater repeats each request one turnaround after hearing it, busy
/// channel or not, so the older request always reaches B first: B takes it, then takes
/// the newer one in its place, and the session on the newer id stays up.
#[test]
fn a_given_up_call_reaches_the_called_station_before_the_redial() {
    for digis in [&[][..], &["LA3DDD"][..], &["LA3DDD", "LA4EEE"][..]] {
        for seed in 426..431u32 {
            let case = format!("via {digis:?}, seed {seed}");
            let mut net = Net::chain(seed, 0.0, digis, LinkConfig { keepalive_s: 600.0, ..LinkConfig::default() });
            let b = net.b();
            net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &via(digis)).unwrap();
            net.run_until(10.0, |n| !sent_by(n, A, Kind::ConnectReq, 0.0).is_empty() && n.nodes[A].tx.is_none());
            let State::Connecting { session: first, .. } = net.nodes[A].node.link.state else {
                panic!("{case}: A is not connecting")
            };
            let t0 = net.now;
            net.nodes[A].node.link.abort(t0);
            net.nodes[A].node.link.connect(t0, "LA1AAA", "LA2BBB-1", &via(digis)).unwrap();
            let on = |n: &Net, i: usize| match &n.nodes[i].node.link.state {
                State::Connected(s) => Some(s.id),
                _ => None,
            };
            let connected = run_for(&mut net, 120.0, |n| on(n, A).is_some() && on(n, A) == on(n, b));
            assert!(connected, "{case}: the second call did not connect");
            let id = on(&net, A).unwrap();
            assert_ne!(id, first, "{case}: the second call reused the first call's id");
            // B took the first call, then the second in its place.
            assert_eq!(disconnects(&net, b), 1, "{case}: B's events {:?}", net.nodes[b].events);
            let settled = net.now + 60.0;
            net.run_until(90.0, |n| n.now >= settled);
            assert_eq!((on(&net, A), on(&net, b)), (Some(id), Some(id)), "{case}: the session did not stay up");
            assert_eq!(disconnects(&net, b), 1, "{case}: B's events {:?}", net.nodes[b].events);
        }
    }
}
