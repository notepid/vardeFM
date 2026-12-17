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

/// As above, but B ABORTs while its repeated ConnectAck, the answer to A's retry, is due.
/// A is still connecting and would ignore a Disc, so that slot goes unused: B sends
/// nothing after the ABORT.
#[test]
fn an_abort_while_a_repeated_connect_ack_is_due_sends_nothing() {
    let cfg = LinkConfig { connect_attempts: 10, ..LinkConfig::default() };
    let mut net = Net::chain(323, 0.0, &[], cfg);
    let b = net.b();
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    net.lose_next = Some((b, A));
    let repeat_due = |n: &Net| {
        n.lose_next.is_none()
            && matches!(&n.nodes[b].node.link.state,
                State::Connected(s) if s.answered && matches!(s.phase, Phase::Respond { kind: Kind::ConnectAck, .. }))
    };
    net.run_until(30.0, repeat_due);
    assert!(repeat_due(&net), "B's repeated ConnectAck never came due");
    let t0 = net.now;
    net.nodes[b].node.link.abort(t0);
    net.run_until(300.0, |n| n.nodes[A].node.link.is_idle() || n.both_connected());
    let sent: Vec<_> = net.sent.iter().filter(|&&(from, start, ..)| from == b && start >= t0).collect();
    assert!(sent.is_empty(), "B sent after its ABORT: {sent:.2?}");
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
