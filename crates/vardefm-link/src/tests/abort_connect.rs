//! A CONNECT, or a connect request, while an aborted session's Disc is repeated.

use super::*;

/// The session id A uses.
fn session_id(net: &Net) -> u8 {
    let State::Connected(s) = &net.nodes[A].node.link.state else { panic!("A is not connected") };
    s.id
}

/// CONNECT right after ABORT is accepted, but waits until the Disc exchange is over:
/// the ConnectReq goes out only after B's DiscAck, then both ends connect on a new
/// session id. A's host gets DISCONNECTED for the old session first. B misses A's
/// first Disc, so the exchange takes a repeat: a CONNECT that went out before it would
/// find B still in the old session.
///
/// Longest wait, on a quiet channel, with the Disc never answered (default config,
/// narrow mode). Each Disc lasts 0.408 s and is followed by a wait for its DiscAck
/// (`response_wait`: 1.2 s direct, 6.876 s through one digipeater) and, before the
/// next Disc, up to RETRY_BACKOFF_S × `retry_spread` of backoff (0.4 s direct, 1.2 s
/// through one digipeater). After the 4th Disc's wait the abort ends.
/// - ABORT on a clear channel: the first Disc goes at once.
///   Direct: 4 × 0.408 + 4 × 1.2 + 3 × 0.4 ≈ 7.6 s; through one digipeater:
///   4 × 0.408 + 4 × 6.876 + 3 × 1.2 ≈ 32.7 s.
/// - ABORT while our burst is on the air: first the rest of that burst (up to the
///   longest burst, 4.368 s), then its answer wait (1.2 s direct; through digipeaters
///   `response_wait` for that burst or, for one we started, the longer `retry_wait`)
///   and one backoff. Direct: up to 4.368 + 1.2 + 0.4 + 7.6 ≈ 13.6 s, or about 9.2 s
///   for an ABORT during the answer wait.
///
/// A busy channel, or a peer that cannot hear us and keeps resending, lengthens the
/// waits, but the abort ends at its deadline from the ABORT at the latest: the route's
/// busy timeout (the larger of `busy_timeout_s`, 60 s by default, and a floor for the
/// route, which is 6.8 s direct, 47.3 s through one digipeater and 78.3 s through two),
/// or the clear-channel case if that is longer, or if `busy_timeout_s` is infinite. With
/// the defaults it is longer through two digipeaters: about 84.7 s for the caller and
/// 96.8 s for the called station.
#[test]
fn connect_right_after_abort_waits_for_the_disc_exchange() {
    let mut net = quiet_session(205, &[]);
    let b = net.b();
    let old = session_id(&net);
    let ev0 = net.nodes[A].events.len();
    let t0 = net.now;
    net.lose_next = Some((A, b));
    net.nodes[A].node.link.abort(t0);
    net.nodes[A].node.link.connect(t0, "LA1AAA", "LA2BBB-1", &[]).expect("CONNECT accepted after ABORT");
    let connected = run_for(&mut net, 60.0, |n| n.both_connected());
    let req = *sent_by(&net, A, Kind::ConnectReq, t0).first().expect("A sent no ConnectReq");
    let ack = sent_by(&net, b, Kind::DiscAck, t0).first().map(|a| a.1);
    assert!(
        ack.is_some_and(|end| req.0 >= end),
        "ConnectReq at {:.2}, but B's DiscAck ended at {ack:.2?}: A's Discs at {:.2?}",
        req.0,
        sent_by(&net, A, Kind::Disc, t0)
    );
    assert!(connected, "not connected 60 s after the CONNECT");
    assert_ne!(session_id(&net), old, "the new session reuses the aborted session's id");
    let events = &net.nodes[A].events[ev0..];
    let first_connected = events.iter().position(|e| matches!(e, LinkEvent::Connected { .. }));
    let first_disconnected = events.iter().position(|e| *e == LinkEvent::Disconnected);
    assert!(first_disconnected.is_some() && first_disconnected < first_connected, "{events:?}");
}

/// ABORT while a CONNECT waits for the Disc repeats drops the CONNECT: it is never
/// sent, and A's host gets DISCONNECTED for it, as for an ABORT while connecting. The
/// Disc repeats go on (B is switched off, so all 4 go out).
#[test]
fn abort_drops_a_connect_waiting_for_the_disc_repeats() {
    let mut net = quiet_session(206, &[]);
    let b = net.b();
    net.nodes[b].dead = true;
    let t0 = net.now;
    net.nodes[A].node.link.abort(t0);
    net.nodes[A].node.link.connect(t0, "LA1AAA", "LA2BBB-1", &[]).expect("CONNECT accepted after ABORT");
    // After the first Disc, while A waits for its DiscAck.
    net.run_until(30.0, |n| n.now >= t0 + 1.5);
    net.nodes[A].node.link.abort(net.now);
    net.run_until(60.0, |n| n.now >= t0 + 40.0);
    let reqs = sent_by(&net, A, Kind::ConnectReq, t0);
    assert!(reqs.is_empty(), "the CONNECT went out during the Disc repeats: ConnectReqs at {reqs:.2?}");
    assert_eq!(disconnects(&net, A), 2, "one DISCONNECTED for the session, one for the dropped CONNECT");
    assert_eq!(sent_by(&net, A, Kind::Disc, t0).len(), 4, "the Disc repeats were cut short");
}

/// As above, with DISCONNECT: it drops the CONNECT waiting for the Disc repeats, with
/// DISCONNECTED, and the repeats go on. A second DISCONNECT, with nothing waiting,
/// changes nothing.
#[test]
fn disconnect_drops_a_connect_waiting_for_the_disc_repeats() {
    let mut net = quiet_session(342, &[]);
    let b = net.b();
    net.nodes[b].dead = true;
    let t0 = net.now;
    net.nodes[A].node.link.abort(t0);
    net.nodes[A].node.link.connect(t0, "LA1AAA", "LA2BBB-1", &[]).expect("CONNECT accepted after ABORT");
    // After the first Disc, while A waits for its DiscAck.
    net.run_until(30.0, |n| n.now >= t0 + 1.5);
    assert!(matches!(net.nodes[A].node.link.state, State::Aborting(_)), "the abort ended before the DISCONNECT");
    net.nodes[A].node.link.disconnect(net.now);
    net.nodes[A].node.link.disconnect(net.now);
    net.run_until(60.0, |n| n.now >= t0 + 40.0);
    let reqs = sent_by(&net, A, Kind::ConnectReq, t0);
    assert!(reqs.is_empty(), "the CONNECT went out after DISCONNECT: ConnectReqs at {reqs:.2?}");
    assert_eq!(disconnects(&net, A), 2, "one DISCONNECTED for the session, one for the dropped CONNECT");
    assert_eq!(sent_by(&net, A, Kind::Disc, t0).len(), 4, "the Disc repeats were cut short");
}

/// While its Disc is being repeated, A does not take another station's ConnectReq, as it
/// would not while connected: the repeats go on, and no session starts.
#[test]
fn a_connect_request_is_ignored_while_the_abort_disc_is_repeated() {
    let mut net = quiet_session(209, &[]);
    let b = net.b();
    net.nodes[b].dead = true;
    net.nodes[A].node.link.set_listen(true);
    let old = session_id(&net);
    let ev0 = net.nodes[A].events.len();
    let t0 = net.now;
    net.nodes[A].node.link.abort(t0);
    net.run_until(30.0, |n| n.now >= t0 + 1.0);
    let other = old.wrapping_add(1).max(1);
    let req = connect_burst(Kind::ConnectReq, other, ("LA9ZZZ", "LA1AAA"), &[], false, 0);
    let now = net.now;
    net.nodes[A].node.link.on_burst(now, &req);
    net.run_until(60.0, |n| n.now >= t0 + 40.0);
    let events = &net.nodes[A].events[ev0..];
    let connected = events.iter().any(|e| matches!(e, LinkEvent::Connected { .. }));
    assert!(!connected, "A took LA9ZZZ's ConnectReq while repeating its Disc: {events:?}");
    assert!(sent_by(&net, A, Kind::ConnectAck, t0).is_empty(), "A answered LA9ZZZ's ConnectReq");
    assert_eq!(sent_by(&net, A, Kind::Disc, t0).len(), 4, "the Disc repeats were cut short");
}

/// Where A's abort has just ended by B's DiscAck, with a CONNECT waiting for it, and
/// before A's next `poll`: the DiscAck is handed straight to A's link. Returns the net
/// and the time.
fn abort_ended_with_a_connect_waiting(seed: u32) -> (Net, f64) {
    let mut net = quiet_session(seed, &[]);
    let b = net.b();
    net.nodes[b].dead = true;
    net.nodes[A].node.link.set_listen(true);
    let id = session_id(&net);
    let t0 = net.now;
    net.nodes[A].node.link.abort(t0);
    net.nodes[A].node.link.connect(t0, "LA1AAA", "LA2BBB-1", &[]).expect("CONNECT accepted after ABORT");
    net.run_until(30.0, |n| n.now >= t0 + 0.5 && n.nodes[A].tx.is_none());
    assert_eq!(sent_by(&net, A, Kind::Disc, t0).len(), 1, "A's first Disc");
    let now = net.now;
    let disc_ack =
        RxBurst { header: Header { kind: Kind::DiscAck, ..probe(id, false, 0).header }, ..probe(id, false, 0) };
    net.nodes[A].node.link.on_burst(now, &disc_ack);
    (net, now)
}

// The abort's end starts the waiting CONNECT at once: there is no moment, before the
// next `poll`, where A looks idle with a CONNECT still waiting. The three tests below
// act in that moment.

/// Another station's ConnectReq, decoded in the same batch of audio as the DiscAck,
/// does not start a session: the waiting CONNECT has started.
#[test]
fn a_connect_request_as_the_abort_ends_does_not_start_a_session() {
    let (mut net, now) = abort_ended_with_a_connect_waiting(301);
    let link = &mut net.nodes[A].node.link;
    let ev0 = link.events.len();
    link.on_burst(now, &connect_burst(Kind::ConnectReq, 77, ("LA9ZZZ", "LA1AAA"), &[], false, 0));
    let took = link.events[ev0..].iter().any(|e| matches!(e, LinkEvent::Connected { .. }));
    assert!(!took, "LA9ZZZ's ConnectReq, decoded as the abort ended, started a session");
    assert!(matches!(link.state, State::Connecting { .. }), "the waiting CONNECT did not start as the abort ended");
}

/// The host's DISCONNECT as the abort ends drops the waiting CONNECT, with
/// DISCONNECTED, and it never goes out.
#[test]
fn disconnect_as_the_abort_ends_drops_the_waiting_connect() {
    let (mut net, now) = abort_ended_with_a_connect_waiting(302);
    let before =
        disconnects(&net, A) + net.nodes[A].node.link.events.iter().filter(|e| **e == LinkEvent::Disconnected).count();
    net.nodes[A].node.link.disconnect(now);
    let after =
        disconnects(&net, A) + net.nodes[A].node.link.events.iter().filter(|e| **e == LinkEvent::Disconnected).count();
    assert_eq!(after, before + 1, "DISCONNECT as the abort ended did not drop the waiting CONNECT");
    let t = net.now;
    net.run_until(30.0, |n| n.now >= t + 20.0);
    let reqs = sent_by(&net, A, Kind::ConnectReq, t);
    assert!(reqs.is_empty(), "the CONNECT went out after the host's DISCONNECT: {reqs:.2?}");
}

/// A second CONNECT as the abort ends fails: the first one is under way.
#[test]
fn a_second_connect_as_the_abort_ends_fails() {
    let (mut net, now) = abort_ended_with_a_connect_waiting(303);
    let second = net.nodes[A].node.link.connect(now, "LA1AAA", "LA2BBB-1", &[]);
    assert!(second.is_err(), "a second CONNECT was accepted while the first one waits");
}
