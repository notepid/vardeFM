//! Two stations that call each other at nearly the same moment (issue #75).

use super::*;

/// B's host calls A while A's first request is on the air. B hears A and waits, so the
/// two never key up over each other: each decodes the other's requests. When exactly B
/// calls during that request makes no difference to what is sent.
///
/// Not covered: calls so close together that the first requests collide.
#[test]
fn crossed_calls_come_up_as_one_session() {
    let (a, b) = ("LA1AAA", "LA2BBB-1");
    let mut net = Net::open(1000, 0.0, &[a, b]);
    net.key_up_s = 0.2;
    net.connect(0, a, b, &[]);
    net.run_until(10.0, |n| n.now >= 1.31);
    net.connect(1, b, a, &[]);
    net.run_until(60.0, |n| n.both_connected() || n.both_idle());
    assert!(net.both_connected(), "both stations gave up");
    net.disconnect(0);
    net.settle(120.0);
}

const CALLS: [&str; 2] = ["LA1AAA", "LA2BBB-1"];

/// A calls B over `a_via` and B calls A over `b_via`, `offset` s apart, with `first`
/// calling first. Runs until both are connected.
fn crossed(mut net: Net, first: usize, offset: f64, a_via: &[&str], b_via: &[&str]) -> Net {
    net.key_up_s = 0.2;
    let b = net.b();
    let call = |net: &mut Net, at: usize| {
        if at == A {
            net.connect(A, CALLS[0], CALLS[1], a_via);
        } else {
            net.connect(b, CALLS[1], CALLS[0], b_via);
        }
    };
    call(&mut net, first);
    net.run_until(10.0, |n| n.now >= offset);
    call(&mut net, if first == A { b } else { A });
    net.run_until(120.0, |n| n.both_connected() || n.both_idle());
    assert!(net.both_connected(), "both gave up");
    net
}

/// B's call is the one that came up, at both ends, and data passes both ways.
fn check_b_is_the_caller(mut net: Net) {
    let b = net.b();
    let up = LinkEvent::Connected { source: CALLS[1].into(), destination: CALLS[0].into() };
    assert_eq!(net.nodes[A].events, [LinkEvent::Pending, up.clone()]);
    assert_eq!(net.nodes[b].events, [up]);
    let (to_b, to_a) = (data(300, 1), data(300, 2));
    net.write(A, &to_b);
    net.write(b, &to_a);
    net.run_until(120.0, |n| n.nodes[b].host_rx == to_b && n.nodes[A].host_rx == to_a);
    net.disconnect(A);
    net.settle(120.0);
}

#[test]
fn the_lower_call_sign_yields_whoever_called_first() {
    for first in [0, 1] {
        check_b_is_the_caller(crossed(Net::open(1, 0.0, &CALLS), first, 1.31, &[], &[]));
    }
}

#[test]
fn a_station_that_does_not_listen_does_not_yield() {
    let mut net = Net::open(1, 0.0, &CALLS);
    net.key_up_s = 0.2;
    net.nodes[A].node.link.set_listen(false);
    net.connect(A, CALLS[0], CALLS[1], &[]);
    net.run_until(10.0, |n| n.now >= 1.31);
    net.connect(1, CALLS[1], CALLS[0], &[]);
    net.settle(60.0);
    for n in &net.nodes {
        assert_eq!(n.events, [LinkEvent::Disconnected], "{}", n.name);
    }
}

#[test]
fn a_lost_answer_to_a_crossed_call_is_sent_again() {
    let mut net = Net::open(1, 0.0, &CALLS);
    net.key_up_s = 0.2;
    net.connect(A, CALLS[0], CALLS[1], &[]);
    net.run_until(10.0, |n| n.now >= 1.31);
    net.connect(1, CALLS[1], CALLS[0], &[]);
    net.expect(30.0, keyed(A, Kind::ConnectAck));
    net.lose_next = Some((A, 1));
    net.expect(30.0, |e| matches!(e, Event::Lost { to: 1, why: Lost::Scripted, .. }));
    net.run_until(30.0, Net::both_connected);
    check_b_is_the_caller(net);
}

#[test]
fn crossed_calls_through_digipeaters_connect() {
    // B calls while the last digipeater is repeating A's first request. Each names the
    // digipeaters in its own order. Called closer together, the two do not hear each
    // other, and their requests collide at a digipeater on most retries.
    for (a_via, b_via, offset) in
        [(&["LA3DDD"][..], &["LA3DDD"][..], 3.0), (&["LA3DDD", "LA4EEE"], &["LA4EEE", "LA3DDD"], 5.0)]
    {
        let mut net = Net::chain(1, 0.0, a_via, LinkConfig::default());
        net.nodes[A].node.link.set_listen(true);
        check_b_is_the_caller(crossed(net, A, offset, a_via, b_via));
    }
}

/// B calls A directly, but hears A only through the digipeater, which A's call goes
/// through. A must not drop that call to answer B on a path that B does not hear.
#[test]
fn a_call_on_the_only_path_that_works_is_not_dropped() {
    let mut net = Net::chain(1, 0.0, &["LA3DDD"], LinkConfig::default());
    let b = net.b();
    net.nodes[A].node.link.set_listen(true);
    net.set_hears(|to, from| to != from && (to, from) != (b, A));
    net.connect(b, CALLS[1], CALLS[0], &[]);
    net.run_until(10.0, |n| n.now >= 1.4);
    net.connect(A, CALLS[0], CALLS[1], &["LA3DDD"]);
    net.run_until(60.0, Net::both_connected);
    let up = LinkEvent::Connected { source: CALLS[0].into(), destination: CALLS[1].into() };
    assert_eq!(net.nodes[A].events, [up]);
    net.disconnect(A);
    net.settle(120.0);
}

/// A aborts B's call before answering it, and its host then calls B. B, which never heard
/// A's answer, is still retrying the aborted call.
#[test]
fn a_crossed_call_is_answered_though_its_host_aborted_it_before() {
    let mut net = Net::open(1, 0.0, &CALLS);
    net.connect(1, CALLS[1], CALLS[0], &[]);
    net.run_until(30.0, |n| n.nodes[A].node.link.is_connected());
    net.abort(A);
    assert!(net.nodes[A].node.link.refused.is_some());
    net.nodes[A].events.clear();
    net.connect(A, CALLS[0], CALLS[1], &[]);
    net.run_until(30.0, |n| n.both_connected() || n.both_idle());
    check_b_is_the_caller(net);
}

#[test]
fn only_the_target_calling_us_on_our_path_is_a_crossed_call() {
    let (a, b) = (CALLS[0], CALLS[1]);
    let (d1, d2) = ("LA3DDD", "LA4EEE");
    // (we, our target, our path, caller, called, its path, answered)
    type Case<'a> = (&'a str, &'a str, &'a [&'a str], &'a str, &'a str, &'a [&'a str], bool);
    let cases: [Case; 10] = [
        (a, b, &[], b, a, &[], true),
        // The higher call sign keeps calling.
        (b, a, &[], a, b, &[], false),
        (a, b, &[], "LA9ZZZ", a, &[], false),
        (a, b, &[], b, "LA9ZZZ", &[], false),
        (a, b, &[], "LA2BBB-2", a, &[], false),
        // The same path is ours seen from the other end.
        (a, b, &[d1, d2], b, a, &[d2, d1], true),
        (a, b, &[d1, d2], b, a, &[d1, d2], false),
        (a, b, &[d1], b, a, &[d2], false),
        (a, b, &[d1], b, a, &[], false),
        (a, b, &[], b, a, &[d1], false),
    ];
    for case in cases {
        let (me, target, ours, src, dst, theirs, answered) = case;
        let modem = Arc::new(Modem::new(OfdmParams::narrow(), 0.1));
        let mut link = Link::new(modem, LinkConfig::default(), 1);
        link.set_mycalls(vec![me.into()]);
        link.set_listen(true);
        link.connect(0.0, me, target, &via(ours)).unwrap();
        // The route field of a request that has passed its whole path. Any other marks a
        // copy heard part way.
        let route = if theirs.is_empty() { 0 } else { theirs.len() as u8 + 1 };
        link.on_burst(1.0, &connect_burst(Kind::ConnectReq, 9, (src, dst), theirs, false, route ^ 1));
        assert!(!link.is_connected(), "answered a stray copy: {case:?}");
        link.on_burst(1.0, &connect_burst(Kind::ConnectReq, 9, (src, dst), theirs, false, route));
        assert_eq!(link.is_connected(), answered, "{case:?}");
        assert!(answered || matches!(link.state, State::Connecting { .. }));
    }
}
