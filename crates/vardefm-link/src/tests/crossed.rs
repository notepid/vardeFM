//! Two stations that call each other at nearly the same moment (issue #75).

use super::together::trials;
use super::*;

const CALLS: [&str; 2] = ["LA1AAA", "LA2BBB-1"];

/// [`call_both`] with busy heard 0.2 s after key-up.
fn crossed(mut net: Net, first: usize, offset: f64, a_via: &[&str], b_via: &[&str]) -> Net {
    net.key_up_s = 0.2;
    call_both(net, first, offset, a_via, b_via)
}

/// A calls B over `a_via` and B calls A over `b_via`, `offset` s apart. `first`: who
/// calls first, 0 for A, 1 for B.
fn call_both(mut net: Net, first: usize, offset: f64, a_via: &[&str], b_via: &[&str]) -> Net {
    let calls = [(A, CALLS[0], CALLS[1], a_via), (net.b(), CALLS[1], CALLS[0], b_via)];
    let call = |net: &mut Net, i: usize| {
        let (at, me, target, via) = calls[i];
        net.connect(at, me, target, via);
    };
    call(&mut net, first);
    net.run_until(10.0, |n| n.now >= offset);
    call(&mut net, 1 - first);
    net
}

/// The call of station `caller` (0 for A, 1 for B) comes up at both ends, and data passes
/// both ways.
fn check_caller(mut net: Net, caller: usize) {
    net.run_until(120.0, |n| n.both_connected() || n.both_idle());
    assert!(net.both_connected(), "both gave up");
    let b = net.b();
    let up = LinkEvent::Connected { source: CALLS[caller].into(), destination: CALLS[1 - caller].into() };
    let ends = [A, b];
    assert_eq!(net.nodes[ends[1 - caller]].events, [LinkEvent::Pending, up.clone()]);
    assert_eq!(net.nodes[ends[caller]].events, [up]);
    let (to_b, to_a) = (data(300, 1), data(300, 2));
    net.write(A, &to_b);
    net.write(b, &to_a);
    net.run_until(120.0, |n| n.nodes[b].host_rx == to_b && n.nodes[A].host_rx == to_a);
    net.disconnect(A);
    net.settle(120.0);
}

/// The second call comes while the first station's request is on the air. The second hears
/// it and waits, so the two never key up over each other, and it decodes and answers that
/// request before it has sent its own. When exactly it comes during that request makes no
/// difference to what is sent.
///
/// Not covered: calls so close together that the first requests collide.
#[test]
fn a_calling_station_answers_a_call_from_its_target() {
    for first in [0, 1] {
        let mut net = crossed(Net::open(1, 0.0, &CALLS), first, 1.31, &[], &[]);
        net.run_until(5.0, Net::both_connected);
        check_caller(net, first);
    }
}

/// The station that does not listen keeps calling, and the other answers it, also when the
/// other called first.
#[test]
fn a_calling_station_that_does_not_listen_does_not_answer() {
    for deaf in [0, 1] {
        for first in [0, 1] {
            let mut net = Net::open(1, 0.0, &CALLS);
            net.nodes[deaf].node.link.set_listen(false);
            check_caller(crossed(net, first, 1.31, &[], &[]), deaf);
        }
    }
}

#[test]
fn crossed_calls_fail_if_neither_station_listens() {
    let mut net = Net::open(1, 0.0, &CALLS);
    for n in &mut net.nodes {
        n.node.link.set_listen(false);
    }
    let mut net = crossed(net, A, 1.31, &[], &[]);
    net.settle(60.0);
    for n in &net.nodes {
        assert_eq!(n.events, [LinkEvent::Disconnected], "{}", n.name);
    }
}

/// For a receiver that runs on while the station transmits: B decodes A's request after it
/// has started its own. If it answered then, A could decode B's request and answer it too,
/// and neither would be calling.
#[test]
fn a_crossed_call_is_not_answered_while_our_own_request_is_on_the_air() {
    let modem = Arc::new(Modem::new(OfdmParams::narrow(), 0.1));
    let mut link = Link::new(modem, LinkConfig::default(), 1);
    link.set_mycalls(vec![CALLS[1].into()]);
    link.set_listen(true);
    link.connect(0.0, CALLS[1], CALLS[0], &[]).unwrap();
    link.poll(0.0, false).expect("our request is due at once");
    let request = connect_burst(Kind::ConnectReq, 9, (CALLS[0], CALLS[1]), &[], false, 0);
    link.on_burst(0.1, &request);
    assert!(matches!(link.state, State::Connecting { sending: true, .. }), "answered while sending");
    link.tx_done(1.85);
    link.on_burst(1.9, &request);
    assert!(link.is_connected(), "did not answer after sending");
}

#[test]
fn a_lost_answer_to_a_crossed_call_is_sent_again() {
    let mut net = crossed(Net::open(1, 0.0, &CALLS), A, 1.31, &[], &[]);
    net.expect(30.0, keyed(1, Kind::ConnectAck));
    net.lose_next = Some((1, A));
    net.expect(30.0, |e| matches!(e, Event::Lost { to: A, why: Lost::Scripted, .. }));
    net.run_until(30.0, Net::both_connected);
    check_caller(net, A);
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
        check_caller(crossed(net, A, offset, a_via, b_via), A);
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
    // Well into B's retry: A hears the channel busy, and decodes the retry before its own
    // request goes out.
    net.run_until(10.0, |n| n.nodes[1].tx.as_ref().is_some_and(|t| n.now >= t.0 + 1.0));
    net.nodes[A].events.clear();
    net.connect(A, CALLS[0], CALLS[1], &[]);
    check_caller(net, 1);
}

#[test]
fn only_the_target_calling_us_on_our_path_is_a_crossed_call() {
    let (a, b) = (CALLS[0], CALLS[1]);
    let (d1, d2) = ("LA3DDD", "LA4EEE");
    // (we, our target, our path, caller, called, its path, answered)
    type Case<'a> = (&'a str, &'a str, &'a [&'a str], &'a str, &'a str, &'a [&'a str], bool);
    let cases: [Case; 11] = [
        (a, b, &[], b, a, &[], true),
        // Whichever call sign is the lower.
        (b, a, &[], a, b, &[], true),
        (a, b, &[], "LA9ZZZ", a, &[], false),
        (a, b, &[], b, "LA9ZZZ", &[], false),
        (a, b, &[], "LA2BBB-2", a, &[], false),
        // The same path is ours seen from the other end.
        (a, b, &[d1, d2], b, a, &[d2, d1], true),
        (a, b, &[d1, d2], b, a, &[d1, d2], false),
        (a, b, &[d1], b, a, &[d2], false),
        (a, b, &[d1], b, a, &[], false),
        (a, b, &[], b, a, &[d1], false),
        // Our own request, repeated by the digipeater.
        (a, a, &[d1], a, a, &[d1], false),
    ];
    let modem = Arc::new(Modem::new(OfdmParams::narrow(), 0.1));
    for case in cases {
        let (me, target, ours, src, dst, theirs, answered) = case;
        let mut link = Link::new(modem.clone(), LinkConfig::default(), 1);
        link.set_mycalls(vec![me.into()]);
        link.set_listen(true);
        link.connect(0.0, me, target, &via(ours)).unwrap();
        // The route field of a request that has passed its whole path. Any other header
        // marks a copy heard part way, or not a caller's.
        let route = if theirs.is_empty() { 0 } else { theirs.len() as u8 + 1 };
        for (up, other) in all_but((false, route)) {
            link.on_burst(1.0, &connect_burst(Kind::ConnectReq, 9, (src, dst), theirs, up, other));
            assert!(!link.is_connected(), "answered a stray copy (up {up}, route {other}): {case:?}");
        }
        link.on_burst(1.0, &connect_burst(Kind::ConnectReq, 9, (src, dst), theirs, false, route));
        assert_eq!(link.is_connected(), answered, "{case:?}");
        assert!(answered || matches!(link.state, State::Connecting { .. }));
    }
}

/// How often crossed calls connect, and how long after the first call both ends are up:
/// `cargo test --release -p vardefm-link crossed_call_rates -- --ignored --nocapture`.
#[test]
#[ignore = "prints figures, checks nothing"]
fn crossed_call_rates() {
    let seeds: u32 = std::env::var("SEEDS").map_or(200, |s| s.parse().unwrap());
    let (d1, d2) = ("LA3DDD", "LA4EEE");
    let near = [0.0, 0.1, 0.34, 0.6, 0.8, 1.31, 1.8];
    // Up to just before the first request reaches the other end.
    let one = [0.0, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5];
    let two = [0.0, 1.0, 2.0, 3.0, 4.0, 5.0];
    for (a_via, b_via, offsets) in [(&[][..], &[][..], &near[..]), (&[d1], &[d1], &one), (&[d1, d2], &[d2, d1], &two)] {
        for key_up_s in [0.2, 0.6] {
            for &offset in offsets {
                for first in [0, 1] {
                    let up: Vec<f64> = trials(seeds, |seed| {
                        // With no digipeaters this is A and B, hearing each other.
                        let mut net = Net::chain(seed, 0.0, a_via, LinkConfig::default());
                        net.nodes[A].node.link.set_listen(true);
                        net.key_up_s = key_up_s;
                        let mut net = call_both(net, first, offset, a_via, b_via);
                        net.run_until(300.0, |n| n.both_connected() || n.both_idle());
                        net.both_connected().then_some(net.now)
                    })
                    .into_iter()
                    .flatten()
                    .collect();
                    let mean = up.iter().fold(0.0, |a, t| a + t) / up.len().max(1) as f64;
                    println!(
                        "{} digipeaters, busy after {key_up_s} s, {offset} s apart, {} first: {}/{seeds} connect, {mean:.1} s",
                        a_via.len(),
                        CALLS[first],
                        up.len(),
                    );
                }
            }
        }
    }
}
