//! Connecting: requests, their answers, session ids and the called station's retries.

use super::*;

#[test]
fn connect_to_absent_station_gives_up() {
    let mut net = Net::new(4, 0.0, 0.0);
    net.nodes[1].dead = true;
    net.connect(0, "LA1AAA", "LA2BBB-1", &[]);
    let t = net.run_until(60.0, |n| n.nodes[0].node.link.is_idle());
    assert!(t < 25.0, "took {t} s");
    assert_eq!(net.nodes[0].events, vec![LinkEvent::Disconnected]);
    net.settle(60.0);
}

#[test]
fn not_listening_or_wrong_call_is_ignored() {
    let mut net = Net::new(5, 0.0, 0.0);
    net.nodes[1].node.link.set_listen(false);
    net.connect(0, "LA1AAA", "LA2BBB-1", &[]);
    net.run_until(60.0, |n| n.nodes[0].node.link.is_idle());
    assert!(net.nodes[1].events.is_empty());
    net.settle(60.0);

    let mut net = Net::new(6, 0.0, 0.0);
    net.connect(0, "LA1AAA", "LA9ZZZ", &[]);
    net.run_until(60.0, |n| n.nodes[0].node.link.is_idle());
    assert!(net.nodes[1].events.is_empty());
    net.settle(60.0);
}

/// B (LA2BBB-1) on its own, listening.
fn called_station() -> Link {
    let modem = Arc::new(Modem::new(OfdmParams::narrow(), 0.1));
    let mut b = Link::new(modem, LinkConfig::default(), 1);
    b.set_mycalls(vec!["LA2BBB-1".into()]);
    b.set_listen(true);
    b
}

#[test]
fn connect_request_must_arrive_as_its_path_says() {
    // A direct request is unrouted; one through n digipeaters has been repeated n
    // times (route field n + 1). Neither carries UP. Any other header on the same
    // payload is a copy heard part way, or not what it claims to be.
    let request = |digis: &[&str], (up, route): (bool, u8)| {
        connect_burst(Kind::ConnectReq, 9, ("LA1AAA", "LA2BBB-1"), digis, up, route)
    };
    for (digis, own) in [(&[][..], (false, 0)), (&["LA3A"][..], (false, 2)), (&["LA3A", "LA3B"][..], (false, 3))] {
        for other in all_but(own) {
            let mut b = called_station();
            b.on_burst(1.0, &request(digis, other));
            assert!(b.is_idle() && b.take_events().is_empty(), "via {digis:?}: answered {other:?}");
        }
        let mut b = called_station();
        b.on_burst(1.0, &request(digis, own));
        assert!(b.is_connected(), "via {digis:?}");
    }
}

#[test]
fn connect_ack_must_name_our_request() {
    let mut net = Net::new(41, 0.0, 0.0);
    net.connect(A, "LA1AAA", "LA2BBB-1", &["LA3DDD"]);
    let link = &mut net.nodes[A].node.link;
    let State::Connecting { session, .. } = &link.state else { panic!("not connecting") };
    let id = *session;
    // The header is the called station's, through one digipeater. The payload is not ours.
    let ack = |calls, digis: &[&str]| connect_burst(Kind::ConnectAck, id, calls, digis, true, 2);
    let ours = ("LA1AAA", "LA2BBB-1");
    for (calls, digis) in [
        (ours, &["LA3EEE"][..]),
        (ours, &["LA3DDD", "LA3DDD"]),
        (ours, &[]),
        (("LA9ZZZ", "LA2BBB-1"), &["LA3DDD"]),
        (("LA1AAA", "LA9ZZZ"), &["LA3DDD"]),
    ] {
        link.on_burst(0.5, &ack(calls, digis));
        assert!(!link.is_connected(), "connected by {calls:?} via {digis:?}");
    }
    link.on_burst(0.5, &ack(ours, &["LA3DDD"]));
    assert!(link.is_connected());
}

#[test]
fn connect_payload_parsing() {
    let (a, b) = ("LA1AAA".to_string(), "LA2BBB-1".to_string());
    for digis in [&[][..], &["LA3A"], &["LA3A", "LA3B-2"]] {
        let p = calls_payload(&a, &b, &via(digis));
        assert_eq!(parse_calls_payload(&p), Some((a.clone(), b.clone(), via(digis))), "via {digis:?}");
    }
    // More digipeaters than a path can have.
    assert_eq!(parse_calls_payload(&calls_payload(&a, &b, &via(&["LA3A", "LA3B", "LA3C"]))), None);

    let good = calls_payload(&a, &b, &via(&["LA3A"]));
    let count_at = 4 + 1 + a.len() + 1 + b.len();
    assert_eq!(good[count_at], 1);
    let with = |at: usize, byte: u8| {
        let mut p = good.clone();
        p[at] = byte;
        p
    };
    // A routed payload names at least one digipeater, and at most MAX_DIGIS. The
    // padding after the first call would read as empty calls.
    assert_eq!(parse_calls_payload(&with(count_at, 0)), None);
    assert_eq!(parse_calls_payload(&with(count_at, MAX_DIGIS as u8 + 1)), None);
    // A count of one more than the payload holds: the padding is not a call sign.
    assert_eq!(parse_calls_payload(&with(count_at, MAX_DIGIS as u8)), None);
    // Not our payload, not text, or cut short.
    assert_eq!(parse_calls_payload(&with(3, b'3')), None);
    assert_eq!(parse_calls_payload(&with(5, 0xff)), None);
    assert_eq!(parse_calls_payload(&good[..count_at]), None);
    assert_eq!(parse_calls_payload(&good[..count_at + 3]), None);
    assert_eq!(parse_calls_payload(&[]), None);
}

#[test]
fn call_signs() {
    for ok in ["LA1ABC", "N0CALL", "AB1-15", "LA2XYZ-T", "LA2XYZ-R", "W1AW", "la1abc-t"] {
        assert!(valid_call(ok), "{ok}");
    }
    for bad in [
        "AB",
        "TOOLONGX",
        "LA1ABC-16",
        "LA1ABC-",
        "LA1-ABC-1",
        "LA1ABC-01",
        "LA1ABC-0",
        "LA1ABC-+5",
        "LA1ABC-+015",
        "LA1/P",
    ] {
        assert!(!valid_call(bad), "{bad}");
    }
}

/// A request naming a call sign no station would accept is refused at once, not left
/// to time out unanswered.
#[test]
fn connect_refuses_an_invalid_call() {
    let mut link = Link::new(Arc::new(Modem::new(OfdmParams::narrow(), 0.1)), LinkConfig::default(), 1);
    let (a, b, bad) = ("LA1AAA", "LA2BBB-1", "LA1 AAA");
    assert_eq!(link.connect(0.0, bad, b, &[]), Err(()));
    assert_eq!(link.connect(0.0, a, bad, &[]), Err(()));
    assert_eq!(link.connect(0.0, a, b, &via(&["LA3DDD", bad])), Err(()));
    assert!(link.is_idle());
    assert_eq!(link.connect(0.0, a, b, &via(&["LA3DDD"])), Ok(()));
}

/// The ConnectAck names the called station as its caller will accept it, however the
/// call sign was given to `set_mycalls`.
#[test]
fn connect_ack_carries_the_normalised_call() {
    let mut link = Link::new(Arc::new(Modem::new(OfdmParams::narrow(), 0.1)), LinkConfig::default(), 1);
    link.set_mycalls(vec![" la2bbb-1 ".to_string()]);
    link.set_listen(true);
    link.on_burst(0.0, &connect_burst(Kind::ConnectReq, 9, ("LA1AAA", "LA2BBB-1"), &[], false, 0));
    let ack = (0..200).find_map(|i| link.poll(f64::from(i) * DT, false)).expect("answers the request");
    assert_eq!(ack.header.kind, Kind::ConnectAck);
    assert_eq!(parse_calls_payload(&ack.payload[0]), Some(("LA1AAA".into(), "LA2BBB-1".into(), vec![])));
}

/// A received call sign ends up in the host's `CONNECTED` line, so one that is not a
/// call sign must never get that far, wherever in the payload it stands.
#[test]
fn connect_payload_with_an_invalid_call_is_dropped() {
    let (a, b, d) = ("LA1AAA", "LA2BBB-1", "LA3DDD");
    for bad in ["LA1\rDISCONNECTED", "LA1AAA LA9ZZZ", "LA1\0AA", "LA1AAA\r", " LA1AAA", "LA1/P", "LA1AAA-+5", "AB", ""]
    {
        assert_eq!(parse_calls_payload(&calls_payload(bad, b, &[])), None, "source {bad:?}");
        assert_eq!(parse_calls_payload(&calls_payload(a, bad, &[])), None, "destination {bad:?}");
        assert_eq!(parse_calls_payload(&calls_payload(a, b, &via(&[d, bad]))), None, "digipeater {bad:?}");
    }

    // A listening station does not answer such a request, and tells its host nothing.
    let mut link = Link::new(Arc::new(Modem::new(OfdmParams::narrow(), 0.1)), LinkConfig::default(), 1);
    link.set_mycalls(vec![b.to_string()]);
    link.set_listen(true);
    let request = |source| connect_burst(Kind::ConnectReq, 9, (source, b), &[], false, 0);
    link.on_burst(0.0, &request("LA1\rDISCONNECTED"));
    assert!(link.is_idle());
    assert!(link.take_events().is_empty());
    link.on_burst(1.0, &request(a));
    assert!(link.is_connected());
}

#[test]
fn connecting_caller_ignores_data_with_its_session_id() {
    // Issue #27: a Data burst carries no call signs. One with our session id while we
    // are connecting belongs to another session that happens to use the same id.
    let modem = Arc::new(Modem::new(OfdmParams::narrow(), 0.1));
    let mut c = Link::new(modem, LinkConfig::default(), 7);
    c.connect(0.0, "LA5CCC", "LA9ZZZ", &[]).unwrap();
    let State::Connecting { session, .. } = &c.state else { panic!("not connecting") };
    let header = Header { kind: Kind::Data, session: *session, ..Header::default() };
    let payload = vec![Some(vec![0; Modem::payload_bytes(0)])];
    c.on_burst(0.5, &RxBurst { header, payload, snr_db: 30.0, end_sample: 0, level: Default::default() });
    assert!(!c.is_connected());
    assert!(c.take_events().iter().all(|e| !matches!(e, LinkEvent::Connected { .. } | LinkEvent::Data(_))));
}

#[test]
fn caller_does_not_pick_a_session_id_heard_recently() {
    let modem = Arc::new(Modem::new(OfdmParams::narrow(), 0.1));
    let keep = Link::new(modem.clone(), LinkConfig::default(), 0).heard_id_s();
    // Every id but 77 heard at t = 100: each caller picks 77.
    for seed in 0..20 {
        let mut c = Link::new(modem.clone(), LinkConfig::default(), seed);
        for id in (1..=255).filter(|&id| id != 77) {
            c.on_burst(100.0, &probe(id, false, 0));
        }
        c.connect(100.0 + keep - 1.0, "LA5CCC", "LA9ZZZ", &[]).unwrap();
        let State::Connecting { session, .. } = &c.state else { panic!("not connecting") };
        assert_eq!(*session, 77, "seed {seed}");
    }
    // Once that time has passed, the ids are free again.
    let picked: std::collections::HashSet<u8> = (0..20)
        .map(|seed| {
            let mut c = Link::new(modem.clone(), LinkConfig::default(), seed);
            for id in (1..=255).filter(|&id| id != 77) {
                c.on_burst(100.0, &probe(id, false, 0));
            }
            c.connect(100.0 + keep + 1.0, "LA5CCC", "LA9ZZZ", &[]).unwrap();
            let State::Connecting { session, .. } = &c.state else { panic!("not connecting") };
            *session
        })
        .collect();
    assert!(picked.len() > 1, "still avoiding expired ids: {picked:?}");
    // Every id heard: still connects, with a non-zero id.
    let mut c = Link::new(modem, LinkConfig::default(), 3);
    for id in 0..=255 {
        c.on_burst(100.0, &probe(id, false, 0));
    }
    c.connect(101.0, "LA5CCC", "LA9ZZZ", &[]).unwrap();
    let State::Connecting { session, .. } = &c.state else { panic!("not connecting") };
    assert_ne!(*session, 0);
}

#[test]
fn caller_does_not_join_a_session_it_hears() {
    // Issue #27. A and B run a session. C hears both and calls LA9ZZZ, who is absent.
    // C's random generator is set so that a random pick alone would give it A and B's
    // id: C would then take their Data as LA9ZZZ's answer and break their session.
    let mut net = Net::new(5, 0.0, 0.0);
    net.connect(A, "LA1AAA", "LA2BBB-1", &[]);
    let State::Connecting { session: id, .. } = net.nodes[A].node.link.state else { panic!("not connecting") };
    let mut peer = Peer {
        name: "C".into(),
        node: Node::new(Link::new(net.modem.clone(), LinkConfig::default(), 77)),
        tx: None,
        host_rx: Vec::new(),
        events: Vec::new(),
        dead: false,
    };
    peer.node.link.set_mycalls(vec!["LA5CCC".into()]);
    // C goes before B, which `Net` takes to be the last station.
    net.nodes.insert(1, peer);
    let (c, b) = (1, 2);
    assert_eq!((net.nodes[A].name.as_str(), net.nodes[b].name.as_str(), net.b()), ("A", "B", b));
    net.hears = vec![vec![false, true, true], vec![true, false, true], vec![true, true, false]];

    net.run_until(60.0, |n| n.both_connected());
    let (to_b, to_a) = (data(3000, 1), data(3000, 2));
    net.write(A, &to_b);
    net.write(b, &to_a);
    // Every poll draws from the generator, so set it just before the pick. The seed is
    // one with which a caller that has heard nothing picks A and B's id.
    let unaware_pick = |seed| {
        let mut fresh = Link::new(net.modem.clone(), LinkConfig::default(), 0);
        fresh.rng = Prng::new(seed);
        fresh.connect(net.now, "LA5CCC", "LA9ZZZ", &[]).unwrap();
        let State::Connecting { session, .. } = fresh.state else { panic!("not connecting") };
        session
    };
    let seed = (0..10_000).find(|&s| unaware_pick(s) == id).expect("no seed picks the id");
    net.nodes[c].node.link.rng = Prng::new(seed);
    net.connect(c, "LA5CCC", "LA9ZZZ", &[]);
    let State::Connecting { session, .. } = net.nodes[c].node.link.state else { panic!("not connecting") };
    assert_ne!(session, id, "C took the id of the session it hears");

    net.run_until(400.0, |n| n.nodes[A].host_rx.len() >= to_a.len() && n.nodes[b].host_rx.len() >= to_b.len());
    assert_eq!(net.nodes[A].host_rx, to_a);
    assert_eq!(net.nodes[b].host_rx, to_b);
    assert!(!net.has(c, &LinkEvent::Connected { source: "LA5CCC".into(), destination: "LA9ZZZ".into() }));
    assert!(net.nodes[c].host_rx.is_empty(), "C received A and B's data");
}

#[test]
fn call_colliding_with_a_session_on_air_does_not_join_it() {
    // Issue #27: A and B are exchanging data. C hears both and calls LA9ZZZ, which is
    // not there, under the session id A and B use (1 call in 255). C must not report
    // CONNECTED or take their data, and A and B must not take C's bursts as each other's.
    let mut net = Net::new(5, 0.0, 0.0);
    let peer = Peer {
        name: "C".into(),
        node: Node::new(Link::new(net.modem.clone(), LinkConfig::default(), 77)),
        tx: None,
        host_rx: Vec::new(),
        events: Vec::new(),
        dead: false,
    };
    // Before B, so that `net.b()` is still B.
    net.nodes.insert(1, peer);
    let (c, b) = (1, 2);
    assert_eq!(net.b(), b);
    net.nodes[c].node.link.set_mycalls(vec!["LA5CCC".into()]);
    net.hears = (0..3).map(|to| (0..3).map(|from| to != from).collect()).collect();

    net.connect(A, "LA1AAA", "LA2BBB-1", &[]);
    net.run_until(60.0, |n| n.both_connected());
    let State::Connected(s) = &net.nodes[A].node.link.state else { panic!("A not connected") };
    let id = s.id;
    let (to_b, to_a) = (data(3000, 1), data(3000, 2));
    net.write(A, &to_b);
    net.write(b, &to_a);
    net.connect(c, "LA5CCC", "LA9ZZZ", &[]);
    let State::Connecting { session, .. } = &mut net.nodes[c].node.link.state else { panic!("C not connecting") };
    *session = id;

    net.run_until(400.0, |n| n.nodes[A].host_rx.len() >= to_a.len() && n.nodes[b].host_rx.len() >= to_b.len());
    assert!(!net.nodes[c].events.iter().any(|e| matches!(e, LinkEvent::Connected { .. })), "C joined session {id}");
    assert!(net.nodes[c].host_rx.is_empty(), "C took {} bytes of session {id}", net.nodes[c].host_rx.len());
    assert_eq!(net.nodes[A].host_rx, to_a);
    assert_eq!(net.nodes[b].host_rx, to_b);
    assert!(!net.has(A, &LinkEvent::Disconnected) && !net.has(b, &LinkEvent::Disconnected));
}

/// Runs `link` alone on a quiet channel from `*t` until it transmits, then finishes the
/// burst. Returns its kind.
fn next_tx(link: &mut Link, t: &mut f64) -> Kind {
    let limit = *t + 300.0;
    loop {
        assert!(*t < limit, "nothing sent by t={t:.1}");
        if let Some(b) = link.poll(*t, false) {
            *t += link.modem.burst_seconds(b.header.level, b.payload.len()) as f64;
            link.tx_done(*t);
            return b.header.kind;
        }
        *t += DT;
    }
}

#[test]
fn called_station_retries_connect_ack_until_caller_answers() {
    // The called station sends its ConnectAck and then its banner. If the caller never
    // answers, it may not have heard the ConnectAck (a caller connects on nothing else),
    // so the retry is the ConnectAck again, followed by the banner. Once the caller has
    // sent anything, retries are Data.
    let mut b = called_station();
    b.on_burst(0.0, &connect_burst(Kind::ConnectReq, 9, ("LA1AAA", "LA2BBB-1"), &[], false, 0));
    assert!(b.is_connected());
    b.send_data(&data(500, 1));
    let mut t = 0.0;
    let sent: Vec<Kind> = (0..4).map(|_| next_tx(&mut b, &mut t)).collect();
    assert_eq!(sent, [Kind::ConnectAck, Kind::Data, Kind::ConnectAck, Kind::Data]);

    b.on_burst(t, &probe(9, false, 0));
    let sent: Vec<Kind> = (0..2).map(|_| next_tx(&mut b, &mut t)).collect();
    assert_eq!(sent, [Kind::Data, Kind::Data], "answer, then its retry");

    // Once the caller would have stopped retrying its ConnectReq, a caller that missed
    // the ConnectAck has given up: no point sending it again.
    let mut b = called_station();
    b.on_burst(0.0, &connect_burst(Kind::ConnectReq, 9, ("LA1AAA", "LA2BBB-1"), &[], false, 0));
    let mut t = 0.0;
    assert_eq!(next_tx(&mut b, &mut t), Kind::ConnectAck);
    t = b.connect_window_s(0) + 0.1;
    b.send_data(&data(500, 1));
    let sent: Vec<Kind> = (0..2).map(|_| next_tx(&mut b, &mut t)).collect();
    assert_eq!(sent, [Kind::Data, Kind::Data], "after the caller's connect window");
}

#[test]
fn lost_connect_ack_rarely_leaves_a_half_open_session() {
    // The caller connects only on the ConnectAck. When that is lost, the called station
    // must get it through again before the caller gives up, also while it is sending
    // its banner: otherwise the caller reports DISCONNECTED and the called station
    // stays connected to nobody. It cannot always win: with every burst at 25 % loss,
    // the caller's last ConnectReqs and the called station's resent ConnectAcks are all
    // lost now and then (about 1 seed in 300). Without the resent ConnectAck, 10 in 300.
    // Direct sessions only: through a digipeater at this loss, about 1 seed in 4 ends
    // half open with or without the resend, and without this change too.
    let mut half_open = Vec::new();
    for seed in 0..100 {
        let mut net = Net::new(seed, 0.25, 0.0);
        let b = net.b();
        net.connect(A, "LA1AAA", "LA2BBB-1", &[]);
        let gave_up = |n: &Net| n.has(A, &LinkEvent::Disconnected);
        net.run_until(120.0, |n| n.nodes[n.b()].node.link.is_connected() || gave_up(n));
        if gave_up(&net) {
            continue; // B never heard a request: nothing half open.
        }
        let banner = data(500, seed);
        net.write(b, &banner);
        net.run_until(400.0, |n| n.nodes[A].host_rx.len() >= banner.len() || gave_up(n));
        if gave_up(&net) && net.nodes[b].node.link.is_connected() {
            half_open.push(seed);
        }
    }
    assert!(half_open.len() <= 1, "caller gave up, called station connected, for seeds {half_open:?}");
}

#[test]
fn called_station_answers_only_its_callers_repeated_request() {
    // A repeated ConnectReq means the caller missed our ConnectAck. One under our
    // session id that names other stations or another path is another caller that
    // happens to use the same id: answering it would step on our own session.
    let mut b = called_station();
    let ours = ("LA1AAA", "LA2BBB-1");
    b.on_burst(0.0, &connect_burst(Kind::ConnectReq, 9, ours, &[], false, 0));
    let mut t = 0.0;
    assert_eq!(next_tx(&mut b, &mut t), Kind::ConnectAck);
    for (calls, digis) in [(("LA5CCC", "LA9ZZZ"), &[][..]), (("LA5CCC", "LA2BBB-1"), &[]), (ours, &["LA3DDD"])] {
        b.on_burst(t, &connect_burst(Kind::ConnectReq, 9, calls, digis, false, 0));
        assert!(b.poll(t + 1.0, false).is_none(), "answered {calls:?} via {digis:?}");
    }
    b.on_burst(t, &connect_burst(Kind::ConnectReq, 9, ours, &[], false, 0));
    t += 1.0;
    assert_eq!(next_tx(&mut b, &mut t), Kind::ConnectAck);
}

#[test]
fn another_callers_request_does_not_disturb_a_data_retry() {
    // A called station is waiting to resend unanswered data when another caller's
    // ConnectReq arrives under the same session id. Its retry must go out as planned,
    // not be replaced by a ConnectAck for a request that is not its caller's.
    let mut b = called_station();
    b.on_burst(0.0, &connect_burst(Kind::ConnectReq, 9, ("LA1AAA", "LA2BBB-1"), &[], false, 0));
    let mut t = 0.0;
    assert_eq!(next_tx(&mut b, &mut t), Kind::ConnectAck);
    b.on_burst(t, &probe(9, false, 0));
    b.send_data(&data(500, 1));
    assert_eq!(next_tx(&mut b, &mut t), Kind::Data);
    let State::Connected(s) = &b.state else { panic!("not connected") };
    let Phase::Wait { deadline, retry: true, .. } = s.phase else { panic!("not waiting to retry: {:?}", s.phase) };
    b.on_burst((t + deadline) / 2.0, &connect_burst(Kind::ConnectReq, 9, ("LA5CCC", "LA9ZZZ"), &[], false, 0));
    t = (t + deadline) / 2.0;
    assert_eq!(next_tx(&mut b, &mut t), Kind::Data);
    assert_eq!(b.stats.retries, 1, "sent as a retry");
    assert!(t >= deadline, "retried at {t:.2} s, before {deadline:.2} s");
}
