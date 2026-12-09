//! Sessions through digipeaters, the retry timing for every route length, and the hop
//! margin.

use super::*;

#[test]
fn session_via_one_and_two_digipeaters() {
    let mut times = Vec::new();
    for (i, digis) in [&["LA3DDD"][..], &["LA3DDD", "LA4EEE-2"]].iter().enumerate() {
        let seed = 20 + i as u32;
        times.push(routed_session(Net::chain(seed, 0.0, digis, LinkConfig::default()), digis, seed));
    }
    // Each hop costs airtime, so longer chains are slower.
    assert!(times[0] < times[1], "{times:?}");
}

#[test]
fn lossy_routed_session_resends_voided_codewords() {
    let digis = ["LA3DDD", "LA4EEE-2"];
    routed_session(Net::chain(30, 0.1, &digis, LinkConfig::default()), &digis, 30);
}

#[test]
fn endpoints_that_hear_each_other_ignore_the_direct_copy() {
    // Everyone hears everyone. A routed session must still deliver each byte once,
    // although A and B also decode each other's bursts directly.
    let digis = ["LA3DDD"];
    let mut net = Net::chain(31, 0.0, &digis, LinkConfig::default());
    net.set_hears(|to, from| to != from);
    routed_session(net, &digis, 31);
}

/// Once `net` has gone quiet, feeds each end every other (UP, route field) and then
/// its peer's own: only the peer's own is answered.
fn only_own_answered(net: &mut Net, own_a: (bool, u8), own_b: (bool, u8)) {
    let settled = net.now + 20.0;
    net.run_until(30.0, |n| n.now >= settled);
    let now = net.now;
    for (i, own) in [(A, own_a), (net.b(), own_b)] {
        let link = &mut net.nodes[i].node.link;
        let State::Connected(s) = &link.state else { panic!("not connected") };
        let id = s.id;
        assert!(link.poll(now + 1.0, false).is_none(), "node {i} not quiet");
        for (up, route) in all_but(own) {
            link.on_burst(now, &probe(id, up, route));
            assert!(link.poll(now + 1.0, false).is_none(), "node {i} answered up {up} route {route}");
        }
        link.on_burst(now, &probe(id, own.0, own.1));
        assert!(link.poll(now + 1.0, false).is_some(), "node {i} answers the peer's own burst");
    }
}

#[test]
fn direct_session_ignores_bursts_a_digipeater_repeated() {
    // A direct session's own bursts are unrouted without UP, as every version sends
    // them. Anything else with its id is not the peer's: most of all a routed caller's
    // unrepeated burst (route 1, UP 0) heard directly, and copies a digipeater repeated.
    let mut net = Net::new(33, 0.0, 0.0);
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    net.run_until(60.0, |n| n.both_connected());
    only_own_answered(&mut net, (false, 0), (false, 0));

    // A caller still connecting takes only the called station's ConnectAck as it arrives.
    connecting_takes_only_its_ack(&[], (false, 0));
}

/// A caller connecting via `digis` ignores Data with its session id, even with the
/// called station's flags `own`, and a ConnectAck with any other flags. It connects on
/// the ConnectAck with `own`.
fn connecting_takes_only_its_ack(digis: &[&str], own: (bool, u8)) {
    let modem = Arc::new(Modem::new(OfdmParams::narrow(), 0.1));
    let mut link = Link::new(modem, LinkConfig::default(), 3);
    link.connect(0.0, "LA1AAA", "LA2BBB-1", &via(digis)).unwrap();
    let State::Connecting { session, .. } = &link.state else { panic!("not connecting") };
    let id = *session;
    let ack = |(up, route)| connect_burst(Kind::ConnectAck, id, ("LA1AAA", "LA2BBB-1"), digis, up, route);
    for (up, route) in all_but(own).into_iter().chain([own]) {
        link.on_burst(0.5, &probe(id, up, route));
        assert!(!link.is_connected(), "via {digis:?}: connected by Data up {up} route {route}");
    }
    for (up, route) in all_but(own) {
        link.on_burst(0.5, &ack((up, route)));
        assert!(!link.is_connected(), "via {digis:?}: connected by ConnectAck up {up} route {route}");
    }
    link.on_burst(0.5, &ack(own));
    assert!(link.is_connected(), "via {digis:?}");
}

#[test]
fn routed_session_ignores_direct_bursts() {
    // Through one digipeater each end takes only the other's burst after one repeat
    // (route field 2), with UP from the called station. A direct burst with the same id
    // (route 0) is another session's.
    let digis = ["LA3DDD"];
    let mut net = Net::chain(38, 0.0, &digis, LinkConfig::default());
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &via(&digis)).unwrap();
    net.run_until(120.0, |n| n.both_connected());
    only_own_answered(&mut net, (true, 2), (false, 2));

    // A routed caller still connecting is not answered by a direct ConnectAck either.
    connecting_takes_only_its_ack(&digis, (true, 2));
}

#[test]
fn bursts_carry_the_route_field() {
    // Direct: route field 0 and no UP from either end, exactly as released versions.
    // Routed: route field 1 (not yet repeated) from both ends, UP from the called station.
    for (digis, a_flags, b_flags) in [(&[][..], 0, 0), (&["LA3DDD"][..], FLAG_ROUTED, FLAG_ROUTED | FLAG_UP)] {
        let mut net = Net::chain(40, 0.0, digis, LinkConfig::default());
        let b = net.b();
        let mut sent: Vec<(usize, Kind, u8)> = Vec::new();
        // Steps until `done`, noting each end's bursts as they start.
        let run = |net: &mut Net, sent: &mut Vec<(usize, Kind, u8)>, done: &dyn Fn(&Net) -> bool| {
            while !done(net) {
                assert!(net.now < 600.0, "via {digis:?}: timed out");
                net.step();
                for i in [A, b] {
                    if let Some((start, _, burst, false)) = &net.nodes[i].tx {
                        if (*start - net.now).abs() < DT / 2.0 {
                            sent.push((i, burst.header.kind, burst.header.flags & !FLAG_POLL));
                        }
                    }
                }
            }
        };
        net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &via(digis)).unwrap();
        run(&mut net, &mut sent, &|n| n.both_connected());
        net.nodes[A].node.link.send_data(b"hello");
        net.nodes[b].node.link.send_data(b"there");
        run(&mut net, &mut sent, &|n| n.nodes[A].host_rx.len() >= 5 && n.nodes[n.b()].host_rx.len() >= 5);
        net.nodes[A].node.link.disconnect(net.now);
        run(&mut net, &mut sent, &|n| n.both_idle());
        for kind in [Kind::ConnectReq, Kind::ConnectAck, Kind::Data, Kind::Disc, Kind::DiscAck] {
            assert!(sent.iter().any(|&(_, k, _)| k == kind), "via {digis:?}: no {kind:?} sent");
        }
        for (i, kind, flags) in sent {
            let want = if i == A { a_flags } else { b_flags };
            assert_eq!(flags, want, "via {digis:?}: node {i} {kind:?}");
        }
    }
}

#[test]
fn digipeater_switched_off_drops_the_link_on_both_ends() {
    let mut net = Net::chain(32, 0.0, &["LA3DDD"], LinkConfig::default());
    let b = net.b();
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &via(&["LA3DDD"])).unwrap();
    net.run_until(120.0, |n| n.both_connected());
    net.nodes[1].dead = true;
    net.nodes[A].node.link.send_data(b"hello?");
    net.nodes[b].node.link.send_data(b"anyone?");
    net.run_until(600.0, |n| n.both_idle());
    assert!(net.has(A, &LinkEvent::Disconnected) && net.has(b, &LinkEvent::Disconnected));
}

#[test]
fn connect_via_absent_digipeater_gives_up() {
    // The station between A and B is not a digipeater for LA9ZZZ.
    let mut net = Net::chain(33, 0.0, &["LA3DDD"], LinkConfig::default());
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &via(&["LA9ZZZ"])).unwrap();
    let t = net.run_until(120.0, |n| n.nodes[A].node.link.is_idle());
    assert!(t < 60.0, "took {t} s");
    assert_eq!(net.nodes[A].events, vec![LinkEvent::Disconnected]);
    assert!(net.nodes[net.b()].events.is_empty());
}

#[test]
fn more_than_two_digipeaters_is_refused() {
    let mut net = Net::new(34, 0.0, 0.0);
    for path in [&["LA3A", "LA3B", "LA3C"][..], &["LA3A", "LA3B", "LA3C", "LA3D"]] {
        assert!(net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &via(path)).is_err(), "via {path:?}");
        assert!(net.nodes[A].node.link.is_idle());
    }
    // Nor is a request through three answered. The header's hop field tops out at
    // MAX_DIGIS, so such a request never looks fully repeated and is refused even without
    // the payload's digipeater-count check (that limit is tested in connect_payload_parsing).
    let mut b = Link::new(net.modem.clone(), LinkConfig::default(), 1);
    b.set_mycalls(vec!["LA2BBB-1".into()]);
    b.set_listen(true);
    let mut header = Header { kind: Kind::ConnectReq, session: 9, ncw: 1, ..Header::default() };
    header.set_hop(2);
    let payload = vec![Some(calls_payload("LA1AAA", "LA2BBB-1", &via(&["LA3A", "LA3B", "LA3C"])))];
    b.on_burst(1.0, &RxBurst { header, payload, snr_db: 30.0, end_sample: 0, level: Default::default() });
    assert!(b.is_idle() && b.take_events().is_empty());
}

#[test]
fn retry_wait_grows_with_hops_and_margin() {
    let modem = Arc::new(Modem::new(OfdmParams::narrow(), 0.1));
    let link = Link::new(modem.clone(), LinkConfig::default(), 1);
    let wide_margin = Link::new(modem, LinkConfig { hop_margin_s: 3.0, ..LinkConfig::default() }, 1);
    let cfg = LinkConfig::default();
    assert_eq!(link.response_wait(0, 4.0), cfg.response_timeout_s);
    let w: Vec<f64> = (0..=MAX_DIGIS as u8).map(|n| link.response_wait(n, 4.0)).collect();
    assert!(w.windows(2).all(|p| p[1] > p[0] + 8.0), "{w:?}");
    assert!((wide_margin.response_wait(2, 4.0) - link.response_wait(2, 4.0) - 2.0 * 2.5).abs() < 1e-9);
    // Keepalive never fires while an answer may still be coming.
    for n in 1..=MAX_DIGIS as u8 {
        assert!(link.keepalive_s(n) >= 2.0 * link.response_wait(n, link.max_burst_s));
    }
    assert_eq!(link.keepalive_s(0), cfg.keepalive_s);
    for params in [OfdmParams::narrow(), OfdmParams::wide()] {
        let l = Link::new(Arc::new(Modem::new(params, 0.1)), LinkConfig::default(), 1);
        let w: Vec<String> =
            (1..=MAX_DIGIS as u8).map(|n| format!("{:.1}", l.response_wait(n, l.max_burst_s))).collect();
        println!("{}: longest burst {:.2} s, wait after a full burst {w:?} s", l.modem.ofdm.p.name, l.max_burst_s);
    }
}

/// A sends 2 kB to B through one digipeater that repeats `delay` s after each burst.
/// Returns the bursts sent again for want of an answer (connect requests and data),
/// or None if the data did not arrive.
fn slow_digipeater_resends(delay: f64, hop_margin_s: f64, seed: u32) -> Option<u64> {
    let digis = ["LA3DDD"];
    let mut net = Net::chain(seed, 0.0, &digis, LinkConfig { hop_margin_s, ..LinkConfig::default() });
    net.nodes[1].node.set_digipeater(Digipeater::new(&["LA3DDD".to_string()], delay));
    let b = net.b();
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &via(&digis)).unwrap();
    let da = data(2000, seed);
    let mut queued = false;
    while net.now < 900.0 && net.nodes[b].host_rx != da {
        net.step();
        if net.has(A, &LinkEvent::Disconnected) || net.has(b, &LinkEvent::Disconnected) {
            return None;
        }
        if !queued && net.both_connected() {
            queued = true;
            net.nodes[A].node.link.send_data(&da);
        }
    }
    let requests = net.sent.iter().filter(|s| s.3 == Kind::ConnectReq).count() as u64;
    let retries = net.nodes[A].node.link.stats.retries + net.nodes[b].node.link.stats.retries;
    (net.nodes[b].host_rx == da).then_some(requests - 1 + retries)
}

#[test]
fn slow_digipeater_needs_a_larger_hop_margin() {
    // The digipeater repeats 2 s after each burst instead of 0.2 s. B cannot hear A,
    // so only the hop margin covers the delay. An answer passes the digipeater twice,
    // as our burst and then as the answer, so the margin has to cover the delay twice.
    // With less, a station resends while the answer is still on its way.
    for seed in 35..39 {
        let (default, once, twice) = (0.5, 2.0, 4.0);
        assert_ne!(slow_digipeater_resends(2.0, default, seed), Some(0), "seed {seed}, default margin");
        assert_ne!(slow_digipeater_resends(2.0, once, seed), Some(0), "seed {seed}, the delay once");
        assert_eq!(slow_digipeater_resends(2.0, twice, seed), Some(0), "seed {seed}, the delay twice");
    }
}

#[test]
fn called_station_banner_does_not_collide_with_connect_ack_repeats() {
    // A BBS queues its banner as soon as it reports CONNECTED, which happens when the
    // ConnectReq arrives, before its ConnectAck has gone out.
    for digis in [&["LA3DDD"][..], &["LA3DDD", "LA4EEE-2"]] {
        let mut net = Net::chain(36, 0.0, digis, LinkConfig::default());
        let b = net.b();
        net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &via(digis)).unwrap();
        net.run_until(120.0, |n| n.nodes[n.b()].node.link.is_connected());
        let banner = data(500, 36);
        net.nodes[b].node.link.send_data(&banner);
        net.run_until(300.0, |n| n.nodes[A].host_rx.len() >= banner.len());
        assert_eq!(net.nodes[A].host_rx, banner);
        let (ra, rb) = (net.nodes[A].node.link.stats.retries, net.nodes[b].node.link.stats.retries);
        assert_eq!((ra, rb), (0, 0), "via {digis:?}: retries A {ra} B {rb}");
    }
}

#[test]
fn path_naming_one_digipeater_twice() {
    let digis = ["LA3DDD"];
    let mut net = Net::chain(37, 0.0, &digis, LinkConfig::default());
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &via(&["LA3DDD", "LA3DDD"])).unwrap();
    net.run_until(120.0, |n| n.both_connected());
    net.nodes[A].node.link.send_data(b"twice");
    net.run_until(120.0, |n| n.nodes[n.b()].host_rx.len() >= 5);
    assert_eq!(net.nodes[net.b()].host_rx, b"twice");
}

/// Both ends of a quiet routed link queue `size` bytes, B `offset` s after A, so their
/// bursts meet at a digipeater and are both lost. Returns the time to deliver both ways
/// and each end's retries, or what went wrong.
fn simultaneous_start(digis: &[&str], seed: u32, size: usize, offset: f64) -> Result<(f64, u64, u64), String> {
    let mut net = Net::chain(seed, 0.0, digis, LinkConfig::default());
    let b = net.b();
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &via(digis)).unwrap();
    net.run_until(120.0, |n| n.both_connected());
    let quiet = net.now + 25.0;
    net.run_until(30.0, |n| n.now >= quiet);
    let (da, db) = (data(size, seed), data(size, seed + 7));
    net.nodes[A].node.link.send_data(&da);
    let at = net.now + offset;
    net.run_until(5.0, |n| n.now >= at);
    net.nodes[b].node.link.send_data(&db);
    let lost = |n: &Net| n.has(A, &LinkEvent::Disconnected) || n.has(n.b(), &LinkEvent::Disconnected);
    let t = net.run_until(1500.0, |n| {
        lost(n) || n.nodes[A].host_rx.len() >= db.len() && n.nodes[n.b()].host_rx.len() >= da.len()
    });
    let (ra, rb) = (net.nodes[A].node.link.stats.retries, net.nodes[b].node.link.stats.retries);
    let what = format!("via {digis:?} seed {seed} {size} B offset {offset:.1} s");
    println!("{what}: {t:.0} s, retries {ra}/{rb}");
    if lost(&net) {
        return Err(format!("{what}: link dropped after {t:.0} s, retries {ra}/{rb}"));
    }
    assert_eq!(net.nodes[A].host_rx, db, "{what}");
    assert_eq!(net.nodes[b].host_rx, da, "{what}");
    Ok((t, ra, rb))
}

#[test]
fn routed_ends_starting_together_do_not_collide_forever() {
    // The two ends do not hear each other, so neither can tell that the other is
    // sending. With equal retry timers their retries met at a digipeater every time.
    // The longest path again, on more seeds.
    let chains = [&["LA3DDD"][..], &["LA3DDD", "LA4EEE-2"], &["LA3DDD", "LA4EEE-2"]];
    let mut runs = Vec::new();
    for (i, digis) in chains.iter().enumerate() {
        for k in 0..4u32 {
            let size = if k == 3 { 300 } else { 40 };
            runs.push(simultaneous_start(digis, 60 + 10 * i as u32 + k, size, 0.2 * k as f64));
        }
    }
    runs.push(simultaneous_start(chains[0], 59, 6000, 0.3));
    let failed: Vec<&String> = runs.iter().filter_map(|r| r.as_ref().err()).collect();
    assert!(failed.is_empty(), "{} of {} runs failed: {failed:#?}", failed.len(), runs.len());
    // The first bursts did collide: every run needed a retry.
    assert!(runs.iter().flatten().all(|&(_, ra, rb)| ra + rb > 0), "a run had no collision");
}

#[test]
fn called_station_outwaits_the_callers_retry() {
    for params in [OfdmParams::narrow(), OfdmParams::wide()] {
        let modem = Arc::new(Modem::new(params, 0.1));
        for cfg in [LinkConfig::default(), LinkConfig { hop_margin_s: 3.0, ..LinkConfig::default() }] {
            let link = Link::new(modem.clone(), cfg.clone(), 1);
            let max = link.max_burst_s;
            let lengths = [modem.burst_seconds(0, 0) as f64, 1.0, max];
            // Direct sessions and the caller keep the plain response wait.
            assert_eq!(link.retry_wait(0, false, 1.0), link.response_wait(0, 1.0));
            let mut waits = Vec::new();
            for n in 1..=MAX_DIGIS as u8 {
                for own in lengths {
                    assert_eq!(link.retry_wait(n, true, own), link.response_wait(n, own));
                }
                // The caller's longest retry period, start to start, and the time its
                // retry takes to reach the called station.
                let caller = (0..=20).map(|i| max * i as f64 / 20.0).map(|t| t + link.response_wait(n, t));
                let caller = caller.fold(0.0, f64::max) + RETRY_BACKOFF_S * Link::retry_spread(n);
                let reach = n as f64 * (max + cfg.turnaround_s + cfg.hop_margin_s);
                for own in lengths {
                    let called = own + link.retry_wait(n, false, own);
                    let what = format!("{n} hops, {own:.2} s burst: {called:.1} < {caller:.1} + {reach:.1}");
                    assert!(called >= caller + reach - 1e-9, "{what}");
                }
                // Keepalive never fires while the called station's retry may be coming.
                assert!(link.keepalive_s(n) >= 2.0 * link.retry_wait(n, false, 0.0));
                let (short, full) = (link.retry_wait(n, false, lengths[0]), link.retry_wait(n, false, max));
                waits.push(format!("{short:.1}/{full:.1}"));
            }
            let name = modem.ofdm.p.name;
            let margin = cfg.hop_margin_s;
            println!("{name}, hop margin {margin}: called station's retry wait after a short/full burst {waits:?} s");
        }
    }
}

#[test]
fn routed_session_with_lost_bursts_completes() {
    let digis = ["LA3DDD", "LA4EEE-2"];
    for seed in 70..82 {
        println!("seed {seed}");
        routed_session(Net::build(seed, 0.1, 0.0, &digis, LinkConfig::default()), &digis, seed);
    }
}

/// Longest burst any level can send, from the modem alone.
fn longest_burst(modem: &Modem) -> f64 {
    (0..LEVELS.len() as u8).map(|l| modem.burst_seconds(l, modem.max_ncw(l)) as f64).fold(0.0, f64::max)
}

#[test]
fn retries_are_spaced_as_the_protocol_document_says() {
    // Measured on the channel, from the figures in docs/PROTOCOL.md 3.2 and 3.4, not
    // from the link's own helpers.
    let cfg = LinkConfig::default();
    let (timeout, turnaround, margin, backoff) = (1.2, 0.2, 0.5, 0.4);
    assert_eq!((cfg.response_timeout_s, cfg.turnaround_s, cfg.hop_margin_s), (timeout, turnaround, margin));
    // One step of the fake channel either side of each timer.
    let slack = 5.0 * DT;
    let longest = longest_burst(&Modem::new(OfdmParams::narrow(), 0.1));
    let mut widest_spread = [0.0f64; 3];
    for (hops, digis) in [&[][..], &["LA3DDD"], &["LA3DDD", "LA4EEE-2"]].into_iter().enumerate() {
        let n = hops as f64;
        let spread = backoff * (1.0 + 2.0 * n);
        // Wait after a burst of `own` s before it is sent again.
        let wait = |own: f64| timeout + n * (own + longest + 2.0 * turnaround + margin);
        // A direct session's Data retries wait whole slots of 0.7 s more: the called
        // station 3 of them, and both ends a random number below 2, 4, then 8 from the
        // second retry on. `extra` lists the waits a retry may have.
        let slots = |retry: usize, called: bool| -> Vec<f64> {
            if hops > 0 {
                return vec![0.0];
            }
            let role = if called { 3.0 } else { 0.0 };
            (0..[1, 2, 4, 8][(retry - 1).min(3)]).map(|k| (role + k as f64) * 0.7).collect()
        };
        let mut check = |what: &str, got: f64, base: f64, extra: &[f64]| {
            let over = extra.iter().map(|e| got - base - e).find(|&over| over > -slack && over < spread + slack);
            let over = over.unwrap_or_else(|| {
                panic!("via {digis:?}, {what}: {got:.2} s, not {base:.2} + 0..{spread:.1} + one of {extra:.2?}")
            });
            widest_spread[hops] = widest_spread[hops].max(over);
        };
        for seed in 90..93 {
            // The caller resends after the plain wait, counted from the end of its burst.
            let sent = unanswered_bursts(digis, seed, A, Kind::Data, |link, _| link.send_data(b"anyone?"));
            assert_eq!(sent.len(), 1 + cfg.max_retries as usize, "via {digis:?}");
            for (i, pair) in sent.windows(2).enumerate() {
                check("caller", pair[1].0 - pair[0].1, wait(pair[0].1 - pair[0].0), &slots(i + 1, false));
            }
            // The called station waits out the caller's longest retry period, counted
            // from the start of its own burst, plus the time the caller's retry takes
            // to reach it. Without digipeaters it waits like the caller, plus its slots.
            let sent = unanswered_bursts(digis, seed, 1, Kind::Data, |link, _| link.send_data(b"anyone?"));
            assert_eq!(sent.len(), 1 + cfg.max_retries as usize, "via {digis:?}");
            for (i, pair) in sent.windows(2).enumerate() {
                if hops == 0 {
                    let base = wait(pair[0].1 - pair[0].0);
                    check("called station", pair[1].0 - pair[0].1, base, &slots(i + 1, true));
                } else {
                    let caller_period = longest + wait(longest) + spread;
                    let reach = n * (longest + turnaround + margin);
                    check("called station", pair[1].0 - pair[0].0, caller_period + reach, &[0.0]);
                }
            }
            // Its Disc is resent after the plain wait: a digipeater forgets the session
            // soon after the DiscAck.
            let sent = unanswered_bursts(digis, seed, 1, Kind::Disc, |link, now| link.disconnect(now));
            assert_eq!(sent.len(), 4, "via {digis:?}");
            for pair in sent.windows(2) {
                check("called station's Disc", pair[1].0 - pair[0].1, wait(pair[0].1 - pair[0].0), &[0.0]);
            }
        }
    }
    // Through digipeaters the random spread really is wider than a direct session's.
    assert!(widest_spread[0] < backoff + slack);
    assert!(widest_spread[1] > backoff + slack && widest_spread[2] > backoff + slack, "{widest_spread:?}");
}

#[test]
fn hop_margin_limits() {
    for ok in [0.0, 0.5, MAX_HOP_MARGIN_S] {
        assert!(valid_hop_margin(ok), "{ok}");
    }
    for bad in [-0.1, MAX_HOP_MARGIN_S + 0.1, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(!valid_hop_margin(bad), "{bad}");
    }
    assert!(valid_hop_margin(LinkConfig::default().hop_margin_s));
}

#[test]
fn digipeater_carries_its_own_session_while_relaying() {
    // A talks to B through D, while D itself talks to C. A, B and C hear only D.
    // This shows that both sessions can run and that their data is not mixed up, not
    // that they always do: C and A or B cannot hear each other, and their bursts
    // collide at D, so both sessions retry a lot (see the limits in docs/PROTOCOL.md).
    for seed in 44..48 {
        let digis = ["LA3DDD"];
        let mut net = Net::chain(seed, 0.0, &digis, LinkConfig::default());
        let (d, b, c) = (1, 2, 3);
        let mut peer = Peer {
            name: "C".into(),
            node: Node::new(Link::new(net.modem.clone(), LinkConfig::default(), seed + 9)),
            tx: None,
            host_rx: Vec::new(),
            events: Vec::new(),
            dead: false,
        };
        peer.node.link.set_mycalls(vec!["LA5CCC".into()]);
        peer.node.link.set_listen(true);
        net.nodes.push(peer);
        for row in net.hears.iter_mut() {
            row.push(false);
        }
        net.hears.push(vec![false, true, false, false]);
        net.hears[d][c] = true;

        net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &via(&digis)).unwrap();
        net.nodes[d].node.link.connect(0.0, "LA3DDD", "LA5CCC", &[]).unwrap();
        net.run_until(300.0, |n| n.nodes.iter().all(|p| p.node.link.is_connected()));
        // 2 kB each way on both sessions, all queued at once.
        let sent: Vec<Vec<u8>> = (0..4).map(|i| data(2000, seed + i)).collect();
        for (i, bytes) in sent.iter().enumerate() {
            net.nodes[i].node.link.send_data(bytes);
        }
        let from = [b, c, A, d];
        net.run_until(1500.0, |n| (0..4).all(|i| n.nodes[i].host_rx.len() >= sent[from[i]].len()));
        for i in 0..4 {
            assert_eq!(net.nodes[i].host_rx, sent[from[i]], "seed {seed}: what {} received", net.nodes[i].name);
            assert!(!net.has(i, &LinkEvent::Disconnected), "seed {seed}: {} dropped", net.nodes[i].name);
        }
        assert!(net.nodes[d].node.repeats() >= 4, "seed {seed}: {} repeats", net.nodes[d].node.repeats());
    }
}
