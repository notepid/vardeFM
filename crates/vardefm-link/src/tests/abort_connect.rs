//! A CONNECT, or a connect request, while an aborted session's Disc is repeated.

use super::*;

// The abort's end starts the waiting CONNECT at once: there is no moment, before the
// next `poll`, where A looks idle with a CONNECT still waiting. The three tests below
// act in that moment.

/// CONNECT right after ABORT starts at once: it does not wait for the old peer, who may be
/// gone (#85). The abort's one Disc still goes first, and the ConnectReq follows B's
/// DiscAck. Direct, it goes no later than the end of the Disc's answer wait; through
/// digipeaters, where that wait is long, well before it.
#[test]
fn connect_right_after_abort_starts_at_once_and_follows_the_disc_ack() {
    for (seed, digis) in [(204, &[][..]), (205, &["LA3DDD"][..]), (207, &["LA3DDD", "LA4EEE"][..])] {
        let mut net = quiet_session(seed, digis);
        let b = net.b();
        let old = session_id(&net);
        let ev0 = net.nodes[A].events.len();
        let t0 = net.now;
        let from = net.log.len();
        net.nodes[A].node.link.abort(t0);
        net.nodes[A].node.link.connect(t0, "LA1AAA", "LA2BBB-1", &via(digis)).expect("CONNECT refused after ABORT");
        assert!(matches!(net.nodes[A].node.link.state, State::Connecting { .. }), "the CONNECT did not start at once");
        assert!(net.nodes[A].node.link.connect(t0, "LA1AAA", "LA2BBB-1", &via(digis)).is_err(), "a second CONNECT");
        let connected = run_for(&mut net, 60.0, |n| n.both_connected());
        let case = format!("seed {seed}, via {digis:?}");
        let discs = sent_by(&net, A, Kind::Disc, t0);
        let req = *sent_by(&net, A, Kind::ConnectReq, t0).first().expect("A sent no ConnectReq");
        assert_eq!(discs.len(), 1, "{case}: A's Discs at {discs:.2?}");
        assert!(discs[0].0 <= t0 + 2.0 * DT, "{case}: the Disc went at {:.2}, the ABORT at {t0:.2}", discs[0].0);
        let ack_heard = net.log[from..]
            .iter()
            .find_map(|e| match e {
                Event::Heard { t, to: A, header, .. } if header.kind == Kind::DiscAck => Some(*t),
                _ => None,
            })
            .expect("A did not hear B's DiscAck");
        let link = &net.nodes[A].node.link;
        let disc_s = link.modem.burst_seconds(0, 0) as f64;
        let answer_wait_ends = discs[0].1 + link.response_wait(digis.len() as u8, disc_s);
        assert!(
            req.0 >= ack_heard,
            "{case}: ConnectReq at {:.2}, before B's DiscAck reached A at {ack_heard:.2}",
            req.0
        );
        let limit = if digis.is_empty() { answer_wait_ends + 3.0 * DT } else { answer_wait_ends - 2.0 };
        assert!(
            req.0 <= limit,
            "{case}: ConnectReq at {:.2}, B's DiscAck reached A at {ack_heard:.2}, the Disc's answer wait ends at \
             {answer_wait_ends:.2}",
            req.0
        );
        assert!(connected, "{case}: not connected 60 s after the CONNECT");
        assert_eq!(disconnects(&net, b), 1, "{case}: B did not close the old session on the Disc");
        assert_ne!(session_id(&net), old, "{case}: the new session reuses the aborted session's id");
        let events = &net.nodes[A].events[ev0..];
        let first_connected = events.iter().position(|e| matches!(e, LinkEvent::Connected { .. }));
        let first_disconnected = events.iter().position(|e| *e == LinkEvent::Disconnected);
        assert!(first_disconnected.is_some() && first_disconnected < first_connected, "{case}: {events:?}");
    }
}

/// As above with B switched off: the ConnectReq waits only for the Disc's answer wait
/// (`response_wait`), and no more Discs go out (#85). Direct and through one or two
/// digipeaters.
#[test]
fn connect_right_after_abort_with_the_peer_gone_waits_one_disc_exchange() {
    for (seed, digis) in [(206, &[][..]), (208, &["LA3DDD"][..]), (213, &["LA3DDD", "LA4EEE"][..])] {
        let mut net = quiet_session(seed, digis);
        let b = net.b();
        net.nodes[b].dead = true;
        let t0 = net.now;
        net.nodes[A].node.link.abort(t0);
        net.nodes[A].node.link.connect(t0, "LA1AAA", "LA2BBB-1", &via(digis)).expect("CONNECT refused after ABORT");
        net.run_until(200.0, |n| n.now >= t0 + 150.0);
        let case = format!("seed {seed}, via {digis:?}");
        let discs = sent_by(&net, A, Kind::Disc, t0);
        let reqs = sent_by(&net, A, Kind::ConnectReq, t0);
        assert_eq!(discs.len(), 1, "{case}: A's Discs at {discs:.2?}");
        let link = &net.nodes[A].node.link;
        let disc_s = link.modem.burst_seconds(0, 0) as f64;
        let due = discs[0].1 + link.response_wait(digis.len() as u8, disc_s);
        assert!(
            reqs.first().is_some_and(|r| r.0 >= due - DT && r.0 <= due + 3.0 * DT),
            "{case}: A's ConnectReqs at {reqs:.2?}, the first due at {due:.2}"
        );
        assert_eq!(disconnects(&net, A), 2, "{case}: one DISCONNECTED for the session, one for the failed CONNECT");
    }
}

/// A call right after ABORT is taken as when idle (#84), though the aborted session's
/// Disc went unanswered (B is switched off).
#[test]
fn a_call_right_after_abort_is_taken() {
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
    net.run_until(30.0, |n| n.now >= t0 + 10.0);
    let events = &net.nodes[A].events[ev0..];
    let connected = events.iter().any(|e| matches!(e, LinkEvent::Connected { .. }));
    assert!(connected, "A did not take LA9ZZZ's call right after its ABORT: {events:?}");
    assert!(!sent_by(&net, A, Kind::ConnectAck, t0).is_empty(), "A did not answer LA9ZZZ's ConnectReq");
}

/// CONNECT after the abort's Disc has gone, while B's DiscAck is on its way: the
/// ConnectReq waits for the DiscAck (or the end of the Disc's answer wait), and does not
/// key up into it. Direct and through a digipeater, over a few seeds.
#[test]
fn a_connect_after_the_abort_disc_does_not_key_up_into_the_disc_ack() {
    for digis in [&[][..], &["LA3DDD"][..]] {
        for seed in 400..410u32 {
            let mut net = quiet_session(seed, digis);
            let b = net.b();
            let t0 = net.now;
            net.nodes[A].node.link.abort(t0);
            net.run_until(30.0, |n| !sent_by(n, A, Kind::Disc, t0).is_empty() && n.nodes[A].tx.is_none());
            let t1 = net.now;
            net.nodes[A].node.link.connect(t1, "LA1AAA", "LA2BBB-1", &via(digis)).unwrap();
            let connected = run_for(&mut net, 90.0, |n| n.both_connected());
            let case = format!("via {digis:?}, seed {seed}");
            let req = sent_by(&net, A, Kind::ConnectReq, t0).first().copied();
            let ack = sent_by(&net, b, Kind::DiscAck, t0).first().copied();
            let (Some(req), Some(ack)) = (req, ack) else {
                panic!("{case}: A's first ConnectReq {req:.2?}, B's DiscAck {ack:.2?}")
            };
            // Through the digipeater, A hears the DiscAck's repeat, which ends later still.
            assert!(req.0 >= ack.1, "{case}: ConnectReq at {req:.2?}, into B's DiscAck at {ack:.2?}");
            assert!(connected, "{case}: not connected 90 s after the CONNECT");
        }
    }
}

/// B misses the abort's one Disc (switched off until B's neighbour, A or the last
/// digipeater, has sent it), and A redials B at once. B is still in the old session, and
/// quiet. A's ConnectReq, from B's peer under a new id, tells B the old session is over:
/// B closes it, telling its host, and takes the call.
#[test]
fn a_redial_connects_when_the_peer_missed_the_one_disc() {
    for digis in [&[][..], &["LA3DDD"][..], &["LA3DDD", "LA4EEE"][..]] {
        for seed in 400..405u32 {
            let case = format!("via {digis:?}, seed {seed}");
            let mut net = quiet_session(seed, digis);
            let b = net.b();
            let old = session_id(&net);
            let t0 = net.now;
            net.nodes[b].dead = true;
            net.nodes[A].node.link.abort(t0);
            net.nodes[A].node.link.connect(t0, "LA1AAA", "LA2BBB-1", &via(digis)).unwrap();
            let sent =
                run_for(&mut net, 30.0, |n| !sent_by(n, A, Kind::Disc, t0).is_empty() && n.nodes[A].tx.is_none());
            assert!(sent, "{case}: A's Disc never went");
            // A digipeater's repeat is the first burst it sends after A's Disc.
            let disc_end = sent_by(&net, A, Kind::Disc, t0)[0].1;
            let repeated = |n: &Net| digis.is_empty() || n.history.iter().any(|h| h.0 == b - 1 && h.1 >= disc_end);
            let sent = run_for(&mut net, 10.0, |n| repeated(n) && n.nodes[b - 1].tx.is_none());
            assert!(sent, "{case}: the last digipeater never repeated the Disc");
            let back = net.now + 0.3;
            net.run_until(5.0, |n| n.now >= back);
            net.nodes[b].dead = false;
            let new = |n: &Net, i: usize| matches!(&n.nodes[i].node.link.state, State::Connected(s) if s.id != old);
            let connected = run_for(&mut net, 60.0, |n| new(n, A) && new(n, b));
            assert!(connected, "{case}: the redial did not connect within 60 s");
            assert!(sent_by(&net, b, Kind::DiscAck, t0).is_empty(), "{case}: B heard the Disc after all");
            assert_eq!(disconnects(&net, b), 1, "{case}: B's host was not told the old session ended");
        }
    }
}

/// Our answers to the aborted session are no progress for what a busy channel holds
/// back: a CONNECT under a carrier is dropped at the busy timeout, though the aborted
/// session's peer keeps sending and gets a Disc each time.
#[test]
fn answers_to_the_aborted_session_do_not_restart_the_held_back_timer() {
    let mut net = quiet_session(424, &[]);
    let id = session_id(&net);
    let t0 = net.now;
    let link = &mut net.nodes[A].node.link;
    let turnaround = link.config().turnaround_s;
    let disc_s = link.modem.burst_seconds(0, 0) as f64;
    link.abort(t0);
    assert!(link.poll(t0, false).is_some_and(|b| b.header.kind == Kind::Disc), "no Disc");
    link.tx_done(t0 + disc_s);
    let t1 = t0 + 5.0;
    link.connect(t1, "LA1AAA", "LA9ZZZ", &[]).unwrap();
    let bt = link.busy_timeout_s(0);
    assert!(link.poll(t1, true).is_none(), "the ConnectReq went into a busy channel");
    let mut t = t1 + 1.0;
    while t < t1 + bt + 6.0 && !matches!(link.state, State::Idle) {
        link.on_burst(t, &probe(id, false, 0));
        let answer = link.poll(t + turnaround, true).expect("the aborted session's burst got no answer");
        assert_eq!(answer.header.kind, Kind::Disc);
        link.tx_done(t + turnaround + disc_s);
        assert!(link.poll(t + turnaround + disc_s + 0.01, true).is_none());
        t += 5.0;
    }
    assert!(
        matches!(link.state, State::Idle),
        "the CONNECT was still held back {:.0} s after it started (busy timeout {bt:.0} s)",
        t - t1
    );
    assert!(link.take_events().iter().filter(|e| **e == LinkEvent::Disconnected).count() >= 1);
}

/// A CONNECT right after ABORT, to a third station C, under a carrier that ends just
/// before the busy timeout; B is gone. The channel is clear once the carrier ends: only
/// our own wait for the aborted session (its Disc, then that Disc's answer wait) holds
/// the ConnectReq back, and that is no reason to give up on the CONNECT.
#[test]
fn a_connect_after_abort_survives_a_carrier_that_ends_just_before_the_busy_timeout() {
    for (i, before) in [0.3, 0.8, 1.5].into_iter().enumerate() {
        let seed = 700 + i as u32;
        let mut net = quiet_session(seed, &[]);
        let b = net.b();
        net.nodes[b].dead = true;
        let c = add_caller(&mut net, seed, A);
        net.nodes[c].node.link.set_listen(true);
        let t0 = net.now;
        let bt = net.nodes[A].node.link.busy_timeout_s(0);
        let end = t0 + bt - before;
        net.history.push((b, t0 - 0.2, end));
        net.nodes[A].node.link.abort(t0);
        net.nodes[A].node.link.connect(t0, "LA1AAA", "LA9CCC-1", &[]).unwrap();
        run_for(&mut net, bt + 30.0, |n| n.nodes[A].node.link.is_connected() || disconnects(n, A) >= 2);
        assert!(
            net.nodes[A].node.link.is_connected() && disconnects(&net, A) == 1,
            "carrier ending {before} s before the busy timeout: the CONNECT was dropped \
             (ConnectReqs {:?}, Discs {:?}, relative to the carrier's end)",
            sent_by(&net, A, Kind::ConnectReq, t0).iter().map(|r| r.0 - end).collect::<Vec<_>>(),
            sent_by(&net, A, Kind::Disc, t0).iter().map(|r| r.0 - end).collect::<Vec<_>>(),
        );
    }
}

/// As above, but the carrier ends after the busy timeout: the CONNECT fails as any call
/// held back that long does. A reports DISCONNECTED for it, sends no ConnectReq, and is
/// not connected.
#[test]
fn a_connect_after_abort_fails_under_a_carrier_that_outlasts_the_busy_timeout() {
    for (i, after) in [0.5, 5.0].into_iter().enumerate() {
        let seed = 703 + i as u32;
        let mut net = quiet_session(seed, &[]);
        let b = net.b();
        net.nodes[b].dead = true;
        let c = add_caller(&mut net, seed, A);
        net.nodes[c].node.link.set_listen(true);
        let t0 = net.now;
        let bt = net.nodes[A].node.link.busy_timeout_s(0);
        let end = t0 + bt + after;
        net.history.push((b, t0 - 0.2, end));
        net.nodes[A].node.link.abort(t0);
        net.nodes[A].node.link.connect(t0, "LA1AAA", "LA9CCC-1", &[]).unwrap();
        net.run_until(bt + 60.0, |n| n.now >= end + 30.0);
        let reqs = sent_by(&net, A, Kind::ConnectReq, t0);
        assert!(reqs.is_empty(), "carrier ending {after} s after the busy timeout: ConnectReqs at {reqs:.2?}");
        assert!(!net.nodes[A].node.link.is_connected(), "carrier ending {after} s after the busy timeout: connected");
        assert_eq!(disconnects(&net, A), 2, "one DISCONNECTED for the session, one for the failed CONNECT");
    }
}

/// ABORT of a session through two digipeaters, B gone, with the busy timeout at its
/// floor, then a direct CONNECT to C. The digipeaters' repeats of our Disc are a busy
/// channel, and the Disc's answer wait through two hops is longer than the direct
/// floor; the CONNECT must still go out and connect.
#[test]
fn a_connect_after_a_routed_abort_survives_the_busy_floor() {
    for seed in [710, 711] {
        let digis = ["LA3DDD", "LA4EEE"];
        let mut net = quiet_session_with(seed, &digis, LinkConfig { busy_timeout_s: 0.0, ..LinkConfig::default() });
        let b = net.b();
        net.nodes[b].dead = true;
        let c = add_caller(&mut net, seed, A);
        net.nodes[c].node.link.set_listen(true);
        let t0 = net.now;
        net.nodes[A].node.link.abort(t0);
        net.nodes[A].node.link.connect(t0, "LA1AAA", "LA9CCC-1", &[]).unwrap();
        run_for(&mut net, 60.0, |n| n.nodes[A].node.link.is_connected() || disconnects(n, A) >= 2);
        assert!(
            net.nodes[A].node.link.is_connected() && disconnects(&net, A) == 1,
            "seed {seed}: the CONNECT was dropped at +{:.1} s (ConnectReqs at {:?})",
            net.now - t0,
            sent_by(&net, A, Kind::ConnectReq, t0).iter().map(|r| r.0 - t0).collect::<Vec<_>>(),
        );
    }
}

/// B is sending a file and stops hearing A; A aborts and at once calls C. B keeps
/// retrying, and each retry gets A's Disc in its slot, which B never hears. A's
/// ConnectReq waits for B to give up (B's retries would collide with C's answers anyway),
/// but the gaps between B's bursts are a clear channel: the busy timeout must not drop
/// the CONNECT, whatever it is set to.
#[test]
fn a_connect_after_abort_survives_a_peer_that_cannot_hear_us() {
    for (seed, busy_timeout_s) in [(620, 60.0), (621, 60.0), (622, 20.0), (623, 0.0)] {
        let mut net = quiet_session_with(seed, &[], LinkConfig { busy_timeout_s, ..LinkConfig::default() });
        let b = net.b();
        net.nodes[b].node.link.send_data(&data(40_000, seed));
        net.run_until(120.0, |n| n.nodes[A].host_rx.len() >= 2000 && n.nodes.iter().all(|x| x.tx.is_none()));
        net.hears[b][A] = false;
        let c = add_caller(&mut net, seed, A);
        net.nodes[c].node.link.set_listen(true);
        let t0 = net.now;
        net.nodes[A].node.link.abort(t0);
        net.nodes[A].node.link.connect(t0, "LA1AAA", "LA9CCC-1", &[]).unwrap();
        run_for(&mut net, 120.0, |n| n.nodes[A].node.link.is_connected() || disconnects(n, A) >= 2);
        let reqs: Vec<f64> = sent_by(&net, A, Kind::ConnectReq, t0).iter().map(|r| r.0 - t0).collect();
        assert!(
            net.nodes[A].node.link.is_connected() && disconnects(&net, A) == 1,
            "seed {seed}, busy timeout {busy_timeout_s} s: the CONNECT was dropped at +{:.1} s (ConnectReqs at {reqs:.1?})",
            net.now - t0,
        );
    }
}

/// A takes C's call after ABORT and has data for C. When a burst of the aborted session
/// arrives, A's own data waits for A's Disc to it and for that Disc's answer wait, so as
/// not to key up into B's DiscAck. B is gone, so only the wait ends it.
#[test]
fn our_new_sessions_data_waits_for_the_aborted_sessions_disc_ack() {
    for seed in 440..445u32 {
        let mut net = quiet_session(seed, &[]);
        let b = net.b();
        let id = session_id(&net);
        net.nodes[b].dead = true;
        let c = add_caller(&mut net, seed, A);
        net.nodes[A].node.link.set_listen(true);
        let t0 = net.now;
        net.nodes[A].node.link.abort(t0);
        net.nodes[c].node.link.connect(t0 + 5.0, "LA9CCC-1", "LA1AAA", &[]).unwrap();
        let ok =
            run_for(&mut net, 60.0, |n| n.nodes[A].node.link.is_connected() && n.nodes[c].node.link.is_connected());
        assert!(ok, "seed {seed}: C did not connect");
        let quiet = net.now + 5.0;
        net.run_until(30.0, |n| n.now >= quiet && n.nodes.iter().all(|x| x.tx.is_none()));
        let t = net.now;
        net.nodes[A].node.link.send_data(&data(200, seed));
        net.nodes[A].node.on_burst(t, &probe(id, false, 0));
        run_for(&mut net, 10.0, |n| !sent_by(n, A, Kind::Data, t).is_empty());
        let disc = *sent_by(&net, A, Kind::Disc, t).first().expect("B's burst got no Disc");
        let link = &net.nodes[A].node.link;
        let wait = link.response_wait(0, link.modem.burst_seconds(0, 0) as f64);
        let first = sent_by(&net, A, Kind::Data, t).first().expect("A's data never went").0;
        assert!(
            first >= disc.1 + wait - 1e-6,
            "seed {seed}: A's data went {:.2} s after its Disc to B, inside the {wait:.2} s wait",
            first - disc.1
        );
    }
}

/// ABORT while a DISCONNECT's Disc waits for its DiscAck, then CONNECT: the ConnectReq
/// waits for that answer, as after the ABORT's own Disc.
#[test]
fn abort_during_a_disconnects_answer_wait_holds_a_connect() {
    let mut net = quiet_session(450, &[]);
    let t0 = net.now;
    let link = &mut net.nodes[A].node.link;
    link.disconnect(t0);
    let mut t = t0;
    let disc = loop {
        t += 0.05;
        assert!(t < t0 + 10.0, "the DISCONNECT's Disc never went");
        if let Some(b) = link.poll(t, false) {
            break b;
        }
    };
    assert_eq!(disc.header.kind, Kind::Disc);
    t += link.modem.burst_seconds(0, 0) as f64;
    link.tx_done(t);
    let State::Connected(s) = &link.state else { panic!("not connected") };
    let Phase::Wait { deadline, .. } = s.phase else { panic!("not waiting for the DiscAck: {:?}", s.phase) };
    link.abort(t + 0.1);
    link.connect(t + 0.1, "LA1AAA", "LA9ZZZ", &[]).unwrap();
    let mut first = None;
    let mut now = t + 0.1;
    while now < deadline + 10.0 && first.is_none() {
        if let Some(b) = link.poll(now, false) {
            first = Some((now, b.header.kind));
        }
        now += 0.05;
    }
    let (at, kind) = first.expect("nothing went");
    assert_eq!(kind, Kind::ConnectReq);
    assert!(at >= deadline, "the ConnectReq went {:.2} s before the DiscAck's wait ended", deadline - at);
}

/// ABORT while a DISCONNECT's Disc is on the air, then CONNECT: the ConnectReq waits
/// for the Disc's answer wait after it ends.
#[test]
fn abort_during_a_disconnects_disc_holds_a_connect() {
    let mut net = quiet_session(451, &[]);
    let t0 = net.now;
    let link = &mut net.nodes[A].node.link;
    link.disconnect(t0);
    let mut t = t0;
    let disc = loop {
        t += 0.05;
        assert!(t < t0 + 10.0, "the DISCONNECT's Disc never went");
        if let Some(b) = link.poll(t, false) {
            break b;
        }
    };
    assert_eq!(disc.header.kind, Kind::Disc);
    link.abort(t + 0.1);
    link.connect(t + 0.1, "LA1AAA", "LA9ZZZ", &[]).unwrap();
    let end = t + link.modem.burst_seconds(0, 0) as f64;
    link.tx_done(end);
    assert!(link.poll(end + 0.01, false).is_none(), "the ConnectReq went right after the Disc");
    let mut now = end;
    let req = loop {
        now += 0.05;
        assert!(now < end + 10.0, "the ConnectReq never went");
        if let Some(b) = link.poll(now, false) {
            break b;
        }
    };
    assert_eq!(req.header.kind, Kind::ConnectReq);
}

/// The first ConnectReq that station `at` decoded from `from` after log entry `since`
/// got `at`'s ConnectAck in its answer slot. `Err` says what was seen instead.
fn first_connect_req_answered(net: &Net, since: usize, at: usize, from: usize) -> Result<(), String> {
    let log = &net.log[since..];
    let heard = log
        .iter()
        .find_map(|e| match e {
            Event::Heard { t, to, from: f, header, .. }
                if *to == at && *f == from && header.kind == Kind::ConnectReq =>
            {
                Some(*t)
            }
            _ => None,
        })
        .ok_or("no ConnectReq decoded")?;
    let ack = log
        .iter()
        .find_map(|e| match e {
            Event::Keyed { t, from: f, header, repeat: false, .. } if *f == at && header.kind == Kind::ConnectAck => {
                Some(*t)
            }
            _ => None,
        })
        .ok_or("no ConnectAck")?;
    let slot = heard + net.nodes[at].node.link.config().turnaround_s;
    if ack >= slot - 2.0 * DT && ack <= slot + 3.0 * DT {
        Ok(())
    } else {
        Err(format!("first ConnectReq decoded at {heard:.2}, its slot at {slot:.2}, the ConnectAck at {ack:.2}"))
    }
}

/// #84: during an abort, a call from a third station C, which A hears directly, is taken
/// on the first of its ConnectReqs that A decodes: A's ConnectAck goes in that request's
/// answer slot. The aborted session is direct or through a digipeater, its Disc goes
/// unanswered (B is switched off), and C calls 1 s after the ABORT.
#[test]
fn a_new_caller_during_an_abort_is_answered_at_its_first_decoded_connect_req() {
    for (seed, digis) in [(460, &[][..]), (461, &[][..]), (462, &["LA3DDD"][..]), (463, &["LA3DDD"][..])] {
        let mut net = quiet_session(seed, digis);
        let b = net.b();
        net.nodes[b].dead = true;
        net.nodes[A].node.link.set_listen(true);
        let c = add_caller(&mut net, seed, A);
        let t0 = net.now;
        net.nodes[A].node.link.abort(t0);
        net.run_until(10.0, |n| n.now >= t0 + 1.0);
        let from = net.log.len();
        net.nodes[c].node.link.connect(net.now, "LA9CCC-1", "LA1AAA", &[]).unwrap();
        let connected = run_for(&mut net, 60.0, |n| n.nodes[c].node.link.is_connected());
        let case = format!("seed {seed}, via {digis:?}");
        assert!(connected, "{case}: C did not connect within 60 s");
        first_connect_req_answered(&net, from, A, c).unwrap_or_else(|e| panic!("{case}: {e}"));
    }
}

/// #84: A aborts, and B's DiscAck to the abort's Disc is lost on its way to A. B's host
/// redials A as soon as it is told DISCONNECTED. A, idle after the ABORT, answers the
/// first of B's ConnectReqs that it decodes. Direct and through a digipeater.
#[test]
fn a_redial_after_a_lost_disc_ack_is_answered_at_its_first_decoded_connect_req() {
    for (seed, digis) in [(464, &[][..]), (465, &[][..]), (466, &["LA3DDD"][..]), (467, &["LA3DDD"][..])] {
        let mut net = quiet_session(seed, digis);
        let b = net.b();
        net.nodes[A].node.link.set_listen(true);
        let t0 = net.now;
        net.nodes[A].node.link.abort(t0);
        // Lose B's DiscAck on its last hop to A: A's neighbour (B, or the digipeater) is
        // sending it.
        net.run_until(60.0, |n| !sent_by(n, b, Kind::DiscAck, t0).is_empty());
        net.run_until(60.0, |n| n.nodes[1].tx.is_some());
        net.lose_next = Some((1, A));
        net.run_until(60.0, |n| n.has(b, &LinkEvent::Disconnected));
        let from = net.log.len();
        let back: Vec<String> = via(digis).into_iter().rev().collect();
        net.nodes[b].node.link.connect(net.now, "LA2BBB-1", "LA1AAA", &back).unwrap();
        let connected = run_for(&mut net, 60.0, |n| n.both_connected());
        let case = format!("seed {seed}, via {digis:?}");
        assert!(net.lose_next.is_none(), "{case}: B's DiscAck was not lost");
        assert!(connected, "{case}: B's redial did not connect within 60 s");
        first_connect_req_answered(&net, from, A, 1).unwrap_or_else(|e| panic!("{case}: {e}"));
    }
}

/// #58: B sends A a file, and A ABORTs mid-transfer, then at once CONNECTs to B again.
/// The ABORT comes at a random point from the start of one of B's data bursts (its 2nd
/// to 4th) to 1.5 s past its end: while it is on the air, in A's answer slot, or while B
/// waits for the answer. A sends its one Disc, B closes on it without sending any more
/// data, and the CONNECT connects both ends on a new session. Direct and through a
/// digipeater, 5 seeds each.
#[test]
fn abort_during_a_file_transfer_closes_the_peer_on_the_one_disc() {
    for (seed0, digis) in [(5800, &[][..]), (5810, &["LA3DDD"][..])] {
        for seed in seed0..seed0 + 5 {
            let mut net = quiet_session(seed, digis);
            let b = net.b();
            let old = session_id(&net);
            let mut rng = Prng::new(seed);
            let k = 2 + rng.next_u32() as usize % 3;
            let frac = rng.next_u32() as f64 / u32::MAX as f64;
            let ts = net.now;
            net.nodes[b].node.link.send_data(&data(20_000, seed));
            net.run_until(120.0, |n| sent_by(n, b, Kind::Data, ts).len() >= k);
            let (start, end) = sent_by(&net, b, Kind::Data, ts)[k - 1];
            let at = start + frac * (end - start + 1.5);
            net.run_until(30.0, |n| n.now >= at);
            let case = format!("seed {seed}, via {digis:?}");
            assert!(net.both_connected(), "{case}: the session ended before the ABORT");
            let t0 = net.now;
            net.nodes[A].node.link.abort(t0);
            net.nodes[A].node.link.connect(t0, "LA1AAA", "LA2BBB-1", &via(digis)).expect("CONNECT refused after ABORT");
            let new = |n: &Net, i: usize| matches!(&n.nodes[i].node.link.state, State::Connected(s) if s.id != old);
            let connected = run_for(&mut net, 60.0, |n| new(n, A) && new(n, b));
            assert!(connected, "{case}: the new CONNECT did not connect within 60 s");
            let discs = sent_by(&net, A, Kind::Disc, t0);
            assert_eq!(discs.len(), 1, "{case}: A's Discs at {discs:.2?}");
            let after = sent_by(&net, b, Kind::Data, discs[0].0);
            assert!(after.is_empty(), "{case}: B sent data after A's Disc, at {after:.2?}");
            assert_eq!(disconnects(&net, b), 1, "{case}: B did not close the old session once");
        }
    }
}
