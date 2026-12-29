//! Ends other than ABORT, and the table of ended sessions as a whole.

use super::*;

/// #86: A ABORTs while connecting, after B has answered. B's ConnectAck to A's first
/// ConnectReq is lost, and A aborts once its retry has gone out. After B's ConnectAck to
/// the retry, A lets B speak first. B's greeting gets A's Disc, or a Disc goes anyway if B
/// has nothing to send. B closes on it, long before its own link-lost timeout. Direct and
/// through a digipeater.
#[test]
fn an_abort_while_connecting_closes_a_peer_that_answered() {
    let routes = [(860, &[][..], 10.0), (861, &["LA3DDD"][..], 20.0)];
    for ((seed, digis, limit), greeting) in routes.into_iter().flat_map(|r| [(r, false), (r, true)]) {
        let mut net = Net::chain(seed, 0.0, digis, LinkConfig::default());
        let b = net.b();
        net.connect(A, "LA1AAA", "LA2BBB-1", digis);
        net.run_until(30.0, |n| !sent_by(n, b, Kind::ConnectAck, 0.0).is_empty());
        // A's neighbour's next burst to A, B's ConnectAck or its repeat, is lost.
        net.lose_next = Some((1, A));
        net.run_until(30.0, |n| sent_by(n, A, Kind::ConnectReq, 0.0).len() == 2 && n.nodes[A].tx.is_none());
        let case = format!("via {digis:?}, greeting {greeting}");
        assert!(net.lose_next.is_none(), "{case}: B's ConnectAck was not lost");
        assert!(net.nodes[b].node.link.is_connected(), "{case}: B is not connected");
        let t0 = net.now;
        net.abort(A);
        if greeting {
            net.run_until(10.0, |n| sent_by(n, b, Kind::ConnectAck, t0).len() == 1);
            net.write(b, &data(200, seed));
        }
        let closed = run_for(&mut net, limit, |n| n.has(b, &LinkEvent::Disconnected));
        assert!(closed, "{case}: B still connected {limit} s after A's ABORT");
        let discs = sent_by(&net, A, Kind::Disc, t0);
        let acks = sent_by(&net, b, Kind::ConnectAck, t0);
        assert_eq!(discs.len(), 1, "{case}: A's Discs at {discs:.2?}");
        assert!(
            acks.first().is_some_and(|a| a.1 < discs[0].0),
            "{case}: B's ConnectAck {acks:.2?}, A's Disc {discs:.2?}"
        );
        assert_eq!(disconnects(&net, A), 1, "{case}");
    }
}

/// #86 through a digipeater, with B's first burst written so that it meets A's Disc: B
/// starts it 7.5 s to 9 s after its ConnectAck, as A's wait for it ends, and neither end
/// hears the other start. The Disc is lost. A's second Disc closes B within 25 s of the
/// ABORT; B's own retry would come only some 25 s after its burst.
#[test]
fn a_disc_that_met_the_called_stations_first_burst_is_sent_again() {
    let digis = &["LA3DDD"][..];
    for (seed, after) in (900..904u32).flat_map(|s| [(s, 7.5), (s, 8.0), (s, 9.0)]) {
        let mut net = Net::chain(seed, 0.0, digis, LinkConfig::default());
        let b = net.b();
        net.connect(A, "LA1AAA", "LA2BBB-1", digis);
        net.run_until(30.0, |n| !sent_by(n, b, Kind::ConnectAck, 0.0).is_empty());
        // A's neighbour's next burst to A, the repeat of B's ConnectAck, is lost.
        net.lose_next = Some((1, A));
        net.run_until(30.0, |n| sent_by(n, A, Kind::ConnectReq, 0.0).len() == 2 && n.nodes[A].tx.is_none());
        let t0 = net.now;
        net.abort(A);
        net.run_until(10.0, |n| sent_by(n, b, Kind::ConnectAck, t0).len() == 1 && n.nodes[b].tx.is_none());
        pass(&mut net, after);
        net.write(b, &data(200, seed));
        let closed = run_for(&mut net, 60.0, |n| n.has(b, &LinkEvent::Disconnected));
        let case = format!("seed {seed}, written {after} s after B's ConnectAck");
        assert!(closed && net.now - t0 < 25.0, "{case}: B closed {:.1} s after A's ABORT", net.now - t0);
        assert_eq!(sent_by(&net, A, Kind::Disc, t0).len(), 2, "{case}: the first Disc did not meet B's burst");
    }
}

/// A session that ended by a link loss still answers a late data burst of its peer with a
/// Disc. One that ended by a DISCONNECT the peer answered does not: the peer's DiscAck was
/// its last burst, so a later one on the id is another session's.
#[test]
fn a_late_data_burst_gets_a_disc_after_a_link_loss_but_not_after_disconnect() {
    for (seed, lost) in [(862, true), (863, false)] {
        let mut net = quiet_session(seed, &[]);
        let b = net.b();
        let id = session_id(&net);
        let t0 = net.now;
        if lost {
            net.nodes[b].dead = true;
            net.write(A, &data(100, seed));
        } else {
            net.disconnect(A);
        }
        net.run_until(300.0, |n| disconnects(n, A) == 1 && n.nodes.iter().all(|x| x.tx.is_none()));
        assert_eq!(sent_by(&net, b, Kind::DiscAck, t0).len(), usize::from(!lost), "link lost {lost}");
        pass(&mut net, 1.0);
        assert_eq!(answered_with_a_disc(&mut net, id), lost, "link lost {lost}");
    }
}

/// An ABORT between two ConnectReqs keeps the last one's answer wait: a CONNECT right after
/// it sends its first ConnectReq only once a late ConnectAck could no longer be on the air.
#[test]
fn a_connect_after_an_abort_between_connect_reqs_waits_for_the_last_ones_answer() {
    let mut link = bare_link("LA1AAA", 871);
    link.connect(0.0, "LA1AAA", "LA2BBB", &[]).unwrap();
    let b = link.poll(0.0, false).expect("no ConnectReq");
    assert_eq!(b.header.kind, Kind::ConnectReq);
    let end = link.connect_s();
    link.tx_done(end);
    let wait_ends = end + link.connect_wait_s(0);
    link.abort(end + 0.1);
    link.connect(end + 0.1, "LA1AAA", "LA9QQQ", &[]).unwrap();
    let mut t = end + 0.1;
    let next = loop {
        t += 0.01;
        assert!(t < 30.0, "nothing went");
        if link.poll(t, false).is_some() {
            break t;
        }
    };
    assert!(next >= wait_ends, "the new ConnectReq went at {next:.2}, the last one's wait ends at {wait_ends:.2}");
}

/// Rule 4 is kept per entry: a later end does not shorten an earlier Disc's wait for its
/// DiscAck. A, the called station, ABORTs a session through two digipeaters; its Discs
/// go, and the second one's long wait runs. Meanwhile A takes a direct call, answers a poll in it,
/// and ABORTs that session while it waits for the peer's next burst, a much shorter wait.
/// A CONNECT follows. Nothing of A's own goes before the first wait ends.
#[test]
fn a_later_end_does_not_shorten_an_earlier_discs_wait() {
    let mut link = bare_link("LA1AAA", 870);
    let turnaround = link.config().turnaround_s;
    // Polls at `t` on a clear channel; puts what goes on the air, and returns its kind,
    // session and end.
    let send = |link: &mut Link, t: f64| {
        let b = link.poll(t, false)?;
        let end = t + link.modem.burst_seconds(b.header.level, b.header.ncw as usize) as f64;
        link.tx_done(end);
        Some((b.header.kind, b.header.session, end))
    };
    // The routed call, as it arrives after both digipeaters (route field 3).
    link.on_burst(0.0, &connect_burst(Kind::ConnectReq, 5, ("LA2BBB", "LA1AAA"), &["LA3DDD", "LA4EEE"], false, 3));
    let (kind, _, end) = send(&mut link, turnaround).expect("no ConnectAck");
    assert_eq!(kind, Kind::ConnectAck);
    link.abort(end);
    let mut t = end;
    let first = loop {
        t += 0.01;
        assert!(t < 60.0, "the first ABORT's Disc never went");
        if let Some(sent) = send(&mut link, t) {
            break sent;
        }
    };
    assert_eq!((first.0, first.1), (Kind::Disc, 5), "{first:?}");
    let first = loop {
        t += 0.01;
        assert!(t < 60.0, "the first ABORT's second Disc never went");
        if let Some(sent) = send(&mut link, t) {
            break sent;
        }
    };
    assert_eq!((first.0, first.1), (Kind::Disc, 5), "{first:?}");
    let first_wait_ends = first.2 + link.response_wait(2, link.disc_s());
    // The direct call, and a poll in it.
    let t = first.2 + 0.5;
    link.on_burst(t, &connect_burst(Kind::ConnectReq, 7, ("LA9ZZZ", "LA1AAA"), &[], false, 0));
    let (kind, _, end) = send(&mut link, t + turnaround).expect("the answer to the call did not go");
    assert_eq!(kind, Kind::ConnectAck);
    let mut poll = probe(7, false, 0);
    poll.header.flags |= FLAG_POLL;
    link.on_burst(end + 0.5, &poll);
    let (kind, _, end) = send(&mut link, end + 0.5 + turnaround).expect("the answer to the poll did not go");
    assert_eq!(kind, Kind::Data);
    let State::Connected(s) = &link.state else { panic!("not connected") };
    let Phase::Wait { deadline, .. } = s.phase else { panic!("not waiting: {:?}", s.phase) };
    assert!(deadline + 1.0 < first_wait_ends, "the second wait is too long for this test");
    link.abort(end);
    link.connect(end, "LA1AAA", "LA9QQQ", &[]).unwrap();
    let mut t = end;
    let next = loop {
        t += 0.01;
        assert!(t < 60.0, "nothing went");
        if let Some(sent) = send(&mut link, t) {
            break (t, sent.0, sent.1);
        }
    };
    assert!(
        next.0 >= first_wait_ends,
        "{next:?} went at {:.2}, the first Disc's wait ends at {first_wait_ends:.2}",
        next.0
    );
}

/// A link with `mycall`, listening, on a narrow direct channel.
fn bare_link(mycall: &str, seed: u32) -> Link {
    let mut link = Link::new(Arc::new(Modem::new(OfdmParams::narrow(), 0.1)), LinkConfig::default(), seed);
    link.set_mycalls(vec![mycall.into()]);
    link.set_listen(true);
    link
}

/// A connect attempt ended by DISCONNECT, or by the busy timeout, after its ConnectReq
/// went out sends a Disc after a late ConnectAck (#86), as one ended by ABORT does: once
/// the called station has had time to speak first.
#[test]
fn a_connect_attempt_ended_by_disconnect_or_the_busy_timeout_answers_a_late_connect_ack() {
    for busy in [false, true] {
        let mut link = bare_link("LA1AAA", 872);
        link.connect(0.0, "LA1AAA", "LA2BBB", &[]).unwrap();
        let b = link.poll(0.0, false).expect("no ConnectReq");
        let id = b.header.session;
        let end = link.connect_s();
        link.tx_done(end);
        let mut t = end;
        if busy {
            while !matches!(link.state, State::Idle) {
                t += 0.1;
                assert!(t < 600.0, "the busy timeout never ended the attempt");
                assert!(link.poll(t, true).is_none());
            }
        } else {
            link.disconnect(t);
        }
        assert!(matches!(link.state, State::Idle), "busy {busy}: still connecting");
        let t = t + 1.0;
        link.on_burst(t, &connect_burst(Kind::ConnectAck, id, ("LA1AAA", "LA2BBB"), &[], false, 0));
        let at = t + link.response_wait(0, 0.0);
        assert!(link.poll(at - 0.01, false).is_none(), "busy {busy}: a Disc before the called station could speak");
        let got = link.poll(at, false).map(|b| (b.header.kind, b.header.session));
        assert_eq!(got, Some((Kind::Disc, id)), "busy {busy}");
    }
}

/// A connect attempt that ran out of tries is not remembered: each ConnectReq has had its
/// answer wait, and a ConnectAck after the last one gets nothing.
#[test]
fn a_connect_attempt_out_of_tries_answers_nothing() {
    let mut net = Net::new(875, 0.0, 0.0);
    net.nodes[1].dead = true;
    net.connect(A, "LA1AAA", "LA2BBB-1", &[]);
    net.settle(120.0);
    assert_eq!(disconnects(&net, A), 1);
    let id = net.sent_headers[0].2.session;
    let t = net.now;
    net.inject(A, 1, &connect_burst(Kind::ConnectAck, id, ("LA1AAA", "LA2BBB-1"), &[], false, 0));
    pass(&mut net, 5.0);
    net.inject(A, 1, &probe(id, false, 0));
    pass(&mut net, 5.0);
    assert_eq!(sent_since(&net, t), []);
}

/// A's Disc after a late ConnectAck is repeated by the digipeater but lost at B, and A
/// hears the repeat of its own burst. That is not B's: when B next sends, A answers.
#[test]
fn the_repeat_of_our_own_disc_does_not_end_the_answers() {
    let digis = &["LA3DDD"][..];
    let mut net = Net::chain(876, 0.0, digis, LinkConfig::default());
    let b = net.b();
    net.connect(A, "LA1AAA", "LA2BBB-1", digis);
    net.run_until(60.0, |n| n.nodes[b].tx.is_some());
    net.abort(A);
    net.run_until(60.0, |n| !sent_by(n, A, Kind::Disc, 0.0).is_empty());
    net.lose_next = Some((1, b));
    net.run_until(120.0, |n| disconnects(n, b) == 1);
    assert_eq!(sent_by(&net, A, Kind::Disc, 0.0).len(), 2);
}

/// A connect burst on an aborted call's id whose call signs cannot be read changes nothing:
/// the caller's next readable retry is still refused.
#[test]
fn an_unreadable_retry_does_not_end_the_refusal_of_an_aborted_call() {
    let mut link = bare_link("LA2BBB", 873);
    let call = connect_burst(Kind::ConnectReq, 7, ("LA1AAA", "LA2BBB"), &[], false, 0);
    link.on_burst(0.0, &call);
    link.abort(0.1);
    let mut unreadable = call.clone();
    unreadable.payload = vec![None];
    link.on_burst(2.0, &unreadable);
    link.on_burst(4.0, &call);
    let turnaround = link.config().turnaround_s;
    assert!(link.poll(4.0 + turnaround, false).is_none(), "the retry was answered");
    assert!(matches!(link.state, State::Idle), "the retry was taken as a new call");
}

/// After the peer's Disc, once our DiscAck has gone out, or after an ABORT while it is
/// on the air, the entry answers only a repeat of that Disc: the peer has closed, so a
/// later data burst on the id is another session's, and gets nothing.
#[test]
fn after_the_peers_disc_only_a_repeat_of_it_is_answered() {
    for abort in [false, true] {
        let mut link = bare_link("LA2BBB", 874);
        let turnaround = link.config().turnaround_s;
        link.on_burst(0.0, &connect_burst(Kind::ConnectReq, 5, ("LA1AAA", "LA2BBB"), &[], false, 0));
        let b = link.poll(turnaround, false).expect("no ConnectAck");
        assert_eq!(b.header.kind, Kind::ConnectAck);
        let mut t = turnaround + link.connect_s();
        link.tx_done(t);
        let mut disc = probe(5, false, 0);
        disc.header.kind = Kind::Disc;
        t += 0.5;
        link.on_burst(t, &disc);
        let b = link.poll(t + turnaround, false).expect("no DiscAck");
        assert_eq!(b.header.kind, Kind::DiscAck);
        if abort {
            link.abort(t + turnaround + 0.05);
        }
        link.tx_done(t + turnaround + link.disc_s());
        assert!(matches!(link.state, State::Idle), "abort {abort}: not closed");
        link.on_burst(t + 5.0, &probe(5, false, 0));
        assert!(link.poll(t + 5.0 + turnaround, false).is_none(), "abort {abort}: a later data burst got a Disc");
        link.on_burst(t + 10.0, &disc);
        let got = link.poll(t + 10.0 + turnaround, false).map(|b| (b.header.kind, b.header.session));
        assert_eq!(got, Some((Kind::DiscAck, 5)), "abort {abort}: the repeated Disc");
    }
}

/// The refusal of an aborted call holds only for its caller: another caller's call on the
/// same id connects.
#[test]
fn another_callers_call_on_a_refused_id_connects() {
    let mut link = bare_link("LA2BBB", 875);
    link.on_burst(0.0, &connect_burst(Kind::ConnectReq, 7, ("LA1AAA", "LA2BBB"), &[], false, 0));
    link.abort(0.1);
    link.on_burst(2.0, &connect_burst(Kind::ConnectReq, 7, ("LA3CCC", "LA2BBB"), &[], false, 0));
    assert!(matches!(link.state, State::Connected(_)), "the other caller's call was refused");
}

/// A newer entry of another caller on the same id does not hide an aborted call's
/// refusal: B aborts A's call, then takes and aborts C's call on the same id; A's retry
/// within its call window is still refused.
#[test]
fn another_callers_ended_session_on_the_id_does_not_hide_a_refusal() {
    let mut link = bare_link("LA2BBB", 876);
    let turnaround = link.config().turnaround_s;
    let a = connect_burst(Kind::ConnectReq, 7, ("LA1AAA", "LA2BBB"), &[], false, 0);
    link.on_burst(0.0, &a);
    link.abort(0.1);
    link.on_burst(1.0, &connect_burst(Kind::ConnectReq, 7, ("LA3CCC", "LA2BBB"), &[], false, 0));
    let b = link.poll(1.0 + turnaround, false).expect("C's call was not answered");
    assert_eq!(b.header.kind, Kind::ConnectAck);
    link.tx_done(1.0 + turnaround + link.connect_s());
    link.abort(2.0);
    link.on_burst(4.0, &a);
    assert!(matches!(link.state, State::Idle), "A's retry was taken as a new call");
}

/// An ABORT while a ConnectReq is on the air keeps its answer wait too.
#[test]
fn a_connect_after_an_abort_during_a_connect_req_waits_for_its_answer() {
    let mut link = bare_link("LA1AAA", 889);
    link.connect(0.0, "LA1AAA", "LA2BBB", &[]).unwrap();
    assert_eq!(link.poll(0.0, false).expect("no ConnectReq").header.kind, Kind::ConnectReq);
    let end = link.connect_s();
    link.abort(0.5 * end);
    link.connect(0.5 * end, "LA1AAA", "LA9QQQ", &[]).unwrap();
    link.tx_done(end);
    let (at, kind, _) = next_burst(&mut link, &mut { end }, 30.0).expect("nothing went");
    let wait_ends = end + link.connect_wait_s(0);
    assert_eq!(kind, Kind::ConnectReq);
    assert!(at >= wait_ends, "the new ConnectReq went at {at:.2}, the last one's wait ends at {wait_ends:.2}");
}

/// The next burst `link` sends on a clear channel within `limit` seconds of `t`: when it
/// starts, its kind and session. `t` is then its end.
fn next_burst(link: &mut Link, t: &mut f64, limit: f64) -> Option<(f64, Kind, u8)> {
    let until = *t + limit;
    while *t < until {
        *t += 0.01;
        if let Some(b) = link.poll(*t, false) {
            let start = *t;
            *t += link.modem.burst_seconds(b.header.level, b.header.ncw as usize) as f64;
            link.tx_done(*t);
            return Some((start, b.header.kind, b.header.session));
        }
    }
    None
}

/// As `next_burst`, without the time.
fn next_kind(link: &mut Link, t: &mut f64, limit: f64) -> Option<(Kind, u8)> {
    next_burst(link, t, limit).map(|b| (b.1, b.2))
}

/// LA2BBB in session 5, which LA1AAA started through `digis`; its ConnectAck has just gone,
/// at the time returned.
fn called(seed: u32, digis: &[&str]) -> (Link, f64) {
    let mut link = bare_link("LA2BBB", seed);
    let (mut t, route) = (0.0, if digis.is_empty() { 0 } else { 1 + digis.len() as u8 });
    link.on_burst(t, &connect_burst(Kind::ConnectReq, 5, ("LA1AAA", "LA2BBB"), digis, false, route));
    assert_eq!(next_kind(&mut link, &mut t, 1.0), Some((Kind::ConnectAck, 5)));
    (link, t)
}

/// A direct ConnectReq of LA3CCC's to LA2BBB, session 7.
fn second_call() -> RxBurst {
    connect_burst(Kind::ConnectReq, 7, ("LA3CCC", "LA2BBB"), &[], false, 0)
}

/// A connect burst whose calls cannot be read does not end the answers. The called
/// station's ConnectAck to an ended connect attempt leads to our Discs, readable or not,
/// and also after an unreadable copy heard before the last digipeater, or an unreadable
/// repeat of our own ConnectReq. A readable connect burst of another session does end them.
#[test]
fn only_a_readable_connect_burst_of_another_session_ends_the_answers() {
    for (digis, other_call) in [(&[][..], false), (&["LA3DDD"][..], false), (&["LA3DDD"][..], true)] {
        let case = format!("via {digis:?}, other call {other_call}");
        let mut link = bare_link("LA1AAA", 877);
        link.connect(0.0, "LA1AAA", "LA2BBB", &via(digis)).unwrap();
        let mut t = 0.0;
        let (_, _, id) = next_burst(&mut link, &mut t, 1.0).expect("no ConnectReq");
        link.abort(t + 0.1);
        let burst = |kind, route| RxBurst {
            payload: vec![None],
            ..connect_burst(kind, id, ("LA1AAA", "LA2BBB"), digis, kind == Kind::ConnectAck && route > 0, route)
        };
        if !digis.is_empty() {
            link.on_burst(t + 0.5, &burst(Kind::ConnectReq, 2));
            link.on_burst(t + 1.0, &burst(Kind::ConnectAck, 1));
        }
        if other_call {
            link.on_burst(t + 1.5, &connect_burst(Kind::ConnectReq, id, ("LA3CCC", "LA4DDD"), &[], false, 0));
        }
        let route = if digis.is_empty() { 0 } else { 2 };
        t += 2.0;
        link.on_burst(t, &burst(Kind::ConnectAck, route));
        let disc = (!other_call).then_some((Kind::Disc, id));
        assert_eq!(next_kind(&mut link, &mut t, 20.0), disc, "{case}: our own Disc");
        link.on_burst(t, &probe(id, !digis.is_empty(), route));
        assert_eq!(next_kind(&mut link, &mut t, 1.0), disc, "{case}: after a data burst");
    }
}

/// An unreadable ConnectAck on a called station's ended session changes nothing: it is a
/// repeat of its own, or another session's.
#[test]
fn an_unreadable_connect_ack_does_not_change_a_called_stations_answers() {
    for digis in [&[][..], &["LA3DDD"][..]] {
        let (mut link, mut t) = called(880, digis);
        link.abort(t);
        let route = if digis.is_empty() { 0 } else { 2 };
        let mut ack = connect_burst(Kind::ConnectAck, 5, ("LA1AAA", "LA2BBB"), digis, route > 0, route);
        ack.payload = vec![None];
        link.on_burst(t + 0.01, &ack);
        let disc = Some((Kind::Disc, 5));
        assert_eq!(next_kind(&mut link, &mut t, 10.0), disc, "via {digis:?}: the first Disc");
        assert_eq!(next_kind(&mut link, &mut t, 10.0), disc, "via {digis:?}: the second Disc");
        link.on_burst(t + 10.0, &ack);
        t += 10.0;
        assert_eq!(next_kind(&mut link, &mut t, 10.0), None, "via {digis:?}: a Disc for the ConnectAck");
        link.on_burst(t, &probe(5, false, route));
        assert_eq!(next_kind(&mut link, &mut t, 1.0), disc, "via {digis:?}: after a data burst");
    }
}

/// A sender ABORTs a transfer, and the Disc that answers the peer's ack is lost. The peer
/// does not send an ack again, so A sends a second Disc: B closes on it, and takes a new
/// call. With the ABORT while A's burst is on the air, and while A has its next burst due
/// after the ack. Direct and through a digipeater.
#[test]
fn a_lost_disc_after_an_ack_is_sent_again() {
    for (digis, limit) in [(&[][..], 10.0), (&["LA3DDD"][..], 25.0)] {
        for (seed, due) in (910..914u32).flat_map(|s| [(s, false), (s, true)]) {
            let case = format!("via {digis:?}, seed {seed}, next burst due {due}");
            let mut net = quiet_session(seed, digis);
            let b = net.b();
            net.write(A, &data(8000, seed));
            let from = net.now;
            net.run_until(60.0, |n| sent_by(n, A, Kind::Data, from).len() == 2);
            let acks = sent_by(&net, b, Kind::Data, from).len();
            let next_due = |n: &Net| {
                matches!(&n.nodes[A].node.link.state,
                    State::Connected(s) if matches!(s.phase, Phase::Respond { initiated: false, .. }))
            };
            if due {
                net.run_until(60.0, next_due);
            }
            let t0 = net.now;
            net.abort(A);
            net.connect(A, "LA1AAA", "LA2BBB-1", digis);
            net.run_until(60.0, |n| sent_by(n, b, Kind::Data, from).len() > acks);
            net.lose_next = Some((b - 1, b));
            let closed = run_for(&mut net, 60.0, |n| disconnects(n, b) == 1);
            assert!(net.lose_next.is_none(), "{case}: no Disc was lost");
            assert!(closed && net.now - t0 < limit, "{case}: B closed {:.1} s after the ABORT", net.now - t0);
            assert!(run_for(&mut net, 60.0, |n| n.both_connected()), "{case}: the new call failed");
        }
    }
}

/// A session with LA2BBB-1 through `digis`, quiet, the station that is to ABORT (the caller or the
/// called one), the other end, and the path as a new call from the first one names it.
fn quiet_pair(seed: u32, digis: &'static [&'static str], caller: bool) -> (Net, usize, usize, Vec<&'static str>) {
    let mut net = quiet_session(seed, digis);
    let b = net.b();
    net.nodes[A].node.link.set_listen(true);
    let mut path = digis.to_vec();
    if caller {
        return (net, A, b, path);
    }
    path.reverse();
    (net, b, A, path)
}

/// `me` ABORTs and calls the other end again at once.
fn abort_and_call(net: &mut Net, me: usize, path: &[&str]) {
    net.abort(me);
    let calls = if me == A { ("LA1AAA", "LA2BBB-1") } else { ("LA2BBB-1", "LA1AAA") };
    net.connect(me, calls.0, calls.1, path);
}

/// The peer must close the old session and take the new call.
fn abort_and_redial(net: &mut Net, me: usize, peer: usize, path: &[&str]) {
    abort_and_call(net, me, path);
    let connected = |n: &Net| disconnects(n, peer) == 1 && n.both_connected();
    assert!(run_for(net, 60.0, connected), "{path:?}, station {me} aborts: the new call failed");
}

/// Both ends' first bursts meet at the digipeater. The called station ABORTs while its burst
/// is on the air, or in the wait after it: the caller's retry must not take both Discs.
#[test]
fn an_abort_after_two_bursts_met_does_not_lose_both_discs_to_the_retry() {
    for (seed, after) in (930..934u32).flat_map(|s| [(s, 1.0), (s, 5.0), (s, 9.0)]) {
        let (mut net, me, peer, path) = quiet_pair(seed, &["LA3DDD"], false);
        net.write(me, &data(20_000, seed));
        net.write(peer, &data(20_000, seed + 1));
        pass(&mut net, after);
        abort_and_redial(&mut net, me, peer, &path);
    }
}

/// The peer is sending a file, and the Disc that answers its burst is lost. On a routed
/// session a second Disc closes it. A direct one gets a Disc after its retry, which the new
/// call's ConnectReq must not meet.
#[test]
fn a_lost_answer_disc_to_data_is_made_good() {
    for (digis, limit) in [(&[][..], 15.0), (&["LA3DDD"][..], 12.0), (&["LA3A", "LA3B"][..], 20.0)] {
        for (seed, caller) in (940..943u32).flat_map(|s| [(s, true), (s, false)]) {
            let (mut net, me, peer, path) = quiet_pair(seed, digis, caller);
            net.write(peer, &data(8000, seed));
            let due = |n: &Net| {
                matches!(&n.nodes[me].node.link.state,
                    State::Connected(s) if matches!(s.phase, Phase::Respond { initiated: false, .. }))
            };
            assert!(run_for(&mut net, 60.0, due), "no answer was due");
            let t0 = net.now;
            abort_and_call(&mut net, me, &path);
            let next = if caller { peer - 1 } else { peer + 1 };
            net.run_until(60.0, |n| !sent_by(n, me, Kind::Disc, t0).is_empty());
            net.lose_next = Some((next, peer));
            let closed = run_for(&mut net, 120.0, |n| disconnects(n, peer) == 1);
            let case = format!("via {digis:?}, seed {seed}, caller aborts {caller}");
            assert!(net.lose_next.is_none(), "{case}: no Disc was lost");
            assert!(closed && net.now - t0 < limit, "{case}: the peer closed after {:.1} s", net.now - t0);
            assert!(run_for(&mut net, 60.0, |n| n.both_connected()), "{case}: the new call failed");
        }
    }
}

/// Direct, and just connected: the first bursts of both ends met. The called station ABORTs
/// as the caller sends its burst again, and its first Disc is lost. The caller's next retry
/// must not meet the second Disc.
#[test]
fn a_direct_callers_retry_does_not_meet_the_second_disc() {
    for (seed, after) in [960, 964, 967, 970].into_iter().flat_map(|s| [(s, 7.0), (s, 9.0)]) {
        let mut net = Net::chain(seed, 0.0, &[], LinkConfig::default());
        let b = net.b();
        net.nodes[A].node.link.set_listen(true);
        net.connect(A, "LA1AAA", "LA2BBB-1", &[]);
        net.run_until(60.0, |n| n.both_connected());
        pass(&mut net, 8.0);
        net.write(b, &data(20_000, seed));
        net.write(A, &data(20_000, seed + 1));
        pass(&mut net, after);
        let t0 = net.now;
        abort_and_call(&mut net, b, &[]);
        net.run_until(30.0, |n| !sent_by(n, b, Kind::Disc, t0).is_empty());
        net.lose_next = Some((b, A));
        let connected = |n: &Net| disconnects(n, A) == 1 && n.both_connected();
        assert!(run_for(&mut net, 40.0, connected), "seed {seed}, ABORT after {after} s: the new call failed");
        assert!(net.lose_next.is_none(), "seed {seed}: no Disc was lost");
    }
}

/// The ABORT comes just as the peer starts a burst that we cannot hear. It takes the first
/// Disc with it, but must not take the second.
#[test]
fn a_burst_we_cannot_hear_does_not_take_both_discs() {
    for digis in [&["LA3DDD"][..], &["LA3A", "LA3B"][..]] {
        for (seed, caller) in (950..953u32).flat_map(|s| [(s, true), (s, false)]) {
            for after in [0.1, 0.5] {
                let (mut net, me, peer, path) = quiet_pair(seed, digis, caller);
                net.write(peer, &data(20_000, seed));
                let from = net.now;
                net.run_until(60.0, |n| !sent_by(n, peer, Kind::Data, from).is_empty());
                pass(&mut net, after);
                abort_and_redial(&mut net, me, peer, &path);
            }
        }
    }
}

/// DISCONNECT, its Disc lost, then ABORT: the ABORT's Disc closes B, which takes a new
/// call. With the ABORT while the Disc is on the air, and after it.
#[test]
fn an_abort_after_a_lost_disconnect_disc_still_closes_the_peer() {
    for (digis, limit) in [(&[][..], 6.0), (&["LA3DDD"][..], 15.0)] {
        for (seed, on_air) in (920..924u32).flat_map(|s| [(s, false), (s, true)]) {
            let case = format!("via {digis:?}, seed {seed}, Disc on the air {on_air}");
            let mut net = quiet_session(seed, digis);
            let b = net.b();
            let t0 = net.now;
            net.lose_next = Some((b - 1, b));
            net.disconnect(A);
            net.run_until(30.0, |n| !sent_by(n, A, Kind::Disc, t0).is_empty());
            if !on_air {
                net.run_until(30.0, |n| n.nodes[A].tx.is_none());
            }
            net.abort(A);
            net.connect(A, "LA1AAA", "LA2BBB-1", digis);
            let closed = run_for(&mut net, 60.0, |n| disconnects(n, b) == 1);
            assert!(closed && net.now - t0 < limit, "{case}: B closed {:.1} s after the DISCONNECT", net.now - t0);
            assert!(run_for(&mut net, 60.0, |n| n.both_connected()), "{case}: the new call failed");
        }
    }
}

/// After an ABORT, a called station on a routed session waits only as long as the answer to
/// its last burst can take, not for its longer retry wait. With the ABORT while the burst is
/// on the air, and after it.
#[test]
fn an_abort_waits_for_the_answer_and_not_for_the_retry() {
    for on_air in [true, false] {
        let (mut link, mut t) = called(881, &["LA3DDD"]);
        link.send_data(&[1; 50]);
        while link.poll(t, false).is_none() {
            t += 0.01;
        }
        let State::Connected(s) = &link.state else { panic!("not connected") };
        let (end, answer_s) = (t + s.last_tx_s, link.response_wait(1, s.last_tx_s));
        assert!(link.retry_wait(1, false, s.last_tx_s) > answer_s + 5.0, "the two waits are alike");
        if on_air {
            link.abort(t + 0.1);
        }
        link.tx_done(end);
        t = end;
        if !on_air {
            link.abort(t + 0.1);
        }
        let (at, kind, _) = next_burst(&mut link, &mut t, 60.0).expect("no Disc");
        assert_eq!(kind, Kind::Disc);
        assert!(
            (at - end - answer_s).abs() < 0.03,
            "on the air {on_air}: Disc after {:.2} s, not {answer_s:.2} s",
            at - end
        );
    }
}

/// The live session's data falls due between the two Discs of an ended one. It waits for
/// the second, and the second does not wait for it.
#[test]
fn live_data_and_our_second_disc_do_not_block_each_other() {
    let (mut link, mut t) = called(882, &[]);
    link.abort(t);
    link.on_burst(t, &second_call());
    assert_eq!(next_kind(&mut link, &mut t, 1.0), Some((Kind::ConnectAck, 7)));
    assert_eq!(next_kind(&mut link, &mut t, 5.0), Some((Kind::Disc, 5)));
    link.send_data(&[1; 100]);
    assert_eq!(next_kind(&mut link, &mut t, 5.0), Some((Kind::Disc, 5)));
    assert_eq!(next_kind(&mut link, &mut t, 5.0), Some((Kind::Data, 7)));
}

/// Our own Disc also gives way to the live session's wait for an answer.
#[test]
fn our_own_disc_gives_way_to_the_live_sessions_answer_wait() {
    let (mut link, mut t) = called(883, &[]);
    link.abort(t);
    link.on_burst(t, &second_call());
    assert_eq!(next_kind(&mut link, &mut t, 1.0), Some((Kind::ConnectAck, 7)));
    link.send_data(&[1; 100]);
    link.on_burst(t, &probe(7, false, 0));
    assert_eq!(next_kind(&mut link, &mut t, 1.0), Some((Kind::Data, 7)), "our answer to the poll");
    let wait_ends = t + link.config().response_timeout_s;
    let (at, kind, id) = next_burst(&mut link, &mut t, 5.0).expect("no Disc");
    assert_eq!((kind, id), (Kind::Disc, 5));
    assert!(at >= wait_ends, "the Disc went {:.2} s before the live session's wait ended", wait_ends - at);
}

/// An ABORT of the live session while an ended one's first Disc is on the air keeps that
/// Disc's wait and its second Disc.
#[test]
fn an_abort_keeps_the_wait_of_an_ended_sessions_disc_on_the_air() {
    let (mut link, mut t) = called(884, &[]);
    link.abort(t);
    link.on_burst(t, &second_call());
    assert_eq!(next_kind(&mut link, &mut t, 1.0), Some((Kind::ConnectAck, 7)));
    while link.poll(t, false).is_none() {
        t += 0.01;
    }
    link.abort(t + 0.1);
    t += link.disc_s();
    link.tx_done(t);
    let wait_ends = t + link.config().response_timeout_s;
    let (at, kind, id) = next_burst(&mut link, &mut t, 5.0).expect("nothing went");
    assert!(at >= wait_ends, "a burst went {:.2} s before the Disc's wait ended", wait_ends - at);
    let mut sent = vec![(kind, id)];
    while let Some(b) = next_kind(&mut link, &mut t, 5.0) {
        sent.push(b);
    }
    assert_eq!(sent, [(Kind::Disc, 5), (Kind::Disc, 7), (Kind::Disc, 7)]);
}

/// An ABORT with an answer due sends the Disc also if the answer misses its slot.
#[test]
fn a_disc_goes_though_the_answer_due_at_the_abort_missed_its_slot() {
    let (mut link, mut t) = called(885, &[]);
    link.on_burst(t, &probe(5, false, 0));
    link.abort(t + 0.05);
    t += 2.0 * link.config().turnaround_s + 0.1;
    assert_eq!(next_kind(&mut link, &mut t, 5.0), Some((Kind::Disc, 5)));
}

/// A new call from the ended session's caller, on the same id once its call window is over,
/// drops our Disc still held back: it would end the new session.
#[test]
fn a_new_call_from_the_same_caller_drops_our_own_disc() {
    let (mut link, mut t) = called(886, &[]);
    t += link.connect_window_s(0);
    link.abort(t);
    assert!(link.poll(t, true).is_none());
    t += 1.0;
    link.on_burst(t, &connect_burst(Kind::ConnectReq, 5, ("LA1AAA", "LA2BBB"), &[], false, 0));
    assert_eq!(next_kind(&mut link, &mut t, 1.0), Some((Kind::ConnectAck, 5)));
    assert_eq!(next_kind(&mut link, &mut t, 10.0), None, "our Disc went into the new session");
}

/// The busy timeout ends a session: two Discs go once the channel is clear, also if a
/// DISCONNECT's Disc went before the carrier came. The peer is silent.
#[test]
fn a_session_the_busy_timeout_ended_sends_two_discs() {
    for disconnect in [false, true] {
        let (mut link, mut t) = called(887, &[]);
        if disconnect {
            link.disconnect(t);
            assert_eq!(next_kind(&mut link, &mut t, 10.0), Some((Kind::Disc, 5)));
        } else {
            link.send_data(&[1; 50]);
        }
        let limit = t + link.busy_timeout_s(0) + 5.0;
        while link.is_connected() {
            t += 0.1;
            assert!(t < limit, "the busy timeout did not end the session");
            assert!(link.poll(t, true).is_none());
        }
        let mut sent = Vec::new();
        while let Some(b) = next_kind(&mut link, &mut t, 10.0) {
            sent.push(b);
        }
        assert_eq!(sent, [(Kind::Disc, 5); 2], "DISCONNECT {disconnect}");
    }
}

/// The id of an ended session, or of a connect attempt nobody answered, is not picked for a
/// new call until `heard_id_s` after the end.
#[test]
fn an_ended_sessions_id_is_not_picked_again() {
    for session in [true, false] {
        let mut link = if session { called(888, &[]).0 } else { bare_link("LA2BBB", 888) };
        let end = 100.0;
        let id = if session {
            5
        } else {
            link.connect(end - 5.0, "LA2BBB", "LA1AAA", &[]).unwrap();
            next_burst(&mut link, &mut { end - 5.0 }, 1.0).expect("no ConnectReq").2
        };
        link.abort(end);
        let now = end + link.heard_id_s() - 1.0;
        let other = if id == 20 { 21 } else { 20 };
        for i in (1..=255).filter(|&i| i != id && i != other) {
            link.heard_ids[i as usize] = now;
        }
        assert!((0..30).all(|_| link.pick_session_id(now) == other), "session {session}: id {id} was picked");
    }
}

/// A call aborted before our ConnectAck went out answers nothing: the caller has never
/// heard us, so a data burst on the id is another session's.
#[test]
fn a_call_aborted_before_our_connect_ack_answers_nothing() {
    let mut link = bare_link("LA2BBB", 878);
    let turnaround = link.config().turnaround_s;
    link.on_burst(0.0, &connect_burst(Kind::ConnectReq, 5, ("LA1AAA", "LA2BBB"), &[], false, 0));
    link.abort(0.1);
    assert!(link.poll(5.0, false).is_none(), "a Disc of our own went");
    link.on_burst(6.0, &probe(5, false, 0));
    assert!(link.poll(6.0 + turnaround, false).is_none(), "the data burst got an answer");
}

/// The Disc of an aborted session, held back by a busy channel, gives way to the live
/// session's answer: a call comes in, and its ConnectAck goes first, in its slot.
#[test]
fn our_own_disc_gives_way_to_the_live_sessions_answer() {
    let mut link = bare_link("LA2BBB", 879);
    let turnaround = link.config().turnaround_s;
    let sent = |link: &mut Link, t: f64| link.poll(t, false).map(|b| (b.header.kind, b.header.session));
    link.on_burst(0.0, &connect_burst(Kind::ConnectReq, 5, ("LA1AAA", "LA2BBB"), &[], false, 0));
    assert_eq!(sent(&mut link, turnaround), Some((Kind::ConnectAck, 5)));
    let t = turnaround + link.connect_s();
    link.tx_done(t);
    link.abort(t + 0.1);
    let t = t + 5.0;
    assert!(link.poll(t, true).is_none(), "the Disc went on a busy channel");
    link.on_burst(t, &connect_burst(Kind::ConnectReq, 7, ("LA3CCC", "LA2BBB"), &[], false, 0));
    assert_eq!(sent(&mut link, t + 0.01), None, "the Disc went ahead of the ConnectAck");
    assert_eq!(sent(&mut link, t + turnaround), Some((Kind::ConnectAck, 7)));
}
