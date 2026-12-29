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
/// starts it 7 s to 9 s after its ConnectAck, as A's wait for it ends, and neither end
/// hears the other start. The Disc is lost. A's second Disc, after the wait for a
/// DiscAck, closes B within 20 s of the ABORT; B's own retry would come only some 25 s
/// later.
#[test]
fn a_disc_that_met_the_called_stations_first_burst_is_sent_again() {
    let digis = &["LA3DDD"][..];
    for (seed, after) in (900..904u32).flat_map(|s| [(s, 7.0), (s, 8.0), (s, 9.0)]) {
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
        assert!(closed && net.now - t0 < 20.0, "{case}: B closed {:.1} s after A's ABORT", net.now - t0);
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

/// A connect burst on an aborted call's id whose call signs cannot be read stops the
/// answers but not the refusal: the caller's next readable retry is still refused.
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

/// A routed connect attempt, aborted after its ConnectReq. Copies of the called station's
/// ConnectAck heard part way along the route, their calls unreadable, silence the entry;
/// the readable ConnectAck over the whole route ends the silence, so our Disc goes and a
/// later data burst is answered. A readable copy heard part way does not end it, nor does
/// anything once a readable connect burst of another session has come.
#[test]
fn a_readable_connect_ack_ends_the_silence_of_an_unreadable_copy() {
    #[derive(Clone, Copy, Debug)]
    enum Hear {
        /// The ConnectAck with this route field: 1 as the called station sends it, one more
        /// for each repeat.
        Unreadable(u8),
        Readable(u8),
        OtherCall,
    }
    use Hear::*;
    let (one, two) = (&["LA3DDD"][..], &["LA3A", "LA3B"][..]);
    let cases = [
        (one, &[Unreadable(1), Readable(2)][..], true),
        (two, &[Unreadable(1), Unreadable(2), Readable(3)][..], true),
        (one, &[Unreadable(1), Readable(1)][..], false),
        (one, &[Unreadable(1), OtherCall, Readable(2)][..], false),
    ];
    for (digis, heard, answers) in cases {
        let mut link = bare_link("LA1AAA", 877);
        link.connect(0.0, "LA1AAA", "LA2BBB", &via(digis)).unwrap();
        let id = link.poll(0.0, false).expect("no ConnectReq").header.session;
        let mut t = link.connect_s();
        link.tx_done(t);
        link.abort(t + 0.1);
        for hear in heard {
            t += 1.0;
            let ack = |route| connect_burst(Kind::ConnectAck, id, ("LA1AAA", "LA2BBB"), digis, true, route);
            let burst = match *hear {
                Unreadable(route) => RxBurst { payload: vec![None], ..ack(route) },
                Readable(route) => ack(route),
                OtherCall => connect_burst(Kind::ConnectReq, id, ("LA3CCC", "LA4DDD"), &[], true, 0),
            };
            link.on_burst(t, &burst);
        }
        let hops = digis.len() as u8;
        let due = t + link.response_wait(hops, 0.0);
        let mut sent = None;
        while sent.is_none() && t < due + 10.0 {
            t += 0.01;
            sent = link.poll(t, false).map(|b| (b.header.kind, b.header.session));
        }
        let disc = answers.then_some((Kind::Disc, id));
        assert_eq!(sent, disc, "{heard:?}: after the ConnectAck");
        if sent.is_some() {
            t += link.disc_s();
            link.tx_done(t);
        }
        link.on_burst(t + 0.5, &probe(id, true, 1 + hops));
        let answer = link.poll(t + 0.5 + link.config().turnaround_s, false).map(|b| (b.header.kind, b.header.session));
        assert_eq!(answer, disc, "{heard:?}: after a data burst");
    }
}

/// A called station that ABORTs while its ConnectAck is on the air, or while it waits for
/// the digipeater to repeat it, is not silenced by an unreadable repeat: its Disc goes, and
/// the caller's data is answered. An unreadable ConnectAck after that wait does silence it.
#[test]
fn an_unreadable_repeat_of_our_own_connect_ack_does_not_silence_the_entry() {
    let digis = &["LA3DDD"][..];
    for (on_air, late) in [(true, false), (false, false), (true, true), (false, true)] {
        let case = format!("ABORT with the ConnectAck on the air {on_air}, late {late}");
        let mut link = bare_link("LA2BBB", 880);
        let turnaround = link.config().turnaround_s;
        link.on_burst(0.0, &connect_burst(Kind::ConnectReq, 5, ("LA1AAA", "LA2BBB"), digis, false, 2));
        assert_eq!(link.poll(turnaround, false).expect("no ConnectAck").header.kind, Kind::ConnectAck);
        let end = turnaround + link.connect_s();
        if on_air {
            link.abort(end - 0.1);
        }
        link.tx_done(end);
        if !on_air {
            link.abort(end + 0.1);
        }
        let echo_s = link.connect_s() + turnaround;
        let wait_ends = end + echo_s + link.config().hop_margin_s;
        let mut echo = connect_burst(Kind::ConnectAck, 5, ("LA1AAA", "LA2BBB"), digis, true, 2);
        echo.payload = vec![None];
        link.on_burst(if late { wait_ends + 0.1 } else { end + echo_s }, &echo);
        let t = wait_ends + 0.2;
        let disc = (!late).then_some((Kind::Disc, 5));
        let sent = link.poll(t, false).map(|b| (b.header.kind, b.header.session));
        assert_eq!(sent, disc, "{case}: our own Disc");
        if sent.is_some() {
            link.tx_done(t + link.disc_s());
        }
        let t = t + link.disc_s() + 0.5;
        link.on_burst(t, &probe(5, false, 2));
        let answer = link.poll(t + turnaround, false).map(|b| (b.header.kind, b.header.session));
        assert_eq!(answer, disc, "{case}: after a data burst");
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
