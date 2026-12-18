//! Ends other than ABORT, and the table of ended sessions as a whole.

use super::*;

/// #86: A ABORTs while connecting, after B has answered. B's ConnectAck to A's first
/// ConnectReq is lost, and A aborts once its retry has gone out. B's ConnectAck to the
/// retry gets A's Disc in its slot, and B closes on it, long before its own link-lost
/// timeout. Direct and through a digipeater.
#[test]
fn an_abort_while_connecting_closes_a_peer_that_answered() {
    for (seed, digis) in [(860, &[][..]), (861, &["LA3DDD"][..])] {
        let mut net = Net::chain(seed, 0.0, digis, LinkConfig::default());
        let b = net.b();
        net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &via(digis)).unwrap();
        net.run_until(30.0, |n| !sent_by(n, b, Kind::ConnectAck, 0.0).is_empty());
        // A's neighbour's next burst to A, B's ConnectAck or its repeat, is lost.
        net.lose_next = Some((1, A));
        net.run_until(30.0, |n| sent_by(n, A, Kind::ConnectReq, 0.0).len() == 2 && n.nodes[A].tx.is_none());
        let case = format!("via {digis:?}");
        assert!(net.lose_next.is_none(), "{case}: B's ConnectAck was not lost");
        assert!(net.nodes[b].node.link.is_connected(), "{case}: B is not connected");
        let t0 = net.now;
        net.abort(A);
        let closed = run_for(&mut net, 10.0, |n| n.has(b, &LinkEvent::Disconnected));
        assert!(closed, "{case}: B still connected 10 s after A's ABORT");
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
            net.nodes[A].node.link.send_data(&data(100, seed));
        } else {
            net.nodes[A].node.link.disconnect(t0);
        }
        net.run_until(300.0, |n| disconnects(n, A) == 1 && n.nodes.iter().all(|x| x.tx.is_none()));
        assert_eq!(sent_by(&net, b, Kind::DiscAck, t0).len(), usize::from(!lost), "link lost {lost}");
        let t = net.now + 1.0;
        assert_eq!(answered_with_a_disc(&mut net.nodes[A].node.link, id, t), lost, "link lost {lost}");
    }
}

/// An ABORT between two ConnectReqs keeps the last one's answer wait: a CONNECT right after
/// it sends its first ConnectReq only once a late ConnectAck could no longer be on the air.
#[test]
fn a_connect_after_an_abort_between_connect_reqs_waits_for_the_last_ones_answer() {
    let modem = Arc::new(Modem::new(OfdmParams::narrow(), 0.1));
    let mut link = Link::new(modem, LinkConfig::default(), 871);
    link.set_mycalls(vec!["LA1AAA".into()]);
    link.connect(0.0, "LA1AAA", "LA2BBB", &[]).unwrap();
    let b = link.poll(0.0, false).expect("no ConnectReq");
    assert_eq!(b.header.kind, Kind::ConnectReq);
    let end = link.modem.burst_seconds(b.header.level, b.header.ncw as usize) as f64;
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
/// DiscAck. A, the called station, ABORTs a session through two digipeaters; its Disc
/// goes, and its long wait runs. Meanwhile A takes a direct call, answers a poll in it,
/// and ABORTs that session while it waits for the peer's next burst, a much shorter wait.
/// A CONNECT follows. Nothing of A's own goes before the first wait ends.
#[test]
fn a_later_end_does_not_shorten_an_earlier_discs_wait() {
    let modem = Arc::new(Modem::new(OfdmParams::narrow(), 0.1));
    let mut link = Link::new(modem, LinkConfig::default(), 870);
    link.set_mycalls(vec!["LA1AAA".into()]);
    link.set_listen(true);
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
