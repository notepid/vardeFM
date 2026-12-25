//! Direct sessions: data, acknowledgements, BUFFER reports, rate choice, keepalive,
//! disconnect, and retries that collide.

use super::*;

#[test]
fn write_is_reported_even_when_the_buffer_length_is_unchanged() {
    // A write that lands in the same tick as the ack draining an equal amount leaves
    // the buffer length as last reported. The host still needs a report newer than
    // its write, so one must follow.
    let mut net = Net::new(9, 0.0, 0.0);
    net.connect(A, "LA1AAA", "LA2BBB-1", &[]);
    net.run_until(60.0, Net::both_connected);
    let d = data(10, 9);
    net.write(A, &d);
    net.run_until(60.0, |n| n.nodes[1].host_rx.len() >= d.len());
    assert_eq!(net.nodes[A].events.last(), Some(&LinkEvent::Buffer(10)));
    // Stop one tick before B's ack reaches A, then write as much again.
    net.run_until(60.0, |n| n.air.iter().any(|a| a.1 == A && a.0 <= n.now + DT));
    let before = net.nodes[A].events.len();
    net.write(A, &d);
    net.step();
    let reports: Vec<_> = net.nodes[A].events[before..].iter().filter(|e| matches!(e, LinkEvent::Buffer(_))).collect();
    // Buffer(20) would mean the ack missed this tick (the setup drifted), not a bug.
    assert_eq!(reports, [&LinkEvent::Buffer(10)], "none = write went unreported; Buffer(20) = ack not in this tick");
}

#[test]
fn write_that_changes_the_buffer_length_is_reported_once() {
    let mut net = Net::new(9, 0.0, 0.0);
    net.connect(A, "LA1AAA", "LA2BBB-1", &[]);
    net.run_until(60.0, Net::both_connected);
    let before = net.nodes[A].events.len();
    net.write(A, &data(10, 9));
    // No ack can come back within two ticks, so the length stays 10 throughout.
    net.step();
    net.step();
    let reports: Vec<_> = net.nodes[A].events[before..].iter().filter(|e| matches!(e, LinkEvent::Buffer(_))).collect();
    assert_eq!(reports, [&LinkEvent::Buffer(10)]);
}

#[test]
fn clean_session() {
    session(0.0, 0.0, 1);
}

#[test]
fn lossy_session() {
    session(0.15, 0.15, 2);
    session(0.3, 0.1, 3);
}

#[test]
fn dead_peer_is_detected() {
    let mut net = Net::new(8, 0.0, 0.0);
    net.connect(0, "LA1AAA", "LA2BBB-1", &[]);
    net.run_until(60.0, |n| n.nodes[0].node.link.is_connected() && n.nodes[1].node.link.is_connected());
    net.nodes[1].dead = true;
    net.write(0, b"hello?");
    let t = net.run_until(120.0, |n| n.nodes[0].node.link.is_idle());
    assert!(t < 60.0, "took {t} s");
    assert!(net.has(0, &LinkEvent::Disconnected));
    net.settle(60.0);
}

#[test]
fn idle_link_is_kept_alive_then_dropped_when_peer_dies() {
    let mut net = Net::new(9, 0.0, 0.0);
    net.connect(0, "LA1AAA", "LA2BBB-1", &[]);
    net.run_until(60.0, |n| n.nodes[0].node.link.is_connected() && n.nodes[1].node.link.is_connected());
    // Quiet for two minutes: keepalives keep both ends connected.
    net.run_until(130.0, |n| n.now > 120.0);
    assert!(net.nodes[0].node.link.is_connected() && net.nodes[1].node.link.is_connected());
    // Then the caller disappears without a word; the called side notices.
    net.nodes[0].dead = true;
    net.run_until(200.0, |n| n.nodes[1].node.link.is_idle());
    net.settle(60.0);
}

#[test]
fn rate_choice_accounts_for_drive_per_level() {
    for params in [OfdmParams::narrow(), OfdmParams::wide()] {
        let modem = Modem::new(params, 0.1);
        let name = modem.ofdm.p.name;
        let top = LEVELS.len() as u8 - 1;
        for l in 0..=top {
            // Just above the threshold, measured on a burst at that level.
            let at = SNR_THRESHOLDS_DB[l as usize] + SNR_MARGIN_DB + 0.05;
            assert!(level_by_snr(&modem, at, l) >= l, "{name} level {l}");
            // The same channel measured on a louder level-0 burst (the model is invertible
            // below the ceilings).
            let at0 = modem.predict_snr_db(at, l, 0);
            assert!(level_by_snr(&modem, at0, 0) >= l, "{name} level {l}: {at:.2} dB -> {at0:.2} dB at level 0");
            // A level never predicts above its own ceiling, nor above the measurement
            // plus the drive difference.
            for to in 0..=top {
                let pred = modem.predict_snr_db(at, l, to);
                assert!(pred <= modem.ofdm.p.level_snr_ceiling_db[to as usize] + 0.01);
                assert!(pred <= at + modem.level_gain_db(l, to).max(0.0) + 0.01, "{name} {l}->{to}: {pred}");
            }
        }
        // Well below the ceilings, a loud burst's SNR overstates what a softer, faster
        // level would get by about the drive difference.
        let gain = modem.level_gain_db(top, 0);
        assert!(gain > 0.0);
        let pred = modem.predict_snr_db(5.0, 0, top);
        assert!((pred - (5.0 - gain)).abs() < 0.5, "{name}: {pred} vs {}", 5.0 - gain);
        // At the ceiling the measurement says nothing about the channel.
        let ceiling0 = modem.ofdm.p.level_snr_ceiling_db[0];
        assert_eq!(level_by_snr(&modem, ceiling0 + 1.0, 0), top);
        assert_eq!(level_by_snr(&modem, -10.0, top), 0);
        assert_eq!(level_by_snr(&modem, 60.0, 0), top);
    }
}

#[test]
fn predicted_snr_matches_the_simulator() {
    // Measured with the `level_table` benchmark (wide mode): at 24 dB CNR a level-4
    // burst reports 18.0 dB and a level-5 burst 16.9 dB; at 12 dB CNR a level-0 burst
    // reports 8.3 dB and a level-5 burst 4.7 dB.
    let modem = Modem::new(OfdmParams::wide(), 0.1);
    let p = modem.predict_snr_db(18.0, 4, 5);
    assert!((p - 16.9).abs() < 0.7, "L4 -> L5 at 24 dB CNR: {p:.1}");
    let p = modem.predict_snr_db(8.3, 0, 5);
    assert!((p - 4.7).abs() < 1.0, "L0 -> L5 at 12 dB CNR: {p:.1}");
    // Narrow: at 14 dB CNR a level-4 burst reports 15.9 dB and a level-5 burst 15.3 dB.
    let modem = Modem::new(OfdmParams::narrow(), 0.1);
    let p = modem.predict_snr_db(15.9, 4, 5);
    assert!((p - 15.3).abs() < 1.0, "narrow L4 -> L5 at 14 dB CNR: {p:.1}");
}

#[test]
fn longer_resend_of_a_stored_segment_is_kept() {
    // A segment that arrived ahead of a gap is resent at a faster level, where one
    // codeword holds more bytes from the same offset. The receiver acknowledges the
    // resend, so the sender never sends those extra bytes again.
    let mut net = Net::new(50, 0.0, 0.0);
    net.connect(0, "LA1AAA", "LA2BBB-1", &[]);
    net.run_until(60.0, |n| n.both_connected());
    let now = net.now;
    let link = &mut net.nodes[1].node.link;
    let State::Connected(s) = &link.state else { panic!("not connected") };
    let id = s.id;
    link.take_events();

    let top = LEVELS.len() as u8 - 1;
    let cap = |level: u8| Modem::payload_bytes(level) - SEGMENT_HEADER;
    let (short, long) = (cap(0), cap(top));
    assert!(long > short);
    let d = data(short + long, 51);
    // One Data burst with one segment: `bytes` at offset `off`.
    let segment = |burst_id: u8, level: u8, off: usize, bytes: &[u8]| {
        let mut cw = (off as u32).to_be_bytes()[1..].to_vec();
        cw.push(bytes.len() as u8);
        cw.extend_from_slice(bytes);
        cw.resize(Modem::payload_bytes(level), 0);
        let header = Header { kind: Kind::Data, session: id, level, ncw: 1, burst_id, ..Header::default() };
        RxBurst { header, payload: vec![Some(cw)], snr_db: 30.0, end_sample: 0, level: Default::default() }
    };
    // Ahead of the gap, at level 0; then the same offset at the top level, with more bytes.
    link.on_burst(now, &segment(1, 0, short, &d[short..2 * short]));
    link.on_burst(now + 1.0, &segment(2, top, short, &d[short..]));
    assert!(link.take_events().iter().all(|e| !matches!(e, LinkEvent::Data(_))), "delivered past the gap");
    // The gap is filled: everything acknowledged must come out.
    link.on_burst(now + 2.0, &segment(3, 0, 0, &d[..short]));
    let got: Vec<u8> = link
        .take_events()
        .into_iter()
        .filter_map(|e| if let LinkEvent::Data(x) = e { Some(x) } else { None })
        .flatten()
        .collect();
    assert_eq!(got.len(), d.len(), "bytes of the longer resend were dropped");
    assert_eq!(got, d);
}

#[test]
fn closed_session_answers_only_its_peers_disc() {
    // The caller did not hear our DiscAck and sends its Disc again. We answer in our
    // slot with the session's own flags, and only a Disc that came the session's way.
    for (digis, peer, own_flags) in [(&[][..], (false, 0), 0), (&["LA3DDD"][..], (false, 2), FLAG_ROUTED | FLAG_UP)] {
        let mut net = Net::chain(42, 0.0, digis, LinkConfig::default());
        let b = net.b();
        net.connect(A, "LA1AAA", "LA2BBB-1", digis);
        net.run_until(120.0, |n| n.both_connected());
        let State::Connected(s) = &net.nodes[b].node.link.state else { panic!("not connected") };
        let id = s.id;
        net.disconnect(A);
        net.run_until(120.0, |n| n.both_idle());
        let now = net.now + 1.0;
        let link = &mut net.nodes[b].node.link;
        let slot = now + link.config().turnaround_s;
        let disc = |(up, route): (bool, u8)| RxBurst {
            header: Header { kind: Kind::Disc, ..probe(id, up, route).header },
            ..probe(id, up, route)
        };
        for other in all_but(peer) {
            link.on_burst(now, &disc(other));
            assert!(link.poll(slot, false).is_none(), "via {digis:?}: answered {other:?}");
        }
        link.on_burst(now, &disc(peer));
        assert!(link.poll(now, false).is_none(), "via {digis:?}: answered before the slot");
        let ack = link.poll(slot, false).expect("answers its peer's Disc");
        assert_eq!(
            (ack.header.kind, ack.header.session, ack.header.flags),
            (Kind::DiscAck, id, own_flags),
            "via {digis:?}"
        );
    }
}

#[test]
fn direct_ends_retrying_together_recover() {
    // Two stations that hear each other, no digipeater. Once connected and quiet, both
    // get 2 kB at the same instant, so both start a burst of their own and some of
    // these collide. Then both retry after the same wait, give or take the back-off,
    // and without giving way to each other every retry collides until the session drops.
    let mut dropped = Vec::new();
    // Without giving way, 4 of these 15 seeds drop (0, 2, 12, 14).
    for seed in 0..15 {
        let mut net = Net::new(seed, 0.0, 0.0);
        net.connect(A, "LA1AAA", "LA2BBB-1", &[]);
        net.run_until(60.0, |n| n.both_connected());
        net.run_until(60.0, |n| n.now > 15.0);
        let (a, b) = (data(2000, seed), data(2000, seed + 1));
        net.write(A, &a);
        net.write(1, &b);
        let lost = |n: &Net| n.has(A, &LinkEvent::Disconnected) || n.has(1, &LinkEvent::Disconnected);
        net.run_until(300.0, |n| lost(n) || (n.nodes[A].host_rx == b && n.nodes[1].host_rx == a));
        if lost(&net) {
            dropped.push(seed);
        }
    }
    assert!(dropped.is_empty(), "sessions dropped for seeds {dropped:?}");
}

/// After a DISCONNECT, a peer that keeps sending and never decodes our Disc gets
/// exactly `MAX_DISC_TRIES` Discs, then the session ends: the peer is alive, so giving
/// up sooner would be a regression too. Every Disc from A is lost on its
/// way to B, and B's host writes after each one.
#[test]
#[ignore = "issue 93: Discs after DISCONNECT are not bounded while the peer sends"]
fn discs_after_disconnect_are_bounded_while_the_peer_sends() {
    let mut net = quiet_session(77, &[]);
    let b = net.b();
    net.disconnect(A);
    let mut discs = 0;
    loop {
        let e = net.expect(60.0, |e| keyed(A, Kind::Disc)(e) || host(A, LinkEvent::Disconnected)(e));
        if matches!(e, Event::Host { .. }) {
            break;
        }
        discs += 1;
        assert!(discs <= MAX_DISC_TRIES, "Disc number {discs} after DISCONNECT");
        net.lose_next = Some((A, b));
        net.expect(5.0, |e| matches!(e, Event::Unkeyed { from: A, .. }));
        net.write(b, &data(10, discs));
    }
    assert_eq!(discs, MAX_DISC_TRIES);
    assert!(net.nodes[A].node.link.is_idle());
}
