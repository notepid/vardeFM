//! A busy channel: what it holds back, and when the link gives up.

use super::*;

/// Connects A to B through `digis`, silences B, and once A's next burst is over keys
/// up a carrier at A's neighbour that never ends. If `gaps`, the carrier drops out for
/// 0.3 s every 30 s, long enough for A to see a quiet channel for a moment. If `disc`,
/// A's host then asks to disconnect, so a Disc is pending too. Returns how long A took
/// to drop the session, or None if it was still connected after 900 s, and the latest
/// A should have dropped.
fn jammed_with(seed: u32, digis: &[&str], disc: bool, gaps: bool, cfg: LinkConfig) -> (Option<f64>, f64) {
    let mut net = Net::chain(seed, 0.0, digis, cfg);
    let b = net.b();
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &via(digis)).unwrap();
    net.run_until(120.0, |n| n.both_connected());
    net.run_until(120.0, |n| n.now > 60.0);
    net.nodes[b].dead = true;
    net.nodes[A].node.link.send_data(&data(500, seed));
    net.run_until(60.0, |n| n.nodes[A].tx.is_some());
    net.run_until(60.0, |n| n.nodes[A].tx.is_none());
    let now = net.now;
    if gaps {
        for k in 0..31 {
            let start = now + 30.0 * k as f64;
            net.carrier(1, start, start + 29.7);
        }
    } else {
        net.carrier(1, now, f64::MAX);
    }
    if disc {
        net.nodes[A].node.link.disconnect(now);
    }
    let t0 = net.now;
    while !net.has(A, &LinkEvent::Disconnected) && net.now - t0 < 900.0 {
        net.step();
    }
    // A has data or a Disc held back from the start, so its busy timeout is the limit.
    let limit = net.nodes[A].node.link.busy_timeout_s(digis.len() as u8);
    (net.has(A, &LinkEvent::Disconnected).then_some(net.now - t0), limit)
}

/// As `jammed_with`, and checks A dropped after the busy timeout for its route, but no
/// later than that plus some slack.
fn jammed(seed: u32, digis: &[&str], disc: bool, gaps: bool, cfg: LinkConfig) {
    let (t, limit) = jammed_with(seed, digis, disc, gaps, cfg);
    let t = t.unwrap_or_else(|| panic!("A still in session after 900 s on a jammed channel via {digis:?}"));
    assert!(t > limit && t < limit + 5.0, "via {digis:?}, disc {disc}, gaps {gaps}: took {t:.0} s, limit {limit:.0} s");
}

#[test]
fn direct_retry_gives_up_on_a_jammed_channel() {
    // The peer goes silent and the channel then stays busy (a carrier, or a station we
    // are not talking to). A retry that gives way to a busy channel must still be
    // bounded: the session has to drop rather than wait for the channel forever.
    jammed(1, &[], false, false, LinkConfig::default());
}

#[test]
fn routed_retry_and_pending_disc_give_up_on_a_jammed_channel() {
    for (i, digis) in [&["LA3DDD"][..], &["LA3DDD", "LA4EEE-2"]].iter().enumerate() {
        for disc in [false, true] {
            jammed(50 + i as u32, digis, disc, false, LinkConfig::default());
        }
    }
    jammed(52, &[], true, false, LinkConfig::default());
}

#[test]
fn infinite_busy_timeout_never_drops() {
    let cfg = LinkConfig { busy_timeout_s: f64::INFINITY, ..LinkConfig::default() };
    assert_eq!(jammed_with(1, &[], false, false, cfg).0, None);
}

#[test]
fn idle_session_survives_a_busy_channel_until_its_keepalive_is_due() {
    // Neither end has anything to send, and other stations hold the channel for longer
    // than the busy timeout. Nothing is held back until the keepalive is due, so the
    // session must stay up.
    let cfg = LinkConfig { busy_timeout_s: 0.0, keepalive_s: 300.0, ..LinkConfig::default() };
    let mut net = Net::chain(71, 0.0, &[], cfg);
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    net.run_until(60.0, |n| n.both_connected());
    net.run_until(10.0, |n| n.nodes.iter().all(|x| x.tx.is_none()));
    let busy_timeout = net.nodes[A].node.link.busy_timeout_s(0);
    let (start, end) = (net.now, net.now + 2.0 * busy_timeout);
    net.carrier(1, start, end);
    net.run_until(3.0 * busy_timeout, |n| n.now > end + 2.0);
    assert!(net.both_connected());
    assert!(!net.has(A, &LinkEvent::Disconnected));
}

#[test]
fn busy_timeout_never_drops_a_working_session() {
    // With no configured busy timeout, only the floor counts; a short keepalive keeps
    // something to send held back most of the time. Two topologies: every
    // station hears every other, so the channel stays busy from a burst through its
    // repeats and the answer's; and neighbours only, where the ends do not hear each
    // other and a digipeater's repeat of the peer's answer is the first we hear of it.
    // Both must finish without dropping.
    let cfg = LinkConfig { busy_timeout_s: 0.0, keepalive_s: 1.0, ..LinkConfig::default() };
    for all_hear in [true, false] {
        for (i, digis) in [&[][..], &["LA3DDD"], &["LA3DDD", "LA4EEE-2"]].iter().enumerate() {
            let seed = 60 + i as u32;
            let mut net = Net::chain(seed, 0.05, digis, cfg.clone());
            if all_hear {
                net.set_hears(|to, from| to != from);
            }
            routed_session(net, digis, seed);
        }
    }
}

#[test]
fn held_back_timer_restarts_on_our_burst_not_a_quiet_gap_and_spares_a_burst_on_air() {
    let mut net = Net::new(70, 0.0, 0.0);
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    net.run_until(60.0, |n| n.both_connected());
    net.nodes[A].node.link.send_data(&data(100, 70));
    net.run_until(10.0, |n| n.nodes[A].tx.is_some());
    let link = &mut net.nodes[A].node.link;
    let bt = link.busy_timeout_s(0);
    // The peer is long silent.
    let t = net.now + 1000.0;
    // Our burst is on the air: a long busy stretch does not drop the session.
    assert!(link.poll(t, true).is_none());
    assert!(link.poll(t + bt + 1.0, true).is_none());
    assert!(link.is_connected());
    // Our burst ends, so the timer starts again from zero. We now wait for the answer
    // with a retry pending, which the busy channel holds back.
    let t = t + bt + 1.0;
    link.tx_done(t);
    link.poll(t + 0.01, true);
    link.poll(t + 0.9 * bt, true);
    assert!(link.is_connected());
    // A quiet moment too short for the retry to go out is no progress: the timer runs on.
    assert!(link.poll(t + 0.9 * bt + 0.1, false).is_none());
    link.poll(t + 0.9 * bt + 0.2, true);
    assert!(link.is_connected());
    link.poll(t + bt + 0.1, true);
    assert!(!link.is_connected());
    assert!(link.take_events().contains(&LinkEvent::Disconnected));
}

#[test]
fn short_quiet_gaps_do_not_keep_a_jammed_session_open() {
    // A carrier that drops out for a moment every 30 s: each gap is too short for the
    // held-back retry to go out, so it is no progress and the session must still drop.
    for (i, digis) in [&[][..], &["LA3DDD"], &["LA3DDD", "LA4EEE-2"]].iter().enumerate() {
        jammed(80 + i as u32, digis, false, true, LinkConfig::default());
    }
}

#[test]
fn quiet_gaps_too_short_for_the_retry_slots_do_not_stretch_the_busy_timeout() {
    // A direct session's retry gave way to a carrier that drops out for half a second
    // every 6 s. Each gap sends the retry into its slots again, which are longer than
    // the gap. The slots are the link's own choice and do not count towards the busy
    // timeout, but only while the channel is clear: each gap may put the drop off by
    // its own length at most, not by the slots it started.
    for seed in 90..96 {
        let mut net = Net::new(seed, 0.0, 0.0);
        let b = net.b();
        net.connect(A, "LA1AAA", "LA2BBB-1", &[]);
        net.run_until(60.0, |n| n.both_connected());
        net.nodes[b].dead = true;
        net.write(A, &data(500, seed));
        net.expect(10.0, keyed(A, Kind::Data));
        // The retry comes due on a clear channel, and the carrier is up before it goes out.
        let due = |n: &Net| match &n.nodes[A].node.link.state {
            State::Connected(s) => matches!(s.phase, Phase::Respond { initiated: true, .. }),
            _ => false,
        };
        net.run_until(10.0, due);
        let (t0, every, gap) = (net.now, 6.0, 0.5);
        let limit = net.nodes[A].node.link.busy_timeout_s(0);
        let gaps = (limit / every).ceil() + 2.0;
        for k in 0..gaps as usize + 2 {
            let start = t0 + every * k as f64;
            // Heard 0.1 s after it starts: the first one at once.
            net.carrier(b, start - 0.1, start + every - gap);
        }
        let Event::Host { t, .. } = net.expect(limit + 60.0, host(A, LinkEvent::Disconnected)) else { unreachable!() };
        assert_eq!(net.sent.iter().filter(|s| s.0 == A && s.3 == Kind::Data).count(), 1, "seed {seed}");
        let took = t - t0;
        assert!(took > limit && took < limit + gaps * gap + 1.0, "seed {seed}: took {took:.1} s, limit {limit:.1} s");
    }
}

#[test]
fn a_long_keepalive_does_not_delay_the_drop_when_something_is_held_back() {
    // The keepalive matters only to an idle session. With data or a Disc held back, the
    // busy timeout alone decides.
    for keepalive_s in [600.0, f64::INFINITY] {
        let cfg = LinkConfig { keepalive_s, ..LinkConfig::default() };
        for disc in [false, true] {
            jammed(90, &[], disc, false, cfg.clone());
            jammed(91, &["LA3DDD"], disc, false, cfg.clone());
        }
    }
}

#[test]
fn connect_gives_up_on_a_jammed_channel() {
    // The channel is busy before our first request and stays busy. The request is held
    // back, so the connect attempt limit is never reached: the busy timeout must end it.
    for (i, digis) in [&[][..], &["LA3DDD"], &["LA3DDD", "LA4EEE-2"]].iter().enumerate() {
        let mut net = Net::chain(100 + i as u32, 0.0, digis, LinkConfig::default());
        net.carrier(1, -1.0, f64::MAX);
        net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &via(digis)).unwrap();
        let limit = net.nodes[A].node.link.busy_timeout_s(digis.len() as u8);
        let t = net.run_until(900.0, |n| n.has(A, &LinkEvent::Disconnected));
        assert!(t > limit && t < limit + 5.0, "via {digis:?}: took {t:.0} s, limit {limit:.0} s");
        assert!(net.sent.iter().all(|&(from, ..)| from != A), "via {digis:?}: A keyed up on a busy channel");
    }
}

/// Station 1 of a chain via one digipeater, which `jammed_live_peer` uses as a jammer.
const JAMMER: usize = 1;

/// A direct session, plus a third station (`JAMMER`, not on the route) whose carrier
/// only A hears. B hears A, but A cannot decode B under the carrier, so A drops the
/// session. Runs until A has dropped, and returns the net and when the carrier began.
fn jammed_live_peer(seed: u32) -> (Net, f64) {
    let cfg = LinkConfig { keepalive_s: 600.0, ..LinkConfig::default() };
    let mut net = Net::chain(seed, 0.0, &["LA3DDD"], cfg);
    net.set_hears(|to, from| to != from && !(from == JAMMER && to != A));
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    net.run_until(60.0, |n| n.both_connected());
    net.run_until(60.0, |n| n.now > 20.0 && n.nodes.iter().all(|x| x.tx.is_none()));
    let start = net.now;
    net.carrier(JAMMER, start, start + 1000.0);
    net.nodes[A].node.link.send_data(&data(200, seed));
    net.run_until(300.0, |n| n.has(A, &LinkEvent::Disconnected));
    (net, start)
}

/// Ends the jammer's carrier, which began at `start`, at `end` instead.
fn end_jam(net: &mut Net, start: f64, end: f64) {
    net.carriers.retain(|&(g, ..)| g != JAMMER);
    net.carrier(JAMMER, start, end);
}

#[test]
fn dropped_session_sends_a_disc_once_the_channel_is_quiet() {
    // B is alive: A tells it with a Disc, but not into the carrier.
    let (mut net, start) = jammed_live_peer(110);
    let b = net.b();
    let end = net.now + 5.0;
    end_jam(&mut net, start, end);
    net.run_until(30.0, |n| n.has(b, &LinkEvent::Disconnected));
    let discs: Vec<f64> = net.sent.iter().filter(|&&(from, .., k)| from == A && k == Kind::Disc).map(|x| x.1).collect();
    assert_eq!(discs.len(), 1, "A's Discs at {discs:?}");
    assert!(discs[0] >= end, "Disc at {:.2} into the carrier (ends {end:.2})", discs[0]);
}

#[test]
fn new_connect_attempt_does_not_inherit_the_held_back_timer() {
    // A connect attempt held back for most of the busy timeout, then aborted. A new
    // attempt started at once gets the whole timeout again.
    let modem = Arc::new(Modem::new(OfdmParams::narrow(), 0.1));
    let mut link = Link::new(modem, LinkConfig::default(), 1);
    let bt = link.busy_timeout_s(0);
    link.connect(0.0, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    assert!(link.poll(0.0, true).is_none());
    assert!(link.poll(0.9 * bt, true).is_none());
    let t = 0.9 * bt;
    link.abort(t);
    link.connect(t, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    assert!(link.poll(t + 0.01, true).is_none());
    assert!(link.poll(t + 0.5 * bt, true).is_none());
    assert!(!link.is_idle(), "new attempt ended after {:.1} s", 0.5 * bt);
}

#[test]
fn a_disc_held_back_past_the_busy_timeout_is_not_sent() {
    // The carrier outlasts the drop by more than the busy timeout. A Disc that late
    // could end the peer's next session if it got the same id: drop it.
    let (mut net, start) = jammed_live_peer(120);
    let end = net.now + net.nodes[A].node.link.busy_timeout_s(0) + 5.0;
    end_jam(&mut net, start, end);
    net.run_until(400.0, |n| n.now > end + 10.0);
    assert!(!net.sent.iter().any(|&(from, .., k)| from == A && k == Kind::Disc), "stale Disc sent");
}

#[test]
fn an_accepted_peer_burst_restarts_the_held_back_timer() {
    // A is closing, and its Disc is held back. Accepting B's ack is progress even though
    // it leaves the Disc still waiting, so the timer starts again.
    let mut net = Net::new(130, 0.0, 0.0);
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    net.run_until(60.0, |n| n.both_connected());
    net.run_until(60.0, |n| n.now > 20.0 && n.nodes.iter().all(|x| x.tx.is_none()));
    net.nodes[A].node.link.send_data(&data(50, 130));
    net.run_until(30.0, |n| n.nodes[1].tx.is_some());
    let (.., burst, _) = net.nodes[1].tx.clone().unwrap();
    assert_eq!(burst.header.ncw, 0, "expected B's ack");
    let rx =
        RxBurst { header: burst.header, payload: Vec::new(), snr_db: 30.0, end_sample: 0, level: Default::default() };
    let link = &mut net.nodes[A].node.link;
    let bt = link.busy_timeout_s(0);
    let t = net.now;
    link.disconnect(t);
    assert!(link.poll(t, true).is_none());
    assert!(link.poll(t + 0.9 * bt, true).is_none());
    link.on_burst(t + 0.9 * bt, &rx);
    assert!(link.poll(t + 1.1 * bt, true).is_none());
    assert!(link.is_connected(), "dropped although B's ack came in {:.1} s ago", 0.2 * bt);
}

#[test]
fn jam_after_an_answer_that_needs_no_reply_still_drops() {
    // B acks A's data. Its ack needs no reply, so B waits without a retry pending. A
    // then goes silent and the channel stays busy, and B gets data to send: the busy
    // channel holds that data back, so B must still drop.
    let mut net = Net::new(140, 0.0, 0.0);
    let b = net.b();
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    net.run_until(60.0, |n| n.both_connected());
    net.run_until(60.0, |n| n.now > 20.0 && n.nodes.iter().all(|x| x.tx.is_none()));
    net.nodes[A].node.link.send_data(&data(50, 140));
    net.run_until(30.0, |n| n.nodes[b].tx.is_some());
    assert_eq!(net.nodes[b].tx.as_ref().unwrap().2.header.ncw, 0, "expected B's ack");
    net.run_until(30.0, |n| n.nodes[b].tx.is_none());
    net.nodes[A].dead = true;
    net.carrier(A, net.now - 1.0, f64::MAX);
    net.nodes[b].node.link.send_data(&data(50, 141));
    let limit = net.nodes[b].node.link.busy_timeout_s(0);
    let t = net.run_until(900.0, |n| n.has(b, &LinkEvent::Disconnected));
    assert!(t > limit && t < limit + 5.0, "took {t:.0} s, limit {limit:.0} s");
}
