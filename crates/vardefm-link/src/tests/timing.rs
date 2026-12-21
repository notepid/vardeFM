//! Tests whose subject is a timer: retry spacing, the connect window, the busy
//! timeout and the abort deadline. They state bounds in seconds, from `LinkConfig`
//! and the link's timer functions. New tests elsewhere use seconds only as limits.

use super::*;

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
        // A direct session's Data retries wait whole slots more: the called station
        // `CALLED_RETRY_SLOTS` of them, and both ends a random number below the entry
        // of `RETRY_SLOTS` from the second retry on. `extra` lists the waits a retry
        // may have.
        let slot = Link::new(Arc::new(Modem::new(OfdmParams::narrow(), 0.1)), cfg.clone(), 1).retry_slot_s();
        let slots = |retry: usize, called: bool| -> Vec<f64> {
            if hops > 0 {
                return vec![0.0];
            }
            let role = if called { CALLED_RETRY_SLOTS as f64 } else { 0.0 };
            let range = if retry < 2 { 1 } else { RETRY_SLOTS[(retry - 2).min(RETRY_SLOTS.len() - 1)] };
            (0..range).map(|k| (role + k as f64) * slot).collect()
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
            // to reach it. Without digipeaters it waits like the caller.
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
fn caller_gives_up_within_the_called_stations_connect_window() {
    // The called station resends its ConnectAck only while the caller could still be
    // retrying its ConnectReq. That window is computed on the called station's side, so
    // check it against a caller that really retries until it gives up, nobody answering.
    for digis in [&[][..], &["LA3DDD"], &["LA3DDD", "LA4EEE-2"]] {
        for seed in 0..5 {
            let mut net = Net::chain(seed, 0.0, digis, LinkConfig::default());
            let b = net.b();
            net.nodes[b].dead = true;
            net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &via(digis)).unwrap();
            let gave_up = net.run_until(300.0, |n| n.nodes[A].node.link.is_idle());
            let window = net.nodes[A].node.link.connect_window_s(digis.len() as u8);
            assert!(
                gave_up <= window,
                "via {digis:?}, seed {seed}: gave up after {gave_up:.1} s, window {window:.1} s"
            );
        }
    }
    // The called station's own bursts hold the caller's retries back: the channel is
    // busy with one of its longest bursts just as each retry is due.
    let mut net = Net::new(0, 0.0, 0.0);
    let b = net.b();
    net.nodes[b].dead = true;
    let longest = net.nodes[A].node.link.max_burst_s;
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    let mut held = 0;
    while !net.nodes[A].node.link.is_idle() {
        assert!(net.now < 300.0, "caller never gave up");
        if let State::Connecting { attempts, next_tx, sending: false, .. } = net.nodes[A].node.link.state {
            if attempts > held && net.now >= next_tx - 0.05 {
                held = attempts;
                net.carrier(b, net.now - 0.1, net.now - 0.1 + longest);
            }
        }
        net.step();
    }
    let window = net.nodes[A].node.link.connect_window_s(0);
    assert!(held >= 4, "held back {held} retries");
    assert!(net.now <= window, "held back: gave up after {:.1} s, window {window:.1} s", net.now);
}

#[test]
fn busy_timeout_setting_is_raised_to_a_floor_and_bad_values_rejected() {
    let modem = Arc::new(Modem::new(OfdmParams::narrow(), 0.1));
    let cfg = |s: f64| LinkConfig { busy_timeout_s: s, ..LinkConfig::default() };
    let with = |s: f64| Link::new(modem.clone(), cfg(s), 1);
    let mut last = 0.0;
    for hops in 0..=MAX_DIGIS as u8 {
        // 0 gives the floor: more than a burst, and longer with every hop.
        let floor = with(0.0).busy_timeout_s(hops);
        assert!(floor > with(0.0).max_burst_s && floor > last, "hops {hops}: {floor}");
        last = floor;
        assert_eq!(with(floor / 2.0).busy_timeout_s(hops), floor);
        assert_eq!(with(floor + 100.0).busy_timeout_s(hops), floor + 100.0);
        assert_eq!(with(f64::INFINITY).busy_timeout_s(hops), f64::INFINITY);
    }
    for bad in [-1.0, f64::NEG_INFINITY, f64::NAN] {
        let m = modem.clone();
        let made = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| Link::new(m, cfg(bad), 1)));
        assert!(made.is_err(), "busy_timeout_s {bad} accepted");
    }
}

/// The abort's deadline (`abort_s`) for each route, with the default busy timeout
/// (60 s) and with it turned off: then it is still finite, the clear-channel case.
/// Literal figures: 60 s, 84.7 s, 96.8 s and 13.6 s (the longest direct abort) as
/// PROTOCOL 3.3 and `connect_right_after_abort_waits_for_the_disc_exchange` give them,
/// and 49.1 s and 55.4 s as `abort_s` computes them today.
#[test]
fn abort_deadlines_are_as_documented() {
    let routes: [(u8, bool); 6] = [(0, true), (0, false), (1, true), (1, false), (2, true), (2, false)];
    let by_default = [60.0, 60.0, 60.0, 60.0, 84.7, 96.8];
    let turned_off = [13.6, 13.6, 49.1, 55.4, 84.7, 96.8];
    for (busy_timeout_s, want) in [(LinkConfig::default().busy_timeout_s, by_default), (f64::INFINITY, turned_off)] {
        let net = Net::chain(371, 0.0, &[], LinkConfig { busy_timeout_s, ..LinkConfig::default() });
        let link = &net.nodes[A].node.link;
        for ((hops, caller), want) in routes.into_iter().zip(want) {
            let route = Route { digis: (0..hops).map(|i| format!("LA3DD{i}")).collect(), caller };
            let got = link.abort_s(&route);
            assert!(
                got.is_finite() && (got - want).abs() < 0.1,
                "busy timeout {busy_timeout_s} s, {hops} digipeaters, caller {caller}: deadline {got:.2} s, not {want} s"
            );
        }
    }
}

/// An unanswered ABORT on a clear channel ends by the time PROTOCOL 3.3 and
/// `connect_right_after_abort_waits_for_the_disc_exchange` give, from the caller and
/// from the called station: about 7.6 s direct and 33 s through one digipeater, and
/// 13.6 s direct with the ABORT at the start of our longest burst. Those are worst
/// cases rounded to 0.1 s (7.6 s is 7.632 s, plus the steps before the first Disc and
/// after the last wait), so the check allows 0.1 s over them, and a small slowdown can
/// stay within that. It also ends right after the 4th Disc's wait for a DiscAck
/// (`response_wait`: `response_timeout_s` direct, plus the relay time through
/// digipeaters), not later. The peer is switched off.
#[test]
fn an_unanswered_abort_ends_by_the_documented_time() {
    let cases: [(&[&str], bool, f64); 3] = [(&[], false, 7.6), (&["LA3DDD"], false, 33.0), (&[], true, 13.6)];
    for (seed, (digis, long, figure)) in (370..).zip(cases) {
        for from_b in [false, true] {
            let mut net = quiet_session(seed, digis);
            let b = net.b();
            let (me, peer) = if from_b { (b, A) } else { (A, b) };
            if long {
                net.nodes[me].node.link.send_data(&data(5000, seed));
                net.run_until(30.0, |n| n.nodes[me].tx.is_some());
            }
            net.nodes[peer].dead = true;
            let t0 = net.now;
            net.nodes[me].node.link.abort(t0);
            let took = net.run_until(figure + 10.0, |n| matches!(n.nodes[me].node.link.state, State::Idle));
            let discs = sent_by(&net, me, Kind::Disc, t0);
            let case = format!("via {digis:?}, from {}, long burst {long}", if from_b { "B" } else { "A" });
            assert_eq!(discs.len(), 4, "{case}: Discs at {discs:.2?}");
            assert!(took <= figure + 0.1, "{case}: the abort ended {took:.2} s after the ABORT, not by {figure} s");
            let link = &net.nodes[me].node.link;
            let disc_s = link.modem.burst_seconds(0, 0) as f64;
            let wait = disc_s + link.response_wait(digis.len() as u8, disc_s);
            let after = net.now - discs[3].0;
            assert!(
                after <= wait + 3.0 * DT,
                "{case}: the abort ended {after:.2} s after its 4th Disc started, want {wait:.2} s: {discs:.2?}"
            );
        }
    }
}

/// With the busy timeout turned off, the abort's deadline is the clear-channel case:
/// in every mode, hop margin and route it is longer than the route's floor, which
/// `abort_s` keeps only as a guard. The narrowest margin is wide mode, no hop margin,
/// one digipeater, the caller: about 0.7 s. If a timing change makes the floor win,
/// this fails, and the docs that call the deadline the clear-channel case must change.
#[test]
fn with_the_busy_timeout_off_the_abort_deadline_is_the_clear_channel_case() {
    for params in [OfdmParams::narrow(), OfdmParams::wide()] {
        for hop_margin_s in [0.0, LinkConfig::default().hop_margin_s, MAX_HOP_MARGIN_S] {
            let cfg = LinkConfig { busy_timeout_s: f64::INFINITY, hop_margin_s, ..LinkConfig::default() };
            let link = Link::new(Arc::new(Modem::new(params.clone(), 0.1)), cfg, 1);
            for hops in 0..=MAX_DIGIS as u8 {
                for caller in [true, false] {
                    let route = Route { digis: (0..hops).map(|i| format!("LA3DD{i}")).collect(), caller };
                    let (got, floor) = (link.abort_s(&route), link.busy_floor_s(hops));
                    assert!(
                        got > floor,
                        "{} mode, hop margin {hop_margin_s} s, {hops} digipeaters, caller {caller}: deadline \
                         {got:.2} s is the floor, {floor:.2} s",
                        params.name
                    );
                }
            }
        }
    }
}
