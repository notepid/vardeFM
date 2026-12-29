//! Both ends of a direct session start a burst at the same moment (issue #76).

use super::*;

const CALLS: [&str; 4] = ["LA1AAA", "LA2BBB-1", "LA3CCC", "LA4DDD"];

/// What became of the sessions in one trial.
struct Outcome {
    /// A session was lost.
    dropped: bool,
    /// Seconds from the moment the data was handed over until each station that was
    /// sent data had some of it.
    first: f64,
    /// Seconds until all the data had arrived.
    done: f64,
    /// Retries of all stations together.
    retries: u64,
}

/// A and B in a session, quiet, with busy heard `key_up_s` after a station keys up.
/// Then, at the same instant, each of `senders` (0 = A, 1 = B) gets 2 kB for its peer.
/// With `third`, C and D are in a session on the same channel, and C gets 2 kB for D
/// at that instant too.
fn trial(seed: u32, key_up_s: f64, burst_loss: f64, senders: &[usize], third: bool) -> Outcome {
    trial_with(seed, key_up_s, burst_loss, senders, third, [2000; 4], 0.25)
}

/// A (the caller) and B in a direct session, and with `third` C (the caller) and D in
/// another on the same channel, all quiet, past the time a called station still
/// resends its ConnectAck.
fn quiet_sessions(seed: u32, third: bool) -> Net {
    let mut net = Net::open(seed, 0.0, &CALLS[..if third { 4 } else { 2 }]);
    for (a, b) in [(0, 1), (2, 3)].into_iter().take(if third { 2 } else { 1 }) {
        net.connect(a, CALLS[a], CALLS[b], &[]);
        net.run_until(120.0, |n| n.nodes[a].node.link.is_connected() && n.nodes[b].node.link.is_connected());
    }
    let quiet = net.now + net.nodes[0].node.link.connect_window_s(0).max(20.0);
    net.run_until(600.0, |n| n.now >= quiet && n.air_clear() && !n.busy(0));
    net
}

/// When the burst station `at` is about to start itself is due, if it has one.
fn due(net: &Net, at: usize) -> Option<f64> {
    match &net.nodes[at].node.link.state {
        State::Connected(s) => match s.phase {
            Phase::Respond { at, initiated: true, .. } => Some(at),
            _ => None,
        },
        _ => None,
    }
}

/// A and B in a quiet direct session; A is then switched off, B (the called station)
/// sends data that nobody answers, and its first retry is about to go out. Returns
/// when that retry is due.
fn first_retry_due(seed: u32) -> (Net, f64) {
    let mut net = quiet_sessions(seed, false);
    net.nodes[0].dead = true;
    net.write(1, &data(200, seed));
    net.expect(5.0, started(1, Kind::Data));
    net.expect(5.0, |e| matches!(e, Event::Unkeyed { from: 1, .. }));
    net.run_until(5.0, |n| due(n, 1).is_some());
    let at = due(&net, 1).unwrap();
    (net, at)
}

/// As `trial`, with `bytes[s]` for station `s` to send, and the channel heard busy
/// for `tail_s` after a burst ends.
fn trial_with(
    seed: u32,
    key_up_s: f64,
    burst_loss: f64,
    senders: &[usize],
    third: bool,
    bytes: [usize; 4],
    tail_s: f64,
) -> Outcome {
    let mut net = quiet_sessions(seed, third);
    net.key_up_s = key_up_s;
    net.tail_s = tail_s;
    net.burst_loss = burst_loss;
    // The channel has drawn only a few numbers so far: with nearby seeds, a burst is lost
    // in every trial or in none.
    net.rng = spread(seed);
    let mut want = Vec::new();
    for &s in senders.iter().chain(third.then_some(&2)) {
        let d = data(bytes[s], seed + s as u32);
        net.write(s, &d);
        want.push((s ^ 1, d));
    }
    for n in &mut net.nodes {
        n.host_rx.clear();
    }
    let before: u64 = net.nodes.iter().map(|n| n.node.link.stats.retries).sum();
    let from = net.now;
    let lost = |n: &Net| n.nodes.iter().any(|x| x.events.contains(&LinkEvent::Disconnected));
    let first = net.run_until(600.0, |n| lost(n) || want.iter().all(|(to, _)| !n.nodes[*to].host_rx.is_empty()));
    net.run_until(600.0, |n| lost(n) || want.iter().all(|(to, d)| n.nodes[*to].host_rx == *d));
    let retries = net.nodes.iter().map(|n| n.node.link.stats.retries).sum::<u64>() - before;
    Outcome { dropped: lost(&net), first, done: net.now - from, retries }
}

/// A generator for `seed` whose first numbers are unrelated to those for nearby seeds.
/// `Prng::new` gives nearby seeds nearly the same first numbers.
pub(super) fn spread(seed: u32) -> Prng {
    let mut rng = Prng::new((seed + 1).wrapping_mul(0x9e37_79b9));
    for _ in 0..32 {
        rng.next_u32();
    }
    rng
}

/// One trial for each of `seeds` seeds, in seed order, run on every core.
pub(super) fn trials<T: Send>(seeds: u32, trial: impl Fn(u32) -> T + Sync) -> Vec<T> {
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get() as u32);
    let trial = &trial;
    std::thread::scope(|scope| {
        let workers: Vec<_> = (0..threads)
            .map(|k| scope.spawn(move || (k..seeds).step_by(threads as usize).map(trial).collect::<Vec<_>>()))
            .collect();
        let mut parts: Vec<_> = workers.into_iter().map(|w| w.join().unwrap().into_iter()).collect();
        (0..seeds).map(|seed| parts[(seed % threads) as usize].next().unwrap()).collect()
    })
}

/// The figures in docs/PROTOCOL.md 3.2 and the changelog:
/// `cargo test --release -p vardefm-link numbers -- --ignored --nocapture`.
#[test]
#[ignore]
fn numbers() {
    let seeds: u32 = std::env::var("SEEDS").map_or(200, |s| s.parse().unwrap());
    let row = |name: &str, key_up_s: f64, loss: f64, senders: &[usize], third: bool| {
        let all = trials(seeds, |seed| trial(seed, key_up_s, loss, senders, third));
        let kept: Vec<&Outcome> = all.iter().filter(|o| !o.dropped).collect();
        let mean = |f: fn(&Outcome) -> f64| kept.iter().map(|o| f(o)).sum::<f64>() / kept.len().max(1) as f64;
        let worst = |f: fn(&Outcome) -> f64| kept.iter().map(|o| f(o)).fold(0.0, f64::max);
        println!(
            "{name:34} key-up {key_up_s:.1} loss {loss:.2}: dropped {:3}/{seeds}, first data {:5.1} s (worst {:5.1}), all data {:5.1} s (worst {:5.1}), retries {:.1}",
            all.len() - kept.len(),
            mean(|o| o.first),
            worst(|o| o.first),
            mean(|o| o.done),
            worst(|o| o.done),
            kept.iter().map(|o| o.retries).sum::<u64>() as f64 / kept.len().max(1) as f64,
        );
    };
    for key_up_s in [0.1, 0.3, 0.6] {
        row("two stations, both send", key_up_s, 0.0, &[0, 1], false);
    }
    row("two stations, both send", 0.6, 0.25, &[0, 1], false);
    for (name, bytes) in
        [("caller 2 kB, called 50 B", [2000, 50, 0, 0]), ("caller 50 B, called 2 kB", [50, 2000, 0, 0])]
    {
        for tail_s in [0.25, 0.05] {
            let all = trials(seeds, |seed| trial_with(seed, 0.6, 0.0, &[0, 1], false, bytes, tail_s));
            println!(
                "{name}, tail {tail_s}: dropped {}, retries {:.2}, worst {:.1} s",
                all.iter().filter(|o| o.dropped).count(),
                all.iter().map(|o| o.retries).sum::<u64>() as f64 / seeds as f64,
                all.iter().map(|o| o.done).fold(0.0, f64::max)
            );
        }
    }
    row("three stations, A B and C send", 0.6, 0.0, &[0, 1], true);
    row("three stations, A and C send", 0.6, 0.0, &[0], true);
    row("three stations, B and C send", 0.6, 0.0, &[1], true);
    for (name, senders) in [("caller sends", &[0][..]), ("called station sends", &[1][..])] {
        row(name, 0.6, 0.0, senders, false);
        row(name, 0.6, 0.25, senders, false);
    }
}

#[test]
fn direct_ends_starting_together_recover_at_the_first_retry() {
    // Both ends start a burst within the time it takes to hear each other, so both
    // bursts are lost. The caller retries first, the called station hears that and
    // answers it instead of sending its own retry. With equal waits at both ends, 141
    // of 200 seeds lost the session here.
    for seed in 0..40 {
        let mut net = quiet_sessions(seed, false);
        net.write(0, &data(2000, seed));
        net.write(1, &data(2000, seed + 1));
        let collided =
            |e: &Event| matches!(e, Event::Lost { header, why: Lost::Collision, .. } if header.kind == Kind::Data);
        net.expect(5.0, collided);
        net.expect(1.0, collided);
        // The first burst either end starts after that is the caller's first retry.
        let Event::Keyed { from, info, .. } =
            net.expect(10.0, |e| started(0, Kind::Data)(e) || started(1, Kind::Data)(e))
        else {
            unreachable!()
        };
        assert_eq!((from, info.unwrap().retry), (0, 1), "seed {seed}");
        // The called station hears it, and what it sends next is its answer.
        net.expect(10.0, heard(1, Kind::Data));
        let Event::Keyed { initiated, .. } = net.expect(1.0, keyed(1, Kind::Data)) else { unreachable!() };
        assert!(!initiated, "seed {seed}: the called station sent its own retry");
    }
    // One retry counted at each end, and the data through in the time of the lost
    // bursts, the wait and one exchange.
    for seed in 0..40 {
        let o = trial(seed, 0.6, 0.0, &[0, 1], false);
        assert!(!o.dropped, "seed {seed}: session lost");
        assert!(o.retries <= 2, "seed {seed}: {} retries", o.retries);
        assert!(o.done < 11.0, "seed {seed}: took {:.1} s", o.done);
    }
}

#[test]
fn a_retry_that_gave_way_waits_a_slot_and_its_retry_slots_after_the_channel_clears() {
    // The called station's first retry is due under a carrier, so it gives way. Once
    // the channel is clear it waits one slot for an answer to whatever just ended,
    // then as for its second retry: its 3 slots and 0 or 1 more.
    let (mut late, mut early) = (0, 0);
    for seed in 0..12 {
        let (mut net, at) = first_retry_due(seed);
        let end = at + 1.0;
        net.carrier(0, net.now - 0.1, end);
        let Event::Keyed { t, busy, info, .. } = net.expect(20.0, started(1, Kind::Data)) else { unreachable!() };
        assert!(!busy && info.unwrap().retry == 1, "seed {seed}");
        let slot = net.nodes[1].node.link.retry_slot_s();
        let clear = end + net.tail_s;
        let random = (t - clear - 0.05 - (1.0 + CALLED_RETRY_SLOTS as f64) * slot) / slot;
        assert!(random > -2.0 * DT && random < 1.0 + (0.2 + 2.0 * DT) / slot, "seed {seed}: {random:.2} slots over");
        if random > 0.5 {
            late += 1;
        } else {
            early += 1;
        }
    }
    assert!(late > 0 && early > 0, "random slots drawn: {early} times none, {late} times one");
}

/// Since when station 1's retry has been held back by a busy channel.
fn held_since(net: &Net) -> Option<f64> {
    net.nodes[1].node.link.held_since
}

#[test]
fn only_time_polled_clear_in_the_retry_slots_is_left_out_of_the_busy_timeout() {
    // The called station's retry is waiting out its slots. The clear time it spends in
    // them does not count towards the busy timeout, but only the time between two polls
    // that both found the channel clear: a stretch with no polls is not known to be
    // clear, whatever the poll after it finds.
    let (mut net, at) = first_retry_due(1);
    let t = net.now;
    assert!(at > t + 1.5, "the retry is due in {:.2} s", at - t);
    fn node(net: &mut Net) -> &mut Node {
        &mut net.nodes[1].node
    }
    assert!(node(&mut net).poll(t + 0.01, true).is_none());
    assert_eq!(held_since(&net), Some(t + 0.01));
    // Not polled for half a second after a busy poll: none of it is left out.
    assert!(node(&mut net).poll(t + 0.51, false).is_none());
    assert_eq!(held_since(&net), Some(t + 0.01));
    // From one clear poll to the next: left out.
    assert!(node(&mut net).poll(t + 0.52, false).is_none());
    let held = held_since(&net).unwrap();
    assert!((held - (t + 0.02)).abs() < 1e-9, "held since {:.3} s after", held - t);

    // The station is also a digipeater, and repeats a burst of another session. Its
    // link is not polled while the repeat waits out its turnaround, nor while it is on
    // the air. The last poll before that found the channel clear, and so does the next.
    node(&mut net).set_digi(&["LA3DDD".to_string()]);
    let mut header = Header { kind: Kind::ConnectReq, session: 7, ncw: 1, ..Header::default() };
    header.set_hop(0);
    let request = rx(header, vec![Some(calls_payload("LA5EEE", "LA6FFF", &["LA3DDD".to_string()]))]);
    node(&mut net).on_burst(t + 0.52, &request);
    assert!(node(&mut net).poll(t + 0.53, false).is_none(), "the repeat waits out its turnaround");
    let mut now = t + 0.53;
    while !node(&mut net).poll(now, false).is_some_and(|(_, repeat)| repeat) {
        now += DT;
        assert!(now < t + 1.0, "no repeat");
    }
    node(&mut net).tx_done(now + 0.3);
    assert!(node(&mut net).poll(now + 0.31, false).is_none());
    assert_eq!(held_since(&net), Some(held));
    assert!(node(&mut net).poll(now + 0.32, false).is_none());
    assert!((held_since(&net).unwrap() - (held + 0.01)).abs() < 1e-9);
}

#[test]
fn abort_does_not_wait_out_the_retry_slots() {
    // The called station's retry is waiting out its slots when its host aborts. The
    // Disc has no slots: it goes after the plain back-off at the latest.
    for seed in 0..6 {
        let (mut net, at) = first_retry_due(seed);
        assert!(at > net.now + 1.0, "seed {seed}: the retry is due in {:.2} s", at - net.now);
        let now = net.now;
        net.abort(1);
        net.expect_next(1.0, aborted(1));
        net.expect_next(1.0, host(1, LinkEvent::Disconnected));
        let Event::Keyed { t, .. } = net.expect(5.0, keyed(1, Kind::Disc)) else { unreachable!() };
        assert!(t - now < 0.4 + 2.0 * DT, "seed {seed}: Disc after {:.2} s", t - now);
    }
}

#[test]
fn unequal_bursts_starting_together_recover_at_the_first_retry() {
    // The caller's burst is the longer one, so the called station's wait for an answer
    // runs out under it and restarts only 0.3 s after the channel clears, while the
    // caller waits its full 1.2 s. The called station's extra slots must still cover
    // the caller's retry, also when the channel is heard clear almost at once. With
    // 2.5 slots some of these collided a second and a third time.
    for bytes in [[2000, 50, 0, 0], [50, 2000, 0, 0]] {
        for seed in 0..40 {
            let o = trial_with(seed, 0.6, 0.0, &[0, 1], false, bytes, 0.05);
            assert!(!o.dropped, "{bytes:?}, seed {seed}: session lost");
            assert!(o.retries <= 2 && o.done < 9.0, "{bytes:?}, seed {seed}: {} retries, {:.1} s", o.retries, o.done);
        }
    }
}

#[test]
fn sessions_sharing_a_channel_survive_starting_together() {
    // Two sessions on one channel. The stations that start together may both be
    // callers, so their roles do not part them: the random slots do, and a station
    // that gave way waits for the answer to the burst it gave way to. Before, every
    // one of these lost a session.
    for senders in [&[0, 1][..], &[0], &[1]] {
        let dropped: Vec<u32> = (0..25).filter(|&seed| trial(seed, 0.6, 0.0, senders, true).dropped).collect();
        assert!(dropped.is_empty(), "A/B senders {senders:?}: a session lost for seeds {dropped:?}");
    }
}

#[test]
fn slots_follow_the_role_the_retry_and_the_leader() {
    let link = |txdelay: f32| Link::new(Arc::new(Modem::new(OfdmParams::narrow(), txdelay)), LinkConfig::default(), 1);
    // A slot covers our leader and the other station's busy detector, and is never
    // shorter than 0.7 s.
    for (txdelay, slot) in [(0.15, 0.7), (0.3, 0.7), (0.5, 0.9)] {
        assert!((link(txdelay).retry_slot_s() - slot).abs() < 1e-6, "txdelay {txdelay}");
    }
    let wait = |caller, retry, draw| Link::direct_retry_slots(caller, retry, draw) as f64;
    // The first retry: the role alone.
    for draw in [0, u32::MAX / 2, u32::MAX] {
        assert_eq!(wait(true, 1, draw), 0.0);
        assert_eq!(wait(false, 1, draw), 3.0);
    }
    // Later ones: a whole number of slots below 2, 4, then 8, each as likely.
    for (retry, n) in [(2, 2), (3, 4), (4, 8), (5, 8), (9, 8)] {
        let step = (1u64 << 32) / n;
        for k in 0..n {
            for draw in [k * step, (k + 1) * step - 1] {
                assert_eq!(wait(true, retry, draw as u32), k as f64, "retry {retry}, draw {draw}");
                assert_eq!(wait(false, retry, draw as u32), 3.0 + k as f64, "retry {retry}, draw {draw}");
            }
        }
    }
}

#[test]
fn a_resent_connect_ack_waits_no_slots() {
    // The caller never hears the ConnectAck and keeps asking with its own timer, so
    // the called station's ConnectAck must not hang back: resent 1.2 s after the last
    // one ended, plus the random back-off, as before.
    // The Data burst that follows a ConnectAck is no retry that gave way, so it waits
    // no slots either, also when the ConnectAck was the last one: with more retries
    // than usual, the called station is still trying when its ConnectAck window ends.
    for seed in 0..8 {
        let cfg = LinkConfig { max_retries: 20, ..LinkConfig::default() };
        let mut net = Net::chain(seed, 0.0, &[], cfg);
        let b = net.b();
        net.connect(A, "LA1AAA", "LA2BBB-1", &[]);
        net.run_until(60.0, |n| n.nodes[n.b()].node.link.is_connected());
        net.nodes[A].dead = true;
        net.write(b, b"banner");
        let window = net.nodes[b].node.link.connect_window_s(0);
        net.run_until(window + 400.0, |n| n.nodes[n.b()].node.link.is_idle());
        // B's bursts: (kind, key-up, time since its last burst ended).
        let (mut bursts, mut unkeyed) = (Vec::new(), 0.0);
        for e in &net.log {
            match e {
                Event::Unkeyed { t, from } if *from == b => unkeyed = *t,
                Event::Keyed { t, from, header, .. } if *from == b => bursts.push((header.kind, *t, *t - unkeyed)),
                _ => {}
            }
        }
        // Each unanswered Data burst is followed by the ConnectAck again.
        let resent: Vec<f64> = bursts[1..].iter().filter(|x| x.0 == Kind::ConnectAck).map(|x| x.2).collect();
        assert!(resent.len() >= 4, "seed {seed}: {resent:.2?}");
        assert_eq!(bursts.last().unwrap().0, Kind::Data, "seed {seed}: still resending the ConnectAck at the end");
        for gap in &resent {
            assert!(
                *gap > 1.2 - 5.0 * DT && *gap < 1.2 + 0.4 + 5.0 * DT,
                "seed {seed}: ConnectAck resent after {gap:.2} s: {resent:.2?}"
            );
        }
        for pair in bursts.windows(2).filter(|w| w[0].0 == Kind::ConnectAck && w[1].0 == Kind::Data) {
            let gap = pair[1].2;
            assert!(
                gap < 0.05 + 0.2 + 5.0 * DT,
                "seed {seed}: Data {gap:.2} s after the ConnectAck, at {:.2}",
                pair[1].1
            );
        }
    }
}
