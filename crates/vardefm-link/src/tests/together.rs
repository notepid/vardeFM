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
    let mut net = Net::open(seed, 0.0, &CALLS[..if third { 4 } else { 2 }]);
    let mut pairs = vec![(0, 1)];
    if third {
        pairs.push((2, 3));
    }
    for &(a, b) in &pairs {
        net.nodes[a].node.link.connect(net.now, CALLS[a], CALLS[b], &[]).unwrap();
        net.run_until(120.0, |n| n.nodes[a].node.link.is_connected() && n.nodes[b].node.link.is_connected());
    }
    // Past the time a called station still resends its ConnectAck.
    let quiet = net.now + net.nodes[0].node.link.connect_window_s(0).max(20.0);
    net.run_until(600.0, |n| n.now >= quiet && n.nodes.iter().all(|x| x.tx.is_none()) && !n.busy(0));
    net.key_up_s = key_up_s;
    net.tail_s = tail_s;
    net.burst_loss = burst_loss;
    // Nearby seeds give this generator nearly the same first numbers, and the channel has
    // drawn only a few so far: without this, a burst is lost in every trial or in none.
    net.rng = Prng::new((seed + 1).wrapping_mul(0x9e37_79b9));
    for _ in 0..32 {
        net.rng.next_u32();
    }
    let mut want = Vec::new();
    for &s in senders.iter().chain(third.then_some(&2)) {
        let d = data(bytes[s], seed + s as u32);
        net.nodes[s].node.link.send_data(&d);
        want.push((s ^ 1, d));
        for n in &mut net.nodes {
            n.host_rx.clear();
        }
    }
    let before: u64 = net.nodes.iter().map(|n| n.node.link.stats.retries).sum();
    let from = net.now;
    let lost = |n: &Net| n.nodes.iter().any(|x| x.events.contains(&LinkEvent::Disconnected));
    let first = net.run_until(600.0, |n| lost(n) || want.iter().all(|(to, _)| !n.nodes[*to].host_rx.is_empty()));
    net.run_until(600.0, |n| lost(n) || want.iter().all(|(to, d)| n.nodes[*to].host_rx == *d));
    let retries = net.nodes.iter().map(|n| n.node.link.stats.retries).sum::<u64>() - before;
    Outcome { dropped: lost(&net), first, done: net.now - from, retries }
}

/// The figures in docs/PROTOCOL.md 3.2 and the changelog:
/// `cargo test --release -p vardefm-link numbers -- --ignored --nocapture`.
#[test]
#[ignore]
fn numbers() {
    let seeds: u32 = std::env::var("SEEDS").map_or(200, |s| s.parse().unwrap());
    let row = |name: &str, key_up_s: f64, loss: f64, senders: &[usize], third: bool| {
        let all: Vec<Outcome> = (0..seeds).map(|seed| trial(seed, key_up_s, loss, senders, third)).collect();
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
            let all: Vec<Outcome> =
                (0..seeds).map(|seed| trial_with(seed, 0.6, 0.0, &[0, 1], false, bytes, tail_s)).collect();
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
    // answers it: one retry counted at each end, and the data through in the time of
    // the lost bursts, the wait and one exchange. With equal waits at both ends, 141
    // of 200 seeds lost the session here.
    for seed in 0..40 {
        let o = trial(seed, 0.6, 0.0, &[0, 1], false);
        assert!(!o.dropped, "seed {seed}: session lost");
        assert!(o.retries <= 2, "seed {seed}: {} retries", o.retries);
        assert!(o.done < 11.0, "seed {seed}: took {:.1} s", o.done);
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
    let wait = |caller, retry, draw| Link::direct_retry_wait(1.0, caller, retry, draw);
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
    let mut net = Net::new(5, 0.0, 0.0);
    let b = net.b();
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    net.run_until(60.0, |n| n.nodes[n.b()].node.link.is_connected());
    net.nodes[A].dead = true;
    net.nodes[b].node.link.send_data(b"banner");
    let window = net.nodes[b].node.link.connect_window_s(0);
    net.run_until(window + 60.0, |n| n.nodes[n.b()].node.link.is_idle());
    // Each unanswered Data burst is followed by the ConnectAck again.
    let sent: Vec<_> = net.sent.iter().filter(|s| s.0 == b).collect();
    let resent: Vec<f64> = sent.windows(2).filter(|w| w[1].3 == Kind::ConnectAck).map(|w| w[1].1 - w[0].2).collect();
    assert!(resent.len() >= 4, "{resent:.2?}");
    for gap in &resent {
        assert!(
            *gap > 1.2 - 5.0 * DT && *gap < 1.2 + 0.4 + 5.0 * DT,
            "ConnectAck resent after {gap:.2} s: {resent:.2?}"
        );
    }
}
