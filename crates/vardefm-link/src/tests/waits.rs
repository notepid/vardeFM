//! Waits reported for the log: which, when, and how long.

use super::*;
use WaitReason::*;

fn reasons(waits: &[Wait]) -> Vec<WaitReason> {
    waits.iter().map(|w| w.reason).collect()
}

/// A connected to B, direct, and quiet for a while. A's waits so far are taken.
fn quiet_session(seed: u32) -> (Net, Vec<Wait>) {
    let mut net = Net::new(seed, 0.0, 0.0);
    net.nodes[A].node.link.connect(0.0, "LA1AAA", "LA2BBB-1", &[]).unwrap();
    net.run_until(30.0, |n| n.both_connected());
    net.run_until(30.0, |n| n.now > 10.0);
    let waits = net.nodes[A].node.link.take_waits();
    (net, waits)
}

#[test]
fn caller_waits_for_the_called_station_after_connecting() {
    let (net, waits) = quiet_session(3);
    assert_eq!(reasons(&waits), [ConnectRetry, PeerFirst], "{waits:?}");
    let connected = net
        .log
        .iter()
        .find_map(|e| match e {
            Event::Host { t, at: A, event: LinkEvent::Connected { .. }, .. } => Some(*t),
            _ => None,
        })
        .unwrap();
    assert_eq!(waits[1].at_s, connected);
    assert_eq!(waits[1].wait_s, Some(net.nodes[A].node.link.response_wait(0, 0.0)));
}

#[test]
fn unanswered_burst_waits_for_the_answer_then_backs_off() {
    let (mut net, _) = quiet_session(4);
    net.nodes[1].dead = true;
    net.nodes[A].node.link.send_data(&data(100, 4));
    net.run_until(30.0, |n| n.nodes[A].node.link.stats.retries > 0);
    net.run_until(30.0, |n| n.nodes[A].tx.is_some());
    let waits = net.nodes[A].node.link.take_waits();
    // The first retry of a caller adds no retry slots.
    assert_eq!(reasons(&waits), [Answer, Backoff { slots: 0 }], "{waits:?}");
    let (answer, backoff) = (&waits[0], &waits[1]);
    let answered_by = answer.at_s + answer.wait_s.unwrap();
    assert!((answered_by..answered_by + 2.0 * DT).contains(&backoff.at_s), "{waits:?}");
    let keyed = backoff.at_s + backoff.wait_s.unwrap();
    assert!((keyed..keyed + 2.0 * DT).contains(&net.now), "keyed at {}, {waits:?}", net.now);
}

#[test]
fn busy_channel_is_reported_once_while_it_lasts() {
    let (mut net, _) = quiet_session(5);
    let start = net.now;
    net.carrier(1, start, start + 3.0);
    net.run_until(30.0, |n| n.now > start + 0.5);
    net.nodes[A].node.link.send_data(&data(100, 5));
    net.run_until(30.0, |n| n.nodes[A].tx.is_some());
    assert!(net.now >= start + 3.0, "sent under the carrier at {}", net.now);
    let waits = net.nodes[A].node.link.take_waits();
    assert_eq!(reasons(&waits), [Busy], "{waits:?}");
    assert_eq!(waits[0].wait_s, None);
    assert!(waits[0].at_s < start + 0.6, "{waits:?}");
}

#[test]
fn waits_print_their_length_and_reason() {
    let line = |wait_s, reason| Wait { at_s: 1.0, wait_s, reason }.to_string();
    assert_eq!(line(Some(1.2), PeerFirst), "wait  1.20 s: let the called station speak first");
    assert_eq!(line(Some(0.25), Backoff { slots: 0 }), "wait  0.25 s: retry back-off");
    assert_eq!(line(Some(2.5), Backoff { slots: 3 }), "wait  2.50 s: retry back-off, 3 slots");
    assert_eq!(line(None, Busy), "wait until clear: channel busy");
}
