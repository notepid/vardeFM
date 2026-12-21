//! Waits reported for the log: which, when, and how long.

use super::*;
use WaitReason::*;

fn reasons(waits: &[Wait]) -> Vec<WaitReason> {
    waits.iter().map(|w| w.reason).collect()
}

fn take(net: &mut Net, i: usize) -> Vec<Wait> {
    net.nodes[i].node.link.take_waits()
}

/// Runs until station `i` has sent a burst and it is over.
fn until_sent(net: &mut Net, i: usize) {
    net.run_until(30.0, |n| n.nodes[i].tx.is_some());
    net.run_until(30.0, |n| n.nodes[i].tx.is_none());
}

#[test]
fn caller_waits_for_the_called_station_after_connecting() {
    let mut net = quiet_session(3, &[]);
    let waits = take(&mut net, A);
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
fn called_station_waits_for_the_digipeater_to_repeat_its_connect_ack() {
    let mut net = quiet_session(8, &["LA3DDD"]);
    let b = net.b();
    let waits = take(&mut net, b);
    assert_eq!(reasons(&waits), [DigiEcho], "{waits:?}");
    let link = &net.nodes[b].node.link;
    let echo = link.connect_s() + link.cfg.turnaround_s + link.cfg.hop_margin_s;
    assert!((waits[0].wait_s.unwrap() - echo).abs() < 1e-9, "{waits:?}, echo {echo}");
}

#[test]
fn unanswered_burst_waits_for_the_answer_then_backs_off() {
    let mut net = quiet_session(4, &[]);
    take(&mut net, A);
    net.nodes[1].dead = true;
    net.nodes[A].node.link.send_data(&data(100, 4));
    net.run_until(30.0, |n| n.nodes[A].node.link.stats.retries > 0);
    net.run_until(30.0, |n| n.nodes[A].tx.is_some());
    let waits = take(&mut net, A);
    // The first retry of a caller adds no retry slots.
    assert_eq!(reasons(&waits), [Answer, Backoff { slots: 0 }], "{waits:?}");
    let (answer, backoff) = (&waits[0], &waits[1]);
    let answered_by = answer.at_s + answer.wait_s.unwrap();
    assert!((answered_by..answered_by + 2.0 * DT).contains(&backoff.at_s), "{waits:?}");
    let keyed = backoff.at_s + backoff.wait_s.unwrap();
    assert!((keyed..keyed + 2.0 * DT).contains(&net.now), "keyed at {}, {waits:?}", net.now);
}

#[test]
fn called_station_backs_off_by_its_role_slots() {
    let mut net = quiet_session(10, &[]);
    take(&mut net, 1);
    net.nodes[A].dead = true;
    net.nodes[1].node.link.send_data(&data(100, 10));
    net.run_until(30.0, |n| n.nodes[1].node.link.stats.retries > 0);
    let waits = take(&mut net, 1);
    let slots = CALLED_RETRY_SLOTS;
    assert_eq!(reasons(&waits), [Answer, Backoff { slots }], "{waits:?}");
    let slot_s = net.nodes[1].node.link.retry_slot_s();
    let least = slots as f64 * slot_s;
    let wait = waits[1].wait_s.unwrap();
    assert!((least..least + RETRY_BACKOFF_S).contains(&wait), "{waits:?}, slot {slot_s} s");
}

#[test]
fn a_burst_that_needs_no_answer_gives_the_peer_its_turn() {
    let mut net = quiet_session(11, &[]);
    take(&mut net, A);
    net.nodes[1].node.link.send_data(&data(100, 11));
    until_sent(&mut net, A);
    let waits = take(&mut net, A);
    assert_eq!(reasons(&waits), [PeerTurn], "{waits:?}");
    let link = &net.nodes[A].node.link;
    let State::Connected(s) = &link.state else { panic!("A not connected") };
    assert_eq!(waits[0].wait_s, Some(link.response_wait(0, s.last_tx_s)));
}

#[test]
fn busy_channel_is_reported_once_for_each_stretch() {
    let mut net = quiet_session(5, &[]);
    let mut starts = Vec::new();
    for _ in 0..2 {
        take(&mut net, A);
        let start = net.now;
        starts.push(start);
        net.carrier(1, start, start + 3.0);
        net.run_until(30.0, |n| n.now > start + 0.5);
        net.nodes[A].node.link.send_data(&data(100, 5));
        net.run_until(30.0, |n| n.nodes[A].tx.is_some());
        assert!(net.now >= start + 3.0, "sent under the carrier at {}", net.now);
        let waits = take(&mut net, A);
        assert_eq!(reasons(&waits), [Busy], "{waits:?}");
        assert_eq!(waits[0].wait_s, None);
        assert!(waits[0].at_s < start + 0.6, "{waits:?}");
        net.run_until(30.0, |n| n.now >= start + 10.0 && n.air_clear());
    }
}

#[test]
fn retry_held_back_by_a_busy_channel_is_reported_when_it_falls_due() {
    let mut net = quiet_session(12, &[]);
    take(&mut net, A);
    net.nodes[1].dead = true;
    net.nodes[A].node.link.send_data(&data(100, 12));
    until_sent(&mut net, A);
    let waits = take(&mut net, A);
    assert_eq!(reasons(&waits), [Answer], "{waits:?}");
    let due = waits[0].at_s + waits[0].wait_s.unwrap();
    net.carrier(1, net.now, due + 3.0);
    net.run_until(30.0, |n| n.now > due + 1.0);
    let waits = take(&mut net, A);
    assert_eq!(reasons(&waits), [Busy], "{waits:?}");
    assert!((due..due + 2.0 * DT).contains(&waits[0].at_s), "due at {due}, {waits:?}");
}

#[test]
fn keepalive_held_back_during_the_disconnect_grace_is_reported() {
    let grace = 10.0;
    let mut net = quiet_session_with(9, &[], LinkConfig { disconnect_grace_s: grace, ..LinkConfig::default() });
    take(&mut net, A);
    let start = net.now;
    let link = &mut net.nodes[A].node.link;
    let State::Connected(s) = &link.state else { panic!("A not connected") };
    // The keepalive falls due 2 s from now, inside the grace time.
    link.cfg.keepalive_s = start + 2.0 - s.last_heard;
    net.carrier(1, start, start + grace + 5.0);
    net.nodes[A].node.link.disconnect(start);
    net.run_until(30.0, |n| n.now > start + grace - 1.0);
    let waits = take(&mut net, A);
    assert_eq!(reasons(&waits), [Busy], "{waits:?}");
    assert!((start + 2.0..start + 2.0 + 2.0 * DT).contains(&waits[0].at_s), "{waits:?}");
}

#[test]
fn closing_session_reports_busy_only_once_its_disc_is_due() {
    // A gives B its turn, then its host asks to disconnect. Nothing is due when that
    // wait ends inside the grace time, so the busy channel holds nothing back until the
    // Disc is due.
    let grace = 5.0;
    let mut net = quiet_session_with(6, &[], LinkConfig { disconnect_grace_s: grace, ..LinkConfig::default() });
    net.nodes[1].node.link.send_data(&data(100, 6));
    until_sent(&mut net, A);
    take(&mut net, A);
    let State::Connected(s) = &net.nodes[A].node.link.state else { panic!("A not connected") };
    let Phase::Wait { deadline, retry: false, .. } = s.phase else { panic!("A not giving B its turn: {:?}", s.phase) };
    let closing = net.now;
    assert!(deadline < closing + grace);
    net.carrier(1, closing, closing + grace + 3.0);
    net.nodes[A].node.link.disconnect(closing);
    assert_eq!(take(&mut net, A), []);
    net.run_until(30.0, |n| n.now > closing + grace + 0.5);
    let waits = take(&mut net, A);
    assert_eq!(reasons(&waits), [Busy], "{waits:?}");
    assert!((closing + grace..closing + grace + 2.0 * DT).contains(&waits[0].at_s), "{waits:?}");
}

#[test]
fn only_the_latest_waits_are_kept() {
    let mut net = quiet_session(7, &[]);
    let link = &mut net.nodes[A].node.link;
    link.take_waits();
    for i in 0..300 {
        link.waits.push(Wait { at_s: i as f64, wait_s: None, reason: Busy });
    }
    let waits = link.take_waits();
    assert_eq!(waits.len(), 256);
    assert_eq!((waits[0].at_s, waits[255].at_s), (44.0, 299.0));
}

#[test]
fn waits_print_their_length_and_reason() {
    let line = |wait_s, reason| Wait { at_s: 1.0, wait_s, reason }.to_string();
    assert_eq!(line(Some(1.2), PeerFirst), "wait  1.20 s: let the called station speak first");
    assert_eq!(line(Some(1.2), Answer), "wait  1.20 s: answer, else retry or give up");
    assert_eq!(line(Some(0.25), Backoff { slots: 0 }), "wait  0.25 s: retry back-off");
    assert_eq!(line(Some(2.5), Backoff { slots: 3 }), "wait  2.50 s: retry back-off, 3 slots");
    assert_eq!(line(None, Busy), "wait until clear: channel busy");
}
