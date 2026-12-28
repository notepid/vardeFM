//! Two stations that call each other at nearly the same moment (issue #75).

use super::*;

/// B's host calls A while A's first request is on the air. B hears A and waits, so the
/// two never key up over each other: each decodes the other's requests. When exactly B
/// calls during that request makes no difference to what is sent.
///
/// Not covered: calls so close together that the first requests collide.
#[test]
#[ignore = "issue 75: a connecting station ignores its target's ConnectReq"]
fn crossed_calls_come_up_as_one_session() {
    let (a, b) = ("LA1AAA", "LA2BBB-1");
    let mut net = Net::open(1000, 0.0, &[a, b]);
    net.key_up_s = 0.2;
    net.connect(0, a, b, &[]);
    net.run_until(10.0, |n| n.now >= 1.31);
    net.connect(1, b, a, &[]);
    net.run_until(60.0, |n| n.both_connected() || n.both_idle());
    assert!(net.both_connected(), "both stations gave up");
    net.disconnect(0);
    net.settle(120.0);
}
