//! `Link::view`: what a monitor sees of the link through a session.

use super::*;

#[test]
fn view_follows_a_session_from_call_to_close() {
    let mut net = Net::new(31, 0.0, 0.0);
    let b = net.b();
    assert_eq!(net.nodes[A].node.link.view(), LinkView::default());
    assert_eq!(net.nodes[b].node.link.view().state, LinkState::Listening);

    net.connect(A, "LA1AAA", "LA2BBB-1", &[]);
    let calling = net.nodes[A].node.link.view();
    assert_eq!(
        (calling.state, calling.peer.as_deref(), calling.level),
        (LinkState::Connecting, Some("LA2BBB-1"), None)
    );

    net.run_until(60.0, |n| n.both_connected());
    let (va, vb) = (net.nodes[A].node.link.view(), net.nodes[b].node.link.view());
    assert_eq!((va.state, va.peer.as_deref()), (LinkState::Connected, Some("LA2BBB-1")));
    assert_eq!((vb.state, vb.peer.as_deref()), (LinkState::Connected, Some("LA1AAA")));
    assert!(va.level.is_some() && vb.level.is_some());

    net.write(A, &data(5000, 31));
    assert_eq!(net.nodes[A].node.link.view().tx_queued, 5000);
    net.disconnect(A);
    assert_eq!(net.nodes[A].node.link.view().state, LinkState::Disconnecting);

    net.run_until(300.0, |n| n.both_idle());
    assert_eq!(net.nodes[A].node.link.view(), LinkView::default());
    assert_eq!(net.nodes[b].node.link.view().state, LinkState::Listening);
}

/// After ABORT the link is free for a new call at once, though its Disc is still on its
/// way: the view is that of an idle link, with nothing queued.
#[test]
fn view_shows_an_aborted_link_as_idle_at_once() {
    let mut net = Net::new(32, 0.0, 0.0);
    let b = net.b();
    net.connect(A, "LA1AAA", "LA2BBB-1", &[]);
    net.run_until(60.0, |n| n.both_connected());
    net.write(A, &data(5000, 32));
    net.abort(A);
    assert_eq!(net.nodes[A].node.link.view(), LinkView::default());

    net.run_until(30.0, |n| n.both_idle());
    assert_eq!(net.nodes[A].node.link.view(), LinkView::default());
    assert_eq!(net.nodes[b].node.link.view().state, LinkState::Listening);
}
