//! RadioEngine with fake sound cards and PTT lines: two stations, a full
//! session, and checks that audio only ever leaves while PTT is keyed.

use super::*;
use std::collections::VecDeque;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;
use vardefm_link::WaitReason;

const CHUNK: usize = 480; // 10 ms
const KEYUP_STEPS: usize = 5; // radio needs 50 ms after PTT before it transmits

#[derive(Default)]
struct Card {
    queue: VecDeque<f32>,
    consumed: u64,
    queued: u64,
    ptt: bool,
    /// Steps since PTT went on.
    keyed_for: usize,
    /// Non-silent samples played while PTT was off.
    leaked: usize,
    /// Steps between the last audio sample and PTT release, per transmission.
    tails: Vec<usize>,
    since_audio: usize,
    ptt_events: usize,
    /// Set to stop the card from consuming (stuck driver).
    stuck: bool,
}

type Shared = Arc<Mutex<Card>>;

struct FakeOut(Shared);

impl AudioSink for FakeOut {
    fn play(&mut self, samples: &[f32]) -> u64 {
        let mut c = self.0.lock().unwrap();
        c.queue.extend(samples);
        c.queued += samples.len() as u64;
        c.queued
    }
    fn consumed(&self) -> u64 {
        self.0.lock().unwrap().consumed
    }
    fn flush(&mut self) {
        let mut c = self.0.lock().unwrap();
        c.consumed += c.queue.len() as u64;
        c.queue.clear();
    }
}

struct FakePtt(Shared);

impl Ptt for FakePtt {
    fn set(&mut self, on: bool) -> io::Result<()> {
        let mut c = self.0.lock().unwrap();
        if c.ptt && !on {
            let t = c.since_audio;
            c.tails.push(t);
        }
        if on != c.ptt {
            c.ptt_events += 1;
            c.keyed_for = 0;
        }
        c.ptt = on;
        Ok(())
    }
}

impl Card {
    /// One 10 ms tick of the sound card. Returns what the radio puts on the air.
    fn tick(&mut self) -> Vec<f32> {
        let mut out = vec![0.0; CHUNK];
        if !self.stuck {
            for o in out.iter_mut() {
                let Some(x) = self.queue.pop_front() else { break };
                self.consumed += 1;
                *o = x;
            }
        }
        let audible = out.iter().any(|x| *x != 0.0);
        if audible {
            self.since_audio = 0;
            if !self.ptt {
                self.leaked += out.iter().filter(|x| **x != 0.0).count();
            }
        } else {
            self.since_audio += 1;
        }
        if self.ptt {
            self.keyed_for += 1;
        }
        // The transmitter only radiates once keyed long enough.
        if self.ptt && self.keyed_for > KEYUP_STEPS {
            out
        } else {
            vec![0.0; CHUNK]
        }
    }
}

/// A PTT whose `set(false)` takes `ticks` steps to return. A thread inside the call
/// steps nothing, so until `blocked` is back at 0 the test must not step the engine.
struct SlowOff {
    ptt: FakePtt,
    ticks: usize,
    blocked: Arc<AtomicUsize>,
}

impl Ptt for SlowOff {
    fn set(&mut self, on: bool) -> io::Result<()> {
        if !on {
            self.blocked.store(self.ticks, Ordering::Relaxed);
        }
        self.ptt.set(on)
    }
}

fn engine(card: &Shared, seed: u32) -> RadioEngine<FakeOut> {
    engine_with_ptt(card, Box::new(FakePtt(card.clone())), seed)
}

fn engine_with_ptt(card: &Shared, ptt: Box<dyn Ptt>, seed: u32) -> RadioEngine<FakeOut> {
    let modem = Arc::new(Modem::new(OfdmParams::narrow(), 0.15));
    RadioEngine::new(modem, LinkConfig::default(), ptt, FakeOut(card.clone()), 0.05, seed)
}

#[derive(Default)]
struct HostSide {
    lines: Vec<String>,
    data: Vec<u8>,
}

impl HostSide {
    fn take(&mut self, out: Vec<HostOut>) {
        for o in out {
            match o {
                HostOut::Line(l) => self.lines.push(l),
                HostOut::Data(d) => self.data.extend(d),
            }
        }
    }
    fn has(&self, l: &str) -> bool {
        self.lines.iter().any(|x| x == l)
    }
}

#[test]
fn session_over_fake_sound_cards() {
    session(0.0, 0);
}

/// `set(false)` may block, here for 500 ms at every un-key. The other station's
/// reply comes on the air meanwhile. Its audio is processed late, once `set(false)`
/// has returned, and the session must run as if nothing had happened.
#[test]
fn blocking_ptt_off_is_harmless() {
    session(0.0, 50);
}

/// With the squelch open each radio hears hiss (-27 dBFS rms, as measured on a
/// handheld) whenever the other is not transmitting. The hiss must not count as
/// a busy channel, or no one would ever transmit.
#[test]
fn session_with_open_squelch() {
    session(0.045, 0);
}

/// A full session; `hiss` is the RMS of the noise heard while the other side is silent.
/// Station A's `set(false)` takes `slow_off` steps to return.
fn session(hiss: f32, slow_off: usize) {
    let mut seed = 0x1234_5678u32;
    let mut hiss_chunk = move || -> Vec<f32> {
        (0..CHUNK)
            .map(|_| {
                seed ^= seed << 13;
                seed ^= seed >> 17;
                seed ^= seed << 5;
                (seed as f32 / u32::MAX as f32 * 2.0 - 1.0) * hiss * 3f32.sqrt()
            })
            .collect()
    };
    let cards: [Shared; 2] = [Arc::default(), Arc::default()];
    // Steps left until A's `set(false)` returns.
    let blocked = Arc::new(AtomicUsize::new(0));
    let slow = SlowOff { ptt: FakePtt(cards[0].clone()), ticks: slow_off, blocked: blocked.clone() };
    let mut eng = [engine_with_ptt(&cards[0], Box::new(slow), 1), engine(&cards[1], 2)];
    let mut host = [HostSide::default(), HostSide::default()];
    let line = |s: &str| HostIn::Line(s.into());
    let mut inbox: [Vec<HostIn>; 2] =
        [vec![line("MYCALL LA1AAA"), line("CONNECT LA1AAA LA2BBB")], vec![line("MYCALL LA2BBB"), line("LISTEN ON")]];
    let to_a: Vec<u8> = (0..2000u32).map(|i| (i * 7) as u8).collect();
    let to_b: Vec<u8> = (0..1500u32).map(|i| (i * 13 + 5) as u8).collect();
    let mut air = [vec![0.0f32; CHUNK], vec![0.0f32; CHUNK]];
    let (mut sent_b, mut sent_a, mut disc) = (false, false, false);
    // What A's sound card recorded while A was inside `set(false)`.
    let mut backlog: Vec<f32> = Vec::new();
    // B's bursts that came on the air while A was inside `set(false)`.
    let mut started_in_backlog = 0;
    let mut b_on_air = false;

    for step in 0..60_000 {
        // Each station hears what the other radiated in the previous tick.
        for i in 0..2 {
            let other = &air[1 - i];
            let mut heard = if hiss > 0.0 && other.iter().all(|x| *x == 0.0) { hiss_chunk() } else { other.clone() };
            if i == 0 {
                // The sound card records on while `set(false)` blocks. The engine gets
                // all of it in one go afterwards.
                backlog.append(&mut heard);
                if blocked.load(Ordering::Relaxed) > 0 {
                    blocked.fetch_sub(1, Ordering::Relaxed);
                    continue;
                }
                heard = std::mem::take(&mut backlog);
            }
            let out = eng[i].step(Some(&heard), std::mem::take(&mut inbox[i]));
            host[i].take(out);
        }
        for i in 0..2 {
            air[i] = cards[i].lock().unwrap().tick();
        }
        let on_air = air[1].iter().any(|x| *x != 0.0);
        if on_air && !b_on_air && blocked.load(Ordering::Relaxed) > 0 {
            started_in_backlog += 1;
        }
        b_on_air = on_air;
        // Host behaviour: B sends a banner once connected, A answers, then A disconnects.
        if !sent_b && host[1].lines.iter().any(|l| l.starts_with("CONNECTED")) {
            inbox[1].push(HostIn::Data(to_a.clone()));
            sent_b = true;
        }
        if !sent_a && host[0].data.len() >= to_a.len() {
            inbox[0].push(HostIn::Data(to_b.clone()));
            sent_a = true;
        }
        if !disc && host[1].data.len() >= to_b.len() && host[0].lines.last().is_some_and(|l| l == "BUFFER 0") {
            inbox[0].push(line("DISCONNECT"));
            disc = true;
        }
        if host[0].has("DISCONNECTED") && host[1].has("DISCONNECTED") {
            println!("session done after {:.1} s", step as f64 * 0.01);
            break;
        }
    }
    assert_eq!(host[0].data, to_a, "A's received data");
    assert_eq!(host[1].data, to_b, "B's received data");
    assert!(host[0].has("DISCONNECTED") && host[1].has("DISCONNECTED"), "A: {:?}", host[0].lines);
    let first =
        eng[0].reports.iter().find(|r| matches!(r, Report::Wait { wait, .. } if wait.reason == WaitReason::PeerFirst));
    let first = first.unwrap_or_else(|| panic!("A did not wait for B after connecting: {:?}", eng[0].log));
    assert!(eng[0].log.contains(&first.log_line()), "{:?}", eng[0].log);
    // The case a slow `set(false)` is about: A gets the start of a reply late.
    assert!(slow_off == 0 || started_in_backlog > 0, "none of B's bursts began while A was blocked");
    for (i, c) in cards.iter().enumerate() {
        let c = c.lock().unwrap();
        assert_eq!(c.leaked, 0, "station {i}: audio played with PTT off");
        assert!(!c.ptt, "station {i}: left keyed");
        assert!(c.ptt_events >= 4, "station {i}: only {} PTT changes", c.ptt_events);
        // Tail: released 50 ms (5 ticks) after the last sample, give or take a tick; never early.
        for &t in &c.tails {
            assert!((5..=7).contains(&t), "station {i}: PTT released {t} ticks after the last sample");
        }
    }
    for i in 0..2 {
        assert!(!eng[i].log.iter().any(|l| l.contains("watchdog")), "{:?}", eng[i].log);
        // Without noise nothing is lost on the way: no burst has to be sent again.
        let retried = eng[i].reports.iter().any(|r| matches!(r, Report::Tx { info, .. } if info.retry > 0));
        // Waits go to the log, never to the host.
        assert!(!host[i].lines.iter().any(|l| l.contains("wait")), "{:?}", host[i].lines);
        assert!(hiss > 0.0 || !retried, "station {i} repeated a burst: {:?}", eng[i].log);
        let ptt_lines = host[i].lines.iter().filter(|l| l.starts_with("PTT")).count();
        assert_eq!(ptt_lines, cards[i].lock().unwrap().ptt_events, "PTT lines to host match the real PTT");
    }
}

#[test]
fn watchdog_unkeys_a_stuck_sound_card() {
    let card: Shared = Arc::default();
    card.lock().unwrap().stuck = true;
    let mut eng = engine(&card, 3);
    let mut out =
        eng.step(None, vec![HostIn::Line("MYCALL LA1AAA".into()), HostIn::Line("CONNECT LA1AAA LA9ZZZ".into())]);
    let silence = vec![0.0f32; CHUNK];
    let mut keyed_at = None;
    for step in 0..2000 {
        out.extend(eng.step(Some(&silence), Vec::new()));
        card.lock().unwrap().tick();
        let ptt = card.lock().unwrap().ptt;
        if ptt && keyed_at.is_none() {
            keyed_at = Some(step);
        }
        if let (Some(k), false) = (keyed_at, ptt) {
            let held = (step - k) as f64 * 0.01;
            assert!(held < 6.0, "held PTT for {held} s");
            assert!(eng.log.iter().any(|l| l.contains("watchdog")));
            return;
        }
    }
    panic!("never unkeyed");
}

/// Station A calls; B hears A's audio scaled by `gain` and clipped at full scale.
fn hear_a_call(gain: f32) -> RadioEngine<FakeOut> {
    let cards: [Shared; 2] = [Arc::default(), Arc::default()];
    let mut a = engine(&cards[0], 4);
    let mut b = engine(&cards[1], 5);
    let mut a_in = vec![HostIn::Line("MYCALL LA1AAA".into()), HostIn::Line("CONNECT LA1AAA LA2BBB".into())];
    let mut air = vec![0.0f32; CHUNK];
    for _ in 0..300 {
        a.step(Some(&vec![0.0; CHUNK]), std::mem::take(&mut a_in));
        let heard: Vec<f32> = air.iter().map(|x| (x * gain).clamp(-1.0, 1.0)).collect();
        b.step(Some(&heard), Vec::new());
        air = cards[0].lock().unwrap().tick();
        if b.log.iter().any(|l| l.contains(" rx ")) {
            break;
        }
    }
    b
}

#[test]
fn clipped_bursts_are_reported() {
    let b = hear_a_call(4.0);
    let rx = b.log.iter().find(|l| l.contains(" rx ")).expect("B heard nothing");
    assert!(rx.contains("dBFS"), "{rx}");
    assert!(b.notices.iter().any(|l| l.contains("clipping")), "{:?}", b.notices);
}

#[test]
fn good_bursts_are_not_reported() {
    // Our own bursts peak at full scale; 6 dB down is the target.
    let b = hear_a_call(0.5);
    assert!(b.log.iter().any(|l| l.contains(" rx ")), "B heard nothing");
    assert!(b.notices.is_empty(), "{:?}", b.notices);
}

#[test]
fn level_lines_only_when_asked() {
    let card: Shared = Arc::default();
    let noise: Vec<f32> = (0..CHUNK).map(|i| 0.05 * ((i * 7919) % 200) as f32 / 100.0 - 0.05).collect();
    for show in [false, true] {
        let mut eng = engine(&card, 6);
        eng.show_levels = show;
        for _ in 0..500 {
            eng.step(Some(&noise), Vec::new());
        }
        // 5 s of audio, one line per 2 s.
        let lines = eng.notices.iter().filter(|l| l.contains("dBFS rms")).count();
        assert_eq!(lines, if show { 2 } else { 0 }, "{:?}", eng.notices);
    }
}

/// A, a digipeater and B on fake sound cards, set up from an `EngineConfig` as
/// an embedding host would. A and B hear only the digipeater.
#[test]
fn session_through_a_digipeater_over_fake_sound_cards() {
    let cards: [Shared; 3] = [Arc::default(), Arc::default(), Arc::default()];
    let (a, d, b) = (0, 1, 2);
    let mut eng: Vec<RadioEngine<FakeOut>> = (0..3)
        .map(|i| {
            let cfg = EngineConfig {
                // Not the default, so the check below shows it reaches the link.
                hop_margin_s: 1.5,
                digi_calls: if i == d { vec!["LA3DDD".into()] } else { Vec::new() },
                ..EngineConfig::default()
            };
            let modem = Arc::new(Modem::new(OfdmParams::narrow(), cfg.txdelay_s));
            let (ptt, out) = (Box::new(FakePtt(cards[i].clone())), FakeOut(cards[i].clone()));
            RadioEngine::from_config(&cfg, modem, ptt, out, i as u32 + 1).unwrap()
        })
        .collect();
    for e in &eng {
        assert_eq!(e.station.link_config().hop_margin_s, 1.5);
    }
    let mut host = [HostSide::default(), HostSide::default(), HostSide::default()];
    let line = |s: &str| HostIn::Line(s.into());
    let mut inbox: [Vec<HostIn>; 3] = [
        vec![line("MYCALL LA1AAA"), line("CONNECT LA1AAA LA2BBB VIA LA3DDD")],
        Vec::new(),
        vec![line("MYCALL LA2BBB"), line("LISTEN ON")],
    ];
    let to_a: Vec<u8> = (0..600u32).map(|i| (i * 7) as u8).collect();
    let to_b: Vec<u8> = (0..400u32).map(|i| (i * 13 + 5) as u8).collect();
    let mut air = vec![vec![0.0f32; CHUNK]; 3];
    let (mut sent_b, mut sent_a, mut disc) = (false, false, false);
    let mut done_at = None;

    for step in 0..60_000 {
        // Each station hears what its neighbours radiated in the previous tick.
        let both: Vec<f32> = air[a].iter().zip(&air[b]).map(|(x, y)| x + y).collect();
        for i in 0..3 {
            let heard = if i == d { &both } else { &air[d] };
            let out = eng[i].step(Some(heard), std::mem::take(&mut inbox[i]));
            host[i].take(out);
        }
        for i in 0..3 {
            air[i] = cards[i].lock().unwrap().tick();
        }
        if !sent_b && host[b].lines.iter().any(|l| l.starts_with("CONNECTED")) {
            inbox[b].push(HostIn::Data(to_a.clone()));
            sent_b = true;
        }
        if !sent_a && host[a].data.len() >= to_a.len() {
            inbox[a].push(HostIn::Data(to_b.clone()));
            sent_a = true;
        }
        if !disc && host[b].data.len() >= to_b.len() && host[a].lines.last().is_some_and(|l| l == "BUFFER 0") {
            inbox[a].push(line("DISCONNECT"));
            disc = true;
        }
        if done_at.is_none() && host[a].has("DISCONNECTED") && host[b].has("DISCONNECTED") {
            println!("session done after {:.1} s", step as f64 * 0.01);
            done_at = Some(step);
        }
        // Let the digipeater finish the tail of its last repeat.
        if done_at.is_some_and(|t| step > t + 50) {
            break;
        }
    }
    assert_eq!(host[a].data, to_a, "A's received data");
    assert_eq!(host[b].data, to_b, "B's received data");
    assert!(host[a].has("DISCONNECTED") && host[b].has("DISCONNECTED"), "A: {:?}", host[a].lines);
    assert!(host[a].has("CONNECTED LA1AAA LA2BBB NARROW") && host[b].has("CONNECTED LA1AAA LA2BBB NARROW"));
    // The digipeater repeated, logged each repeat as one, and told its own host nothing
    // about a session.
    let repeats = eng[d].log.iter().filter(|l| l.contains(" rpt ")).count();
    assert!(repeats >= 6, "only {repeats} repeats: {:?}", eng[d].log);
    assert!(!eng[d].log.iter().any(|l| l.contains(" tx ")), "{:?}", eng[d].log);
    assert!(!host[d].lines.iter().any(|l| l.contains("CONNECTED") || l == "PENDING"), "{:?}", host[d].lines);
    for (i, c) in cards.iter().enumerate() {
        let c = c.lock().unwrap();
        assert_eq!(c.leaked, 0, "station {i}: audio played with PTT off");
        assert!(!c.ptt, "station {i}: left keyed");
    }
    for e in &eng {
        assert!(!e.log.iter().any(|l| l.contains("watchdog")), "{:?}", e.log);
    }
}

/// An engine built from `cfg` on a fake sound card.
fn engine_from(cfg: &EngineConfig) -> std::io::Result<RadioEngine<FakeOut>> {
    let card = Shared::default();
    let modem = Arc::new(Modem::new(OfdmParams::narrow(), 0.1));
    RadioEngine::from_config(cfg, modem, Box::new(FakePtt(card.clone())), FakeOut(card), 1)
}

#[test]
fn default_config_gives_the_links_defaults() {
    let eng = engine_from(&EngineConfig::default()).unwrap();
    assert_eq!(eng.station.link_config(), &LinkConfig::default());
}

#[test]
fn bad_config_is_refused() {
    let ok = EngineConfig::default;
    let bad = [
        (EngineConfig { hop_margin_s: -0.1, ..ok() }, "hop margin must be from 0 to 10 seconds"),
        (EngineConfig { hop_margin_s: 10.5, ..ok() }, "hop margin must be from 0 to 10 seconds"),
        (EngineConfig { hop_margin_s: f64::NAN, ..ok() }, "hop margin must be from 0 to 10 seconds"),
        (EngineConfig { max_level: 7, ..ok() }, "max level must be from 0 to 6"),
        (EngineConfig { txdelay_s: f32::NAN, ..ok() }, "txdelay must be 0 or more"),
        (EngineConfig { txtail_s: -0.1, ..ok() }, "txtail must be 0 or more"),
        (EngineConfig { tx_gain: f32::INFINITY, ..ok() }, "tx gain must be 0 or more"),
        (
            EngineConfig { digi_calls: vec!["LA3DDD".into(), " LA4EEE".into()], ..ok() },
            "digipeater \" LA4EEE\": not a valid call sign",
        ),
        (EngineConfig { digi_calls: vec!["".into()], ..ok() }, "digipeater \"\": not a valid call sign"),
    ];
    for (cfg, why) in bad {
        assert_eq!(cfg.check().unwrap_err().to_string(), why);
        assert_eq!(engine_from(&cfg).err().map(|e| e.to_string()).as_deref(), Some(why));
    }
    let edge = EngineConfig { hop_margin_s: 10.0, max_level: 6, digi_calls: vec!["la3ddd-7".into()], ..ok() };
    assert!(engine_from(&edge).is_ok());
}

#[test]
fn open_builds_the_configured_detector() {
    let cfg = EngineConfig { detector: Detector::MatchedFilter, ..EngineConfig::default() };
    let card = Shared::default();
    let eng = RadioEngine::open(&cfg, Some(1), Box::new(FakePtt(card.clone())), FakeOut(card), 1).unwrap();
    assert_eq!(eng.station.modem().ofdm.detector(), Detector::MatchedFilter);
}

#[test]
fn modem_with_another_detector_is_refused() {
    let cfg = EngineConfig { detector: Detector::MatchedFilter, ..EngineConfig::default() };
    assert_eq!(
        engine_from(&cfg).err().map(|e| e.to_string()).as_deref(),
        Some("the modem finds bursts with sc, the config asks for mf")
    );
}

/// While keyed, station A advances its clock with [`RadioEngine::advance`] only
/// (no RX audio). It must still release PTT after the tail.
#[test]
fn keyed_station_unkeys_with_advance_only() {
    let cards: [Shared; 2] = [Arc::default(), Arc::default()];
    let mut eng = [engine(&cards[0], 1), engine(&cards[1], 2)];
    let mut host = [HostSide::default(), HostSide::default()];
    let line = |s: &str| HostIn::Line(s.into());
    let mut inbox: [Vec<HostIn>; 2] =
        [vec![line("MYCALL LA1AAA"), line("CONNECT LA1AAA LA2BBB")], vec![line("MYCALL LA2BBB"), line("LISTEN ON")]];
    let mut air = [vec![0.0f32; CHUNK], vec![0.0f32; CHUNK]];
    let mut saw_keyed = false;

    for step in 0..20_000 {
        for i in 0..2 {
            let out = if i == 0 && eng[0].transmitting() {
                // No RX while keyed: only the sample clock advances.
                eng[i].advance(CHUNK as u64, std::mem::take(&mut inbox[i]))
            } else {
                let other = &air[1 - i];
                eng[i].step(Some(other), std::mem::take(&mut inbox[i]))
            };
            host[i].take(out);
        }
        for i in 0..2 {
            air[i] = cards[i].lock().unwrap().tick();
        }
        if eng[0].transmitting() {
            saw_keyed = true;
        }
        if saw_keyed && !eng[0].transmitting() && !cards[0].lock().unwrap().ptt {
            for &t in &cards[0].lock().unwrap().tails {
                assert!((5..=7).contains(&t), "PTT released {t} ticks after the last sample");
            }
            assert!(!eng[0].log.iter().any(|l| l.contains("watchdog")), "{:?}", eng[0].log);
            assert!(eng[0].reports.iter().any(|r| matches!(r, Report::Tx { .. })));
            return;
        }
        if host[0].has("DISCONNECTED") && host[1].has("DISCONNECTED") {
            break;
        }
        let _ = step;
    }
    panic!("A never unkeyed under advance-only clocking");
}

#[test]
fn watchdog_fires_under_advance_alone() {
    let card: Shared = Arc::default();
    card.lock().unwrap().stuck = true;
    let mut eng = engine(&card, 3);
    eng.step(None, vec![HostIn::Line("MYCALL LA1AAA".into()), HostIn::Line("CONNECT LA1AAA LA9ZZZ".into())]);
    let mut keyed_at = None;
    for step in 0..2000 {
        eng.advance(CHUNK as u64, Vec::new());
        // Sink stays stuck: nothing is consumed.
        let ptt = card.lock().unwrap().ptt;
        if ptt && keyed_at.is_none() {
            keyed_at = Some(step);
        }
        if let (Some(k), false) = (keyed_at, ptt) {
            let held = (step - k) as f64 * 0.01;
            assert!(held < 6.0, "held PTT for {held} s");
            assert!(eng.log.iter().any(|l| l.contains("watchdog")));
            return;
        }
    }
    panic!("never unkeyed");
}

/// Station C sends a burst of a kind this version doesn't know (a later version's),
/// at -50 dBFS: too quiet for the busy detector, loud enough to decode. A, asked to
/// connect while it is on the air, waits for it to end, and tells its host the
/// channel was busy before it keys up.
#[test]
fn an_unknown_burst_holds_back_a_connect() {
    use vardefm_modem::{Burst, Kind};
    let card: Shared = Arc::default();
    let mut a = engine(&card, 7);
    let c = Modem::new(OfdmParams::narrow(), 0.15);
    // The longest burst at its level: it must be held to its end.
    let level = 2;
    let ncw = c.max_ncw(level) as u8;
    let header = Header { kind: Kind::Data, session: 0x33, level, ncw, ..Header::default() };
    let burst = Burst { header, payload: vec![vec![0x5a; Modem::payload_bytes(level)]; ncw as usize] };
    let scale = 10f32.powf(-50.0 / 20.0) / c.tx_rms(level);
    let start = 20 * CHUNK;
    let mut air = vec![0.0f32; start];
    air.extend(c.modulate_with_kind(&burst, 5).iter().map(|x| x * scale));
    let end_step = air.len().div_ceil(CHUNK);
    air.resize((end_step + 500) * CHUNK, 0.0);
    // Well into the payload, once A has the header.
    let connect_step = (start + c.burst_samples(level, 2)) / CHUNK;
    assert!(connect_step + 20 < end_step);

    let mut host = HostSide::default();
    let mut inbox = vec![HostIn::Line("MYCALL LA1AAA".into())];
    let mut keyed_at = None;
    for (step, chunk) in air.chunks(CHUNK).enumerate() {
        if step == connect_step {
            inbox.push(HostIn::Line("CONNECT LA1AAA LA2BBB".into()));
        }
        host.take(a.step(Some(chunk), std::mem::take(&mut inbox)));
        let mut card = card.lock().unwrap();
        card.tick();
        if keyed_at.is_none() && card.ptt {
            keyed_at = Some(step);
        }
    }
    let keyed_at = keyed_at.expect("A never sent its connect request");
    assert!(
        keyed_at >= end_step,
        "A keyed up at step {keyed_at}, over the burst (steps {}..{end_step})",
        start / CHUNK
    );
    let pos = |l: &str| host.lines.iter().position(|x| x == l);
    let (on, off, ptt) = (pos("BUSY ON"), pos("BUSY OFF"), pos("PTT ON"));
    assert!(on.is_some() && on < off && off < ptt, "host lines: {:?}", host.lines);
}

/// A burst cut off after its preambles is found but its header fails: it reaches
/// `reports` as a `Miss` where it starts, with its log line, and as nothing else.
#[test]
fn a_cut_off_burst_is_reported_as_a_miss() {
    use vardefm_modem::{Burst, MissStage};
    let card: Shared = Arc::default();
    let mut a = engine(&card, 8);
    let c = Modem::new(OfdmParams::narrow(), 0.0);
    let p = &c.ofdm.p;
    let start = 20 * CHUNK;
    let mut air = vec![0.0f32; start];
    let burst = Burst { header: Header::default(), payload: Vec::new() };
    air.extend(c.modulate_preambles(&burst).iter().map(|x| x * 0.5));
    air.resize(air.len() + 100 * CHUNK, 0.0);
    // The engine clock runs on without the receiver, as while transmitting.
    let gap = 30 * CHUNK;
    a.advance(gap as u64, Vec::new());
    for chunk in air.chunks(CHUNK) {
        a.step(Some(chunk), Vec::new());
        card.lock().unwrap().tick();
    }
    let misses: Vec<(f64, &RxMiss)> = a
        .reports
        .iter()
        .filter_map(|r| match r {
            Report::Miss { start_s, miss, .. } => Some((*start_s, miss)),
            _ => None,
        })
        .collect();
    assert!(!misses.is_empty(), "no miss; reports: {:?}", a.reports);
    assert_eq!(misses.len(), a.reports.len(), "reports: {:?}", a.reports);
    let (start_s, first) = misses[0];
    assert_eq!(first.stage, MissStage::Header);
    assert!(first.start_sample.abs_diff(start as u64) <= p.ncp as u64, "{first:?} vs {start}");
    let want = (gap + start) as f64 / RATE as f64;
    assert!((start_s - want).abs() <= p.ncp as f64 / RATE as f64, "{start_s} vs {want}");
    let lines = a.log.iter().filter(|l| l.contains(" miss header ")).count();
    assert_eq!(lines, misses.len(), "log: {:?}", a.log);
}
