//! Decoding performance under fading, against a recorded baseline (issue 113).
//!
//! The static channel's gate, `level_gate`, checks where each error rate crosses
//! 10 %. This gate does the same on two motion channels, and checks the loss on a
//! static two-ray channel without noise, where an error floor stays whatever the
//! CNR:
//! - `rayleigh:40`: flat Rayleigh fading at 40 Hz Doppler, 100 km/h on 70 cm;
//! - `bu6:40`: COST 207 bad urban, six taps up to 6.6 us, at the same Doppler;
//! - `taps:0:0/0/inf/0,10/-0.5/inf/180` (the floor): a direct ray and one 0.5 dB
//!   weaker, 10 us later, in antiphase, both fixed.
//!
//! As in `level_eval`, everything decodes from the known burst position, the header
//! from preamble B alone and the codewords in the first pass with the sent header as
//! training. Header and codewords are separate points, so a header that limits the
//! burst shows as a header point above the level points of its drive.
//!
//! Each burst fades independently (`vardefm_sim::transmit`); the channel seed mixes
//! the trial and the CNR, so the points of a curve see different fades. At 40 Hz a
//! burst spans tens of fades, so the codewords' curves stay steep, but a header of
//! 0.24 s spans only a few and its curve is shallow: about a decade per 5 dB. The
//! points therefore have a wider grid and margin than `level_gate`'s (`LEVEL_LAYOUT`,
//! `HEADER_LAYOUT`).
//!
//! CNR is that of the summed tap powers (`vardefm_sim::Tap::power_db`). The floor's
//! rays cancel at the notch, 27.8 dB below that, which is why it runs without noise.
//!
//! What the gate does not cover, beyond what `level_eval` lists:
//! - Slow fading. A channel frozen for a burst (parked, `bu6:0.05`) is a static
//!   channel drawn per burst: its loss at a CNR is Rayleigh outage, about tenfold
//!   per 10 dB, too shallow for a 10 % point to move measurably.
//! - Continuity across bursts: each burst draws its own fades, so ARQ over a slow
//!   fade is not exercised (`fading_soak` in vardefm-tnc runs the link).
//! - Burst detection under fading (`detect_eval` runs the static channel only).
//!
//! `perf/fading.toml` holds the points. `fading_gate` fails when a motion point has
//! moved by more than its margin, as `level_gate` does, or when a floor's loss has
//! moved by more than `FLOOR_SIGMAS` standard deviations.
//!
//! `cargo test --release -p vardefm-modem fading_gate -- --ignored --nocapture`
//!
//! `fading_sweep` measures the points again; with `WRITE=1` it records them, and the
//! commit and command, in `perf/fading.toml`. Commit the code first.
//!
//! `WRITE=1 cargo test --release -p vardefm-modem fading_sweep -- --ignored --nocapture`
//!
//! Environment: `MODES` and `LEVELS` as in `level_eval`; `TRIALS` (bursts per motion
//! point; the floor always sends `FLOOR_BURSTS`); `CHANNELS` (the
//! motion channels, both by default; `none` for the floor only), `FLOOR` (0 skips
//! the floor), `WRITE` (sweep only).

use crate::detect_eval::{env_flag, env_list, env_modes, env_or, modem};
use crate::level_eval::{
    check_point, commit, gate, sweep, Case, Layout, Point, Spec, Target, ALL_MODES, ALL_TARGETS, COARSE_BURSTS,
    CODEWORDS, GATE_BURSTS, GATE_FIRST_TRIAL, HEADERS_PER_BURST, TARGET_RATE,
};
use vardefm_sim::Fading;

/// The motion channels.
const MOTION: &str = "rayleigh:40,bu6:40";
/// The floor's channel.
const FLOOR: &str = "taps:0:0/0/inf/0,10/-0.5/inf/180";

/// The codewords' grid and gate. Most of their curves fall from 90 % to 1 % within
/// 3 dB, but those of wide level 6 fall only about a decade per 4 to 5 dB around
/// 10 %, and the codewords of one burst share its fades, so they fail together more
/// often than on the static channel. At 1 dB the gate's rate above wide level 6's
/// point on `rayleigh:40` would be about 5.6 %, within 3 binomial sigma of 10 %; at
/// 1.5 dB it is about 3.5 %.
const LEVEL_LAYOUT: Layout = Layout { per_db: 2.0, half: 6, margin: 1.5, gate_bursts: GATE_BURSTS };
/// The header's: about a decade per 8 dB around the point (wide mode, level 0's
/// drive, `rayleigh:40`), so at 2 dB the gate's rate above the point is about 5.8 %,
/// 5.6 sigma of `GATE_BURSTS` times `HEADERS_PER_BURST` headers below 10 %. Each
/// header trial is its own burst, so those are independent.
const HEADER_LAYOUT: Layout = Layout { per_db: 2.0, half: 8, margin: 2.0, gate_bursts: GATE_BURSTS };

/// Bursts per point of the sweep's fine grid.
const RECORD_BURSTS: u32 = 200;
/// Bursts per floor point, recorded and gated; header points send
/// `HEADERS_PER_BURST` times as many.
const FLOOR_BURSTS: u32 = 400;
/// How far, in standard deviations of the difference, a floor's loss may move.
const FLOOR_SIGMAS: f32 = 4.0;
/// ... and at least this far, so a recorded 0 does not fail on a single loss.
const FLOOR_MIN_SLACK: f32 = 0.01;

/// The recorded points, `perf/fading.toml`.
const BASELINE: &str = concat!(env!("CARGO_MANIFEST_DIR"), "/perf/fading.toml");

#[derive(serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct Baseline {
    source: Source,
    /// The motion channels' points.
    motion: Vec<Channel>,
    /// The floor: loss without noise.
    floor: Floor,
}

#[derive(serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct Source {
    what: String,
    commit: String,
    command: String,
    /// Bursts per point of the 1 dB search.
    coarse_bursts: u32,
    /// Bursts per point of the recorded grids, `TRIALS`.
    bursts: u32,
    /// `FLOOR_BURSTS`.
    floor_bursts: u32,
    /// `CODEWORDS`: codewords per burst at most.
    codewords: usize,
    /// `HEADERS_PER_BURST`.
    headers_per_burst: u32,
}

/// One motion channel's 10 % points, as in `perf/levels.toml`.
#[derive(serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct Channel {
    /// The `Fading` spec.
    fading: String,
    header: Vec<Point>,
    level: Vec<Point>,
}

#[derive(serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct Floor {
    fading: String,
    header: Vec<Loss>,
    level: Vec<Loss>,
}

/// An error rate without noise.
#[derive(serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct Loss {
    mode: String,
    /// The level; for the header, the lowest level sent at its drive.
    level: u8,
    name: String,
    /// `Modem::tx_rms` of the level.
    drive: f32,
    rate: f32,
}

fn load() -> Baseline {
    let text = std::fs::read_to_string(BASELINE).unwrap_or_else(|e| panic!("{BASELINE}: {e}"));
    toml::from_str(&text).unwrap_or_else(|e| panic!("{BASELINE}: {e}"))
}

fn layout(target: Target) -> Layout {
    match target {
        Target::Header(_) => HEADER_LAYOUT,
        Target::Level(_) => LEVEL_LAYOUT,
    }
}

/// The motion channels of `CHANNELS`; `none` for none.
fn env_channels() -> Vec<Fading> {
    match std::env::var("CHANNELS").as_deref() {
        Ok("none") => Vec::new(),
        _ => env_list("CHANNELS", MOTION),
    }
}

fn floor_channel() -> Fading {
    FLOOR.parse().unwrap()
}

/// A recorded entry, found by mode and level.
trait Keyed {
    fn key(&self) -> (&str, u8);
}

impl Keyed for Point {
    fn key(&self) -> (&str, u8) {
        (&self.mode, self.level)
    }
}

impl Keyed for Loss {
    fn key(&self) -> (&str, u8) {
        (&self.mode, self.level)
    }
}

/// Finds `target`'s entry of a mode in `list`.
fn find<'a, T: Keyed>(list: &'a [T], mode: &str, target: Target) -> Option<&'a T> {
    list.iter().find(|p| p.key() == (mode, target.level()))
}

fn header_or_level<T>(target: Target, header: T, level: T) -> T {
    match target {
        Target::Header(_) => header,
        Target::Level(_) => level,
    }
}

/// Measures the 10 % points of the motion channels and the floor's loss; with
/// `WRITE=1`, records them in `perf/fading.toml`.
#[test]
#[ignore]
fn fading_sweep() {
    let modes = env_modes(ALL_MODES);
    let specs: Vec<Spec> = env_list("LEVELS", ALL_TARGETS);
    let channels = env_channels();
    let floor_on = env_or("FLOOR", 1u8) != 0;
    let bursts = env_or("TRIALS", RECORD_BURSTS);
    assert!(bursts > 0, "TRIALS must be at least 1");
    let write = env_flag("WRITE");
    let commit = commit();
    assert!(
        !write || ["MODES", "LEVELS", "CHANNELS", "FLOOR"].iter().all(|v| std::env::var(v).is_err()),
        "WRITE=1 records every channel, mode and level: unset MODES, LEVELS, CHANNELS and FLOOR"
    );
    let mut motion = Vec::new();
    for f in &channels {
        let (mut header, mut level) = (Vec::new(), Vec::new());
        for mode in &modes {
            let m = modem(mode);
            let (mut header_start, mut level_start) = (0i32, 0i32);
            for target in Target::all(&m, &specs) {
                let case = Case::faded(&m, mode, target, Some(f));
                let (list, start) =
                    header_or_level(target, (&mut header, &mut header_start), (&mut level, &mut level_start));
                print!("{f} ");
                let (p, c) = sweep(&case, *start, bursts, &layout(target));
                list.push(p);
                *start = c;
            }
        }
        motion.push(Channel { fading: f.to_string(), header, level });
    }
    let floor = floor_on.then(|| measure_floor(&modes, &specs, 0));
    if write {
        let b = Baseline {
            source: Source {
                what: "CNR at 10 % header and codeword error rate under fading, and the loss without noise on a \
                       static two-ray channel, decoded from the known burst position"
                    .into(),
                commit,
                command: format!(
                    "WRITE=1 TRIALS={bursts} cargo test --release -p vardefm-modem fading_sweep -- --ignored"
                ),
                coarse_bursts: COARSE_BURSTS,
                bursts,
                floor_bursts: FLOOR_BURSTS,
                codewords: CODEWORDS,
                headers_per_burst: HEADERS_PER_BURST,
            },
            motion,
            floor: floor.unwrap(),
        };
        check_baseline(&b);
        std::fs::write(BASELINE, toml::to_string(&b).unwrap()).unwrap();
        println!("wrote {BASELINE}");
    }
}

/// The floor's loss per mode and target over `FLOOR_BURSTS` bursts from trial `first`.
fn measure_floor(modes: &[String], specs: &[Spec], first: u32) -> Floor {
    let f = floor_channel();
    let (mut header, mut level) = (Vec::new(), Vec::new());
    for mode in modes {
        let m = modem(mode);
        for target in Target::all(&m, specs) {
            let case = Case::faded(&m, mode, target, Some(&f));
            let rate = case.noiseless_rate(first, FLOOR_BURSTS);
            println!("{f} {}: {} {rate:.4} without noise", target.label(mode), target.rate_name());
            let loss = Loss {
                mode: mode.clone(),
                level: target.level(),
                name: target.name().into(),
                drive: m.tx_rms(target.level()),
                rate,
            };
            header_or_level(target, &mut header, &mut level).push(loss);
        }
    }
    Floor { fading: f.to_string(), header, level }
}

/// Fails when a motion point or a floor has moved from `perf/fading.toml`.
#[test]
#[ignore]
fn fading_gate() {
    let modes = env_modes(ALL_MODES);
    let specs: Vec<Spec> = env_list("LEVELS", ALL_TARGETS);
    let channels = env_channels();
    let floor_on = env_or("FLOOR", 1u8) != 0;
    let bursts = env_or("TRIALS", GATE_BURSTS);
    assert!(bursts > 0, "TRIALS must be at least 1");
    let base = load();
    println!("baseline {} ({})", base.source.commit, base.source.command);
    let mut failed = Vec::new();
    for f in &channels {
        let name = f.to_string();
        let ch = base.motion.iter().find(|c| c.fading == name);
        let ch = ch.unwrap_or_else(|| panic!("{BASELINE} has no channel {name}"));
        for mode in &modes {
            let m = modem(mode);
            for target in Target::all(&m, &specs) {
                let list = header_or_level(target, &ch.header, &ch.level);
                let p = find(list, mode, target);
                let p = p.unwrap_or_else(|| panic!("{BASELINE}: {name} has no {}", target.label(mode)));
                let case = Case::faded(&m, mode, target, Some(f));
                let margin = layout(target).margin;
                let (below, above, ok) =
                    gate(p.cnr_db, margin, TARGET_RATE, |c| case.rate(c, GATE_FIRST_TRIAL, bursts));
                let label = format!("{name} {}", target.label(mode));
                println!(
                    "{label} at {:.2} dB: {} {below:.3} at -{margin} dB, {above:.3} at +{margin} dB {}",
                    p.cnr_db,
                    target.rate_name(),
                    if ok { "ok" } else { "FAIL" }
                );
                if !ok {
                    failed.push(label);
                }
            }
        }
    }
    if floor_on {
        let f = floor_channel();
        for mode in &modes {
            let m = modem(mode);
            for target in Target::all(&m, &specs) {
                let list = header_or_level(target, &base.floor.header, &base.floor.level);
                let p = find(list, mode, target);
                let p = p.unwrap_or_else(|| panic!("{BASELINE}: the floor has no {}", target.label(mode)));
                let case = Case::faded(&m, mode, target, Some(&f));
                let rate = case.noiseless_rate(GATE_FIRST_TRIAL, FLOOR_BURSTS);
                let decisions = case.trials(FLOOR_BURSTS).1;
                let ok = floor_holds(p.rate, rate, decisions);
                let label = format!("floor {}", target.label(mode));
                println!(
                    "{label}: {} {rate:.4} without noise, recorded {:.4} {}",
                    target.rate_name(),
                    p.rate,
                    if ok { "ok" } else { "FAIL" }
                );
                if !ok {
                    failed.push(label);
                }
            }
        }
    }
    assert!(failed.is_empty(), "moved: {failed:?}");
}

/// Whether a floor's loss `rate`, measured over `decisions` fresh decisions, agrees
/// with `recorded`, measured over as many: within `FLOOR_SIGMAS` binomial standard
/// deviations of the difference, or `FLOOR_MIN_SLACK`. The codewords of a burst
/// share the payload's clipping and its notch, so they are not quite independent
/// (see `level_eval`'s `GATE_BURSTS`).
fn floor_holds(recorded: f32, rate: f32, decisions: usize) -> bool {
    let p = (recorded + rate) / 2.0;
    let sigma = (2.0 * p * (1.0 - p) / decisions as f32).sqrt();
    (rate - recorded).abs() <= (FLOOR_SIGMAS * sigma).max(FLOOR_MIN_SLACK)
}

/// A baseline holds one consistent point per channel, mode and target, recorded with
/// the settings the gate measures with.
fn check_baseline(b: &Baseline) {
    let c = &b.source.commit;
    assert!(c != "unknown" && !c.ends_with("-dirty"), "{BASELINE} names no clean commit ({c:?}): record it again");
    let recorded = (b.source.codewords, b.source.headers_per_burst, b.source.floor_bursts);
    assert_eq!(
        recorded,
        (CODEWORDS, HEADERS_PER_BURST, FLOOR_BURSTS),
        "{BASELINE} was recorded with other bursts: record it again"
    );
    let names: Vec<String> = b.motion.iter().map(|c| c.fading.clone()).collect();
    let want: Vec<String> = MOTION.split(',').map(|s| s.parse::<Fading>().unwrap().to_string()).collect();
    assert_eq!(names, want, "{BASELINE}: motion channels");
    assert_eq!(b.floor.fading, floor_channel().to_string(), "{BASELINE}: floor channel");
    let specs: Vec<Spec> = ALL_TARGETS.split(',').map(|s| s.parse().unwrap()).collect();
    for mode in ALL_MODES.split(',') {
        let m = modem(mode);
        for target in Target::all(&m, &specs) {
            let drive = m.tx_rms(target.level());
            for ch in &b.motion {
                let list = header_or_level(target, &ch.header, &ch.level);
                let at = format!("{BASELINE}: {} {}", ch.fading, target.label(mode));
                let p = find(list, mode, target).unwrap_or_else(|| panic!("{at} is missing"));
                assert_eq!(p.name, target.name(), "{at} is named {:?}", p.name);
                assert_eq!(p.drive, drive, "{at} was recorded at another drive");
                check_point(&at, &p.grid_db, &p.rate, p.cnr_db, TARGET_RATE, layout(target).margin);
            }
            let list = header_or_level(target, &b.floor.header, &b.floor.level);
            let at = format!("{BASELINE}: floor {}", target.label(mode));
            let p = find(list, mode, target).unwrap_or_else(|| panic!("{at} is missing"));
            assert_eq!(p.name, target.name(), "{at} is named {:?}", p.name);
            assert_eq!(p.drive, drive, "{at} was recorded at another drive");
        }
    }
    let per_mode: usize = ALL_MODES.split(',').map(|mode| Target::all(&modem(mode), &specs).len()).sum();
    for ch in &b.motion {
        assert_eq!(ch.header.len() + ch.level.len(), per_mode, "{BASELINE}: {} has unknown entries", ch.fading);
    }
    assert_eq!(b.floor.header.len() + b.floor.level.len(), per_mode, "{BASELINE}: the floor has unknown entries");
}

/// The committed baseline covers every channel, mode and target, recorded as the
/// gate measures.
#[test]
fn baseline_covers_every_channel_mode_and_level() {
    check_baseline(&load());
}

/// The floor's check passes a fresh sample near the recording and fails one far off.
#[test]
fn floor_holds_within_sigmas() {
    // 1600 codewords at 25 %: sigma of the difference is 1.5 %.
    assert!(floor_holds(0.25, 0.27, 1600));
    assert!(!floor_holds(0.25, 0.35, 1600));
    assert!(!floor_holds(0.25, 0.15, 1600));
    // A recorded 0 tolerates a stray loss but not a floor.
    assert!(floor_holds(0.0, 0.002, 1600));
    assert!(!floor_holds(0.0, 0.05, 1600));
}

/// Every layout carries its gate on a grid of its own width.
#[test]
fn layouts_hold_their_margins() {
    for l in [LEVEL_LAYOUT, HEADER_LAYOUT] {
        assert!(
            l.half as f32 / l.per_db >= 2.0 * l.margin,
            "half-width {} dB, margin {}",
            l.half as f32 / l.per_db,
            l.margin
        );
    }
}

/// Header and codeword error rates per channel, mode and target at fixed CNRs, from
/// the known burst position, for a first look at a channel.
/// `CNRS=10,20,30 cargo test --release -p vardefm-modem fading_curves -- --ignored --nocapture`
#[test]
#[ignore]
fn fading_curves() {
    let channels = env_channels();
    let modes = env_modes(ALL_MODES);
    let specs: Vec<Spec> = env_list("LEVELS", ALL_TARGETS);
    let cnrs: Vec<f32> = env_list("CNRS", "5,10,15,20,25,30,35,40");
    let bursts = env_or("TRIALS", 50);
    for f in &channels {
        for mode in &modes {
            let m = modem(mode);
            for target in Target::all(&m, &specs) {
                let case = Case::faded(&m, mode, target, Some(f));
                let line: String = cnrs.iter().map(|&c| format!(" {c}:{:.3}", case.rate(c, 0, bursts))).collect();
                println!("{f} {} {}:{line}", target.label(mode), target.rate_name());
            }
        }
    }
}
