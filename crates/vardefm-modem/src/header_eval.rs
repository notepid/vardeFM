//! Header error rate per channel estimator, side by side on the same received audio.
//!
//! Each trial sends a one-codeword burst at level 0's drive (random header fields,
//! as in `level_eval`) through the FM channel simulator and decodes its header from
//! the known burst position with each estimator:
//! - `smooth`: preamble B alone, smoothed [1 2 1]/4: the receiver's estimate before
//!   the header fit;
//! - `fitN`: a Legendre fit of order N across carriers to preamble B and the
//!   header's pilots (`Ofdm::demodulate_header` uses one order of it);
//! - `loo`, `loofitN`: references that know the header. Symbol `i` is equalized
//!   with an estimate trained on preamble B and every other header symbol, whole, so
//!   no symbol trains on its own noise: the smoothed estimate (`loo`), or the fit of
//!   order N (`loofitN`, which also takes the timing slope from a coherent search).
//!   They are not limits: they show roughly what the header's estimate would gain
//!   from knowing the data carriers.
//!
//! `cargo test --release -p vardefm-modem header_estimator_eval -- --ignored --nocapture`
//!
//! Environment: `MODES` (narrow,wide), `TRIALS` per CNR (1600), `ORDERS` (fit
//! orders, 2,4), `CNRS` (dB list, default per mode), `RX_HP` (a receive high-pass
//! after the channel, as `order:Hz:ripple dB` of a Chebyshev type I, for example
//! `8:330:1` for a steep CTCSS filter; none by default).
//!
//! `header_fit_ablation` adds the header fit's parts one at a time, on the same
//! received audio, and gives the CNR at which each reaches 10 % header errors:
//! `smooth` (the estimate before the fit), `plain` (the fit with the slope between
//! neighbouring carriers, no click weighting, no edge terms), `+search` (the coherent
//! timing search), `+clicks` (the click weighting) and `+edges` (the edge terms: the
//! receiver's fit), and the CNR at which each reaches 1 %. Two simpler estimates
//! for comparison: `interp`, the smoothed estimate with every header symbol's pilots
//! averaged in on the pilot carriers and the data carriers interpolated between them,
//! and `interp+s`, the same with the coherent timing search. Same environment, but `ORDERS` is not read (the receiver's order)
//! and `CNRS` defaults to a 0.25 dB grid per mode.
//!
//! `cargo test --release -p vardefm-modem header_fit_ablation -- --ignored --nocapture`

use super::*;
use crate::detect_eval::{
    env_list, env_modes, env_or, env_var, header_at, modem, on_every_core, through_channel, true_position,
};
use crate::level_eval::{crossing, trial_burst};
use std::sync::Arc;
use vardefm_dsp::filter::Chain;
use vardefm_dsp::{Estimator, FitParts};

/// Header decoded with estimator `est` from the burst at `b`.
fn header_with(m: &Modem, rx: &[f32], b: usize, est: Estimator) -> Option<Header> {
    let f = m.ofdm.demodulate_with(rx, b, m.header_symbols(), &[], est)?;
    m.decode_header(&f)?.known()
}

/// Header decoded with a leave-one-out genie estimate `est` (see the module doc).
fn header_loo(m: &Modem, rx: &[f32], b: usize, sent: &Header, est: Estimator) -> Option<Header> {
    let hs = m.header_symbols();
    let carriers = m.header_carriers(sent);
    let mut slots = Vec::new();
    for i in 0..hs {
        let known: Vec<Option<&[Complex32]>> = (0..hs).map(|j| (j != i).then_some(carriers[j].as_slice())).collect();
        let f = m.ofdm.demodulate_with(rx, b, hs, &known, est)?;
        for (y, nv) in Modem::points(&f, i).take(f.noise_var.len()) {
            Modulation::Bpsk.demap_llr(y, nv, &mut slots);
        }
    }
    m.decode_header_slots(&slots)?.known()
}

/// `order:Hz:ripple dB` of the `RX_HP` receive high-pass.
fn parse_rx_hp(v: &str) -> (usize, f32, f32) {
    let f: Vec<&str> = v.split(':').collect();
    assert_eq!(f.len(), 3, "RX_HP: {v} is not order:Hz:ripple dB");
    let order: usize = f[0].parse().expect("RX_HP: the order is not a whole number");
    let hz: f32 = f[1].parse().expect("RX_HP: the corner is not a number of Hz");
    let ripple: f32 = f[2].parse().expect("RX_HP: the ripple is not a number of dB");
    (order, hz, ripple)
}

/// What both evaluations measure on: per mode, the modem and the CNRs; with the
/// trials per CNR and the optional receive high-pass. Every setting is checked for
/// every mode up front, so that a bad value neither fails after the first mode has
/// run nor fills a table with failures.
struct Eval {
    trials: u32,
    rx_hp: Option<(usize, f32, f32)>,
    runs: Vec<(String, Arc<Modem>, Vec<f32>)>,
}

impl Eval {
    /// Reads `MODES`, `TRIALS`, `RX_HP` and `CNRS` (`default_cnrs` of each mode), and
    /// runs `check` on each mode's modem and CNRs.
    fn new(default_cnrs: fn(&str) -> &'static str, check: impl Fn(&str, &Modem, &[f32])) -> Self {
        let trials: u32 = env_or("TRIALS", 1600);
        assert!(trials > 0, "TRIALS must be at least 1");
        let rx_hp = env_var("RX_HP").map(|v| parse_rx_hp(&v));
        let runs = env_modes("narrow,wide")
            .into_iter()
            .map(|mode| {
                let m = modem(&mode);
                if let Some((order, hz, ripple)) = rx_hp {
                    let _ = Chain::chebyshev_highpass(m.ofdm.p.fs, hz, order, ripple);
                }
                let cnrs: Vec<f32> = env_list("CNRS", default_cnrs(&mode));
                for &c in &cnrs {
                    assert!(c.is_finite(), "CNRS: {c} is not a finite number of dB");
                }
                check(&mode, &m, &cnrs);
                (mode, m, cnrs)
            })
            .collect();
        Self { trials, rx_hp, runs }
    }

    /// Per mode: a table of the header error rate per CNR and per column. `fails`
    /// takes the modem, the known burst position, the sent burst and the received
    /// audio, and says per column whether the header failed. `after` gets the mode's
    /// CNRs and, per column, the rate at each.
    fn run(
        &self,
        columns: &[String],
        fails: impl Fn(&Modem, usize, &Burst, &[f32]) -> Vec<bool> + Sync,
        after: impl Fn(&[f32], &[Vec<f32>]),
    ) {
        for (mode, m, cnrs) in &self.runs {
            let truth = true_position(m, mode, 0, 1);
            let hp = self.rx_hp.map_or(String::new(), |(o, hz, r)| format!(", Chebyshev {o} {hz} Hz {r} dB high-pass"));
            println!("{mode}: header error rate, {} trials per CNR, level 0 drive{hp}", self.trials);
            println!("{:>6} {}", "CNR", columns.iter().map(|n| format!("{n:>9}")).collect::<String>());
            let mut rates = vec![Vec::new(); columns.len()];
            for &cnr in cnrs {
                let per_trial: Vec<Vec<bool>> = on_every_core(self.trials, |t| {
                    let sent = trial_burst(0, 1, t);
                    let mut rx = through_channel(m, mode, cnr, &sent, t);
                    if let Some((order, hz, ripple)) = self.rx_hp {
                        Chain::chebyshev_highpass(m.ofdm.p.fs, hz, order, ripple).process_buf(&mut rx);
                    }
                    fails(m, truth, &sent, &rx)
                });
                for (i, r) in rates.iter_mut().enumerate() {
                    r.push(per_trial.iter().filter(|f| f[i]).count() as f32 / self.trials as f32);
                }
                let row: String = rates.iter().map(|r| format!("{:>9.4}", r.last().unwrap())).collect();
                println!("{cnr:>6.2} {row}");
            }
            after(cnrs, &rates);
        }
    }
}

#[test]
#[ignore]
fn header_estimator_eval() {
    let orders: Vec<usize> = env_list("ORDERS", "2,4");
    let eval = Eval::new(
        |mode| if mode == "narrow" { "1.5,2,2.5,3,3.5,4,5,10,30" } else { "3.5,4,4.5,5,5.5,6,7,10,30" },
        |mode, m, _| {
            let pilots = m.ofdm.pilot_idx.len();
            for &order in &orders {
                assert!(order < pilots, "ORDERS: {order} needs more than the {pilots} pilots of {mode} mode");
            }
        },
    );
    let mut names = vec!["smooth".to_string(), "loo".to_string()];
    names.extend(orders.iter().map(|o| format!("loofit{o}")));
    names.extend(orders.iter().map(|o| format!("fit{o}")));
    eval.run(
        &names,
        |m, truth, sent, rx| {
            let fail = |h: Option<Header>| h != Some(sent.header);
            let mut v = vec![
                fail(header_with(m, rx, truth, Estimator::Smooth)),
                fail(header_loo(m, rx, truth, &sent.header, Estimator::Smooth)),
            ];
            v.extend(orders.iter().map(|&order| {
                fail(header_loo(m, rx, truth, &sent.header, Estimator::Fit { order, parts: FitParts::ALL }))
            }));
            v.extend(
                orders
                    .iter()
                    .map(|&order| fail(header_with(m, rx, truth, Estimator::Fit { order, parts: FitParts::ALL }))),
            );
            v
        },
        |_, _| {},
    );
}

#[test]
#[ignore]
fn header_fit_ablation() {
    let Estimator::Fit { order, .. } = Estimator::HEADER else {
        unreachable!("the receiver's header estimate is a fit")
    };
    let part = |timing_search, click_weights, edge_terms| Estimator::Fit {
        order,
        parts: FitParts { timing_search, click_weights, edge_terms },
    };
    let estimators = [
        ("smooth", Estimator::Smooth),
        ("plain", part(false, false, false)),
        ("+search", part(true, false, false)),
        ("+clicks", part(true, true, false)),
        ("+edges", Estimator::HEADER),
        ("interp", Estimator::PilotInterp { timing_search: false }),
        ("interp+s", Estimator::PilotInterp { timing_search: true }),
    ];
    let eval = Eval::new(
        |mode| {
            if mode == "narrow" {
                "1.25,1.5,1.75,2,2.25,2.5,2.75,3,3.25,3.5,3.75,4,4.25,4.5,4.75,5"
            } else {
                "3.25,3.5,3.75,4,4.25,4.5,4.75,5,5.25,5.5,5.75,6,6.25,6.5,6.75,7,7.25,7.5"
            }
        },
        |_, _, cnrs| {
            assert!(cnrs.len() >= 2, "CNRS: needs at least two values");
            assert!(cnrs.windows(2).all(|w| w[0] < w[1]), "CNRS: {cnrs:?} must rise");
        },
    );
    let names: Vec<String> = estimators.iter().map(|(n, _)| n.to_string()).collect();
    eval.run(
        &names,
        |m, truth, sent, rx| {
            estimators.iter().map(|&(_, est)| header_with(m, rx, truth, est) != Some(sent.header)).collect()
        },
        |cnrs, rates| {
            // 10 % is where `level_gate` puts the header's point; 1 % shows the tail
            // below level 0's codewords, where a burst still loses its header.
            for (target, label) in [(0.1, "10 %"), (0.01, "1 %")] {
                let points: String = rates
                    .iter()
                    .map(|r| crossing(cnrs, r, target).map_or(format!("{:>9}", "-"), |c| format!("{c:>9.2}")))
                    .collect();
                println!("{label:>6} {points}");
            }
        },
    );
}

/// The header fit's gain, in CI: 50 headers at a CNR about 0.45 dB above the fit's
/// 10 % point, where the smoothed estimate it replaced fails about half the time or
/// more. The fit fails about 2 % there; the bound is loose against noise, tight
/// against losing the gain.
#[test]
fn header_fit_decodes_where_the_smoothed_estimate_failed() {
    for (mode, cnr) in [("narrow", 2.5), ("wide", 4.5)] {
        let m = modem(mode);
        let truth = true_position(&m, mode, 0, 1);
        let trials = 50;
        let fails: Vec<[bool; 2]> = on_every_core(trials, |t| {
            let sent = trial_burst(0, 1, t);
            let rx = through_channel(&m, mode, cnr, &sent, t);
            [
                header_at(&m, &rx, truth) != Some(sent.header),
                header_with(&m, &rx, truth, Estimator::Smooth) != Some(sent.header),
            ]
        });
        let count = |i: usize| fails.iter().filter(|f| f[i]).count();
        let (fit, smooth) = (count(0), count(1));
        println!(
            "{mode} at {cnr} dB: {fit} of {trials} headers fail with the fit, {smooth} with the smoothed estimate"
        );
        assert!(fit <= 7, "{mode}: {fit} of {trials} headers fail");
        assert!(
            smooth >= 20,
            "{mode}: the smoothed estimate fails only {smooth} of {trials}: the test no longer shows the gain"
        );
    }
}
