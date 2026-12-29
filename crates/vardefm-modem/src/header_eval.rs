//! Header error rate per channel estimator, side by side on the same received audio.
//!
//! Each trial sends a one-codeword burst at level 0's drive (random header fields,
//! as in `level_eval`) through the FM channel simulator and decodes its header from
//! the known burst position with each estimator:
//! - `smooth`: preamble B alone, smoothed [1 2 1]/4 (`Ofdm::demodulate`);
//! - `fitN`: a polynomial fit of order N across carriers to preamble B and the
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
//! Below each table: the CNR at which each column crosses 10 % (where `level_gate`
//! puts the header's point) and 1 % (the tail below level 0's codewords, where a
//! burst still loses its header), or `-` where `CNRS` does not bracket it.

use super::*;
use crate::detect_eval::{
    env_list, env_modes, env_or, env_var, header_at, modem, no_channels, on_every_core, through_channel, true_position,
};
use crate::level_eval::{crossing, trial_burst};
use vardefm_dsp::filter::Chain;
use vardefm_dsp::Estimator;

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
        // One BPSK slot per data carrier.
        slots.extend_from_slice(&Modem::llrs(Modulation::Bpsk, &f, i)[..f.noise_var.len()]);
    }
    m.decode_header_slots(&slots)?.known()
}

/// The receive high-pass that `v`, an `RX_HP` of `order:Hz:ripple dB`, describes.
fn parse_rx_hp(v: &str, fs: f32) -> Chain {
    let f: Vec<&str> = v.split(':').collect();
    assert_eq!(f.len(), 3, "RX_HP: {v} is not order:Hz:ripple dB");
    let order: usize = f[0].parse().expect("RX_HP: the order is not a whole number");
    let hz: f32 = f[1].parse().expect("RX_HP: the corner is not a number of Hz");
    let ripple: f32 = f[2].parse().expect("RX_HP: the ripple is not a number of dB");
    Chain::chebyshev_highpass(fs, hz, order, ripple)
}

#[test]
#[ignore]
fn header_estimator_eval() {
    no_channels("header_estimator_eval");
    let orders: Vec<usize> = env_list("ORDERS", "2,4");
    let trials: u32 = env_or("TRIALS", 1600);
    assert!(trials > 0, "TRIALS must be at least 1");
    let rx_hp = env_var("RX_HP");
    // Every setting is checked for every mode up front, so that a bad value neither
    // fails after the first mode has run nor fills a table with failures.
    let runs: Vec<_> = env_modes("narrow,wide")
        .into_iter()
        .map(|mode| {
            let m = modem(&mode);
            let hp = rx_hp.as_ref().map(|v| parse_rx_hp(v, m.ofdm.p.fs));
            let default_cnrs = if mode == "narrow" { "1.5,2,2.5,3,3.5,4,5,10,30" } else { "3.5,4,4.5,5,5.5,6,7,10,30" };
            let cnrs: Vec<f32> = env_list("CNRS", default_cnrs);
            assert!(cnrs.iter().all(|c| c.is_finite()), "CNRS: {cnrs:?} must be finite numbers of dB");
            assert!(cnrs.windows(2).all(|w| w[0] < w[1]), "CNRS: {cnrs:?} must rise");
            let pilots = m.ofdm.pilot_idx.len();
            for &order in &orders {
                assert!(order < pilots, "ORDERS: {order} needs more than the {pilots} pilots of {mode} mode");
            }
            (mode, m, hp, cnrs)
        })
        .collect();
    // Per column: its name, whether it is a leave-one-out reference, and the estimator.
    let mut columns =
        vec![("smooth".to_string(), false, Estimator::Smooth), ("loo".to_string(), true, Estimator::Smooth)];
    columns.extend(orders.iter().map(|&order| (format!("loofit{order}"), true, Estimator::Fit { order })));
    columns.extend(orders.iter().map(|&order| (format!("fit{order}"), false, Estimator::Fit { order })));

    for (mode, m, hp, cnrs) in &runs {
        let truth = true_position(m, mode, 0, 1);
        let hp_label = rx_hp.as_ref().map_or(String::new(), |v| format!(", RX_HP={v}"));
        println!("{mode}: header error rate, {trials} trials per CNR, level 0 drive{hp_label}");
        println!("{:>6} {}", "CNR", columns.iter().map(|(name, ..)| format!("{name:>9}")).collect::<String>());
        let mut rates = vec![Vec::new(); columns.len()];
        for &cnr in cnrs {
            let per_trial: Vec<Vec<bool>> = on_every_core(trials, |t| {
                let sent = trial_burst(0, 1, t);
                let mut rx = through_channel(m, mode, cnr, &sent, t);
                if let Some(hp) = hp {
                    hp.clone().process_buf(&mut rx);
                }
                let failed = |&(_, loo, est): &(String, bool, Estimator)| {
                    let got = if loo {
                        header_loo(m, &rx, truth, &sent.header, est)
                    } else {
                        header_with(m, &rx, truth, est)
                    };
                    got != Some(sent.header)
                };
                columns.iter().map(failed).collect()
            });
            for (i, r) in rates.iter_mut().enumerate() {
                r.push(per_trial.iter().filter(|f| f[i]).count() as f32 / trials as f32);
            }
            let row: String = rates.iter().map(|r| format!("{:>9.4}", r.last().unwrap())).collect();
            println!("{cnr:>6.2} {row}");
        }
        for (target, label) in [(0.1, "10 %"), (0.01, "1 %")] {
            let points: String = rates
                .iter()
                .map(|r| crossing(cnrs, r, target).map_or(format!("{:>9}", "-"), |c| format!("{c:>9.2}")))
                .collect();
            println!("{label:>6} {points}");
        }
    }
}

/// The header fit's gain, in CI: 50 headers at a CNR about 0.45 dB above the fit's
/// 10 % point, where the smoothed estimate fails about half the time or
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
