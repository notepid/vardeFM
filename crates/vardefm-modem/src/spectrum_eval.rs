//! Occupied bandwidth and adjacent-channel power of real bursts on the air, per
//! mode, channel and level: whether a mode fits a 12.5 kHz channel, and how much
//! of it lies outside a 25 kHz one.
//!
//! Each level is measured on its own bursts at its own drive (`Modem::tx_rms`),
//! leader and preambles included, through the channel's transmitter
//! (`vardefm_sim::modulate`): audio filter, pre-emphasis, deviation limiter and
//! FM modulator. The spectrum is a Welch estimate over the carrier only. Reported:
//! - `obw99`: the 99 % occupied bandwidth (ITU-R SM.328), and its edges;
//! - `out6k25` / `out12k5`: the power further than 6.25 kHz / 12.5 kHz from the
//!   carrier, which a 12.5 kHz / 25 kHz channel does not hold, dBc;
//! - `acp12k5`: adjacent-channel power for 12.5 kHz spacing, the worse side, in
//!   `ACP_BW_12K5_HZ` centred 12.5 kHz away, dBc. It is a rectangular band sum
//!   of the spectrum of real bursts, not the standard's measuring-receiver filter
//!   and test tone, so read it against the -60 dBc limit to a few dB, not finer.
//!   The 25 kHz adjacent channel (17 to 33 kHz away) lies beyond what the
//!   simulator's complex baseband holds at 48 kHz, so for 25 kHz spacing only
//!   `out12k5` is given; a transmitter run at a higher sample rate could give it;
//! - `far`: the power further than `FAR_HZ` from the carrier, which shows whether
//!   the complex baseband holds the signal; it must stay far below every figure
//!   above.
//!
//! The measurement itself is checked in `vardefm_sim::spectrum` on signals of known
//! width, one of them too wide for 12.5 kHz.
//!
//! `cargo test --release -p vardefm-modem occupied_bandwidth -- --ignored --nocapture`
//!
//! Environment: `MODES` (narrow,wide), `CHANNELS` (channel specs as in
//! `FmChannelConfig::parse_channel`; unset, each mode on its own channel), `LEVELS`
//! (0,..,6), `BURSTS` per level (8).

use super::*;
use crate::detect_eval::{
    burst, channels_for, env_channels, env_list, env_modes, env_or, mode_on, modem, payload_seed,
};
use vardefm_sim::spectrum::Spectrum;
use vardefm_sim::FmChannelConfig;

/// FFT length of the Welch estimate: about 12 Hz bins at 48 kHz.
const NFFT: usize = 4096;
/// Adjacent-channel measurement bandwidth for 12.5 kHz spacing, Hz (ETSI EN 300 086).
const ACP_BW_12K5_HZ: f32 = 8_500.0;
/// The aliasing check: power beyond this offset, Hz.
const FAR_HZ: f32 = 20_000.0;
/// `far` must lie at least this far below each figure it could inflate, dB.
const FAR_MARGIN_DB: f64 = 10.0;
/// ... unless that figure is itself below this, where it no longer matters, dBc.
const FAR_IRRELEVANT_DBC: f64 = -100.0;
/// What `occupied_bandwidth` measured, for `presets_fit_or_spill_as_measured`:
/// the 99 % occupied bandwidth of `narrow` on the mic path, Hz, and the
/// adjacent-channel power for 12.5 kHz spacing of `narrow` on the mic path at the
/// robust and at the fastest levels, of `narrow` on the data port at 2.5 kHz, and
/// of `wide` on its own channel, dBc.
const OBW_NARROW_HZ: f64 = 7_200.0;
const ACP_MIC_ROBUST_DBC: f64 = -58.3;
const ACP_MIC_FAST_DBC: f64 = -62.1;
const ACP_DATA_DBC: f64 = -74.8;
const ACP_WIDE_DBC: f64 = -34.4;
/// The lowest level `vardefm_sim::spectrum` checks its estimate at, dBc
/// (`weak_tone_reads_at_its_level`).
const CHECKED_FLOOR_DBC: f64 = -80.0;
/// Codewords per burst at most, to keep the run short.
const CODEWORDS: usize = 8;

fn dbc(fraction: f64) -> f64 {
    10.0 * fraction.max(1e-15).log10()
}

/// The spectrum of `bursts` bursts at `level` through the transmitter of `channel`.
fn spectrum(m: &Modem, channel: &FmChannelConfig, level: u8, bursts: u32) -> Spectrum {
    let ncw = m.max_ncw(level).min(CODEWORDS);
    let rfs: Vec<_> =
        (0..bursts).map(|t| vardefm_sim::modulate(channel, &m.modulate(&burst(level, ncw, payload_seed(t))))).collect();
    Spectrum::welch(rfs.iter().map(|rf| &rf.samples[rf.carrier.clone()]), channel.fs, NFFT)
}

/// The worse of the two adjacent channels `spacing` Hz away, measured in `bw` Hz, dBc.
fn acp(s: &Spectrum, spacing: f32, bw: f32) -> f64 {
    let side = |c: f32| s.fraction_in(c - bw / 2.0, c + bw / 2.0);
    dbc(side(-spacing).max(side(spacing)))
}

#[test]
#[ignore]
fn occupied_bandwidth() {
    let modes = env_modes("narrow,wide");
    let channels = env_channels();
    let levels: Vec<u8> = env_list("LEVELS", "0,1,2,3,4,5,6");
    assert!(levels.iter().all(|&l| (l as usize) < LEVELS.len()), "LEVELS: 0 to {}", LEVELS.len() - 1);
    let bursts = env_or("BURSTS", 8u32);
    assert!(bursts > 0, "BURSTS must be at least 1");
    println!(
        "{:<36} {:>2} {:>5} {:>7} {:>16} {:>8} {:>8} {:>8} {:>8}",
        "mode on channel", "L", "drive", "obw99", "edges", "out6k25", "acp12k5", "out12k5", "far"
    );
    for mode in &modes {
        let m = modem(mode);
        for (name, channel) in &channels_for(mode, &channels) {
            let label = mode_on(mode, name.as_deref());
            assert!(FAR_HZ < channel.fs / 2.0, "{label}: fs {} Hz does not reach {FAR_HZ} Hz", channel.fs);
            for &level in &levels {
                let s = spectrum(&m, channel, level, bursts);
                let (lo, hi) = s.occupied(0.99);
                let (acp12k5, out12k5) = (acp(&s, 12_500.0, ACP_BW_12K5_HZ), dbc(s.fraction_outside(12_500.0)));
                let far = dbc(s.fraction_outside(FAR_HZ));
                for (what, x) in [("acp12k5", acp12k5), ("out12k5", out12k5)] {
                    assert!(
                        far <= x - FAR_MARGIN_DB || x < FAR_IRRELEVANT_DBC,
                        "{label} L{level}: power beyond {FAR_HZ} Hz ({far:.1} dBc) is too near {what} ({x:.1} dBc)"
                    );
                }
                println!(
                    "{:<36} {level:>2} {:>5.2} {:>7.0} {:>16} {:>8.1} {:>8.1} {:>8.1} {:>8.1}",
                    label,
                    m.tx_rms(level),
                    hi - lo,
                    format!("{lo:.0}..{hi:.0}"),
                    dbc(s.fraction_outside(6_250.0)),
                    acp12k5,
                    out12k5,
                    far,
                );
            }
        }
    }
    println!("{bursts} bursts of up to {CODEWORDS} codewords per level, Welch {NFFT} points");
    println!("figures below {CHECKED_FLOOR_DBC} dBc are below what the estimate is checked to");
}

/// The spectrum figures behind docs/RADIO.md in CI, not only in the ignored
/// runs, each within `tol` dB of what `occupied_bandwidth` measured: `narrow` on
/// the mic path is about 7 kHz wide and sits at about the -60 dBc
/// adjacent-channel limit, missing it by about 2 dB at the robust levels and
/// clearing it by about 2 dB at the fastest; on the data port at 2.5 kHz it
/// clears the limit by about 15 dB;
/// and `wide` on its own channel spills far over it. By 99 % occupied bandwidth
/// `wide` is only about 11 kHz, so the spill is the check that tells it does not
/// fit 12.5 kHz.
#[test]
fn presets_fit_or_spill_as_measured() {
    let near = |what: &str, got: f64, want: f64, tol: f64| {
        assert!((got - want).abs() < tol, "{what}: {got:.1}, expected {want} within {tol}");
    };
    let (narrow, wide) = (modem("narrow"), modem("wide"));
    let acp_of = |m: &Modem, spec: &str, level: u8| {
        acp(&spectrum(m, &FmChannelConfig::parse_channel(spec).unwrap(), level, 1), 12_500.0, ACP_BW_12K5_HZ)
    };
    let s = spectrum(&narrow, &FmChannelConfig::parse_channel("mic-12k5").unwrap(), 0, 1);
    let (lo, hi) = s.occupied(0.99);
    near("narrow on mic-12k5 L0: obw99, Hz", (hi - lo) as f64, OBW_NARROW_HZ, 400.0);
    near("narrow on mic-12k5 L0: ACP, dBc", acp_of(&narrow, "mic-12k5", 0), ACP_MIC_ROBUST_DBC, 2.0);
    near("narrow on mic-12k5 L5: ACP, dBc", acp_of(&narrow, "mic-12k5", 5), ACP_MIC_FAST_DBC, 2.0);
    near("narrow on data-12k5:dev=2500 L0: ACP, dBc", acp_of(&narrow, "data-12k5:dev=2500", 0), ACP_DATA_DBC, 3.0);
    near("wide on data-25k L0: ACP, dBc", acp_of(&wide, "data-25k", 0), ACP_WIDE_DBC, 3.0);
}
