//! Real-valued (audio) OFDM modulator and demodulator.
//!
//! Frame layout: `[preamble A][preamble B][data symbol 0] ... [data symbol n-1]`
//! - Preamble A uses only even FFT bins, so its time signal repeats every nfft/2
//!   samples. By default the receiver finds it with a Schmidl-Cox autocorrelation;
//!   a matched filter for preambles A and B is the alternative ([`Detector`]).
//! - Preamble B is a known BPSK symbol on every carrier. It gives exact timing
//!   (cross-correlation) and the initial channel estimate.
//! - Data symbols carry scattered pilots used to track gain, phase and timing drift
//!   (sound-card clocks differ by tens of ppm).

use crate::filter::Chain;
use crate::fit::poly_fit;
use crate::params::OfdmParams;
use crate::prng::Prng;
use num_complex::Complex32;
use rustfft::{Fft, FftPlanner};
use std::f32::consts::SQRT_2;
use std::sync::{Arc, OnceLock};

const PILOT_TABLE_LEN: usize = 32;
const DETECT_THRESHOLD: f64 = 0.3;
/// Pilots are averaged over this many symbols either side.
const TRACK_HALF_WINDOW: usize = 4;
const MIN_PREAMBLE_CORR: f32 = 0.3;
/// Frames shorter than this are not searched for clock drift: a header alone (8 or 10
/// symbols) drifts little, and at its low SNR the estimate would be too noisy. The
/// shortest payload frame, one 64QAM codeword in wide mode, has 16. The modem's tests
/// check that every header is shorter and every frame with payload is not; it is public
/// for them, not a stable API.
#[doc(hidden)]
pub const DRIFT_MIN_SYMBOLS: usize = 12;
/// Largest clock error searched for, ppm.
const DRIFT_MAX_PPM: f32 = 300.0;
/// Ternary-search steps after the grid (each keeps 2/3 of the interval).
const DRIFT_REFINE_STEPS: usize = 20;
/// Preamble B is looked for this many cyclic prefixes either side of where the
/// Schmidl-Cox plateau puts it.
///
/// The plateau is found on the detection band's filtered audio
/// ([`OfdmParams::detect_band_hz`]), and its middle moves with the filters' delay and
/// with the audio's tilt: on a noiseless channel it puts preamble B from 0.8 prefixes
/// early (wide, sender tilted 6 dB/octave up) to 1.6 late (wide, sender tilted
/// 6 dB/octave down), and noise spreads that further. Within one prefix, the two wide
/// links whose audio tilts down (de-emphasis on receive only, a sender tilted
/// 6 dB/octave down) were not found without noise.
///
/// `preamble_b_search_eval` in `vardefm-modem` measures what this and
/// [`MIN_FAR_PREAMBLE_CORR`] rest on.
const FINE_TIMING_SPAN_NCP: usize = 3;
/// What preamble B's correlation must reach more than one cyclic prefix from where the
/// plateau puts it. Twice as many places are tried out there as within one prefix, and
/// a plateau that is not a frame's (noise, the gap after a frame) more often has one
/// that reaches [`MIN_PREAMBLE_CORR`]: such a pick then hides the frame that follows.
///
/// It sits between two things measured in the simulator: the most a place that is not
/// preamble B reached at such a plateau (0.41), and what preamble B itself reaches out
/// there near the sensitivity knee, where noise lowers it (below this in at most 5.5%
/// of the bursts on the worst link).
///
/// At a frame, the shoulder of preamble B's own peak passes this out there when the
/// peak is just within one prefix, so a place out there must also beat the best within
/// one prefix.
const MIN_FAR_PREAMBLE_CORR: f32 = 0.45;
/// A symbol whose pilot noise exceeds this many times the typical level gets its own
/// noise scale. Normal symbols almost never get there (the per-symbol estimate averages
/// 18-24 real noise samples).
const SCALE_THRESHOLD: f32 = 2.0;
/// Normalized correlation with preambles A and B that marks a burst for the matched
/// filter. Noise peaks at about 0.3 in `detector_eval`; the modem's own data symbols
/// come closest, and a crossing there costs one header that fails its CRC. A shorter
/// template correlates more strongly with noise, so a new mode must pass
/// `matched_filter_stays_below_threshold_on_unseen_noise`.
pub const MF_THRESHOLD: f32 = 0.4;
/// Order of the header's channel fit. Orders 2 to 6 differ by under 0.1 dB in the
/// channel simulator, whose audio filters are 4th-order. A steep CTCSS high-pass
/// just below the band (8th-order Chebyshev at 330 Hz in narrow mode) bends the
/// channel on the lowest carriers faster than any of these orders follow.
const HEADER_FIT_ORDER: usize = 4;
/// TX low-pass cutoff relative to the top carrier frequency.
const TX_LOWPASS_FACTOR: f32 = 1.15;
/// Clip-and-filter passes before the final clamp.
const CLIP_FILTER_PASSES: usize = 2;

/// How [`Ofdm::detect`] finds a burst.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Detector {
    /// Schmidl-Cox autocorrelation of preamble A, confirmed by preamble B.
    #[default]
    SchmidlCox,
    /// Normalized cross-correlation with the known waveform of preambles A and B.
    MatchedFilter,
}

impl Detector {
    pub const ALL: [Detector; 2] = [Self::SchmidlCox, Self::MatchedFilter];

    pub fn name(self) -> &'static str {
        match self {
            Self::SchmidlCox => "sc",
            Self::MatchedFilter => "mf",
        }
    }
}

impl std::fmt::Display for Detector {
    fn fmt(&self, f: &mut std::fmt::Formatter) -> std::fmt::Result {
        f.write_str(self.name())
    }
}

impl std::str::FromStr for Detector {
    type Err = String;

    /// A detector by its [`Detector::name`].
    fn from_str(s: &str) -> Result<Self, String> {
        Self::ALL.into_iter().find(|d| d.name() == s).ok_or_else(|| {
            let names: Vec<&str> = Self::ALL.iter().map(|d| d.name()).collect();
            format!("unknown detector {s:?} (one of {})", names.join(", "))
        })
    }
}

/// What a search from `from` found, and where the next one must start.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Detection {
    /// Where the body of preamble B starts, if a frame was found.
    pub at: Option<usize>,
    /// Where a caller searches on from: after a found frame whose header fails, or
    /// once more audio has arrived. The matched filter has computed every window
    /// before it. Schmidl-Cox resumes at its detection, which can lie past the end of
    /// the plateau it scanned. `from <= resume <= max(from, rx.len())`, with
    /// `resume == from` when `from` is at or past the end, and `resume > from` when a
    /// frame was found. A caller that drops old audio keeps [`Ofdm::detect_history`]
    /// samples before `resume`: the next search warms its filters on them, and on cold
    /// filters a CTCSS tone rings at the search's start.
    pub resume: usize,
}

/// Matched filter for preambles A and B, evaluated by FFT (overlap-save).
struct MatchedFilter {
    /// Template length: preambles A and B with their cyclic prefixes.
    len: usize,
    /// Where the body of preamble B starts, from the start of the template.
    b_body: usize,
    /// Square root of the template energy.
    norm: f32,
    fft: Arc<dyn Fft<f32>>,
    ifft: Arc<dyn Fft<f32>>,
    /// Conjugate spectrum of the zero-padded template, scaled by 1/FFT size.
    spec: Vec<Complex32>,
}

impl MatchedFilter {
    /// `pre_a` and `pre_b` are whole symbols as sent: cyclic prefix, then an nfft-sample
    /// body.
    fn new(pre_a: Vec<f32>, pre_b: Vec<f32>, nfft: usize) -> Self {
        let b_body = pre_a.len() + pre_b.len() - nfft;
        let tpl = [pre_a, pre_b].concat();
        let len = tpl.len();
        // At least twice the template, so each block yields more outputs than it costs.
        let n = (2 * len).next_power_of_two();
        let mut planner = FftPlanner::new();
        let fft = planner.plan_fft_forward(n);
        let ifft = planner.plan_fft_inverse(n);
        let norm = tpl.iter().map(|x| x * x).sum::<f32>().sqrt();
        let mut spec: Vec<Complex32> = tpl.into_iter().map(|v| Complex32::new(v, 0.0)).collect();
        spec.resize(n, Complex32::new(0.0, 0.0));
        fft.process(&mut spec);
        spec.iter_mut().for_each(|c| *c = c.conj() / n as f32);
        Self { len, b_body, norm, fft, ifft, spec }
    }
}

/// One OFDM symbol (cyclic prefix + body) from carrier values, with the TX tilt `gains`.
fn symbol_time(p: &OfdmParams, gains: &[f32], ifft: &dyn Fft<f32>, carriers: &[Complex32]) -> Vec<f32> {
    let n = p.nfft;
    let mut x = vec![Complex32::new(0.0, 0.0); n];
    for (k, &v) in carriers.iter().enumerate() {
        let bin = p.first_bin + k;
        let v = v * gains[k];
        x[bin] = v;
        x[n - bin] = v.conj();
    }
    ifft.process(&mut x);
    let scale = 1.0 / (n as f32).sqrt();
    let body: Vec<f32> = x.iter().map(|c| c.re * scale).collect();
    let mut out = Vec::with_capacity(p.symbol_len());
    out.extend_from_slice(&body[n - p.ncp..]);
    out.extend_from_slice(&body);
    out
}

pub struct Ofdm {
    pub p: OfdmParams,
    /// Burst detector used by [`Ofdm::detect`].
    detector: Detector,
    /// Built on first use, so a modem detecting with Schmidl-Cox never plans its FFTs.
    mf: OnceLock<MatchedFilter>,
    fft: Arc<dyn Fft<f32>>,
    ifft: Arc<dyn Fft<f32>>,
    /// Carrier indices (0..num_carriers) that hold pilots.
    pub pilot_idx: Vec<usize>,
    /// Carrier indices that hold data.
    pub data_idx: Vec<usize>,
    pilot_table: Vec<Vec<f32>>,
    gains: Vec<f32>,
    pre_a: Vec<Complex32>,
    pre_b: Vec<Complex32>,
    /// [`pre_b_template`] of preamble B's body at the mode's high-pass corner.
    pre_b_hp: Vec<f32>,
    /// Estimate the clock drift over each frame and take its phase ramp off the pilots
    /// before they are averaged (see [`drift_rate`]). Off, the box average alone
    /// follows the drift. Public so that evaluations can compare the two, not a stable
    /// API.
    #[doc(hidden)]
    pub remove_drift: bool,
}

/// A demodulated frame.
pub struct Frame {
    /// Equalized data-carrier symbols, one Vec per OFDM symbol.
    pub symbols: Vec<Vec<Complex32>>,
    /// Estimated noise variance after equalization, per data carrier.
    pub noise_var: Vec<f32>,
    /// Noise scale per OFDM symbol (at least 1). The noise variance of symbol `i`,
    /// data carrier `j` is `noise_var[j] * symbol_noise_scale[i]`; it is large for a
    /// symbol hit by an FM click, a squelch pop or a short fade.
    pub symbol_noise_scale: Vec<f32>,
    /// Average SNR per symbol (Es/N0) in dB.
    pub snr_db: f32,
    /// Sample index just past the end of the last data symbol, where the timing estimate
    /// puts it. The last FFT window ends ncp/2 earlier.
    pub end: usize,
}

/// What detection found around one Schmidl-Cox plateau: where the plateau put the start
/// of preamble B's body, and the best correlation with preamble B (and where) within
/// one cyclic prefix of that and further off.
#[doc(hidden)]
#[derive(Clone, Copy, Debug)]
pub struct PlateauPeaks {
    pub expected: usize,
    pub near: (f32, usize),
    pub far: (f32, usize),
}

impl PlateauPeaks {
    /// How many cyclic prefixes either side of `expected` were searched.
    pub const SPAN_NCP: usize = FINE_TIMING_SPAN_NCP;
    /// What the far place's correlation must reach to be taken.
    pub const MIN_FAR_CORR: f32 = MIN_FAR_PREAMBLE_CORR;

    /// The higher of the two correlations.
    pub fn best_corr(&self) -> f32 {
        self.near.0.max(self.far.0)
    }

    /// The same, with every position moved `by` samples on.
    fn shifted(self, by: usize) -> Self {
        Self { expected: self.expected + by, near: (self.near.0, self.near.1 + by), far: (self.far.0, self.far.1 + by) }
    }

    /// The start of preamble B's body, if either place correlates well enough: the one
    /// within a cyclic prefix if it reaches `MIN_PREAMBLE_CORR`, or the one further off
    /// if it is higher and reaches `MIN_FAR_PREAMBLE_CORR`.
    pub fn confirmed(&self) -> Option<usize> {
        if self.far.0 >= MIN_FAR_PREAMBLE_CORR && self.far.0 > self.near.0 {
            Some(self.far.1)
        } else {
            (self.near.0 >= MIN_PREAMBLE_CORR).then_some(self.near.1)
        }
    }
}

impl Ofdm {
    /// Panics if the cyclic prefix is longer than 4/11 (0.36) of the FFT length, or
    /// with too few pilots for the header's channel fit: its order or fewer.
    pub fn new(p: OfdmParams) -> Self {
        // Detection waits for `nfft + 2 symbol_len()` samples past a plateau's end. The
        // plateau puts preamble B at most `nfft + 1.75 ncp` past it (the shortest
        // plateau that counts, `ncp / 4`, at the very start of the search, where its
        // middle is not moved back by half a prefix: otherwise 1.5), and the search
        // for it reads `FINE_TIMING_SPAN_NCP * ncp + nfft` further. With a longer
        // prefix the late end of that search would depend on how much audio has
        // arrived.
        assert!(
            (4 * FINE_TIMING_SPAN_NCP - 1) * p.ncp <= 4 * p.nfft,
            "ncp {} with nfft {}: the cyclic prefix is too long for the preamble B search",
            p.ncp,
            p.nfft
        );
        let mut planner = FftPlanner::new();
        let fft = planner.plan_fft_forward(p.nfft);
        let ifft = planner.plan_fft_inverse(p.nfft);
        let nc = p.num_carriers;

        let (pilot_idx, data_idx): (Vec<usize>, Vec<usize>) =
            (0..nc).partition(|&k| k % p.pilot_spacing == 0 || k == nc - 1);
        assert!(
            pilot_idx.len() > HEADER_FIT_ORDER,
            "{nc} carriers with pilot spacing {} have {} pilots: the header's channel fit needs more than {HEADER_FIT_ORDER}",
            p.pilot_spacing,
            pilot_idx.len()
        );

        let mut rng = Prng::new(0x5eed_0001);
        let pilot_table = (0..PILOT_TABLE_LEN).map(|_| pilot_idx.iter().map(|_| rng.bpsk()).collect()).collect();

        let f0 = p.carrier_freq(0);
        let gains: Vec<f32> = (0..nc)
            .map(|k| {
                let octaves = (p.carrier_freq(k) / f0).log2();
                10f32.powf(p.tilt_db_per_octave * octaves / 20.0)
            })
            .collect();

        let mut rng = Prng::new(0x5eed_00a1);
        let pre_a: Vec<Complex32> = (0..nc)
            .map(|k| {
                let v = rng.bpsk();
                if (p.first_bin + k).is_multiple_of(2) {
                    Complex32::new(SQRT_2 * v, 0.0)
                } else {
                    Complex32::new(0.0, 0.0)
                }
            })
            .collect();
        let mut rng = Prng::new(0x5eed_00b2);
        let pre_b: Vec<Complex32> = (0..nc).map(|_| Complex32::new(rng.bpsk(), 0.0)).collect();

        let sym_b = symbol_time(&p, &gains, ifft.as_ref(), &pre_b);
        // Time-domain body (no cyclic prefix) of preamble B, unit energy.
        let mut pre_b_body = sym_b[p.ncp..].to_vec();
        let e = pre_b_body.iter().map(|x| x * x).sum::<f32>().sqrt();
        pre_b_body.iter_mut().for_each(|x| *x /= e);
        let pre_b_hp = pre_b_template(&pre_b_body, p.fs, p.detect_band_hz.0);
        Self {
            p,
            detector: Detector::default(),
            mf: OnceLock::new(),
            fft,
            ifft,
            pilot_idx,
            data_idx,
            pilot_table,
            gains,
            pre_a,
            pre_b,
            pre_b_hp,
            remove_drift: true,
        }
    }

    /// This modem with [`Ofdm::detect`] finding bursts with `detector`.
    pub fn with_detector(mut self, detector: Detector) -> Self {
        self.detector = detector;
        self
    }

    /// The detector [`Ofdm::detect`] uses.
    pub fn detector(&self) -> Detector {
        self.detector
    }

    /// The matched filter for preambles A and B, high-passed like the audio. The same
    /// filter on both sides adds its symmetric autocorrelation, so the peak stays put.
    fn mf(&self) -> &MatchedFilter {
        self.mf.get_or_init(|| {
            let mut hp = Chain::highpass8(self.p.fs, self.p.detect_band_hz.0);
            let (mut pre_a, mut pre_b) = (self.symbol_time(&self.pre_a), self.symbol_time(&self.pre_b));
            hp.process_buf(&mut pre_a);
            hp.process_buf(&mut pre_b);
            MatchedFilter::new(pre_a, pre_b, self.p.nfft)
        })
    }

    /// Leader symbols sent for a leader of at least `leader_s` seconds.
    pub fn leader_symbols(&self, leader_s: f32) -> usize {
        (leader_s / self.p.symbol_duration()).ceil() as usize
    }

    pub fn data_carriers(&self) -> usize {
        self.data_idx.len()
    }

    /// Phase each pilot turns per sample of timing shift, rad.
    fn pilot_omega(&self) -> Vec<f32> {
        let n = self.p.nfft as f32;
        self.pilot_idx.iter().map(|&k| 2.0 * std::f32::consts::PI * (self.p.first_bin + k) as f32 / n).collect()
    }

    /// Length in samples of a frame with `nsym` data symbols.
    pub fn frame_len(&self, nsym: usize) -> usize {
        (nsym + 2) * self.p.symbol_len()
    }

    fn pilot_value(&self, sym: usize, n: usize) -> f32 {
        self.pilot_table[sym % PILOT_TABLE_LEN][n]
    }

    /// One OFDM symbol (cyclic prefix + body) from carrier values.
    fn symbol_time(&self, carriers: &[Complex32]) -> Vec<f32> {
        symbol_time(&self.p, &self.gains, self.ifft.as_ref(), carriers)
    }

    /// Build a frame. Each entry of `data` holds `data_carriers()` symbols.
    pub fn modulate(&self, data: &[Vec<Complex32>]) -> Vec<f32> {
        self.modulate_with_leader(data, 0.0)
    }

    /// Build a frame preceded by at least `leader_s` seconds of filler symbols, at the
    /// mode's reference level `p.tx_rms`.
    /// The leader covers the radio's key-up time (PTT to carrier up and squelch open)
    /// and lets the receiver's audio levels settle. The filler is random QPSK, so it
    /// cannot be mistaken for preamble A.
    pub fn modulate_with_leader(&self, data: &[Vec<Complex32>], leader_s: f32) -> Vec<f32> {
        self.modulate_with_leader_rms(data, leader_s, self.p.tx_rms)
    }

    /// Like [`Ofdm::modulate_with_leader`], at RMS level `rms` (1.0 = full scale).
    ///
    /// The frame is scaled to `rms` before clipping, so the level is exact unless peaks
    /// are clipped. Clipping splatters far outside the carriers, and in wide mode the
    /// audio goes straight to the radio's VCO, so the output is shaped:
    /// 1. A low-pass just above the top carrier removes the sidelobes of the symbol edges.
    /// 2. Clip and filter: what clipping at full scale would remove is low-passed and
    ///    subtracted. The correction is filtered forwards and backwards (zero phase), so it
    ///    stays aligned with the peaks it cuts; each pass leaves less overshoot.
    /// 3. A final clamp to ±1.0 catches what overshoot is left.
    ///
    /// The low-pass is linear and time-invariant and the corrections only touch peaks, so
    /// preamble A stays periodic enough for detection.
    pub fn modulate_with_leader_rms(&self, data: &[Vec<Complex32>], leader_s: f32, rms: f32) -> Vec<f32> {
        let mut out = self.frame_samples(data, leader_s);
        let now = (out.iter().map(|x| x * x).sum::<f32>() / out.len() as f32).sqrt();
        let g = rms / now.max(1e-12);
        out.iter_mut().for_each(|x| *x *= g);
        let lowpass = || Chain::lowpass4(self.p.fs, self.tx_lowpass_hz());
        lowpass().process_buf(&mut out);
        for _ in 0..CLIP_FILTER_PASSES {
            let mut e: Vec<f32> = out.iter().map(|x| x.clamp(-1.0, 1.0) - x).collect();
            if e.iter().all(|&v| v == 0.0) {
                break;
            }
            lowpass().process_buf(&mut e);
            e.reverse();
            lowpass().process_buf(&mut e);
            e.reverse();
            out.iter_mut().zip(&e).for_each(|(x, e)| *x += e);
        }
        out.iter_mut().for_each(|x| *x = x.clamp(-1.0, 1.0));
        out
    }

    /// Unscaled samples of a frame with its leader.
    fn frame_samples(&self, data: &[Vec<Complex32>], leader_s: f32) -> Vec<f32> {
        let nc = self.p.num_carriers;
        let n_leader = self.leader_symbols(leader_s);
        let mut out = Vec::with_capacity(self.frame_len(data.len()) + n_leader * self.p.symbol_len());
        let mut rng = Prng::new(0x5eed_00c3);
        for _ in 0..n_leader {
            let c: Vec<Complex32> = (0..nc).map(|_| Complex32::new(rng.bpsk(), rng.bpsk()) * (1.0 / SQRT_2)).collect();
            out.extend(self.symbol_time(&c));
        }
        out.extend(self.symbol_time(&self.pre_a));
        out.extend(self.symbol_time(&self.pre_b));
        for (i, d) in data.iter().enumerate() {
            assert_eq!(d.len(), self.data_idx.len(), "wrong number of data symbols");
            let mut c = vec![Complex32::new(0.0, 0.0); nc];
            for (j, &k) in self.data_idx.iter().enumerate() {
                c[k] = d[j];
            }
            for (n, &k) in self.pilot_idx.iter().enumerate() {
                c[k] = Complex32::new(self.pilot_value(i, n), 0.0);
            }
            out.extend(self.symbol_time(&c));
        }
        out
    }

    /// Cutoff of the TX splatter filter.
    pub fn tx_lowpass_hz(&self) -> f32 {
        self.p.carrier_freq(self.p.num_carriers - 1) * TX_LOWPASS_FACTOR
    }

    /// FFT of the window starting at `pos`, returning only the carrier bins.
    fn carriers_at(&self, rx: &[f32], pos: isize) -> Option<Vec<Complex32>> {
        let n = self.p.nfft;
        if pos < 0 || pos as usize + n > rx.len() {
            return None;
        }
        let pos = pos as usize;
        let mut x: Vec<Complex32> = rx[pos..pos + n].iter().map(|&v| Complex32::new(v, 0.0)).collect();
        self.fft.process(&mut x);
        let scale = 1.0 / (n as f32).sqrt();
        Some((0..self.p.num_carriers).map(|k| x[self.p.first_bin + k] * scale).collect())
    }

    /// Search `rx` from `from` for a frame with the modem's detector. See [`Detection`].
    pub fn detect(&self, rx: &[f32], from: usize) -> Detection {
        self.detect_with(self.detector, rx, from)
    }

    /// Like [`Ofdm::detect`], with the given detector.
    pub fn detect_with(&self, detector: Detector, rx: &[f32], from: usize) -> Detection {
        if from >= rx.len() {
            return Detection { at: None, resume: from };
        }
        let found = match detector {
            Detector::SchmidlCox => {
                let at = self.detect_sc(rx, from);
                // Nothing found: search again over the end that could hold a preamble
                // still arriving, preambles A and B and margin for the fine timing
                // around them. (Not the filter warm-up, `detect_history`, which the
                // search reads before its start by itself.)
                let rescan = 3 * self.p.symbol_len() + 2 * self.p.nfft;
                Detection { at, resume: at.unwrap_or(from.max(rx.len().saturating_sub(rescan))) }
            }
            Detector::MatchedFilter => self.detect_mf(rx, from),
        };
        // Checked in every build: a caller that searches on from `resume` after a
        // detection would loop forever if it did not move on, so fail instead.
        assert!(found.resume >= from && found.resume <= rx.len(), "{detector}: {found:?} from {from}");
        assert!(found.at.is_none() || found.resume > from, "{detector}: {found:?} from {from}");
        found
    }

    /// The FM audio channel has no frequency offset, so the known waveform correlates
    /// coherently. Unlike Schmidl-Cox this never multiplies noise by noise, so it keeps
    /// working at a lower signal-to-noise ratio.
    ///
    /// The first position above `MF_THRESHOLD` opens a search window one symbol long
    /// (preamble A repeats every nfft/2 samples, so a side peak can cross first); the
    /// largest correlation in it is the frame, and the search resumes just past the
    /// window. If the window does not fit in `rx`, nothing is found and the search
    /// resumes where the window opened, so that a streaming caller tries again with
    /// more audio.
    ///
    /// The correlation is computed in FFT blocks that start at `from`, so a later call
    /// with another `from` rounds it differently. That can only matter for a value
    /// within float rounding of `MF_THRESHOLD`, or for two peaks in the window within
    /// float rounding of each other, where the other one may win.
    ///
    /// Samples are clamped to [`MAX_SAMPLE`](crate::MAX_SAMPLE), so none can overflow
    /// the FFT.
    fn detect_mf(&self, rx: &[f32], from: usize) -> Detection {
        let l = self.p.symbol_len();
        let mut peak: Option<(usize, f32, usize)> = None;
        let mut found = None;
        // The first window start not yet computed.
        let mut next = 0;
        self.mf_scan(rx, from, |d, v| {
            next = d + 1;
            if let Some((first, best, at)) = &mut peak {
                if v > *best {
                    (*best, *at) = (v, d);
                }
                if d - *first >= l {
                    found = Some(from + *at + self.mf().b_body);
                    return false;
                }
            } else if v > MF_THRESHOLD {
                peak = Some((d, v, d));
            }
            true
        });
        let resume = match (found, peak) {
            (None, Some((first, _, _))) => first,
            _ => next,
        };
        Detection { at: found, resume: from + resume }
    }

    /// The largest matched-filter correlation anywhere in `rx`, 0 to 1. On audio
    /// without a burst, its distance below `MF_THRESHOLD` is the detector's margin
    /// against false detections.
    pub fn mf_peak(&self, rx: &[f32]) -> f32 {
        let mut peak = 0f32;
        self.mf_scan(rx, 0, |_, v| {
            peak = peak.max(v);
            true
        });
        peak
    }

    /// The normalized correlation of the preamble template with the high-passed `rx` at
    /// every window start `from + d`, in order, passed to `visit(d, value)` until it
    /// returns false.
    fn mf_scan(&self, rx: &[f32], from: usize, mut visit: impl FnMut(usize, f32) -> bool) {
        let mf = self.mf();
        let t = mf.len;
        let n = mf.spec.len();
        let hop = n - t + 1;
        let Some(count) = rx.len().checked_sub(from).and_then(|r| (r + 1).checked_sub(t)) else {
            return;
        };
        // Not `sanitize` alone: an infinity clamped would ring through the filter.
        let clean = |v: f32| if v.is_finite() { sanitize(v) } else { 0.0 };
        let (fs, lo) = (self.p.fs, self.p.detect_band_hz.0);
        let mut hp = Chain::highpass8(fs, lo);
        for &v in &rx[from.saturating_sub(detect_warmup(fs, lo))..from] {
            hp.process(clean(v));
        }
        let src = &rx[from..];
        // The block's high-passed audio; the `t - 1` samples blocks share are carried over.
        let mut x = vec![0f32; n];
        // Windows quieter than -90 dBFS RMS, exact silence among them, score 0 rather
        // than whatever rounding leaves in the running energy.
        let floor = 1e-9 * t as f64;
        let mut buf = vec![Complex32::new(0.0, 0.0); n];
        let mut start = 0;
        while start < count {
            let carried = if start == 0 {
                0
            } else {
                x.copy_within(hop.., 0);
                t - 1
            };
            for (i, y) in x.iter_mut().enumerate().skip(carried) {
                *y = src.get(start + i).map_or(0.0, |&v| hp.process(clean(v)));
            }
            let sq = |i: usize| (x[i] as f64).powi(2);
            for (c, &v) in buf.iter_mut().zip(&x) {
                *c = Complex32::new(v, 0.0);
            }
            mf.fft.process(&mut buf);
            buf.iter_mut().zip(&mf.spec).for_each(|(c, s)| *c *= s);
            mf.ifft.process(&mut buf);
            // Window energy, exact at each block start and then updated sample by sample.
            let mut energy: f64 = (0..t).map(sq).sum();
            for (j, c) in buf.iter().take(hop.min(count - start)).enumerate() {
                let d = start + j;
                if j > 0 {
                    energy += sq(j + t - 1) - sq(j - 1);
                }
                let v = if energy > floor { c.re.abs() / (mf.norm * energy.sqrt() as f32) } else { 0.0 };
                if !visit(d, v) {
                    return;
                }
            }
            start += hop;
        }
    }

    /// Schmidl-Cox search, the original detector.
    fn detect_sc(&self, rx: &[f32], from: usize) -> Option<usize> {
        self.detect_traced(rx, from, |_| {})
    }

    /// Samples before `from` that a search reads to settle its filters. A caller that
    /// drops old audio should keep this much before where it searches next.
    pub fn detect_history(&self) -> usize {
        detect_warmup(self.p.fs, self.p.detect_band_hz.0)
    }

    /// The Schmidl-Cox search, filtering `chunk` samples past what the search needs
    /// each time it runs out (fewer, larger steps; the result does not depend on it).
    fn detect_chunked(
        &self,
        rx: &[f32],
        from: usize,
        chunk: usize,
        on_plateau: &mut dyn FnMut(PlateauPeaks),
    ) -> Option<usize> {
        // Filtering keeps preamble A periodic (the filter is linear and time-invariant),
        // so the autocorrelation still works on the filtered copy. See
        // `OfdmParams::detect_band_hz` for the band.
        let (lo, hi) = self.p.detect_band_hz;
        let mut band = Band::new(rx, from, self.p.fs, lo, hi);
        self.detect_in(&mut band, &self.pre_b_hp, from, chunk, on_plateau)
    }

    /// The Schmidl-Cox search ([`Detector::SchmidlCox`]), reporting what it found at every plateau it looked for
    /// preamble B at, up to the one it confirmed (positions are indices into `rx`).
    /// For measuring detection (see `preamble_b_search_eval` in `vardefm-modem`), not
    /// for receiving.
    #[doc(hidden)]
    pub fn detect_traced(&self, rx: &[f32], from: usize, mut on_plateau: impl FnMut(PlateauPeaks)) -> Option<usize> {
        self.detect_chunked(rx, from, 8 * self.p.symbol_len(), &mut on_plateau)
    }

    /// Schmidl-Cox search over the band-passed copy of `rx[from..]` in `band`,
    /// confirmed on its high-passed copy against preamble B's `template`.
    ///
    /// The filters run only as far as the search reads (plus `chunk`), so a search that
    /// stops early (at a burst) costs no more than the audio it has looked at. Each
    /// read is preceded by a fill to the sample it needs.
    ///
    /// `on_plateau` is called with what was found at each plateau preamble B was looked
    /// for at.
    fn detect_in(
        &self,
        band: &mut Band,
        template: &[f32],
        from: usize,
        chunk: usize,
        on_plateau: &mut dyn FnMut(PlateauPeaks),
    ) -> Option<usize> {
        let n = self.p.nfft;
        let h = n / 2;
        let ncp = self.p.ncp;
        let l = self.p.symbol_len();
        let len = band.len();
        if len < 3 * l {
            return None;
        }
        band.fill_to(n);
        let mut p = 0f64;
        let mut r = 0f64;
        {
            let x = |i: usize| band.sc()[i] as f64;
            for m in 0..h {
                p += x(m) * x(m + h);
                r += x(m + h).powi(2);
            }
        }
        let energy_floor = 1e-7 * h as f64;
        let mut plateau: Option<(usize, usize)> = None;
        let mut d = 0;
        while d + n + 2 * l < len {
            // The update below reads up to `d + n`.
            if band.filled() <= d + n {
                band.fill_to(d + n + 1 + chunk);
            }
            let metric = if r > energy_floor && p > 0.0 { p * p / (r * r) } else { 0.0 };
            match (&mut plateau, metric > DETECT_THRESHOLD) {
                (None, true) => plateau = Some((d, d)),
                (Some((_, end)), true) => *end = d,
                (Some((start, end)), false) => {
                    let (start, end) = (*start, *end);
                    plateau = None;
                    if end - start >= ncp / 4 {
                        let a0 = from + ((start + end) / 2).saturating_sub(ncp / 2);
                        let expected = a0 - from + l + ncp;
                        // The search reads up to `expected + FINE_TIMING_SPAN_NCP * ncp + n`.
                        // The loop condition keeps that inside `len` (see the assertion
                        // in `new`), so the result does not depend on how much audio
                        // follows.
                        band.fill_to(expected + FINE_TIMING_SPAN_NCP * ncp + n);
                        let peaks = self.preamble_b_peaks(band.hp(), template, expected).shifted(from);
                        on_plateau(peaks);
                        if let Some(b) = peaks.confirmed() {
                            return Some(b);
                        }
                    }
                }
                (None, false) => {}
            }
            let x = |i: usize| band.sc()[i] as f64;
            p += x(d + h) * x(d + n) - x(d) * x(d + h);
            r += x(d + n).powi(2) - x(d + h).powi(2);
            d += 1;
        }
        None
    }

    /// Cross-correlate `x` with preamble B's `template` around `expected`: the best
    /// start within a cyclic prefix of `expected`, and the best further off (see
    /// [`FINE_TIMING_SPAN_NCP`]).
    ///
    /// Detection passes the high-passed audio and the template filtered the same way,
    /// so the timing carries no filter delay. On unfiltered audio a sub-tone would leak
    /// into the correlation with preamble B's lowest carriers (281 Hz in wide) and
    /// swell the energy it is normalised by, and the confirmation would fail.
    fn preamble_b_peaks(&self, x: &[f32], template: &[f32], expected: usize) -> PlateauPeaks {
        let n = self.p.nfft;
        let near_span = self.p.ncp as isize;
        let span = FINE_TIMING_SPAN_NCP as isize * near_span;
        let mut near = (0.0f32, 0usize);
        let mut far = (0.0f32, 0usize);
        for off in -span..=span {
            let s = expected as isize + off;
            if s < 0 || s as usize + n > x.len() {
                continue;
            }
            // Energy and correlation in one pass: each sum adds the same terms in the
            // same order as on its own, and the two do not wait for each other.
            let (mut energy, mut dot) = (0.0f32, 0.0f32);
            for (a, b) in x[s as usize..s as usize + n].iter().zip(template) {
                energy += a * a;
                dot += a * b;
            }
            if energy <= 0.0 {
                continue;
            }
            let c = dot.abs() / energy.sqrt();
            let best = if off.abs() <= near_span { &mut near } else { &mut far };
            if c > best.0 {
                *best = (c, s as usize);
            }
        }
        PlateauPeaks { expected, near, far }
    }

    /// How far each FFT window starts before a symbol's body. Centring the window in the
    /// cyclic prefix leaves ncp/2 samples of slack each way for sound-card clock drift
    /// without ever moving the window.
    fn window_lead(&self) -> usize {
        self.p.ncp / 2
    }

    /// Sample index just past the last of `nsym` data symbols after preamble B's body at
    /// `b_start`: [`Frame::end`].
    pub fn frame_end(&self, b_start: usize, nsym: usize) -> usize {
        b_start + nsym * self.p.symbol_len() + self.p.nfft
    }

    /// Length of `rx` that [`demodulate`](Self::demodulate) needs for `nsym` symbols
    /// after preamble B's body at `b_start`: up to the end of the last FFT window, which
    /// lies ncp/2 before [`frame_end`](Self::frame_end).
    pub fn frame_needs(&self, b_start: usize, nsym: usize) -> usize {
        self.frame_end(b_start, nsym) - self.window_lead()
    }

    /// Demodulate `nsym` data symbols of a frame whose preamble B starts at `b_start`.
    /// Returns `None` if `nsym` is 0 or `rx` is shorter than
    /// [`frame_needs`](Self::frame_needs).
    pub fn demodulate(&self, rx: &[f32], b_start: usize, nsym: usize) -> Option<Frame> {
        self.demodulate_known(rx, b_start, nsym, &[])
    }

    /// Like [`demodulate`](Self::demodulate), for a burst's header: nothing is known
    /// yet but preamble B and the pilots, and the channel estimate is a low-order fit
    /// across carriers to both (see `estimate_fit`). Its small bias at the band edges
    /// is far below the header's noise, but would limit dense constellations, so
    /// payload symbols use [`demodulate_known`](Self::demodulate_known).
    pub fn demodulate_header(&self, rx: &[f32], b_start: usize, nsym: usize) -> Option<Frame> {
        self.demodulate_with(rx, b_start, nsym, &[], Estimator::HEADER)
    }

    /// Like [`demodulate`](Self::demodulate), but the data-carrier values of the first
    /// `known.len()` symbols are known (for example a header that has already been
    /// decoded). Those symbols train the channel estimate together with preamble B.
    pub fn demodulate_known(&self, rx: &[f32], b_start: usize, nsym: usize, known: &[Vec<Complex32>]) -> Option<Frame> {
        let known: Vec<Option<&[Complex32]>> = known.iter().map(|d| Some(d.as_slice())).collect();
        self.demodulate_with(rx, b_start, nsym, &known, Estimator::Smooth)
    }

    /// Demodulate with an explicit training set and estimator. `known[i]`, where
    /// present and `Some`, holds the data-carrier values of symbol `i`. For the
    /// modem's estimator evaluation, not a stable API.
    #[doc(hidden)]
    pub fn demodulate_with(
        &self,
        rx: &[f32],
        b_start: usize,
        nsym: usize,
        known: &[Option<&[Complex32]>],
        est: Estimator,
    ) -> Option<Frame> {
        if nsym == 0 {
            return None;
        }
        let (yb, ys) = self.frame_carriers(rx, b_start, nsym)?;
        let (hb, est_noise) = self.estimate(&yb, &ys, known, est);
        Some(self.equalize(&ys, &hb, &est_noise, b_start))
    }

    /// Channel estimate with `est` and, per carrier, its noise relative to one
    /// symbol's.
    fn estimate(
        &self,
        yb: &[Complex32],
        ys: &[Vec<Complex32>],
        known: &[Option<&[Complex32]>],
        est: Estimator,
    ) -> (Vec<Complex32>, Vec<f32>) {
        match est {
            Estimator::Smooth => self.estimate_smooth(yb, ys, known),
            Estimator::Fit { order } => self.estimate_fit(yb, ys, known, order),
        }
    }

    /// The carriers of preamble B and of `nsym` symbols after it, for a frame whose
    /// preamble B body starts at `b_start`.
    fn frame_carriers(&self, rx: &[f32], b_start: usize, nsym: usize) -> Option<(Vec<Complex32>, Vec<Vec<Complex32>>)> {
        let l = self.p.symbol_len() as isize;
        let base = b_start as isize - self.window_lead() as isize;
        let yb = self.carriers_at(rx, base)?;
        let ys: Vec<Vec<Complex32>> =
            (0..nsym).map(|i| self.carriers_at(rx, base + (i as isize + 1) * l)).collect::<Option<_>>()?;
        debug_assert_eq!((base + nsym as isize * l) as usize + self.p.nfft, self.frame_needs(b_start, nsym));
        Some((yb, ys))
    }

    /// Channel estimate from preamble B and the known symbols, averaged and smoothed
    /// [1 2 1]/4 across carriers. Returns the estimate and, per carrier, its noise
    /// relative to one symbol's.
    fn estimate_smooth(
        &self,
        yb: &[Complex32],
        ys: &[Vec<Complex32>],
        known: &[Option<&[Complex32]>],
    ) -> (Vec<Complex32>, Vec<f32>) {
        let nc = self.p.num_carriers;
        // Clock drift moves the timing by at most a sample or so over the header; the
        // pilot tracking in `equalize` takes that out, so the symbols are simply
        // averaged. (Removing each symbol's own phase slope instead costs up to 2 dB at
        // low SNR: the slope estimate is noisy and its error grows across the band.)
        let mut obs: Vec<Vec<Complex32>> = Vec::with_capacity(known.len() + 1);
        obs.push((0..nc).map(|k| yb[k] / self.pre_b[k]).collect());
        for (i, d) in known.iter().enumerate().take(ys.len()) {
            let Some(d) = d else { continue };
            obs.push(self.known_obs(&ys[i], i, d));
        }
        // A header symbol hit by an FM click can still decode (the header code is rate
        // 0.24) and so be offered as training. At full weight it would corrupt the
        // estimate for every carrier of the burst, which the per-symbol noise scale in
        // `equalize` cannot undo. So each training symbol is weighted by the inverse of
        // its noise, and `ntrain` is the effective number of symbols averaged.
        let weights = training_weights(&obs);
        let ntrain: f32 = weights.iter().sum();
        let acc: Vec<Complex32> =
            (0..nc).map(|k| obs.iter().zip(&weights).map(|(o, &w)| o[k] * w).sum::<Complex32>() / ntrain).collect();
        // Light [1 2 1]/4 smoothing across frequency (the audio channel response is
        // smooth). It still pays with the header averaged in: dropping it costs about
        // 0.5 dB in wide mode. Remove the linear phase from the timing offset first, or
        // smoothing would average over a rotating phase.
        let (slope, flat) = remove_slope(&acc);
        let hb = rotate(&smooth_121(&flat), slope);
        // Noise the estimate adds to every equalized symbol, relative to one symbol's:
        // the kernel passes 3/8 of the noise of the `ntrain` averaged symbols.
        (hb, vec![0.375 / ntrain; nc])
    }

    /// The pilots of symbol `i`, received as `y`, as channel observations: (carrier,
    /// value).
    fn pilot_obs<'a>(&'a self, y: &'a [Complex32], i: usize) -> impl Iterator<Item = (usize, Complex32)> + 'a {
        self.pilot_idx.iter().enumerate().map(move |(m, &k)| (k, y[k] * self.pilot_value(i, m)))
    }

    /// Channel observation of symbol `i` with known data-carrier values `d`: the
    /// received carriers divided by what was sent, pilots included.
    fn known_obs(&self, y: &[Complex32], i: usize, d: &[Complex32]) -> Vec<Complex32> {
        assert_eq!(d.len(), self.data_idx.len(), "wrong number of known symbols");
        let mut o = vec![Complex32::new(0.0, 0.0); self.p.num_carriers];
        for (j, &k) in self.data_idx.iter().enumerate() {
            o[k] = y[k] / d[j];
        }
        for (k, v) in self.pilot_obs(y, i) {
            o[k] = v;
        }
        o
    }

    /// Channel estimate as a low-order fit across carriers: a polynomial of `order` in
    /// carrier index with complex coefficients, after removing the linear phase of the
    /// timing offset. Observations: preamble B on every carrier, the known symbols on
    /// every carrier and the pilots of the other symbols. Returns the estimate and,
    /// per carrier, its noise relative to one symbol's.
    ///
    /// The audio channel's response is smooth across the band, so a few coefficients
    /// describe it, and the fit averages every observation into each of them. Before
    /// the header has decoded, that brings in the pilots of every header symbol,
    /// which an average per carrier could not use on the data carriers. Where a filter
    /// bends the channel faster than the polynomial follows (see `HEADER_FIT_ORDER`),
    /// the bias is not in the returned noise.
    ///
    /// The fit takes the noise as equal on every carrier, so on a carrier quieter
    /// than the band's average the estimate's noise relative to the carrier's own is
    /// understated. It stays small: at order 4 the estimate's noise on a data
    /// carrier is at most 0.05 of one symbol's in both modes, so even a carrier 3
    /// times quieter than the average sees about 0.15, against its own 1.
    ///
    /// The fit's error is smooth across carriers, and the pilot tracking in `equalize`
    /// divides most of a smooth error out. So the returned noise is an upper bound on
    /// what reaches the equalized symbols, and the observations need no weighting
    /// against clicks, as `training_weights` does for the smoothed estimate. The
    /// tracking's own noise is not counted anywhere.
    fn estimate_fit(
        &self,
        yb: &[Complex32],
        ys: &[Vec<Complex32>],
        known: &[Option<&[Complex32]>],
        order: usize,
    ) -> (Vec<Complex32>, Vec<f32>) {
        let nc = self.p.num_carriers;
        // The pilots alone must pin every coefficient; more would leave the fit to
        // preamble B's noise between them, and from nc on it is singular.
        assert!(order < self.pilot_idx.len(), "fit order {order} needs more than the {} pilots", self.pilot_idx.len());
        // Per carrier: the sum of its observations and their number.
        let mut sum: Vec<Complex32> = (0..nc).map(|k| yb[k] / self.pre_b[k]).collect();
        let mut cnt = vec![1f32; nc];
        let mut add = |(k, o): (usize, Complex32)| {
            sum[k] += o;
            cnt[k] += 1.0;
        };
        for (i, y) in ys.iter().enumerate() {
            match known.get(i).copied().flatten() {
                Some(d) => self.known_obs(y, i, d).into_iter().enumerate().for_each(&mut add),
                None => self.pilot_obs(y, i).for_each(&mut add),
            }
        }
        let mean: Vec<Complex32> = sum.iter().zip(&cnt).map(|(s, c)| s / c).collect();
        let slope = delay_search(&mean, &cnt);
        let (fit, noise) = poly_fit(&rotate(&mean, -slope), &cnt, order);
        (rotate(&fit, slope), noise)
    }

    /// Equalize `ys` with channel estimate `hb` (whose noise per carrier, relative to
    /// one symbol's, is `est_noise`) and the pilot tracking.
    fn equalize(&self, ys: &[Vec<Complex32>], hb: &[Complex32], est_noise: &[f32], b_start: usize) -> Frame {
        let nsym = ys.len();
        // Pilot ratios against the channel estimate.
        let cs: Vec<Vec<Complex32>> = ys
            .iter()
            .enumerate()
            .map(|(i, y)| {
                self.pilot_idx.iter().enumerate().map(|(m, &k)| y[k] / (hb[k] * self.pilot_value(i, m))).collect()
            })
            .collect();

        // Clock drift moves the timing by the same number of samples every symbol, so
        // pilot m turns by omega[m] * rate per symbol. Take that ramp off before
        // averaging: a box average that runs into the end of the frame is one-sided
        // and would lag the ramp there. It is put back on the averages below.
        let omega = self.pilot_omega();
        let rate = if self.remove_drift && nsym >= DRIFT_MIN_SYMBOLS {
            estimate_drift(&cs, &omega, DRIFT_MAX_PPM * 1e-6 * self.p.symbol_len() as f32)
        } else {
            0.0
        };
        let ramp = |i: usize, m: usize| Complex32::from_polar(1.0, omega[m] * rate * i as f32);
        let cs: Vec<Vec<Complex32>> =
            cs.iter().enumerate().map(|(i, c)| c.iter().enumerate().map(|(m, &v)| v * ramp(i, m)).collect()).collect();

        // Average each pilot over neighbouring symbols, weighting each symbol by the
        // inverse of its noise. The first pass (equal weights) finds symbols hit by an
        // FM click or a fade; the second keeps them out of their neighbours' averages.
        let (_, dev) = track_pilots(&cs, &vec![1.0; nsym]);
        let (scale, _) = noise_model(&dev);
        let (mut avg, dev) = track_pilots(&cs, &scale);
        let (scale, pilot_var) = noise_model(&dev);
        for (i, a) in avg.iter_mut().enumerate() {
            a.iter_mut().enumerate().for_each(|(m, v)| *v *= ramp(i, m).conj());
        }

        // Interpolate between pilots and equalize. Each carrier only depends on nearby
        // pilots, so noisy pilots at one end of the band do not corrupt carriers at the
        // other end.
        let symbols: Vec<Vec<Complex32>> = (0..nsym)
            .map(|i| self.data_idx.iter().map(|&k| ys[i][k] / (hb[k] * self.interp_pilots(&avg[i], k))).collect())
            .collect();

        // Noise per data carrier, interpolated from the pilots, plus the noise of the
        // channel estimate.
        let raw_var: Vec<f32> = self
            .data_idx
            .iter()
            .map(|&k| {
                let (m, t) = self.pilot_pos(k);
                (pilot_var[m] * (1.0 - t) + pilot_var[m + 1] * t) * (1.0 + est_noise[k])
            })
            .collect();
        let noise_var: Vec<f32> = raw_var.iter().map(|v| v.max(1e-6)).collect();
        // The reported SNR averages the noise over all symbols, click-hit ones included,
        // as it did before there was a per-symbol scale. Scale the unclamped variance:
        // on a nearly noiseless frame the floor would otherwise be multiplied too.
        let mean_var = raw_var.iter().sum::<f32>() / raw_var.len() as f32;
        let mean_scale = scale.iter().sum::<f32>() / nsym.max(1) as f32;

        Frame {
            symbols,
            noise_var,
            symbol_noise_scale: scale,
            snr_db: -10.0 * (mean_var * mean_scale.max(1.0)).max(1e-6).log10(),
            end: self.frame_end(b_start, nsym),
        }
    }

    /// Index of the pilot at or below carrier `k` and the fractional position towards the next one.
    fn pilot_pos(&self, k: usize) -> (usize, f32) {
        let hi = self.pilot_idx.partition_point(|&p| p < k).clamp(1, self.pilot_idx.len() - 1);
        let (k0, k1) = (self.pilot_idx[hi - 1], self.pilot_idx[hi]);
        (hi - 1, (k as f32 - k0 as f32) / (k1 - k0) as f32)
    }

    /// Interpolate pilot values at carrier `k`: linear in magnitude and in phase.
    fn interp_pilots(&self, pilots: &[Complex32], k: usize) -> Complex32 {
        let (m, t) = self.pilot_pos(k);
        let (a, b) = (pilots[m], pilots[m + 1]);
        let mag = a.norm() * (1.0 - t) + b.norm() * t;
        let dphi = (b * a.conj()).arg();
        Complex32::from_polar(mag, a.arg() + dphi * t)
    }
}

/// How [`Ofdm::demodulate_with`] estimates the channel. Not a stable API.
#[doc(hidden)]
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Estimator {
    /// Preamble B and the known symbols averaged, smoothed [1 2 1]/4.
    Smooth,
    /// Polynomial fit of this order across carriers, the pilots of the unknown
    /// symbols included.
    Fit { order: usize },
}

impl Estimator {
    /// The receiver's estimate for the header: the fit of order `HEADER_FIT_ORDER`.
    pub const HEADER: Self = Self::Fit { order: HEADER_FIT_ORDER };
}

/// Phase slope per carrier (the timing offset) that best lines up `h` (carrier means,
/// `w` observations each): the peak of `|Σ w h e^{-j s k}|` over the whole circle, on
/// a grid 8 times finer than the carriers resolve. It sums the observations
/// coherently. The phase step between neighbours (as `remove_slope` takes it)
/// multiplies two noisy observations, and at the header's SNR its error, which grows
/// across the band, costs most of what the fit gains.
///
/// Pilots on every `pilot_spacing`-th carrier look the same at slopes
/// 2π/`pilot_spacing` apart. The observations between them (preamble B's, in the
/// header) tell the timing from those aliases. Keeping the search within half that
/// spacing of the expected slope instead would not need them, but then the header
/// fails outright once the timing is off by more than nfft/(2·`pilot_spacing`)
/// samples, 0.7 of a cyclic prefix, where the alias enters the range from the
/// other side.
fn delay_search(h: &[Complex32], w: &[f32]) -> f32 {
    let steps = 8 * h.len();
    let step = 2.0 * std::f32::consts::PI / steps as f32;
    let mut best = (0f32, 0f32);
    for i in 0..steps {
        let s = step * i as f32 - std::f32::consts::PI;
        let rot = Complex32::from_polar(1.0, -s);
        let mut z = Complex32::new(1.0, 0.0);
        let mut acc = Complex32::new(0.0, 0.0);
        for (hk, wk) in h.iter().zip(w) {
            acc += hk * z * wk;
            z *= rot;
        }
        let m = acc.norm_sqr();
        if m > best.0 {
            best = (m, s);
        }
    }
    best.1
}

/// `h` smoothed [1 2 1]/4 across carriers, the edge carriers taken as their own
/// neighbours.
fn smooth_121(h: &[Complex32]) -> Vec<Complex32> {
    let n = h.len();
    (0..n).map(|k| (h[k.saturating_sub(1)] + h[k] * 2.0 + h[(k + 1).min(n - 1)]) * 0.25).collect()
}

/// The body of preamble B (`body`) as it comes out of the high-pass at `lo` Hz in
/// steady state (preamble B is cyclic, so a few periods settle the filter), scaled to
/// the energy of the unfiltered body. Correlating high-passed audio against it gives
/// the same timing as unfiltered audio against the body: both carry the same delay.
fn pre_b_template(body: &[f32], fs: f32, lo: f32) -> Vec<f32> {
    let n = body.len();
    let mut f = Chain::highpass8(fs, lo);
    let periods = 4;
    let y: Vec<f32> = body.iter().cycle().take(periods * n).map(|&x| f.process(x)).collect();
    let mut t = y[(periods - 1) * n..].to_vec();
    let norm = |v: &[f32]| v.iter().map(|x| x * x).sum::<f32>().sqrt();
    let g = norm(body) / norm(&t).max(1e-12);
    t.iter_mut().for_each(|x| *x *= g);
    t
}

/// The detection band of `src`, filtered on demand: `hp` is the high-passed copy and
/// `lp` (when the band has an upper edge) the high- then low-passed copy, each
/// covering `src[..filled]`. Filtering sample by sample from the start gives the same
/// values as filtering all of `src` at once. A NaN goes in as 0 and a huge or infinite
/// sample clamped (see [`sanitize`]), so neither puts a NaN in the copies, nor leaves the
/// filters ringing so loudly that it hides the bursts after it.
///
/// The filters are run over up to [`detect_warmup`] samples before `src` first, so a
/// search does not start on their start-up transient: in a strong tone, the high-pass
/// would otherwise ring at its corner over the first milliseconds of every search.
struct Band<'a> {
    src: &'a [f32],
    hp_f: Chain,
    lp_f: Option<Chain>,
    hp: Vec<f32>,
    lp: Vec<f32>,
}

impl<'a> Band<'a> {
    /// The band of `rx[from..]`, its filters warmed up on the audio before `from`.
    fn new(rx: &'a [f32], from: usize, fs: f32, lo: f32, hi: Option<f32>) -> Self {
        let from = from.min(rx.len());
        let mut hp_f = Chain::highpass8(fs, lo);
        let mut lp_f = hi.map(|hi| Chain::lowpass4(fs, hi));
        for &x in &rx[from.saturating_sub(detect_warmup(fs, lo))..from] {
            let y = hp_f.process(sanitize(x));
            if let Some(lp) = &mut lp_f {
                lp.process(y);
            }
        }
        Self { src: &rx[from..], hp_f, lp_f, hp: Vec::new(), lp: Vec::new() }
    }

    fn len(&self) -> usize {
        self.src.len()
    }

    fn filled(&self) -> usize {
        self.hp.len()
    }

    /// Filter on to `end` samples, or to the end of `src`.
    fn fill_to(&mut self, end: usize) {
        let end = end.min(self.src.len());
        for &x in &self.src[self.hp.len().min(end)..end] {
            let y = self.hp_f.process(sanitize(x));
            self.hp.push(y);
            if let Some(lp) = &mut self.lp_f {
                self.lp.push(lp.process(y));
            }
        }
    }

    /// The high-passed copy, for the preamble B confirmation.
    fn hp(&self) -> &[f32] {
        &self.hp
    }

    /// The copy the Schmidl-Cox search runs on: band-passed when the band has an upper
    /// edge, else high-passed.
    fn sc(&self) -> &[f32] {
        if self.lp_f.is_some() {
            &self.lp
        } else {
            &self.hp
        }
    }
}

/// Samples of history [`Band`] warms its filters on: about ten time constants of the
/// high-pass's slowest-decaying section (Q 2.56, time constant Q / (pi lo)), so its
/// start-up transient has decayed by about 85 dB when the search starts.
fn detect_warmup(fs: f32, lo: f32) -> usize {
    (8.0 * fs / lo).ceil() as usize
}

/// A sample as detection's filters take it: a NaN as 0, anything else clamped to
/// [`MAX_SAMPLE`](crate::MAX_SAMPLE). The streaming receiver has already done that; a
/// recording read whole (`decode_all`, a corrupt float WAV) has not.
fn sanitize(x: f32) -> f32 {
    if x.is_nan() {
        0.0
    } else {
        x.clamp(-crate::MAX_SAMPLE, crate::MAX_SAMPLE)
    }
}

/// `h` with carrier `k` turned by `slope * k` radians.
fn rotate(h: &[Complex32], slope: f32) -> Vec<Complex32> {
    h.iter().enumerate().map(|(k, &h)| h * Complex32::from_polar(1.0, slope * k as f32)).collect()
}

/// Split the linear phase (the timing offset) off a per-carrier channel estimate.
/// Returns the slope in radians per carrier and the estimate without it.
fn remove_slope(raw: &[Complex32]) -> (f32, Vec<Complex32>) {
    let rot: Complex32 = raw.windows(2).map(|w| w[1] * w[0].conj()).sum();
    let slope = rot.arg();
    (slope, rotate(raw, -slope))
}

/// [`drift_rate`] weighted by the noise, as the pilot averaging is, so that a symbol
/// hit by a click or a pilot at a weak band edge does not steer the estimate.
///
/// The weights come from the deviations of each pilot from its box average, which
/// over the end symbols still include the lag of the average behind the drift: those
/// symbols and the top pilots count a little less than they should. Measuring the
/// weights again once the drift is off and estimating a second time moved no codeword
/// error rate in `drift_eval` (64QAM, full and one-codeword bursts, 0 and ±150 ppm)
/// by more than its noise, so one pass it is.
fn estimate_drift(cs: &[Vec<Complex32>], omega: &[f32], max: f32) -> f32 {
    let (_, dev) = track_pilots(cs, &vec![1.0; cs.len()]);
    let (scale, pilot_var) = noise_model(&dev);
    drift_rate(cs, omega, &scale, &pilot_var, max)
}

/// The clock drift of a frame, in samples of timing per symbol, from its pilot
/// ratios `cs` (one Vec per symbol): the rate in `-max..=max` that maximises
/// `sum_m |sum_i cs[i][m] e^{j omega[m] rate i} / scale[i]|^2 / pilot_var[m]`, i.e. the
/// drift that, once removed, leaves each pilot most nearly constant over the frame.
/// Symbols and pilots count by the inverse of their noise (`noise_model`). Each pilot
/// keeps its own mean, so a constant timing offset does not enter.
fn drift_rate(cs: &[Vec<Complex32>], omega: &[f32], scale: &[f32], pilot_var: &[f32], max: f32) -> f32 {
    let nsym = cs.len();
    let score = |rate: f32| -> f32 {
        omega
            .iter()
            .zip(pilot_var)
            .enumerate()
            .map(|(m, (&w, &var))| {
                let step = Complex32::from_polar(1.0, w * rate);
                let mut rot = Complex32::new(1.0, 0.0);
                let mut z = Complex32::new(0.0, 0.0);
                for (c, &s) in cs.iter().zip(scale) {
                    z += c[m] * rot / s;
                    rot *= step;
                }
                z.norm_sqr() / var.max(1e-6)
            })
            .sum()
    };
    // The peak is about 2 pi / (omega_top nsym) wide: search a grid of an eighth of
    // that, then narrow down around the best grid point.
    let w_top = omega.iter().copied().fold(0.0, f32::max);
    let h = (std::f32::consts::PI / (4.0 * w_top * nsym as f32)).min(max);
    let steps = (max / h).ceil() as i32;
    let grid = (-steps..=steps).map(|s| s as f32 * h).map(|r| (score(r), r));
    let best = grid.max_by(|a, b| a.0.total_cmp(&b.0)).map_or(0.0, |(_, r)| r);
    let (mut lo, mut hi) = (best - h, best + h);
    for _ in 0..DRIFT_REFINE_STEPS {
        let (a, b) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
        if score(a) < score(b) {
            lo = a;
        } else {
            hi = b;
        }
    }
    ((lo + hi) / 2.0).clamp(-max, max)
}

/// Average each pilot over up to `TRACK_HALF_WINDOW` symbols either side, weighting
/// symbol `i` by `1 / scale[i]`. Returns the averages and each pilot's squared
/// deviation from its average, corrected for the pilot's own share of that average.
fn track_pilots(cs: &[Vec<Complex32>], scale: &[f32]) -> (Vec<Vec<Complex32>>, Vec<Vec<f32>>) {
    let nsym = cs.len();
    let np = cs.first().map_or(0, |c| c.len());
    let mut avgs = Vec::with_capacity(nsym);
    let mut devs = Vec::with_capacity(nsym);
    for i in 0..nsym {
        let lo = i.saturating_sub(TRACK_HALF_WINDOW);
        let hi = (i + TRACK_HALF_WINDOW + 1).min(nsym);
        let wsum: f32 = scale[lo..hi].iter().map(|s| 1.0 / s).sum();
        let avg: Vec<Complex32> =
            (0..np).map(|m| (lo..hi).map(|j| cs[j][m] / scale[j]).sum::<Complex32>() / wsum).collect();
        // With weights matched to the noise, the deviation's variance is the symbol's
        // own noise times (1 - its share of the average).
        let share = 1.0 / scale[i] / wsum;
        let dev = if share < 0.999 {
            let bias = 1.0 / (1.0 - share);
            (0..np).map(|m| (cs[i][m] / avg[m] - 1.0).norm_sqr() * bias).collect()
        } else {
            vec![0.0; np]
        };
        avgs.push(avg);
        devs.push(dev);
    }
    (avgs, devs)
}

/// Weight per channel observation (one per training symbol): 1 for a symbol whose
/// deviation from the plain average is at most `SCALE_THRESHOLD` times the typical
/// level, otherwise typical / own, so that a symbol hit by a click adds almost nothing.
/// Fewer than three observations cannot show an outlier and all get weight 1.
fn training_weights(obs: &[Vec<Complex32>]) -> Vec<f32> {
    let n = obs.len();
    if n < 3 {
        return vec![1.0; n];
    }
    let nc = obs[0].len();
    let mean: Vec<Complex32> = (0..nc).map(|k| obs.iter().map(|o| o[k]).sum::<Complex32>() / n as f32).collect();
    let e: Vec<f32> = obs.iter().map(|o| o.iter().zip(&mean).map(|(x, h)| (x - h).norm_sqr()).sum()).collect();
    let reference = robust_reference(&e);
    e.iter().map(|x| x / reference).map(|r| if r > SCALE_THRESHOLD { 1.0 / r } else { 1.0 }).collect()
}

/// Typical level of `e`: the mean over the values not far above the median, so that
/// the outliers (clicks) do not raise it.
fn robust_reference(e: &[f32]) -> f32 {
    let mut sorted = e.to_vec();
    sorted.sort_by(f32::total_cmp);
    let median = sorted[e.len() / 2];
    let (sum, cnt) = e.iter().filter(|&&x| x <= 3.0 * median).fold((0.0, 0), |(s, c), &x| (s + x, c + 1));
    (sum / cnt.max(1) as f32).max(1e-12)
}

/// Fit the pilot deviations to a separable noise model: variance = per-pilot variance
/// × per-symbol scale. Returns (scale per symbol, at least 1; variance per pilot).
///
/// A symbol's scale is 1 unless its noise is more than `SCALE_THRESHOLD` times the
/// typical level: with 9-12 pilots per symbol the estimate is noisy, and the point is
/// to catch symbols hit by a click, not to fine-tune the rest. (Scaling every symbol by
/// `max(1, e/mean)` cost a little at the 64QAM levels.)
fn noise_model(dev: &[Vec<f32>]) -> (Vec<f32>, Vec<f32>) {
    let nsym = dev.len();
    let np = dev.first().map_or(0, |d| d.len());
    let per_pilot = |scale: &[f32]| -> Vec<f32> {
        (0..np).map(|m| dev.iter().zip(scale).map(|(d, s)| d[m] / s).sum::<f32>() / nsym.max(1) as f32).collect()
    };
    let ones = vec![1.0; nsym];
    let var = per_pilot(&ones);
    if nsym < 3 {
        return (ones, var);
    }
    // Noise energy per symbol, each pilot relative to its own average.
    let e: Vec<f32> =
        dev.iter().map(|d| d.iter().zip(&var).map(|(x, v)| x / v.max(1e-12)).sum::<f32>() / np as f32).collect();
    let reference = robust_reference(&e);
    let scale: Vec<f32> = e.iter().map(|x| x / reference).map(|r| if r > SCALE_THRESHOLD { r } else { 1.0 }).collect();
    let var = per_pilot(&scale);
    (scale, var)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::qam::Modulation;
    use crate::CTCSS_HZ;

    fn roundtrip(p: OfdmParams, m: Modulation, lead: usize) {
        let ofdm = Ofdm::new(p);
        let nsym = 20;
        let mut rng = Prng::new(42);
        let bits = rng.bits(nsym * ofdm.data_carriers() * m.bits_per_symbol());
        let syms = m.map_all(&bits);
        let data: Vec<Vec<Complex32>> = syms.chunks(ofdm.data_carriers()).map(|c| c.to_vec()).collect();
        let mut rx = vec![0.0; lead];
        rx.extend(ofdm.modulate(&data));
        rx.extend(vec![0.0; 2000]);

        let b = ofdm.detect(&rx, 0).at.expect("frame not detected");
        let frame = ofdm.demodulate(&rx, b, nsym).expect("demod failed");
        let mut out = Vec::new();
        for s in frame.symbols.iter().flatten() {
            m.hard_bits(*s, &mut out);
        }
        assert_eq!(out, bits);
        assert!(frame.snr_db > 30.0, "snr {}", frame.snr_db);
        // No symbols is not a frame (the noise model would have no pilots to fit).
        assert!(ofdm.demodulate(&rx, b, 0).is_none());
        // The audio up to `frame_needs` is enough, and every sample of it is needed.
        let needs = ofdm.frame_needs(b, nsym);
        assert!(ofdm.demodulate(&rx[..needs], b, nsym).is_some());
        assert!(ofdm.demodulate(&rx[..needs - 1], b, nsym).is_none());
    }

    #[test]
    fn clean_roundtrip_narrow() {
        roundtrip(OfdmParams::narrow(), Modulation::Qam64, 3333);
    }

    #[test]
    fn clean_roundtrip_wide() {
        roundtrip(OfdmParams::wide(), Modulation::Qam64, 1234);
    }

    #[test]
    fn delay_search_finds_a_timing_slope() {
        for slope in [-2.9f32, -0.7, -0.39, 0.1, 1.5, 3.0] {
            let h: Vec<Complex32> =
                (0..62).map(|k| Complex32::from_polar(1.0 + 0.01 * k as f32, slope * k as f32)).collect();
            let s = delay_search(&h, &vec![1.0; 62]);
            assert!((s - slope).abs() < 0.01, "slope {slope}: found {s}");
        }
    }

    /// The header's observations: preamble B once on every carrier and 10 pilot
    /// observations more on every 6th. The pilots outweigh the rest and look the same
    /// at slopes 2π/6 apart; the carriers between them must still pick the timing.
    #[test]
    fn delay_search_tells_the_timing_from_the_pilots_aliases() {
        let p = OfdmParams::narrow();
        let nc = p.num_carriers;
        let w: Vec<f32> = (0..nc).map(|k| if k % p.pilot_spacing == 0 { 11.0 } else { 1.0 }).collect();
        for slope in [-2.0f32, -1.2, -0.9, -0.39, 0.0, 0.2, 0.65, 2.0] {
            let h: Vec<Complex32> = (0..nc).map(|k| Complex32::from_polar(1.0, slope * k as f32)).collect();
            let s = delay_search(&h, &w);
            assert!((s - slope).abs() < 0.01, "slope {slope}: found {s}");
        }
    }

    /// Slope from products of neighbouring carriers, weighted by the smaller count:
    /// the alternative `delay_search` is compared against.
    fn neighbour_slope(h: &[Complex32], w: &[f32]) -> f32 {
        (1..h.len()).map(|k| h[k] * h[k - 1].conj() * w[k].min(w[k - 1])).sum::<Complex32>().arg()
    }

    #[test]
    fn delay_search_holds_up_at_the_headers_snr() {
        // Narrow mode's header: preamble B on every carrier plus 10 pilot
        // observations on every 6th, each at Es/N0 -5 dB, at exact timing: the FFT
        // window opens half a prefix early, which turns every carrier by -0.39 rad
        // more than the one below. Gaussian noise from the Box-Muller transform.
        let p = OfdmParams::narrow();
        let (nc, slope) = (p.num_carriers, -2.0 * std::f32::consts::PI * (p.ncp / 2) as f32 / p.nfft as f32);
        let w: Vec<f32> = (0..nc).map(|k| if k % 6 == 0 { 11.0 } else { 1.0 }).collect();
        let sigma = 10f32.powf(5.0 / 20.0) / SQRT_2;
        let mut rng = Prng::new(77);
        let mut uniform = || (rng.next_u32() as f32 + 1.0) / 4_294_967_296.0;
        let pi = std::f32::consts::PI;
        let wrap = |d: f32| (d + pi).rem_euclid(2.0 * pi) - pi;
        let (mut search_err, mut neighbour_err) = (0f32, 0f32);
        let trials = 200;
        for _ in 0..trials {
            let h: Vec<Complex32> = (0..nc)
                .map(|k| {
                    let r = (-2.0 * uniform().ln()).sqrt() * sigma / w[k].sqrt();
                    let t = 2.0 * pi * uniform();
                    Complex32::from_polar(1.0, slope * k as f32) + Complex32::from_polar(r, t)
                })
                .collect();
            search_err += wrap(delay_search(&h, &w) - slope).powi(2);
            neighbour_err += wrap(neighbour_slope(&h, &w) - slope).powi(2);
        }
        let (search, neighbour) = ((search_err / trials as f32).sqrt(), (neighbour_err / trials as f32).sqrt());
        println!("rms slope error: search {search:.3}, neighbours {neighbour:.3} rad/carrier");
        // 0.02 rad/carrier is 1 rad at the band's far end. One trial that took an
        // alias of the pilots, 1.05 rad/carrier away, would alone make it 0.07.
        assert!(search < 0.02, "search: {search}");
        assert!(search < neighbour / 3.0, "search {search}, neighbours {neighbour}");
    }

    #[test]
    #[should_panic(expected = "needs more than")]
    fn fit_order_beyond_the_pilots_is_refused() {
        let ofdm = Ofdm::new(OfdmParams::narrow());
        let rx = vec![0.0; 40 * ofdm.p.symbol_len()];
        let _ = ofdm.demodulate_with(&rx, 2 * ofdm.p.symbol_len(), 10, &[], Estimator::Fit { order: 9 });
    }

    /// A smoke test: the smoothed estimate passes it too. The fit's gain over it is
    /// tested in the modem crate (`header_fit_decodes_where_the_smoothed_estimate_failed`).
    #[test]
    fn the_highest_fit_order_the_pilots_take_is_taken() {
        // Narrow mode's 9 pilots take order 8.
        let (ofdm, data, rx, b) = filtered_frame(OfdmParams::narrow(), Chain::new(), 555, 3);
        let frame = ofdm.demodulate_with(&rx, b, data.len(), &[], Estimator::Fit { order: 8 }).expect("demod failed");
        assert!(error_db(&frame, &data) < -20.0);
    }

    #[test]
    fn header_fit_decodes_a_clean_frame() {
        for p in [OfdmParams::narrow(), OfdmParams::wide()] {
            let (ofdm, data, rx, b) = filtered_frame(p, Chain::new(), 555, 3);
            let frame = ofdm.demodulate_header(&rx, b, data.len()).expect("demod failed");
            for (got, sent) in frame.symbols.iter().flatten().zip(data.iter().flatten()) {
                assert!((got - sent).norm() < 0.1, "{}: {got} vs {sent}", ofdm.p.name);
            }
            assert!(frame.snr_db > 25.0, "{}: snr {}", ofdm.p.name, frame.snr_db);
        }
    }

    /// A 1 ms click of 10 times the signal's RMS a third into the FFT window of
    /// training group `g` (0 preamble B, then each symbol) of the frame at `b`.
    fn click(ofdm: &Ofdm, rx: &mut [f32], b: usize, g: usize) {
        let at = b + g * ofdm.p.symbol_len() - ofdm.window_lead() + ofdm.p.nfft / 3;
        let width = (ofdm.p.fs / 1000.0) as usize;
        rx[at..at + width].iter_mut().for_each(|x| *x += 2.5);
    }

    /// A clean 10-symbol BPSK frame of data `seed`, after `lead` samples of silence,
    /// through `chain`: the modem, the data, the audio and where preamble B was
    /// detected.
    fn filtered_frame(
        p: OfdmParams,
        mut chain: Chain,
        lead: usize,
        seed: u32,
    ) -> (Ofdm, Vec<Vec<Complex32>>, Vec<f32>, usize) {
        let ofdm = Ofdm::new(p);
        let data = random_frame(&ofdm, Modulation::Bpsk, 10, seed);
        let mut rx = vec![0.0; lead];
        rx.extend(ofdm.modulate(&data));
        rx.extend(vec![0.0; 2000]);
        chain.process_buf(&mut rx);
        let b = ofdm.detect(&rx, 0).at.expect("frame not detected");
        (ofdm, data, rx, b)
    }

    /// The fit's own noise differs per carrier: it leans most on the edge carriers,
    /// where fewer observations pin it.
    #[test]
    fn header_fit_noise_is_largest_at_the_band_edges() {
        for p in [OfdmParams::narrow(), OfdmParams::wide()] {
            let (ofdm, data, rx, b) = filtered_frame(p, Chain::new(), 555, 4);
            let (yb, ys) = ofdm.frame_carriers(&rx, b, data.len()).unwrap();
            let (_, noise) = ofdm.estimate(&yb, &ys, &[], Estimator::HEADER);
            let (name, nc) = (ofdm.p.name, noise.len());
            let (edge, mid) = (noise[0].min(noise[nc - 1]), noise[nc / 2]);
            let data_max = ofdm.data_idx.iter().map(|&k| noise[k]).fold(0.0, f32::max);
            println!("{name}: estimate noise {edge:.3} at the edges, {mid:.3} mid-band, {data_max:.3} on the worst data carrier");
            assert!(noise.iter().all(|&v| v > 0.005 && v < 0.3), "{name}: noise {noise:?}");
            assert!(edge > 1.5 * mid, "{name}: noise {noise:?}");
        }
    }

    /// The equalizer raises each data carrier's noise by the estimate's noise on
    /// that carrier, not on another one.
    #[test]
    fn estimate_noise_reaches_each_data_carriers_noise() {
        for p in [OfdmParams::narrow(), OfdmParams::wide()] {
            let (ofdm, data, mut rx, b) = filtered_frame(p, Chain::new(), 555, 4);
            // Enough noise to keep every carrier's noise above the equalizer's floor.
            let mut rng = Prng::new(9);
            rx.iter_mut().for_each(|v| *v += 0.05 * rng.uniform());
            let (nc, name) = (ofdm.p.num_carriers, ofdm.p.name);
            let (yb, ys) = ofdm.frame_carriers(&rx, b, data.len()).unwrap();
            let (hb, _) = ofdm.estimate(&yb, &ys, &[], Estimator::HEADER);
            // A different estimate noise on every carrier.
            let ramp: Vec<f32> = (0..nc).map(|k| k as f32 / nc as f32).collect();
            let none = ofdm.equalize(&ys, &hb, &vec![0.0; nc], b);
            let ramped = ofdm.equalize(&ys, &hb, &ramp, b);
            for (j, &k) in ofdm.data_idx.iter().enumerate() {
                let ratio = ramped.noise_var[j] / none.noise_var[j];
                assert!((ratio - (1.0 + ramp[k])).abs() < 1e-3, "{name}: carrier {k}: ratio {ratio}");
            }
        }
    }

    /// The fit does not weight a clicked training group down. What the click adds to
    /// the estimate is smooth across carriers, and the pilot tracking divides it out:
    /// the symbols the click did not hit must still come out clean.
    #[test]
    fn a_click_on_one_training_group_leaves_the_other_symbols_clean() {
        for p in [OfdmParams::narrow(), OfdmParams::wide()] {
            for g in [0, 5] {
                let (ofdm, data, mut rx, b) = filtered_frame(p.clone(), Chain::new(), 555, 4);
                click(&ofdm, &mut rx, b, g);
                let frame = ofdm.demodulate_header(&rx, b, data.len()).expect("demod failed");
                // Group 0 is preamble B; group g > 0 is symbol g - 1.
                let error_db = error_db_except(&frame, &data, g.checked_sub(1));
                println!("{}: click on group {g}: error {error_db:.1} dB on the other symbols", ofdm.p.name);
                assert!(error_db < -20.0, "{}: click on group {g}: error {error_db:.1} dB", ofdm.p.name);
            }
        }
    }

    /// Mean squared error of `f`'s equalized symbols against `data`, in dB.
    fn error_db(f: &Frame, data: &[Vec<Complex32>]) -> f32 {
        error_db_except(f, data, None)
    }

    /// [`error_db`] without symbol `skip`.
    fn error_db_except(f: &Frame, data: &[Vec<Complex32>], skip: Option<usize>) -> f32 {
        let (mut err, mut n) = (0f32, 0usize);
        for (i, (got, sent)) in f.symbols.iter().zip(data).enumerate() {
            if Some(i) != skip {
                err += got.iter().zip(sent).map(|(g, s)| (g - s).norm_sqr()).sum::<f32>();
                n += sent.len();
            }
        }
        10.0 * (err / n as f32).log10()
    }

    /// The FFT window sits in the middle of the cyclic prefix, so timing that is off by
    /// up to half a prefix either way still leaves it inside the prefix. The header fit
    /// must decode the whole span.
    #[test]
    fn header_fit_holds_timing_within_half_a_prefix() {
        for p in [OfdmParams::narrow(), OfdmParams::wide()] {
            let (ofdm, data, rx, b) = frame_at_known_start(p);
            let (ncp, name) = (ofdm.p.ncp as isize, ofdm.p.name);
            // The TX low-pass smears each symbol into the next by a few samples, so a
            // window at the very start of the prefix sees some of the symbol before
            // (the smoothed estimate fails there too).
            for off in (-ncp / 2 + 4..=ncp / 2 - 4).step_by(ofdm.p.ncp / 16) {
                let at = (b as isize + off) as usize;
                let error = error_db(&ofdm.demodulate_header(&rx, at, data.len()).unwrap(), &data);
                assert!(error < -20.0, "{name}: timing {off}: error {error:.1} dB");
            }
        }
    }

    /// Timing off by more than half a prefix puts the FFT window partly into the
    /// neighbouring symbol, and the error rises with how far. The fit must lose no
    /// more there than the smoothed estimate does: its timing search covers the
    /// whole circle, so no timing error takes it to an alias of the pilots.
    #[test]
    fn header_fit_degrades_like_the_smoothed_estimate_beyond_half_a_prefix() {
        for p in [OfdmParams::narrow(), OfdmParams::wide()] {
            let (ofdm, data, rx, b) = frame_at_known_start(p);
            let (ncp, name) = (ofdm.p.ncp as isize, ofdm.p.name);
            for off in [-ncp, -7 * ncp / 8, -3 * ncp / 4, -5 * ncp / 8, 5 * ncp / 8, 3 * ncp / 4, 7 * ncp / 8, ncp] {
                let at = (b as isize + off) as usize;
                let fit = error_db(&ofdm.demodulate_header(&rx, at, data.len()).unwrap(), &data);
                let smooth = error_db(&ofdm.demodulate(&rx, at, data.len()).unwrap(), &data);
                println!("{name}: timing {off}: error {fit:.1} dB, smoothed estimate {smooth:.1} dB");
                assert!(fit < smooth + 1.0, "{name}: timing {off}: error {fit:.1} dB, smoothed {smooth:.1} dB");
            }
        }
    }

    /// A clean 10-symbol BPSK frame after some silence: the modem, the data, the
    /// audio and where preamble B's body starts.
    fn frame_at_known_start(p: OfdmParams) -> (Ofdm, Vec<Vec<Complex32>>, Vec<f32>, usize) {
        let lead = 555;
        let (ofdm, data, rx, _) = filtered_frame(p, Chain::new(), lead, 4);
        let b = known_start(&ofdm, lead, 0.0);
        (ofdm, data, rx, b)
    }

    /// Equalized error of the header fit and of the smoothed estimate, in dB, on a
    /// clean channel through `chain`, with a frame that starts at an odd sample.
    fn band_edge_errors(p: OfdmParams, chain: Chain) -> (f32, f32) {
        let (ofdm, data, rx, b) = filtered_frame(p, chain, 777, 6);
        let fit = error_db(&ofdm.demodulate_header(&rx, b, data.len()).expect("demod failed"), &data);
        let smooth = error_db(&ofdm.demodulate(&rx, b, data.len()).expect("demod failed"), &data);
        println!("{}: error {fit:.1} dB, smoothed estimate {smooth:.1} dB", ofdm.p.name);
        (fit, smooth)
    }

    #[test]
    fn header_fit_follows_band_edges() {
        // 4th-order audio filters just outside the carriers, as in the simulator.
        for (p, lo, hi) in [(OfdmParams::narrow(), 300.0, 3000.0), (OfdmParams::wide(), 200.0, 6500.0)] {
            let name = p.name;
            let chain = Chain::bandpass4(p.fs, lo, hi);
            let (fit, smooth) = band_edge_errors(p, chain);
            // The polynomial's bias at the band edges: about -31 dB (narrow) and -22 dB
            // (wide), against -36 and -24 dB for the smoothed estimate. Either is far
            // below the header's noise at its 10 % point (Es/N0 about -5 dB); the
            // bound catches a fit that loses the edges, not a change of a dB.
            assert!(fit < -18.0, "{name}: error {fit:.1} dB, smoothed {smooth:.1} dB");
        }
    }

    /// A voice radio's steep CTCSS high-pass below narrow mode's lowest carrier (422
    /// Hz) turns the low carriers' phase faster than the polynomial follows. The
    /// fit's bias there must stay well below the header's noise at its 10 % point
    /// (Es/N0 about -5 dB).
    #[test]
    fn header_fit_bias_under_a_steep_ctcss_filter_stays_below_the_headers_noise() {
        let p = OfdmParams::narrow();
        let chain = Chain::chebyshev_highpass(p.fs, 330.0, 8, 1.0).then(Chain::lowpass4(p.fs, 3000.0));
        let (fit, smooth) = band_edge_errors(p, chain);
        // About -12 dB, against -23 dB for the smoothed estimate.
        assert!(fit < -9.0, "error {fit:.1} dB, smoothed {smooth:.1} dB");
    }

    /// Every EIA CTCSS tone at 1500 Hz deviation (twice the usual), on the mode's
    /// channel deviation (2.5 kHz narrow, 3 kHz wide), at two phases: detection finds
    /// the frame where it finds it without a tone (#12).
    #[test]
    fn ctcss_tones_do_not_hide_a_frame() {
        let mut missed = Vec::new();
        for (p, deviation_hz) in [(OfdmParams::narrow(), 2500.0), (OfdmParams::wide(), 3000.0)] {
            let ofdm = Ofdm::new(p);
            let mut rx = vec![0.0; 1000];
            rx.extend(ofdm.modulate_with_leader(&random_frame(&ofdm, Modulation::Qpsk, 4, 1), 0.15));
            rx.extend(vec![0.0; 1000]);
            let truth = ofdm.detect(&rx, 0).at.expect("frame not detected without a tone");
            let a = 1500.0 / deviation_hz;
            for f in CTCSS_HZ {
                for ph in [0.0, 1.9] {
                    let w = 2.0 * std::f32::consts::PI * f / ofdm.p.fs;
                    let x: Vec<f32> = rx.iter().enumerate().map(|(i, v)| v + a * (w * i as f32 + ph).sin()).collect();
                    let got = ofdm.detect(&x, 0).at;
                    // As `detector_eval` counts a hit: within a quarter cyclic prefix.
                    if !got.is_some_and(|b| b.abs_diff(truth) <= ofdm.p.ncp / 4) {
                        missed.push(format!("{} {f} Hz phase {ph}: {got:?}, want {truth}", ofdm.p.name));
                    }
                }
            }
        }
        assert!(missed.is_empty(), "{missed:#?}");
    }

    /// The receiver starts a new search on every push, so preamble A can land in the
    /// first milliseconds of a search. In a strong CTCSS tone, a search that starts
    /// over the 25 ms before preamble A finds the frame exactly where a search from the
    /// start of the recording does. Starts within two cyclic prefixes of preamble A are
    /// left out: a search that starts within about 1.5 ms of preamble A can miss it, with
    /// or without a tone. Streaming a 20 dB burst in pushes of 256 to 4096 samples, the
    /// receiver's search that found it started at least 17 ms (wide) or 35 ms (narrow)
    /// before preamble A.
    #[test]
    fn a_search_starting_just_before_a_frame_finds_it_in_a_tone() {
        let mut missed = Vec::new();
        for (p, deviation_hz) in [(OfdmParams::narrow(), 2500.0), (OfdmParams::wide(), 3000.0)] {
            let ofdm = Ofdm::new(p);
            let (l, ncp) = (ofdm.p.symbol_len(), ofdm.p.ncp);
            let mut rx = vec![0.0; 4000];
            rx.extend(ofdm.modulate_with_leader(&random_frame(&ofdm, Modulation::Qpsk, 4, 1), 0.15));
            rx.extend(vec![0.0; 1000]);
            let truth = ofdm.detect(&rx, 0).at.expect("frame not detected without a tone");
            let a_start = truth - ncp - l;
            let a = 1500.0 / deviation_hz;
            // Starts over the 25 ms before preamble A, every half millisecond.
            let step = (ofdm.p.fs / 2000.0) as usize;
            let span = (ofdm.p.fs * 0.025) as usize;
            for f in CTCSS_HZ {
                for ph in [0.0, 1.9] {
                    let w = 2.0 * std::f32::consts::PI * f / ofdm.p.fs;
                    let x: Vec<f32> = rx.iter().enumerate().map(|(i, v)| v + a * (w * i as f32 + ph).sin()).collect();
                    let settled = ofdm.detect(&x, 0).at;
                    assert!(settled.is_some_and(|b| b.abs_diff(truth) <= ncp / 4), "{} {f} Hz", ofdm.p.name);
                    for from in (a_start - span..=a_start - 2 * ncp).step_by(step) {
                        let got = ofdm.detect(&x, from).at;
                        if got != settled {
                            missed.push(format!(
                                "{} {f} Hz phase {ph} from A - {}: {got:?}, want {settled:?} (no tone {truth})",
                                ofdm.p.name,
                                a_start - from
                            ));
                        }
                    }
                }
            }
        }
        assert!(missed.is_empty(), "{} misses: {missed:#?}", missed.len());
    }

    /// A search's filters start settled: the band of `rx[from..]` is the band of all of
    /// `rx` from `from` on, to within 1e-4 of a strong tone's amplitude, so a search does
    /// not start on the high-pass ringing at its corner.
    #[test]
    fn detection_filters_start_settled() {
        for p in [OfdmParams::narrow(), OfdmParams::wide()] {
            let ofdm = Ofdm::new(p);
            let (lo, hi) = ofdm.p.detect_band_hz;
            let mut rng = Prng::new(11);
            for f in [CTCSS_HZ[0], CTCSS_HZ[20]] {
                let a = 0.6;
                let w = 2.0 * std::f32::consts::PI * f / ofdm.p.fs;
                let rx: Vec<f32> = (0..20_000).map(|i| a * (w * i as f32 + 0.7).sin() + 0.01 * rng.bpsk()).collect();
                let mut all = Band::new(&rx, 0, ofdm.p.fs, lo, hi);
                all.fill_to(rx.len());
                for from in [ofdm.detect_history(), 5000, 12_345] {
                    let mut band = Band::new(&rx, from, ofdm.p.fs, lo, hi);
                    band.fill_to(rx.len());
                    for (name, got, want) in
                        [("hp", band.hp(), &all.hp()[from..]), ("sc", band.sc(), &all.sc()[from..])]
                    {
                        let err = got.iter().zip(want).map(|(g, w)| (g - w).abs()).fold(0.0, f32::max);
                        assert!(err < 1e-4 * a, "{} {f} Hz from {from}, {name}: off by {err}", ofdm.p.name);
                    }
                }
            }
        }
    }

    /// `detect` filters only as far as its search reads. On a recording with several
    /// bursts, a CTCSS tone and noise, it finds what a search over the whole recording
    /// filtered up front finds, from the start, from just past each burst and from
    /// starts spread over the recording, with the default fill step and with none (each
    /// fill exactly to the sample read next).
    #[test]
    fn lazy_detection_filtering_matches_filtering_everything() {
        for p in [OfdmParams::narrow(), OfdmParams::wide()] {
            let ofdm = Ofdm::new(p);
            let (lo, hi) = ofdm.p.detect_band_hz;
            let mut rng = Prng::new(7);
            let mut rx = vec![0.0; 1500];
            for seed in 0..3 {
                rx.extend(ofdm.modulate_with_leader(&random_frame(&ofdm, Modulation::Qpsk, 4, seed), 0.1));
                rx.extend(vec![0.0; 3000 + 700 * seed as usize]);
            }
            let w = 2.0 * std::f32::consts::PI * 100.0 / ofdm.p.fs;
            let rx: Vec<f32> =
                rx.iter().enumerate().map(|(i, v)| v + 0.3 * (w * i as f32).sin() + 0.01 * rng.bpsk()).collect();
            let eager = |from: usize| {
                let mut band = Band::new(&rx, from, ofdm.p.fs, lo, hi);
                band.fill_to(rx.len());
                ofdm.detect_in(&mut band, &ofdm.pre_b_hp, from, 0, &mut |_| {})
            };
            let lazy = |from: usize| {
                let got = ofdm.detect(&rx, from).at;
                assert_eq!(
                    ofdm.detect_chunked(&rx, from, 0, &mut |_| {}),
                    got,
                    "{} from {from}, no fill step",
                    ofdm.p.name
                );
                got
            };
            let mut found = 0;
            let mut from = 0;
            while let Some(b) = eager(from) {
                assert_eq!(lazy(from), Some(b), "{} from {from}", ofdm.p.name);
                found += 1;
                from = b + 1;
            }
            assert_eq!(lazy(from), None, "{} from {from}", ofdm.p.name);
            assert_eq!(found, 3, "{}", ofdm.p.name);
            for from in (0..rx.len()).step_by(997) {
                assert_eq!(lazy(from), eager(from), "{} from {from}", ofdm.p.name);
            }
        }
    }

    /// A NaN, an infinite or a huge finite sample before a frame, or a long run of exact silence,
    /// does not leave detection's filters stuck: the frame after it is still found
    /// where it is found without them, and silence alone finds nothing.
    #[test]
    fn detection_recovers_from_nan_inf_and_silence() {
        for p in [OfdmParams::narrow(), OfdmParams::wide()] {
            let ofdm = Ofdm::new(p);
            let tol = ofdm.p.ncp / 4;
            let silence = vec![0.0; 10 * ofdm.p.fs as usize];
            assert_eq!(ofdm.detect(&silence, 0).at, None, "{}", ofdm.p.name);
            let mut rx = silence.clone();
            rx.extend(ofdm.modulate_with_leader(&random_frame(&ofdm, Modulation::Qpsk, 4, 3), 0.1));
            rx.extend(vec![0.0; 2000]);
            let truth = ofdm.detect(&rx, 0).at.expect("frame not detected");
            for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 3e38, -3e38] {
                let mut x = rx.clone();
                x[1000..1010].fill(bad);
                let got = ofdm.detect(&x, 0).at;
                assert!(got.is_some_and(|b| b.abs_diff(truth) <= tol), "{} {bad}: {got:?}, want {truth}", ofdm.p.name);
            }
        }
    }

    /// Where the body of preamble B starts in a frame with a leader of `leader_s`,
    /// after `lead` samples of silence.
    fn known_start(ofdm: &Ofdm, lead: usize, leader_s: f32) -> usize {
        lead + (ofdm.leader_symbols(leader_s) + 1) * ofdm.p.symbol_len() + ofdm.p.ncp
    }

    #[test]
    fn every_detector_finds_the_known_start() {
        // Within a quarter of the cyclic prefix, as the detector evaluation counts a hit;
        // the TX low-pass delays the waveform by a few samples.
        for p in OfdmParams::all() {
            let ofdm = Ofdm::new(p);
            let data = random_frame(&ofdm, Modulation::Qpsk, 20, 3);
            for (lead, sign) in [(0, 1.0), (777, 1.0), (4321, -1.0)] {
                let mut rx = vec![0.0; lead];
                rx.extend(ofdm.modulate_with_leader(&data, 0.1).iter().map(|v| v * sign));
                rx.extend(vec![0.0; 2000]);
                let want = known_start(&ofdm, lead, 0.1);
                for d in Detector::ALL {
                    let got = ofdm.detect_with(d, &rx, 0).at.unwrap_or_else(|| panic!("{d} found nothing"));
                    let name = ofdm.p.name;
                    assert!(got.abs_diff(want) <= ofdm.p.ncp / 4, "{name} {d}: lead {lead}: {got}, want {want}");
                }
            }
        }
    }

    #[test]
    fn every_detector_finds_the_burst_resuming_as_told() {
        // A streaming receiver calls detect on a growing buffer and, while nothing is
        // found, searches again from `resume`. A detection must still be the one the
        // whole recording gives.
        for p in OfdmParams::all() {
            let ofdm = Ofdm::new(p);
            let data = random_frame(&ofdm, Modulation::Qpsk, 20, 4);
            let mut rx = vec![0.0; 1000];
            rx.extend(ofdm.modulate_with_leader(&data, 0.1));
            for d in Detector::ALL {
                let full = ofdm.detect_with(d, &rx, 0).at.unwrap_or_else(|| panic!("{d} found nothing"));
                for step in [1, 97, 480] {
                    let mut search = 0;
                    let got = (step..rx.len()).step_by(step).find_map(|end| {
                        let found = ofdm.detect_with(d, &rx[..end], search);
                        search = found.resume;
                        found.at
                    });
                    assert_eq!(got, Some(full), "{} {d}: chunks of {step}", ofdm.p.name);
                }
            }
        }
    }

    #[test]
    fn every_detector_finds_a_burst_once_when_resuming() {
        // Searching on from `resume` after each detection, as after a header that
        // fails, must not find the same burst again.
        for p in OfdmParams::all() {
            let ofdm = Ofdm::new(p);
            let data = random_frame(&ofdm, Modulation::Qpsk, 20, 6);
            let mut rx = vec![0.0; 5000];
            rx.extend(ofdm.modulate_with_leader(&data, 0.1));
            rx.extend(vec![0.0; 5000]);
            for d in Detector::ALL {
                let mut found = Vec::new();
                let mut from = 0;
                loop {
                    let det = ofdm.detect_with(d, &rx, from);
                    let Some(b) = det.at else { break };
                    found.push(b);
                    from = det.resume;
                }
                assert_eq!(found.len(), 1, "{} {d}: found {found:?}", ofdm.p.name);
            }
        }
    }

    #[test]
    fn every_detector_keeps_its_resume_contract() {
        // `from <= resume <= len`, and a detection moves the search on, wherever the
        // buffer ends and the search starts: in silence, in noise, in a burst.
        for p in OfdmParams::all() {
            let ofdm = Ofdm::new(p);
            let l = ofdm.p.symbol_len();
            let data = random_frame(&ofdm, Modulation::Qpsk, 4, 8);
            let mut rx = vec![0.0; 3 * l];
            let mut rng = Prng::new(9);
            rx.extend((0..5 * l).map(|_| 0.3 * rng.uniform()));
            rx.extend(ofdm.modulate_with_leader(&data, 0.1));
            for d in Detector::ALL {
                for end in (0..=rx.len()).step_by(l / 3 + 1) {
                    for from in (0..=end + 1).step_by(l / 2 + 1) {
                        let det = ofdm.detect_with(d, &rx[..end], from);
                        let name = ofdm.p.name;
                        assert!(det.resume >= from, "{name} {d}: {det:?} from {from} in {end}");
                        assert!(from > end || det.resume <= end, "{name} {d}: {det:?} from {from} in {end}");
                        assert!(det.at.is_none() || det.resume > from, "{name} {d}: {det:?} from {from} in {end}");
                    }
                }
            }
        }
    }

    #[test]
    fn schmidl_cox_does_not_build_the_matched_filter() {
        for p in OfdmParams::all() {
            let ofdm = Ofdm::new(p);
            let data = random_frame(&ofdm, Modulation::Qpsk, 4, 2);
            let rx = ofdm.modulate_with_leader(&data, 0.1);
            assert!(ofdm.detect(&rx, 0).at.is_some(), "{}: nothing found", ofdm.p.name);
            assert!(ofdm.mf.get().is_none(), "{}: Schmidl-Cox built the matched filter", ofdm.p.name);
            let ofdm = ofdm.with_detector(Detector::MatchedFilter);
            assert!(ofdm.detect(&rx, 0).at.is_some(), "{}: nothing found", ofdm.p.name);
            assert!(ofdm.mf.get().is_some(), "{}", ofdm.p.name);
        }
    }

    #[test]
    fn every_detector_ignores_polarity() {
        // Some radios invert the audio. Exactly the same sample either way.
        for p in OfdmParams::all() {
            let ofdm = Ofdm::new(p);
            let data = random_frame(&ofdm, Modulation::Qpsk, 20, 3);
            let mut rx = vec![0.0; 777];
            rx.extend(ofdm.modulate_with_leader(&data, 0.1));
            let mut rng = Prng::new(11);
            rx.iter_mut().for_each(|v| *v += 0.05 * rng.uniform());
            let inverted: Vec<f32> = rx.iter().map(|v| -v).collect();
            for d in Detector::ALL {
                let got = ofdm.detect_with(d, &rx, 0);
                assert!(got.at.is_some(), "{} {d}: nothing found", ofdm.p.name);
                assert_eq!(ofdm.detect_with(d, &inverted, 0), got, "{} {d}", ofdm.p.name);
            }
        }
    }

    #[test]
    fn every_detector_returns_none_past_the_end() {
        for p in OfdmParams::all() {
            let ofdm = Ofdm::new(p);
            let rx = vec![0.0; 1000];
            for d in Detector::ALL {
                for from in [rx.len(), rx.len() + 1] {
                    let det = ofdm.detect_with(d, &rx, from);
                    assert_eq!(det, Detection { at: None, resume: from }, "{} {d}", ofdm.p.name);
                }
            }
        }
    }

    /// The high-pass does not move the matched filter's frame, even in a strong tone.
    #[test]
    fn matched_filter_high_pass_keeps_the_exact_frame_offset() {
        for p in OfdmParams::all() {
            let ofdm = Ofdm::new(p);
            let tpl = [ofdm.symbol_time(&ofdm.pre_a), ofdm.symbol_time(&ofdm.pre_b)].concat();
            let start = 3 * ofdm.p.symbol_len() + 17;
            let mut rx = vec![0.0; start];
            rx.extend(&tpl);
            rx.extend(vec![0.0; 3 * ofdm.p.symbol_len()]);
            let want = Some(start + tpl.len() - ofdm.p.nfft);
            for (f, a) in [(0.0, 0.0), (CTCSS_HZ[0], 0.6), (CTCSS_HZ[20], 0.6)] {
                let w = 2.0 * std::f32::consts::PI * f / ofdm.p.fs;
                let x: Vec<f32> = rx.iter().enumerate().map(|(i, v)| v + a * (w * i as f32).sin()).collect();
                assert_eq!(ofdm.detect_mf(&x, 0).at, want, "{} {f} Hz", ofdm.p.name);
            }
        }
    }

    #[test]
    fn matched_filter_keeps_the_best_peak_in_its_window() {
        // A weaker match that crosses the threshold first, half a symbol before the
        // frame, must not win; and a buffer that ends before the window is complete
        // must give no detection rather than the weaker match.
        for p in OfdmParams::all() {
            let ofdm = Ofdm::new(p);
            let (l, ncp) = (ofdm.p.symbol_len(), ofdm.p.ncp);
            let tpl = [ofdm.symbol_time(&ofdm.pre_a), ofdm.symbol_time(&ofdm.pre_b)].concat();
            let start = 4 * l;
            let decoy = start - l / 2;
            let mut rx = vec![0.0; start + tpl.len() + 4 * l];
            let mut rng = Prng::new(21);
            // The decoy: the template buried in noise, so it correlates well but not fully.
            for (i, &v) in tpl.iter().enumerate() {
                rx[decoy + i] += v + 1.0 * rng.uniform();
            }
            for (i, &v) in tpl.iter().enumerate() {
                rx[start + i] += v;
            }
            let mut values = Vec::new();
            ofdm.mf_scan(&rx, 0, |d, v| {
                values.push(v);
                d < start + l
            });
            let first = values.iter().position(|&v| v > MF_THRESHOLD).expect("nothing crosses");
            let name = ofdm.p.name;
            assert!(first < start - l / 4, "{name}: the decoy does not cross first ({first}, frame at {start})");
            assert!(values[first] < values[start], "{name}: the decoy is not the weaker match");
            let want = Detection { at: Some(start + l + ncp), resume: first + l + 1 };
            assert_eq!(ofdm.detect_mf(&rx, 0), want, "{name}: full buffer");
            // Enough audio for the decoy's correlation but not for the frame's: the
            // search resumes where the window opened.
            let cut = Detection { at: None, resume: first };
            assert_eq!(ofdm.detect_mf(&rx[..first + tpl.len() + 10], 0), cut, "{name}: buffer cut in the window");
            // The window is complete once its last start, `first + l`, fits: one
            // sample short of that finds nothing, and with it the frame is found.
            let edge = first + tpl.len() + l;
            assert_eq!(ofdm.detect_mf(&rx[..edge - 1], 0), cut, "{name}: buffer one sample short of the window");
            assert_eq!(ofdm.detect_mf(&rx[..edge], 0), want, "{name}: buffer just holding the window");
        }
    }

    #[test]
    fn detector_list_is_complete() {
        // A variant missing from `ALL` could not be chosen, benchmarked or evaluated.
        // A new variant needs an arm here, and its index only fits if `ALL` grew.
        let index = |d: Detector| match d {
            Detector::SchmidlCox => 0,
            Detector::MatchedFilter => 1,
        };
        for (i, d) in Detector::ALL.into_iter().enumerate() {
            assert_eq!(index(d), i, "{d}");
            assert_eq!(d.name().parse::<Detector>(), Ok(d));
        }
        let max = Detector::ALL.into_iter().map(index).max();
        assert_eq!(max, Some(Detector::ALL.len() - 1));
    }

    #[test]
    fn matched_filter_recovers_from_bad_samples_silence_and_long_noise() {
        for p in OfdmParams::all() {
            let fs = p.fs as usize;
            let ofdm = Ofdm::new(p);
            let data = random_frame(&ofdm, Modulation::Qpsk, 20, 5);
            // A weak burst, to check that loud audio before it leaves no trace.
            let burst: Vec<f32> = ofdm.modulate_with_leader(&data, 0.1).iter().map(|v| 0.01 * v).collect();
            let mut alone = vec![0.0; 1000];
            alone.extend(&burst);
            let at = ofdm.detect_mf(&alone, 0).at.expect("mf found nothing");

            // Two minutes of full-scale noise with NaN and infinities in it, then a
            // minute of exact silence, then the burst.
            let mut rng = Prng::new(7);
            let mut rx: Vec<f32> = (0..120 * fs).map(|_| rng.uniform()).collect();
            for (i, v) in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, f32::NAN].into_iter().enumerate() {
                rx[(i + 1) * 25 * fs] = v;
            }
            rx.extend(vec![0.0; 60 * fs]);
            let offset = rx.len();
            rx.extend(&alone);
            let name = ofdm.p.name;
            assert_eq!(ofdm.detect_mf(&rx, 0).at, Some(offset + at), "{name}: burst after noise and silence");
            assert!(ofdm.detect_mf(&rx[..offset], 0).at.is_none(), "{name}: detection in the noise and silence");
            assert!(ofdm.mf_peak(&rx[..offset]) < MF_THRESHOLD, "{name}: peak in the noise and silence");

            // Bad samples count as silence, so those right around the preambles cost
            // nothing. The first sample after the template is always in the FFT block
            // that finds the burst.
            let (l, ncp) = (ofdm.p.symbol_len(), ofdm.p.ncp);
            let tpl_start = at - l - ncp;
            let mut rx = alone.clone();
            rx[tpl_start - 1] = f32::INFINITY;
            rx[tpl_start + 2 * l] = f32::NAN;
            assert_eq!(ofdm.detect_mf(&rx, 0).at, Some(at), "{name}: bad samples before the burst");
        }
    }

    fn random_frame(ofdm: &Ofdm, m: Modulation, nsym: usize, seed: u32) -> Vec<Vec<Complex32>> {
        let mut rng = Prng::new(seed);
        let bits = rng.bits(nsym * ofdm.data_carriers() * m.bits_per_symbol());
        m.map_all(&bits).chunks(ofdm.data_carriers()).map(|c| c.to_vec()).collect()
    }

    fn rms(x: &[f32]) -> f32 {
        (x.iter().map(|v| v * v).sum::<f32>() / x.len() as f32).sqrt()
    }

    /// Power in each [lo, hi) Hz band, from a Hann-windowed Welch average.
    fn band_power(x: &[f32], fs: f32, bands: &[(f32, f32)]) -> Vec<f32> {
        let n = 2048;
        let fft = FftPlanner::new().plan_fft_forward(n);
        let win: Vec<f32> =
            (0..n).map(|i| 0.5 - 0.5 * (2.0 * std::f32::consts::PI * i as f32 / n as f32).cos()).collect();
        let mut psd = vec![0f32; n / 2];
        for blk in x.windows(n).step_by(n / 2) {
            let mut b: Vec<Complex32> = blk.iter().zip(&win).map(|(&v, &w)| Complex32::new(v * w, 0.0)).collect();
            fft.process(&mut b);
            psd.iter_mut().zip(&b).for_each(|(p, c)| *p += c.norm_sqr());
        }
        let hz = fs / n as f32;
        bands
            .iter()
            .map(|&(lo, hi)| {
                psd.iter().enumerate().filter(|(i, _)| (lo..hi).contains(&(*i as f32 * hz))).map(|(_, p)| p).sum()
            })
            .collect()
    }

    #[test]
    fn frame_rms_matches_request() {
        for p in [OfdmParams::narrow(), OfdmParams::wide()] {
            let ofdm = Ofdm::new(p);
            let data = random_frame(&ofdm, Modulation::Qam16, 40, 7);
            // Levels with (almost) no clipping: only the filter can move the level.
            for want in [0.05, 0.1, 0.2] {
                let got = rms(&ofdm.modulate_with_leader_rms(&data, 0.1, want));
                assert!((got / want - 1.0).abs() < 0.03, "{} rms {got} want {want}", ofdm.p.name);
            }
            assert_eq!(ofdm.modulate(&data), ofdm.modulate_with_leader_rms(&data, 0.0, ofdm.p.tx_rms));
        }
    }

    #[test]
    fn clipping_splatter_is_filtered() {
        for p in [OfdmParams::narrow(), OfdmParams::wide()] {
            let ofdm = Ofdm::new(p);
            let fs = ofdm.p.fs;
            let top = ofdm.p.carrier_freq(ofdm.p.num_carriers - 1);
            let bands = [(ofdm.p.carrier_freq(0), top), (1.3 * top, fs / 2.0)];
            let data = random_frame(&ofdm, Modulation::Qam64, 60, 9);
            // Louder than the loudest level the modem uses (0.5).
            let level = 0.55;
            let tx = ofdm.modulate_with_leader_rms(&data, 0.1, level);
            assert!(tx.iter().all(|v| v.abs() <= 1.0));
            let pw = band_power(&tx, fs, &bands);
            let oob_db = 10.0 * (pw[1] / pw[0]).log10();
            // The same frame scaled and clipped without shaping, for comparison.
            let mut raw = ofdm.frame_samples(&data, 0.1);
            let g = level / rms(&raw);
            raw.iter_mut().for_each(|v| *v = (*v * g).clamp(-1.0, 1.0));
            let clipped = raw.iter().filter(|v| v.abs() >= 1.0).count() as f32 / raw.len() as f32;
            assert!(clipped > 0.04, "{}: only {clipped} of samples clipped", ofdm.p.name);
            let pr = band_power(&raw, fs, &bands);
            let raw_db = 10.0 * (pr[1] / pr[0]).log10();
            println!("{}: out-of-band {oob_db:.1} dB (clipped only: {raw_db:.1} dB)", ofdm.p.name);
            assert!(oob_db < -30.0, "{}: out-of-band power {oob_db:.1} dB", ofdm.p.name);
        }
    }

    /// EVM in dB of `got` against `want`, over the given symbols.
    fn evm_db(got: &[Vec<Complex32>], want: &[Vec<Complex32>], syms: std::ops::Range<usize>) -> f32 {
        let (e, s) = syms.fold((0.0, 0.0), |(e, s), i| {
            got[i].iter().zip(&want[i]).fold((e, s), |(e, s), (y, x)| (e + (y - x).norm_sqr(), s + x.norm_sqr()))
        });
        10.0 * (e / s).log10()
    }

    #[test]
    fn drift_removal_holds_64qam_to_the_burst_end_at_150_ppm() {
        // The longest 64QAM bursts the modem sends (header and payload symbols: 16
        // codewords in narrow mode, 24 in wide), with the sound card's clock 150 ppm
        // off. The box average of the pilots is one-sided over the last symbols and
        // lags the drift there; with the drift removed they are as clean as the rest.
        // (The box average alone fails the edge check: about -19 dB against -35 dB.)
        let m = Modulation::Qam64;
        for (p, nsym) in [(OfdmParams::narrow(), 170), (OfdmParams::wide(), 200)] {
            let edge = TRACK_HALF_WINDOW;
            for ppm in [-150.0, 150.0] {
                let mut ofdm = Ofdm::new(p.clone());
                let data = random_frame(&ofdm, m, nsym, 11);
                let sent = Prng::new(11).bits(nsym * ofdm.data_carriers() * m.bits_per_symbol());
                let mut tx = vec![0.0; 1500];
                // Quiet enough not to clip: clipping alone puts a bit error into the
                // wide frame.
                tx.extend(ofdm.modulate_with_leader_rms(&data, 0.0, 0.05));
                tx.extend(vec![0.0; 2000]);
                let rx = crate::filter::resample_cubic(&tx, 1.0 + ppm * 1e-6);
                let b = ofdm.detect(&rx, 0).at.expect("frame not detected");
                let mut evm = |remove_drift| {
                    ofdm.remove_drift = remove_drift;
                    let f = ofdm.demodulate(&rx, b, nsym).expect("demod failed");
                    let mut bits = Vec::new();
                    f.symbols.iter().flatten().for_each(|s| m.hard_bits(*s, &mut bits));
                    let ok = bits == sent;
                    (evm_db(&f.symbols, &data, nsym - edge..nsym), evm_db(&f.symbols, &data, edge..nsym - edge), ok)
                };
                let (box_edge, box_mid, _) = evm(false);
                let (edge_db, mid_db, ok) = evm(true);
                println!(
                    "{} {ppm} ppm: last {edge} symbols {box_edge:.1} dB with the box average, {edge_db:.1} dB with \
                     drift removal; the rest {box_mid:.1} / {mid_db:.1} dB",
                    p.name
                );
                assert!(ok, "{} {ppm} ppm: bit errors", p.name);
                assert!(edge_db < mid_db + 1.0, "{} {ppm} ppm: edge {edge_db:.1} dB, middle {mid_db:.1} dB", p.name);
            }
        }
    }

    #[test]
    fn drift_estimate_ignores_a_click() {
        // Pilot ratios of a 170-symbol narrow frame drifting at 150 ppm, with noise
        // at about 20 dB SNR, and one symbol hit by a click 40 dB above the noise
        // (20 dB above the pilots).
        let ofdm = Ofdm::new(OfdmParams::narrow());
        let omega = ofdm.pilot_omega();
        let max = DRIFT_MAX_PPM * 1e-6 * ofdm.p.symbol_len() as f32;
        let rate = 150e-6 * ofdm.p.symbol_len() as f32;
        let nsym = 170;
        let mut rng = Prng::new(3);
        // Uniform noise of standard deviation `sd` per component.
        let mut u = move || (rng.next_u32() as f32 / u32::MAX as f32 - 0.5) * 12f32.sqrt();
        let mut noise = |sd: f32| Complex32::new(u() * sd, u() * sd);
        let mut cs: Vec<Vec<Complex32>> = (0..nsym)
            .map(|i| omega.iter().map(|&w| Complex32::from_polar(1.0, -w * rate * i as f32) + noise(0.07)).collect())
            .collect();
        let clean = estimate_drift(&cs, &omega, max);
        for v in cs[60].iter_mut() {
            *v += noise(0.7 * 10.0);
        }
        let (ones, var1) = (vec![1.0; nsym], vec![1.0; omega.len()]);
        let unweighted = drift_rate(&cs, &omega, &ones, &var1, max);
        let weighted = estimate_drift(&cs, &omega, max);
        println!("rate {rate:.5}: clean {clean:.5}, click {weighted:.5} weighted, {unweighted:.5} unweighted");
        assert!((clean - rate).abs() < 0.01 * rate, "clean estimate {clean}");
        // The click is kept out: the estimate hardly moves. (Unweighted it moves by
        // about 0.6 %, which over the frame turns the top pilot by 0.07 rad.)
        assert!((weighted - clean).abs() < 0.002 * rate, "estimate with a click {weighted}, without {clean}");
        // ... which the test can only show if the click does move an unweighted one.
        assert!((unweighted - clean).abs() > 0.004 * rate, "the click hardly moves even {unweighted}");
    }

    /// Pilot ratios of `nsym` symbols drifting at `rate` samples per symbol, no noise.
    fn drifting_pilots(ofdm: &Ofdm, nsym: usize, rate: f32) -> (Vec<Vec<Complex32>>, Vec<f32>) {
        let omega = ofdm.pilot_omega();
        let cs = (0..nsym)
            .map(|i| omega.iter().map(|&w| Complex32::from_polar(1.0, -w * rate * i as f32)).collect())
            .collect();
        (cs, omega)
    }

    #[test]
    fn drift_estimate_at_0_ppm_and_beyond_the_range() {
        let ofdm = Ofdm::new(OfdmParams::narrow());
        let l = ofdm.p.symbol_len() as f32;
        let max = DRIFT_MAX_PPM * 1e-6 * l;
        let (cs, omega) = drifting_pilots(&ofdm, 170, 0.0);
        let r = estimate_drift(&cs, &omega, max);
        assert!(r.abs() < 1e-3 * max, "0 ppm estimated as {r}");
        // 400 ppm, beyond the search: the estimate goes to the near edge of it.
        for ppm in [-400.0f32, 400.0] {
            let (cs, omega) = drifting_pilots(&ofdm, 170, ppm * 1e-6 * l);
            let r = estimate_drift(&cs, &omega, max);
            assert!(r.signum() == ppm.signum() && r.abs() > 0.9 * max, "{ppm} ppm estimated as {r} (range {max})");
        }
    }

    #[test]
    fn header_frames_are_not_searched_for_drift() {
        // A header alone (10 symbols in narrow mode) keeps the box average: the result
        // is the same with drift removal on and off, with either channel estimate. At
        // the threshold it differs.
        let p = OfdmParams::narrow();
        let m = Modulation::Bpsk;
        let mut ofdm = Ofdm::new(p);
        let nsym = DRIFT_MIN_SYMBOLS + 4;
        let data = random_frame(&ofdm, m, nsym, 4);
        let mut tx = vec![0.0; 900];
        tx.extend(ofdm.modulate_with_leader_rms(&data, 0.0, 0.05));
        tx.extend(vec![0.0; 2000]);
        let rx = crate::filter::resample_cubic(&tx, 1.0 + 150e-6);
        let b = ofdm.detect(&rx, 0).at.expect("frame not detected");
        for est in [Estimator::HEADER, Estimator::Smooth] {
            let mut symbols = |remove_drift, n| {
                ofdm.remove_drift = remove_drift;
                ofdm.demodulate_with(&rx, b, n, &[], est).expect("demod failed").symbols
            };
            for n in [10, DRIFT_MIN_SYMBOLS - 1] {
                assert_eq!(symbols(true, n), symbols(false, n), "{est:?}, {n} symbols");
            }
            assert_ne!(symbols(true, DRIFT_MIN_SYMBOLS), symbols(false, DRIFT_MIN_SYMBOLS), "{est:?}");
        }
    }

    #[test]
    fn clipped_frame_still_decodes() {
        for p in [OfdmParams::narrow(), OfdmParams::wide()] {
            let ofdm = Ofdm::new(p);
            let m = Modulation::Qpsk;
            let mut rng = Prng::new(5);
            let bits = rng.bits(20 * ofdm.data_carriers() * m.bits_per_symbol());
            let data: Vec<Vec<Complex32>> = m.map_all(&bits).chunks(ofdm.data_carriers()).map(|c| c.to_vec()).collect();
            let mut rx = vec![0.0; 777];
            rx.extend(ofdm.modulate_with_leader_rms(&data, 0.1, 0.5));
            rx.extend(vec![0.0; 2000]);
            let b = ofdm.detect(&rx, 0).at.expect("frame not detected");
            let frame = ofdm.demodulate(&rx, b, data.len()).expect("demod failed");
            let mut out = Vec::new();
            for s in frame.symbols.iter().flatten() {
                m.hard_bits(*s, &mut out);
            }
            assert_eq!(out, bits, "{}", ofdm.p.name);
            println!("{}: SNR at rms 0.5 without noise {:.1} dB", ofdm.p.name, frame.snr_db);
        }
    }

    /// Audio that is silent except for `n` samples at `at`, which correlate `c` with
    /// preamble B's template (the rest of their energy is noise at right angles to it).
    fn audio_correlating(ofdm: &Ofdm, c: f32, at: usize) -> Vec<f32> {
        let t = &ofdm.pre_b_hp;
        let dot = |a: &[f32], b: &[f32]| a.iter().zip(b).map(|(x, y)| x * y).sum::<f32>();
        let tt = dot(t, t);
        let mut rng = Prng::new(7);
        let mut u: Vec<f32> = t.iter().map(|_| rng.bpsk()).collect();
        let along = dot(&u, t) / tt;
        u.iter_mut().zip(t).for_each(|(u, t)| *u -= along * t);
        let scale = (1.0 - c * c).sqrt() * (tt / dot(&u, &u)).sqrt();
        let mut x = vec![0.0; at];
        x.extend(t.iter().zip(&u).map(|(t, u)| c * t + scale * u));
        x.extend(vec![0.0; 4 * ofdm.p.symbol_len()]);
        x
    }

    /// Preamble B is taken within a cyclic prefix of where the plateau puts it at a
    /// correlation of [`MIN_PREAMBLE_CORR`], but further off only at a higher one: 0.42,
    /// the most a plateau that was not a frame's reached out there when
    /// [`MIN_FAR_PREAMBLE_CORR`] was chosen, is not enough.
    #[test]
    fn preamble_b_far_from_the_plateau_needs_a_higher_correlation() {
        for p in [OfdmParams::narrow(), OfdmParams::wide()] {
            let ofdm = Ofdm::new(p);
            let (name, ncp) = (ofdm.p.name, ofdm.p.ncp);
            let at = 5000;
            let found = |c: f32, expected: usize| {
                ofdm.preamble_b_peaks(&audio_correlating(&ofdm, c, at), &ofdm.pre_b_hp, expected).confirmed()
            };
            for expected in [at - ncp, at, at + ncp] {
                assert_eq!(found(0.35, expected), Some(at), "{name}: 0.35 near, expected {expected}");
            }
            // Two prefixes off at least: just past one, the peak's shoulder is within it.
            let span = FINE_TIMING_SPAN_NCP * ncp;
            for expected in [at - span, at - 2 * ncp, at + 2 * ncp, at + span] {
                assert_eq!(found(0.42, expected), None, "{name}: 0.42 far, expected {expected}");
                assert_eq!(found(0.5, expected), Some(at), "{name}: 0.5 far, expected {expected}");
            }
            assert_eq!(found(0.9, at + span + ncp), None, "{name}: outside the search");
        }
    }

    /// Preamble B's peak has shoulders: a sample or two off, the correlation is still
    /// far above [`MIN_FAR_PREAMBLE_CORR`]. With the peak just within a cyclic prefix
    /// of where the plateau puts it, the shoulder beyond the prefix is not taken for it.
    #[test]
    fn a_shoulder_far_from_the_plateau_does_not_beat_the_peak() {
        for p in [OfdmParams::narrow(), OfdmParams::wide()] {
            let ofdm = Ofdm::new(p);
            let (name, ncp) = (ofdm.p.name, ofdm.p.ncp);
            let at = 5000;
            let x = audio_correlating(&ofdm, 1.0, at);
            for expected in [at - ncp, at + ncp] {
                let peaks = ofdm.preamble_b_peaks(&x, &ofdm.pre_b_hp, expected);
                assert_eq!(peaks.near.1, at, "{name}");
                // The case is the one meant only if the shoulder would pass on its own.
                assert!(peaks.far.0 >= MIN_FAR_PREAMBLE_CORR, "{name}: shoulder {}", peaks.far.0);
                assert_eq!(peaks.confirmed(), Some(at), "{name}, expected {expected}");
            }
        }
    }

    /// A peak just outside the search is not seen, but its shoulder just inside can
    /// pass for it. What is then taken is within the quarter prefix that timing is
    /// allowed to be off by.
    #[test]
    fn a_peak_just_outside_the_search_is_not_taken_far_from_where_it_is() {
        for p in [OfdmParams::narrow(), OfdmParams::wide()] {
            let ofdm = Ofdm::new(p);
            let (name, ncp) = (ofdm.p.name, ofdm.p.ncp);
            let at = 5000;
            let x = audio_correlating(&ofdm, 1.0, at);
            let mut taken = 0;
            for outside in 1..=ncp {
                for expected in [at - FINE_TIMING_SPAN_NCP * ncp - outside, at + FINE_TIMING_SPAN_NCP * ncp + outside] {
                    if let Some(b) = ofdm.preamble_b_peaks(&x, &ofdm.pre_b_hp, expected).confirmed() {
                        taken += 1;
                        assert!(b.abs_diff(at) <= ncp / 4, "{name}: peak {outside} outside, taken at {b}");
                    }
                }
            }
            // The case is the one meant only if a shoulder is taken at all.
            assert!(taken > 0, "{name}");
        }
    }

    #[test]
    #[should_panic(expected = "cyclic prefix is too long")]
    fn a_cyclic_prefix_the_preamble_b_search_cannot_cover_is_refused() {
        // 3/8 of the FFT length: just over the 4/11 the search covers.
        let p = OfdmParams::wide();
        Ofdm::new(OfdmParams { ncp: 3 * p.nfft / 8, ..p });
    }

    #[test]
    #[should_panic(expected = "have 3 pilots: the header's channel fit needs more than 4")]
    fn too_few_pilots_for_the_header_fit_are_refused() {
        // Carriers 0, 6 and 12 are the pilots, fewer than the fit's order; the
        // message must name both numbers, which a count equal to the order would
        // not tell apart.
        Ofdm::new(OfdmParams { num_carriers: 13, ..OfdmParams::wide() });
    }

    #[test]
    #[should_panic(expected = "have 4 pilots")]
    fn as_many_pilots_as_the_header_fits_order_are_refused() {
        // Carriers 0, 6, 12 and 18.
        Ofdm::new(OfdmParams { num_carriers: 19, ..OfdmParams::wide() });
    }

    #[test]
    fn the_fewest_pilots_the_header_fit_takes_are_taken() {
        // Carriers 0, 6, 12, 18 and 19.
        Ofdm::new(OfdmParams { num_carriers: 20, ..OfdmParams::wide() });
    }
}
