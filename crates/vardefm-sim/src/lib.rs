//! FM radio channel simulator.
//!
//! Models what happens to modem audio between two FM radios:
//! TX audio filtering, pre-emphasis, deviation limiting, the FM modulator, RF noise,
//! the IF filter, the discriminator (including threshold "clicks" at low signal),
//! de-emphasis, RX audio filtering, squelch, TX key-up delay, sound-card clock offset,
//! and optionally a CTCSS tone on the carrier.
//! Optionally, fading is applied to the carrier before the noise and the IF filter:
//! flat Rayleigh or Rician fading ("picket fencing" on a mobile or portable path), or
//! frequency-selective multipath from a tapped delay line (COST-207 profiles or custom
//! taps), whose delayed rays distort the discriminator output.

use num_complex::{Complex32, Complex64};
use rand::rngs::StdRng;
use rand::{Rng, SeedableRng};
use rand_distr::{Distribution, Normal};
use std::f32::consts::PI;
use std::fmt;
use std::str::FromStr;
use vardefm_dsp::filter::{design_lowpass_fir, fir_complex, resample_cubic, Chain, FirstOrder};

/// One path of a tapped delay line.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tap {
    /// Delay in microseconds.
    pub delay_us: f32,
    /// Mean power in dB, relative to the other taps. The powers are normalised to a sum
    /// of 1 when used, and `FmChannelConfig::cnr_db` is the CNR of that sum. When the
    /// taps fade that is the mean received CNR; taps with fixed phases can cancel, and
    /// the received carrier is then weaker (28 dB at the notch of two antiphase taps
    /// 0.5 dB apart).
    pub power_db: f32,
    /// Rician K-factor in dB: power of the direct component over the scattered power.
    /// None = Rayleigh. Infinity = no scattered part: a fixed amplitude, which still
    /// turns at the direct component's Doppler shift.
    pub k_db: Option<f32>,
    /// Start phase of the direct component in degrees. Needs `k_db`; None = random per seed.
    pub phase_deg: Option<f32>,
}

impl Tap {
    pub const fn rayleigh(delay_us: f32, power_db: f32) -> Self {
        Self { delay_us, power_db, k_db: None, phase_deg: None }
    }
}

/// K-factor of the first `ra4` tap: 0.87 / 0.13, from 3GPP TS 45.005 annex C.2 (RICE
/// spectrum, A1 = 0.87 direct and A0 = 0.13 scattered for the four-tap RA model).
/// Both 45.005 and COST 207 say the total multipath contribution equals the direct
/// path. That holds for the scattered power of all four taps together
/// (0.13 + 0.63 + 0.10 + 0.01 = 0.87), not for the first tap alone. COST 207's own
/// coefficients (0.41 and 0.91) do not satisfy it.
const RA_K_DB: f32 = 8.26;

/// Named tap profiles from the COST 207 final report (EUR 12160, annex 1, section
/// 2.4.4): `tu6` is table 2.4.2d, `bu6` 2.4.3c, `ra4` 2.4.1a and `ht6` 2.4.4c.
/// Every tap has the Jakes spectrum instead of COST 207's Gauss spectra, which the
/// report allows as the worst case of time variance. The direct path of `ra4` has the
/// Doppler shift of a random angle, within the Doppler, instead of COST 207's fixed
/// 0.7 times the Doppler.
pub const PRESETS: [(&str, &[Tap]); 4] = [
    (
        "tu6",
        &[
            Tap::rayleigh(0.0, -3.0),
            Tap::rayleigh(0.2, 0.0),
            Tap::rayleigh(0.5, -2.0),
            Tap::rayleigh(1.6, -6.0),
            Tap::rayleigh(2.3, -8.0),
            Tap::rayleigh(5.0, -10.0),
        ],
    ),
    (
        "bu6",
        &[
            Tap::rayleigh(0.0, -3.0),
            Tap::rayleigh(0.4, 0.0),
            Tap::rayleigh(1.0, -3.0),
            Tap::rayleigh(1.6, -5.0),
            Tap::rayleigh(5.0, -2.0),
            Tap::rayleigh(6.6, -4.0),
        ],
    ),
    (
        "ra4",
        &[
            Tap { k_db: Some(RA_K_DB), ..Tap::rayleigh(0.0, 0.0) },
            Tap::rayleigh(0.2, -2.0),
            Tap::rayleigh(0.4, -10.0),
            Tap::rayleigh(0.6, -20.0),
        ],
    ),
    (
        "ht6",
        &[
            Tap::rayleigh(0.0, 0.0),
            Tap::rayleigh(0.2, -2.0),
            Tap::rayleigh(0.4, -4.0),
            Tap::rayleigh(0.6, -7.0),
            Tap::rayleigh(15.0, -6.0),
            Tap::rayleigh(17.2, -12.0),
        ],
    ),
];

/// Fading of the RF carrier: a moving station sees the sum of many reflections whose
/// Doppler shifts spread up to `doppler_hz`. Each tap of the delay line fades
/// independently, with the same Doppler. One tap at 0 us is flat fading.
///
/// Each tap's gain comes from a sum of sinusoids (Zheng and Xiao's model, Clarke/Jakes
/// spectrum), with phases drawn from the channel seed. It is computed at 1 kHz and
/// interpolated with a Catmull-Rom cubic.
#[derive(Clone, Debug, PartialEq)]
pub struct Fading {
    /// Maximum Doppler shift in Hz (speed / wavelength: 50 km/h on 2 m is about 7 Hz,
    /// 100 km/h on 70 cm about 40 Hz). At most `MAX_DOPPLER_HZ`.
    pub doppler_hz: f32,
    /// The delay line, in any order. Tap powers are relative to each other.
    pub taps: Vec<Tap>,
}

/// Rate at which the tap gains are computed.
const GAIN_RATE_HZ: f64 = 1000.0;
/// A tenth of the gain rate, so the cubic interpolation's images stay far below the fade.
/// (Above half of it a fade would alias to a slower one without notice.)
pub const MAX_DOPPLER_HZ: f32 = (GAIN_RATE_HZ / 10.0) as f32;
/// Sinusoids per quadrature component of the scattered part.
const FADING_SINUSOIDS: usize = 16;
/// Length and Kaiser window of the fractional-delay FIR.
const DELAY_TAPS: usize = 16;
const DELAY_BETA: f64 = 6.0;

const USAGE: &str = "fading must be rayleigh:<doppler Hz>, rician:<doppler Hz>:<K dB>, \
     tu6|bu6|ra4|ht6:<doppler Hz> or taps:<doppler Hz>:<delay us>/<power dB>[/<K dB>[/<phase deg>]],...";

impl Fading {
    pub fn rayleigh(doppler_hz: f32) -> Self {
        Self { doppler_hz, taps: vec![Tap::rayleigh(0.0, 0.0)] }
    }

    /// `k_db`: K-factor in dB.
    pub fn rician(doppler_hz: f32, k_db: f32) -> Self {
        Self { doppler_hz, taps: vec![Tap { k_db: Some(k_db), ..Tap::rayleigh(0.0, 0.0) }] }
    }

    /// One of `PRESETS` by name.
    pub fn preset(name: &str, doppler_hz: f32) -> Option<Self> {
        PRESETS.iter().find(|(n, _)| *n == name).map(|(_, taps)| Self { doppler_hz, taps: taps.to_vec() })
    }

    pub fn validate(&self) -> Result<(), String> {
        let d = self.doppler_hz;
        if !(d.is_finite() && (0.0..=MAX_DOPPLER_HZ).contains(&d)) {
            return Err(format!("fading Doppler {d} Hz: must be between 0 and {MAX_DOPPLER_HZ} Hz"));
        }
        if self.taps.is_empty() {
            return Err("fading needs at least one tap".into());
        }
        for t in &self.taps {
            if !(t.delay_us.is_finite() && t.delay_us >= 0.0 && t.power_db.is_finite()) {
                return Err(format!("fading tap {t:?}: delay must be >= 0 and power finite"));
            }
            // K = -inf would be Rayleigh spelt differently, so it is refused.
            if t.k_db.is_some_and(|k| k.is_nan() || k == f32::NEG_INFINITY) {
                return Err(format!("fading tap {t:?}: K must be finite or inf"));
            }
            if t.phase_deg.is_some_and(|p| t.k_db.is_none() || !p.is_finite()) {
                return Err(format!("fading tap {t:?}: a phase needs a K and must be finite"));
            }
        }
        Ok(())
    }

    /// Amplitude of each tap, normalised to a total power of 1.
    fn amplitudes(&self) -> Vec<f64> {
        // Relative to the strongest tap, so that no finite power overflows or underflows
        // the sum.
        let max = self.taps.iter().map(|t| t.power_db).fold(f32::NEG_INFINITY, f32::max) as f64;
        let p: Vec<f64> = self.taps.iter().map(|t| 10f64.powf((t.power_db as f64 - max) / 10.0)).collect();
        let sum: f64 = p.iter().sum();
        p.iter().map(|p| (p / sum).sqrt()).collect()
    }

    /// The generator of tap `tap`. Each tap has its own stream, so the noise samples do
    /// not change when fading is enabled; tap 0 keeps the stream of the flat fading
    /// it generalises.
    fn generator(&self, tap: usize, fs: f32, seed: u64) -> TapGen {
        let stream = seed ^ 0xFAD1_9000_0000_0001 ^ (tap as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15);
        TapGen::new(&self.taps[tap], 2.0 * std::f64::consts::PI * self.doppler_hz as f64 / fs as f64, stream)
    }

    /// Complex gain of tap `tap` for `n` samples at `fs`, seeded by `seed`, scaled to
    /// the tap's normalised power.
    pub fn gains(&self, tap: usize, fs: f32, n: usize, seed: u64) -> Vec<Complex32> {
        if let Err(e) = self.validate() {
            panic!("{e}");
        }
        self.interpolated_gains(tap, self.amplitudes()[tap], fs, n, seed)
    }

    /// `gains` for a validated `Fading`, given the tap's normalised amplitude.
    fn interpolated_gains(&self, tap: usize, amp: f64, fs: f32, n: usize, seed: u64) -> Vec<Complex32> {
        let gen = self.generator(tap, fs, seed);
        let step = fs as f64 / GAIN_RATE_HZ;
        // Knots at -1 .. last + 2 steps, for the cubic's four points around each sample.
        let knots = (n as f64 / step) as usize + 3;
        let g: Vec<Complex64> = (0..=knots).map(|k| gen.at((k as f64 - 1.0) * step) * amp).collect();
        (0..n)
            .map(|i| {
                let x = i as f64 / step;
                let k = x as usize;
                let u = x - k as f64;
                let (p0, p1, p2, p3) = (g[k], g[k + 1], g[k + 2], g[k + 3]);
                let z = p1
                    + ((p2 - p0) * u
                        + (p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3) * (u * u)
                        + (p1 * 3.0 - p0 - p2 * 3.0 + p3) * (u * u * u))
                        * 0.5;
                Complex32::new(z.re as f32, z.im as f32)
            })
            .collect()
    }

    /// The RF stage: the sum over taps of the delayed carrier times the tap's gain.
    /// Delayed samples before the start of `carrier` are zero; those past its end are lost.
    pub fn apply(&self, fs: f32, carrier: &[Complex32], seed: u64) -> Vec<Complex32> {
        if let Err(e) = self.validate() {
            panic!("{e}");
        }
        let mut out = vec![Complex32::new(0.0, 0.0); carrier.len()];
        for (i, (tap, amp)) in self.taps.iter().zip(self.amplitudes()).enumerate() {
            let g = self.interpolated_gains(i, amp, fs, carrier.len(), seed);
            add_delayed(&mut out, carrier, tap.delay_us as f64 * 1e-6 * fs as f64, &g);
        }
        out
    }
}

/// The fading process of one tap, with unit mean power.
struct TapGen {
    /// (frequency in rad/sample, phase) for each sinusoid of the I and Q parts.
    comps: Vec<(f64, f64)>,
    scatter: f64,
    los: f64,
    los_w: f64,
    los_phase: f64,
}

impl TapGen {
    /// `wd`: maximum Doppler in rad/sample.
    fn new(tap: &Tap, wd: f64, seed: u64) -> Self {
        let mut rng = StdRng::seed_from_u64(seed);
        let mut uniform = |scale: f64| rng.gen::<f64>() * scale;
        let tau = 2.0 * std::f64::consts::PI;
        let theta = uniform(tau) - std::f64::consts::PI;
        let mut comps = Vec::with_capacity(2 * FADING_SINUSOIDS);
        for m in 1..=FADING_SINUSOIDS {
            let alpha = (tau * m as f64 - std::f64::consts::PI + theta) / (4 * FADING_SINUSOIDS) as f64;
            comps.push((wd * alpha.cos(), uniform(tau)));
            comps.push((wd * alpha.sin(), uniform(tau)));
        }
        let n = FADING_SINUSOIDS as f64;
        // Rayleigh is K = 0. Written so that K = inf gives (0, 1), not inf / inf.
        let k = tap.k_db.map_or(0.0, |k| 10f64.powf(k as f64 / 10.0));
        let (scatter, los) = ((1.0 / (n * (1.0 + k))).sqrt(), (1.0 / (1.0 + 1.0 / k)).sqrt());
        let (los_w, random_phase) = (wd * uniform(tau).cos(), uniform(tau));
        let los_phase = tap.phase_deg.map_or(random_phase, |p| (p as f64).to_radians());
        Self { comps, scatter, los, los_w, los_phase }
    }

    /// Gain at time `t` in samples.
    fn at(&self, t: f64) -> Complex64 {
        let (mut re, mut im) = (0.0, 0.0);
        if self.scatter > 0.0 {
            for pair in self.comps.chunks(2) {
                re += (pair[0].0 * t + pair[0].1).cos();
                im += (pair[1].0 * t + pair[1].1).cos();
            }
        }
        let (s, c) = (self.los_w * t + self.los_phase).sin_cos();
        Complex64::new(self.scatter * re + self.los * c, self.scatter * im + self.los * s)
    }
}

/// Adds `x` delayed by `d` samples, times `gain`, to `out`: a whole-sample shift, then a
/// Kaiser-windowed sinc for the fraction. The output follows an IF filter, so the delay
/// only has to be accurate inside the IF passband (a third of Nyquist), and the FIR's
/// accuracy depends on the fraction alone. Samples delayed past the end of `out` are lost.
fn add_delayed(out: &mut [Complex32], x: &[Complex32], d: f64, gain: &[Complex32]) {
    let whole = d.floor();
    let frac = d - whole;
    let filtered;
    // out[n] += gain[n] * src[n - lag]
    let (src, lag) = if frac == 0.0 {
        (x, whole as i64)
    } else {
        let mut padded = x.to_vec();
        padded.resize(x.len() + DELAY_TAPS, Complex32::new(0.0, 0.0));
        filtered = fir_complex(&fractional_delay(frac), &padded);
        // The FIR also delays by its centre tap.
        (&filtered[..], whole as i64 - (DELAY_TAPS / 2 - 1) as i64)
    };
    let len = out.len() as i64;
    let (first, end) = (lag.clamp(0, len), lag.saturating_add(src.len() as i64).clamp(0, len));
    for n in first as usize..end as usize {
        out[n] += gain[n] * src[(n as i64 - lag) as usize];
    }
}

/// FIR taps that delay by `DELAY_TAPS / 2 - 1 + frac` samples, with unit gain at DC.
fn fractional_delay(frac: f64) -> Vec<f32> {
    let mid = (DELAY_TAPS / 2 - 1) as f64;
    let half = DELAY_TAPS as f64 / 2.0;
    let i0 = |v: f64| {
        let (mut sum, mut term) = (1.0, 1.0);
        for k in 1..30 {
            term *= (v / (2.0 * k as f64)).powi(2);
            sum += term;
        }
        sum
    };
    let h: Vec<f64> = (0..DELAY_TAPS)
        .map(|m| {
            let t = m as f64 - mid - frac;
            let sinc = if t == 0.0 { 1.0 } else { (std::f64::consts::PI * t).sin() / (std::f64::consts::PI * t) };
            sinc * i0(DELAY_BETA * (1.0 - (t / half).powi(2)).max(0.0).sqrt()) / i0(DELAY_BETA)
        })
        .collect();
    let sum: f64 = h.iter().sum();
    h.iter().map(|&v| (v / sum) as f32).collect()
}

impl fmt::Display for Fading {
    /// The shortest form that parses back to the same `Fading`.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let d = self.doppler_hz;
        if let Some((name, _)) = PRESETS.iter().find(|(_, taps)| *taps == self.taps.as_slice()) {
            return write!(f, "{name}:{d}");
        }
        if let [t] = self.taps.as_slice() {
            if t.delay_us == 0.0 && t.power_db == 0.0 && t.phase_deg.is_none() {
                return match t.k_db {
                    None => write!(f, "rayleigh:{d}"),
                    Some(k) => write!(f, "rician:{d}:{k}"),
                };
            }
        }
        write!(f, "taps:{d}:")?;
        for (i, t) in self.taps.iter().enumerate() {
            write!(f, "{}{}/{}", if i > 0 { "," } else { "" }, t.delay_us, t.power_db)?;
            if let Some(k) = t.k_db {
                write!(f, "/{k}")?;
            }
            if let Some(p) = t.phase_deg {
                write!(f, "/{p}")?;
            }
        }
        Ok(())
    }
}

/// `rayleigh:<doppler Hz>`, `rician:<doppler Hz>:<K dB>`, a preset as `<name>:<doppler Hz>`,
/// or `taps:<doppler Hz>:<delay us>/<power dB>[/<K dB>[/<phase deg>]],...`.
/// K may be `inf`.
impl FromStr for Fading {
    type Err = String;

    fn from_str(s: &str) -> Result<Self, String> {
        let num = |p: &str| p.parse::<f32>().map_err(|e| format!("bad number {p:?} in fading spec: {e}"));
        let fading = match s.split(':').collect::<Vec<_>>().as_slice() {
            ["rayleigh", d] => Self::rayleigh(num(d)?),
            ["rician", d, k] => Self::rician(num(d)?, num(k)?),
            ["taps", d, list] => {
                let taps = list
                    .split(',')
                    .map(|t| match t.split('/').collect::<Vec<_>>().as_slice() {
                        [delay, power, rest @ ..] if rest.len() <= 2 => Ok(Tap {
                            delay_us: num(delay)?,
                            power_db: num(power)?,
                            k_db: rest.first().map(|k| num(k)).transpose()?,
                            phase_deg: rest.get(1).map(|p| num(p)).transpose()?,
                        }),
                        _ => Err(format!("bad fading tap {t:?}: {USAGE}")),
                    })
                    .collect::<Result<_, _>>()?;
                Self { doppler_hz: num(d)?, taps }
            }
            [name, d] => Self::preset(name, num(d)?).ok_or(USAGE)?,
            _ => return Err(USAGE.into()),
        };
        fading.validate()?;
        Ok(fading)
    }
}

#[derive(Clone, Debug)]
pub struct FmChannelConfig {
    pub fs: f32,
    /// Peak deviation in Hz for audio amplitude 1.0.
    pub deviation_hz: f32,
    /// TX pre-emphasis time constant in microseconds (None for the flat data port).
    pub tx_emphasis_us: Option<f32>,
    /// RX de-emphasis time constant in microseconds. A radio whose value differs from
    /// `tx_emphasis_us` passes the modem audio with a tilted response.
    pub rx_emphasis_us: Option<f32>,
    /// TX audio passband in Hz.
    pub tx_band: (f32, f32),
    /// RX audio passband in Hz.
    pub rx_band: (f32, f32),
    /// IF filter bandwidth in Hz (two-sided).
    pub if_bandwidth_hz: f32,
    /// Carrier-to-noise ratio in the IF bandwidth, dB. None = no noise.
    pub cnr_db: Option<f32>,
    /// Fading of the carrier, flat or multipath (None = static channel). `cnr_db` is
    /// then the CNR of the summed tap powers (see `Tap::power_db`).
    pub fading: Option<Fading>,
    /// Deviation limiter: audio is clipped at this level after pre-emphasis.
    pub clip_level: f32,
    /// Time from PTT until the carrier is up and the receiver unsquelches.
    pub keyup_delay_s: f32,
    /// Noise burst heard after the carrier drops.
    pub squelch_tail_s: f32,
    /// Receiver clock error relative to the transmitter, in ppm.
    pub clock_offset_ppm: f32,
    pub lead_silence_s: f32,
    pub trail_silence_s: f32,
    pub seed: u64,
    /// CTCSS tone on the carrier, None for none.
    pub ctcss: Option<Ctcss>,
}

/// A CTCSS tone, added at the modulator after the transmit audio chain and the
/// deviation limiter, as a radio's tone encoder does. It runs while the carrier is up.
#[derive(Clone, Debug)]
pub struct Ctcss {
    pub hz: f32,
    /// Peak deviation of the tone in Hz.
    pub deviation_hz: f32,
    /// Phase at carrier up, radians.
    pub phase: f32,
}

impl FmChannelConfig {
    /// Mic/speaker path of a typical 12.5 kHz FM voice radio.
    pub fn narrow() -> Self {
        Self {
            fs: 48_000.0,
            deviation_hz: 2_500.0,
            tx_emphasis_us: Some(750.0),
            rx_emphasis_us: Some(750.0),
            tx_band: (300.0, 3_000.0),
            rx_band: (300.0, 3_000.0),
            if_bandwidth_hz: 11_000.0,
            cnr_db: None,
            fading: None,
            clip_level: 1.0,
            keyup_delay_s: 0.05,
            squelch_tail_s: 0.1,
            clock_offset_ppm: 0.0,
            lead_silence_s: 0.2,
            trail_silence_s: 0.2,
            seed: 1,
            ctcss: None,
        }
    }

    /// Flat 9600-baud data port path.
    pub fn wide() -> Self {
        Self {
            tx_emphasis_us: None,
            rx_emphasis_us: None,
            deviation_hz: 3_000.0,
            tx_band: (20.0, 7_000.0),
            rx_band: (20.0, 7_000.0),
            if_bandwidth_hz: 16_000.0,
            ..Self::narrow()
        }
    }

    pub fn by_name(name: &str) -> Option<Self> {
        match name {
            "narrow" => Some(Self::narrow()),
            "wide" => Some(Self::wide()),
            _ => None,
        }
    }
}

/// Pass one transmission (audio at `cfg.fs`, full scale = peak deviation) through the channel.
pub fn transmit(cfg: &FmChannelConfig, audio: &[f32]) -> Vec<f32> {
    let fs = cfg.fs;
    for (name, us) in [("tx_emphasis_us", cfg.tx_emphasis_us), ("rx_emphasis_us", cfg.rx_emphasis_us)] {
        assert!(us.is_none_or(|us| us.is_finite() && us > 0.0), "{name} {us:?}: must be a positive time constant");
    }
    if let Some(t) = &cfg.ctcss {
        // A NaN here would make the FM phase NaN for the rest of the carrier.
        assert!(t.hz.is_finite() && t.hz > 0.0 && t.hz < fs / 2.0, "CTCSS {} Hz: must be between 0 and fs/2", t.hz);
        assert!(t.deviation_hz.is_finite() && t.deviation_hz >= 0.0, "CTCSS deviation {} Hz", t.deviation_hz);
        assert!(t.phase.is_finite(), "CTCSS phase {}", t.phase);
    }
    let lead = (cfg.lead_silence_s * fs) as usize;
    let trail = (cfg.trail_silence_s * fs) as usize;
    let keyup = (cfg.keyup_delay_s * fs) as usize;
    let tail = (cfg.squelch_tail_s * fs) as usize;
    let total = lead + audio.len() + trail;
    let carrier = lead..lead + audio.len();

    // --- Transmitter audio chain ---
    let mut tx_chain = Chain::bandpass4(fs, cfg.tx_band.0, cfg.tx_band.1);
    let mut pre = cfg.tx_emphasis_us.map(|us| FirstOrder::preemphasis(fs, us * 1e-6));
    let mut tx_audio = vec![0f32; total];
    for (i, &x) in audio.iter().enumerate() {
        let mut v = x;
        if let Some(p) = &mut pre {
            v = p.process(v);
        }
        v = v.clamp(-cfg.clip_level, cfg.clip_level);
        tx_audio[lead + i] = tx_chain.process(v);
    }
    if let Some(t) = &cfg.ctcss {
        let a = (t.deviation_hz / cfg.deviation_hz) as f64;
        let w = 2.0 * std::f64::consts::PI * t.hz as f64 / fs as f64;
        for (i, v) in tx_audio[carrier.clone()].iter_mut().enumerate() {
            *v += (a * (w * i as f64 + t.phase as f64).sin()) as f32;
        }
    }

    // --- FM modulator, fading, RF noise ---
    let mut phase = 0f32;
    let k = 2.0 * PI * cfg.deviation_hz / fs;
    let mut clean: Vec<Complex32> = tx_audio[carrier.clone()]
        .iter()
        .map(|&a| {
            phase = (phase + k * a) % (2.0 * PI);
            Complex32::from_polar(1.0, phase)
        })
        .collect();
    if let Some(f) = &cfg.fading {
        clean = f.apply(fs, &clean, cfg.seed);
    }
    let mut rng = StdRng::seed_from_u64(cfg.seed);
    let sigma = cfg.cnr_db.map(|c| (10f32.powf(-c / 10.0) * fs / cfg.if_bandwidth_hz / 2.0).sqrt());
    let normal = Normal::new(0.0f32, 1.0).unwrap();
    let rf: Vec<Complex32> = (0..total)
        .map(|i| {
            let mut z = if carrier.contains(&i) { clean[i - carrier.start] } else { Complex32::new(0.0, 0.0) };
            if let Some(s) = sigma {
                z += Complex32::new(normal.sample(&mut rng), normal.sample(&mut rng)) * s;
            } else if !carrier.contains(&i) {
                // A tiny noise floor keeps the discriminator defined with no carrier.
                z += Complex32::new(normal.sample(&mut rng), normal.sample(&mut rng)) * 1e-3;
            }
            z
        })
        .collect();

    // --- Receiver: IF filter, discriminator, de-emphasis, audio filter ---
    let taps = design_lowpass_fir(129, cfg.if_bandwidth_hz / 2.0, fs);
    let delay = taps.len() / 2;
    let iff = fir_complex(&taps, &rf);
    let mut de = cfg.rx_emphasis_us.map(|us| FirstOrder::deemphasis(fs, us * 1e-6));
    let mut rx_chain = Chain::bandpass4(fs, cfg.rx_band.0, cfg.rx_band.1);
    let scale = fs / (2.0 * PI * cfg.deviation_hz);
    let mut out = vec![0f32; total];
    let mut prev = Complex32::new(1.0, 0.0);
    for i in 0..total {
        let z = iff[(i + delay).min(total - 1)];
        let mut v = (z * prev.conj()).arg() * scale;
        prev = z;
        if let Some(d) = &mut de {
            v = d.process(v);
        }
        out[i] = rx_chain.process(v);
    }

    // --- Squelch: closed until the carrier is up, open for a short tail afterwards ---
    let open = carrier.start + keyup..carrier.end + tail;
    for (i, v) in out.iter_mut().enumerate() {
        if !open.contains(&i) {
            *v = 0.0;
        }
    }

    if cfg.clock_offset_ppm != 0.0 {
        out = resample_cubic(&out, 1.0 + cfg.clock_offset_ppm as f64 * 1e-6);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clean_tone_passes_through() {
        let cfg = FmChannelConfig { lead_silence_s: 0.0, keyup_delay_s: 0.0, ..FmChannelConfig::narrow() };
        let tone: Vec<f32> = (0..48_000).map(|i| 0.3 * (2.0 * PI * 1000.0 * i as f32 / 48_000.0).sin()).collect();
        let out = transmit(&cfg, &tone);
        let peak = out[24_000..40_000].iter().fold(0f32, |m, v| m.max(v.abs()));
        assert!((peak - 0.3).abs() < 0.05, "peak {peak}");
    }

    /// Received amplitude of `f` Hz in `out[range]`, by correlation.
    fn amplitude(out: &[f32], range: std::ops::Range<usize>, f: f32, fs: f32) -> f64 {
        let w = 2.0 * std::f64::consts::PI * f as f64 / fs as f64;
        let (c, s) = range.clone().fold((0.0, 0.0), |(c, s), i| {
            let ph = w * i as f64;
            (c + out[i] as f64 * ph.cos(), s + out[i] as f64 * ph.sin())
        });
        2.0 * f64::hypot(c, s) / range.len() as f64
    }

    #[test]
    fn ctcss_tone_arrives_at_its_deviation() {
        let base = FmChannelConfig { lead_silence_s: 0.0, keyup_delay_s: 0.0, ..FmChannelConfig::wide() };
        for (hz, dev) in [(67.0, 300.0), (254.1, 750.0)] {
            let cfg = FmChannelConfig { ctcss: Some(Ctcss { hz, deviation_hz: dev, phase: 1.0 }), ..base.clone() };
            let out = transmit(&cfg, &vec![0.0; 48_000]);
            let got = amplitude(&out, 12_000..44_000, hz, cfg.fs);
            let want = (dev / cfg.deviation_hz) as f64;
            assert!((got / want - 1.0).abs() < 0.1, "{hz} Hz: amplitude {got:.4}, want {want:.4}");
        }
    }

    #[test]
    fn emphasis_mismatch_tilts_the_response() {
        // dB of 2 kHz over 500 Hz, for one emphasis setting. 750 us pre-emphasis
        // lifts 2 kHz about 11.3 dB more than 500 Hz; de-emphasis takes it off.
        let tilt = |tx: Option<f32>, rx: Option<f32>| {
            let cfg = FmChannelConfig {
                lead_silence_s: 0.0,
                keyup_delay_s: 0.0,
                tx_emphasis_us: tx,
                rx_emphasis_us: rx,
                ..FmChannelConfig::narrow()
            };
            let level = |f: f32| {
                let tone: Vec<f32> = (0..48_000).map(|i| 0.02 * (2.0 * PI * f * i as f32 / 48_000.0).sin()).collect();
                amplitude(&transmit(&cfg, &tone), 12_000..44_000, f, cfg.fs)
            };
            20.0 * (level(2000.0) / level(500.0)).log10()
        };
        let us = Some(750.0);
        let matched = tilt(us, us);
        let pre_only = tilt(us, None) - matched;
        let de_only = tilt(None, us) - matched;
        assert!((pre_only - 11.3).abs() < 1.5, "tx pre-emphasis only: {pre_only:+.1} dB");
        assert!((de_only + 11.3).abs() < 1.5, "rx de-emphasis only: {de_only:+.1} dB");
    }

    #[test]
    #[should_panic(expected = "CTCSS")]
    fn a_nan_ctcss_tone_is_refused() {
        let ctcss = Some(Ctcss { hz: f32::NAN, deviation_hz: 300.0, phase: 0.0 });
        transmit(&FmChannelConfig { ctcss, ..FmChannelConfig::wide() }, &[0.0; 100]);
    }

    // The gains are generated at a fixed 1 kHz, so their statistics do not depend on the
    // sample rate; the statistics tests run at 4.8 kHz for a tenth of the work.
    const STAT_FS: f32 = 4_800.0;
    const STAT_LEN: usize = 48_000;

    /// Mean power and the fraction of time more than 10 dB below it.
    fn fade_stats(f: &Fading, seeds: std::ops::Range<u64>) -> (f32, f32) {
        let (mut power, mut deep, mut n) = (0.0, 0, 0);
        for seed in seeds {
            for g in f.gains(0, STAT_FS, STAT_LEN, seed) {
                let p = g.norm_sqr();
                power += p;
                deep += (p < 0.1) as usize;
                n += 1;
            }
        }
        (power / n as f32, deep as f32 / n as f32)
    }

    #[test]
    fn rayleigh_and_rician_fade_depth() {
        // 10 s at 20 Hz: 200 Doppler periods per seed. P(|g|^2 < 0.1) is
        // 1 - exp(-0.1) = 9.5% for Rayleigh; for Rician it is the noncentral
        // chi-square CDF: 7.3 % at K = 0 dB, 1.6 % at 6 dB, 0.07 % at 10 dB. The
        // tolerances separate each K from its neighbours (3 dB: 4.6 %, 13 dB: 0.0002 %).
        for (f, want, tol) in [
            (Fading::rayleigh(20.0), 0.095, 0.015),
            (Fading::rician(20.0, 0.0), 0.073, 0.012),
            (Fading::rician(20.0, 6.0), 0.0165, 0.006),
            (Fading::rician(20.0, 10.0), 0.0007, 0.0005),
            (Fading::rician(20.0, f32::INFINITY), 0.0, 1e-6),
        ] {
            let (power, deep) = fade_stats(&f, 0..8);
            assert!((power - 1.0).abs() < 0.1, "{f}: mean power {power}");
            assert!((deep - want).abs() < tol, "{f}: deep fades {deep}, want {want}");
        }
    }

    #[test]
    fn fading_rate_follows_doppler() {
        // Rayleigh level crossing rate at the mean power: sqrt(2 pi) * fd * e^-1 ~= 0.92 fd.
        for fd in [5.0, 80.0] {
            let mut ups = 0;
            for seed in 0..8 {
                let g = Fading::rayleigh(fd).gains(0, STAT_FS, STAT_LEN, seed);
                ups += g.windows(2).filter(|w| w[0].norm_sqr() < 1.0 && w[1].norm_sqr() >= 1.0).count();
            }
            let rate = ups as f32 / 80.0;
            assert!((rate / (0.92 * fd) - 1.0).abs() < 0.2, "fd {fd}: {rate} crossings/s");
        }
    }

    /// `x` delayed by `d` samples.
    fn delay(x: &[Complex32], d: f64) -> Vec<Complex32> {
        let mut out = vec![Complex32::new(0.0, 0.0); x.len()];
        add_delayed(&mut out, x, d, &vec![Complex32::new(1.0, 0.0); x.len()]);
        out
    }

    /// Error power over reference power, in dB.
    fn err_db(got: &[Complex32], want: &[Complex32]) -> f64 {
        let e: f64 = got.iter().zip(want).map(|(a, b)| (a - b).norm_sqr() as f64).sum();
        let p: f64 = want.iter().map(|b| b.norm_sqr() as f64).sum();
        10.0 * (e / p).log10()
    }

    #[test]
    fn gain_interpolation_matches_per_sample_gains() {
        // The cubic's error grows with the Doppler: about -59 dB at 80 Hz, -54 dB at 100 Hz.
        for (spec, limit) in [("rayleigh:80", -57.0), ("rician:80:6", -57.0), ("rayleigh:100", -52.0)] {
            let f: Fading = spec.parse().unwrap();
            for seed in [1, 2] {
                let got = f.gains(0, 48_000.0, 96_000, seed);
                let gen = f.generator(0, 48_000.0, seed);
                let want: Vec<Complex32> = (0..got.len())
                    .map(|i| {
                        let z = gen.at(i as f64);
                        Complex32::new(z.re as f32, z.im as f32)
                    })
                    .collect();
                let e = err_db(&got, &want);
                assert!(e < limit, "{spec} seed {seed}: interpolation error {e:.1} dB");
            }
        }
    }

    #[test]
    fn delay_is_accurate_in_the_if_band() {
        // 41 tones across +-8 kHz, the widest IF passband, against their analytic delay.
        let fs = 48_000.0;
        let signal = |d: f64| -> Vec<Complex32> {
            (0..4_000)
                .map(|n| {
                    (0..=40).fold(Complex32::new(0.0, 0.0), |acc, k| {
                        let f = -8_000.0 + 400.0 * k as f64;
                        let ph = 2.0 * std::f64::consts::PI * f * (n as f64 - d) / fs + 0.7 * (k * k) as f64;
                        acc + Complex32::new(ph.cos() as f32, ph.sin() as f32)
                    })
                })
                .collect()
        };
        let x = signal(0.0);
        for d in [0.13, 0.5, 0.9, 2.4, 3.0] {
            let (got, want) = (delay(&x, d), signal(d));
            let e = err_db(&got[100..3_900], &want[100..3_900]);
            // About -66 dB at the worst fraction, 0.5.
            assert!(e < -60.0, "delay {d}: error {e:.1} dB");
        }
    }

    #[test]
    fn tap_powers_follow_the_profile_and_fade_independently() {
        let f = Fading::preset("tu6", 20.0).unwrap();
        let amps = f.amplitudes();
        let g: Vec<Vec<Complex32>> =
            (0..f.taps.len()).map(|t| (0..8).flat_map(|seed| f.gains(t, STAT_FS, STAT_LEN, seed)).collect()).collect();
        let power = |a: &[Complex32]| a.iter().map(|z| z.norm_sqr() as f64).sum::<f64>() / a.len() as f64;
        for (t, gt) in g.iter().enumerate() {
            let ratio = power(gt) / amps[t].powi(2);
            assert!((ratio - 1.0).abs() < 0.15, "tap {t}: power {ratio:.3} of the profile's");
            for (u, gu) in g.iter().enumerate().skip(t + 1) {
                let c = gt.iter().zip(gu).map(|(a, b)| a * b.conj()).sum::<Complex32>().norm() as f64
                    / (power(gt) * power(gu)).sqrt()
                    / gt.len() as f64;
                assert!(c < 0.1, "taps {t} and {u}: correlation {c:.3}");
            }
        }
    }

    #[test]
    fn a_fixed_tap_turns_at_a_constant_doppler_shift() {
        let limit = 2.0 * std::f64::consts::PI * 20.0 / STAT_FS as f64;
        let mut turning = 0;
        for seed in 0..8 {
            let g = Fading::rician(20.0, f32::INFINITY).gains(0, STAT_FS, 4_800, seed);
            let steps: Vec<f64> = g.windows(2).map(|w| (w[1] * w[0].conj()).arg() as f64).collect();
            let rate = steps.iter().sum::<f64>() / steps.len() as f64;
            assert!(g.iter().all(|g| (g.norm() - 1.0).abs() < 1e-3), "seed {seed}: modulus");
            assert!(steps.iter().all(|s| (s - rate).abs() < 1e-4), "seed {seed}: rate not constant");
            assert!(rate.abs() <= limit * 1.001, "seed {seed}: {rate} rad/sample beyond the Doppler");
            turning += (rate.abs() > 0.1 * limit) as usize;
        }
        assert!(turning > 0, "no seed turns");
    }

    #[test]
    fn extreme_tap_powers_normalise() {
        for (s, want) in [("taps:5:0/4000,1/0", [1.0, 0.0]), ("taps:5:0/-4000,1/-4000", [0.5f64.sqrt(); 2])] {
            let f: Fading = s.parse().unwrap();
            let got = f.amplitudes();
            assert!(got.iter().zip(want).all(|(g, w)| (g - w).abs() < 1e-12), "{s}: {got:?}");
        }
    }

    #[test]
    fn two_ray_response() {
        // Static two-ray: |1 + a e^(j(phi - 2 pi f tau))| / sqrt(1 + a^2) at each tone.
        let fs = 48_000.0;
        for (tau_us, p_db, phi) in [(10.0, -3.0, 180.0f64), (10.0, -3.0, 0.0), (10.0, -3.0, 90.0), (50.0, -6.0, 45.0)] {
            let f: Fading = format!("taps:0:0/0/inf/0,{tau_us}/{p_db}/inf/{phi}").parse().unwrap();
            let a = 10f64.powf(p_db / 20.0);
            for hz in (-8_000..=8_000).step_by(500) {
                let w = 2.0 * std::f64::consts::PI * hz as f64 / fs;
                let x: Vec<Complex32> = (0..2_000)
                    .map(|n| Complex32::new((w * n as f64).cos() as f32, (w * n as f64).sin() as f32))
                    .collect();
                let y = f.apply(fs as f32, &x, 1);
                assert_eq!(y, f.apply(fs as f32, &x, 2), "{f}: depends on the seed");
                let got = y[200..1_800].iter().map(|z| z.norm() as f64).sum::<f64>() / 1_600.0;
                let rel = phi.to_radians() - w * tau_us * 1e-6 * fs;
                let want = Complex64::new(1.0 + a * rel.cos(), a * rel.sin()).norm() / (1.0 + a * a).sqrt();
                assert!((got - want).abs() < 0.005, "{f} at {hz} Hz: gain {got:.4}, want {want:.4}");
            }
        }
    }

    #[test]
    fn fading_is_seeded_and_static_at_zero_doppler() {
        let tone: Vec<f32> = (0..48_000).map(|i| 0.3 * (2.0 * PI * 1000.0 * i as f32 / 48_000.0).sin()).collect();
        let cfg =
            FmChannelConfig { cnr_db: Some(15.0), fading: Some(Fading::rayleigh(20.0)), ..FmChannelConfig::narrow() };
        assert_eq!(transmit(&cfg, &tone), transmit(&cfg, &tone));
        assert_ne!(transmit(&cfg, &tone), transmit(&FmChannelConfig { seed: 2, ..cfg.clone() }, &tone));
        // Zero Doppler with K = infinity is a static channel with a phase offset.
        let still = FmChannelConfig { cnr_db: None, fading: Some(Fading::rician(0.0, f32::INFINITY)), ..cfg.clone() };
        let plain = FmChannelConfig { cnr_db: None, fading: None, ..cfg };
        let (a, b) = (transmit(&still, &tone), transmit(&plain, &tone));
        // Away from the carrier onset, where the phase step makes a different click.
        let (a, b) = (&a[24_000..48_000], &b[24_000..48_000]);
        let err = a.iter().zip(b).map(|(x, y)| (x - y).powi(2)).sum::<f32>() / b.iter().map(|y| y * y).sum::<f32>();
        assert!(err < 1e-3, "relative error {err}");
    }

    #[test]
    fn fading_leaves_the_noise_unchanged() {
        // After the carrier ends, both channels carry the same noise samples. Only the
        // receive filters' memory of the carrier differs, and it has decayed by 0.5 s.
        let tone: Vec<f32> = (0..24_000).map(|i| 0.3 * (2.0 * PI * 1000.0 * i as f32 / 48_000.0).sin()).collect();
        let plain = FmChannelConfig {
            cnr_db: Some(15.0),
            squelch_tail_s: 1.0,
            trail_silence_s: 1.0,
            ..FmChannelConfig::narrow()
        };
        for spec in ["rayleigh:20", "bu6:20"] {
            let faded = FmChannelConfig { fading: Some(spec.parse().unwrap()), ..plain.clone() };
            let (a, b) = (transmit(&faded, &tone), transmit(&plain, &tone));
            let end = (plain.lead_silence_s * plain.fs) as usize + tone.len();
            let (a, b) = (&a[end + 24_000..end + 48_000], &b[end + 24_000..end + 48_000]);
            let err = a.iter().zip(b).map(|(x, y)| (x - y).powi(2)).sum::<f32>() / b.iter().map(|y| y * y).sum::<f32>();
            assert!(err < 1e-3, "{spec}: relative error {err}");
        }
    }

    #[test]
    fn a_tap_past_the_carrier_adds_nothing() {
        let x = vec![Complex32::new(1.0, 0.0); 100];
        assert_eq!(delay(&x, 4.8e11 + 0.5), vec![Complex32::new(0.0, 0.0); 100]);
        let far: Fading = "taps:0:0/0/inf/0,1e13/0/inf/0".parse().unwrap();
        let near: Fading = "taps:0:0/0/inf/0".parse().unwrap();
        let (a, b) = (far.apply(48_000.0, &x, 1), near.apply(48_000.0, &x, 1));
        // Tap 0 carries half the power once the far tap is counted.
        assert!(a.iter().zip(&b).all(|(a, b)| (a * 2f32.sqrt() - b).norm() < 1e-5), "{:?} vs {:?}", a[0], b[0]);
    }

    #[test]
    #[should_panic(expected = "100 Hz")]
    fn doppler_above_the_gain_rate_limit_is_refused() {
        Fading::rayleigh(150.0).gains(0, 48_000.0, 10, 1);
    }

    #[test]
    fn fading_spec_parses() {
        assert_eq!("rayleigh:20".parse::<Fading>(), Ok(Fading::rayleigh(20.0)));
        assert_eq!("rician:5:6".parse::<Fading>(), Ok(Fading::rician(5.0, 6.0)));
        let two_ray: Fading = "taps:0:0/0/inf/0,10/-3/inf/180".parse().unwrap();
        assert_eq!(
            two_ray.taps[1],
            Tap { delay_us: 10.0, power_db: -3.0, k_db: Some(f32::INFINITY), phase_deg: Some(180.0) }
        );
        for s in [
            "rayleigh:20",
            "rician:5:6",
            "rician:0:inf",
            "tu6:40",
            "bu6:0.05",
            "ra4:20",
            "ht6:100",
            "taps:0.02:0/0,10/-3",
            "taps:0:0/0/inf/0,10/-3/inf/180",
            "taps:5:0/0/6/30",
            "taps:5:2/0",
            "taps:5:0/3",
        ] {
            assert_eq!(s.parse::<Fading>().map(|f| f.to_string()), Ok(s.to_string()));
        }
        // The shortest form that parses back. The presets are written out from the COST 207
        // tables.
        for (s, short) in [
            ("taps:20:0/-3,0.2/0,0.5/-2,1.6/-6,2.3/-8,5/-10", "tu6:20"),
            ("taps:20:0/-3,0.4/0,1/-3,1.6/-5,5/-2,6.6/-4", "bu6:20"),
            ("taps:20:0/0/8.26,0.2/-2,0.4/-10,0.6/-20", "ra4:20"),
            ("taps:20:0/0,0.2/-2,0.4/-4,0.6/-7,15/-6,17.2/-12", "ht6:20"),
            ("taps:20:0/0", "rayleigh:20"),
        ] {
            assert_eq!(s.parse::<Fading>().map(|f| f.to_string()), Ok(short.to_string()));
        }
        for bad in [
            "rayleigh",
            "rician:5",
            "rayleigh:-1",
            "rayleigh:101",
            "rician:5:nan",
            "rician:5:-inf",
            "xx6:20",
            "taps:0:",
            "taps:0:0",
            "taps:0:-1/0",
            "taps:0:inf/0",
            "taps:0:0/0/1/2/3",
        ] {
            assert!(bad.parse::<Fading>().is_err(), "{bad} parsed");
        }
        let phase_without_k =
            Fading { doppler_hz: 0.0, taps: vec![Tap { phase_deg: Some(0.0), ..Tap::rayleigh(0.0, 0.0) }] };
        assert!(phase_without_k.validate().is_err());
    }
}

#[cfg(test)]
mod probe {
    use super::*;

    /// Time of `transmit` on 10 s of carrier, one core.
    /// `cargo test --release -p vardefm-sim transmit_cost -- --ignored --nocapture --test-threads 1`
    #[test]
    #[ignore]
    fn transmit_cost() {
        let tone: Vec<f32> = (0..480_000).map(|i| 0.3 * (2.0 * PI * 1000.0 * i as f32 / 48_000.0).sin()).collect();
        for spec in ["static", "rayleigh:20", "tu6:20", "ht6:20"] {
            let fading = (spec != "static").then(|| spec.parse::<Fading>().unwrap());
            let cfg = FmChannelConfig { cnr_db: Some(20.0), fading, ..FmChannelConfig::wide() };
            transmit(&cfg, &tone);
            let t = std::time::Instant::now();
            for _ in 0..5 {
                std::hint::black_box(transmit(&cfg, &tone));
            }
            println!("{spec}: {:.3} s", t.elapsed().as_secs_f64() / 5.0);
        }
    }

    #[test]
    #[ignore]
    fn tone_snr_probe() {
        for (name, base) in [("narrow", FmChannelConfig::narrow()), ("wide", FmChannelConfig::wide())] {
            for cnr in [None, Some(30.0), Some(20.0), Some(12.0)] {
                let cfg = FmChannelConfig { cnr_db: cnr, lead_silence_s: 0.0, keyup_delay_s: 0.0, ..base.clone() };
                let n = 96_000;
                let tone: Vec<f32> = (0..n).map(|i| 0.35 * (2.0 * PI * 1000.0 * i as f32 / 48_000.0).sin()).collect();
                let out = transmit(&cfg, &tone);
                // least-squares fit of a 1 kHz sine, residual = noise+distortion
                let seg = 24_000..90_000;
                let (mut ss, mut cc, mut sc) = (0f64, 0f64, 0f64);
                let (mut ys, mut yc) = (0f64, 0f64);
                for i in seg.clone() {
                    let w = 2.0 * std::f64::consts::PI * 1000.0 * i as f64 / 48_000.0;
                    let (s, c) = w.sin_cos();
                    ss += s * s;
                    cc += c * c;
                    sc += s * c;
                    ys += out[i] as f64 * s;
                    yc += out[i] as f64 * c;
                }
                let det = ss * cc - sc * sc;
                let a = (ys * cc - yc * sc) / det;
                let b = (yc * ss - ys * sc) / det;
                let (mut sig, mut err) = (0f64, 0f64);
                for i in seg {
                    let w = 2.0 * std::f64::consts::PI * 1000.0 * i as f64 / 48_000.0;
                    let fit = a * w.sin() + b * w.cos();
                    sig += fit * fit;
                    err += (out[i] as f64 - fit).powi(2);
                }
                println!("{name} cnr={cnr:?}: SNR {:.1} dB", 10.0 * (sig / err).log10());
            }
        }
    }
}
