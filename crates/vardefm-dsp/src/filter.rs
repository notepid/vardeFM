//! Basic filters: biquads, first-order emphasis networks, FIR design and resampling.

use num_complex::Complex32;
use std::f32::consts::PI;

/// Filter state below this is set to zero. Exact silence after a signal decays
/// the state into subnormal numbers, which are very slow on x86 and stay there.
const FLUSH: f32 = 1e-30;

/// Second-order IIR section (transposed direct form II). It does not recover from a NaN,
/// an infinity or an overflow by itself: a [`Chain`] resets it.
#[derive(Clone, Debug)]
pub struct Biquad {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
    z1: f32,
    z2: f32,
}

impl Biquad {
    fn from_coeffs(b: [f32; 3], a: [f32; 3]) -> Self {
        Self { b0: b[0] / a[0], b1: b[1] / a[0], b2: b[2] / a[0], a1: a[1] / a[0], a2: a[2] / a[0], z1: 0.0, z2: 0.0 }
    }

    pub fn lowpass(fs: f32, f0: f32, q: f32) -> Self {
        let w0 = 2.0 * PI * f0 / fs;
        let (s, c) = w0.sin_cos();
        let alpha = s / (2.0 * q);
        Self::from_coeffs([(1.0 - c) / 2.0, 1.0 - c, (1.0 - c) / 2.0], [1.0 + alpha, -2.0 * c, 1.0 - alpha])
    }

    pub fn highpass(fs: f32, f0: f32, q: f32) -> Self {
        let w0 = 2.0 * PI * f0 / fs;
        let (s, c) = w0.sin_cos();
        let alpha = s / (2.0 * q);
        Self::from_coeffs([(1.0 + c) / 2.0, -(1.0 + c), (1.0 + c) / 2.0], [1.0 + alpha, -2.0 * c, 1.0 - alpha])
    }

    #[inline]
    pub fn process(&mut self, x: f32) -> f32 {
        let y = self.b0 * x + self.z1;
        self.z1 = self.b1 * x - self.a1 * y + self.z2;
        self.z2 = self.b2 * x - self.a2 * y;
        if self.z1.abs() < FLUSH {
            self.z1 = 0.0;
        }
        if self.z2.abs() < FLUSH {
            self.z2 = 0.0;
        }
        y
    }
}

/// A cascade of filter sections applied in order.
#[derive(Clone, Debug, Default)]
pub struct Chain {
    biquads: Vec<Biquad>,
    first: Vec<FirstOrder>,
}

const BUTTER4_Q: [f32; 2] = [0.541_196_1, 1.306_563];
/// Section Q of an 8th-order Butterworth: 1 / (2 sin((2k - 1) pi / 16)), k = 1..4.
const BUTTER8_Q: [f32; 4] = [0.509_795_6, 0.601_344_9, 0.899_976_2, 2.562_915_4];

impl Chain {
    pub fn new() -> Self {
        Self::default()
    }

    /// 4th-order Butterworth bandpass made of a highpass and a lowpass.
    pub fn bandpass4(fs: f32, lo: f32, hi: f32) -> Self {
        let mut c = Self::new();
        for q in BUTTER4_Q {
            c.biquads.push(Biquad::highpass(fs, lo, q));
            c.biquads.push(Biquad::lowpass(fs, hi, q));
        }
        c
    }

    /// This chain followed by `other`. A chain runs its first-order sections before
    /// its biquads, so `other` may bring first-order sections only while this chain
    /// has no biquads; otherwise the sections would run out of order.
    pub fn then(mut self, other: Chain) -> Self {
        assert!(other.first.is_empty() || self.biquads.is_empty(), "Chain::then would reorder sections");
        self.first.extend(other.first);
        self.biquads.extend(other.biquads);
        self
    }

    /// 4th-order Butterworth highpass.
    pub fn highpass4(fs: f32, f: f32) -> Self {
        let mut c = Self::new();
        for q in BUTTER4_Q {
            c.biquads.push(Biquad::highpass(fs, f, q));
        }
        c
    }

    /// 8th-order Butterworth highpass.
    pub fn highpass8(fs: f32, f: f32) -> Self {
        let mut c = Self::new();
        for q in BUTTER8_Q {
            c.biquads.push(Biquad::highpass(fs, f, q));
        }
        c
    }

    /// Chebyshev type I highpass of even `order` with `ripple_db` of passband ripple,
    /// the passband starting at `f`: the steep CTCSS filter of a voice radio's receive
    /// audio. Each section is the highpass transform of a pole pair of the lowpass
    /// prototype, at its own corner and Q. The gain ripples between 0 and
    /// `-ripple_db` dB in the passband.
    pub fn chebyshev_highpass(fs: f32, f: f32, order: usize, ripple_db: f32) -> Self {
        assert!(order >= 2 && order.is_multiple_of(2), "order {order}: must be even and at least 2");
        assert!(ripple_db > 0.0 && ripple_db.is_finite(), "ripple {ripple_db} dB: must be above 0");
        assert!(f > 0.0 && f < fs / 2.0, "corner {f} Hz: must be between 0 and fs/2 ({} Hz)", fs / 2.0);
        let eps = (10f32.powf(ripple_db / 10.0) - 1.0).sqrt();
        let mu = (1.0 / eps).asinh() / order as f32;
        let mut c = Self::new();
        for k in 1..=order / 2 {
            let theta = PI * (2 * k - 1) as f32 / (2 * order) as f32;
            let (re, im) = (mu.sinh() * theta.sin(), mu.cosh() * theta.cos());
            let w0 = (re * re + im * im).sqrt();
            // The sections' own corners lie above `f` (the lowest pole pair of order
            // 8 with 1 dB of ripple puts one at 3.8 times `f`), and a biquad with its
            // corner past fs/2 is unstable.
            assert!(
                f / w0 < fs / 2.0,
                "corner {f} Hz: a section of this filter would sit at {} Hz, past fs/2 ({} Hz)",
                f / w0,
                fs / 2.0
            );
            c.biquads.push(Biquad::highpass(fs, f / w0, w0 / (2.0 * re)));
        }
        // The sections reach 1 far above the corner, where an even order's response
        // sits at the bottom of its ripple.
        let g = 1.0 / (1.0 + eps * eps).sqrt();
        let b = &mut c.biquads[0];
        (b.b0, b.b1, b.b2) = (b.b0 * g, b.b1 * g, b.b2 * g);
        c
    }

    /// 4th-order Butterworth lowpass.
    pub fn lowpass4(fs: f32, f: f32) -> Self {
        let mut c = Self::new();
        for q in BUTTER4_Q {
            c.biquads.push(Biquad::lowpass(fs, f, q));
        }
        c
    }

    pub fn push_first_order(&mut self, f: FirstOrder) {
        self.first.push(f);
    }

    /// Filters one sample. An output that is not finite resets the chain: a NaN or an
    /// infinity would otherwise stay in the state for good. The output is bad only while
    /// the bad input lasts, plus the filter's own ringing.
    ///
    /// State that is not finite reaches the output within a few samples, so one check here
    /// does for all sections. A check in every section would make the filters 30 to 40 % slower
    /// on a Raspberry Pi 4. The reset must clear both values of a biquad: after a huge finite
    /// sample, one left over would keep it overflowing and ringing for good.
    #[inline]
    pub fn process(&mut self, mut x: f32) -> f32 {
        for f in &mut self.first {
            x = f.process(x);
        }
        for b in &mut self.biquads {
            x = b.process(x);
        }
        if !x.is_finite() {
            self.reset();
        }
        x
    }

    pub fn process_buf(&mut self, buf: &mut [f32]) {
        for x in buf {
            *x = self.process(*x);
        }
    }

    /// Clears the state of every section, as if no sample had been processed.
    pub fn reset(&mut self) {
        for f in &mut self.first {
            f.z = 0.0;
        }
        for b in &mut self.biquads {
            (b.z1, b.z2) = (0.0, 0.0);
        }
    }
}

/// First-order IIR from an analog prototype H(s) = (n0 + n1 s) / (d0 + d1 s).
#[derive(Clone, Debug)]
pub struct FirstOrder {
    b0: f32,
    b1: f32,
    a1: f32,
    z: f32,
}

impl FirstOrder {
    pub fn from_analog(fs: f32, n0: f32, n1: f32, d0: f32, d1: f32) -> Self {
        let k = 2.0 * fs;
        let a0 = d0 + d1 * k;
        Self { b0: (n0 + n1 * k) / a0, b1: (n0 - n1 * k) / a0, a1: (d0 - d1 * k) / a0, z: 0.0 }
    }

    /// FM pre-emphasis with time constant `tau` (e.g. 750 us), unity gain at 1 kHz.
    pub fn preemphasis(fs: f32, tau: f32) -> Self {
        let t2 = 1.0 / (2.0 * PI * 8000.0);
        let w = 2.0 * PI * 1000.0;
        let g = ((1.0 + (w * tau).powi(2)) / (1.0 + (w * t2).powi(2))).sqrt();
        Self::from_analog(fs, 1.0 / g, tau / g, 1.0, t2)
    }

    /// FM de-emphasis with time constant `tau`, unity gain at 1 kHz.
    pub fn deemphasis(fs: f32, tau: f32) -> Self {
        let w = 2.0 * PI * 1000.0;
        let g = (1.0 + (w * tau).powi(2)).sqrt();
        Self::from_analog(fs, g, 0.0, 1.0, tau)
    }

    #[inline]
    pub fn process(&mut self, x: f32) -> f32 {
        let y = self.b0 * x + self.z;
        self.z = self.b1 * x - self.a1 * y;
        // NaN fails the comparison, so it is zeroed too.
        if !(self.z.abs() >= FLUSH && self.z.is_finite()) {
            self.z = 0.0;
        }
        y
    }
}

/// Windowed-sinc lowpass (Blackman window), unity DC gain.
pub fn design_lowpass_fir(ntaps: usize, cutoff_hz: f32, fs: f32) -> Vec<f32> {
    let fc = cutoff_hz / fs;
    let m = (ntaps - 1) as f32;
    let mut h: Vec<f32> = (0..ntaps)
        .map(|n| {
            let x = n as f32 - m / 2.0;
            let sinc = if x == 0.0 { 2.0 * fc } else { (2.0 * PI * fc * x).sin() / (PI * x) };
            let w = 0.42 - 0.5 * (2.0 * PI * n as f32 / m).cos() + 0.08 * (4.0 * PI * n as f32 / m).cos();
            sinc * w
        })
        .collect();
    let sum: f32 = h.iter().sum();
    h.iter_mut().for_each(|v| *v /= sum);
    h
}

/// Filter a complex signal with real taps (output has the same length, delayed by taps/2).
pub fn fir_complex(taps: &[f32], input: &[Complex32]) -> Vec<Complex32> {
    let n = taps.len();
    let mut out = Vec::with_capacity(input.len());
    for i in 0..input.len() {
        let mut acc = Complex32::new(0.0, 0.0);
        let start = (i + 1).saturating_sub(n);
        for (j, x) in input[start..=i].iter().rev().enumerate() {
            acc += x * taps[j];
        }
        out.push(acc);
    }
    out
}

/// Resample by `ratio` (output rate / input rate) with cubic Hermite interpolation.
/// Used to model sound-card clock differences of a few tens of ppm.
pub fn resample_cubic(input: &[f32], ratio: f64) -> Vec<f32> {
    if input.len() < 4 {
        return input.to_vec();
    }
    let n_out = ((input.len() as f64 - 3.0) * ratio).floor() as usize;
    let at = |i: isize| input[i.clamp(0, input.len() as isize - 1) as usize];
    (0..n_out)
        .map(|j| {
            let t = j as f64 / ratio;
            let i = t.floor() as isize;
            let f = (t - i as f64) as f32;
            let (y0, y1, y2, y3) = (at(i - 1), at(i), at(i + 1), at(i + 2));
            let c1 = 0.5 * (y2 - y0);
            let c2 = y0 - 2.5 * y1 + 2.0 * y2 - 0.5 * y3;
            let c3 = 0.5 * (y3 - y0) + 1.5 * (y1 - y2);
            ((c3 * f + c2) * f + c1) * f + y1
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone_gain(f: &mut impl FnMut(f32) -> f32, freq: f32, fs: f32) -> f32 {
        let n = 48_000;
        let mut peak = 0.0f32;
        for i in 0..n {
            let y = f((2.0 * PI * freq * i as f32 / fs).sin());
            if i > n / 2 {
                peak = peak.max(y.abs());
            }
        }
        peak
    }

    #[test]
    fn chebyshev_highpass_ripples_above_its_corner_and_cuts_below() {
        let fs = 48_000.0;
        let mut c = Chain::chebyshev_highpass(fs, 330.0, 8, 1.0);
        for freq in [340.0, 500.0, 1000.0, 3000.0] {
            c.reset();
            let g = tone_gain(&mut |x| c.process(x), freq, fs);
            // Within the 1 dB ripple (0.89), with a little slack for the bilinear
            // transform.
            assert!((0.87..1.02).contains(&g), "{freq} Hz gain {g}");
        }
        c.reset();
        let g = tone_gain(&mut |x| c.process(x), 200.0, fs);
        assert!(g < 0.01, "200 Hz gain {g}");
    }

    #[test]
    #[should_panic(expected = "must be above 0")]
    fn chebyshev_highpass_without_ripple_is_refused() {
        Chain::chebyshev_highpass(48_000.0, 330.0, 8, 0.0);
    }

    #[test]
    #[should_panic(expected = "between 0 and fs/2")]
    fn chebyshev_highpass_above_nyquist_is_refused() {
        Chain::chebyshev_highpass(8_000.0, 4_000.0, 8, 1.0);
    }

    #[test]
    #[should_panic(expected = "a section of this filter would sit at")]
    fn chebyshev_highpass_with_a_section_above_nyquist_is_refused() {
        // Below fs/2 itself, but its highest section would sit at 26 kHz.
        Chain::chebyshev_highpass(48_000.0, 7_000.0, 8, 1.0);
    }

    #[test]
    fn chebyshev_highpass_stays_finite_up_to_its_highest_corner() {
        // The highest section of order 8 with 1 dB of ripple sits at 3.8 times the
        // corner: 6 kHz puts it at 22.6 kHz, just below fs/2.
        let mut c = Chain::chebyshev_highpass(48_000.0, 6_000.0, 8, 1.0);
        let mut rng = crate::prng::Prng::new(3);
        let peak = (0..48_000).map(|_| c.process(rng.uniform()).abs()).fold(0.0, f32::max);
        assert!(peak.is_finite() && peak < 10.0, "peak {peak}");
    }

    #[test]
    fn emphasis_pair_is_roughly_flat() {
        let fs = 48_000.0;
        for freq in [500.0, 1000.0, 2500.0] {
            let mut pre = FirstOrder::preemphasis(fs, 750e-6);
            let mut de = FirstOrder::deemphasis(fs, 750e-6);
            let g = tone_gain(&mut |x| de.process(pre.process(x)), freq, fs);
            assert!((g - 1.0).abs() < 0.15, "{freq} Hz gain {g}");
        }
    }

    #[test]
    fn silence_after_a_signal_never_leaves_subnormal_state() {
        let fs = 48_000.0;
        // The slowest-decaying filters in use: the simulator's 20 Hz edge and de-emphasis.
        let mut c = Chain::bandpass4(fs, 20.0, 7000.0);
        c.push_first_order(FirstOrder::deemphasis(fs, 750e-6));
        let mut seed = 1u32;
        for _ in 0..48_000 {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            c.process(seed as f32 / u32::MAX as f32 - 0.5);
        }
        let ok = |z: f32| z == 0.0 || z.is_normal();
        for i in 0..20 * 48_000 {
            assert!(c.process(0.0).classify() != std::num::FpCategory::Subnormal, "output, sample {i}");
            assert!(c.biquads.iter().all(|b| ok(b.z1) && ok(b.z2)) && c.first.iter().all(|f| ok(f.z)), "sample {i}");
        }
    }

    /// A NaN, an infinite or an overflowing finite sample, or a run of them, does not stay
    /// in a filter: once the ringing has died away, the filter passes a tone as a fresh one
    /// does. After a NaN or an infinity, the output is finite from the next good sample on;
    /// the ringing after a huge finite sample may itself overflow.
    #[test]
    fn filters_recover_from_bad_input() {
        let fs = 48_000.0;
        type Filter = Box<dyn FnMut(f32) -> f32>;
        let bandpass = || -> Filter {
            let mut c = Chain::bandpass4(fs, 20.0, 7000.0);
            Box::new(move |x| c.process(x))
        };
        // Outside a chain, as the simulator runs them.
        let emphasis = || -> Filter {
            let (mut pre, mut de) = (FirstOrder::preemphasis(fs, 750e-6), FirstOrder::deemphasis(fs, 750e-6));
            Box::new(move |x| de.process(pre.process(x)))
        };
        for (name, fresh) in [("bandpass", &bandpass as &dyn Fn() -> Filter), ("emphasis", &emphasis)] {
            let want = tone_gain(&mut fresh(), 1000.0, fs);
            for bad in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, f32::MAX, f32::MIN] {
                for run in [1, 100] {
                    let mut f = fresh();
                    for _ in 0..run {
                        f(bad);
                    }
                    // Five seconds: the 20 Hz edge takes over three to ring down from f32::MAX to nothing.
                    for i in 0..5 * 48_000 {
                        let y = f(0.0);
                        assert!(y.is_finite() || bad.is_finite(), "{name}, {run} x {bad}: {y} after {i} samples");
                    }
                    let got = tone_gain(&mut f, 1000.0, fs);
                    assert!((got - want).abs() < 1e-4, "{name}, {run} x {bad}: 1 kHz gain {got}, fresh {want}");
                }
            }
        }
    }

    #[test]
    fn then_is_the_two_chains_in_series() {
        let fs = 48_000.0;
        let (mut a, mut b) = (Chain::bandpass4(fs, 400.0, 6000.0), Chain::highpass4(fs, 400.0));
        let mut ab = Chain::bandpass4(fs, 400.0, 6000.0).then(Chain::highpass4(fs, 400.0));
        for i in 0..4800 {
            let x = (i as f32 * 0.05).sin() + if i == 100 { 1.0 } else { 0.0 };
            assert_eq!(ab.process(x), b.process(a.process(x)), "sample {i}");
        }
    }

    #[test]
    #[should_panic(expected = "reorder")]
    fn then_refuses_to_reorder_sections() {
        let fs = 48_000.0;
        let mut de = Chain::new();
        de.push_first_order(FirstOrder::deemphasis(fs, 750e-6));
        let _ = Chain::highpass4(fs, 400.0).then(de);
    }

    #[test]
    fn bandpass_passes_and_rejects() {
        let fs = 48_000.0;
        let mut bp = Chain::bandpass4(fs, 300.0, 3000.0);
        assert!(tone_gain(&mut |x| bp.process(x), 1000.0, fs) > 0.9);
        let mut bp = Chain::bandpass4(fs, 300.0, 3000.0);
        assert!(tone_gain(&mut |x| bp.process(x), 8000.0, fs) < 0.05);
    }
}
