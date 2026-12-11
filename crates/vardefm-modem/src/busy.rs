//! Channel-busy detection from received audio.
//!
//! The channel is busy while the audio is louder than the background. With the
//! squelch closed the background is silence, so any signal counts. With the
//! squelch open the background is the receiver's hiss, which is steady: it is
//! learned and not counted as busy, otherwise the modem would never transmit.
//!
//! The background is a low percentile of the level over the last couple of
//! seconds, so short quiet spells (a VOX hang, a carrier with no audio) do not
//! pull it down, and a steady sound is accepted as background within that time.
//!
//! Only the mode's carrier band is measured. Sound outside it (a CTCSS tone,
//! mains hum, hiss above the band) neither makes the channel busy nor raises the
//! background over a signal inside it.

use std::collections::VecDeque;
use vardefm_dsp::filter::Chain;
use vardefm_dsp::OfdmParams;

/// Busy needs at least this level (RMS, full scale = 1), whatever the background.
const MIN_RMS: f32 = 0.01;
/// Busy needs this much more power than the background (6 dB).
const ABOVE_BACKGROUND: f32 = 4.0;
/// Level measurement block, seconds.
const BLOCK_S: f32 = 0.01;
/// How much history the background is taken from, seconds.
const HISTORY_S: f32 = 2.0;
/// The background is this percentile of the block levels in the history.
const PERCENTILE: f32 = 0.2;
/// How long the channel stays busy after the last loud block, seconds.
const HOLD_S: f32 = 0.15;
/// The measured band starts at least this high. CTCSS tones reach 254.1 Hz, too
/// close under the lowest wide carrier (281 Hz) to be filtered out there; the two
/// wide carriers below this carry little of a burst's power.
const MIN_LOW_HZ: f32 = 400.0;
/// After our own transmission the radio is muted until it is back on receive (a
/// handheld takes tens of ms, a VOX interface holds the transmitter for its hang
/// time), and then the audio comes back abruptly: on a steady sound such as a CTCSS
/// tone that clicks into the band. Nothing is measured until the audio comes back,
/// nor for this many blocks after it (20 ms).
const SETTLE_BLOCKS: usize = 2;
/// Audio that comes back later than this many blocks after the transmission (1 s)
/// is an ordinary onset.
const RETURN_BLOCKS: usize = 100;

pub struct BusyDetector {
    /// Band-pass filter (empty: broadband).
    band: Chain,
    block: usize,
    history: usize,
    hold: usize,
    /// Sum and sum of squares of the current partial block.
    sum: f64,
    sq: f64,
    n: usize,
    /// Power (variance) of recent blocks, oldest first.
    powers: VecDeque<f32>,
    /// Samples since the last loud block.
    quiet: usize,
    /// After a gap: samples left to wait for the audio to come back, and the level it
    /// starts at (the muted radio).
    wait: usize,
    muted: Option<f32>,
    /// Samples left to pass through the filter unmeasured after the audio came back.
    settle: usize,
}

impl BusyDetector {
    /// Measures the carrier band of the mode `p`.
    pub fn new(p: &OfdmParams) -> Self {
        let lo = p.carrier_freq(0).max(MIN_LOW_HZ);
        let hi = p.carrier_freq(p.num_carriers - 1);
        // 12th order below the band and 8th order above it, -9 and -6 dB at the edges.
        // A CTCSS tone at 254.1 Hz comes out 48 dB down: at 1500 Hz deviation on the
        // wide port (-9 dBFS) that is still 17 dB under the -40 dBFS minimum. One
        // 4th-order band-pass alone would take it down only 16 dB.
        let band = Chain::bandpass4(p.fs, lo, hi).then(Chain::bandpass4(p.fs, lo, hi)).then(Chain::highpass4(p.fs, lo));
        Self::with_band(p.fs, band)
    }

    #[cfg(test)]
    pub(crate) fn band_filter(p: &OfdmParams) -> Chain {
        Self::new(p).band
    }

    /// Measures all of the audio, as before the band was limited (for comparison).
    #[cfg(test)]
    pub(crate) fn broadband(fs: f32) -> Self {
        Self::with_band(fs, Chain::new())
    }

    fn with_band(fs: f32, band: Chain) -> Self {
        let block = (BLOCK_S * fs).round().max(1.0) as usize;
        Self {
            band,
            block,
            history: (HISTORY_S / BLOCK_S).round() as usize,
            hold: (HOLD_S * fs) as usize,
            sum: 0.0,
            sq: 0.0,
            n: 0,
            powers: VecDeque::new(),
            quiet: usize::MAX / 2,
            wait: 0,
            muted: None,
            settle: 0,
        }
    }

    pub fn busy(&self) -> bool {
        self.quiet < self.hold
    }

    /// We transmitted, and the next audio does not follow on from the last. Nothing is
    /// measured while the audio stays where it starts (the muted radio, maybe with a
    /// DC offset), for at most `RETURN_BLOCKS`, nor for `SETTLE_BLOCKS` after it moves.
    /// A sound that moves less than `MIN_RMS` cannot read busy anyway. The filter
    /// keeps running: reset, it would click the same way when a tone comes back.
    ///
    /// A busy hold from before the transmission ends here: it bridges short pauses in
    /// what we hear, and what we heard before we keyed up says nothing about now.
    pub fn resume(&mut self) {
        self.quiet = usize::MAX / 2;
        (self.sum, self.sq, self.n) = (0.0, 0.0, 0);
        self.wait = RETURN_BLOCKS * self.block;
        self.muted = None;
        self.settle = 0;
    }

    pub fn push(&mut self, mut samples: &[f32]) {
        if self.wait > 0 || self.settle > 0 {
            samples = self.after_gap(samples);
        }
        for &x in samples {
            let x = self.band.process(x);
            self.sum += x as f64;
            self.sq += (x * x) as f64;
            self.n += 1;
            if self.n == self.block {
                self.end_block();
            }
        }
    }

    /// Runs the filter over the samples that `resume` leaves unmeasured and returns the rest.
    fn after_gap<'a>(&mut self, samples: &'a [f32]) -> &'a [f32] {
        for (i, &x) in samples.iter().enumerate() {
            if self.wait == 0 && self.settle == 0 {
                return &samples[i..];
            }
            self.band.process(x);
            if self.wait > 0 {
                self.wait -= 1;
                let muted = *self.muted.get_or_insert(x);
                if (x - muted).abs() >= MIN_RMS {
                    (self.wait, self.settle) = (0, SETTLE_BLOCKS * self.block);
                }
            } else {
                self.settle -= 1;
            }
        }
        &[]
    }

    fn end_block(&mut self) {
        let n = self.n as f64;
        // Variance: a DC offset from the sound card is not a signal.
        let power = (self.sq / n - (self.sum / n).powi(2)) as f32;
        (self.sum, self.sq, self.n) = (0.0, 0.0, 0);
        if !power.is_finite() {
            // A NaN, an Inf or a sample far beyond full scale (the receiver drops those)
            // got into the filter, whose state would stay NaN for good. Start it again,
            // and read busy for the hold time: safer than not hearing anything.
            self.band.reset();
            self.quiet = 0;
            return;
        }
        let power = power.max(0.0);

        let loud = power > MIN_RMS * MIN_RMS && power > ABOVE_BACKGROUND * self.background(power);
        if loud {
            self.quiet = 0;
        } else {
            self.quiet = self.quiet.saturating_add(self.block);
        }
        if self.powers.len() == self.history {
            self.powers.pop_front();
        }
        self.powers.push_back(power);
    }

    /// Background power from the history (`first` when there is none yet).
    fn background(&self, first: f32) -> f32 {
        if self.powers.is_empty() {
            return first;
        }
        let mut v: Vec<f32> = self.powers.iter().copied().collect();
        let k = ((v.len() as f32 * PERCENTILE) as usize).min(v.len() - 1);
        *v.select_nth_unstable_by(k, f32::total_cmp).1
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const FS: f32 = 48000.0;

    fn narrow() -> BusyDetector {
        BusyDetector::new(&OfdmParams::narrow())
    }

    /// Deterministic white-ish noise with the given RMS.
    fn noise(seed: &mut u32, rms: f32, seconds: f32) -> Vec<f32> {
        (0..(seconds * FS) as usize)
            .map(|_| {
                *seed ^= *seed << 13;
                *seed ^= *seed >> 17;
                *seed ^= *seed << 5;
                // Uniform in [-1, 1) has RMS 1/sqrt(3).
                (*seed as f32 / u32::MAX as f32 * 2.0 - 1.0) * rms * 3f32.sqrt()
            })
            .collect()
    }

    fn tone(rms: f32, seconds: f32) -> Vec<f32> {
        tone_hz(993.0, rms, seconds)
    }

    fn tone_hz(f: f32, rms: f32, seconds: f32) -> Vec<f32> {
        let w = 2.0 * std::f32::consts::PI * f / FS;
        (0..(seconds * FS) as usize).map(|i| rms * 2f32.sqrt() * (i as f32 * w).sin()).collect()
    }

    fn add(a: &[f32], b: &[f32]) -> Vec<f32> {
        a.iter().zip(b).map(|(x, y)| x + y).collect()
    }

    #[test]
    fn closed_squelch_then_signal_is_busy() {
        let mut d = narrow();
        d.push(&vec![0.0; FS as usize]);
        assert!(!d.busy());
        d.push(&tone(0.05, 0.1));
        assert!(d.busy());
        d.push(&vec![0.0; (0.2 * FS) as usize]);
        assert!(!d.busy(), "busy ends after the hold time");
    }

    #[test]
    fn quiet_signal_below_the_minimum_is_not_busy() {
        let mut d = narrow();
        d.push(&vec![0.0; FS as usize]);
        d.push(&tone(0.005, 0.5));
        assert!(!d.busy());
    }

    #[test]
    fn dc_offset_is_not_busy() {
        // A closed squelch measured -42 dBFS rms with -41 dBFS peak: a DC offset.
        let mut d = narrow();
        d.push(&vec![0.0; FS as usize]);
        d.push(&vec![0.02; FS as usize]);
        assert!(!d.busy());
    }

    #[test]
    fn steady_open_squelch_hiss_is_not_busy() {
        // Open squelch measured -27 dBFS rms.
        let mut seed = 1;
        let mut d = narrow();
        d.push(&noise(&mut seed, 0.045, 0.5));
        assert!(!d.busy(), "hiss from the start is background");
        d.push(&noise(&mut seed, 0.045, 10.0));
        assert!(!d.busy());
    }

    #[test]
    fn hiss_returning_after_squelch_opens_is_learned() {
        let mut seed = 2;
        let mut d = narrow();
        d.push(&vec![0.0; FS as usize]);
        d.push(&noise(&mut seed, 0.045, 0.3));
        d.push(&noise(&mut seed, 0.045, HISTORY_S));
        assert!(!d.busy(), "steady hiss becomes background");
    }

    #[test]
    fn short_silence_does_not_lower_the_background() {
        // A VOX hang or our own transmission: silence for 0.3 s, then hiss again.
        let mut seed = 3;
        let mut d = narrow();
        d.push(&noise(&mut seed, 0.045, 3.0));
        d.push(&vec![0.0; (0.3 * FS) as usize]);
        d.push(&noise(&mut seed, 0.045, 0.2));
        assert!(!d.busy());
    }

    #[test]
    fn a_signal_after_a_gap_is_busy_after_the_settle_time() {
        // Starting at once, after a VOX hang, and after the wait for the audio is over.
        for (muted_ms, settles) in [(0, true), (300, true), (1200, false)] {
            let mut d = narrow();
            d.push(&vec![0.0; FS as usize]);
            d.resume();
            d.push(&vec![0.0; muted_ms * 48]);
            let ms = tone(0.05, 0.1).chunks(48).position(|c| {
                d.push(c);
                d.busy()
            });
            let ms = ms.expect("never busy") + 1;
            let limit = 10 * if settles { SETTLE_BLOCKS + 2 } else { 2 };
            assert!(ms <= limit, "muted {muted_ms} ms: busy after {ms} ms");
        }
    }

    #[test]
    fn signal_well_above_hiss_is_busy() {
        let mut seed = 4;
        let mut d = narrow();
        d.push(&noise(&mut seed, 0.045, 3.0));
        let hiss = noise(&mut seed, 0.045, 0.3);
        d.push(&add(&hiss, &tone(0.2, 0.3)));
        assert!(d.busy());
    }

    #[test]
    fn a_wild_sample_does_not_make_it_deaf() {
        // The receiver drops these; a filter that overflows anyway reads busy and starts again.
        for p in [OfdmParams::narrow(), OfdmParams::wide()] {
            for bad in [f32::NAN, f32::INFINITY, f32::MAX, -2e38, 1e38, 1e20] {
                let mut d = BusyDetector::new(&p);
                d.push(&vec![0.0; FS as usize]);
                d.push(&[bad]);
                d.push(&vec![0.0; 480]);
                assert!(d.busy(), "{}: {bad} does not read busy", p.name);
                d.push(&vec![0.0; FS as usize]);
                assert!(!d.busy(), "{}: still busy a second after {bad}", p.name);
                d.push(&tone(0.3, 0.1));
                assert!(d.busy(), "{}: deaf after {bad}", p.name);
            }
        }
    }

    #[test]
    fn ctcss_tone_is_not_busy() {
        // The highest CTCSS tone at 750 Hz deviation on the wide data port.
        // It fades in over 20 ms: a tone that starts abruptly clicks across the band.
        // The click when a squelch opens on a tone reads busy for the hold time; the
        // busy_eval case "strong carrier, CTCSS only" measures it.
        let mut ctcss = tone_hz(254.1, 0.177, 0.5);
        for (i, x) in ctcss.iter_mut().take(960).enumerate() {
            *x *= i as f32 / 960.0;
        }
        let mut d = BusyDetector::new(&OfdmParams::wide());
        d.push(&vec![0.0; FS as usize]);
        for (i, block) in ctcss.chunks(480).enumerate() {
            d.push(block);
            assert!(!d.busy(), "busy after {} ms", 10 * (i + 1));
        }
    }

    #[test]
    fn sound_above_the_band_is_not_busy() {
        let mut d = BusyDetector::new(&OfdmParams::wide());
        d.push(&vec![0.0; FS as usize]);
        for (i, block) in tone_hz(8000.0, 0.1, 0.5).chunks(480).enumerate() {
            d.push(block);
            assert!(!d.busy(), "busy after {} ms", 10 * (i + 1));
        }
    }

    #[test]
    fn broadband_counts_a_ctcss_tone() {
        // What the band limit is for: measured over all of the audio the tone is new sound.
        let mut d = BusyDetector::broadband(FS);
        d.push(&vec![0.0; FS as usize]);
        d.push(&tone_hz(254.1, 0.177, 0.1));
        assert!(d.busy());
    }

    // What an FM receiver gives with the squelch open: hiss with no carrier, and
    // what a strong carrier leaves of it. Only modulation in the band is busy; the
    // step between these two levels is not, in either direction.
    const HISS: f32 = 0.045;
    const QUIETED: f32 = 0.003;

    /// Busy after every 10 ms of `audio`.
    fn trace(d: &mut BusyDetector, audio: &[f32]) -> Vec<bool> {
        audio
            .chunks(480)
            .map(|c| {
                d.push(c);
                d.busy()
            })
            .collect()
    }

    fn busy_ms(t: &[bool]) -> usize {
        10 * t.iter().filter(|&&b| b).count()
    }

    /// Receiver gains the tests run at: the hiss level follows the volume setting.
    const GAINS: [f32; 2] = [1.0, 3.0];

    /// A tone on a carrier that quiets the hiss, at the receiver gain `gain`.
    fn on_carrier(seed: &mut u32, gain: f32, rms: f32, seconds: f32) -> Vec<f32> {
        add(&noise(seed, gain * QUIETED, seconds), &tone(gain * rms, seconds))
    }

    #[test]
    fn a_dead_carrier_and_the_hiss_after_it_are_not_busy() {
        // A repeater's hang, or a station keyed up with no audio.
        for (gain, dead_s) in GAINS.into_iter().flat_map(|g| [0.3, 0.5, 1.0, 3.0].map(|s| (g, s))) {
            let mut seed = 5;
            let mut d = narrow();
            d.push(&noise(&mut seed, gain * HISS, 3.0));
            let carrier = trace(&mut d, &noise(&mut seed, gain * QUIETED, dead_s));
            let after = trace(&mut d, &noise(&mut seed, gain * HISS, 3.0));
            assert_eq!(busy_ms(&carrier), 0, "gain {gain}: busy during a dead carrier of {dead_s} s");
            assert_eq!(busy_ms(&after), 0, "gain {gain}: busy after a dead carrier of {dead_s} s");
        }
    }

    #[test]
    fn hiss_returning_after_a_burst_with_dead_carrier_is_not_busy() {
        // Issue 102: 0.2 s of carrier before the audio and a 0.3 s hang after it.
        let mut seed = 6;
        let mut d = narrow();
        d.push(&noise(&mut seed, HISS, 3.0));
        d.push(&noise(&mut seed, QUIETED, 0.2));
        let burst = trace(&mut d, &on_carrier(&mut seed, 1.0, 0.2, 0.5));
        assert!(burst[3..].iter().all(|&b| b), "not busy for the whole burst");
        let hang = trace(&mut d, &noise(&mut seed, QUIETED, 0.3));
        assert!(!hang[20..].iter().any(|&b| b), "busy more than 200 ms into the hang");
        let after = trace(&mut d, &noise(&mut seed, HISS, 3.0));
        assert_eq!(busy_ms(&after), 0, "busy when the hiss came back");
    }

    #[test]
    fn hiss_returning_after_our_answer_is_not_busy() {
        // The peer's burst with its dead carrier, then our own transmission: none of
        // it is received, however long it is, and the hiss is back when it ends.
        let mut seed = 7;
        let mut d = narrow();
        d.push(&noise(&mut seed, HISS, 3.0));
        d.push(&noise(&mut seed, QUIETED, 0.2));
        d.push(&on_carrier(&mut seed, 1.0, 0.2, 0.5));
        d.push(&noise(&mut seed, QUIETED, 0.3));
        d.resume();
        let after = trace(&mut d, &noise(&mut seed, HISS, 3.0));
        assert_eq!(busy_ms(&after), 0, "busy after our own transmission");
    }

    #[test]
    fn a_steady_signal_stays_busy() {
        // Another modem, or a burst whose header did not decode: 5 s at one level.
        for (gain, open) in GAINS.into_iter().flat_map(|g| [false, true].map(|o| (g, o))) {
            let mut seed = 8;
            let mut d = narrow();
            d.push(&noise(&mut seed, if open { gain * HISS } else { 0.0 }, 3.0));
            let signal = trace(&mut d, &on_carrier(&mut seed, gain, 0.1, 5.0));
            let idle = signal[3..].iter().filter(|&&b| !b).count();
            assert_eq!(idle, 0, "gain {gain}, squelch open {open}: idle for {} ms of the signal", 10 * idle);
        }
    }

    #[test]
    fn a_signal_no_louder_than_the_hiss_is_busy() {
        // At this gain the hiss is about 0.03 RMS in the narrow band and the signal
        // 0.02: 4 dB less, and 6 dB over the minimum. Its carrier has quieted the hiss.
        const GAIN: f32 = 2.5;
        for dead_s in [0.0, 0.2, 1.0] {
            let mut seed = 9;
            let mut d = narrow();
            d.push(&noise(&mut seed, GAIN * HISS, 3.0));
            d.push(&noise(&mut seed, GAIN * QUIETED, dead_s));
            let signal = trace(&mut d, &on_carrier(&mut seed, GAIN, 0.02 / GAIN, 1.0));
            let idle = signal[3..].iter().filter(|&&b| !b).count();
            assert_eq!(idle, 0, "{dead_s} s of dead carrier first: idle for {} ms of the signal", 10 * idle);
        }
    }
}
