//! Channel-busy detection from received audio.
//!
//! The channel is busy while there is sound in the mode's carrier band that is not
//! noise this receiver has been heard to make. An FM receiver has one loud idle state
//! and two quiet ones:
//!
//! | Receiver | In the band | Above the band | Reads |
//! |---|---|---|---|
//! | squelch closed | silence | silence | idle |
//! | squelch open, no carrier | hiss | hiss | idle once the hiss is known |
//! | carrier, no audio | what the carrier leaves of the hiss | the same | idle under the minimum level, or once known |
//! | carrier with modulation | the signal, often quieter than the hiss | what the carrier leaves | busy |
//!
//! One level cannot tell these apart: a signal may be quieter than the hiss it
//! replaces, and the hiss that returns when a carrier drops is louder than the carrier.
//! So a noise is remembered as a pair of levels ([`Noise`]), in the band and above it.
//! The transmitter cuts every burst off just above the top carrier, so a carrier's
//! audio adds little above the band, while the carrier itself takes the hiss away
//! there.
//!
//! Nothing is assumed about what a radio's noise looks like. A sound becomes a noise
//! in one of three ways:
//!
//! - It has held one level for longer than a burst can last (`ACCEPT_S`). Hiss
//!   therefore reads busy the first time it is heard, at start-up too.
//! - The channel has been busy for that long without a break. Then the background of
//!   what was heard is a noise: of the sounds with the most power above the band,
//!   which no carrier has quieted, the quietest.
//! - It is a steady level that follows straight on something much louder and no
//!   broader on the same carrier (`FLOOR_S`): what a carrier leaves when its audio
//!   stops. A noisy carrier's hang therefore reads busy for that long. On a radio
//!   that passes nothing above the band it reads busy for all of the hang.
//!
//! Hiss that is first heard in pieces shorter than `ACCEPT_S`, between the
//! transmissions of a busy channel, may stay unknown until one piece lasts that long.
//!
//! A noise is forgotten once the channel has been idle without it for `FORGET_S`, or
//! for `KEEP_S` if it has gone away, come back and stayed, as the hiss between
//! transmissions does. Only the part of each idle stretch past `PAUSE_S` counts, and
//! time in which something keeps the channel busy does not: hiss is not forgotten
//! because someone talks for a minute, nor in the dead carrier around each burst of
//! a long exchange.
//!
//! `MAX_NOISES` are remembered. When a new one needs a place, a carrier's noise
//! gives up its place first: it is learned again in `FLOOR_S`, the hiss only in
//! `ACCEPT_S`.
//!
//! Only the carrier band can make the channel busy. Sound outside it (a CTCSS tone,
//! mains hum, hiss or a whistle above the band) cannot.

use std::collections::VecDeque;
use vardefm_dsp::filter::Chain;
use vardefm_dsp::OfdmParams;

/// Busy needs at least this level (RMS, full scale = 1).
const MIN_RMS: f32 = 0.01;
/// Two powers within this factor of each other are at one level (6 dB).
const WITHIN: f32 = 4.0;
/// A block is a remembered noise while its power in the band is at most this many
/// times the noise's (4 dB). Less than `WITHIN`, which bounds it downwards: a signal
/// on top of a noise adds power, and a quiet voice adds little.
const OVER: f32 = 2.5;
/// Level measurement block, seconds.
const BLOCK_S: f32 = 0.01;
/// How long the channel stays busy after the last loud block, seconds.
const HOLD_S: f32 = 0.15;
/// Once the channel has been busy for this long, the background of what was heard
/// is taken for noise, seconds. Longer than a burst, so that no burst is.
const ACCEPT_S: f32 = 10.0;
/// The background is this quantile of the levels in the band: pauses in speech are
/// a carrier's noise, the speech is not.
const BACKGROUND: f32 = 0.2;
/// A level that has held for this long straight after something louder on the same
/// carrier is that carrier's noise, seconds.
const FLOOR_S: f32 = 0.3;
/// How much louder (10 dB): more than the step between the parts of one signal.
const LOUDER: f32 = 10.0;
/// For how much of the `FLOOR_S` before it, seconds: more than a click or the thump
/// of a transmitter keying up.
const LOUDER_S: f32 = 0.1;
/// A noise is forgotten when the channel has been idle without it for this long in
/// all, seconds.
const FORGET_S: f32 = 10.0;
/// The start of each idle stretch without a noise that does not count towards
/// forgetting it, seconds. Longer than a pause in speech, a squelch that chatters
/// or the dead carrier before and after a burst: those add up over a long exchange
/// in which the hiss never returns for `CONFIRM_S`. The price: bursts at the level
/// of a long signal that was taken for a noise stay unheard for as long as they
/// come no further apart than this.
const PAUSE_S: f32 = 3.0;
/// A stay of this length sets that time back, seconds. Longer than a burst: bursts
/// at the level of a long signal that was taken for a noise must not keep it alive.
const CONFIRM_S: f32 = crate::MAX_PAYLOAD_SECONDS + 1.0;
/// What a noise that has gone away, come back and stayed for `CONFIRM_S` gets in
/// place of `FORGET_S`, seconds.
const KEEP_S: f32 = 300.0;
/// How far a noise moves, in dB, towards each block that is heard as it: it follows
/// a slow drift, such as a receiver warming up. Every such block moves it: a level
/// left at the edge of the noise would be busy in some blocks and not in others
/// for good.
const TRACK: f32 = 0.05;
/// Noises remembered at once: the hiss, and one more (a repeater's noisy carrier).
const MAX_NOISES: usize = 2;
/// The measured band starts at least this high. CTCSS tones reach 254.1 Hz, too
/// close under the lowest wide carrier (281 Hz) to be filtered out there; the two
/// wide carriers below this carry little of a burst's power.
const MIN_LOW_HZ: f32 = 400.0;
/// The level above the band is measured from this multiple of the top carrier's
/// frequency. The transmitter's low-pass is at 1.15 times it.
const ABOVE_BAND: f32 = 1.3;
/// Power above the band under which there is nothing there but the sound card's own
/// noise (-70 dBFS): all such levels count as the same.
const ABOVE_FLOOR: f32 = 1e-7;
/// After our own transmission the radio is muted until it is back on receive (a
/// handheld takes tens of ms, a VOX interface holds the transmitter for its hang
/// time), and then the audio comes back abruptly: on a steady sound such as a CTCSS
/// tone that clicks into the band. Nothing is measured until the audio comes back,
/// nor for this many blocks after it (20 ms).
const SETTLE_BLOCKS: usize = 2;
/// Audio that comes back later than this many blocks after the transmission (1 s)
/// is an ordinary onset.
const RETURN_BLOCKS: usize = 100;

fn blocks(seconds: f32) -> usize {
    (seconds / BLOCK_S).round() as usize
}

fn near(a: f32, b: f32) -> bool {
    a < WITHIN * b && b < WITHIN * a
}

/// A steady sound that is not a signal: its power in the band and above it.
#[derive(Clone, Copy, Debug)]
struct Noise {
    band: f32,
    above: f32,
    /// Blocks since it was last heard.
    gone: usize,
    /// Blocks it has now been heard for, not counting breaks shorter than the hold.
    stay: usize,
    /// Blocks the channel has now been idle without it.
    lone: usize,
    /// Those of them past `PAUSE_S` since it was last renewed.
    age: usize,
    /// A carrier's noise is renewed when it is heard straight after a sound, ours
    /// included: it then most likely is what that carrier leaves. Alone it may be a
    /// burst at a level that was mistaken for a carrier's noise, which must not keep
    /// it alive. A station at such a level that answers us at once does keep it.
    /// Any other noise is renewed by a stay of `CONFIRM_S`.
    carrier: bool,
    /// It has gone away and come back.
    back: bool,
    /// It has come back and stayed.
    kept: bool,
}

impl Noise {
    /// More power above the band than the noise has is no carrier: a carrier takes
    /// power away there, a whistle or a pop adds it.
    fn is(&self, band: f32, above: f32) -> bool {
        band < OVER * self.band && self.band < WITHIN * band && self.above < WITHIN * above
    }
}

/// Blocks in a row that are no known noise and at one level: their mean powers,
/// their number, and how many of the `FLOOR_S` before them were louder on the same
/// carrier.
#[derive(Clone, Copy, Default)]
struct Run {
    band: f32,
    above: f32,
    len: usize,
    louder_before: usize,
}

pub struct BusyDetector {
    /// Band-pass filter (empty: broadband).
    band: Chain,
    /// High-pass filter above the band (none: only the level in the band is known).
    above: Option<Chain>,
    /// Samples in a block, and in the hold.
    block: usize,
    hold: usize,
    /// Sum and sum of squares of the current partial block in the band, and the sum
    /// of squares above it.
    sum: f64,
    sq: f64,
    above_sq: f64,
    n: usize,
    noises: Vec<Noise>,
    /// Power of the last block in the band and above it.
    last: (f32, f32),
    /// The last block was over the minimum level and no known noise.
    unknown: bool,
    /// Blocks measured since our last transmission.
    since_tx: usize,
    /// Samples since the last loud block.
    quiet: usize,
    /// Blocks the channel has now been busy for, and the powers of those of them
    /// that were no known noise, newest last (`ACCEPT_S` of them).
    busy_blocks: usize,
    spell: VecDeque<(f32, f32)>,
    run: Run,
    /// The last blocks that were no known noise, newest last (`FLOOR_S` of them).
    recent: VecDeque<(f32, f32)>,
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
        // 16th order: the top carrier comes out 36 dB down.
        let above = Chain::highpass8(p.fs, ABOVE_BAND * hi).then(Chain::highpass8(p.fs, ABOVE_BAND * hi));
        Self::with_filters(p.fs, band, Some(above))
    }

    #[cfg(test)]
    pub(crate) fn band_filter(p: &OfdmParams) -> Chain {
        Self::new(p).band
    }

    /// Measures all of the audio as one band (for comparison).
    #[cfg(test)]
    pub(crate) fn broadband(fs: f32) -> Self {
        Self::with_filters(fs, Chain::new(), None)
    }

    fn with_filters(fs: f32, band: Chain, above: Option<Chain>) -> Self {
        let block = (BLOCK_S * fs).round().max(1.0) as usize;
        Self {
            band,
            above,
            block,
            hold: (HOLD_S * fs) as usize,
            sum: 0.0,
            sq: 0.0,
            above_sq: 0.0,
            n: 0,
            noises: Vec::new(),
            last: (0.0, ABOVE_FLOOR),
            unknown: false,
            since_tx: usize::MAX / 2,
            quiet: usize::MAX / 2,
            busy_blocks: 0,
            spell: VecDeque::new(),
            run: Run::default(),
            recent: VecDeque::new(),
            // The stream starts as the audio does after a gap.
            wait: RETURN_BLOCKS * block,
            muted: None,
            settle: 0,
        }
    }

    pub fn busy(&self) -> bool {
        self.quiet < self.hold
    }

    /// Power of the last measured block in the band and above it (full scale = 1).
    /// The power above the band is never under that of the sound card's own noise.
    pub fn levels(&self) -> (f32, f32) {
        self.last
    }

    /// The powers, in the band and above it, of the noises now remembered.
    pub fn noises(&self) -> Vec<(f32, f32)> {
        self.noises.iter().map(|z| (z.band, z.above)).collect()
    }

    /// We transmitted, and the next audio does not follow on from the last. Nothing is
    /// measured while the audio stays where it starts (the muted radio, maybe with a
    /// DC offset), for at most `RETURN_BLOCKS`, nor for `SETTLE_BLOCKS` after it moves.
    /// A sound that moves less than `MIN_RMS` cannot read busy anyway. The filters
    /// keep running: reset, they would click the same way when a tone comes back.
    ///
    /// A busy spell from before the transmission ends here: the hold bridges short
    /// pauses in what we hear, and what we heard before we keyed up says nothing about
    /// now. Bursts that we answer one by one do not add up to `ACCEPT_S`. What is
    /// known of the receiver's noise stays.
    pub fn resume(&mut self) {
        self.quiet = usize::MAX / 2;
        self.unknown = false;
        self.since_tx = 0;
        self.end_spell();
        self.end_run();
        (self.sum, self.sq, self.above_sq, self.n) = (0.0, 0.0, 0.0, 0);
        self.wait = RETURN_BLOCKS * self.block;
        self.muted = None;
        self.settle = 0;
    }

    pub fn push(&mut self, mut samples: &[f32]) {
        if self.wait > 0 || self.settle > 0 {
            samples = self.after_gap(samples);
        }
        for &x in samples {
            let y = self.band.process(x);
            self.sum += y as f64;
            self.sq += (y * y) as f64;
            if let Some(above) = &mut self.above {
                let z = above.process(x);
                self.above_sq += (z * z) as f64;
            }
            self.n += 1;
            if self.n == self.block {
                self.end_block();
            }
        }
    }

    /// Runs the filters over the samples that `resume` leaves unmeasured and returns the rest.
    fn after_gap<'a>(&mut self, samples: &'a [f32]) -> &'a [f32] {
        for (i, &x) in samples.iter().enumerate() {
            if self.wait == 0 && self.settle == 0 {
                return &samples[i..];
            }
            self.band.process(x);
            if let Some(above) = &mut self.above {
                above.process(x);
            }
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
        let above = (self.above_sq / n) as f32;
        (self.sum, self.sq, self.above_sq, self.n) = (0.0, 0.0, 0.0, 0);
        if !power.is_finite() || !above.is_finite() {
            // A NaN, an Inf or a sample far beyond full scale (the receiver drops those)
            // got into a filter, whose state would stay NaN for good. Start them again,
            // and read busy for the hold time: safer than not hearing anything.
            self.band.reset();
            if let Some(above) = &mut self.above {
                above.reset();
            }
            self.quiet = 0;
            return;
        }
        let (power, above) = (power.max(0.0), above.max(ABOVE_FLOOR));
        self.last = (power, above);

        let known = self.hear_noises(power, above);
        // One such block alone is not a signal: where a noise starts or stops, one
        // block holds part of it and fits nothing, and a squelch clicks as it closes.
        let unknown = power > MIN_RMS * MIN_RMS && !known;
        let loud = unknown && self.unknown;
        self.unknown = unknown;
        self.quiet = if loud { 0 } else { self.quiet.saturating_add(self.block) };
        let idle = !self.busy();
        for z in &mut self.noises {
            z.lone = if idle && z.gone > 0 { z.lone + 1 } else { 0 };
            z.age += (z.lone > blocks(PAUSE_S)) as usize;
        }
        self.noises.retain(|z| z.age <= blocks(if z.kept { KEEP_S } else { FORGET_S }));

        if known {
            self.end_run();
        } else {
            self.follow(power, above, unknown);
        }
        let run = self.run;
        if run.len > blocks(ACCEPT_S) {
            // Also when the channel was not busy all that time: a level at the
            // minimum is over it in some blocks and under it in others.
            return self.learn(run.band, run.above, false);
        }
        if !self.busy() {
            return self.end_spell();
        }
        self.busy_blocks += 1;
        if unknown {
            if self.spell.len() == blocks(ACCEPT_S) {
                self.spell.pop_front();
            }
            self.spell.push_back((power, above));
        }
        // Noise has power above the band. Without it this could be a quiet station
        // straight after a loud one.
        let noise = run.above > WITHIN * ABOVE_FLOOR;
        if noise && run.len == blocks(FLOOR_S) && run.louder_before >= blocks(LOUDER_S) {
            self.learn(run.band, run.above, true);
        } else if self.busy_blocks > blocks(ACCEPT_S) {
            let (band, above) = self.background();
            self.learn(band, above, false);
        }
    }

    /// Whether the block is a remembered noise. Noises follow what is heard as them.
    fn hear_noises(&mut self, power: f32, above: f32) -> bool {
        let away = self.hold / self.block;
        let after_sound = self.busy() || self.since_tx < away;
        self.since_tx = self.since_tx.saturating_add(1);
        let mut known = false;
        for z in &mut self.noises {
            if z.is(power, above) {
                known = true;
                z.band *= (power / z.band).powf(TRACK);
                if near(above, z.above) {
                    z.above *= (above / z.above).powf(TRACK);
                }
                z.back |= z.gone >= away;
                z.gone = 0;
                z.stay += 1;
                if if z.carrier { after_sound } else { z.stay >= blocks(CONFIRM_S) } {
                    z.age = 0;
                }
                z.kept |= z.back && z.stay >= blocks(CONFIRM_S);
            } else {
                z.gone += 1;
                if z.gone >= away {
                    z.stay = 0;
                }
            }
        }
        known
    }

    /// Adds a block to the run of blocks at one level, or starts a run with it if it
    /// is `unknown`. A block of the run that dips under the minimum level does not
    /// end it.
    fn follow(&mut self, power: f32, above: f32, unknown: bool) {
        let run = &mut self.run;
        if run.len > 0 && near(power, run.band) && near(above, run.above) {
            run.len += 1;
            // The mean of the run, and of its last second once it is longer.
            let n = run.len.min(blocks(1.0)) as f32;
            run.band += (power - run.band) / n;
            run.above += (above - run.above) / n;
        } else if unknown {
            // A burst adds some power above the band to what its carrier leaves
            // there, so the louder sound may have more of it, not less. But it has no
            // smaller share of its power in the band than the carrier's noise has:
            // hiss before a burst is louder too, and broader.
            let louder = |&&(b, a): &&(f32, f32)| b > LOUDER * power && a * WITHIN > above && b * above > power * a;
            *run = Run { band: power, above, len: 1, louder_before: self.recent.iter().filter(louder).count() };
        } else {
            return self.end_run();
        }
        if self.recent.len() == blocks(FLOOR_S) {
            self.recent.pop_front();
        }
        self.recent.push_back((power, above));
    }

    /// The background of the busy spell: of its blocks with the most power above the
    /// band (within `WITHIN` of the 90th percentile), the `BACKGROUND` quantile of
    /// the power in the band, and the median above it. With hiss and bursts in the
    /// spell that is the hiss, whichever is louder in the band.
    fn background(&self) -> (f32, f32) {
        let quantile = |v: &mut Vec<f32>, q: f32| {
            v.sort_by(f32::total_cmp);
            v[(q * (v.len() - 1) as f32) as usize]
        };
        let top = quantile(&mut self.spell.iter().map(|x| x.1).collect(), 0.9);
        let unquieted = || self.spell.iter().filter(|x| x.1 * WITHIN > top);
        let band = quantile(&mut unquieted().map(|x| x.0).collect(), BACKGROUND);
        (band, quantile(&mut unquieted().map(|x| x.1).collect(), 0.5))
    }

    /// Takes a sound for a noise: the channel is idle at once.
    fn learn(&mut self, band: f32, above: f32, carrier: bool) {
        if self.noises.len() == MAX_NOISES {
            // The one least worth keeping: a carrier's noise (a channel has one hiss
            // and may have many carriers, and a carrier's noise is learned again in
            // `FLOOR_S`, the hiss in `ACCEPT_S` at best), then not confirmed, then
            // nearest to forgotten, then longest unheard.
            let worth = |z: &Noise| (!z.carrier, z.kept, usize::MAX - z.age);
            let less = |a: &usize, b: &usize| {
                let (a, b) = (&self.noises[*a], &self.noises[*b]);
                worth(a).cmp(&worth(b)).then(b.gone.cmp(&a.gone))
            };
            let i = (0..MAX_NOISES).min_by(less).unwrap();
            self.noises.swap_remove(i);
        }
        self.noises.push(Noise { band, above, gone: 0, stay: 0, lone: 0, age: 0, carrier, back: false, kept: false });
        self.quiet = usize::MAX / 2;
        self.end_spell();
        self.end_run();
    }

    /// The channel is idle. A run of blocks at one level may go on: see `ACCEPT_S`.
    fn end_spell(&mut self) {
        self.busy_blocks = 0;
        self.spell.clear();
    }

    fn end_run(&mut self) {
        self.run = Run::default();
        self.recent.clear();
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
    fn steady_open_squelch_hiss_is_busy_only_until_it_is_known() {
        // Open squelch measured -27 dBFS rms. It may be a signal until it has lasted
        // longer than one can.
        let mut seed = 1;
        let mut d = narrow();
        d.push(&noise(&mut seed, 0.045, ACCEPT_S + 0.5));
        assert!(!d.busy(), "hiss is still busy");
        let later = trace(&mut d, &noise(&mut seed, 0.045, 30.0));
        assert_eq!(busy_ms(&later), 0, "busy again on the same hiss");
    }

    #[test]
    fn hiss_returning_after_squelch_opens_is_learned() {
        let mut seed = 2;
        let mut d = narrow();
        d.push(&vec![0.0; FS as usize]);
        d.push(&noise(&mut seed, 0.045, 0.3));
        d.push(&noise(&mut seed, 0.045, ACCEPT_S));
        assert!(!d.busy(), "steady hiss becomes background");
    }

    #[test]
    fn short_silence_does_not_lower_the_background() {
        // A VOX hang or our own transmission: silence for 0.3 s, then hiss again.
        let mut seed = 3;
        let mut d = narrow();
        d.push(&noise(&mut seed, 0.045, ACCEPT_S + 1.0));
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
            // Two blocks make a signal, and the tone may start part-way into the first.
            let limit = 10 * if settles { SETTLE_BLOCKS + 3 } else { 3 };
            assert!(ms <= limit, "muted {muted_ms} ms: busy after {ms} ms");
        }
    }

    #[test]
    fn signal_well_above_hiss_is_busy() {
        let mut seed = 4;
        let mut d = narrow();
        d.push(&noise(&mut seed, 0.045, ACCEPT_S + 1.0));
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
            d.push(&noise(&mut seed, gain * HISS, ACCEPT_S + 1.0));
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
        d.push(&noise(&mut seed, HISS, ACCEPT_S + 1.0));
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
        d.push(&noise(&mut seed, HISS, ACCEPT_S + 1.0));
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
            d.push(&noise(&mut seed, if open { gain * HISS } else { 0.0 }, ACCEPT_S + 1.0));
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
            d.push(&noise(&mut seed, GAIN * HISS, ACCEPT_S + 1.0));
            d.push(&noise(&mut seed, GAIN * QUIETED, dead_s));
            let signal = trace(&mut d, &on_carrier(&mut seed, GAIN, 0.02 / GAIN, 1.0));
            let idle = signal[3..].iter().filter(|&&b| !b).count();
            assert_eq!(idle, 0, "{dead_s} s of dead carrier first: idle for {} ms of the signal", 10 * idle);
        }
    }
    /// The hold after the last loud block, and the block it ends in.
    const HOLD_MS: usize = (1000.0 * (HOLD_S + BLOCK_S)) as usize;

    /// A carrier's own noise in the band, over the minimum level: a weak repeater.
    const NOISY: f32 = 0.06;

    /// Carrier, burst and hang on a noisy carrier, from a closed squelch.
    fn noisy_over(d: &mut BusyDetector, seed: &mut u32, lead_s: f32, hang_s: f32) -> [Vec<bool>; 3] {
        let lead = trace(d, &noise(seed, NOISY, lead_s));
        let burst = trace(d, &add(&noise(seed, NOISY, 1.0), &tone(0.2, 1.0)));
        let hang = trace(d, &noise(seed, NOISY, hang_s));
        [lead, burst, hang]
    }

    #[test]
    fn a_noisy_carriers_hang_is_busy_once_and_briefly() {
        let mut seed = 21;
        let mut d = narrow();
        d.push(&vec![0.0; FS as usize]);
        let [lead, burst, hang] = noisy_over(&mut d, &mut seed, 0.5, 2.0);
        assert!(busy_ms(&lead) > 400, "an unknown sound is busy");
        assert!(burst.iter().all(|&b| b), "not busy for the whole burst");
        let limit = (1000.0 * (FLOOR_S + 0.05)) as usize;
        assert!(busy_ms(&hang) <= limit, "busy for {} ms of the hang", busy_ms(&hang));
        // The next transmission through the repeater, after it has dropped.
        d.push(&vec![0.0; 3 * FS as usize]);
        let [lead, burst, hang] = noisy_over(&mut d, &mut seed, 0.5, 2.0);
        assert_eq!(busy_ms(&lead), 0, "busy on the carrier before the burst");
        assert!(burst[3..].iter().all(|&b| b), "not busy for the whole burst");
        assert!(busy_ms(&hang) <= HOLD_MS, "busy for {} ms of the hang", busy_ms(&hang));
    }

    #[test]
    fn a_quiet_signal_after_a_loud_one_is_busy() {
        // Two stations: the weaker one is not the stronger one's carrier noise,
        // whether or not the squelch closes between them.
        for gap_s in [0.0, 0.5] {
            let mut d = narrow();
            d.push(&vec![0.0; FS as usize]);
            d.push(&tone(0.3, 1.0));
            d.push(&vec![0.0; (gap_s * FS) as usize]);
            // A click where the first one drops, of the kind a noise never follows.
            d.push(&tone(0.5, 0.02));
            let weak = trace(&mut d, &tone_hz(1500.0, 0.03, 3.0));
            assert!(weak[3..].iter().all(|&b| b), "gap {gap_s} s: idle during the weaker signal");
        }
    }

    #[test]
    fn a_long_signal_is_forgotten_when_it_ends() {
        let mut d = narrow();
        d.push(&vec![0.0; FS as usize]);
        let long = trace(&mut d, &tone(0.1, 3.0 * ACCEPT_S));
        assert!(long[3..(ACCEPT_S / BLOCK_S) as usize].iter().all(|&b| b), "idle before a burst could have ended");
        assert!(!d.busy(), "a sound that never ends keeps the modem from transmitting");
        d.push(&vec![0.0; ((PAUSE_S + FORGET_S + 1.0) * FS) as usize]);
        let burst = trace(&mut d, &tone(0.1, 2.0));
        assert!(burst[3..].iter().all(|&b| b), "idle on a burst at the level of the long signal");
    }

    #[test]
    fn hiss_is_remembered_through_a_long_transmission() {
        let mut seed = 22;
        let mut d = narrow();
        d.push(&noise(&mut seed, HISS, ACCEPT_S + 1.0));
        // A burst on a strong carrier, and the hiss comes back and stays.
        d.push(&on_carrier(&mut seed, 1.0, 0.2, 1.0));
        d.push(&noise(&mut seed, HISS, CONFIRM_S + 1.0));
        // Then a minute of someone talking.
        let talk = trace(&mut d, &on_carrier(&mut seed, 1.0, 0.2, 60.0));
        assert!(talk[3..(ACCEPT_S / BLOCK_S) as usize].iter().all(|&b| b));
        let back = trace(&mut d, &noise(&mut seed, HISS, 5.0));
        assert!(busy_ms(&back) <= HOLD_MS, "hiss busy for {} ms after a long transmission", busy_ms(&back));
    }

    #[test]
    fn a_noise_that_wavers_is_learned() {
        // 6 dB peak to peak at 2 Hz: no run of blocks at one level.
        let mut d = narrow();
        d.push(&vec![0.0; FS as usize]);
        let w = 2.0 * std::f32::consts::PI * 2.0 / FS;
        let audio: Vec<f32> =
            tone(0.1, 60.0).iter().enumerate().map(|(i, x)| x * 10f32.powf(0.15 * (i as f32 * w).sin())).collect();
        let t = trace(&mut d, &audio);
        let late = busy_ms(&t[t.len() / 2..]);
        assert!(late < 1000, "busy for {late} ms of the last 30 s");
    }

    #[test]
    fn traffic_before_the_hiss_is_known_teaches_the_hiss() {
        // Bursts quieter in the band than the hiss, from 3 s after start-up.
        const GAIN: f32 = 3.0;
        let mut seed = 24;
        let mut d = narrow();
        d.push(&noise(&mut seed, GAIN * HISS, 3.0));
        let mut last = (vec![], vec![]);
        for _ in 0..12 {
            let burst = trace(&mut d, &on_carrier(&mut seed, GAIN, 0.02 / GAIN, 2.0));
            last = (burst, trace(&mut d, &noise(&mut seed, GAIN * HISS, 1.0)));
        }
        assert!(last.0[3..].iter().all(|&b| b), "idle during a burst");
        assert!(busy_ms(&last.1) <= HOLD_MS, "hiss busy for {} ms after a burst", busy_ms(&last.1));
    }

    #[test]
    fn bursts_after_a_long_signal_are_heard_again() {
        // The long signal was taken for a noise. Bursts at its level do not keep it.
        let mut d = narrow();
        d.push(&vec![0.0; FS as usize]);
        d.push(&tone(0.1, ACCEPT_S + 2.0));
        let mut last = vec![];
        for _ in 0..8 {
            d.push(&vec![0.0; ((PAUSE_S + 2.0) * FS) as usize]);
            last = trace(&mut d, &tone(0.1, 2.0));
        }
        assert!(last[3..].iter().all(|&b| b), "idle during the eighth burst after the long signal");
    }

    #[test]
    fn hiss_heard_once_is_remembered_while_someone_talks() {
        let mut seed = 25;
        let mut d = narrow();
        d.push(&noise(&mut seed, HISS, ACCEPT_S + 1.0));
        // 30 s at two levels, like speech: never idle for long.
        for _ in 0..75 {
            d.push(&on_carrier(&mut seed, 1.0, 0.3, 0.2));
            d.push(&on_carrier(&mut seed, 1.0, 0.05, 0.2));
        }
        let back = trace(&mut d, &noise(&mut seed, HISS, 5.0));
        assert!(busy_ms(&back) <= HOLD_MS, "hiss busy for {} ms after a long transmission", busy_ms(&back));
    }

    #[test]
    fn a_whistle_above_the_band_is_not_busy_on_known_hiss() {
        let mut seed = 26;
        let mut d = narrow();
        d.push(&noise(&mut seed, HISS, ACCEPT_S + 1.0));
        let hiss = noise(&mut seed, HISS, 5.0);
        let with = trace(&mut d, &add(&hiss, &tone_hz(8000.0, 0.1, 5.0)));
        let after = trace(&mut d, &noise(&mut seed, HISS, 5.0));
        assert_eq!((busy_ms(&with), busy_ms(&after)), (0, 0));
    }

    #[test]
    fn a_level_at_the_minimum_is_learned() {
        // White noise that is at MIN_RMS in the narrow band: over it in half the blocks.
        let mut seed = 27;
        let mut d = narrow();
        let t = trace(&mut d, &noise(&mut seed, 0.0327, 40.0));
        let late = busy_ms(&t[2500..]);
        assert_eq!(late, 0, "busy for {late} ms of the last 15 s");
    }

    #[test]
    fn bursts_that_we_answer_do_not_add_up_to_a_noise() {
        let mut d = narrow();
        d.push(&vec![0.0; FS as usize]);
        for i in 0..8 {
            let burst = trace(&mut d, &tone(0.1, 3.0));
            assert!(burst[SETTLE_BLOCKS + 4..].iter().all(|&b| b), "idle during burst {i}");
            d.push(&vec![0.0; (0.05 * FS) as usize]);
            d.resume();
            d.push(&vec![0.0; (0.2 * FS) as usize]);
        }
    }

    #[test]
    fn hiss_turned_down_is_busy_once_and_bursts_are_still_heard() {
        // Loud enough that the quietest setting is well over the minimum level.
        const GAIN: f32 = 8.0;
        for down in [0.5, 0.4, 0.25] {
            let mut seed = 23;
            let mut d = narrow();
            d.push(&noise(&mut seed, GAIN * HISS, ACCEPT_S + 1.0));
            let t = trace(&mut d, &noise(&mut seed, GAIN * HISS * down, 3.0 * ACCEPT_S));
            let limit = (1000.0 * (ACCEPT_S + 0.5)) as usize;
            assert!(busy_ms(&t) <= limit, "volume x {down}: hiss busy for {} ms", busy_ms(&t));
            let burst = trace(&mut d, &on_carrier(&mut seed, GAIN * down, 0.2, 1.0));
            assert!(burst[3..].iter().all(|&b| b), "volume x {down}: burst not busy");
            let back = trace(&mut d, &noise(&mut seed, GAIN * HISS * down, 2.0));
            assert!(busy_ms(&back) <= HOLD_MS, "volume x {down}: hiss busy for {} ms after the burst", busy_ms(&back));
        }
    }

    #[test]
    fn bursts_far_under_unknown_hiss_are_not_carrier_noise() {
        // As `traffic_before_the_hiss_is_known_teaches_the_hiss`, at a receiver gain
        // that puts the hiss 15 dB over the bursts in the band: the hiss is not the
        // louder sound on the same carrier that the `FLOOR_S` rule is about.
        const GAIN: f32 = 8.0;
        let mut seed = 31;
        let mut d = narrow();
        d.push(&noise(&mut seed, GAIN * HISS, 3.0));
        let mut last = (vec![], vec![]);
        for _ in 0..12 {
            let burst = trace(&mut d, &on_carrier(&mut seed, GAIN, 0.02 / GAIN, 2.0));
            last = (burst, trace(&mut d, &noise(&mut seed, GAIN * HISS, 1.0)));
        }
        let idle = last.0[3..].iter().filter(|&&b| !b).count();
        assert_eq!(idle, 0, "idle for {} ms of a burst", 10 * idle);
        assert!(busy_ms(&last.1) <= HOLD_MS, "hiss busy for {} ms after a burst", busy_ms(&last.1));
    }

    #[test]
    fn hiss_is_remembered_through_many_dead_carriers() {
        // An exchange between two other stations, each with its carrier up for half a
        // second before and after its burst, and 2 s of hiss between them: the time
        // without the hiss adds up to far more than `FORGET_S`.
        let mut seed = 32;
        let mut d = narrow();
        d.push(&noise(&mut seed, HISS, ACCEPT_S + 1.0));
        let mut worst = 0;
        for _ in 0..40 {
            d.push(&noise(&mut seed, QUIETED, 0.5));
            d.push(&on_carrier(&mut seed, 1.0, 0.2, 1.0));
            d.push(&noise(&mut seed, QUIETED, 0.5));
            worst = worst.max(busy_ms(&trace(&mut d, &noise(&mut seed, HISS, 2.0))));
        }
        assert!(worst <= HOLD_MS, "hiss busy for {worst} ms after a transmission");
    }

    #[test]
    fn hiss_is_remembered_through_speech_with_pauses() {
        // One station talking for a minute on a strong carrier, with a pause of
        // 0.4 s after every 0.6 s of speech: 24 s of pauses in all.
        let mut seed = 33;
        let mut d = narrow();
        d.push(&noise(&mut seed, HISS, ACCEPT_S + 1.0));
        for _ in 0..60 {
            d.push(&on_carrier(&mut seed, 1.0, 0.2, 0.6));
            d.push(&noise(&mut seed, QUIETED, 0.4));
        }
        let back = trace(&mut d, &noise(&mut seed, HISS, 5.0));
        assert!(busy_ms(&back) <= HOLD_MS, "hiss busy for {} ms after the transmission", busy_ms(&back));
    }

    #[test]
    fn a_signal_that_adds_6_db_to_the_hiss_is_busy() {
        // A carrier too weak to quiet the hiss: its signal adds to it. At this gain
        // the hiss is 0.037 RMS in the narrow band, and with the tone 6.5 dB more.
        const GAIN: f32 = 3.0;
        let mut seed = 31;
        let mut d = narrow();
        d.push(&noise(&mut seed, GAIN * HISS, ACCEPT_S + 1.0));
        let hiss = noise(&mut seed, GAIN * HISS, 5.0);
        let signal = trace(&mut d, &add(&hiss, &tone(0.07, 5.0)));
        let idle = signal[3..].iter().filter(|&&b| !b).count();
        assert_eq!(idle, 0, "idle for {} ms of a signal 6.5 dB over the hiss", 10 * idle);
    }

    #[test]
    fn hiss_that_drifts_is_followed() {
        // A receiver warming up: 8 dB louder after 40 s.
        let mut seed = 32;
        let mut d = narrow();
        d.push(&noise(&mut seed, HISS, ACCEPT_S + 1.0));
        let n = 40.0 * FS;
        let drift: Vec<f32> =
            noise(&mut seed, HISS, 40.0).iter().enumerate().map(|(i, x)| x * 10f32.powf(0.4 * i as f32 / n)).collect();
        let t = trace(&mut d, &drift);
        assert_eq!(busy_ms(&t), 0, "busy for {} ms of hiss that drifts", busy_ms(&t));
    }

    #[test]
    fn a_carriers_noise_is_remembered_from_one_transmission_to_the_next() {
        // Six transmissions through a repeater that drops for 6 s after each: the
        // time that counts towards forgetting is longer than FORGET_S in all.
        let mut seed = 33;
        let mut d = narrow();
        d.push(&vec![0.0; FS as usize]);
        for i in 0..6 {
            let [lead, _, _] = noisy_over(&mut d, &mut seed, 0.5, 1.0);
            assert!(i == 0 || busy_ms(&lead) == 0, "transmission {i}: busy on the carrier before the burst");
            d.push(&vec![0.0; ((PAUSE_S + 3.0) * FS) as usize]);
        }
    }

    #[test]
    fn a_noise_that_came_back_is_forgotten_in_the_end() {
        // A long signal that went away, came back and stayed is kept, but not for good.
        let mut d = narrow();
        d.push(&vec![0.0; FS as usize]);
        d.push(&tone(0.1, ACCEPT_S + 2.0));
        d.push(&vec![0.0; FS as usize]);
        d.push(&tone(0.1, CONFIRM_S + 1.0));
        d.push(&vec![0.0; ((PAUSE_S + FORGET_S + 1.0) * FS) as usize]);
        let kept = trace(&mut d, &tone(0.1, 1.0));
        assert_eq!(busy_ms(&kept), 0, "not kept past FORGET_S");
        d.push(&vec![0.0; ((PAUSE_S + KEEP_S + 1.0) * FS) as usize]);
        let burst = trace(&mut d, &tone(0.1, 2.0));
        assert!(burst[3..].iter().all(|&b| b), "idle on a burst at the level of a noise last heard over KEEP_S ago");
    }

    #[test]
    fn a_hang_is_learned_after_a_burst_with_more_power_above_the_band() {
        // The burst leaves 8 dB more above the band than its carrier's noise does.
        let mut seed = 34;
        let mut d = narrow();
        d.push(&vec![0.0; FS as usize]);
        d.push(&noise(&mut seed, NOISY, 0.5));
        let burst = add(&noise(&mut seed, NOISY, 1.0), &tone(0.2, 1.0));
        d.push(&add(&burst, &tone_hz(5000.0, 0.15, 1.0)));
        let hang = trace(&mut d, &noise(&mut seed, NOISY, 2.0));
        let limit = (1000.0 * (FLOOR_S + 0.05)) as usize;
        assert!(busy_ms(&hang) <= limit, "busy for {} ms of the hang", busy_ms(&hang));
    }

    #[test]
    fn a_weak_station_on_a_noisy_carrier_straight_after_a_strong_one_is_busy() {
        // The strong carrier left nothing above the band and the weak one leaves
        // noise there: the weaker sound is not on the stronger one's carrier.
        let mut seed = 35;
        let mut d = narrow();
        d.push(&vec![0.0; FS as usize]);
        d.push(&tone(0.3, 1.0));
        let weak = trace(&mut d, &add(&noise(&mut seed, 0.01, 3.0), &tone_hz(1500.0, 0.03, 3.0)));
        assert!(weak[3..].iter().all(|&b| b), "idle during the weaker signal");
    }

    #[test]
    fn bursts_at_the_level_of_a_learned_background_are_heard_again() {
        // 12 s at two levels and never idle: the quieter level is taken for the
        // background. Bursts at that level do not keep it.
        let mut d = narrow();
        d.push(&vec![0.0; FS as usize]);
        for _ in 0..30 {
            d.push(&tone(0.3, 0.2));
            d.push(&tone(0.05, 0.2));
        }
        let mut last = vec![];
        for _ in 0..8 {
            d.push(&vec![0.0; ((PAUSE_S + 2.0) * FS) as usize]);
            last = trace(&mut d, &tone(0.05, 2.0));
        }
        assert!(last[3..].iter().all(|&b| b), "idle during the eighth burst after the long signal");
    }

    #[test]
    fn the_background_of_speech_on_a_noisy_carrier_is_the_carrier() {
        // Syllables 9 dB over the carrier's noise, with pauses too short for the
        // carrier-noise rule: 60 % of the time is speech.
        let mut seed = 37;
        let mut d = narrow();
        d.push(&vec![0.0; FS as usize]);
        let (mut speech, mut pause) = (vec![], vec![]);
        for _ in 0..60 {
            speech = trace(&mut d, &add(&noise(&mut seed, NOISY, 0.3), &tone(0.04, 0.3)));
            pause = trace(&mut d, &noise(&mut seed, NOISY, 0.2));
        }
        assert!(speech[2..].iter().all(|&b| b), "idle during speech");
        assert!(!pause[pause.len() - 1], "busy to the end of a pause");
    }

    #[test]
    fn a_third_noise_takes_the_place_of_one_that_has_not_come_back() {
        // Hiss that has come back and stayed. Then the squelch closes, and two long
        // signals at different levels are each taken for a noise.
        let mut seed = 36;
        let mut d = narrow();
        d.push(&noise(&mut seed, HISS, ACCEPT_S + 1.0));
        d.push(&on_carrier(&mut seed, 1.0, 0.2, 1.0));
        d.push(&noise(&mut seed, HISS, CONFIRM_S + 1.0));
        for rms in [0.3, 0.03] {
            d.push(&vec![0.0; FS as usize]);
            d.push(&tone(rms, ACCEPT_S + 2.0));
        }
        d.push(&vec![0.0; FS as usize]);
        let back = trace(&mut d, &noise(&mut seed, HISS, 3.0));
        assert!(busy_ms(&back) <= HOLD_MS, "hiss busy for {} ms after two long signals", busy_ms(&back));
    }

    #[test]
    fn bursts_that_we_answer_at_once_do_not_add_up_to_a_noise() {
        // Nothing is received between the end of a burst and our answer to it.
        let mut d = narrow();
        d.push(&vec![0.0; FS as usize]);
        for i in 0..8 {
            let burst = trace(&mut d, &tone(0.1, 3.0));
            assert!(burst[SETTLE_BLOCKS + 4..].iter().all(|&b| b), "idle during burst {i}");
            d.resume();
        }
    }

    #[test]
    fn a_signal_after_a_key_up_thump_is_busy() {
        // 20 ms of something loud on the same carrier is not a burst that ended.
        let mut seed = 38;
        let mut d = narrow();
        d.push(&vec![0.0; FS as usize]);
        d.push(&add(&noise(&mut seed, 0.01, 0.02), &tone(0.5, 0.02)));
        let weak = trace(&mut d, &add(&noise(&mut seed, 0.01, 3.0), &tone_hz(1500.0, 0.03, 3.0)));
        assert!(weak[3..].iter().all(|&b| b), "idle during the signal");
    }

    #[test]
    fn carriers_at_several_levels_do_not_push_out_the_hiss() {
        // Three stations in turn, each on a carrier that leaves its own level of
        // noise, with too little hiss between them for the hiss to count as kept.
        const LOUD_HISS: f32 = 0.3;
        let mut seed = 39;
        let mut d = narrow();
        d.push(&noise(&mut seed, LOUD_HISS, ACCEPT_S + 1.0));
        let mut worst = 0;
        for i in 0..12 {
            let carrier = [0.03, 0.06, 0.12][i % 3];
            d.push(&add(&noise(&mut seed, carrier, 1.0), &tone(0.4, 1.0)));
            d.push(&noise(&mut seed, carrier, 1.0));
            worst = worst.max(busy_ms(&trace(&mut d, &noise(&mut seed, LOUD_HISS, 2.0))));
        }
        assert!(worst <= HOLD_MS, "hiss busy for {worst} ms after a transmission");
    }

    #[test]
    fn sounds_at_the_level_of_a_carriers_noise_do_not_keep_it() {
        // After one transmission on a noisy carrier, 2 s sounds at the level of its
        // noise come alone, 6 s apart: they are not heard straight after a sound.
        let mut seed = 42;
        let mut d = narrow();
        d.push(&vec![0.0; FS as usize]);
        noisy_over(&mut d, &mut seed, 0.5, 1.0);
        let mut last = vec![];
        for _ in 0..8 {
            d.push(&vec![0.0; 6 * FS as usize]);
            last = trace(&mut d, &noise(&mut seed, NOISY, 2.0));
        }
        assert!(last[3..].iter().all(|&b| b), "idle during the eighth lone sound, {} ms busy", busy_ms(&last));
    }

    #[test]
    fn a_repeaters_hang_after_our_own_transmissions_stays_known() {
        // We call through a repeater and nobody answers: its hang follows each of our
        // transmissions, and then it drops for 6 s.
        let mut seed = 43;
        let mut d = narrow();
        d.push(&vec![0.0; FS as usize]);
        noisy_over(&mut d, &mut seed, 0.5, 1.0);
        let mut last = vec![];
        for _ in 0..8 {
            d.push(&vec![0.0; 6 * FS as usize]);
            d.resume();
            last = trace(&mut d, &noise(&mut seed, NOISY, 2.0));
        }
        assert_eq!(busy_ms(&last), 0, "busy during the hang after our eighth transmission");
    }

    #[test]
    fn a_bad_sample_straight_after_our_transmission_does_not_carry_the_busy_spell_over() {
        // 9 s of signal before we key up, then a NaN in the first block that is
        // measured after it: that block returns before the spell would end.
        let mut d = narrow();
        d.push(&vec![0.0; FS as usize]);
        d.push(&tone(0.1, 9.0));
        d.resume();
        let mut after = tone(0.1, 3.0);
        after[(SETTLE_BLOCKS * 480) + 240] = f32::NAN;
        let t = trace(&mut d, &after);
        assert!(t[SETTLE_BLOCKS + 4..].iter().all(|&b| b), "idle during the signal, {} ms busy of 3000", busy_ms(&t));
    }

    #[test]
    fn a_long_dead_carrier_does_not_push_out_the_hiss() {
        // A dead carrier of 12 s is taken for a noise like any steady sound. A
        // second station's carrier noise then has to replace one of the two.
        const LOUD_HISS: f32 = 0.5;
        let mut seed = 44;
        let mut d = narrow();
        d.push(&noise(&mut seed, LOUD_HISS, ACCEPT_S + 1.0));
        d.push(&noise(&mut seed, 0.15, ACCEPT_S + 2.0));
        d.push(&noise(&mut seed, LOUD_HISS, 1.0));
        d.push(&add(&noise(&mut seed, 0.05, 1.0), &tone(0.4, 1.0)));
        d.push(&noise(&mut seed, 0.05, 1.0));
        let back = trace(&mut d, &noise(&mut seed, LOUD_HISS, 2.0));
        assert!(busy_ms(&back) <= HOLD_MS, "hiss busy for {} ms", busy_ms(&back));
    }

    #[test]
    fn a_louder_noise_that_is_gone_does_not_push_out_the_hiss() {
        // The volume is turned down by 10 dB, and the first transmission comes just
        // after the hiss at the new level is known.
        let mut seed = 45;
        let mut d = narrow();
        d.push(&noise(&mut seed, 0.5, ACCEPT_S + 1.0));
        d.push(&noise(&mut seed, 0.15, ACCEPT_S + 1.0));
        d.push(&add(&noise(&mut seed, 0.05, 1.0), &tone(0.4, 1.0)));
        d.push(&noise(&mut seed, 0.05, 1.0));
        let back = trace(&mut d, &noise(&mut seed, 0.15, 2.0));
        assert!(busy_ms(&back) <= HOLD_MS, "hiss busy for {} ms", busy_ms(&back));
    }

    #[test]
    fn a_second_carriers_noise_takes_the_place_of_the_first_not_of_the_hiss() {
        // One station's long hang makes its carrier's noise a kept one while the
        // hiss is away. A second station on another carrier follows at once.
        let mut seed = 46;
        let mut d = narrow();
        d.push(&noise(&mut seed, 0.5, ACCEPT_S + 1.0));
        for hang_s in [1.0, 7.0] {
            d.push(&add(&noise(&mut seed, 0.05, 1.0), &tone(0.4, 1.0)));
            d.push(&noise(&mut seed, 0.05, hang_s));
            let back = trace(&mut d, &noise(&mut seed, 0.5, if hang_s < 2.0 { 1.0 } else { 0.0 }));
            assert!(busy_ms(&back) <= HOLD_MS, "hiss busy for {} ms", busy_ms(&back));
        }
        d.push(&add(&noise(&mut seed, 0.15, 1.0), &tone(0.4, 1.0)));
        d.push(&noise(&mut seed, 0.15, 1.0));
        let back = trace(&mut d, &noise(&mut seed, 0.5, 2.0));
        assert!(busy_ms(&back) <= HOLD_MS, "hiss busy for {} ms", busy_ms(&back));
    }
}
