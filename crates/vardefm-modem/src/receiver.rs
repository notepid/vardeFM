//! Streaming receiver: feed audio in chunks, get decoded bursts and failed detections out.

use crate::busy::BusyDetector;
use crate::{Header, Modem, Unpacked, LEVELS};
use std::sync::Arc;
use vardefm_dsp::MAX_SAMPLE;

/// A received burst.
#[derive(Clone, Debug)]
pub struct RxBurst {
    pub header: Header,
    /// One entry per codeword: `Some(data)` if it decoded and passed its CRC.
    pub payload: Vec<Option<Vec<u8>>>,
    /// Average SNR per symbol (Es/N0) estimated from the pilots, dB.
    pub snr_db: f32,
    /// Absolute sample index (since the receiver was created) where the burst ended.
    /// A burst is returned once its last FFT window is in, so this can be up to ncp/2
    /// samples past [`Receiver::position`] at that time.
    pub end_sample: u64,
    /// Received audio level over the burst, dB relative to full scale.
    pub level: AudioLevel,
}

/// The step at which a detected frame was given up.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MissStage {
    /// The frame could not be demodulated: it starts before the audio the receiver still
    /// holds. A guard: no detector has been seen to place a frame there, even in audio
    /// that starts inside a burst's preambles.
    Demodulate,
    /// The header failed its LDPC decode or its CRC.
    Header,
}

impl MissStage {
    /// Lower-case name, for logs and the monitor API.
    pub fn name(self) -> &'static str {
        match self {
            Self::Demodulate => "demodulate",
            Self::Header => "header",
        }
    }
}

/// A detection that did not become a burst.
///
/// The detector also fires on noise, so a miss need not be a burst that was sent. One
/// burst can give several misses: the search goes on just past each failed detection and
/// may find the same burst again further in, so each later miss has a later
/// `start_sample`. To count lost bursts, take the misses that start within one burst's
/// length of the first as one burst.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RxMiss {
    pub stage: MissStage,
    /// Sample index where preamble A starts, as the detector placed it, counted in the
    /// samples given to this receiver. A caller that stops feeding the receiver (while
    /// transmitting, say) must convert this to its own clock.
    pub start_sample: u64,
    /// SNR per symbol (Es/N0) estimated from the header's pilots, dB; `None` if the
    /// frame did not demodulate.
    pub snr_db: Option<f32>,
    /// Received audio level over the preambles and header, dB relative to full scale.
    pub level: AudioLevel,
}

/// Stage, header SNR and peak level, as log lines show a miss.
impl std::fmt::Display for RxMiss {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{:<10} SNR ", self.stage.name())?;
        match self.snr_db {
            Some(s) => write!(f, "{s:5.1}")?,
            None => f.write_str("    -")?,
        }
        write!(f, " dB  peak {:5.1} dBFS", self.level.peak_dbfs)
    }
}

/// What [`Receiver::push`] returns, in the order the frames arrived.
#[derive(Clone, Debug)]
pub enum RxEvent {
    Burst(RxBurst),
    Miss(RxMiss),
}

impl RxEvent {
    pub fn burst(&self) -> Option<&RxBurst> {
        match self {
            Self::Burst(b) => Some(b),
            Self::Miss(_) => None,
        }
    }

    pub fn into_burst(self) -> Option<RxBurst> {
        match self {
            Self::Burst(b) => Some(b),
            Self::Miss(_) => None,
        }
    }

    pub fn miss(&self) -> Option<&RxMiss> {
        match self {
            Self::Burst(_) => None,
            Self::Miss(m) => Some(m),
        }
    }
}

/// RMS and peak level of a stretch of audio, dB relative to full scale.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AudioLevel {
    pub rms_dbfs: f32,
    pub peak_dbfs: f32,
}

impl AudioLevel {
    /// Level of `samples` (silence reads -120 dBFS).
    pub fn of(samples: &[f32]) -> Self {
        let (mut sq, mut peak) = (0f64, 0f32);
        for &x in samples {
            sq += (x * x) as f64;
            peak = peak.max(x.abs());
        }
        let ms = sq / samples.len().max(1) as f64;
        Self { rms_dbfs: (10.0 * ms.max(1e-12).log10()) as f32, peak_dbfs: 20.0 * peak.max(1e-6).log10() }
    }
}

#[cfg(test)]
thread_local! {
    /// Header decodes `Receiver::step` has attempted on this thread, for tests that
    /// check how often the search stops inside a burst. Thread-local, so that tests
    /// running at the same time do not mix their counts.
    pub(crate) static HEADER_DECODES: std::cell::Cell<u32> = const { std::cell::Cell::new(0) };
}

/// A frame waiting for its payload.
#[derive(Clone, Copy)]
struct Pending {
    /// Where the body of preamble B starts (index into `buf`).
    b: usize,
    /// Where to search on if the frame cannot be demodulated after all.
    resume: usize,
    header: Header,
}

pub struct Receiver {
    modem: Arc<Modem>,
    buf: Vec<f32>,
    /// Absolute sample index of `buf[0]`.
    base: u64,
    /// Where to continue searching for preambles (index into `buf`). It only moves
    /// forward, to where the detector says it can resume, so audio already ruled out is
    /// never searched again. After a decoded burst it is that burst's end, which can lie
    /// up to ncp/2 past the end of `buf`.
    search: usize,
    /// A frame whose header decoded but whose payload has not fully arrived.
    pending: Option<Pending>,
    /// Absolute sample index (as [`position`](Self::position)) up to which a burst holds
    /// the channel busy. For a decoded burst it is the burst's `end_sample`. For a burst
    /// of a kind this version doesn't know, it is the end of its last symbol as its header
    /// states it, at most a burst's worth. Nothing in such a burst is decoded, but the
    /// search for preambles goes on through it.
    hold_until: Option<u64>,
    /// Whether something louder than the background is heard.
    detector: BusyDetector,
    /// The last good sample pushed.
    last: f32,
}

impl Receiver {
    pub fn new(modem: Arc<Modem>) -> Self {
        let detector = BusyDetector::new(&modem.ofdm.p);
        Self { modem, buf: Vec::new(), base: 0, search: 0, pending: None, hold_until: None, detector, last: 0.0 }
    }

    /// Sample rate of the audio pushed, Hz.
    #[cfg(test)]
    pub(crate) fn fs(&self) -> f32 {
        self.modem.fs()
    }

    /// Absolute index of the next sample to be pushed.
    pub fn position(&self) -> u64 {
        self.base + self.buf.len() as u64
    }

    /// True while a signal louder than the background is heard (a steady
    /// open-squelch hiss does not count) or a burst is being received, of a kind
    /// this version knows or not.
    pub fn busy(&self) -> bool {
        self.pending.is_some() || self.detector.busy() || self.hold_until.is_some_and(|t| self.position() < t)
    }

    /// Drop all buffered audio (e.g. when our own transmitter keys up). The audio
    /// pushed next need not follow on from the last.
    pub fn reset(&mut self) {
        self.base += self.buf.len() as u64;
        self.buf.clear();
        self.search = 0;
        self.pending = None;
        self.hold_until = None;
        self.detector.resume();
    }

    /// Push received audio. Returns the bursts decoded and the detections given up
    /// since the last call.
    pub fn push(&mut self, samples: &[f32]) -> Vec<RxEvent> {
        let start = self.buf.len();
        self.buf.extend_from_slice(samples);
        // A NaN or Inf from the sound card, or a sample so far beyond full scale that a
        // filter overflows, would make every later output of an IIR filter NaN (the
        // busy detector's, the preamble search's) and spoil the FFT of the symbol it
        // falls in. The last good sample takes its place: in a steady tone that is a
        // much smaller step than 0.
        for x in &mut self.buf[start..] {
            if x.abs() <= MAX_SAMPLE {
                self.last = *x;
            } else {
                *x = self.last;
            }
        }
        self.detector.push(&self.buf[start..]);
        let mut out = Vec::new();
        while let Some(progress) = self.step(&mut out) {
            if !progress {
                break;
            }
        }
        self.trim();
        out
    }

    /// Keep the channel busy until absolute sample `end`. A burst is decoded from the
    /// end of its last FFT window, ncp/2 before its last sample, and a quiet one is
    /// not heard by the busy detector.
    fn hold(&mut self, end: u64) {
        self.hold_until = Some(self.hold_until.map_or(end, |t| t.max(end)));
    }

    /// Samples from the start of preamble A to the body of preamble B.
    fn preamble_a_len(&self) -> usize {
        let p = &self.modem.ofdm.p;
        p.symbol_len() + p.ncp
    }

    /// Level of the burst whose preamble B body starts at `b`, from the start of
    /// preamble A to the end of its last data symbol, or to the end of `buf` if that comes
    /// first (a burst is decoded up to ncp/2 before its end).
    fn burst_level(&self, b: usize, nsym: usize) -> AudioLevel {
        let start = b.saturating_sub(self.preamble_a_len());
        let end = self.modem.ofdm.frame_end(b, nsym).min(self.buf.len());
        AudioLevel::of(&self.buf[start.min(end)..end])
    }

    /// The frame whose preamble B body starts at `b` given up at `stage`.
    fn miss(&self, stage: MissStage, b: usize, snr_db: Option<f32>) -> RxEvent {
        RxEvent::Miss(RxMiss {
            stage,
            start_sample: (self.base + b as u64).saturating_sub(self.preamble_a_len() as u64),
            snr_db,
            level: self.burst_level(b, self.modem.header_symbols()),
        })
    }

    /// One processing step. Returns Some(true) if something changed and we should go again.
    fn step(&mut self, out: &mut Vec<RxEvent>) -> Option<bool> {
        let m = &self.modem;
        let hdr_syms = m.header_symbols();
        if let Some(Pending { b, resume, header: h }) = self.pending {
            let nsym = hdr_syms + h.ncw as usize * m.symbols_per_codeword(h.level);
            if self.buf.len() < m.ofdm.frame_needs(b, nsym) {
                return Some(false);
            }
            self.pending = None;
            // The header decoded and passed its CRC, so its symbols are known: they
            // train the channel estimate for the payload.
            let known = m.header_carriers(&h);
            let Some(frame) = m.ofdm.demodulate_known(&self.buf, b, nsym, &known) else {
                // The header demodulated from the same start and `frame_needs` is in, so this
                // cannot fail; a release build still reports it rather than lose it silently.
                debug_assert!(false, "payload of a decoded header failed to demodulate");
                out.push(self.miss(MissStage::Demodulate, b, None));
                self.search = resume;
                return Some(true);
            };
            let payload = m.decode_payload(&h, &frame);
            let level = self.burst_level(b, nsym);
            let end_sample = self.base + frame.end as u64;
            out.push(RxEvent::Burst(RxBurst { header: h, payload, snr_db: frame.snr_db, end_sample, level }));
            self.hold(end_sample);
            self.search = frame.end;
            return Some(true);
        }

        let found = m.ofdm.detect(&self.buf, self.search);
        match found.at {
            Some(b) => {
                if self.buf.len() < m.ofdm.frame_needs(b, hdr_syms) {
                    // Come back when the header has arrived. The same search then finds
                    // the same frame, as it starts at the same place: Schmidl-Cox scans
                    // no further than its fine timing needs, and the matched filter
                    // gives the same frame up to float rounding in its last FFT block.
                    return Some(false);
                }
                #[cfg(test)]
                HEADER_DECODES.with(|n| n.set(n.get() + 1));
                let decoded = match m.ofdm.demodulate_header(&self.buf, b, hdr_syms) {
                    None => Err((MissStage::Demodulate, None)),
                    Some(f) => match m.decode_header(&f) {
                        Some(h) => Ok((h, f)),
                        None => Err((MissStage::Header, Some(f.snr_db))),
                    },
                };
                let (header, f) = match decoded {
                    Ok(hf) => hf,
                    Err((stage, snr_db)) => {
                        out.push(self.miss(stage, b, snr_db));
                        self.search = found.resume;
                        return Some(true);
                    }
                };
                match header {
                    Unpacked::Known(h) if h.ncw == 0 => {
                        // Measure the SNR the way a data burst does (with the header as
                        // training), so that rate adaptation sees the same numbers.
                        let known = m.header_carriers(&h);
                        let snr_db =
                            m.ofdm.demodulate_known(&self.buf, b, hdr_syms, &known).map_or(f.snr_db, |g| g.snr_db);
                        let end_sample = self.base + f.end as u64;
                        let level = self.burst_level(b, hdr_syms);
                        out.push(RxEvent::Burst(RxBurst { header: h, payload: Vec::new(), snr_db, end_sample, level }));
                        self.hold(end_sample);
                        self.search = f.end;
                    }
                    Unpacked::Known(h) => {
                        debug_assert!((h.level as usize) < LEVELS.len());
                        self.pending = Some(Pending { b, resume: found.resume, header: h });
                    }
                    // A burst of a kind this version doesn't know (a later version's):
                    // hold the channel busy for as long as its header says it runs, but
                    // no longer than a burst at its level can run. Nothing in it is
                    // decoded, but the search goes on after its header, so a known burst
                    // that starts inside it is still received.
                    Unpacked::Unknown { level, ncw } => {
                        if ncw > 0 {
                            let ncw = (ncw as usize).min(m.max_ncw(level));
                            let nsym = hdr_syms + ncw * m.symbols_per_codeword(level);
                            self.hold(self.base + m.ofdm.frame_end(b, nsym) as u64);
                        }
                        self.search = f.end;
                    }
                }
                Some(true)
            }
            None => {
                // Nothing found yet; the detector says how much to search again once
                // more audio is in, for a preamble that is still arriving.
                self.search = found.resume;
                Some(false)
            }
        }
    }

    fn trim(&mut self) {
        let p = &self.modem.ofdm.p;
        let l = p.symbol_len();
        // A pending frame still needs its audio from the start of preamble A, where
        // `burst_level` measures from, and the next search the history it warms its
        // filters on.
        let keep_from = match self.pending {
            Some(f) => self.search.min(f.b.saturating_sub(p.ncp + l)),
            None => self.search,
        }
        .saturating_sub(self.modem.ofdm.detect_history())
        .min(self.buf.len());
        if keep_from > 20 * l {
            self.buf.drain(..keep_from);
            self.base += keep_from as u64;
            self.search -= keep_from;
            if let Some(f) = &mut self.pending {
                f.b -= keep_from;
                f.resume -= keep_from;
            }
        }
    }
}
