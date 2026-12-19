//! Sound card input and output at the modem rate (48 kHz mono), using cpal.
//!
//! - Devices are chosen by (part of) their name; `None` means the system default.
//! - Any sample format is converted to f32. One channel is used for input; output
//!   goes to the left, right or both channels.
//! - If a device cannot run at 48 kHz, audio is resampled in software (cubic).
//!   Most USB radio interfaces support 48 kHz natively, which is better.

use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use cpal::{BufferSize, FromSample, SampleFormat, SizedSample, Stream, StreamConfig, SupportedBufferSize};
use std::collections::VecDeque;
use std::io;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc::{sync_channel, Receiver, SyncSender};
use std::sync::{Arc, Mutex};

pub const RATE: u32 = 48_000;

/// Which channel(s) of a stereo device to use.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Channel {
    Left,
    Right,
    /// Output only: the same signal on every channel.
    Both,
}

impl std::str::FromStr for Channel {
    type Err = String;
    fn from_str(s: &str) -> Result<Self, String> {
        match s.to_ascii_lowercase().as_str() {
            "left" | "l" | "0" => Ok(Self::Left),
            "right" | "r" | "1" => Ok(Self::Right),
            "both" => Ok(Self::Both),
            _ => Err(format!("channel must be left, right or both, not '{s}'")),
        }
    }
}

fn err(e: impl std::fmt::Display) -> io::Error {
    io::Error::other(e.to_string())
}

/// A sound card as `vardefm devices` shows it.
pub struct DeviceInfo {
    /// Display name. Several devices can share one (e.g. ALSA's hw, plughw,
    /// dmix... of one card).
    pub name: String,
    /// The audio system's own id (ALSA PCM name, WASAPI endpoint id, CoreAudio
    /// UID), unique on this machine; empty if the system gives none.
    pub id: String,
}

/// The audio system's id of a device, without cpal's "host:" prefix.
fn device_id(d: &cpal::Device) -> Option<String> {
    d.id().ok().map(|id| id.id().to_string())
}

/// Input and output devices.
pub fn list_devices() -> io::Result<(Vec<DeviceInfo>, Vec<DeviceInfo>)> {
    let host = cpal::default_host();
    let info = |it: Result<Box<dyn Iterator<Item = cpal::Device>>, _>| -> Vec<DeviceInfo> {
        it.map(|d| d.map(|d| DeviceInfo { name: d.to_string(), id: device_id(&d).unwrap_or_default() }).collect())
            .unwrap_or_default()
    };
    let ins = info(host.input_devices().map(|d| Box::new(d) as Box<dyn Iterator<Item = _>>));
    let outs = info(host.output_devices().map(|d| Box::new(d) as Box<dyn Iterator<Item = _>>));
    Ok((ins, outs))
}

fn pick(
    devices: impl Iterator<Item = cpal::Device>,
    default: Option<cpal::Device>,
    name: Option<&str>,
    what: &str,
) -> io::Result<cpal::Device> {
    match name {
        None => default.ok_or_else(|| err(format!("no default {what} device"))),
        Some(want) => {
            let want_l = want.to_lowercase();
            let all: Vec<cpal::Device> = devices.collect();
            // An id names exactly one device; compared as given (ALSA names are case-sensitive).
            if let Some(d) = all.iter().find(|d| device_id(d).as_deref() == Some(want)) {
                return Ok(d.clone());
            }
            if let Some(d) = all.iter().find(|d| d.to_string().to_lowercase() == want_l) {
                return Ok(d.clone());
            }
            let matches: Vec<&cpal::Device> =
                all.iter().filter(|d| d.to_string().to_lowercase().contains(&want_l)).collect();
            match matches.len() {
                1 => Ok(matches[0].clone()),
                0 => Err(err(format!("no {what} device matches '{want}' (see `vardefm devices`)"))),
                _ => Err(err(format!(
                    "'{want}' matches several {what} devices; give more of the name, or the id in [ ]: {}",
                    matches
                        .iter()
                        .map(|d| match device_id(d) {
                            Some(id) => format!("{d} [{id}]"),
                            None => d.to_string(),
                        })
                        .collect::<Vec<_>>()
                        .join(", ")
                ))),
            }
        }
    }
}

/// Choose a stream config: 48 kHz if possible, preferring f32 and i16 formats.
fn choose_config(
    ranges: Vec<cpal::SupportedStreamConfigRange>,
    default: Option<cpal::SupportedStreamConfig>,
) -> io::Result<cpal::SupportedStreamConfig> {
    let rank = |f: SampleFormat| match f {
        SampleFormat::F32 => 0,
        SampleFormat::I16 => 1,
        SampleFormat::I32 => 2,
        SampleFormat::U16 => 3,
        _ => 9,
    };
    let mut at_rate: Vec<_> = ranges
        .iter()
        .filter(|r| rank(r.sample_format()) < 9 && r.min_sample_rate() <= RATE && r.max_sample_rate() >= RATE)
        .collect();
    at_rate.sort_by_key(|r| (rank(r.sample_format()), r.channels()));
    if let Some(r) = at_rate.first() {
        return Ok((*(*r)).with_sample_rate(RATE));
    }
    match default {
        Some(d) if rank(d.sample_format()) < 9 => Ok(d),
        _ => Err(err("device offers no usable sample format")),
    }
}

/// Streaming cubic (Hermite) resampler.
struct Resampler {
    step: f64,
    pos: f64,
    hist: [f32; 4],
}

impl Resampler {
    fn new(from: u32, to: u32) -> Self {
        Self { step: from as f64 / to as f64, pos: 0.0, hist: [0.0; 4] }
    }

    fn push(&mut self, x: f32, out: &mut Vec<f32>) {
        self.hist = [self.hist[1], self.hist[2], self.hist[3], x];
        // Interpolate between hist[1] and hist[2].
        while self.pos < 1.0 {
            let f = self.pos as f32;
            let [y0, y1, y2, y3] = self.hist;
            let c1 = 0.5 * (y2 - y0);
            let c2 = y0 - 2.5 * y1 + 2.0 * y2 - 0.5 * y3;
            let c3 = 0.5 * (y3 - y0) + 1.5 * (y1 - y2);
            out.push(((c3 * f + c2) * f + c1) * f + y1);
            self.pos += self.step;
        }
        self.pos -= 1.0;
    }
}

/// Target length of one sound card period. cpal's ALSA backend keeps only two periods
/// in the ring, so this is also half the slack before an xrun. 5 ms periods (what USB
/// codecs pick by default through plughw) xrun every few seconds; 20 ms does not.
const PERIOD_MS: u32 = 20;

/// The buffer size to ask for: a 20 ms period at `device_rate`, clamped to what the
/// device supports. `Default` if the device does not say.
fn buffer_size_for(device_rate: u32, supported: &SupportedBufferSize) -> BufferSize {
    match *supported {
        SupportedBufferSize::Range { min, max } => {
            BufferSize::Fixed((device_rate * PERIOD_MS / 1000).clamp(min, max.max(min)))
        }
        SupportedBufferSize::Unknown => BufferSize::Default,
    }
}

/// For a device line: ", period <frames> (<ms> ms)", or "" if the period is unknown.
pub fn period_note(period_frames: Option<u32>, rate: u32) -> String {
    match period_frames {
        Some(n) => format!(", period {n} ({:.1} ms)", n as f64 * 1000.0 / rate as f64),
        None => String::new(),
    }
}

/// Counts samples handed to the sound card as played once the card has really played
/// them, using the output delay the audio system reports in each callback.
///
/// Positions are in device frames. In each callback, the first frame it writes will
/// play `delay` frames from now, so every frame written before this callback, except
/// the last `delay` of them, has played.
struct PlayoutClock {
    /// Device frames written before the current callback.
    written: u64,
    /// Per earlier callback: (device frame position after it, modem samples it took).
    held: VecDeque<(u64, u64)>,
}

impl PlayoutClock {
    fn new() -> Self {
        Self { written: 0, held: VecDeque::new() }
    }

    /// Record a callback that writes `frames` device frames holding `taken` modem
    /// samples, with the first of them `delay` frames from playing. Returns the modem
    /// samples that have now played.
    fn push(&mut self, frames: u64, taken: u64, delay: u64) -> u64 {
        let played_to = self.written.saturating_sub(delay);
        let mut played = 0;
        while let Some(&(end, n)) = self.held.front() {
            if end > played_to {
                break;
            }
            played += n;
            self.held.pop_front();
        }
        self.written += frames;
        self.held.push_back((self.written, taken));
        played
    }
}

/// Upper limit on the output delay believed from the audio system. Real delays are far
/// below it (PipeWire about 50 ms at most, Bluetooth a few hundred ms). It keeps a bogus
/// report from holding `consumed()` back, which would keep PTT on.
const MAX_DELAY_MS: u64 = 1000;

/// The output delay of a callback in device frames: from `callback` to `playback`,
/// or 0 if the audio system gives a playback time that is not later. At most
/// [`MAX_DELAY_MS`].
fn delay_frames(callback: cpal::StreamInstant, playback: cpal::StreamInstant, rate: u32) -> u64 {
    let frames =
        playback.checked_duration_since(callback).map_or(0, |d| (d.as_secs_f64() * rate as f64).round() as u64);
    frames.min(rate as u64 * MAX_DELAY_MS / 1000)
}

/// Capture: 48 kHz mono chunks arrive on `rx`.
pub struct AudioIn {
    _stream: Stream,
    pub rx: Receiver<Vec<f32>>,
    pub name: String,
    /// Device rate (48000 unless resampling).
    pub device_rate: u32,
    /// Frames per sound card period, if the audio system reports it.
    pub period_frames: Option<u32>,
    drops: Arc<DropCounter>,
}

impl AudioIn {
    /// What the capture callback has dropped so far because the receiver fell behind.
    pub fn drops(&self) -> Drops {
        self.drops.get()
    }
}

/// Chunks the capture callback dropped, and the samples (at 48 kHz) in them.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Drops {
    pub chunks: u64,
    /// At least the samples of the chunks counted; it may already include those of a
    /// chunk being counted at the same moment.
    pub samples: u64,
}

#[derive(Default)]
struct DropCounter {
    chunks: AtomicU64,
    samples: AtomicU64,
}

impl DropCounter {
    fn add(&self, samples: u64) {
        // Samples first: a reader that sees the chunk count grow then sees them all.
        self.samples.fetch_add(samples, Ordering::Relaxed);
        self.chunks.fetch_add(1, Ordering::Release);
    }

    fn get(&self) -> Drops {
        let chunks = self.chunks.load(Ordering::Acquire);
        Drops { chunks, samples: self.samples.load(Ordering::Relaxed) }
    }
}

pub fn open_input(name: Option<&str>, channel: Channel) -> io::Result<AudioIn> {
    let host = cpal::default_host();
    let dev = pick(host.input_devices().map_err(err)?, host.default_input_device(), name, "input")?;
    let cfg = choose_config(dev.supported_input_configs().map_err(err)?.collect(), dev.default_input_config().ok())?;
    let channels = cfg.channels() as usize;
    let device_rate = cfg.sample_rate();
    let ch = match channel {
        Channel::Right if channels > 1 => 1,
        _ => 0,
    };
    let (sink, rx) = ChunkSink::new(256);
    let drops = sink.drops.clone();
    let stream = with_buffer_fallback("input", &cfg, |stream_cfg| {
        let sink = sink.clone();
        match cfg.sample_format() {
            SampleFormat::F32 => build_in::<f32>(&dev, stream_cfg, channels, ch, device_rate, sink),
            SampleFormat::I16 => build_in::<i16>(&dev, stream_cfg, channels, ch, device_rate, sink),
            SampleFormat::I32 => build_in::<i32>(&dev, stream_cfg, channels, ch, device_rate, sink),
            SampleFormat::U16 => build_in::<u16>(&dev, stream_cfg, channels, ch, device_rate, sink),
            f => Err(err(format!("unsupported sample format {f:?}"))),
        }
    })?;
    stream.play().map_err(err)?;
    let period_frames = stream.buffer_size().ok();
    Ok(AudioIn { _stream: stream, rx, name: dev.to_string(), device_rate, period_frames, drops })
}

/// Build a stream with a 20 ms period ([`buffer_size_for`]); if the device refuses
/// that, with the audio system's default.
fn with_buffer_fallback(
    what: &str,
    cfg: &cpal::SupportedStreamConfig,
    mut build: impl FnMut(&StreamConfig) -> io::Result<Stream>,
) -> io::Result<Stream> {
    let mut stream_cfg: StreamConfig = cfg.config();
    stream_cfg.buffer_size = buffer_size_for(cfg.sample_rate(), cfg.buffer_size());
    match build(&stream_cfg) {
        Err(e) if stream_cfg.buffer_size != BufferSize::Default => {
            if let BufferSize::Fixed(n) = stream_cfg.buffer_size {
                eprintln!("audio {what}: period of {n} frames refused ({e}); using the default");
            }
            stream_cfg.buffer_size = BufferSize::Default;
            build(&stream_cfg)
        }
        r => r,
    }
}

/// The capture callback's end of the chunk channel, counting what it has to drop.
#[derive(Clone)]
struct ChunkSink {
    tx: SyncSender<Vec<f32>>,
    drops: Arc<DropCounter>,
}

impl ChunkSink {
    fn new(room: usize) -> (Self, Receiver<Vec<f32>>) {
        let (tx, rx) = sync_channel(room);
        let sink = Self { tx, drops: Arc::default() };
        (sink, rx)
    }

    /// Hand over a 48 kHz chunk without waiting; if the reader has fallen behind, drop
    /// it and count it.
    fn deliver(&self, chunk: Vec<f32>) {
        let n = chunk.len() as u64;
        if self.tx.try_send(chunk).is_err() {
            self.drops.add(n);
        }
    }
}

fn build_in<T>(
    dev: &cpal::Device,
    cfg: &StreamConfig,
    channels: usize,
    ch: usize,
    rate: u32,
    sink: ChunkSink,
) -> io::Result<Stream>
where
    T: SizedSample,
    f32: FromSample<T>,
{
    let mut rs = (rate != RATE).then(|| Resampler::new(rate, RATE));
    dev.build_input_stream(
        *cfg,
        move |data: &[T], _| {
            let mut out = Vec::with_capacity(data.len() / channels + 8);
            for frame in data.chunks(channels) {
                let x: f32 = frame[ch.min(frame.len() - 1)].to_sample();
                match &mut rs {
                    Some(r) => r.push(x, &mut out),
                    None => out.push(x),
                }
            }
            sink.deliver(out);
        },
        |e| eprintln!("audio input error: {e}"),
        None,
    )
    .map_err(err)
}

/// Playback: queue 48 kHz mono samples with [`AudioOut::play`].
pub struct AudioOut {
    _stream: Stream,
    queue: Arc<Mutex<VecDeque<f32>>>,
    /// Queued samples the sound card has played (or `flush` dropped) so far.
    consumed: Arc<AtomicU64>,
    /// Queued samples so far.
    queued_total: u64,
    pub name: String,
    pub device_rate: u32,
    /// Frames per sound card period, if the audio system reports it.
    pub period_frames: Option<u32>,
}

impl AudioOut {
    /// Queue samples (full scale = 1.0). Returns the `consumed()` value at which
    /// the last of them has been played.
    pub fn play(&mut self, samples: &[f32]) -> u64 {
        self.queue.lock().unwrap().extend(samples.iter().copied());
        self.queued_total += samples.len() as u64;
        self.queued_total
    }

    /// Queued samples played (or dropped by `flush`) so far. A sample counts once the
    /// output delay the audio system reports (ring buffer, plus any sound server such
    /// as PipeWire, or WASAPI's own latency) has passed since it was handed over, so PTT
    /// timing measured from here covers it. It is updated once per period, so it lags
    /// the real playout by up to one period (20 ms). If an audio system reports no
    /// delay, samples count as played one period after they were handed over; a
    /// reported delay over 1 s is taken as 1 s.
    pub fn consumed(&self) -> u64 {
        self.consumed.load(Ordering::Acquire)
    }

    /// Drop anything not yet played.
    pub fn flush(&mut self) {
        let mut q = self.queue.lock().unwrap();
        let dropped = q.len() as u64;
        q.clear();
        self.consumed.fetch_add(dropped, Ordering::AcqRel);
    }
}

pub fn open_output(name: Option<&str>, channel: Channel) -> io::Result<AudioOut> {
    let host = cpal::default_host();
    let dev = pick(host.output_devices().map_err(err)?, host.default_output_device(), name, "output")?;
    let cfg = choose_config(dev.supported_output_configs().map_err(err)?.collect(), dev.default_output_config().ok())?;
    let channels = cfg.channels() as usize;
    let device_rate = cfg.sample_rate();
    let queue = Arc::new(Mutex::new(VecDeque::new()));
    let consumed = Arc::new(AtomicU64::new(0));
    let stream = with_buffer_fallback("output", &cfg, |stream_cfg| {
        let (q, c) = (queue.clone(), consumed.clone());
        match cfg.sample_format() {
            SampleFormat::F32 => build_out::<f32>(&dev, stream_cfg, channels, channel, device_rate, q, c),
            SampleFormat::I16 => build_out::<i16>(&dev, stream_cfg, channels, channel, device_rate, q, c),
            SampleFormat::I32 => build_out::<i32>(&dev, stream_cfg, channels, channel, device_rate, q, c),
            SampleFormat::U16 => build_out::<u16>(&dev, stream_cfg, channels, channel, device_rate, q, c),
            f => Err(err(format!("unsupported sample format {f:?}"))),
        }
    })?;
    stream.play().map_err(err)?;
    let period_frames = stream.buffer_size().ok();
    Ok(AudioOut {
        _stream: stream,
        queue,
        consumed,
        queued_total: 0,
        name: dev.to_string(),
        device_rate,
        period_frames,
    })
}

fn build_out<T>(
    dev: &cpal::Device,
    cfg: &StreamConfig,
    channels: usize,
    channel: Channel,
    rate: u32,
    queue: Arc<Mutex<VecDeque<f32>>>,
    consumed: Arc<AtomicU64>,
) -> io::Result<Stream>
where
    T: SizedSample + FromSample<f32>,
{
    // Resampling 48 kHz -> device rate: pull modem samples as needed.
    let mut rs = (rate != RATE).then(|| Resampler::new(RATE, rate));
    let mut pending: VecDeque<f32> = VecDeque::new();
    let mut clock = PlayoutClock::new();
    dev.build_output_stream(
        *cfg,
        move |data: &mut [T], info: &cpal::OutputCallbackInfo| {
            let frames = data.len() / channels;
            let mut taken = 0u64;
            {
                let mut q = queue.lock().unwrap();
                while pending.len() < frames {
                    let Some(x) = q.pop_front() else { break };
                    taken += 1;
                    match &mut rs {
                        Some(r) => {
                            let mut v = Vec::new();
                            r.push(x, &mut v);
                            pending.extend(v);
                        }
                        None => pending.push_back(x),
                    }
                }
            }
            // `taken` is counted with this callback's frames. When resampling, the last
            // few of them may wait in `pending` for the next callback: a few frames' error.
            let ts = info.timestamp();
            let delay = delay_frames(ts.callback, ts.playback, rate);
            consumed.fetch_add(clock.push(frames as u64, taken, delay), Ordering::AcqRel);
            for frame in data.chunks_mut(channels) {
                let x = pending.pop_front().unwrap_or(0.0).clamp(-1.0, 1.0);
                for (i, s) in frame.iter_mut().enumerate() {
                    let on = match channel {
                        Channel::Both => true,
                        Channel::Left => i == 0,
                        Channel::Right => i == 1 || channels == 1,
                    };
                    *s = T::from_sample(if on { x } else { 0.0 });
                }
            }
        },
        |e| eprintln!("audio output error: {e}"),
        None,
    )
    .map_err(err)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Feed `PlayoutClock` callbacks of `(frames, taken, delay)`; returns what each one released.
    fn run_clock(calls: &[(u64, u64, u64)]) -> Vec<u64> {
        let mut c = PlayoutClock::new();
        calls.iter().map(|&(f, t, d)| c.push(f, t, d)).collect()
    }

    #[test]
    fn playout_clock_on_a_two_period_ring_releases_two_callbacks_later() {
        // hw/plughw at 20 ms periods: cpal reports 0.8 periods still to play (measured).
        let calls = [(960, 960, 768), (960, 960, 768), (960, 960, 768), (960, 0, 768), (960, 0, 768)];
        assert_eq!(run_clock(&calls), [0, 0, 960, 960, 960]);
    }

    #[test]
    fn playout_clock_waits_out_a_long_server_delay() {
        // PipeWire `default`: 640-frame periods, up to 2486 frames of delay (measured).
        // The first callback's samples have played once 640 + 2486 frames were written
        // before a callback: the 6th (5 x 640 = 3200).
        let mut calls = vec![(640, 640, 2486)];
        calls.extend([(640, 0, 2486); 6]);
        assert_eq!(run_clock(&calls), [0, 0, 0, 0, 0, 640, 0]);
    }

    #[test]
    fn playout_clock_counts_partly_silent_callbacks_by_what_they_took() {
        // The burst ends 100 samples into a callback; the rest of it is silence.
        let calls = [(960, 960, 768), (960, 100, 768), (960, 0, 768), (960, 0, 768)];
        assert_eq!(run_clock(&calls), [0, 0, 960, 100]);
    }

    #[test]
    fn playout_clock_with_no_reported_delay_releases_one_callback_later() {
        let calls = [(960, 960, 0), (960, 500, 0), (960, 0, 0)];
        assert_eq!(run_clock(&calls), [0, 960, 500]);
    }

    #[test]
    fn playout_clock_works_in_device_frames_when_resampling() {
        // 44.1 kHz device: 882 frames carry 960 modem samples.
        let calls = [(882, 960, 700), (882, 960, 700), (882, 0, 700), (882, 0, 700)];
        assert_eq!(run_clock(&calls), [0, 0, 960, 960]);
    }

    #[test]
    fn playout_clock_never_counts_back_and_loses_nothing_when_the_delay_jumps() {
        let calls = [(960, 960, 768), (960, 960, 2500), (960, 960, 100), (960, 0, 3000), (960, 0, 0), (960, 0, 0)];
        let out = run_clock(&calls);
        assert_eq!(out, [0, 0, 960, 0, 1920, 0]);
        assert_eq!(out.iter().sum::<u64>(), 2880);
    }

    #[test]
    fn delay_frames_converts_and_clamps() {
        let t = |ns| cpal::StreamInstant::from_nanos(ns);
        assert_eq!(delay_frames(t(1_000_000_000), t(1_020_000_000), 48_000), 960);
        assert_eq!(delay_frames(t(1_000_000_000), t(1_000_000_000), 48_000), 0);
        assert_eq!(delay_frames(t(1_000_000_000), t(990_000_000), 48_000), 0);
    }

    #[test]
    fn delay_frames_is_capped_at_one_second() {
        let t = |ns| cpal::StreamInstant::from_nanos(ns);
        assert_eq!(delay_frames(t(1_000_000_000), t(6_000_000_000), 48_000), 48_000);
        assert_eq!(delay_frames(t(1_000_000_000), t(2_000_000_000), 44_100), 44_100);
        assert_eq!(delay_frames(t(1_000_000_000), t(1_300_000_000), 48_000), 14_400);
    }

    #[test]
    fn dropped_chunks_count_their_samples() {
        let (sink, rx) = ChunkSink::new(1);
        sink.deliver(vec![0.0; 100]);
        sink.deliver(vec![0.0; 30]);
        sink.deliver(vec![0.0; 7]);
        assert_eq!(sink.drops.get(), Drops { chunks: 2, samples: 37 });
        assert_eq!(rx.try_recv().unwrap().len(), 100);
        sink.deliver(vec![0.0; 5]);
        assert_eq!(rx.try_recv().unwrap().len(), 5);
        assert_eq!(sink.drops.get(), Drops { chunks: 2, samples: 37 });
    }

    #[test]
    fn resampler_keeps_a_tone() {
        // 1 kHz at 44.1 kHz -> 48 kHz; compare against an ideal 1 kHz at 48 kHz.
        let mut r = Resampler::new(44_100, 48_000);
        let mut out = Vec::new();
        for i in 0..44_100 {
            r.push((2.0 * std::f32::consts::PI * 1000.0 * i as f32 / 44_100.0).sin(), &mut out);
        }
        assert!((out.len() as i64 - 48_000).abs() < 5, "{}", out.len());
        // Output sample k sits at input time (k * step) - 2 samples (interpolation delay).
        let mut err = 0f32;
        for (k, y) in out.iter().enumerate().skip(100).take(40_000) {
            let t = (k as f64 * 44_100.0 / 48_000.0 - 2.0) / 44_100.0;
            let ideal = (2.0 * std::f64::consts::PI * 1000.0 * t).sin() as f32;
            err = err.max((y - ideal).abs());
        }
        assert!(err < 0.01, "max error {err}");
    }

    #[test]
    fn buffer_size_is_20_ms_when_the_device_allows_it() {
        let r = SupportedBufferSize::Range { min: 64, max: 8192 };
        assert_eq!(buffer_size_for(48_000, &r), BufferSize::Fixed(960));
        assert_eq!(buffer_size_for(44_100, &r), BufferSize::Fixed(882));
    }

    #[test]
    fn buffer_size_is_clamped_to_the_device_range() {
        assert_eq!(
            buffer_size_for(48_000, &SupportedBufferSize::Range { min: 1024, max: 8192 }),
            BufferSize::Fixed(1024)
        );
        assert_eq!(buffer_size_for(48_000, &SupportedBufferSize::Range { min: 64, max: 256 }), BufferSize::Fixed(256));
    }

    #[test]
    fn buffer_size_is_default_when_the_device_does_not_say() {
        assert_eq!(buffer_size_for(48_000, &SupportedBufferSize::Unknown), BufferSize::Default);
    }

    #[test]
    fn period_note_shows_frames_and_milliseconds() {
        assert_eq!(period_note(Some(960), 48_000), ", period 960 (20.0 ms)");
        assert_eq!(period_note(Some(241), 48_000), ", period 241 (5.0 ms)");
        assert_eq!(period_note(None, 48_000), "");
    }
}
