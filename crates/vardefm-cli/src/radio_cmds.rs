//! Commands for real radios: device listing, PTT test, tone, monitor, decode, modem.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};
use vardefm_audio::{open_input, open_output, period_note, Channel, RATE};
use vardefm_modem::{Detector, Modem, OfdmParams, Receiver, RxBurst, RxEvent, RxMiss, LEVELS};
use vardefm_ptt::PttSpec;
use vardefm_tnc::level::{meter_line, LevelMeter, Verdict};

type Res = Result<(), String>;

fn e(x: impl std::fmt::Display) -> String {
    x.to_string()
}

/// Ctrl-C sets the returned flag, so loops can stop and release PTT. On Linux and macOS
/// SIGTERM sets it too: that is what `systemctl stop`, `kill` and a system shutdown send.
///
/// SIGHUP (the terminal or SSH session closed) is left alone, so a modem started with
/// `nohup` keeps running.
pub fn stop_flag() -> Arc<AtomicBool> {
    let stop = Arc::new(AtomicBool::new(false));
    let s = stop.clone();
    let _ = ctrlc::set_handler(move || s.store(true, Ordering::Relaxed));
    #[cfg(unix)]
    let _ = signal_hook::flag::register(signal_hook::consts::SIGTERM, stop.clone());
    stop
}

pub fn devices() -> Res {
    let (ins, outs) = vardefm_audio::list_devices().map_err(e)?;
    let show = |list: Vec<vardefm_audio::DeviceInfo>| {
        for d in list {
            if d.id.is_empty() {
                println!("  {}", d.name);
            } else {
                println!("  {}  [{}]", d.name, d.id);
            }
        }
    };
    println!("Audio input devices (--audio-in, any unique part of the name, or the id in [ ]):");
    show(ins);
    println!("Audio output devices (--audio-out):");
    show(outs);
    println!("CM108/CM119-type PTT devices (--ptt cm108[:<gpio>][@<path>]):");
    match vardefm_ptt::find_cm108() {
        Ok(v) if v.is_empty() => println!("  none found"),
        Ok(v) => {
            for d in v {
                println!("  {:04x}:{:04x} {} {}  path: {}", d.vid, d.pid, d.manufacturer, d.product, d.path);
            }
        }
        Err(err) => println!("  cannot list HID devices: {err}"),
    }
    if cfg!(target_os = "linux") {
        println!("GPIO pins: --ptt gpio:<n> keys BCM pin GPIO<n> (e.g. gpio:17 = Raspberry Pi header pin 11)");
    }
    println!("Serial ports (--ptt rts:<port> or dtr:<port>):");
    let ports = vardefm_ptt::serial_ports();
    if ports.is_empty() {
        println!("  none found");
    }
    for p in ports {
        println!("  {p}");
    }
    Ok(())
}

pub fn ptt_test(spec: &str, seconds: f32) -> Res {
    let spec: PttSpec = spec.parse()?;
    if spec == PttSpec::None {
        return Err("with --ptt vox nothing is keyed by VardeFM: the interface keys the radio when it hears \
                    audio. Test it with `vardefm tone --audio-out <device> --seconds 2`."
            .into());
    }
    let stop = stop_flag();
    let mut ptt = vardefm_ptt::open(&spec).map_err(e)?;
    println!("Keying {} for {seconds} s (Ctrl-C to stop early)...", ptt.describe());
    ptt.set(true).map_err(e)?;
    let start = Instant::now();
    while start.elapsed().as_secs_f32() < seconds && !stop.load(Ordering::Relaxed) {
        std::thread::sleep(Duration::from_millis(20));
    }
    ptt.set(false).map_err(e)?;
    println!("Released.");
    Ok(())
}

/// The tone's amplitude: `level` scaled by `tx_gain`, as the modem scales its audio.
fn tone_amplitude(level: f32, tx_gain: f32) -> Result<f32, String> {
    for (name, v) in [("--level", level), ("--tx-gain", tx_gain)] {
        if !(v.is_finite() && v >= 0.0) {
            return Err(format!("{name} must be 0 or more"));
        }
    }
    let amplitude = level * tx_gain;
    if amplitude.is_finite() {
        Ok(amplitude)
    } else {
        Err("--level x --tx-gain is too large".into())
    }
}

/// Refuses a tone frequency the sound card cannot play (0 Hz up to Nyquist, both excluded).
fn check_freq(freq: f32) -> Res {
    let nyquist = RATE as f32 / 2.0;
    if freq.is_finite() && freq > 0.0 && freq < nyquist {
        Ok(())
    } else {
        Err(format!("--freq must be above 0 and below {nyquist} Hz"))
    }
}

/// Longest tone, seconds. The whole tone is built in memory first (600 s is about 110 MB).
const MAX_TONE_S: f32 = 600.0;

/// The tone's length in samples. Refuses a length that would key the radio with no audio, or not
/// fit in memory.
fn tone_samples(seconds: f32) -> Result<usize, String> {
    let n = if seconds.is_finite() && seconds <= MAX_TONE_S { (seconds * RATE as f32) as usize } else { 0 };
    if n > 0 {
        Ok(n)
    } else {
        Err(format!("--seconds must be at least one sample (1/{RATE} s) and at most {MAX_TONE_S}"))
    }
}

/// Sample `i` of the tone. The phase is reduced in f64: in f32, `i` and the angle lose whole
/// fractions of a cycle long before the 600 s limit (28.8 M samples).
fn tone_sample(i: usize, freq: f32, amplitude: f32) -> f32 {
    let cycles = (freq as f64 * i as f64 / RATE as f64).fract();
    amplitude * (std::f64::consts::TAU * cycles).sin() as f32
}

/// The amplitude in dBFS, or "silence" for 0.
fn dbfs_label(amplitude: f32) -> String {
    if amplitude > 0.0 {
        format!("{:.1} dBFS", 20.0 * amplitude.log10())
    } else {
        "silence (0 amplitude)".into()
    }
}

#[allow(clippy::too_many_arguments)]
pub fn tone(
    audio_out: Option<&str>,
    channel: Channel,
    spec: &str,
    freq: f32,
    level: f32,
    tx_gain: f32,
    seconds: f32,
) -> Res {
    check_freq(freq)?;
    let n = tone_samples(seconds)?;
    let level = tone_amplitude(level, tx_gain)?;
    let spec: PttSpec = spec.parse()?;
    let stop = stop_flag();
    let mut ptt = vardefm_ptt::open(&spec).map_err(e)?;
    let mut out = open_output(audio_out, channel).map_err(e)?;
    println!(
        "Tone {freq} Hz at {} on '{}' ({} Hz{}) for {seconds} s, PTT {}",
        dbfs_label(level),
        out.name,
        out.device_rate,
        period_note(out.period_frames, out.device_rate),
        ptt.describe()
    );
    if level > 1.0 {
        eprintln!("Warning: level x tx-gain is above full scale; the tone will clip.");
    }
    println!("Set the sound card or radio level so this tone gives full FM deviation:");
    println!("about 2.5 kHz on the mic input (narrow) or 3 kHz on the data port (wide).");
    let audio: Vec<f32> = (0..n).map(|i| tone_sample(i, freq, level)).collect();
    ptt.set(true).map_err(e)?;
    let end = out.play(&audio);
    while out.consumed() < end && !stop.load(Ordering::Relaxed) {
        std::thread::sleep(Duration::from_millis(20));
    }
    out.flush();
    std::thread::sleep(Duration::from_millis(50));
    ptt.set(false).map_err(e)?;
    println!("Done.");
    Ok(())
}

fn print_burst(t: f64, b: &RxBurst) {
    let h = b.header;
    let ok = b.payload.iter().filter(|p| p.is_some()).count();
    let level = if h.ncw > 0 { LEVELS[h.level as usize].name } else { "-" };
    println!(
        "{t:8.2}s burst {:<10} session {:02x} {:<9} cw {ok}/{}  SNR {:.1} dB  peak {:.1} dBFS ({})",
        format!("{:?}", h.kind),
        h.session,
        level,
        h.ncw,
        b.snr_db,
        b.level.peak_dbfs,
        Verdict::of(b.level).advice()
    );
}

fn print_miss(m: &RxMiss) {
    println!(
        "{:8.2}s miss  {:<10} SNR {} dB  peak {:.1} dBFS",
        m.start_sample as f64 / RATE as f64,
        m.stage.name(),
        m.snr_db.map_or("-".into(), |s| format!("{s:.1}")),
        m.level.peak_dbfs
    );
}

/// A receiver for `mode` that finds bursts with `detector`.
fn receiver(mode: &str, detector: Detector) -> Result<Receiver, String> {
    let params = OfdmParams::by_name(mode).ok_or("mode must be narrow or wide")?;
    Ok(Receiver::new(Arc::new(Modem::new(params, 0.1).with_detector(detector))))
}

pub fn monitor(audio_in: Option<&str>, channel: Channel, mode: &str, detector: Detector) -> Res {
    let mut rx = receiver(mode, detector)?;
    let input = open_input(audio_in, channel).map_err(e)?;
    let stop = stop_flag();
    println!(
        "Listening on '{}' ({} Hz{}), detector {detector}. Ctrl-C to stop.",
        input.name,
        input.device_rate,
        period_note(input.period_frames, input.device_rate)
    );
    println!("Aim for received modem audio peaks around -6 dBFS, never at 0 dBFS (clipping).");
    let mut meter = LevelMeter::new(RATE as usize / 2);
    let mut pos = 0u64;
    while !stop.load(Ordering::Relaxed) {
        let Ok(chunk) = input.rx.recv_timeout(Duration::from_millis(200)) else { continue };
        pos += chunk.len() as u64;
        for ev in rx.push(&chunk) {
            match ev {
                RxEvent::Burst(b) => print_burst(pos as f64 / RATE as f64, &b),
                RxEvent::Miss(m) => print_miss(&m),
            }
        }
        if let Some(level) = meter.push(&chunk) {
            println!("{:8.2}s {}", pos as f64 / RATE as f64, meter_line(level));
        }
    }
    Ok(())
}

pub fn decode(path: &str, mode: &str, detector: Detector) -> Res {
    let mut rx = receiver(mode, detector)?;
    let (fs, samples) = vardefm_cli::read_wav(path).map_err(e)?;
    if fs != RATE {
        return Err(format!("{path} is {fs} Hz; it must be 48000 Hz"));
    }
    let (mut count, mut misses) = (0, 0);
    for chunk in samples.chunks(480).chain(std::iter::once(&vec![0.0; RATE as usize][..])) {
        for ev in rx.push(chunk) {
            match ev {
                RxEvent::Burst(b) => {
                    print_burst(b.end_sample as f64 / RATE as f64, &b);
                    count += 1;
                }
                RxEvent::Miss(m) => {
                    print_miss(&m);
                    misses += 1;
                }
            }
        }
    }
    println!("{count} bursts decoded, {misses} detections given up");
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::{check_freq, dbfs_label, tone_amplitude, tone_sample, tone_samples, MAX_TONE_S};

    #[test]
    fn seconds_must_give_some_audio_and_fit_in_memory() {
        assert_eq!(tone_samples(10.0), Ok(480_000));
        assert_eq!(tone_samples(MAX_TONE_S), Ok(28_800_000));
        for bad in [0.0, 1e-6, -1.0, f32::NAN, f32::INFINITY, MAX_TONE_S + 1.0] {
            assert!(tone_samples(bad).is_err(), "{bad} accepted");
        }
    }

    #[test]
    fn tone_stays_clean_at_the_end_of_a_long_tone() {
        // 1 kHz at 48 kHz repeats every 48 samples, so the exact value needs no large angle.
        for i in [28_799_990, 28_799_999] {
            let exact = (std::f64::consts::TAU * (i % 48) as f64 / 48.0).sin() as f32;
            assert!((tone_sample(i, 1000.0, 1.0) - exact).abs() < 1e-6, "sample {i}");
        }
    }

    #[test]
    fn freq_must_be_playable() {
        assert!(check_freq(1000.0).is_ok());
        assert!(check_freq(23999.0).is_ok());
        for bad in [0.0, -1.0, f32::NAN, f32::INFINITY, 24000.0] {
            assert!(check_freq(bad).is_err(), "{bad} accepted");
        }
    }

    #[test]
    fn zero_amplitude_is_silence_not_minus_infinity() {
        assert_eq!(dbfs_label(0.0), "silence (0 amplitude)");
        assert_eq!(dbfs_label(0.5), "-6.0 dBFS");
    }

    #[test]
    fn tx_gain_scales_the_tone() {
        assert_eq!(tone_amplitude(0.5, 0.4), Ok(0.2));
        assert_eq!(tone_amplitude(1.0, 1.0), Ok(1.0));
    }

    #[test]
    fn bad_levels_are_refused() {
        assert!(tone_amplitude(1.0, -0.1).unwrap_err().contains("--tx-gain"));
        assert!(tone_amplitude(f32::NAN, 1.0).unwrap_err().contains("--level"));
        assert!(tone_amplitude(1e30, 1e30).is_err());
    }
}
