//! `vardefm` — test and measurement tool for the VardeFM modem.

use clap::{Parser, Subcommand};

mod bench;
mod radio_cmds;

use vardefm_audio::Channel;
use vardefm_cli::{count_errors, decode_all, make_frame, read_wav, test_bits, write_wav};
use vardefm_dsp::{Detector, Modulation, Ofdm, OfdmParams};
use vardefm_sim::{transmit, Fading, FmChannelConfig};
use vardefm_tnc::simpair::{SimPair, SimPairConfig};

#[derive(Parser)]
#[command(name = "vardefm", version, about = "VardeFM: open FM data modem with a VARA-compatible host interface")]
struct Cli {
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(clap::Args, Clone)]
struct ModemArgs {
    /// narrow (mic/speaker) or wide (9600 data port)
    #[arg(long, default_value = "narrow")]
    mode: String,
    /// bpsk, qpsk, 16qam or 64qam
    #[arg(long = "mod", default_value = "qpsk")]
    modulation: String,
    /// Data symbols per frame
    #[arg(long, default_value_t = 40, value_parser = at_least_one)]
    symbols: usize,
    /// TX spectral tilt in dB/octave (negative tilts down the high carriers). When
    /// receiving with the matched filter it also shapes what the receiver looks for:
    /// audio sent with another tilt loses weak frames
    #[arg(long)]
    tilt: Option<f32>,
    /// TX RMS level, 0..1
    #[arg(long)]
    rms: Option<f32>,
    /// Leader before each frame, seconds (must exceed the radio's key-up time)
    #[arg(long, default_value_t = 0.1)]
    txdelay: f32,
}

#[derive(clap::Args, Clone)]
struct DetectorArg {
    /// How the receiver finds bursts (sc = Schmidl-Cox, mf = matched filter)
    #[arg(long, default_value_t = Detector::default(), value_parser = detector_parser())]
    detector: Detector,
}

/// Accepts exactly the names in `Detector::ALL`, which `--help` lists.
fn detector_parser() -> impl clap::builder::TypedValueParser<Value = Detector> {
    use clap::builder::TypedValueParser;
    clap::builder::PossibleValuesParser::new(Detector::ALL.map(Detector::name))
        .map(|s| s.parse::<Detector>().expect("every possible value names a detector"))
}

impl ModemArgs {
    /// Like [`ModemArgs::build`], with the receiver finding frames with `det`.
    fn build_rx(&self, det: &DetectorArg) -> (Ofdm, Modulation) {
        let (ofdm, m) = self.build();
        (ofdm.with_detector(det.detector), m)
    }

    fn build(&self) -> (Ofdm, Modulation) {
        let mut p = OfdmParams::by_name(&self.mode).unwrap_or_else(|| die("unknown mode"));
        if let Some(t) = self.tilt {
            p.tilt_db_per_octave = t;
        }
        if let Some(r) = self.rms {
            p.tx_rms = r;
        }
        let m = Modulation::from_name(&self.modulation).unwrap_or_else(|| die("unknown modulation"));
        (Ofdm::new(p), m)
    }
}

#[derive(Subcommand)]
enum Cmd {
    /// Send frames through the FM channel simulator and measure bit errors
    Sim {
        #[command(flatten)]
        modem: ModemArgs,
        #[command(flatten)]
        det: DetectorArg,
        /// Carrier-to-noise ratio in dB (omit for no noise)
        #[arg(long)]
        cnr: Option<f32>,
        #[arg(long, default_value_t = 10)]
        frames: usize,
        /// Receiver sound-card clock error in ppm
        #[arg(long, default_value_t = 0.0)]
        ppm: f32,
        /// Simulated radio key-up time, seconds
        #[arg(long, default_value_t = 0.05)]
        keyup: f32,
        /// Flat fading: rayleigh:<doppler Hz> or rician:<doppler Hz>:<K dB> (CNR is then the mean)
        #[arg(long)]
        fading: Option<Fading>,
        /// Tilt of the sending radio's audio response in dB/octave, -6 to 6: a mismatch
        /// between the radios (--tilt changes the modem at both ends instead)
        #[arg(long, default_value_t = 0.0, allow_negative_numbers = true)]
        tx_tilt: f32,
    },
    /// BER table over CNR for every modulation
    Sweep {
        #[command(flatten)]
        modem: ModemArgs,
        #[command(flatten)]
        det: DetectorArg,
        #[arg(long, default_value_t = 5)]
        frames: usize,
        #[arg(long, default_value_t = 0.0)]
        ppm: f32,
        /// Simulated radio key-up time, seconds
        #[arg(long, default_value_t = 0.05)]
        keyup: f32,
        /// Flat fading: rayleigh:<doppler Hz> or rician:<doppler Hz>:<K dB> (CNR is then the mean)
        #[arg(long)]
        fading: Option<Fading>,
        /// Tilt of the sending radio's audio response in dB/octave, -6 to 6: a mismatch
        /// between the radios (--tilt changes the modem at both ends instead)
        #[arg(long, default_value_t = 0.0, allow_negative_numbers = true)]
        tx_tilt: f32,
    },
    /// Write test frames to a WAV file (play it into a radio)
    TxWav {
        #[command(flatten)]
        modem: ModemArgs,
        #[arg(long, default_value_t = 5)]
        frames: usize,
        #[arg(long)]
        out: String,
    },
    /// Decode test frames from a WAV file (a recording of a radio's output)
    RxWav {
        #[command(flatten)]
        modem: ModemArgs,
        #[command(flatten)]
        det: DetectorArg,
        #[arg(long = "in")]
        input: String,
    },
    /// Run the modem on a real radio, with VARA-compatible TCP ports
    Modem {
        /// narrow (mic/speaker) or wide (9600 data port)
        #[arg(long, default_value = "narrow")]
        mode: String,
        /// Input sound card (any unique part of its name, or its id from `vardefm devices`; default: system default)
        #[arg(long)]
        audio_in: Option<String>,
        /// Output sound card (default: system default)
        #[arg(long)]
        audio_out: Option<String>,
        /// Input channel: left or right
        #[arg(long, default_value = "left")]
        in_channel: Channel,
        /// Output channel: left, right or both
        #[arg(long, default_value = "both")]
        out_channel: Channel,
        /// PTT: none, vox, cm108[:<gpio>][@<path>], rts:<port>, dtr:<port>, -rts:<port>, rigctld[:<host>:<port>], gpio:<pin>
        #[arg(long, default_value = "none")]
        ptt: String,
        /// Leader before each burst, seconds (radio key-up time plus margin)
        #[arg(long, default_value_t = 0.15)]
        txdelay: f32,
        /// Seconds PTT stays on after the last sample
        #[arg(long, default_value_t = 0.05)]
        txtail: f32,
        /// Transmit level multiplier (also see the `tone` command)
        #[arg(long, default_value_t = 1.0)]
        tx_gain: f32,
        /// Address to listen on
        #[arg(long, default_value = "127.0.0.1")]
        host: String,
        /// Command port (data port = +1)
        #[arg(long, default_value_t = 8300)]
        port: u16,
        /// Save every transmitted burst as a WAV file in this folder
        #[arg(long)]
        record: Option<String>,
        /// Highest speed level (0-6) to send or ask the other station for; lower it on a slow computer (see `bench`)
        #[arg(long, default_value_t = 6, value_parser = clap::value_parser!(u8).range(0..=6))]
        max_level: u8,
        /// Do not print a line per burst
        #[arg(long)]
        quiet: bool,
        /// Print the receive level every 2 s while idle, to set the radio's volume
        #[arg(long)]
        levels: bool,
        #[command(flatten)]
        det: DetectorArg,
        /// Act as a digipeater for this call sign (repeat --digi or separate with commas); works with no host connected
        #[arg(long, value_delimiter = ',')]
        digi: Vec<String>,
        /// Extra seconds to wait per digipeater on sessions through digipeaters, whether we call or are
        /// called (0 to 10; for a digipeater that is slow to decode or to key up)
        #[arg(long, default_value_t = 0.5)]
        hop_margin: f64,
    },
    /// Measure whether this computer decodes fast enough for each mode and speed level
    ///
    /// Bursts are timed with --detector; the idle load is shown for every detector.
    Bench {
        /// narrow, wide or both
        #[arg(long, default_value = "both")]
        mode: String,
        /// Decoder threads (default: one per CPU core)
        #[arg(long)]
        threads: Option<usize>,
        #[command(flatten)]
        det: DetectorArg,
    },
    /// List sound cards, CM108/CM119-type PTT devices and serial ports
    Devices,
    /// Key the transmitter briefly to check the PTT wiring
    PttTest {
        /// PTT method (as for `modem --ptt`)
        #[arg(long)]
        ptt: String,
        #[arg(long, default_value_t = 2.0)]
        seconds: f32,
    },
    /// Transmit a test tone to set the transmit level (FM deviation)
    Tone {
        #[arg(long)]
        audio_out: Option<String>,
        #[arg(long, default_value = "both")]
        out_channel: Channel,
        #[arg(long, default_value = "none")]
        ptt: String,
        #[arg(long, default_value_t = 1000.0)]
        freq: f32,
        /// Tone level relative to the modem's peak, 0..1. Leave at 1; lower only for a quieter
        /// tone on purpose (0.5 = 6 dB below the modem's peaks)
        #[arg(long, default_value_t = 1.0)]
        level: f32,
        /// Give the same value as `modem --tx-gain`: the tone then peaks where the modem's audio
        /// peaks. The tone goes out at level x tx-gain
        #[arg(long, default_value_t = 1.0)]
        tx_gain: f32,
        #[arg(long, default_value_t = 10.0)]
        seconds: f32,
    },
    /// Show the receive level and decode any VardeFM bursts heard
    Monitor {
        #[arg(long)]
        audio_in: Option<String>,
        #[arg(long, default_value = "left")]
        in_channel: Channel,
        #[arg(long, default_value = "narrow")]
        mode: String,
        #[command(flatten)]
        det: DetectorArg,
    },
    /// Decode VardeFM bursts from a 48 kHz WAV recording
    Decode {
        #[arg(long, default_value = "narrow")]
        mode: String,
        #[arg(long = "in")]
        input: String,
        #[command(flatten)]
        det: DetectorArg,
    },
    /// Two VardeFM modems (A and B) joined by a simulated FM link, each with its
    /// own VARA-compatible TCP ports. Runs until stopped with Ctrl-C.
    SimPair {
        /// narrow (mic/speaker) or wide (9600 data port)
        #[arg(long, default_value = "narrow")]
        mode: String,
        /// Carrier-to-noise ratio in dB (omit for no noise)
        #[arg(long)]
        cnr: Option<f32>,
        /// Receiver sound-card clock error in ppm (both directions)
        #[arg(long, default_value_t = 0.0, allow_hyphen_values = true)]
        ppm: f32,
        /// Radio key-up time, seconds
        #[arg(long, default_value_t = 0.05)]
        keyup: f32,
        /// Leader before each burst, seconds (must exceed --keyup)
        #[arg(long, default_value_t = 0.1)]
        txdelay: f32,
        /// Random seed for the channel noise
        #[arg(long, default_value_t = 1)]
        seed: u64,
        /// Flat fading: rayleigh:<doppler Hz> or rician:<doppler Hz>:<K dB> (CNR is then the mean; each transmission fades independently)
        #[arg(long)]
        fading: Option<Fading>,
        /// Tilt of the sending radio's audio response in dB/octave, -6 to 6 (both directions)
        #[arg(long, default_value_t = 0.0, allow_negative_numbers = true)]
        tx_tilt: f32,
        /// Simulated seconds per real second (0 = as fast as possible)
        #[arg(long, default_value_t = 1.0)]
        speed: f64,
        /// Address to listen on
        #[arg(long, default_value = "127.0.0.1")]
        host: String,
        /// Command port of station A (data port = +1)
        #[arg(long, default_value_t = 8300)]
        a_port: u16,
        /// Command port of station B (data port = +1)
        #[arg(long, default_value_t = 8310)]
        b_port: u16,
        /// Save every transmission as NNNN_<A|B>_tx.wav / _rx.wav in this folder; with --digi as
        /// NNNN_<from>_tx.wav / NNNN_<from>_rx_<to>.wav, the digipeaters being D1 and D2
        #[arg(long)]
        record: Option<String>,
        #[command(flatten)]
        det: DetectorArg,
        /// Put a digipeater with this call sign between A and B (repeat for up to 2, in order from A);
        /// each station then hears only its neighbours
        #[arg(long, value_delimiter = ',')]
        digi: Vec<String>,
        /// Extra seconds A and B wait per digipeater (0 to 10)
        #[arg(long, default_value_t = 0.5)]
        hop_margin: f64,
    },
}

impl Cmd {
    /// The simulated FM channel of the sim and sweep commands (without a CNR for sweep,
    /// which sets each point's); `None` for the others.
    fn sim_channel(&self) -> Option<FmChannelConfig> {
        let (modem, cnr_db, ppm, keyup, fading, tx_tilt) = match self {
            Cmd::Sim { modem, cnr, ppm, keyup, fading, tx_tilt, .. } => (modem, *cnr, ppm, keyup, fading, tx_tilt),
            Cmd::Sweep { modem, ppm, keyup, fading, tx_tilt, .. } => (modem, None, ppm, keyup, fading, tx_tilt),
            _ => return None,
        };
        Some(FmChannelConfig {
            cnr_db,
            fading: *fading,
            clock_offset_ppm: *ppm,
            keyup_delay_s: *keyup,
            tx_tilt_db_per_octave: *tx_tilt,
            ..FmChannelConfig::by_name(&modem.mode).unwrap_or_else(|| die("unknown mode"))
        })
    }

    /// The configuration of the sim-pair command; `None` for the others.
    fn into_sim_pair(self) -> Option<SimPairConfig> {
        let Cmd::SimPair {
            mode,
            cnr,
            ppm,
            keyup,
            txdelay,
            seed,
            fading,
            tx_tilt,
            speed,
            host,
            a_port,
            b_port,
            record,
            digi,
            hop_margin,
            det,
        } = self
        else {
            return None;
        };
        Some(SimPairConfig {
            mode,
            cnr_db: cnr,
            fading,
            ppm,
            keyup_s: keyup,
            tx_tilt,
            txdelay_s: txdelay,
            seed,
            speed,
            host,
            a_port,
            b_port,
            record: record.map(Into::into),
            detector: det.detector,
            verbose: true,
            digis: digi_calls(digi, vardefm_modem::MAX_DIGIS),
            hop_margin_s: checked_hop_margin(hop_margin),
        })
    }
}

/// The leader must outlast the key-up delay, or the receiver misses every preamble.
fn check_keyup(keyup: f32, txdelay: f32) {
    if keyup.partial_cmp(&txdelay) != Some(std::cmp::Ordering::Less) {
        die("--txdelay must be longer than --keyup");
    }
}

fn die(msg: &str) -> ! {
    eprintln!("error: {msg}");
    std::process::exit(2)
}

struct Stats {
    bits: usize,
    errors: usize,
    lost: usize,
    snr_sum: f32,
    snr_n: usize,
}

fn run_sim(ofdm: &Ofdm, m: Modulation, nsym: usize, txdelay: f32, cfg: &FmChannelConfig, frames: usize) -> Stats {
    let mut st = Stats { bits: 0, errors: 0, lost: 0, snr_sum: 0.0, snr_n: 0 };
    for f in 0..frames {
        let bits = test_bits(ofdm, m, nsym, f);
        let tx = make_frame(ofdm, m, &bits, txdelay);
        let rx = transmit(&FmChannelConfig { seed: f as u64 + 1, ..cfg.clone() }, &tx);
        st.bits += bits.len();
        match ofdm.detect(&rx, 0).at.and_then(|b| ofdm.demodulate(&rx, b, nsym)) {
            Some(frame) => {
                if std::env::var("VARDEFM_DUMP").is_ok() {
                    let nv: Vec<String> = frame.noise_var.iter().map(|v| format!("{:.0}", -10.0 * v.log10())).collect();
                    eprintln!("frame {f}: per-carrier SNR dB: {}", nv.join(" "));
                }
                st.errors += count_errors(m, &frame, &bits);
                st.snr_sum += frame.snr_db;
                st.snr_n += 1;
            }
            None => {
                st.lost += 1;
                st.errors += bits.len() / 2;
            }
        }
    }
    st
}

fn raw_rate(ofdm: &Ofdm, m: Modulation, nsym: usize) -> f32 {
    let bits = (nsym * ofdm.data_carriers() * m.bits_per_symbol()) as f32;
    bits / (ofdm.frame_len(nsym) as f32 / ofdm.p.fs)
}

fn main() {
    let cli = Cli::parse();
    let channel = cli.cmd.sim_channel();
    match cli.cmd {
        Cmd::Sim { modem, det, cnr, frames, ppm, keyup, fading, tx_tilt } => {
            let (ofdm, m) = modem.build_rx(&det);
            let cfg = channel.expect("sim has a channel");
            check_keyup(keyup, modem.txdelay);
            cfg.check().unwrap_or_else(|e| die(&e));
            let st = run_sim(&ofdm, m, modem.symbols, modem.txdelay, &cfg, frames);
            println!(
                "mode={} mod={} cnr={} ppm={} fading={} tx_tilt={}  raw={:.0} bit/s",
                modem.mode,
                m.name(),
                cnr.map_or("none".into(), |c| format!("{c} dB")),
                ppm,
                fading.map_or("none".into(), |f| f.to_string()),
                tx_tilt,
                raw_rate(&ofdm, m, modem.symbols)
            );
            println!(
                "frames lost {}/{}  BER {:.2e}  avg SNR {:.1} dB",
                st.lost,
                frames,
                st.errors as f64 / st.bits as f64,
                st.snr_sum / st.snr_n.max(1) as f32
            );
        }
        Cmd::Sweep { modem, det, frames, ppm, keyup, fading, tx_tilt } => {
            let (ofdm, _) = modem.build_rx(&det);
            let cnrs = [6.0, 8.0, 10.0, 12.0, 15.0, 20.0, 25.0, 30.0, 40.0];
            let base = channel.expect("sweep has a channel");
            check_keyup(keyup, modem.txdelay);
            let cfgs = cnrs.map(|c| FmChannelConfig { cnr_db: Some(c), ..base.clone() });
            for cfg in &cfgs {
                cfg.check().unwrap_or_else(|e| die(&e));
            }
            println!(
                "mode={} symbols/frame={} ppm={} fading={} tx_tilt={} frames/point={}",
                modem.mode,
                modem.symbols,
                ppm,
                fading.map_or("none".into(), |f| f.to_string()),
                tx_tilt,
                frames
            );
            print!("{:>8} {:>8}", "mod", "raw b/s");
            for c in cnrs {
                print!(" {:>8}", format!("{c}dB"));
            }
            println!();
            let mut snr_row = Vec::new();
            for m in Modulation::ALL {
                print!("{:>8} {:>8.0}", m.name(), raw_rate(&ofdm, m, modem.symbols));
                for (ci, cfg) in cfgs.iter().enumerate() {
                    let st = run_sim(&ofdm, m, modem.symbols, modem.txdelay, cfg, frames);
                    print!(" {:>8.1e}", st.errors as f64 / st.bits as f64);
                    if m == Modulation::Qpsk {
                        snr_row.push((ci, st.snr_sum / st.snr_n.max(1) as f32));
                    }
                }
                println!();
            }
            print!("{:>8} {:>8}", "SNR dB", "");
            for (_, s) in snr_row {
                print!(" {:>8.1}", s);
            }
            println!();
        }
        Cmd::TxWav { modem, frames, out } => {
            let (ofdm, m) = modem.build();
            let gap = vec![0f32; (ofdm.p.fs * 0.5) as usize];
            let mut audio = gap.clone();
            for f in 0..frames {
                audio.extend(make_frame(&ofdm, m, &test_bits(&ofdm, m, modem.symbols, f), modem.txdelay));
                audio.extend_from_slice(&gap);
            }
            write_wav(&out, ofdm.p.fs as u32, &audio).unwrap_or_else(|e| die(&e.to_string()));
            println!("wrote {frames} frames to {out}");
        }
        Cmd::Modem {
            mode,
            audio_in,
            audio_out,
            in_channel,
            out_channel,
            ptt,
            txdelay,
            txtail,
            tx_gain,
            host,
            port,
            record,
            max_level,
            quiet,
            levels,
            det,
            digi,
            hop_margin,
        } => {
            let ptt = ptt.parse().unwrap_or_else(|m: String| die(&m));
            let digi_calls = digi_calls(digi, usize::MAX);
            let cfg = vardefm_tnc::radio::RadioConfig {
                mode,
                host,
                port,
                audio_in,
                audio_out,
                in_channel,
                out_channel,
                ptt,
                txdelay_s: txdelay,
                txtail_s: txtail,
                tx_gain,
                record: record.map(Into::into),
                max_level,
                detector: det.detector,
                verbose: !quiet,
                show_levels: levels,
                digi_calls,
                hop_margin_s: checked_hop_margin(hop_margin),
            };
            let stop = radio_cmds::stop_flag();
            if let Err(err) = vardefm_tnc::radio::run(cfg, stop) {
                die(&err.to_string());
            }
        }
        Cmd::Bench { mode, threads, det } => {
            let modes: &[&str] = match mode.as_str() {
                "both" => &["narrow", "wide"],
                "narrow" => &["narrow"],
                "wide" => &["wide"],
                _ => die("--mode must be narrow, wide or both"),
            };
            bench::bench(modes, threads, det.detector).unwrap_or_else(|m| die(&m));
        }
        Cmd::Devices => radio_cmds::devices().unwrap_or_else(|m| die(&m)),
        Cmd::PttTest { ptt, seconds } => radio_cmds::ptt_test(&ptt, seconds).unwrap_or_else(|m| die(&m)),
        Cmd::Tone { audio_out, out_channel, ptt, freq, level, tx_gain, seconds } => {
            radio_cmds::tone(audio_out.as_deref(), out_channel, &ptt, freq, level, tx_gain, seconds)
                .unwrap_or_else(|m| die(&m))
        }
        Cmd::Monitor { audio_in, in_channel, mode, det } => {
            radio_cmds::monitor(audio_in.as_deref(), in_channel, &mode, det.detector).unwrap_or_else(|m| die(&m))
        }
        Cmd::Decode { mode, input, det } => radio_cmds::decode(&input, &mode, det.detector).unwrap_or_else(|m| die(&m)),
        cmd @ Cmd::SimPair { .. } => {
            let cfg = cmd.into_sim_pair().expect("sim-pair has a configuration");
            let sp = SimPair::start(cfg.clone()).unwrap_or_else(|e| die(&e.to_string()));
            println!(
                "sim-pair: {} mode, CNR {}, fading {}, TX tilt {} dB/octave, {} ppm, key-up {} s, speed {}x, detector {}",
                cfg.mode,
                cfg.cnr_db.map_or("none".into(), |c| format!("{c} dB")),
                cfg.fading.map_or("none".into(), |f| f.to_string()),
                cfg.tx_tilt,
                cfg.ppm,
                cfg.keyup_s,
                cfg.speed,
                cfg.detector
            );
            for (name, (c, d)) in ["A", "B"].iter().zip(sp.addrs) {
                println!("  station {name}: command {c}, data {d}");
            }
            if !cfg.digis.is_empty() {
                println!(
                    "  chain: A - {} - B (A and B hear only their neighbours; connect with CONNECT <A> <B> VIA {})",
                    cfg.digis.join(" - "),
                    cfg.digis.join(" ")
                );
            }
            println!("Ctrl-C to stop.");
            sp.wait();
        }
        Cmd::RxWav { modem, det, input } => {
            let (ofdm, m) = modem.build_rx(&det);
            let (fs, rx) = read_wav(&input).unwrap_or_else(|e| die(&e.to_string()));
            if fs != ofdm.p.fs as u32 {
                die("WAV must be 48 kHz");
            }
            let frames = decode_all(&ofdm, &rx, modem.symbols);
            for (f, (b, frame)) in frames.iter().enumerate() {
                let bits = test_bits(&ofdm, m, modem.symbols, f);
                let e = count_errors(m, frame, &bits);
                println!(
                    "frame {f} at {:.2}s: BER {:.2e}  SNR {:.1} dB",
                    *b as f32 / ofdm.p.fs,
                    e as f64 / bits.len() as f64,
                    frame.snr_db
                );
            }
            println!("{} frames decoded", frames.len());
        }
    }
}

/// `--hop-margin`; exits if it is out of range.
fn checked_hop_margin(s: f64) -> f64 {
    if !vardefm_link::valid_hop_margin(s) {
        die(&format!("--hop-margin must be from 0 to {} seconds", vardefm_link::MAX_HOP_MARGIN_S));
    }
    s
}

/// Upper-cased digipeater call signs from `--digi`; exits on an invalid call or too many.
fn digi_calls(calls: Vec<String>, max: usize) -> Vec<String> {
    if calls.len() > max {
        die(&format!("at most {max} --digi call signs"));
    }
    for c in &calls {
        if !vardefm_tnc::host::valid_call(c) {
            die(&format!("--digi {c}: not a valid call sign (3-7 letters/digits, optional -1..-15)"));
        }
    }
    calls.iter().map(|c| c.to_ascii_uppercase()).collect()
}

/// Parses a count that must be at least 1.
fn at_least_one(s: &str) -> Result<usize, String> {
    match s.parse::<usize>() {
        Ok(n) if n >= 1 => Ok(n),
        Ok(_) => Err("must be at least 1".into()),
        Err(e) => Err(e.to_string()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use clap::CommandFactory;

    #[test]
    fn cli_definition_is_valid() {
        Cli::command().debug_assert();
    }

    /// Every channel option of sim and sweep reaches the channel the command runs on.
    #[test]
    fn sim_and_sweep_options_reach_their_channel() {
        let shared = ["--mode", "wide", "--ppm=-20", "--keyup", "0.3", "--fading", "rayleigh:20", "--tx-tilt", "-3"];
        for (cmd, own, cnr) in [("sim", &["--cnr", "12.5"][..], Some(12.5)), ("sweep", &[], None)] {
            let args = ["vardefm", cmd].into_iter().chain(shared).chain(own.iter().copied());
            let c = Cli::try_parse_from(args).unwrap().cmd.sim_channel().unwrap();
            assert_eq!((c.cnr_db, c.clock_offset_ppm, c.keyup_delay_s), (cnr, -20.0, 0.3), "{cmd}");
            assert_eq!((c.fading, c.tx_tilt_db_per_octave), (Some(Fading::rayleigh(20.0)), -3.0), "{cmd}");
            assert_eq!(c.deviation_hz, FmChannelConfig::wide().deviation_hz, "{cmd}");
        }
    }

    /// Every channel option of sim-pair reaches the configuration it starts with.
    #[test]
    fn sim_pair_options_reach_its_configuration() {
        let args = ["vardefm", "sim-pair", "--mode", "wide", "--cnr", "12.5", "--ppm=-20", "--keyup", "0.3"];
        let more = ["--txdelay", "0.4", "--fading", "rayleigh:20", "--tx-tilt", "-3"];
        let c = Cli::try_parse_from(args.into_iter().chain(more)).unwrap().cmd.into_sim_pair().unwrap();
        assert_eq!((c.mode.as_str(), c.cnr_db, c.ppm), ("wide", Some(12.5), -20.0));
        assert_eq!((c.keyup_s, c.txdelay_s), (0.3, 0.4));
        assert_eq!((c.fading, c.tx_tilt), (Some(Fading::rayleigh(20.0)), -3.0));
    }

    /// The detector `args` (after `vardefm`) choose, for every command that takes one.
    fn detector_of(args: &[&str]) -> Result<Detector, clap::Error> {
        let det = match Cli::try_parse_from(["vardefm"].iter().chain(args))?.cmd {
            Cmd::Sim { det, .. }
            | Cmd::Sweep { det, .. }
            | Cmd::RxWav { det, .. }
            | Cmd::Modem { det, .. }
            | Cmd::Bench { det, .. }
            | Cmd::Monitor { det, .. }
            | Cmd::Decode { det, .. }
            | Cmd::SimPair { det, .. } => det,
            _ => panic!("{args:?} takes no --detector"),
        };
        Ok(det.detector)
    }

    #[test]
    fn detector_flag_defaults_to_schmidl_cox_and_takes_every_name() {
        let commands: [&[&str]; 8] = [
            &["sim"],
            &["sweep"],
            &["rx-wav", "--in", "x.wav"],
            &["modem"],
            &["bench"],
            &["monitor"],
            &["decode", "--in", "x.wav"],
            &["sim-pair"],
        ];
        for cmd in commands {
            assert_eq!(detector_of(cmd).unwrap(), Detector::SchmidlCox, "{cmd:?}");
            for d in Detector::ALL {
                let args: Vec<&str> = cmd.iter().copied().chain(["--detector", d.name()]).collect();
                assert_eq!(detector_of(&args).unwrap(), d, "{args:?}");
            }
            let args: Vec<&str> = cmd.iter().copied().chain(["--detector", "xx"]).collect();
            assert_eq!(detector_of(&args).unwrap_err().kind(), clap::error::ErrorKind::InvalidValue, "{args:?}");
        }
    }
}
