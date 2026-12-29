# Changelog

All notable changes to VardeFM. The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).
Until 1.0 a minor version bump (0.x) means the on-air protocol changed: both stations must
run the same minor version.

## [Unreleased]

On-air compatible with 0.3.0 to 0.3.3: only timing changed (retries, and replies start
sooner), and the `Disc`s after a session ends.

### Added
- **`vardefm devices` shows each sound card's id, and `--audio-in` / `--audio-out`
  accept it.** On Linux one card shows up many times under the same name (ALSA's
  `hw`, `plughw`, `dmix`, `front` and more), so a name could not say which one to
  open. The id is the audio system's own: the ALSA device name (e.g.
  `plughw:CARD=Device,DEV=0`), the Windows endpoint id or the macOS device UID.
- **Matched-filter burst detector**, chosen with `--detector mf` on the receiving
  commands, `sim-pair` and `bench`, with `EngineConfig::detector` in the engine and
  `VfmConfig.detector` (`VFM_DETECTOR_*`) in the C API. It cross-correlates the audio
  with the known preambles. At the CNR where narrow-mode bursts start to decode, it
  decodes as many bursts as decoding from the known start position does, where
  Schmidl-Cox loses about one in seven (5 dB CNR, level 1, in `detector_eval`). In
  wide mode the two are close. Like Schmidl-Cox it searches above the CTCSS tones.
  Schmidl-Cox stays the default, and nothing on the air changes. (#36, #37, #38, #39,
  #107, #40)
- **`tone --tx-gain`.** Give `vardefm tone` the same `--tx-gain` as the modem, and
  the tone peaks where the modem's audio peaks, so it checks the level the modem will
  send. `tone --level` stays relative to that peak: leave it at 1. (#101)
- **Fading in the FM channel simulator.** `FmChannelConfig::fading` applies Rayleigh or
  Rician flat fading (sum-of-sinusoids, Clarke spectrum, seeded like the noise) to the
  carrier before the IF filter. `vardefm sim`, `sweep` and `sim-pair` take
  `--fading rayleigh:<Doppler Hz>` or `--fading rician:<Doppler Hz>:<K dB>`, and the
  `fading_table` benchmark runs the level table at 5, 20 and 80 Hz Doppler.
  `FmChannelConfig::check` refuses a channel that `transmit` cannot simulate; the CLI
  and `SimPair::start` call it before the first burst. Simulator only: nothing on the
  air changes. (#114, #126)
- **The receiver reports detections it gives up.** A frame the detector finds but
  whose header fails its LDPC decode or CRC, or that cannot be demodulated, comes out
  as an `RxMiss` with its start sample, the stage that failed, the header's pilot SNR
  and the audio level. The radio log, `sim-pair`, `monitor` and
  `decode` print one `miss` line for each, and `RadioEngine::reports` gets a
  `Report::Miss`. The detector also fires on noise, so misses appear on an idle noisy
  channel too, and one burst can give more than one. Not in the C API's `rx_report`
  yet; its log callback gets the lines. `RxMiss::start_sample` counts only the audio
  the receiver was given; `Station::rx_time` puts it on the caller's clock. `RxMiss`
  implements `Display` as the log lines show it. (#121)
- **The link reports the waits it chooses.** Whenever the link holds back its next
  burst on purpose, it says how long and why: letting the called station speak first,
  waiting for an answer or for a ConnectAck, giving the peer its turn, waiting for
  digipeaters to repeat a ConnectAck, a retry's back-off and retry slots, or a due
  burst put off by a busy channel (once for each stretch of busy channel, and not while
  that busy channel may still be the peer's burst the link waits for). The radio log
  and `sim-pair` print a `wait` line for each, and `RadioEngine::reports` gets a
  `Report::Wait`. Left out: the turnaround before an answer, the short random wait
  before a burst on a quiet channel, and what an ended session holds back: its last
  `Disc`, and a burst of ours that waits for it. Not a host line:
  host-protocol clients see no change. Not in the C API's reports; its log callback
  gets the lines. `Link::take_waits` and `Station::take_waits` hand them out. (#125)
- **`Ofdm::demodulate_header`**: demodulates a burst's header with the header's channel
  fit (see Changed). `Ofdm::demodulate` keeps the smoothed estimate. (#14)
- **`Chain::chebyshev_highpass`**, a Chebyshev type I highpass, to simulate a voice
  radio's steep CTCSS filter. `header_estimator_eval` takes one after the channel
  (`RX_HP`). (#14)

### Changed
- **ABORT no longer holds the station.** In 0.3.3 an aborting station repeated its `Disc`
  up to 4 times, until a deadline from the ABORT (the busy timeout, or longer if the 4
  `Disc`s needed it), and meanwhile ignored incoming calls (#84) and held back a `CONNECT`
  (#85). Now ABORT ends the session at once and sends its `Disc`: in the answer slot after
  the peer's next burst, or else on a clear channel, giving way to a busy channel up to
  the busy timeout. If nothing of the session is heard after that `Disc`, one more goes
  after its answer wait, so that a quiet peer that missed the first does not stay in the
  session and ignore a new call. One more also follows a `Disc` that answered an
  acknowledgement, which the peer does not send again, or any burst of a session through
  digipeaters. An ABORT after a DISCONNECT whose
  `Disc` went out sends one more. A `CONNECT`, or a call from another station,
  starts at once, and once a session was aborted a `ConnectReq` waits only for the
  `Disc`s and their `DiscAck` (each `Disc`'s answer wait, again after each burst of a peer
  that cannot hear us, until it gives up); that wait on a clear channel does not count
  toward the busy timeout. A carrier that lasts the busy timeout now fails that `CONNECT`
  (DISCONNECTED), as for any call; in 0.3.3 the `CONNECT` waited for the abort's deadline
  and then started. (#58, #84, #85)
- **Every ended session answers its late bursts.** Whatever the station is doing, for
  up to 4 sessions that ended (by ABORT, DISCONNECT, the peer's `Disc`, a lost link or
  the busy timeout), a later burst of the session is answered in its slot: a `Disc`
  with a `DiscAck`, a data burst with a `Disc`. So a peer that missed the end learns
  at its next burst, instead of at its own link-lost timeout. That lasts until the
  peer's `DiscAck`, or its `Disc` (after which only a repeat of that `Disc` is
  answered), until a new session is heard starting on the id, or until the peer would
  have declared the link lost. In 0.3.3 only the last closed session's repeated `Disc`
  was answered, and only while idle. A call aborted before our `ConnectAck` went out
  gets no answers, and a DISCONNECT the peer answered only answers a `Disc` that
  crossed ours. The radio can key after DISCONNECTED for as long as the answers last:
  by default up to about 150 s direct, longer through digipeaters, also during a later
  session. See section 3.3 of [docs/PROTOCOL.md](docs/PROTOCOL.md). On-air compatible.
- **A connect attempt that ABORT, DISCONNECT or the busy timeout ends** closes a called
  station that answered it, instead of leaving it connected until its link-lost timeout.
  After a late `ConnectAck` the station lets the called station speak first, answers its
  burst with a `Disc`, and sends a `Disc` anyway if none comes, twice if it gets no
  answer. A `CONNECT` made meanwhile waits for this too. A called station whose only
  `ConnectAck` was lost still learns of the end only when it next sends. (#86)
- `Receiver::push` and `Station::rx_audio` return `Vec<RxEvent>`, a burst or a
  miss each, instead of `Vec<RxBurst>`. `RxEvent::burst` and `RxEvent::into_burst`
  give the bursts alone. `Report` has a new variant, `Miss`. (#121)
- `Report` has a new variant, `Wait`. (#125)
- `vardefm_audio::list_devices` returns `DeviceInfo` (name and id) instead of plain
  names.
- `EngineConfig`, `RadioConfig`, `SimPairConfig` and the C `VfmConfig` have a new
  field, `detector`. Library users who build them field by field must set it; C hosts
  that fill `VfmConfig` without `vfm_config_default` must set it to a `VFM_DETECTOR_*`
  value, or `vfm_new` returns null. The struct's size and layout are unchanged, but
  `detector` sits in what was a padding byte, so rebuild C hosts against the new
  header: one built against the old header leaves that byte unset.
  `RadioEngine::from_config` refuses a modem whose detector is not `cfg.detector`.
  (#40)
- `docs/RADIO.md` and `packaging/README.md` explain how to set the transmit level
  exactly with an SDR and a carrier null. The old level advice left wide (3 kHz)
  stations about 20 % low. The RADIO.md setup steps no longer suggest adjusting
  `--tx-gain` while sending `tone`, which had no effect. (#98)
- **Bursts are decoded one OFDM symbol sooner.** The receiver waited for one symbol
  more audio than it used, 24 ms in narrow mode and 12 ms in wide, before decoding a
  burst. The turnaround counts from decoding, so replies now start that much sooner
  after the other station's burst. The burst format is unchanged, and older versions
  work at the other end. (#117)
- **Headers decode about 1.7 dB lower.** The receiver estimated the channel for the header
  from preamble B alone, one symbol, and the header limited level 0 in both modes. The
  header's estimate is now a low-order fit across carriers to preamble B and the pilots
  of every header symbol, after removing the timing slope found by a coherent search.
  In the channel simulator, 10 % of headers fail at about 2.0 dB CNR in narrow mode
  (was 3.7) and 4.1 dB in wide mode (was 5.9), now below level 0's codewords, and the
  error curve is much steeper. Measured in the simulator only. A radio whose CTCSS
  high-pass is steep just below the lowest carrier bends the channel there faster
  than the fit follows, and gains less: behind an 8th-order Chebyshev high-pass at
  330 Hz, 10 % of narrow-mode headers fail at about 2.3 dB (was 3.75). Receiver only:
  on-air compatible. (#14)
- **A `miss` line for a header that failed to decode reports about 1 dB more SNR**
  for the same audio (`RxMiss::snr_db`). The SNR counts the noise of the channel
  estimate, and the header's fit adds less of it than the estimate from preamble B
  did. The SNR of decoded bursts is unchanged. (#14)
- **`Ofdm::new` also panics with no more pilots than the header fit's order (4).**
  The built-in modes have 9 (narrow) and 12 (wide). (#14)

### Fixed
- **No more "audio input/output error: A buffer underrun or overrun occurred."** On
  Linux, a sound card opened directly (e.g. `plughw:CARD=...`) got 5 ms periods with
  only two in the ring buffer, so any small scheduling delay dropped audio, even on a
  silent channel: with an IC-9700's USB codec, 45 input and about 1000 output errors a
  minute. The sound card now runs with 20 ms periods (or the nearest the device allows),
  and no errors were seen in the same test. Received audio reaches the modem up to
  about 20 ms later. PTT release is now timed from when the last sample has played, not
  from when it was handed to the sound card, using the output delay the audio system
  reports. So `--txtail` no longer loses time to the sound card's buffer, or to a sound
  server such as PipeWire, which adds 10-50 ms. `modem`, `monitor` and `tone` print
  the sound card period at startup.
- **`vardefm sim`, `sweep` and `sim-pair` refuse a `--ppm`, `--cnr` or `--keyup` that
  is not finite or is out of range**, instead of panicking, running out of memory or
  giving NaN or empty output. `sim` and `sweep` now also refuse a `--keyup` that is not
  shorter than `--txdelay`, as `sim-pair` did, and `SimPair::start` refuses the same
  for library callers. (#126)
- **DISCONNECT waits for earlier data correctly after the data port reconnects or
  fails.** Before DISCONNECT is passed on, the server checks that all data the host
  sent first has arrived. After the host reconnected the data port, the old
  connection could mark the port as unused, so the check was skipped and DISCONNECT
  could overtake data. After a failed write to the data client, the port stayed
  marked as in use, so every DISCONNECT waited the full 500 ms limit.
- **Both ends sending at the same moment no longer lose the session.** A station that
  keys up is heard as a busy channel only about half a second later. When both ends of
  a direct session started a burst within that time, both retried after the same wait
  and collided again on every retry until the link was lost, even on a strong link.
  Now the called station waits 3 slots (2.1 s at the default `--txdelay`) longer than
  the caller before a data retry, and from the second retry on both ends also wait a
  random number of slots. A slot is 0.7 s, or `--txdelay` + 0.4 s if that is longer.
  A retry that gave way to a busy channel waits for the answer to the burst it gave
  way to, so two sessions on one channel no longer step on each other's answers. In
  the link simulation 141 of 200 such sessions were lost before and none now. The
  cost: 2 kB from the called station at 25 % burst loss takes 4.8 s instead of 4.2 s,
  and a dead link is given up about 14 s later on average, up to 44 s. Works with
  older versions at the other end; the full effect needs the called station to have
  it, and with a second session on the channel, every station. See
  [docs/PROTOCOL.md](docs/PROTOCOL.md) section 3.2. (#76, thanks @ar3077 and @mustig)
- **`tone` checks its arguments before keying the radio.** It refuses a negative or
  non-finite `--level` or `--tx-gain` or their product, a `--freq` that is not above
  0 and below 24 kHz, and a `--seconds` shorter than one sample or longer than 600.
  Before, such values sent silence, NaN samples or an aliased tone, or keyed the
  radio with no audio. Long tones also no longer pick up phase noise. (#101)
- **A burst that starts right after another is received.** The receiver placed the end
  of each burst about one OFDM symbol too late (24 ms in narrow mode) and only searched
  for the next burst from there, so it missed a burst that started within that time.
  The end it reports (`RxBurst::end_sample`, the time `vardefm` prints for a burst) is
  now where the burst ends. (#112)

## [0.3.3] - 2026-12-06

On-air compatible with 0.3.0 to 0.3.2; see the note on mixed versions under "Connecting
to a busy frequency" below.

Not API compatible for library users: `OfdmParams`, `Ofdm::detect`, `Ofdm::new`,
`LinkConfig`, `RadioEngine` and the simulator's `FmChannelConfig` changed; see Changed
below.

### Added
- **Embeddable engine and C ABI.** `vardefm-engine` holds the station and
  `RadioEngine` without sound-card, PTT-hardware or TCP dependencies.
  `vardefm-ffi` exposes a thread-free C API (`vfm_new`, `vfm_rx_audio`,
  `vfm_advance`, `vfm_tx_played`, host lines/data, optional TX/RX reports).
  Release builds include an Apple XCFramework (device, simulator, macOS). CI runs
  the C ABI tests under Miri. See [docs/EMBEDDING.md](docs/EMBEDDING.md). (#46, thanks
  @georges)
- **`RadioEngine::advance`.** Advances the sample clock without feeding audio, so
  a host that gets no RX while keyed can still reach the PTT tail and watchdog. (#46)
- **Structured burst reports.** `RadioEngine::reports` carries per-burst TX/RX
  stats; log lines are formatted from the same values. (#46)
- **Third-party notices.** Each program archive now holds `THIRD-PARTY-LICENSES.html`, the
  licenses of the libraries built into the program. The Apple XCFramework archive does not
  hold it yet. CI checks every dependency's license on each push. (#48)
- **Files for Linux packagers.** `packaging/` now holds a man page, a systemd unit, a
  desktop entry and an icon, and the README lists the community AUR packages. The
  release archives do not include these files. (#5, thanks @9M2PJU)

### Changed
- **The receiver retries failed 16QAM and 64QAM codewords.** When some codewords of a
  burst decode and others fail, the decoded ones share constellation points with the
  failed ones and narrow down which points the failed ones' bits can be on, so those are
  decoded again, in up to two more passes. In the channel simulator, at each level's
  single-pass 10 % codeword error rate on full bursts, this rescues 14 to 90 % of the
  failed codewords (most at code rates 1/2 and 2/3, and in wide mode), and 6 to 80 % of
  the bursts that would have needed a resend need none. It costs decode time only when
  some codewords of a burst fail; `vardefm bench` counts its worst case. Receive-only:
  on-air compatible, and peers without it interoperate. The performance gates still
  measure the first pass alone. (#22, thanks @mustig)
- **License.** VardeFM is now dual licensed under MIT OR Apache-2.0, at your option, so it
  can be embedded as a library in any application, including closed-source ones.
  Releases up to and including 0.3.2 remain available under GPL-3.0-or-later. (#19, #48)
- **`OfdmParams::detect_lowpass_hz` is now `detect_band_hz`**, a `(f32, Option<f32>)`:
  the high-pass corner and the optional low-pass corner, Hz. The high-pass cannot be
  turned off: library users who set `detect_lowpass_hz: Some(f)` now set
  `detect_band_hz: (lo, Some(f))`, and those who set `None` now set `(lo, None)`, with
  `lo` the mode's corner (420 Hz narrow, 340 Hz wide). (#12)
- **`Ofdm::detect` now returns a `Detection`** in place of `Option<usize>`: `at`, where
  preamble B starts if a frame was found (the old value), and `resume`, where the next
  search starts, after a header that fails or once more audio has arrived. Library
  users who called `ofdm.detect(rx, from)` now read `.at`. New: the `Detector` enum
  (Schmidl-Cox only so far), `Ofdm::detect_with`, and `Ofdm::with_detector` /
  `Modem::with_detector`. The receiver searches on from `resume` and no longer looks
  back three symbols while a header is still arriving. (#37, thanks @mustig)
- **`Ofdm::new` now panics on a cyclic prefix longer than 4/11 (0.36) of the FFT
  length**: detection's wider search for the second preamble (#61) does not cover a
  longer one. The built-in modes use 0.125.
- **`RadioEngine` moved to `vardefm-engine`.** `vardefm-tnc` still exports `RadioEngine`,
  `AudioSink`, `HostIn` and the `host`, `level` and `station` modules.
  `RadioEngine::from_config` now takes an `EngineConfig`, which
  `RadioConfig::engine_config()` gives; `RadioEngine` no longer has a `record` field; and
  `LEVEL_WINDOW_S` is found only in `vardefm-engine`. `RadioEngine::new` and
  `from_config` now take a `Box<dyn vardefm_engine::Ptt>`, a trait with one method,
  `set(&mut self, on: bool) -> io::Result<()>`, in place of `vardefm_ptt::Ptt`: wrap a
  `vardefm-ptt` PTT in a type that implements it. `vardefm-tnc` does not re-export that
  trait or `EngineConfig`, so a host that builds a `RadioEngine` itself depends on
  `vardefm-engine`. (#46)
- **`LinkConfig` has a new field, `busy_timeout_s`** (default 60 s; see "A busy channel
  kept a dead session open" below). Library users who build a `LinkConfig` field by field
  add it, or end with `..LinkConfig::default()`. `Link::new` panics if it is negative or
  NaN. (#32, #49)
- **Simulator: `FmChannelConfig::emphasis_us` is now `tx_emphasis_us` and
  `rx_emphasis_us`**, so a link can model radios whose responses differ, and
  `FmChannelConfig::ctcss` adds a CTCSS tone at the modulator. Both presets keep their
  old values. (#36, thanks @mustig)
- **A `CONNECT` right after ABORT waits.** It is accepted (`OK`) but starts only when
  the aborted session's `Disc` exchange ends, or at the abort's deadline if that comes
  first; a second `CONNECT` meanwhile gets `WRONG`. Before, it started at once. (#58,
  #80, thanks @ar3077)

### Fixed
- **A CTCSS tone hid bursts.** A CTCSS tone in the received audio no longer hides bursts
  from detection. Detection now high-passes the audio (8th order, 420 Hz narrow, 340 Hz
  wide) and confirms preamble B on the high-passed audio. Before, a tone at the usual
  750 Hz deviation hid every burst for 12 of the 21 EIA tones on the wide data port, and
  almost every burst in narrow mode on a radio whose de-emphasised audio output passes the
  sub-tone. In narrow mode the higher corner also detects weak bursts better. Detection
  also looks for the second preamble three times as far from where the filtered audio puts
  it: without that, the high-pass made wide mode miss bursts on audio that tilts down (a
  receiving radio that de-emphasises with a sender that does not pre-emphasise, or a
  sender tilted 6 dB/octave lower than the receiver expects). In the simulator the wider
  search also detects more weak bursts in both modes. The tone still corrupts demodulation
  at the higher speed levels; that is not fixed here (#18). (#12, #15, #61, thanks
  @mustig)
- **Fewer session id clashes.** A caller no longer picks a session id it has heard on
  the channel in the last 10 minutes. With a shared id, a caller could take the Data of
  a session it overheard as its own answer, report CONNECTED to a station that never
  answered, and disturb that session (#27). A session the caller cannot hear can still
  share its id. (#50, thanks @mustig)
- **Connecting to a busy frequency.** A calling station took any Data burst with its
  session id as the answer to its request. When another session on the frequency used
  the same 1-byte id (1 call in 255), the caller reported CONNECTED, received that
  session's data and stalled it (#27). The caller now connects only on a ConnectAck
  naming its request. A called station that has not heard from the caller since its
  ConnectAck resends the ConnectAck, not Data, when a burst goes unanswered, so a lost
  ConnectAck no longer leaves the session half open. A called station also answers a
  repeated ConnectReq only from its own caller. Works with 0.3.0 to 0.3.2 stations, but
  a caller of this version connecting to one of them gives up more often on a lossy
  channel: they do not resend their ConnectAck unless asked, and their Data no longer
  stands in for it. (#51, thanks @mustig)
- **A busy channel kept a dead session open.** A session whose peer went silent stayed
  connected forever if the channel then stayed busy (a stuck carrier, or other stations'
  traffic): retries, keepalives and a pending disconnect all wait for a free channel, so
  the retry limit was never reached. The same held for a connect request. The session (or
  connect attempt) now ends, and the host gets `DISCONNECTED`, once the channel has held
  back a burst the station wants to send for `LinkConfig::busy_timeout_s` (default 60 s)
  with none of its own bursts going out and nothing heard from the peer. A short quiet
  gap in the carrier, or a repeat sent as a digipeater, does not restart that time. A
  dropped session sends one Disc once the channel is quiet (if that comes within the
  same time again), so a peer that was there but could not be heard learns of it. A
  shorter setting is raised to a floor chosen to cover an exchange with the peer through
  the session's digipeaters, so the peer's own bursts and their repeats do not end a
  working session. (#32, #49, thanks @mustig)
- **Bursts of an unknown kind left the channel looking free.** The header of a burst of
  a kind this version doesn't know was dropped, so only the busy detector held the
  channel, and a station could key up over it: always under −40 dBFS, where the burst
  still decodes, and after about 1.6 s of a long burst, once the detector takes a steady
  signal for the background. A header of an unknown kind (5–7) whose CRC and fields are
  good now holds the channel busy for as long as it says the burst runs, but no longer
  than the longest burst at its level. Nothing in the burst is decoded or reported, but
  the receiver keeps searching, so a known burst that starts inside it is still
  received, and the channel stays busy until the later of the two ends. The station's
  own transmission ends the hold. Bursts a later version adds are then respected by
  this one. (#26, #69, thanks @ar3077)
- **Colliding retries on a direct session.** Two stations talking directly could drop
  their session when both started a burst at the same moment. Both then retried after
  the same wait, within 0.4 s of each other, and a retry did not give way to a busy
  channel, so every retry collided. A retry now gives way, as it already did through
  digipeaters, and answers the other end's burst instead. In the simulator this dropped
  1 run in 4 with both ends sending at once. (#35, thanks @mustig)
- **ABORT's `Disc` could go into the peer's burst.** ABORT sent its one `Disc` at
  once, even while the peer was sending, and never again: if it was lost, the peer
  stayed in the session. The `Disc` now goes in the station's answer slot after the
  peer's next burst, or else on a clear channel, and is repeated like DISCONNECT's, up
  to 4 in all, until a `DiscAck`, up to a deadline from the ABORT (the busy timeout, or
  the time the 4 `Disc`s need if that is longer or `busy_timeout_s` is infinite). A called
  station that aborts before its `ConnectAck` went out sends none, and does not take
  the caller's retries of that call as a new call. DISCONNECTED is still reported at
  once, so the radio may key briefly after it. See section 3.3 of
  [docs/PROTOCOL.md](docs/PROTOCOL.md). On-air compatible. (#58, #80, thanks @ar3077)
- **Duplicate `BUFFER` report.** A host write that changed the buffer length gave two
  `BUFFER` lines, the second with nothing new. It now gives one. (#41, thanks @mustig)
- **PTT on SIGTERM.** On Linux and macOS, `modem`, `tone`, `ptt-test` and `monitor` now
  stop cleanly on SIGTERM (`systemctl stop`, `kill`, system shutdown) as they do on
  Ctrl-C, and release PTT. Before, a stop during a transmission could leave the radio
  keyed. SIGHUP is left alone, so a modem started with `nohup` keeps running. (#55,
  #56)

## [0.3.2] - 2026-11-16

On-air compatible with 0.3.0 and 0.3.1 for direct sessions. Digipeating is new and
experimental: how a routed session looks on air may change in the next release, so the
end stations and the digipeaters of a routed session should all run 0.3.2.

### Added
- **Digipeating.** `CONNECT <mycall> <target> VIA <d1> [<d2>]` connects through up to
  two VardeFM digipeaters, as in VARA FM. `vardefm modem --digi <call>` makes a
  station repeat the sessions routed through that call, with or without a host
  connected. Each digipeater repeats every burst; acknowledgements and retries stay end
  to end, and a codeword a digipeater could not decode is passed on as void so the
  sender resends it. The end stations wait longer before retrying, by the repeats' airtime
  plus `--hop-margin` (default 0.5 s) per digipeater. `sim-pair --digi <call>` puts
  digipeaters between A and B, which then hear only their neighbours. On air, every burst
  of a routed session is marked in new header flag bits, and its connect bursts carry a
  `VFM2` payload; direct sessions are unchanged and still work with older builds, and
  digipeaters never repeat them. See docs/PROTOCOL.md §3.4. (#24, #31, reviewed by
  @mustig)
- **Performance gates.** `level_gate` and `fer_gate` are ignored tests, run by hand in
  release mode, that fail when decoding performance moves. Per mode and level, the CNR
  at which 10 % of codewords fail, and per mode and drive level the CNR at which 10 % of
  headers fail (over random header fields), are recorded in
  `crates/vardefm-modem/perf/levels.toml`; per LDPC code, the Eb/N0 of 1 % FER in
  `crates/vardefm-fec/perf/ldpc.toml`. `level_sweep` and `fer_curve` with `WRITE=1`
  record them again. The figures in `docs/PROTOCOL.md` §2.2 and §2.4 now refer to these
  files. (#13, thanks @mustig)
- **Detector harness.** `detector_eval` is an ignored test that measures how often a burst
  detector leads to a decoded burst, against decoding from the known burst position. It
  changes nothing in the modem. (#6, thanks @mustig)

### Changed
- **Busy detection measures only the carrier band** (422–2672 Hz narrow, 400–6000 Hz wide).
  A CTCSS tone, mains hum, a DC step or hiss above the band no longer reads as a busy
  channel, and no longer hides a signal inside the band. A keyed carrier with only a CTCSS
  tone on it is not busy, which lets the modem work through a repeater's tail. Hosts see
  fewer `BUSY ON` lines. (#7, thanks @mustig)
- After its own transmission the modem measures nothing for busy detection until received
  audio comes back (a handheld getting back on receive, a VOX interface's hang time, at
  most 1 s), nor for 20 ms after that. On a repeater that stays keyed with a CTCSS tone,
  the tone came back abruptly and the band filter read that as busy for 150 ms after
  every burst, which held back the modem's next transmission. A busy hold from before a
  transmission no longer carries over it. (#10)
- On the radio, session ids and retry delays are seeded from the operating system's
  randomness. The process id alone could repeat between stations started from the same
  system image, which then drew the same session ids.

### Fixed
- A NaN, an Inf or a sample far beyond full scale from the sound card no longer loses a
  burst it falls in or shortly before, and cannot leave busy detection deaf; the last
  good sample takes its place. (#10)
- A transfer could stop for good, with the session still connected, after lost bursts
  and a change of speed level. When data that had arrived ahead of a gap was sent again
  at a faster level, the receiver acknowledged the longer copy but kept the shorter one,
  so the sender never sent the difference again. Only the receiving side changes: a
  station with this fix receives correctly from any version. (#29, thanks @mustig)

## [0.3.1] - 2026-11-09

On-air compatible with 0.3.0.

### Added
- **Receive level advice.** `vardefm modem --levels` prints the receive level every 2 s
  while idle, with advice for the radio's volume knob. The modem always shows each
  received burst's peak level and warns, at most every 30 s, when bursts are too loud or
  too quiet or when received audio clips. `vardefm monitor` gives the same advice.
  `RxBurst` carries the burst's audio level (`AudioLevel`).

### Changed
- `vardefm ptt-test --ptt vox` now says that VardeFM keys nothing with VOX and points to
  `vardefm tone`, instead of reporting a 2-second key-up that never happened.
- `docs/RADIO.md` covers USB sound dongles that key the radio by VOX, and how the VOX
  hang time eats into the other station's leader.

### Fixed
- **The modem never transmitted with the radio's squelch open.** The steady hiss
  counted as a busy channel (anything above −40 dBFS did), so a call waited for a free
  channel until it gave up. The busy detector now compares the audio with the
  background level of the last 2 s and needs 6 dB more, so a steady hiss is not busy;
  with the squelch closed it behaves as before. It also ignores a DC offset from the
  sound card. `docs/RADIO.md` now recommends a squelch that closes when nobody
  transmits, and explains what an open squelch costs.
- The idle level meter (`modem --levels`, `monitor`) no longer says "turn the radio
  volume up" when the squelch is simply closed.
- **DISCONNECT could overtake data** that the host wrote just before it, on a busy
  computer. The data port reader timed its "socket empty" mark after the read had timed
  out, so a pause of the reader thread could make data that arrived meanwhile count as
  already delivered. The mark now uses the time the read began. DISCONNECT also waits until
  the data socket is still empty 50 ms after the command, which covers data that has not
  yet left the host when the host writes more than the socket buffers hold. Under heavy
  CPU load the server test failed 3 times in 30 before and 0 times in 150 after.

## [0.3.0] - 2026-11-03

**Not on-air compatible with 0.2.x.** The LDPC codes, the per-level transmit drive and the
rate-adaptation thresholds all changed. Both stations must upgrade.

### Changed
- **LDPC codes** are now built with progressive edge growth (PEG) and an irregular
  information-degree profile, and decoded with layered offset min-sum (offset 0.5) instead
  of normalized min-sum. At 1 % frame error rate the rate-1/2 code needs 1.5 dB Eb/N0
  instead of 3.1 dB, the header code 2.2 dB instead of 3.7 dB; the other rates gain
  0.3–0.5 dB. The normative construction in `docs/PROTOCOL.md` §2.4 is rewritten.
- **Transmit drive is set per speed level.** BPSK and QPSK bursts go out louder than
  64QAM bursts (wide: RMS 0.50 / 0.40 / 0.30 for levels 0–2 / 3–4 / 5–6; narrow: 0.30 /
  0.30 / 0.25). Peaks are limited by two passes of zero-phase clip-and-filter, so
  out-of-band splatter stays more than 30 dB down. Connect requests and acks are now the
  loudest bursts: calibrate deviation while the modem sends a connect request (see
  `docs/RADIO.md`).
- **Receiver channel estimate** is trained on the decoded header symbols as well as the
  preamble, each weighted by the inverse of its noise so a click on a header symbol does
  not corrupt the estimate. A per-symbol noise scale down-weights payload symbols hit by
  an FM click or squelch pop so one bad symbol no longer sinks a codeword.
- **Rate adaptation** thresholds were re-measured on a 0.25 dB grid. Another level's SNR
  is predicted from the measured burst with a drive-and-ceiling model
  (`1/snr = 1/(channel · drive²) + 1/ceiling`), so the link no longer stalls below the
  fastest level on a strong signal.
- Speed level 6 (64QAM 5/6) decodes error-free from about 16.5 dB carrier-to-noise in
  narrow mode and 24.5 dB in wide mode (was 20 dB and 28 dB). In the simulator a 2 × 10 kB
  transfer at 80 ppm clock error takes 25–40 % less time than 0.2.1 at moderate signal.
- The modem builds each distinct LDPC code once at start-up.

### Known limitations
- Decoding the highest levels costs up to about 45 % more CPU than 0.2.1. Desktop PCs have
  ample headroom; on a Raspberry Pi 3 check `vardefm bench` and use `--max-level` if it
  reports a level as too slow.

## [0.2.1] - 2026-10-17

### Added
- macOS support: release archives for Apple Silicon and Intel, CI tests on macOS.

## [0.2.0] - 2026-10-17

### Added
- Raspberry Pi: GPIO PTT, the `bench` command, multi-core decoding and `--max-level`.
- The user guide ships as `README.md` inside the release archives.

## [0.1.0] - 2026-10-17

First release: real-valued OFDM modem for FM radios (narrow and wide modes), LDPC error
correction with seven speed levels, selective-repeat ARQ link layer, VARA-compatible TCP
host interface, `sim-pair` virtual radio pair, sound card I/O with serial, CM108 and
GPIO PTT, and release builds for Windows, Linux and Raspberry Pi.

[Unreleased]: https://github.com/notepid/vardeFM/compare/v0.3.3...HEAD
[0.3.3]: https://github.com/notepid/vardeFM/compare/v0.3.2...v0.3.3
[0.3.2]: https://github.com/notepid/vardeFM/compare/v0.3.1...v0.3.2
[0.3.1]: https://github.com/notepid/vardeFM/compare/v0.3.0...v0.3.1
[0.3.0]: https://github.com/notepid/vardeFM/compare/v0.2.1...v0.3.0
[0.2.1]: https://github.com/notepid/vardeFM/compare/v0.2.0...v0.2.1
[0.2.0]: https://github.com/notepid/vardeFM/compare/v0.1.0...v0.2.0
[0.1.0]: https://github.com/notepid/vardeFM/releases/tag/v0.1.0
