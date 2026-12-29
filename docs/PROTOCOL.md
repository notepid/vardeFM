# VardeFM Protocol Specification

**Status: draft v0.** Everything here may change until v1.0.

Contents: 1. Physical layer · 2. Bursts and error correction · 3. Link layer ·
4. Host interface (VARA-compatible TCP).

## 1. Physical layer

### 1.1 Common
- Real-valued audio, 48 000 samples/s.
- OFDM with a cyclic prefix. Carrier *k* (0-based) sits at FFT bin `first_bin + k`.
  The time signal is the real part of a Hermitian-symmetric IFFT, scaled by 1/√N.
- The TX applies a spectral tilt: carrier gain = `10^(tilt · log2(f_k / f_0) / 20)`.
- Each burst is scaled to the TX RMS of its speed level (table below; header-only bursts
  use level 0's), measured over the whole burst including the leader. Robust levels go
  out louder: they gain more from the extra deviation than they lose to clipping.
- Peaks are then limited to ±1.0 (full scale = peak deviation) by clip and filter:
  1. A 4th-order Butterworth low-pass at 1.15 × the top carrier frequency removes the
     sidelobes of the symbol edges.
  2. Twice: what clipping at ±1.0 would remove is low-passed forwards and backwards
     (zero phase) with the same filter and subtracted.
  3. A final clamp at ±1.0.

  Power above 1.3 × the top carrier stays more than 30 dB below the in-band power even
  at RMS 0.55 (plain clipping: about 21 dB).

| Parameter | narrow | wide |
|---|---|---|
| FFT size N | 1024 | 512 |
| Cyclic prefix | 128 (2.67 ms) | 64 (1.33 ms) |
| Carrier spacing | 46.875 Hz | 93.75 Hz |
| first_bin / carriers | 9 / 49 | 3 / 62 |
| Band | 421.9–2671.9 Hz | 281.3–6000 Hz |
| Pilot spacing | 6 | 6 |
| Pilots / data carriers | 9 / 40 | 12 / 50 |
| Symbol rate | 41.67 /s | 83.33 /s |
| TX tilt | 0 dB/oct | +3 dB/oct |
| TX RMS, levels 0–2 / 3–4 / 5–6 | 0.30 / 0.30 / 0.25 | 0.50 / 0.40 / 0.30 |
| TX low-pass | 3073 Hz | 6900 Hz |

### 1.2 Pseudo-random sequences
All known sequences come from xorshift32 (`x ^= x<<13; x ^= x>>17; x ^= x<<5`). Each
output bit is the most significant bit of the new state; bit 0 maps to +1, bit 1 to −1.

| Use | Seed |
|---|---|
| Pilot table (32 symbols × pilots, row by row) | 0x5EED0001 |
| Preamble A | 0x5EED00A1 |
| Preamble B | 0x5EED00B2 |
| Leader (I then Q per carrier) | 0x5EED00C3 |

### 1.3 Frame
```
[leader × n][preamble A][preamble B][data 0] … [data nsym-1]
```
- **Leader:** `ceil(txdelay / symbol duration)` symbols of pseudo-random QPSK on every
  carrier. It covers the radio's key-up time and is not used by the receiver.
- **Preamble A:** BPSK × √2 on carriers whose FFT bin is even, zero elsewhere. One value
  is drawn per carrier, odd-bin carriers included, so the sequence stays aligned. The time
  signal repeats every N/2 samples, for Schmidl-Cox detection.
- **Preamble B:** BPSK on every carrier. Used for exact timing and the channel estimate.
- **Data symbols:** pilots on carriers where `k mod pilot_spacing == 0` and on the last
  carrier. The pilot value is `table[sym mod 32][pilot index]`. Data fills the remaining
  carriers in ascending order.

### 1.4 Constellations
Gray-coded, unit average power. BPSK uses the I axis only. For square QAM, the first half
of each symbol's bits selects the I level and the second half the Q level, MSB first. The
Gray word *g* maps to level index *i* = gray⁻¹(*g*), amplitude `(2i − (L−1)) · scale`.
So BPSK maps bit 0 to −1 and bit 1 to +1.

### 1.5 Receiver (informative)
The reference receiver:
1. High-passes the audio (8th order, 420 Hz narrow, 340 Hz wide) to keep CTCSS tones out,
   low-passes it too in wide mode (2500 Hz), and runs a Schmidl-Cox autocorrelation.
2. Confirms the frame by cross-correlating the high-passed audio with preamble B, filtered
   the same way.

   Steps 1 and 2 are the default detector. With `--detector mf` the receiver instead
   cross-correlates the high-passed audio of step 1 with the known waveform of preambles
   A and B, filtered the same way (a matched filter, normalized by the audio's energy),
   and takes the largest value within one symbol of the first that exceeds 0.4. Nothing
   on the air changes.
3. Places the FFT window mid cyclic prefix, which absorbs clock drift of ±ncp/2 samples
   over the frame.
4. Estimates the channel from preamble B and the pilots of the header symbols, as a
   low-order polynomial fit across carriers after removing the timing slope (found by a
   coherent search over all of them), and decodes the header with it. Once the header
   has decoded, it demodulates the frame again with the header symbols (now known)
   averaged into the channel estimate, each weighted by the inverse of its noise: the
   header decodes through a click on one of its symbols, and that symbol must not
   corrupt the estimate.
5. Tracks it with pilots averaged over ±4 symbols and interpolated in magnitude and phase.
6. Estimates the noise per carrier and, from the pilots, a noise scale per symbol, so
   that a symbol hit by an FM click or a squelch pop gets low-confidence LLRs.
7. At 16QAM and 64QAM, when some codewords of a burst decode and others fail, decodes
   the failed ones again: the interleaver puts bits of several codewords on one axis of a
   point, so the coded bits of the decoded codewords leave fewer possible points for the
   failed ones' bits, and those are demapped again against only those points. It repeats
   while a pass rescues a codeword, in at most three passes over the burst. Near a level's
   single-pass threshold this decodes about a seventh to nine tenths of the codewords the
   first pass lost (#22). Peers without it interoperate: nothing on the air changes.

Because the window never moves, a frame should stay shorter than
`ncp / 2 / (clock error)`. At 100 ppm that is 13 s (narrow) or 6.7 s (wide).

## 2. Bursts and error correction

### 2.1 Burst layout
One transmission is one burst, sent as one OFDM frame (section 1.3):
```
[leader][preamble A][preamble B][header: 400 coded bits, BPSK][payload: ncw × 2400 coded bits]
```
The header fills 10 symbols in narrow mode (40 data carriers) and 8 in wide mode (50).
The payload uses the header's speed level for every codeword. A burst carries at most
24 codewords and at most 4.0 s of payload, so clock drift stays inside the cyclic prefix
(section 1.5).

### 2.2 Speed levels
Every payload codeword is 2400 bits. *k* is the LDPC information length; each codeword
carries `k/8 − 4` data bytes followed by a big-endian CRC-32.

| Level | Modulation | Code rate | k | Bytes/codeword | Net rate narrow | Net rate wide |
|---|---|---|---|---|---|---|
| 0 | BPSK | 1/2 | 1200 | 146 | 0.7 kbit/s | 1.9 kbit/s |
| 1 | QPSK | 1/2 | 1200 | 146 | 1.5 kbit/s | 3.8 kbit/s |
| 2 | QPSK | 3/4 | 1800 | 221 | 2.2 kbit/s | 5.8 kbit/s |
| 3 | 16QAM | 1/2 | 1200 | 146 | 2.9 kbit/s | 7.6 kbit/s |
| 4 | 16QAM | 3/4 | 1800 | 221 | 4.5 kbit/s | 11.5 kbit/s |
| 5 | 64QAM | 2/3 | 1600 | 196 | 5.9 kbit/s | 14.9 kbit/s |
| 6 | 64QAM | 5/6 | 2000 | 246 | 7.4 kbit/s | 18.7 kbit/s |

Net rate = data bytes of a full burst ÷ its airtime (leader, preambles and header
included), before link-layer overhead. For each mode and level, the carrier-to-noise
ratio in the FM channel simulator at which 10 % of codewords fail, decoded from the
known burst position with the header taken as known, is recorded in
`crates/vardefm-modem/perf/levels.toml` and checked by the `level_gate` test, both
with the first decoding pass only: the receiver's later passes (section 1.5, step 7)
lower the error rate further near these points. That file
is the reference; roughly, it runs from 3 dB (level 0) to 16 dB (level 6) in narrow
mode and from 5 dB to 24 dB in wide mode. Error-free decoding begins about half a dB
higher at the low levels and about 1 dB higher at levels 5 and 6. These are payload
figures. The header, decoded before anything else is known (§1.5), is recorded
separately in the same file, once per drive level, since a burst goes out at its level's
TX RMS (§1.1), header included. The header's fields vary from burst to burst, and with
them how much of it is clipped, so its points are averaged over random field values.
That one point per drive covers every level and burst length at that drive is an
estimate, not a measured header error rate: on the noiseless transmitted header, the
useful level less the clipping distortion, counted as noise at a 3 dB reference SNR,
agrees within 0.1 dB (`header_level_depends_only_on_drive`). At level 0's drive the
header reaches 10 % header errors at about 2.0 dB (narrow) and 4.1 dB (wide), about
1 dB below level 0's point, so the payload, not the header, limits a burst; its error
rate falls more slowly than the payload's, and near level 0's point a few in a thousand
headers still fail. At the lower drives of the high levels it needs up to about 0.5 dB
(narrow) and 1.7 dB (wide) more, still far below those levels' own points. Detection is
not part of either. Below about 8 dB (narrow) and 11 dB (wide) some level 1 bursts are
not detected at all.

### 2.3 Header (96 bits before coding)
80 bits of fields, MSB first, then a CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over
the 10 field bytes.

| Bits | Field |
|---|---|
| 3 | kind: 0 ConnectReq, 1 ConnectAck, 2 Data, 3 Disc, 4 DiscAck; 5–7 reserved. A receiver holds the channel busy for a burst of a reserved kind whose CRC and fields are good, from its header for as long as `level` and `ncw` say it runs (at most the longest burst at that level, section 2.1), and otherwise ignores it: nothing in it is decoded, but the search for bursts goes on, so a burst of a known kind that starts inside it is received, and the channel stays busy until the later of the two ends. The receiver's own transmission ends the hold. A new kind must keep the meaning and ranges of `level`, `ncw` and `req_level`. |
| 8 | session id (random, chosen by the caller) |
| 3 | payload speed level |
| 5 | ncw: payload codewords (0–24) |
| 3 | req_level: level the sender asks the peer to use next |
| 3 | burst_id: sender's burst counter, mod 8 |
| 3 | ack_burst: burst_id of the peer burst being acknowledged |
| 24 | ack_offset: next byte offset expected from the peer, mod 2²⁴ |
| 24 | bitmap: bit *i* (LSB = codeword 0) set if codeword *i* of burst `ack_burst` decoded |
| 4 | flags: bit 0 = POLL (the peer must answer); bit 1 = UP (sent by the called station, routed sessions only); bits 2–3 = route field: 0 on a direct session, else 1 + digipeater repeats so far (section 3.4) |

### 2.4 LDPC codes
Systematic IRA codes: `H = [Hu | Hp]`, where `Hp` is a staircase (check *i* holds parity
bits *i* and *i−1*). Encoding is a running XOR: `p_i = p_{i−1} ⊕ (Hu row i · u)`. The
codeword is the information bits followed by the parity bits. `Hu` is built by
progressive edge growth (PEG) from `(n, k, seed)` (`Ldpc::new` in
crates/vardefm-fec/src/ldpc.rs). The construction is normative: both ends must build
identical graphs.
1. **Degrees.** `m = n − k`. Of the *k* information bits, the last
   `h = min(⌊(4k + 5m)/20⌋, ⌊k/2⌋)` have degree 8 and the first `k − h` have degree
   `max(3, ⌈3m/2k⌉)`. Both degrees are capped at *m*.
2. **Starting graph.** The Tanner graph starts with the staircase edges only: parity
   bit *p* is in checks *p* and *p+1*, and the last parity bit (*m−1*) only in check
   *m−1*. A check's degree counts all its edges, parity edges included, so check 0
   starts at degree 1 and every other check at degree 2.
3. **Edge growth.** Let `rng` be xorshift32 (section 1.2) seeded with `seed`. For
   *j* = 0, 1, …, *k−1* in turn, add the *d_j* edges of information bit *j* one at a time.
   For each edge:
   - Compute the distance (number of edges) from bit *j* to every check in the
     current graph. The current graph holds the staircase, every edge added so far
     and the earlier edges of bit *j* itself.
   - If some checks cannot be reached from bit *j*, the candidates are those checks.
     This always applies to a bit's first edge, when all *m* checks are candidates.
     Otherwise the candidates are the checks at the greatest distance.
   - Keep the candidates with the lowest current degree, in ascending check order.
     Connect bit *j* to the one at index `rng.next() mod (number kept)`. Draw exactly
     one `next()` per edge, also when only one candidate is kept, and add 1 to the
     chosen check's degree.

| Code | n | k | Degree-8 bits | Other bits | Seed |
|---|---|---|---|---|---|
| Header | 400 | 96 | 48 | 48 × degree 5 | 0x1D9C1000 |
| Payload | 2400 | 1200 | 540 | 660 × degree 3 | 0x1D9C04B0 |
| Payload | 2400 | 1600 | 520 | 1080 × degree 3 | 0x1D9C0640 |
| Payload | 2400 | 1800 | 510 | 1290 × degree 3 | 0x1D9C0708 |
| Payload | 2400 | 2000 | 500 | 1500 × degree 3 | 0x1D9C07D0 |

Payload seeds are 0x1D9C0000 + *k*. A hash of each of these graphs is pinned by the
`construction_is_stable` test in ldpc.rs.

Informative: none of the graphs has a 4-cycle. The header and rate-1/2 graphs have
girth 8; the denser high-rate graphs have girth 6. Check degrees differ by at most 2
within a code. The reference decoder is layered offset min-sum: every
check-to-variable magnitude is `max(0, min − 0.5)`, with no scaling, for at most 50
iterations, and input LLRs are clamped to ±40. The Eb/N0 at which each code reaches 1 %
frame error rate with it on BPSK/AWGN is recorded in `crates/vardefm-fec/perf/ldpc.toml`
and checked by the `fer_gate` test. That file is the reference; roughly, the points are
1.5 dB (rate 1/2), 2.1 dB (2/3), 2.6 dB (3/4), 3.3 dB (5/6) and 2.2 dB (header).

### 2.5 Scrambling and interleaving
- Information bits are XORed with xorshift32 bits before encoding. The seed is
  0x5C4AFFFF for the header and 0x5C4A0000 + codeword index for the payload.
- Coded bits are permuted by Fisher-Yates over the whole header (seed 0x17E40002) or the
  whole payload of the burst (all codewords together, seed 0x17E40001). Coded bit *j*
  goes to slot `perm[j]`. Slots fill OFDM symbols in order, carrier by carrier, with
  each carrier's constellation bits together.

## 3. Link layer

### 3.1 Sessions
- **Connect:** the caller sends `ConnectReq` (level 0, one codeword) with payload
  `"VFM1" | len | source call | len | destination call`, zero padded, and a random
  non-zero session id. The caller avoids ids it has heard in any burst in the last 10
  minutes, or three keepalive intervals if that is longer (any id if it has heard all of
  them), so it does not share an id with a session it can hear. This is local policy:
  peers need nothing for it. A session it cannot hear may still share its id. Through digipeaters the payload is
  `"VFM2" | len | source | len | destination | count | (len | digipeater) × count`
  (section 3.4). A station that has `LISTEN ON` and the destination among its
  `MYCALL`s answers `ConnectAck` with the same payload and session id. The caller retries
  5 times, then gives up and reports DISCONNECTED (about 17 s in narrow mode, 11 s in
  wide).
- **Answer:** the caller connects only on a `ConnectAck` with its session id whose payload
  names its request: source, destination and digipeaters. Other bursts carry no call
  signs, and one with its session id may belong to another session that uses the same id
  despite the avoidance above: one the caller had not heard yet when it picked the id.
  A called station that has heard no burst of the session from the caller since its
  `ConnectAck` resends the `ConnectAck` instead of Data when a burst goes unanswered, for
  as long as the caller could still be retrying its `ConnectReq` (`connect_attempts` ×
  (connect burst + wait + relay time through the digipeaters + 0.5 s jitter + longest
  burst + 0.6 s)): the last two cover a burst of its own that holds the caller's retry
  back while the channel is busy, rechecked every 0.3 s. It also answers a repeated
  `ConnectReq` with its `ConnectAck`, but only one that names its caller, itself and its
  path: another is a different caller's that happens to use the same session id.
- **Mixed versions:** a 0.3.0 to 0.3.2 station as the caller connects on the called
  station's first Data burst too. As the called station it does not resend its `ConnectAck`
  unprompted, so a caller of this version that missed it recovers only if a later
  `ConnectReq` gets through, and gives up more often on a lossy channel.
- **Turns:** the called station may send first right after `ConnectAck`; the caller
  waits one response period for it.
- Bursts with a different session id are ignored, except the bursts of a session that
  has ended (section 3.3).

### 3.2 Data transfer
- Each direction is a byte stream numbered by offset. A payload codeword carries one
  segment: `offset mod 2²⁴ (3 bytes) | length (1 byte) | data | zero padding`.
- **Acknowledgements:** every burst carries `ack_offset` and the bitmap for the peer's
  last burst. The sender drops acknowledged bytes and resends the rest, re-split to fit
  the current level. Data is delivered to the host in order, exactly once. A receiver
  must keep every byte of a codeword whose bitmap bit it sets: a resend may start at the
  offset of a segment it already holds ahead of a gap, and carry more bytes.
- **Turn-taking:** a station that receives a burst with data, or with POLL, answers after
  0.2 s. The answer holds acks plus any data of its own. If neither side has data, the
  link goes quiet. Either station may then start a burst once the channel has been clear
  for a short random time.
- **Rate adaptation:** `req_level` is the highest level whose SNR threshold plus 1 dB is
  at or below the predicted SNR at that level. The SNR is measured on a burst sent at the
  burst's own level. Another level's SNR is predicted from the drive difference and each
  level's SNR ceiling (the clipping floor of its drive, measured in the simulator):
  `1/snr = 1/(channel · drive²) + 1/ceiling`. Thresholds (estimated SNR on a burst at that
  level, levels 0–6): −2, 1.5, 4.5, 7, 11, 15, 18 dB (level 0's is never used). After a
  failed codeword the request drops at least one level below the burst's level. Each
  unanswered burst lowers our own level by one. The called station starts at the level
  it measured on the connect request.
- **Retries:** an unanswered burst is resent after 1.2 s (plus a random back-off of
  0–0.4 s, and longer while the channel is busy). A retry not yet sent gives way when the
  channel turns busy: that is most likely the peer's own retry, which is answered instead.
  After 8 consecutive failures the link is lost.
- **Retry slots (direct sessions):** a station that keys up is heard as a busy channel
  only after its leader has started and the other station's busy detector has reacted,
  about 0.5–0.6 s with a handheld. Two stations that decide to send within that time of
  each other cannot give way: both bursts are lost, and with equal waits every retry
  would be too. So a `Data` retry waits whole slots on top of the wait above. A slot is
  0.7 s, or the station's own `txdelay` + 0.4 s if that is longer. A station cannot
  know its peer's `txdelay` and takes it to be like its own: against a peer with a
  longer leader than that, the slots part the two less well.
  - The called station waits 3 slots (2.1 s) longer than the caller before every
    `Data` retry. When both ends started together, the caller's retry is on the air by
    then, and the called station answers it instead of sending its own. This orders
    the two ends only when both are at the same retry. An end counts its retries from
    the last burst it decoded, so after a lost answer the caller can be at its third or
    a later retry while the called station is at its first, and the caller's random
    slots can then fall on the called station's 3 (one draw in 4, later one in 8). Both
    draw again for the next retry.
  - From the second retry on, both ends also wait a random whole number of slots: 0–1
    before the second retry, 0–3 before the third, 0–7 before each later one. This
    parts stations the roles do not: two callers of different sessions on one channel,
    or a peer without these rules. The random 0–0.4 s of the wait above is kept, so two
    retries one slot apart start 0.3–1.1 s apart, and for 28 % of the draws closer than
    the 0.6 s it can take to hear each other. It is kept because it parts stations that
    drew the same slot and hear each other sooner: without it the simulation below is
    slower for those (two sessions with busy heard after 0.1 s: 21 s instead of 16 s).
  - A retry that gave way to a busy channel, with nothing decoded from the peer since,
    goes out once the channel is clear, after one slot (an answer to the burst that
    just ended starts 0.2 s after it and is not heard at once) plus the slots of the
    next retry. If the channel is busy again when those are over, the retry gives way
    again. The slots are the station's own choice, so the time it spends in them on a
    clear channel does not count towards the busy timeout; the time the channel is
    busy during them does.
  - Not for a resent `ConnectAck`, nor for a burst sent while the `ConnectAck` is
    still being resent (the caller repeats its request on its own timer, and a late
    `ConnectAck` leaves the session half open), nor for `Disc`. Sessions through
    digipeaters keep the waits of section 3.4.
  - Two `Disc`s that start together (both hosts disconnect or abort at the same
    moment) are therefore parted only by the random 0–0.4 s. Where a station is heard
    later than that, a DISCONNECT's `Disc`s can collide on all 4 tries, and no
    `DiscAck` is sent; each end then closes on its own, after its last `Disc`. An ABORT
    sends at most two `Disc`s, and the station has closed already, so a collision costs nothing.
  - The slots also lengthen the time until a dead link is given up: the 8 retries take
    up to 27 s longer from the caller (14 s on average) and 17 s more than that from
    the called station, and longer still with a `txdelay` above 0.3 s. VardeFM has no
    timer above the link that this runs into; a host program with its own timeout for
    a silent session may need it raised.
  - **Mixed versions:** this is timing only, so every version works with every other.
    Up to 0.3.3 both ends wait the same time. If only the called station has the
    slots, the session recovers as two new stations do. If only the caller has them,
    the first retry can collide again, and from the second retry on the caller's random
    slots part the two only when it draws one or more: in the simulation below the
    data takes about twice as long (20.7 s, worst 38.8 s) and no session was lost, 2
    of 200 at 25 % burst loss. Two sessions on one channel are safe only when the
    stations that start together have the slots. With old called stations 48 of 200
    lost a session when A, B and C sent (3 when A and C did, 20 when B and C did); with
    old callers, 184 and 162 of 200 when both callers sent, as nothing parts two old
    callers, and none when B and C did.
  - In the link simulation, with busy heard 0.6 s after key-up and both ends of a quiet
    session given 2 kB at the same instant, 141 of 200 sessions were lost before, none
    with the slots, and all data is through 10 s later.
    With a second session on the channel starting at the same instant, 199 or 200 of
    200 lost a session before, none with the slots, though the data then takes 14 to
    34 s on average. With no collision, a 2 kB transfer at 25 % burst loss takes 4.2 s
    as before from the caller, and 4.8 s instead of 4.2 s from the called station.
- **Keepalive:** a quiet link is probed with a POLL burst after 30 s (caller) or 45 s
  (called station).

### 3.3 Disconnect
- **Graceful:** once all of its data is acknowledged, the closing station sends `Disc`;
  the peer answers `DiscAck`. Both report DISCONNECTED. `Disc` is retried up to 4 times;
  a station that already closed still answers a repeated `Disc` (rule 2 below).
- **ABORT** ends the session at once. The station throws away all queued and
  unacknowledged data, reports DISCONNECTED, and is free for a new call, incoming or
  outgoing. Its `Disc` follows (rule 1 below). Peer data received after the ABORT is
  neither delivered nor acknowledged: the `Disc`'s ack offset covers only what reached
  the host before the ABORT, and its bitmap is empty.
- **Ended sessions.** A station remembers each session that ended, however it ended:
  ABORT, DISCONNECT, the peer's `Disc`, a lost link, or the busy timeout. It also
  remembers a connect attempt that ABORT, DISCONNECT or the busy timeout ended after a
  `ConnectReq` went out, but not one that ran out of tries. Whatever the station is
  doing meanwhile, it follows these rules for each:
  1. **A `Disc` of its own, sent twice at most,** for a session that an ABORT or the busy
     timeout ended. An ended connect attempt sends none unless a `ConnectAck` comes
     (rule 2). The first `Disc` goes once the channel is clear and rule 4 allows it: after
     our own burst on the air at the ABORT has ended and any wait for the peer's answer has
     run out (1.2 s direct, longer through digipeaters). If no burst of the session is
     heard after it, the second goes after the answer wait of a burst (1.2 s direct, about
     7 s through one digipeater and 13 s through two in narrow mode). A quiet peer that
     missed the only `Disc` would stay in the session until its next keepalive, and ignore
     a new call from our station meanwhile. The wait allows for the peer's longest burst:
     through digipeaters the peer may be sending one that we cannot hear, and it must not
     take both `Disc`s. A called station on a direct session waits 2.3 s instead, until it
     would hear the caller's retry: if their bursts met, that retry would meet the second
     `Disc`. An answer `Disc` (rule 2) takes the place of both. Each gives way to a busy
     channel, and is dropped once a busy channel has held it back for the busy timeout, or
     when the session is forgotten at the horizon (rule 3), if that is sooner.

     An ABORT after a DISCONNECT's `Disc` sends one, not two: the DISCONNECT's counts as
     the first. An ABORT sends none if a called station's `ConnectAck` has not gone out
     (the caller has never heard it), nor if the called station's answer to a retry of the
     caller's `ConnectReq` is due: the caller is still connecting, and ignores a `Disc`.
     The busy timeout always leads to two, as the carrier may have kept a DISCONNECT's
     `Disc` from the peer.
  2. **Late bursts are answered,** in the station's answer slot, busy channel or not. A
     `Disc` gets a `DiscAck`. Anything else but a connect burst or a `DiscAck` gets a
     `Disc`. A second `Disc` follows on the terms of rule 1, but after a shorter wait that
     covers only a `DiscAck` (1.2 s direct, about 3 s and 5 s through one and two
     digipeaters), in two cases. If the burst asked for no answer (an acknowledgement
     without data), the peer does not send it again when the `Disc` is lost. On a session
     through digipeaters, the peer's retry comes so late that it would meet our next call.
     The wait is short because the peer's burst has just ended: a `Disc` after the answer
     wait of a burst would meet the peer's retry. In the remaining case, a direct peer's
     burst that asked for an answer, the retry itself gets the next `Disc`. A `ConnectAck`
     over the session's route means that the called station answered a connect attempt we
     have given up (#86). It may send its first burst right after it, and a `Disc` in the
     slot would collide with that burst. So the station waits as a caller does after
     `ConnectAck` (1.2 s direct, longer through digipeaters). If a burst comes, it is
     answered in its slot. If none does, a `Disc` of the station's own goes, on the terms
     of rule 1. A first burst that starts just as that wait ends can still collide with
     this `Disc`, mostly through digipeaters, where the station may not hear it start. The
     called station then learns of the end from the second `Disc` (rule 1), or at its next
     retry.
     Except: a call aborted before our `ConnectAck` went out answers nothing, and is only
     refused (rule 5); after a DISCONNECT the peer answered, only a `Disc` of the peer
     that crossed ours is answered, as the peer has closed.
  3. **The answers stop** at the first of: the peer's `DiscAck`; our `DiscAck` to the
     peer's `Disc`, after which only a repeat of that `Disc` is answered; a
     `ConnectReq` or `ConnectAck` on the session id with other call signs or another
     path (a new session may have started there; the refusal of rule 5 and the wait of
     rule 4 stay);
     a new call from the session's caller; the peer's link-lost horizon, after which the
     peer has given up.
  4. **No keying into the answer.** After any `Disc` the station sends, it starts no burst
     of its own (a `ConnectReq`, data, a keepalive, a retry or another `Disc` of its own)
     during that `Disc`'s answer wait over its session's route: the wait of rule 1 after a
     `Disc` of its own, and the shorter one of rule 2 after an answer that a second `Disc`
     follows. After any other answer it waits until it would hear a direct peer's first
     retry (2.3 s, or 4.4 s if the peer is the called station), so that a `ConnectReq`
     does not meet it. The peer's `DiscAck` ends the wait. Nor does it while an answer is
     due, while a `Disc` of its own is still to go, or, after an ABORT, until the burst on
     the air at the ABORT has ended and its answer wait has run out. That is the time an
     answer can take, also for a called station on a routed session, whose retries wait
     longer. The same holds for the last `ConnectReq` of an ended connect attempt. Each
     ended session keeps its own wait, so a later end does not shorten it. Answers, to an
     ended session or the live session's peer, still go in their slot.
  5. **An aborted call stays refused.** A called station ignores the caller's retries
     of the aborted call (same caller, call sign, route and session id, within the
     caller's call window): it neither takes them as a new call nor answers them. Any
     other call connects, including a new call from the same caller with a new id.

  A peer that missed our `Disc`s and is still sending hears one after its next burst. A
  quiet one that missed both hears one at its next keepalive (by default 30 s after it
  last heard us, 45 s on the called side). Until then it is still in the session, and
  ignores a new call from our station: a CONNECT to it right after an ABORT can then use up
  its tries and fail.

  Two ends leave a called station connected with no `Disc` to tell it. If its only
  `ConnectAck` to a call that ABORT ended is lost, the caller does not know that it
  answered, and sends nothing: a `Disc` after every aborted call would cost air time, and
  delay the next call, also when nobody was there. And a connect attempt that ran out of
  tries is not remembered, even if the called station had answered and its `ConnectAck`s
  were lost. In the first case the called station's next burst, at the latest its
  keepalive, gets a `Disc`, unless the digipeaters missed the `ConnectAck` too and do not
  repeat that burst. Then, and in the second case, it stays connected until its link-lost
  timeout.

  Because the `Disc` and the answers follow DISCONNECTED, the
  radio can key after DISCONNECTED until the answers stop (rule 3). By default that is
  up to about 150 s after the end direct, and longer through digipeaters; each burst of
  a peer that keeps sending extends it. The radio can key during a later session too,
  and after the command-port client has disconnected. The on-air format is unchanged,
  and an older peer closes on the `Disc` as before.
- **CONNECT right after ABORT** starts at once. Its first `ConnectReq` waits while a
  `Disc` of the aborted session is still to go (the second too, if the first gets no
  answer), and during each `Disc`'s answer wait (rule 4), which the peer's `DiscAck` ends
  early. After an ABORT while connecting, a late `ConnectAck` adds the wait for the called
  station's first burst (rule 2). A peer that cannot hear us and keeps sending lengthens
  this: each of its bursts gets a `Disc` and a new answer wait, until it gives up (its
  link-lost timeout). The busy timeout does not drop the `CONNECT` meanwhile, as the
  channel is clear between the peer's bursts. A busy channel does: a carrier that holds
  the first `ConnectReq` back for the busy timeout fails the `CONNECT` (DISCONNECTED), as
  for any call.

**How VardeFM applies the rules for ended sessions.** A peer needs none of this; it is
how this implementation chooses within the rules above.

- **Which bursts are the session's.** A burst counts as an ended session's by its
  session id and, as it arrives after every digipeater, the session's hop count and
  direction. Only a `ConnectReq` or `ConnectAck` carries call signs, so other bursts
  are not checked by name. A session the station never heard start, on the same id,
  hop count and direction, is therefore taken for the ended one while the answers
  last: the first of its bursts that the station decodes gets a `Disc`, which ends it.
  A connect burst on the id whose call signs cannot be read does not stop the answers. It
  is most likely the session's own: a copy of its `ConnectAck` heard before the last
  digipeater repeated it, or a repeat of our own connect burst. If it did start another
  session on the id, with the same hop count and direction, our `Disc` can end that one.
  The station picks none of its ended sessions' ids for a new call of its own for
  10 minutes or more (section 3.1), well past any horizon.
- **The horizon** is how long a peer that missed our `Disc` can stay in the session:
  its keepalive interval (half as long again for a called peer), then `max_retries` + 2
  periods of the longest burst, its retry wait and its backoff (`max_retries` + 1
  before it declares the link lost, and one as a margin). On a direct route it adds
  the most retry slots (section 3.2) that its `max_retries` retries can wait. By
  default, direct, that is about 149 s from the end for a called peer and 117 s for a
  calling one. Each answered burst extends it to that many periods, and slots, after
  the burst, for `max_retries` + 2 bursts at most, so a station taken for the peer
  cannot keep the answers going. A refused call is remembered for its call window, if
  that is longer.
- **What the horizon assumes.** The peer uses our settings, and the channel is mostly
  clear. A peer with a longer keepalive or more retries, or one whose bursts a carrier
  holds back, can outlast the horizon. That peer then learns of the end only at its
  own link-lost timeout.
- **A busy channel and our own `Disc`.** The busy timeout that drops it is
  `busy_timeout_s`, raised to the route's floor; the floor if `busy_timeout_s` is
  infinite. Time held back by rule 4 on a clear channel does not count toward the busy
  timeout of a live session or `CONNECT`: only a busy channel does.
- **After a lost link** the station sends no `Disc` of its own: the peer has not
  answered `max_retries` + 1 bursts, and an active peer gets an answer `Disc` anyway.
- **Up to 4 ended sessions** are remembered at once. A fifth evicts the oldest, with
  any answer or `Disc` still due to it, and the refusal of rule 5. Its answer wait
  (rule 4) still runs.

No encryption is used, and there is no compression yet.

### 3.4 Digipeating
A session may run through up to two digipeaters, named in order from the caller
(`CONNECT … VIA`). A digipeater repeats whole bursts; the ARQ, acknowledgements and rate
adaptation stay end to end between the two stations. This is VardeFM's own scheme and is
not on-air compatible with VARA FM digipeaters.

- **Path:** [caller, D1, …, Dn, called station], n = 1–2. The ConnectReq and ConnectAck
  carry it in their `VFM2` payload. A station that predates digipeating ignores `VFM2`, so
  it never answers a routed request it hears directly.
- **Flags:** every burst of a routed session, from either end and of every kind, carries
  UP (0 from the caller, 1 from the called station) and the route field: 1 as an end
  station sends it, plus one for each digipeater repeat, so 1–3. Its *hop* below is the
  route field minus one, the number of repeats so far. Direct sessions leave UP and the
  route field zero, as every version sends them, and ignore a burst that has any of them
  set: it is a routed session's burst heard directly, or a digipeater's copy. The field's
  two bits are what limit a path to two digipeaters.
- **Repeating:** a digipeater never repeats a burst with route field 0, and such a burst
  does not change what it knows: a direct session cannot be mistaken for a routed one.
  It learns a session from a routed ConnectReq or ConnectAck that names one of its call
  signs, and keeps it by session id until 10 minutes pass without a burst it repeats.
  Once it has repeated a DiscAck the session is over: it repeats only a resent Disc or
  DiscAck, forgets the session 60 s after the last of them, and takes a connect burst
  under that id as a new session. Until it has repeated the called station's answer
  (a ConnectAck or a burst with UP = 1) it keeps the session only 90 s, renewed by each
  request, and repeats nothing else from the caller's side, so an unanswered request does
  not linger or repeat the bursts of another routed session that reuses the id and whose
  connect bursts it did not decode. A routed ConnectReq or ConnectAck that does not name
  it (through other digipeaters) means the session id is in use by another session: it
  forgets any session it had under that id. The digipeater at position *i* (1 = next to
  the caller) repeats a burst with UP = 0 and hop *i* − 1, or with UP = 1 and hop
  *n* − *i*.
  It sends the burst again 0.2 s after it ends, at the same level, with the route field
  plus one and every other field unchanged, whether or not the channel is busy. A
  digipeater with a session of its own sends repeats first, and starts no burst of its
  own while a repeat is waiting for its 0.2 s. A path
  may name one station more than once (the same call twice, or two calls of one
  station). It never hears its own repeat, so when it holds the next positions in a row
  it passes them all in one repeat, adding one to the route field for each.
- **Failed codewords:** a codeword the digipeater could not decode goes out as a *void*
  segment: segment length byte 0xFF (a real segment holds at most 242 bytes), the rest
  zero. The receiving station treats a void like a codeword that failed: its bitmap bit
  stays clear, it counts as a failure for rate adaptation, and the sender resends the
  data. A ConnectReq or ConnectAck whose codeword failed is not repeated.
- **Accepting:** an endpoint of a routed session accepts only bursts from the other end
  (UP set if we are the caller, clear if we are the called station) with hop *n* (route
  field *n* + 1). Copies heard directly or part way along the path, repeats of our own
  bursts and direct bursts (route field 0) are ignored. The called station accepts a
  routed (`VFM2`) ConnectReq only with UP = 0 and hop *n*, and a direct (`VFM1`) one only
  with UP = 0 and route field 0.
- **After ConnectAck:** the called station may send first, but on a routed session only
  after `n · (connect burst + 0.2 s + hop margin)`, the time the digipeaters take to
  repeat its ConnectAck. Sooner, its burst would collide with those repeats.
- **Timing:** the far end's answer comes back after every digipeater has repeated our
  burst and then the answer, and the stations at the ends may hear none of the middle
  repeats. A station therefore waits
  `1.2 s + n · (our burst + longest possible burst + 2 · 0.2 s + hop margin)` before it
  resends. The hop margin (default 0.5 s, `--hop-margin`, at most 10 s) covers a
  digipeater's decoding time and the delay before its transmitter is up. An answer passes
  each digipeater twice, so it has to be about twice a digipeater's extra delay, and both
  ends need the same value. It does not cover a VOX hang: the neighbours still answer
  0.2 s after a repeat ends. The wait is about 11 s and 20.5 s for 1 and 2
  digipeaters in narrow mode after a full burst (10 and 19 s wide). Connect
  retries are spaced the same way with the connect bursts' own length. Retries are spread
  by a random 0–0.4 s times (1 + 2n), and give way while the channel is busy: that is
  most likely the other end's burst (its own retry, or coming through a digipeater),
  which is then answered instead.
- **Called station waits longer:** the two ends do not hear each other, so if both start
  a burst at about the same time, both can be lost at a digipeater, and with equal timers
  every retry would meet there again. So before resending a burst it started itself (not
  an answer to the caller), and before every further retry, the called station waits
  until the caller's longest retry period has passed since the start of its own burst
  (`longest burst + the wait above after it + 0.4 s · (1 + 2n)`), plus
  `n · (longest burst + 0.2 s + hop margin)`, the time the caller's retry takes to reach
  it. After each such collision its next burst therefore starts at least that much later,
  relative to the caller's, than the last one did, so within a few retries it hears the
  caller's retry and answers it. The wait is about 21 s and 36.5 s for 1 and 2
  digipeaters in narrow mode after a short burst (17 and 32.5 s after a full burst;
  16–34 s wide). The caller's waits and `Disc` retries are unchanged
  (a digipeater forgets the session 60 s after the DiscAck), and direct sessions have
  the retry slots of section 3.2 instead. A quiet routed link is probed
  after the larger of the usual keepalive and twice the called station's longest wait.
- **Limits:** `req_level` is measured on the last hop only. A weak first hop still lowers
  the level through failed (void) codewords, but the level can settle above what that hop
  supports best. Each digipeater adds a full copy of every burst to the channel, so with
  *n* digipeaters on one frequency the throughput falls to about 1/(*n* + 1). Session ids
  are 8 bits: two routed sessions through one digipeater with the same id would confuse
  it (a direct session with the same id cannot). A digipeater's own session shares the
  channel with the sessions it repeats, and its peer usually cannot hear the stations on
  the other side, nor they the peer, so their bursts collide at the digipeater. Right
  after a repeat the digipeater may also start a burst of its own over the answer, which
  it cannot hear yet. Both sessions then retry a lot.

## 4. Host interface

VardeFM offers VARA's TCP interface. The command port (default 8300) carries ASCII lines
ending in CR; LF is also accepted as a terminator. The data port (command port + 1)
carries raw bytes. Each port takes one client; a new connection replaces the old one.
Verified against EA5HVK's "VARA Protocol Native TNC Commands" (February 2022) and Pat's
VARA driver (github.com/n8jja/Pat-Vara).

### 4.1 Host → modem
Each command gets `OK`, or `WRONG` if it is invalid.

| Command | Behaviour |
|---|---|
| `MYCALL c1 [c2 … c5]` | Up to 5 call signs: 3–7 characters A–Z/0–9, optional SSID −1…−15, −T or −R. |
| `LISTEN ON` / `LISTEN OFF` | Accept incoming connections or not. |
| `CONNECT <mycall> <target> [VIA <d1> [<d2>]]` | `WRONG` if a session is already active. Right after `ABORT` it starts at once; its first `ConnectReq` follows the aborted session's `Disc` (section 3.3). `VIA` (any case) routes the session through up to two digipeaters, in order from us (section 3.4). |
| `DISCONNECT` | Graceful: closes once everything queued is acknowledged. |
| `ABORT` | Immediate close: DISCONNECTED at once. The `Disc`, and answers to the session's late bursts, follow (section 3.3). |
| `VERSION` | `OK`, then `VERSION VardeFM <version>`. |
| `PUBLIC ON/OFF`, `COMPRESSION OFF/TEXT/FILES`, `CHAT ON/OFF`, `CWID ON/OFF`, `BW500/BW2300/BW2750`, `WINLINK SESSION`, `P2P SESSION` | Accepted (`OK`), no effect. |

### 4.2 Modem → host
| Line | When |
|---|---|
| `CONNECTED <source> <destination> NARROW` (or `WIDE`) | Session up. `source` is the calling station. |
| `DISCONNECTED` | Session closed for any reason: DISCONNECT, ABORT, peer closed, link lost, or connect failed. |
| `PENDING` | Called side: a connect request for us arrived (followed by `CONNECTED`). |
| `CANCELPENDING` | Reserved; not sent yet. |
| `BUFFER <n>` | Bytes queued and not yet acknowledged. Sent after every read from the data port (even if *n* is unchanged), and whenever acknowledgements change *n*, down to `BUFFER 0`. A report that follows a write therefore already counts that write. |
| `PTT ON` / `PTT OFF` | Transmitter keyed / released. |
| `BUSY ON` / `BUSY OFF` | Channel activity heard (audio in the carrier band at least 6 dB above the background level and above −40 dBFS, or a burst being received: from its header to its end, as long as the header says it runs, also for a burst of a reserved kind (section 2.3)). The band is 422–2672 Hz in narrow mode and 400–6000 Hz in wide mode (filter edges, 6–9 dB down); sound outside it, such as a CTCSS tone, mains hum or hiss above the band, does not count. A steady open-squelch hiss becomes the background within about 2 s. After the modem's own transmission nothing is measured until the received audio comes back (at most 1 s), nor for 20 ms after that, and a busy hold from before the transmission ends. |
| `IAMALIVE` | Every 60 s. |

### 4.3 Data port
While connected, bytes written are sent and received bytes are delivered. Any byte value
is allowed. Bytes written while not connected are dropped. Data written after
`DISCONNECT` is still sent, as in VARA, until the closing `Disc` goes out.

**Ordering across the two sockets.** Every byte written to the data port before
`DISCONNECT` was sent on the command port is transmitted, whether or not a `BUFFER`
report counted it yet. The modem holds `DISCONNECT` back until its data-port reader has
found the socket empty (at most 0.5 s). `DISCONNECT` and `ABORT` arriving after the link
has already ended get `OK` and have no effect. In particular, no second `DISCONNECTED`
is sent.

**Advice for hosts (also for real VARA, which has the same two-socket design):** before
`DISCONNECT`, wait for a `BUFFER 0` that arrives *after* your last data write. A
`BUFFER 0` read just after a write may be stale. After `DISCONNECTED`, keep reading the
data port briefly (about 0.5 s), because received data and the `DISCONNECTED` line
travel on different sockets.

### 4.4 Differences from VARA
- `CONNECT … VIA` takes up to two digipeaters, as VARA FM's document allows. The
  digipeaters must be VardeFM stations running with `--digi` (section 3.4). A link
  through digipeaters is slower, and a lost burst takes longer to recover, so a host's
  own connect or session timeouts may need raising, most of all for two digipeaters.
- `CONNECTED` always ends with `NARROW` or `WIDE`, like VARA FM's bandwidth field
  (the VARA document's example is `CONNECTED EA5HVK-7 EB1MS-3 WIDE`).
- `LISTEN ON/OFF` does not drop an active session (VARA's document says it does).
- After `ABORT`, `DISCONNECTED` is always sent (Pat notes that VARA sometimes omits it).
- After a session ends, by `ABORT` or otherwise, the radio can key (`PTT ON`,
  `PTT OFF`) with no session, or during a later one, to answer the ended session's late
  bursts (section 3.3).
- `DISCONNECT` or `ABORT` with no session gives `OK` and nothing else.
- `VERSION` gets `OK` before the `VERSION …` line. Whether real VARA sends `OK` here is
  unverified, so hosts should accept either.
- If the command-port client disconnects, any session is aborted.
- Not implemented: `CQFRAME`, `SN` reports, `REGISTERED`/`LINK REGISTERED`, encryption,
  compression.
