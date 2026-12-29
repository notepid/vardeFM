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
- **Crossed calls:** two stations may call each other before either has decoded the
  other's `ConnectReq`. A caller with `LISTEN ON` that decodes a `ConnectReq` from the
  station it is calling, addressed to the call sign it is calling from and over the same
  path (both direct, or the same digipeaters in the opposite order), answers it like any
  other call: with a `ConnectAck` as the called station, under the session id of that
  request. Its own call ends there. There is no tie-break between the two calls, as
  neither station can know what the other has decoded. Up to 0.3.3 a calling station
  ignores the request, and two such stations both give up; it is enough that one of the
  two has this rule.
  - A station does not receive while it transmits, so a request it is still decoding when
    it starts its own is lost. A station whose receiver runs on must ignore a request that
    overlaps its own `ConnectReq`, even in part: the other may decode and answer that one,
    and if both answered, neither would be left calling.
  - Through digipeaters that is not enough: the two requests can be on their way at once
    without either station hearing the other's during its own. What prevents it is that a
    digipeater repeats a request before it can receive a whole second one (section 3.4).
  - A station that calls its own call sign through a digipeater ignores the repeat of its
    own request.
  - With `LISTEN OFF` a station ignores the request and keeps calling, as its host may
    hang up on a session it did not start. The other answers if it has `LISTEN ON`; if
    neither has, both calls fail. Pat's driver, from its source, does hang up.
  - Over different paths both keep calling. A request heard on one path does not show
    that the answer would get back on it. A call can still come up once the other
    station has given up its own, if that station has `LISTEN ON`.
  - One request must get through first: calls that start before either station hears the
    other key up collide, and as retries differ by at most 0.5 s they may collide until
    both give up. Through digipeaters, where the two do not hear each other at all, that
    takes in calls further apart.
- **Mixed versions:** a 0.3.0 to 0.3.2 station as the caller connects on the called
  station's first Data burst too. As the called station it does not resend its `ConnectAck`
  unprompted, so a caller of this version that missed it recovers only if a later
  `ConnectReq` gets through, and gives up more often on a lossy channel.
- **Turns:** the called station may send first right after `ConnectAck`; the caller
  waits one response period for it.
- Bursts with a different session id are ignored, except a crossed `ConnectReq` (above).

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
    later than that, they can collide on all 4 tries, and no `DiscAck` is sent. Each
    end then closes on its own, after its last `Disc` or at the abort's deadline.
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
  a station that already closed still answers a repeated `Disc`.
- **ABORT:** the station throws away all queued and unacknowledged data and reports
  DISCONNECTED at once. It then sends `Disc`, in its answer slot after the peer's next
  decoded burst. If no burst comes, the `Disc` goes on a clear channel once our own
  burst on the air has ended and any wait for the peer's answer has run out (1.2 s
  direct, longer through digipeaters). As with DISCONNECT, the `Disc` gives way to a
  busy channel and is repeated until a `DiscAck` or the peer's own `Disc` arrives, up to
  4 times in all. Any `Disc`s a DISCONNECT already sent count toward the 4.

  The abort has a deadline, counted from the ABORT, whatever is sent or heard
  meanwhile. It is the route's busy timeout or the longest an unanswered abort takes on
  a clear channel, whichever is longer. With the default `busy_timeout_s` of 60 s that
  is 60 s direct and through one digipeater. Through two it is about 85 s for the
  caller and 97 s for the called station, whose answer wait is longer. If
  `busy_timeout_s` is infinite, an abort still ends: its deadline is then the longest
  an unanswered abort takes on a clear channel. If a busy channel held back every
  `Disc` until the deadline, one `Disc` goes once the channel is quiet, as for a
  session the busy timeout drops. It is dropped if the channel stays busy for the busy
  timeout again (with `busy_timeout_s` infinite, for the deadline again). If a CONNECT
  was waiting, it starts at the deadline instead, and no `Disc` is sent.

  A called station that aborts before its `ConnectAck` has gone out sends no `Disc`,
  because the caller has never heard it. After the ABORT it ignores the caller's retries
  of that call (same caller, call sign, route and session id, within the caller's call
  window), except while it is calling that station itself: a retry is then a crossed
  call (section 3.1). Any other call connects, including a new call from the same caller
  with a new id. If it aborts two calls within one window, only the later one's retries
  are ignored.

  Peer data received after the ABORT is neither delivered nor acknowledged. The
  `Disc`'s ack offset covers only what reached the host before the ABORT, and its
  bitmap is empty. Because the `Disc` follows DISCONNECTED, the radio may key briefly
  after DISCONNECTED. The on-air format is unchanged, and an older peer closes on the
  `Disc` as before.
- **CONNECT right after ABORT** is accepted (`OK`), but the call starts only when the
  abort ends. With default settings in narrow mode, if no `DiscAck` ever comes, an
  ABORT on a clear channel ends after about 7.6 s direct and 33 s through one
  digipeater. If our own burst is on the air at the ABORT, the abort first waits for
  the rest of it and for its answer. Direct, that is up to about 9.2 s for an ABORT
  during the wait, and 13.6 s at the start of our longest burst. It is longer through
  digipeaters. A busy channel, or a peer that cannot hear us and keeps resending,
  lengthens this, but never past the abort's deadline. DISCONNECT or ABORT meanwhile
  drops the waiting CONNECT, with a DISCONNECTED.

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
  own while a repeat is waiting for its 0.2 s. That wait must be shorter than a connect
  burst. Otherwise the digipeater can receive the requests of two stations that call each
  other before it repeats either, and both stations then answer (section 3.1, crossed
  calls). VardeFM refuses to start a digipeater with a longer one. A path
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
| `CONNECT <mycall> <target> [VIA <d1> [<d2>]]` | `WRONG` if a session is already active. Right after `ABORT` it is accepted and starts when the aborted session's `Disc` exchange ends; a second `CONNECT` meanwhile gets `WRONG` (section 3.3). `VIA` (any case) routes the session through up to two digipeaters, in order from us (section 3.4). |
| `DISCONNECT` | Graceful: closes once everything queued is acknowledged. |
| `ABORT` | Immediate close: DISCONNECTED at once, the `Disc` follows (section 3.3). |
| `VERSION` | `OK`, then `VERSION VardeFM <version>`. |
| `PUBLIC ON/OFF`, `COMPRESSION OFF/TEXT/FILES`, `CHAT ON/OFF`, `CWID ON/OFF`, `BW500/BW2300/BW2750`, `WINLINK SESSION`, `P2P SESSION` | Accepted (`OK`), no effect. |

### 4.2 Modem → host
| Line | When |
|---|---|
| `CONNECTED <source> <destination> NARROW` (or `WIDE`) | Session up. `source` is the calling station: after our own `CONNECT`, the target if we answered its call to us instead (section 3.1). The host then has the called station's role. |
| `DISCONNECTED` | Session closed for any reason: DISCONNECT, ABORT, peer closed, link lost, or connect failed. Also sent when a host's own call ends because the station it called was calling too (section 4.4). |
| `PENDING` | Called side: a connect request for us arrived (followed by `CONNECTED`). Also after the `DISCONNECTED` for our own `CONNECT`, if we answered a call from its target instead (section 4.4). |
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
- With `LISTEN ON`, a `CONNECT` can end in a session that the other station called
  (section 3.1, crossed calls): `DISCONNECTED` for the host's own call, then `PENDING`,
  then `CONNECTED` with the target as `source`. The host must keep listening after that
  `DISCONNECTED`, and take its role from the order in `CONNECTED`. What real VARA does
  here is unverified. The `DISCONNECTED` is there for Pat. Without it, Pat 1.1.0 gives the
  session to both its dialer and its listener. If the dialer comes first, both ends wait
  for the other to start, and the keepalives hold the session up until a host ends it.
- Pat 1.1.0 drops a call that comes in while it waits for a clear channel to make its own:
  it goes on to dial during the new session, and then hangs up. It has not sent `CONNECT`
  when the call comes in, so to VardeFM this is an ordinary incoming call.
- `LISTEN ON/OFF` does not drop an active session (VARA's document says it does).
- After `ABORT`, `DISCONNECTED` is always sent (Pat notes that VARA sometimes omits it).
- `DISCONNECT` or `ABORT` with no session gives `OK` and nothing else.
- `VERSION` gets `OK` before the `VERSION …` line. Whether real VARA sends `OK` here is
  unverified, so hosts should accept either.
- If the command-port client disconnects, any session is aborted.
- Not implemented: `CQFRAME`, `SN` reports, `REGISTERED`/`LINK REGISTERED`, encryption,
  compression.
