//! Payload formats: the call signs of a connect burst, and void codewords.

use super::{norm_call, valid_call, VOID_LEN};
use vardefm_modem::{Kind, Modem, RxBurst, MAX_DIGIS};

/// ConnectReq/ConnectAck payload, zero padded:
/// - direct: `"VFM1" | len | source | len | destination`
/// - through digipeaters: `"VFM2" | len | source | len | destination | count | (len | digi) × count`
///
/// Stations that predate digipeating ignore `VFM2`, so they never answer a routed
/// request they hear directly.
pub(crate) fn calls_payload(src: &str, dst: &str, digis: &[String]) -> Vec<u8> {
    let mut p = if digis.is_empty() { b"VFM1".to_vec() } else { b"VFM2".to_vec() };
    for c in [src, dst] {
        p.push(c.len() as u8);
        p.extend_from_slice(c.as_bytes());
    }
    if !digis.is_empty() {
        p.push(digis.len() as u8);
        for c in digis {
            p.push(c.len() as u8);
            p.extend_from_slice(c.as_bytes());
        }
    }
    p.resize(Modem::payload_bytes(0), 0);
    p
}

pub(crate) fn parse_calls(rx: &RxBurst) -> Option<(String, String, Vec<String>)> {
    parse_calls_payload(rx.payload.first()?.as_ref()?)
}

/// Source, destination and digipeaters of a ConnectReq/ConnectAck payload.
///
/// `None` unless every call sign passes [`valid_call`]. The payload is whatever a
/// station on the channel chose to send, and the calls go into the host's `CONNECTED`
/// line: a space or CR in one would read to the host as other fields or other lines.
pub(crate) fn parse_calls_payload(p: &[u8]) -> Option<(String, String, Vec<String>)> {
    let routed = match p.get(..4)? {
        b"VFM1" => false,
        b"VFM2" => true,
        _ => return None,
    };
    let call = |i: &mut usize| -> Option<String> {
        let n = *p.get(*i)? as usize;
        let s = std::str::from_utf8(p.get(*i + 1..*i + 1 + n)?).ok()?;
        *i += 1 + n;
        valid_call(s).then(|| norm_call(s))
    };
    let mut i = 4;
    let src = call(&mut i)?;
    let dst = call(&mut i)?;
    let mut digis = Vec::new();
    if routed {
        let count = *p.get(i)? as usize;
        i += 1;
        if count == 0 || count > MAX_DIGIS {
            return None;
        }
        for _ in 0..count {
            digis.push(call(&mut i)?);
        }
    }
    Some((src, dst, digis))
}

/// A codeword that stands for one a digipeater could not decode.
fn is_void(cw: &[u8]) -> bool {
    cw.get(3) == Some(&VOID_LEN)
}

/// A data-carrying burst with void codewords (connect payloads are never void).
pub(crate) fn has_void(rx: &RxBurst) -> bool {
    !matches!(rx.header.kind, Kind::ConnectReq | Kind::ConnectAck)
        && rx.payload.iter().any(|p| p.as_deref().is_some_and(is_void))
}

/// The burst with void codewords marked as failed.
pub(crate) fn without_voids(rx: &RxBurst) -> RxBurst {
    let mut out = rx.clone();
    for p in &mut out.payload {
        if p.as_deref().is_some_and(is_void) {
            *p = None;
        }
    }
    out
}

/// A segment that marks a codeword the digipeater could not decode.
pub(crate) fn void_codeword(level: u8) -> Vec<u8> {
    let mut cw = vec![0u8; Modem::payload_bytes(level)];
    cw[3] = VOID_LEN;
    cw
}
