# Monitor API, wire version 1

A read-only view of a running modem: counters, link state and a waterfall of the received audio.
The Rust types are in `crates/vardefm-api/src/wire.rs`.

## Messages

Text frames carry one JSON message each. The schemas describe them:

| File | Describes |
|------|-----------|
| `envelope.schema.json` | The shared messages on a stream. They carry nothing specific to vardeFM. |
| `status.schema.json` | The answer to `GET /v1/status`. |
| `vardefm-events.schema.json` | vardeFM's own messages, whose `type` starts with `Vfm`. |

Times are samples at 48 kHz on the receive clock, counted from the start of the radio.

An optional field with no value is left out; it is never `null`.
A measured float that is NaN or infinite is left out too, rather than sent as a number that would pass for a reading.

## Compatibility

The version `v` goes up only on a breaking change.
Within a version the server may add messages, fields and enum values, so a client must:

- skip any message whose `type` it does not know,
- ignore any field it does not know,
- accept any string in an enum field such as `LinkStatus.state`, and treat a value it does not know as unknown.

The schemas accept unknown fields and enum values; a message of unknown `type` fails them.

## Binary frames

Binary frames carry waterfall rows: an 8-byte header, then the payload.
Multi-byte fields are little-endian.

| Offset | Type | Field | Meaning |
|--------|------|-------|---------|
| 0 | `u8` | `stream` | 1 = waterfall rows. |
| 1 | `u8` | `format` | 1 = one `u8` level per bin. |
| 2 | `u16` | `seq` | Row count, wrapping. A jump means rows were lost. |
| 4 | `u32` | `t_low` | Low 32 bits of the time of the row's first sample. It wraps after about 24.85 h; `t` in `Status` gives the full time. |

For format 1 the payload has `bins` bytes, the first at 0 Hz.
`Hello.waterfall` gives `bins`, the bin spacing, and how to turn a byte into dBFS.
