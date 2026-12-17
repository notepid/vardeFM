use super::*;
use crate::waterfall::{bins_for_mode, HOP};
use serde_json::{json, Value};

const SHARED_ENVELOPE: &str = include_str!("../../../../docs/api/envelope.schema.json");
const SHARED_STATUS: &str = include_str!("../../../../docs/api/status.schema.json");
const VFM_EVENTS: &str = include_str!("../../../../docs/api/vardefm-events.schema.json");

fn validator(schema: &str) -> jsonschema::Validator {
    let schema: Value = serde_json::from_str(schema).unwrap();
    jsonschema::validator_for(&schema).unwrap()
}

/// One of every shared message.
fn shared_events() -> Vec<ApiEvent> {
    vec![
        ApiEvent::Hello(hello("narrow")),
        ApiEvent::Hello(hello("wide")),
        ApiEvent::Status(Status {
            t: WireTime(u64::from(u32::MAX) + 5),
            mode: mode_name("wide"),
            cpu: 3.5,
            tap_cpu: 0.25,
            resample_cpu: 0.125,
            longest_push_ms: 53,
            overruns: 1,
            dropped_frames: 2,
            gaps: 6,
            events_dropped: 7,
            rows_dropped: 8,
            client_rows_dropped: 9,
            link: None,
        }),
        ApiEvent::Status(status_with_link()),
        ApiEvent::Status(Status {
            mode: mode_name("wide"),
            link: Some(LinkStatus { state: LinkState::Listening, ..LinkStatus::default() }),
            ..Status::default()
        }),
        ApiEvent::Gap { t: WireTime(7) },
        ApiEvent::Warning { code: "rx_level".to_owned(), text: "received burst peaks at -0.1 dBFS".to_owned() },
    ]
}

/// One of every message only vardeFM sends, with and without the optional fields.
fn vfm_events() -> Vec<ApiEvent> {
    vec![
        ApiEvent::VfmBurstRx(VfmBurstRx {
            t: WireTime(48_000),
            t_end: WireTime(96_000),
            kind: "Data".to_owned(),
            level: Some(4),
            ncw: 12,
            cw_ok: 11,
            snr_db: 17.5,
            peak_dbfs: -6.25,
        }),
        ApiEvent::VfmBurstRx(VfmBurstRx { kind: "ConnectReq".to_owned(), level: None, ..VfmBurstRx::default() }),
        ApiEvent::VfmBurstTx(VfmBurstTx {
            t: WireTime(200_000),
            kind: "Data".to_owned(),
            level: Some(7),
            ncw: 20,
            bytes: 2400,
            resent_bytes: 120,
            retry: 1,
            air_s: 1.75,
            repeat: false,
        }),
        ApiEvent::VfmBurstTx(VfmBurstTx { kind: "Disc".to_owned(), repeat: true, ..VfmBurstTx::default() }),
        ApiEvent::VfmBusy { t: WireTime(5), busy: true },
    ]
}

fn hello(mode: &str) -> Hello {
    Hello::new(mode, &Waterfall::new(bins_for_mode(mode).unwrap()))
}

fn wire(event: ApiEvent) -> Value {
    serde_json::to_value(Envelope::new(event)).unwrap()
}

#[test]
fn shared_messages_fit_the_shared_schema_and_round_trip() {
    let shared = validator(SHARED_ENVELOPE);
    for event in shared_events() {
        assert!(!event.is_vfm());
        let json = wire(event.clone());
        assert_eq!(json["v"], 1);
        assert!(shared.is_valid(&json), "{json}");
        let back: Envelope = serde_json::from_value(json).unwrap();
        assert_eq!(back.event, event);
    }
}

#[test]
fn vfm_messages_fit_their_own_schema_and_round_trip() {
    let vfm = validator(VFM_EVENTS);
    for event in vfm_events() {
        assert!(event.is_vfm());
        let json = wire(event.clone());
        assert!(json["type"].as_str().unwrap().starts_with("Vfm"));
        assert!(vfm.is_valid(&json), "{json}");
        let back: Envelope = serde_json::from_value(json).unwrap();
        assert_eq!(back.event, event);
    }
}

#[test]
fn a_client_of_the_shared_messages_cannot_mistake_a_vfm_message_for_one() {
    // Such a client skips any message its types refuse; the shared schema stands for them.
    let shared = validator(SHARED_ENVELOPE);
    for event in vfm_events() {
        let json = wire(event);
        assert!(!shared.is_valid(&json), "{json}");
    }
}

#[test]
fn the_vfm_schema_refuses_what_is_not_one_of_its_messages() {
    let vfm = validator(VFM_EVENTS);
    for event in shared_events() {
        assert!(!vfm.is_valid(&wire(event)));
    }
    let good = json!({"v": 1, "type": "VfmBusy", "t": 5, "busy": true});
    assert!(vfm.is_valid(&good));
    for bad in [
        json!({"type": "VfmBusy", "t": 5, "busy": true}),
        json!({"v": 1, "type": "VfmBusy", "busy": true}),
        json!({"v": 1, "type": "VfmBusy", "t": -1, "busy": true}),
        json!({"v": 1, "type": "VfmBurstRx", "t": 0, "t_end": 0, "kind": "Data", "ncw": 1, "cw_ok": 1,
               "snr_db": null, "peak_dbfs": 0.0}),
        json!({"v": 1, "type": "VfmBurstTx", "t": 0, "kind": "Data", "level": 300, "ncw": 1, "bytes": 0,
               "resent_bytes": 0, "retry": 0, "air_s": 0.0, "repeat": false}),
    ] {
        assert!(!vfm.is_valid(&bad), "{bad}");
    }
}

#[test]
fn the_status_answer_fits_the_shared_schema_with_vfm_events_kept_apart() {
    let sent = StatusSnapshot::new(Status { mode: mode_name("narrow"), ..Status::default() }, every_event());
    let json = serde_json::to_value(&sent).unwrap();
    let status_schema = validator(SHARED_STATUS);
    assert!(status_schema.is_valid(&json), "{json}");
    let back: StatusSnapshot = serde_json::from_value(json.clone()).unwrap();
    assert_eq!(back, sent);

    // A Vfm event in `recent` would make a client of the shared messages refuse the whole answer.
    let mut mixed = json;
    mixed["recent"].as_array_mut().unwrap().push(wire(vfm_events().remove(0)));
    assert!(!status_schema.is_valid(&mixed));
}

#[test]
fn floats_that_are_not_finite_are_left_out_and_read_back_as_nan() {
    let rx = VfmBurstRx { snr_db: f32::NAN, peak_dbfs: f32::NEG_INFINITY, ..VfmBurstRx::default() };
    let json = wire(ApiEvent::VfmBurstRx(rx));
    assert!(json.get("snr_db").is_none() && json.get("peak_dbfs").is_none(), "{json}");
    assert!(validator(VFM_EVENTS).is_valid(&json), "{json}");
    let ApiEvent::VfmBurstRx(back) = serde_json::from_value::<Envelope>(json).unwrap().event else {
        panic!("not a VfmBurstRx");
    };
    assert!(back.snr_db.is_nan() && back.peak_dbfs.is_nan());

    let tx = VfmBurstTx { air_s: f32::INFINITY, ..VfmBurstTx::default() };
    let json = wire(ApiEvent::VfmBurstTx(tx));
    assert!(json.get("air_s").is_none(), "{json}");
    assert!(validator(VFM_EVENTS).is_valid(&json), "{json}");

    let status = Status { cpu: f32::INFINITY, tap_cpu: f32::NAN, resample_cpu: f32::NEG_INFINITY, ..Status::default() };
    let json = wire(ApiEvent::Status(status));
    for key in ["cpu", "tap_cpu", "resample_cpu"] {
        assert!(json.get(key).is_none(), "{key} in {json}");
    }
    assert!(validator(SHARED_ENVELOPE).is_valid(&json), "{json}");
    let ApiEvent::Status(back) = serde_json::from_value::<Envelope>(json).unwrap().event else {
        panic!("not a Status");
    };
    assert!(back.cpu.is_nan() && back.tap_cpu.is_nan() && back.resample_cpu.is_nan());

    // A finite 0 is still sent: only a value that is not a number is left out.
    assert_eq!(wire(ApiEvent::Status(Status::default()))["cpu"], 0.0);
}

/// Every [`LinkState`] this version sends.
fn sent_link_states() -> [LinkState; 5] {
    use LinkState::*;
    // No wildcard: a new state stops this compiling until it is sorted in here.
    match Idle {
        Idle | Listening | Connecting | Connected | Disconnecting | Unknown => {}
    }
    [Idle, Listening, Connecting, Connected, Disconnecting]
}

#[test]
fn every_link_state_sent_is_one_both_schemas_list() {
    for schema in [SHARED_ENVELOPE, SHARED_STATUS] {
        let root: Value = serde_json::from_str(schema).unwrap();
        let branches = root["$defs"]["LinkState"]["oneOf"].as_array().unwrap();
        let consts: Vec<&Value> = branches.iter().filter_map(|b| b.get("const")).collect();
        let open = branches.iter().find_map(|b| b.get("not")).unwrap()["enum"].as_array().unwrap();
        let sent: Vec<Value> = sent_link_states().iter().map(|s| serde_json::to_value(s).unwrap()).collect();
        assert_eq!(consts, sent.iter().collect::<Vec<_>>(), "listed states");
        assert_eq!(open, &sent, "states the open branch excludes");
    }
}

#[test]
fn an_unknown_link_state_is_never_sent() {
    assert!(serde_json::to_value(LinkState::Unknown).is_err());
    let status =
        Status { link: Some(LinkStatus { state: LinkState::Unknown, ..LinkStatus::default() }), ..Status::default() };
    assert!(serde_json::to_value(Envelope::new(ApiEvent::Status(status))).is_err());
}

#[test]
fn hello_names_the_server_and_the_mode_and_describes_the_rows() {
    let json = wire(ApiEvent::Hello(hello("wide")));
    assert_eq!(json["type"], "Hello");
    assert_eq!(json["server"], format!("vardefm {}", env!("CARGO_PKG_VERSION")));
    assert_eq!(json["mode"], "vardefm-wide");
    assert_eq!(
        json["waterfall"],
        json!({"stream": 1, "format": 1, "bins": 641, "bin_hz": 11.71875, "db_floor": -127.5, "db_step": 0.5,
               "rows_per_s": 10.0})
    );
}

#[test]
fn stream_header_has_the_documented_bytes() {
    let header =
        StreamHeader { stream: STREAM_WATERFALL, format: FORMAT_WATERFALL_U8, seq: 0x0102, t_low: 0x0304_0506 };
    assert_eq!(header.encode(), [1, 1, 0x02, 0x01, 0x06, 0x05, 0x04, 0x03]);
    let row = StreamHeader::waterfall(0x1_0002, WireTime(0x7_0000_0003));
    assert_eq!(row.encode(), [1, 1, 0x02, 0x00, 0x03, 0x00, 0x00, 0x00]);
}

#[test]
fn stream_header_splits_a_frame_and_refuses_a_short_one() {
    let header = StreamHeader { stream: 9, format: 8, seq: 65_535, t_low: u32::MAX };
    let mut frame = header.encode().to_vec();
    frame.extend([10, 20]);
    assert_eq!(StreamHeader::decode(&frame), Some((header, &[10, 20][..])));
    assert_eq!(StreamHeader::decode(&frame[..8]), Some((header, &[][..])));
    assert_eq!(StreamHeader::decode(&frame[..7]), None);
}

/// Shared and Vfm messages interleaved, as the server sees them.
fn every_event() -> Vec<ApiEvent> {
    let (shared, vfm) = (shared_events(), vfm_events());
    let mut all = Vec::new();
    for i in 0..shared.len().max(vfm.len()) {
        all.extend(shared.get(i).cloned());
        all.extend(vfm.get(i).cloned());
    }
    all
}

#[test]
fn the_status_answer_sorts_events_into_their_lists_in_order() {
    let snapshot = StatusSnapshot::new(Status::default(), every_event());
    assert_eq!(snapshot.v, API_VERSION);
    let past = [
        ApiEvent::Gap { t: WireTime(7) },
        ApiEvent::Warning { code: "rx_level".to_owned(), text: "received burst peaks at -0.1 dBFS".to_owned() },
    ];
    assert_eq!(snapshot.recent, past);
    assert_eq!(snapshot.vfm_recent, vfm_events());
}

#[test]
fn hello_announces_as_many_bins_as_a_row_has() {
    for mode in ["narrow", "wide"] {
        let mut waterfall = Waterfall::new(bins_for_mode(mode).unwrap());
        let hello = Hello::new(mode, &waterfall);
        let mut rows = Vec::new();
        waterfall.push(0, &[0.0; HOP], &mut |r| rows.push(r));
        assert_eq!(usize::from(hello.waterfall.bins), rows[0].bins.len(), "{mode}");
    }
}

/// Paths of the keys in `value` that `schema` does not name, so a misspelt or renamed key cannot
/// pass unnoticed: none of the schemas forbid unknown keys, so validation alone would not see it.
fn unknown_keys(value: &Value, schema: &str) -> Vec<String> {
    let root: Value = serde_json::from_str(schema).unwrap();
    let mut out = Vec::new();
    walk(value, &root, &root, "", &mut out);
    out
}

/// The definition a schema node's `$ref` points to, if it has one.
fn referenced<'a>(node: &Value, root: &'a Value) -> Option<&'a Value> {
    let target = node.get("$ref")?.as_str()?;
    Some(&root["$defs"][target.strip_prefix("#/$defs/").unwrap()])
}

/// The `properties` a schema node names itself or through its `$ref`.
fn properties(node: &Value, root: &Value) -> serde_json::Map<String, Value> {
    let mut props = node.get("properties").and_then(Value::as_object).cloned().unwrap_or_default();
    if let Some(def) = referenced(node, root) {
        props.extend(properties(def, root));
    }
    props
}

fn walk(value: &Value, node: &Value, root: &Value, path: &str, out: &mut Vec<String>) {
    let node = match referenced(node, root) {
        Some(def) if node.get("properties").is_none() => def,
        _ => node,
    };
    match value {
        Value::Object(map) => {
            let mut props = properties(node, root);
            let branches = node.get("oneOf").or(node.get("anyOf")).and_then(Value::as_array);
            // Of the branches, the one that names the most of the keys is the one the value is.
            if let Some(best) = branches.and_then(|b| {
                b.iter().map(|b| properties(b, root)).max_by_key(|p| map.keys().filter(|k| p.contains_key(*k)).count())
            }) {
                props.extend(best);
            }
            for (key, child) in map {
                match props.get(key) {
                    Some(sub) => walk(child, sub, root, &format!("{path}/{key}"), out),
                    None => out.push(format!("{path}/{key}")),
                }
            }
        }
        Value::Array(items) => {
            for (i, item) in items.iter().enumerate() {
                walk(item, node.get("items").unwrap_or(&Value::Null), root, &format!("{path}/{i}"), out);
            }
        }
        _ => {}
    }
}

#[test]
fn the_two_shared_schemas_describe_the_messages_alike() {
    // Each schema stands alone, so a client can load one file; the copies must not drift.
    let envelope: Value = serde_json::from_str(SHARED_ENVELOPE).unwrap();
    let status: Value = serde_json::from_str(SHARED_STATUS).unwrap();
    assert_eq!(envelope["oneOf"], status["$defs"]["ApiEvent"]["oneOf"]);
    let (defs, status_defs) = (envelope["$defs"].as_object().unwrap(), status["$defs"].as_object().unwrap());
    for (name, def) in defs {
        assert_eq!(Some(def), status_defs.get(name), "$defs/{name}");
    }
}

#[test]
fn every_key_sent_is_one_the_schemas_name() {
    for event in shared_events() {
        let json = wire(event);
        assert_eq!(unknown_keys(&json, SHARED_ENVELOPE), Vec::<String>::new(), "{json}");
    }
    for event in vfm_events() {
        let json = wire(event);
        assert_eq!(unknown_keys(&json, VFM_EVENTS), Vec::<String>::new(), "{json}");
    }
    let snapshot = serde_json::to_value(StatusSnapshot::new(status_with_link(), shared_events())).unwrap();
    assert_eq!(unknown_keys(&snapshot, SHARED_STATUS), Vec::<String>::new(), "{snapshot}");

    // The check sees a misspelt key, here and nested.
    let mut bad = wire(ApiEvent::Status(status_with_link()));
    bad["gap_count"] = json!(1);
    bad["link"]["peer_call"] = json!("LA2BBB-1");
    assert_eq!(unknown_keys(&bad, SHARED_ENVELOPE), ["/gap_count", "/link/peer_call"]);
    assert!(validator(SHARED_ENVELOPE).is_valid(&bad), "validation alone lets it through");
}

fn status_with_link() -> Status {
    Status {
        mode: mode_name("narrow"),
        link: Some(LinkStatus {
            state: LinkState::Disconnecting,
            peer: Some("LA2BBB-1".to_owned()),
            level: Some(5),
            tx_queued: 1200,
            rx_queued: 0,
        }),
        ..Status::default()
    }
}

/// Paths of the `null`s in `value`.
fn nulls(value: &Value, path: &str, out: &mut Vec<String>) {
    match value {
        Value::Null => out.push(path.to_owned()),
        Value::Object(map) => map.iter().for_each(|(k, v)| nulls(v, &format!("{path}/{k}"), out)),
        Value::Array(items) => items.iter().enumerate().for_each(|(i, v)| nulls(v, &format!("{path}/{i}"), out)),
        _ => {}
    }
}

#[test]
fn an_empty_optional_field_is_left_out_never_null() {
    let mut found = Vec::new();
    for event in shared_events().into_iter().chain(vfm_events()) {
        nulls(&wire(event), "", &mut found);
    }
    assert_eq!(found, Vec::<String>::new());

    let json = wire(ApiEvent::Status(Status {
        link: Some(LinkStatus { state: LinkState::Connecting, ..LinkStatus::default() }),
        ..Status::default()
    }));
    assert_eq!(json["link"], json!({"state": "connecting", "tx_queued": 0, "rx_queued": 0}));
    assert!(wire(ApiEvent::Status(Status::default())).get("link").is_none());

    let shared = validator(SHARED_ENVELOPE);
    let mut null_peer = json.clone();
    null_peer["link"]["peer"] = Value::Null;
    let mut null_link = json;
    null_link["link"] = Value::Null;
    for bad in [null_peer, null_link] {
        assert!(!shared.is_valid(&bad), "{bad}");
    }
}

#[test]
fn an_enum_value_added_later_is_accepted_and_read_as_unknown() {
    let mut json = wire(ApiEvent::Status(status_with_link()));
    json["link"]["state"] = json!("reconnecting");
    assert!(validator(SHARED_ENVELOPE).is_valid(&json), "{json}");
    let ApiEvent::Status(status) = serde_json::from_value::<Envelope>(json).unwrap().event else {
        panic!("not a Status");
    };
    assert_eq!(status.link.unwrap().state, LinkState::Unknown);

    let mut snapshot = serde_json::to_value(StatusSnapshot::new(status_with_link(), [])).unwrap();
    snapshot["status"]["link"]["state"] = json!("reconnecting");
    assert!(validator(SHARED_STATUS).is_valid(&snapshot), "{snapshot}");

    // Open to new strings, not to anything.
    let mut wrong_type = wire(ApiEvent::Status(status_with_link()));
    wrong_type["link"]["state"] = json!(3);
    assert!(!validator(SHARED_ENVELOPE).is_valid(&wrong_type));
}
