//! The crate against `fixtures/wire.json`, the file the Python side is tested against too.

use crate::*;

const IMU: Group = Group {
    name: "imu",
    fields: &[
        Field::new("ax", "m/s2", Ty::I16, 598_550, -9),
        Field::new("gz", "rad/s", Ty::I16, 266_316, -9),
    ],
};
const BATTERY: Group = Group {
    name: "battery",
    fields: &[Field::new("v", "V", Ty::U16, 1, -3)],
};
const ODD: Group = Group {
    name: "odd",
    fields: &[Field::new("a", "1", Ty::U8, 1, 0), Field::new("b", "m", Ty::I32, 1, -6)],
};
static GROUPS: [Group; 3] = [IMU, BATTERY, ODD];

fn robot(framing: Framing) -> Telemeter {
    Telemeter::new("potro", "test 0.1", 7, &GROUPS, framing)
}

/// Every kind of frame, in a fixed order.
fn script(framing: Framing) -> Vec<Vec<u8>> {
    let mut t = robot(framing);
    let mut out = [0u8; MAX_ENCODED];
    let mut all = Vec::new();
    for _ in 0..t.description_len() {
        let n = t.describe(&mut out).unwrap();
        all.push(out[..n].to_vec());
    }
    for (g, us, v) in [
        (0, 1_000_000, vec![0, -16384]),
        (1, 1_000_000, vec![11_432]),
        (2, u32::MAX, vec![255, -1_234_567]),
        (0, 1_020_000, vec![40_000, 0]), // does not fit: held at 32767
    ] {
        let n = t.data(g, us, &v, &mut out).unwrap();
        all.push(out[..n].to_vec());
    }
    let n = t.event(2_000_000, Level::Warn, "battery low", &mut out).unwrap();
    all.push(out[..n].to_vec());
    let n = t.answer(&ping(0xDEAD_0001), 3_000_000, &mut out).unwrap();
    all.push(out[..n].to_vec());
    assert_eq!(t.clipped(), 1);
    all
}

fn ping(token: u32) -> Vec<u8> {
    let mut f = vec![MAGIC, kind::PING, 0];
    f.extend(token.to_le_bytes());
    let crc = crc16(&f);
    f.extend(crc.to_le_bytes());
    f
}

fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect()
}

#[test]
fn matches_the_shared_fixture() {
    let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../fixtures/wire.json");
    let made = serde_json::json!({
        "about": "Made by `BLESS=1 cargo test` in wire/. Both sides are tested against it.",
        "packet": script(Framing::Packet).iter().map(|f| hex(f)).collect::<Vec<_>>(),
        "stream": script(Framing::Stream).iter().map(|f| hex(f)).collect::<Vec<_>>(),
        "ping": hex(&ping(0xDEAD_0001)),
    });
    if std::env::var_os("BLESS").is_some() {
        std::fs::write(path, serde_json::to_string_pretty(&made).unwrap() + "\n").unwrap();
    }
    let want: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
    assert_eq!(made, want, "the bytes changed: that breaks every robot already flashed");
}

#[test]
fn text_and_frames_share_a_stream() {
    let frames = script(Framing::Stream);
    let bare = script(Framing::Packet);
    let mut bytes = b"boot: hello\nhalf a li".to_vec();
    for f in &frames {
        bytes.extend(f);
        bytes.extend(b"log line\n");
    }
    let mut d = StreamDecoder::new();
    let (mut got, mut text) = (Vec::new(), String::new());
    for b in bytes {
        match d.push(b) {
            Some(Piece::Frame(f)) => got.push(f.to_vec()),
            Some(Piece::Text(t)) => text.push_str(core::str::from_utf8(t).unwrap()),
            None => {}
        }
    }
    assert_eq!(got, bare);
    assert_eq!(
        text,
        "boot: hello\nhalf a li".to_owned() + &"log line\n".repeat(frames.len())
    );
}

#[test]
fn every_single_damaged_byte_is_caught() {
    for frame in script(Framing::Packet) {
        assert!(StreamDecoder::check(&frame).is_some());
        for i in 0..frame.len() {
            for bit in 0..8 {
                let mut bad = frame.clone();
                bad[i] ^= 1 << bit;
                assert!(StreamDecoder::check(&bad).is_none());
            }
        }
        assert!(StreamDecoder::check(&frame[..frame.len() - 1]).is_none());
    }
}

#[test]
fn refuses_what_it_cannot_send() {
    let mut t = robot(Framing::Stream);
    let mut out = [0u8; MAX_ENCODED];
    assert_eq!(t.data(9, 0, &[], &mut out), Err(Error::NoGroup));
    assert_eq!(t.data(0, 0, &[1], &mut out), Err(Error::Count));
    assert_eq!(t.data(0, 0, &[1, 2], &mut out[..4]), Err(Error::TooLong));
    // a refused frame does not use a number, so it is not counted as lost
    let n = t.data(0, 0, &[1, 2], &mut out).unwrap();
    let mut raw = [0u8; MAX_ENCODED];
    cobs::decode(&out[1..n - 1], &mut raw).unwrap();
    assert_eq!(raw[2], 0);
    // a text is cut between characters, never inside one
    let long = "ñ".repeat(200);
    assert!(t.event(0, Level::Info, &long, &mut out).is_ok());
}

#[test]
fn a_describe_request_starts_the_description_again() {
    let mut t = robot(Framing::Packet);
    let mut out = [0u8; MAX_ENCODED];
    t.describe(&mut out).unwrap();
    t.describe(&mut out).unwrap();
    assert_eq!(out[1], kind::FIELD);
    let mut ask = vec![MAGIC, kind::DESCRIBE, 0];
    ask.extend(crc16(&ask).to_le_bytes());
    assert_eq!(t.answer(&ask, 0, &mut out), None);
    t.describe(&mut out).unwrap();
    assert_eq!(out[1], kind::HELLO);
}
