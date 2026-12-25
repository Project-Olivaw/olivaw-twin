# The wire

How a robot tells the computer what it measures. `wire/` is the robot's side (Rust, `no_std`,
integers only, no allocator); `core/src/olivaw_twin/wire/` is the computer's. Both are tested against
the same bytes, `fixtures/wire.json`.

**There is no frame that moves a robot.** Commands stay in the link that has the watchdog and the
emergency stop.

## A frame

All numbers are little-endian. A frame is at most 250 bytes.

| Bytes | What |
| --- | --- |
| 1 | magic, `0xDA` |
| 1 | kind |
| 1 | sequence, counts every frame of this link and wraps: a gap is a lost frame |
| n | body |
| 2 | CRC-16/CCITT-FALSE of everything before it |

On a byte stream (USB, UART) the frame is COBS-stuffed and put between two zero bytes. A text log
never contains a zero, so **the robot's normal log can share the cable**. Write a frame in one go, in
a critical section, or a log line from another task will cut it. On something that keeps packets
apart (UDP, a radio, an MQTT payload) the frame goes bare, one per packet.

## Kinds

`text` is a length byte and UTF-8.

| Kind | Name | Direction | Body |
| --- | --- | --- | --- |
| 1 | hello | robot to computer | version `u8` = 1, boot `u16`, name `text`, firmware `text` |
| 2 | field | robot to computer | group `u8`, index `u8`, count `u8`, type `u8`, num `i32`, exp `i8`, group name, field name, unit `text` |
| 3 | data | robot to computer | group `u8`, time `u32` in microseconds, the values |
| 4 | event | robot to computer | time `u32`, level `u8` (0 info, 1 warn, 2 fault), `text` |
| 5 | ping | computer to robot | token `u32` |
| 6 | pong | robot to computer | the token, time `u32` |
| 7 | describe | computer to robot | nothing: send hello and all fields again |

Types: 1 `u8`, 2 `u16`, 3 `i16`, 4 `i32`. A value is `raw * num * 10^exp` in the unit of its field.
An unknown kind is skipped, so new kinds can be added; an existing one never changes.

## In a firmware

```rust
use olivaw_wire::{Field, Framing, Group, MAX_ENCODED, Telemeter, Ty};

static GROUPS: [Group; 2] = [
    Group { name: "imu", fields: &[
        Field::new("ax", "m/s2", Ty::I16, 119_710, -8),   // +-4 g over 16 bits, the raw count goes out
        Field::new("gz", "rad/s", Ty::I16, 532_632, -9),  // +-1000 deg/s
    ]},
    Group { name: "battery", fields: &[Field::new("v", "V", Ty::U16, 1, -3)] },
];

let mut tm = Telemeter::new("potro", "olivaw-fw 0.3", boot_number, &GROUPS, Framing::Stream);
let mut out = [0u8; MAX_ENCODED];
for _ in 0..tm.description_len() { let n = tm.describe(&mut out)?; port.write(&out[..n]); }
// each control tick:
let n = tm.data(0, now_us, &[ax_raw, gz_raw], &mut out)?;
```

- The time is when the numbers were **measured**, not when they are sent.
- Send one `describe` frame every 250 ms for ever: a computer that joins late understands the stream.
- Feed what arrives to `StreamDecoder` (or `StreamDecoder::check` for packets) and give each frame to
  `Telemeter::answer`. That is all it takes to measure the delay of the link.
- Telemetry is the first thing to drop when there is no time or no room. Never wait for it in a
  control loop.
- `clipped()` above zero means a scale is wrong.

## Room on the link

A sample of six `i16` takes 12 bytes of numbers and 13 around them. At 100 Hz that is 2.5 kB/s; a
serial port at 115200 baud carries 11.5 kB/s. Above about 300 samples a second of everything
together, raise the baud rate or use Wi-Fi.
