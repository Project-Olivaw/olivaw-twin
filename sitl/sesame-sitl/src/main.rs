//! `sesame-sitl`: the robot's own core (`sesame-core`) with the simulator in place of its servos.
//!
//! stdin, one JSON line per 20 ms tick: `{"t_ms": 40, "cmd": "rn wf"}`. `cmd` is any line of the
//! robot's serial console and may be left out; it is handled before the tick, as on the robot.
//! stdout, one line each: `{"us": [1616, null, ...], "reply": "..."}`: the eight pulse widths in the
//! order R1 R2 L1 L2 R4 R3 L3 L4, null for a servo without pulses, and what the console answered.

use std::io::{self, BufRead, Write};

use sesame_core::{Core, CoreConfig, Persisted};

fn main() -> io::Result<()> {
    // The seed only moves the eyes. No trims: the simulated horns sit exactly where they should.
    let config = CoreConfig {
        boot_id: 1,
        rng_seed: 1,
        mac_suffix: [0; 3],
        persisted: Persisted::default(),
        display: "ssd1306",
        battery_sensing: false,
    };
    let mut core = Core::new(config, 0);
    let mut out = io::stdout().lock();
    for line in io::stdin().lock().lines() {
        let line = line?;
        let answer = match serde_json::from_str::<serde_json::Value>(&line) {
            Err(e) => serde_json::json!({ "error": e.to_string() }),
            Ok(v) => match v["t_ms"].as_u64() {
                None => serde_json::json!({ "error": "t_ms is missing" }),
                Some(now) => {
                    let mut reply = String::new();
                    if let Some(cmd) = v["cmd"].as_str() {
                        core.handle_cli_line(cmd, now, &mut reply);
                    }
                    let us = core.tick(now).pulses_us;
                    while core.take_effect().is_some() {} // Wi-Fi, flash and reboots: nothing here has them
                    serde_json::json!({ "us": us, "reply": reply.trim_end() })
                }
            },
        };
        writeln!(out, "{answer}")?;
        out.flush()?;
    }
    Ok(())
}
