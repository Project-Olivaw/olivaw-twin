# Record a real robot

## Before you start

- Charge the battery and write its voltage in the note. Most differences between two runs are the
  battery or the floor.
- **Cable:** on the boards with an L298N, never have its 5 V wire on VIN and the USB cable connected at
  the same time.
- Put the robot down and leave it still for two seconds after power-up: it is finding the gyro's
  offset.

## By cable or Wi-Fi

```sh
twin record --list                                               # which USB ports there are
twin record --name straight --note "wood, 12.3 V, as drawn"      # cable
twin record --udp --name straight                                # Wi-Fi, same network, nothing to configure
```

Ctrl-C ends it. While it runs, the viewer shows it live. The file is in `runs/<robot>/`.

A run is worth keeping when it has:

- two seconds of standing still at the start and at the end;
- one clear thing: straight at full stick, or start and stop, or a turn. Not everything at once;
- the same thing three times. One run tells you nothing about how much runs differ.

If the USB cable is unplugged or the program is killed, what was recorded until then is still there,
and `twin info` says the file was cut.

## By phone camera: where it really was

The robot does not know how far it walked. A phone does.

1. Two round stickers of one bright colour that appears nowhere else, on the side of the robot, level,
   one behind the other. On POTRO: 70 mm apart in the middle of the hull. Wider apart, and the legs
   hide them.
2. Phone on something solid, square to the path, about 2 m away, 60 frames a second, exposure locked.
   Close and with a wide lens the edges of the picture lie.
3. Measure the distance between the sticker centres.

```sh
twin track walk.mov --robot potro --apart 70 --colour ff00cc --moves right
twin merge last-real.mcap last-track.mcap        # lines both up by the pitch both saw
```

It says how much the distance between the stickers varies in the video. Over 2 %, move the camera
back.

In a test with a simulated video the position came back within 6 mm over the whole path.

## A robot whose firmware prints text

`twin record --robot lazaro --text` uses that robot's own reader. To see which robots have one, look
for `reader.py` in `core/src/olivaw_twin/robots/`.

## When nothing arrives

| What you see | Look at |
| --- | --- |
| "(nobody yet)" for ever, cable | right port, right speed (`--baud`), firmware built with telemetry |
| the same, Wi-Fi | same network; macOS asks once if the terminal may use the local network: say yes |
| samples but a growing "lost" | cable: too much data for the speed. Wi-Fi: distance |
| a warning about a unit | the firmware names a known signal with another unit: fix the firmware |
| no `imu` | it was never still for 1.3 s, or the wires: the robot's log says which |
