# The viewer

See a run on your Mac: the robot in 3D, its signals over time, and a real run laid over a simulated
one. It runs only on this computer, sends nothing anywhere, and **has no button that moves a robot**.

```sh
cd olivaw-twin/viewer && pnpm install && pnpm build     # once, and after a change to the viewer
cd ../core && uv run twin view                          # opens the browser; Ctrl-C to stop
```

![One run](img/viewer-run.png)

## Look at a run

The newest run opens by itself. Press another one in the list to open it.

| You want to | Do this |
| --- | --- |
| play and pause | space, or the black button |
| go one step | left and right arrow; with shift, ten steps |
| go to a moment | click in a plot, or drag the time line |
| zoom in time | wheel over a plot, pinch, or the `+` and `-` buttons; `All` goes back |
| move in time | drag a plot, or swipe sideways |
| read a value | point at the curve: every plot shows its value at that moment |
| choose signals | tick them in the list; the cross on a plot takes it away |
| turn the robot | drag in the 3D view; the wheel goes nearer; `Reset view` goes back |

The black line is the same moment in all the plots and in the 3D view. Floor squares are 10 cm.
Marks under the time line are events: a dot is a note, a triangle a warning, a red diamond a fault.
Click one to go there.

Units are always written next to the signal. Files hold radians. `Angles in: degrees` shows degrees
instead, and then every label says `°`.

## Lay one run over another

Open the real run, then press **B** next to the simulated one. A is orange and solid. B is blue: a
thinner line, and a see-through robot.

![Two runs](img/viewer-compare.png)

B is moved in time so that both do the same thing at the same moment. `Comparison` says by how much
and which signal was used, then gives the overall gap, the warnings, and a table of every signal both
runs have. Where the curves are the same you see orange on both sides of the blue.

A real robot sends its signals, not the place of each of its parts, so **a real run alone has no 3D**.
With a simulated run as B you see that robot, in blue: it is the simulation, not what the real one did.

## How far to believe it

The card at the top always says what a run is:

- **Simulated**, and how many of its numbers nobody has measured. `About` lists them.
- **Real**, and how many frames were lost on the way.
- **Camera** or **Bench**, for the other two sources.
- **Cut**, when the recording did not end properly. What was saved before the cut is shown.

## Live

`twin record` prints the address of its live page ([03](03-record.md)). It shows the last 30 seconds,
the events, and how many samples arrive each second.

![Live](img/viewer-live.png)

*The robot in this picture is a test program, not hardware.*

If the robot stops talking, the page says so and counts the seconds. The round trip and the lost
frames are written to the file as `link.rtt` and `link.lost`, but the recorder does not send them to
the live page yet: there they read "not sent".

## On a narrow window

Below 1100 pixels everything stands in one column. The server answers only this Mac, so a phone
cannot open it.

<img src="img/viewer-phone.png" alt="The viewer in a narrow window" width="260">

## When something is wrong

| You see | Why |
| --- | --- |
| "The viewer is not built yet" | run `pnpm install && pnpm build` in `viewer/` |
| "The server does not answer" | `twin view` was stopped: start it again and reload |
| "Nobody is sending" on the live page | this page belongs to `twin view`, or the robot is off |
| simple boxes instead of the real robot | nobody has made its `mesh.json` yet; the movement is the same |
| "cannot be compared" | the two runs do not overlap in time, or disagree on a unit; the text says which |

## Change it

`pnpm dev` in `viewer/`, with `twin view` running, shows changes at once on port 5174. `pnpm verify`
must be green: types, lint, tests, build. What can be tested without a browser is in `src/lib/`
(reading the binary answers, time, units, shapes, the live memory); `src/features/` only draws it.
