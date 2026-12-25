# From a robot at home to a robot at work

Someone says: "we have a machine X, we want it connected, and a robot that does Y so that the customer
gets Z". A vending machine that sells through an app and a rover that brings the item, for example.
This page says what can be reused from here and what is missing. It is a checklist, not a promise.

## The example, piece by piece

```mermaid
flowchart LR
  APP[customer's app] --> CLOUD[orders, stock, payment provider]
  CLOUD <--> VM[vending machine, ESP32]
  CLOUD <--> HUB[site hub]
  HUB <--> ROVER[rover]
  VM -- item in the tray --> ROVER
  VM -. telemetry .-> LOG[(runs)]
  ROVER -. telemetry .-> LOG
```

| Piece | What exists here | What is missing |
| --- | --- | --- |
| Telemetry of any device | `olivaw-wire`: names, units, events, over USB, UDP or an MQTT payload. A vending machine is a device with other groups (`motor`, `door`, `stock`) | nothing for this part |
| Look at it, compare it with yesterday | the recorder, the viewer, the run file | storage for many devices over months |
| Commands from outside | on purpose, not in this link | a command channel with identity, permissions, expiry, an answer for every command, and a record of who asked |
| Moving on its own | the hub's map, the rover's odometry and EKF, in simulation | none of it has driven a real delivery |
| Payment | nothing, and it should stay so | a payment provider. Card data never touches our code or our boards |
| The hand-over | nothing | a tray, a sensor that proves the item is really there, and what happens when it is not |

## What "ready for production" asks, whatever the product

Each line is a question with a written answer before the first paying customer.

**Safety.** What can it hit, pinch, burn or drop, and what stops it? Stopping must work with the
network down, the app closed and the main program hung. Who may stand near it?

**The law.** Radio, electrical safety, batteries, machines among the public, sidewalks, personal data.
It depends on the country and needs a professional, not this page.

**Security.** Each device its own key, no shared password, encrypted links, signed updates, a way to
lock out a stolen device. Today's telemetry on Wi-Fi is readable by anyone on the same network: fine
on a bench, not in a shop.

**Commands and money.** Every order has one number, and doing it twice gives one item. After a power
cut the machine knows what it had already delivered. Stock is counted by a sensor, not only by
subtraction.

**Updates.** A new version goes to one device first, and a bad one goes back by itself.

**When it breaks.** Who is told, how fast, and what can they see? The events and the last minutes of
telemetry are what they will want: record them always, not only when testing.

**Parts.** Hobby motors and printed gears are for learning. Hours of life, spare parts and price in
quantity decide the real ones. The simulator helps here: put the new motor's numbers in and see.

**Proof.** A list of tests with numbers: so many deliveries without help, on these floors, with this
load. Kept with the recorded runs.

## In which order

1. Write the one sentence of what the customer gets, and how to tell that it worked.
2. The machine alone, connected and logged, moved by hand from a screen.
3. The robot alone, on the real floor, with a person next to it.
4. Together, with a person next to it.
5. Only then without the person, in one place, watched from afar.

Record from step 2 on. The runs are the most convincing thing you can show a sponsor or a client, and
they are honest: they say what was real and what was simulated.
