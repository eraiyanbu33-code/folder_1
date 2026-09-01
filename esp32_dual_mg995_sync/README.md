# Dual MG995 servo controller (ESP32) — RVM rack-and-pinion apparatus

Serial-driven controller for the two MG995 servos that drive the twin racks on the
RVM frame. You `SYNC` the pair once, then `START` / `STOP` them from the terminal.

## Which servo do you actually have?

This matters more than anything else in the code:

| Your servo | Mode | Behaviour |
|---|---|---|
| MG995 **360°, continuous rotation** (modified, or sold as "360° continuous") | `MODE CONT` (default) | Truly rotates until you send `STOP`. |
| MG995 **stock 180° positional** | `MODE POS` | Cannot rotate endlessly. Travel sweeps inside a software angle limit and halts at the end stop; reverse direction and `START` again. |

A stock MG995 has a potentiometer and mechanical stops — no amount of firmware makes it
spin continuously. If your rack needs unlimited travel, use continuous-rotation servos
(or a geared DC motor with an encoder).

## Wiring

| MG995 wire | Goes to |
|---|---|
| Orange (signal) A | ESP32 **GPIO 18** |
| Orange (signal) B | ESP32 **GPIO 19** |
| Red (V+) | External **5–6 V**, ≥ 5 A supply |
| Brown (GND) | Supply GND **and** ESP32 GND (common ground) |

- Each MG995 stalls at roughly **2.5 A**. Two of them will brown out any USB rail.
- **Do not** power the servos from the ESP32 `5V`/`VIN` pin.
- Put a **1000 µF** electrolytic across the servo rail, physically close to the servos.
- Without a common ground between the supply and the ESP32, the pulse width is undefined
  and the servos will jitter or run away.

## Build

1. Arduino IDE → Boards Manager → install **esp32** by Espressif.
2. Library Manager → install **ESP32Servo** (Kevin Harrington, John K. Bennett).
3. Open `esp32_dual_mg995_sync.ino`, select your ESP32 board, upload.
4. Serial Monitor at **115200 baud**, line ending **Newline**.

## Commands

```
SYNC             align both servos and arm the drive
START            rotate both servos in the selected direction
STOP             ramp both down and hold
CW / CCW         set direction (applied on the next START)
SPEED <0-100>    speed in percent
MODE CONT|POS    360° continuous servos, or stock 180° servos
TRIM A|B <us>    CONT: nudge a servo's stop point, e.g. TRIM A -8
GAIN A|B <f>     per-servo speed multiplier, e.g. GAIN B 0.96
OFS  A|B <deg>   POS: mechanical zero correction
INV  A|B 0|1     mirror a servo (racks facing each other)
HOME             POS: drive both back to the home angle
SAVE / LOAD      store / restore calibration in flash (NVS)
RESET            factory defaults (not persisted until SAVE)
RELEASE          detach signal, servos go limp
X                emergency stop
STATUS / HELP
```

`START` is refused until `SYNC` has completed — that is the "synchronise first" gate.

## Calibration procedure (do this once)

### Continuous-rotation servos (`MODE CONT`)

1. Power up with the pinions **disengaged** from the racks if you can.
2. Send `SYNC`. Both servos are held at their neutral pulse and should be **dead still**.
3. If one creeps, trim it until it stops:
   - creeps clockwise → `TRIM A -5` (repeat in small steps)
   - creeps counter-clockwise → `TRIM A 5`
   - typical final neutral lands somewhere in 1480–1520 µs
4. Re-run `SYNC`, confirm both are still.
5. Engage the racks. `SPEED 40`, then `START`, and watch the two racks over a long run.
   If one leads the other, slow the faster one: `GAIN B 0.96`, `GAIN B 0.93`, …
6. `STOP`, then `SAVE`. Calibration survives power cycles.

Note the honest limitation: continuous-rotation servos have **no position feedback**, so
this is open-loop speed matching. Over a long run the two racks will drift apart by some
amount no matter how well `GAIN` is trimmed. If the frame needs the two sides to stay
rigidly in step, either couple them mechanically (a shared shaft or a belt across both
pinions) or move to steppers/encoders. `SYNC` re-establishes the baseline each time.

### Stock 180° servos (`MODE POS`)

1. `MODE POS`, then `SYNC` — both servos walk to the home angle (90°) together.
2. If the racks are not level with each other at home, correct one: `OFS B 3.5`.
3. `SAVE`.

## Mirrored mounting

The two servos sit on opposite sides of the frame, so one is mounted mirrored: the same
pulse drives the racks in *opposite* directions. `INV B 1` is the default and flips servo
B so both racks travel the same way. If your build has them oriented identically, set
`INV B 0` and `SAVE`.

## What SYNC does

- **CONT**: holds both at their calibrated stop point, settles, then nudges both slowly in
  the run direction to take up gear backlash so both pinions load the same tooth flank,
  settles again, and arms the drive.
- **POS**: walks the shared travel angle to home at half speed so both pinions arrive
  together, then arms the drive.

Both paths are non-blocking state machines — the serial terminal stays responsive, and `X`
is honoured at any point.

## Behaviour notes

- Speed is **ramped** (0→100 % in ~0.5 s) on every start and stop. That soft start is what
  keeps the printed racks and gear teeth from being shock-loaded, and it stops the two
  servos drawing their stall current simultaneously.
- Sending `CW`/`CCW` while running does **not** flip direction under load — it ramps the
  drive down first; send `START` to run the new way.
- The control tick is 50 Hz, matching the MG995 frame rate. There is no `delay()` in the
  main loop.
