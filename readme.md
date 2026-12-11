# pilgrim

An autonomous line-following robot on a Raspberry Pi Pico, written in MicroPython.

It follows black tape through straights, curves and right-angle corners, slows itself
down through turns, searches for the line when it loses it, and stops for an obstacle
in front of it.

The code is split so that the control logic has no hardware in it at all — the same
`src/` that runs on the robot runs on a PC against a simulated track, so most changes
can be tested before anything is deployed.

**Contents** — [Hardware](#hardware) · [Pin map](#pin-map) · [How it works](#how-it-works) ·
[Layout](#repository-layout) · [Quick start](#quick-start) · [Make targets](#make-targets) ·
[Bring-up](#bring-up-and-measurement) · [Testing](#testing) · [Tuning](#tuning) ·
[Troubleshooting](#troubleshooting) · [Limitations](#known-limitations)

---

## Hardware

| Part | What it is | Notes |
|---|---|---|
| Raspberry Pi Pico | RP2040 microcontroller | MicroPython |
| L9110S | Dual H-bridge motor driver | Two PWM inputs per channel |
| TT gear motors ×2 | Brushed DC with gearbox | Differential drive, no encoders |
| HW-870 (TCRT5000) ×2 | IR reflectance sensor module | 4-pin version, `A0` analog output used |
| HC-SR04 | Ultrasonic rangefinder | 5 V part, echo divided down to 3.3 V |
| LD1117V33 | 3.3 V linear regulator | TO-220, marked `LD33V` |
| 4×AA battery pack | ~6.4 V fresh | Switched, feeds driver and regulator |

Two-wheel acrylic chassis with a front caster.

---

## Pin map

<div align="center">
  <img src="docs/pinout.png" alt="Raspberry Pi Pico pin assignment" width="640">
</div>

| Pico pin | Direction | Connects to | Set in `config.py` |
|---|---|---|---|
| GP0 | out | L9110S `A-1A` | `LEFT_PINS` |
| GP1 | out | L9110S `A-1B` | `LEFT_PINS` |
| GP2 | out | L9110S `B-1A` | `RIGHT_PINS` |
| GP3 | out | L9110S `B-1B` | `RIGHT_PINS` |
| GP18 | in | HC-SR04 `Echo`, through 1:2 divider | `ECHO_PIN` |
| GP19 | out | HC-SR04 `Trig` | `TRIG_PIN` |
| GP26 (ADC0) | in | Left HW-870 `A0` | `IR_LEFT_PIN` |
| GP28 (ADC2) | in | Right HW-870 `A0` | `IR_RIGHT_PIN` |
| 3V3(OUT) | power | HW-870 `VCC` ×2 | — |
| VSYS | power | LD1117V33 `OUT` | — |
| VBUS | power | HC-SR04 `VCC` | USB only — see below |
| GND (pin 18) | ground | L9110S `GND`, battery − | — |

### Power

The pack feeds two things. The L9110S motor supply is taken straight off the pack, so
motor torque tracks the state of charge. Logic power goes through the LD1117V33 into
`VSYS`, which accepts 1.8–5.5 V. Everything shares one ground rail, including the
battery negative.

`VBUS` is only live when USB is plugged in. The HC-SR04 is wired there, so **obstacle
detection does not work on battery alone** — the sensor returns no echo, which the code
treats as a clear path. Give the HC-SR04 its own 5 V source if you need it untethered.

Echo is 5 V logic into a 3.3 V pin, so it goes through a 1:2 divider. Do not connect it
directly.

---

## How it works

### Start-up

1. The onboard LED comes on and the robot waits `START_DELAY_MS` (2 s) so you can let go.
2. It sweeps: spins left until the sensor readings change and then settle, then back
   right across the line and as far again. This learns the white and black reference
   levels for each sensor without you having to type any numbers.
3. If the sweep found no usable contrast, it falls back to the saved calibration in
   `cal.json`. If there isn't one, it blinks fast and waits for BOOTSEL.
4. It works out whether the tape is wide enough to cover both sensors at once, and —
   if `IR_AUTO_SIDES` is on — whether the two sensor wires are swapped, correcting for
   it in software.

### Control loop (100 Hz)

Each sensor's raw ADC reading $r$ is normalized to a darkness $n$, 0 over white and 1
over the tape:

$$n = \frac{r - r_{\text{white}}}{r_{\text{black}} - r_{\text{white}}}$$

The position error is the difference between the two:

$$e = n_L - n_R \qquad e \in [-1, 1]$$

Positive $e$ means the line is off to the left. A proportional-derivative term turns
that into a steering correction, clamped to `TURN_MAX`:

$$\Delta = K_p\, e + K_d\, \frac{de}{dt}$$

Base speed is scheduled down as the error grows, so the robot slows itself through
curves and runs at `FAST` on straights:

$$u_{\text{base}} = u_{\text{fast}} - \left(u_{\text{fast}} - u_{\text{slow}}\right)
\min\!\left(1,\ \frac{\lvert e \rvert}{e_{\text{curve}}}\right)$$

The two wheel commands are then

$$u_L = u_{\text{base}} - \Delta \qquad u_R = u_{\text{base}} + \Delta$$

Finally each nonzero command is remapped to start above that motor's measured deadband,
so a small command still actually turns the wheel instead of just buzzing:

$$d = d_{\min} + \left(1 - d_{\min}\right)\lvert u \rvert$$

### Losing the line

The follower is a small state machine: `follow` → `lost` → `gave up`.

Whenever the error is large enough, the robot remembers which side the line was on.
When both sensors go below `LOST_LEVEL` it decides whether that's normal or not — a
**wide** line that covers both sensors is never out of view while you're on it, so going
blind means lost; a **narrow** line disappears between the sensors when you're centred,
so it only counts as lost if the line was last seen clearly off to one side. Once lost,
it pivots toward the remembered side for up to `LOST_MS`, then stops and waits to be put
back on a line.

### Obstacles

The HC-SR04 is pinged every `PING_EVERY_MS`. Two consecutive readings closer than
`STOP_CM` stop the robot; it drives on once something reads beyond `CLEAR_CM`. A timeout
(no echo) is treated as a clear path, which is deliberate — it means an unpowered or
missing sensor never bricks the robot, at the cost of dropouts releasing the stop early.

### Status LED

| LED | Meaning |
|---|---|
| Steady on | Following the line |
| Slow blink (500 ms) | Lost the line and searching, or paused |
| Fast blink (100 ms) | Obstacle ahead, or calibration failed |

BOOTSEL pauses and resumes.

---

## Repository layout

```
src/                 deployed to the Pico
  main.py            entry point: builds the Robot and runs it
  robot.py           wires config to hardware, runs the loop, LED and BOOTSEL
  follower.py        all control logic — no hardware imports, runs on a PC
  config.py          every pin and tuning value lives here
  car.py             two-wheel differential drive
  motor.py           one L9110S channel
  linesensor.py      two HW-870 modules, calibration levels, save/load
  ultrasonic.py      HC-SR04 ping
bringup/
  bringup.py         measurement tool, run over mpremote mount (never deployed)
  results.json       measured values, written by the tool
tests/
  host/sim.py        fake machine/rp2 + physics model of robot and track
  host/test_*.py     logic and whole-robot tests, no hardware
  hw/*.py            on-device checks
Makefile
```

`bringup/` sits outside `src/` on purpose, so `make deploy` never copies it to the Pico.

---

## Quick start

```bash
make setup          # venv + MicroPython stubs, for editor completion
make test           # logic + simulation tests, no robot needed
make once           # wipe the Pico, copy src/, reset
```

Then unplug USB, put the robot on the line, and switch on the pack. It waits two
seconds, sweeps to calibrate, and goes.

To iterate without copying anything to the Pico, `make run` mounts `src/` over USB and
runs `main.py` from your disk.

---

## Make targets

| Target | What it does |
|---|---|
| `make help` | List every target |
| `make setup` | Create `.venv` and install `micropython-rp2-stubs` |
| `make run` | Mount `src/` and run `main.py` from the PC — nothing copied |
| `make deploy` | Copy all of `src/` to the Pico and reset, so it runs on boot |
| `make once` | `wipe` then `deploy` — the one to use when something is stale |
| `make wipe` | Delete every file on the Pico |
| `make test` | Run the host logic and simulation tests |
| `make hw-motors` | On-device: forward, back, spin left, spin right |
| `make hw-sensors` | On-device: live `A0` readings as a fraction of 3.3 V |
| `make hw-sonar` | On-device: HC-SR04 distance |
| `make hw-calibrate` | On-device: run the start-up sweep and print what it learned |
| `make ls` | List files on the Pico |
| `make reset` | Reset the Pico |
| `make devices` | List connected serial devices |
| `make print` | Show which sources and directories `deploy` would copy |
| `make clean` | Remove `.venv` and `__pycache__` |

---

## Bring-up and measurement

`bringup/bringup.py` is the tool for getting the numbers that go into `config.py`. It
runs on the Pico over a mounted folder and writes its results back to your computer.

```bash
mpremote mount bringup repl
>>> import bringup as b
>>> b.help()
```

Every test saves to `bringup/results.json` as it finishes, so a crash or a `Ctrl-C`
doesn't lose what you already measured. `Ctrl-]` exits the REPL.

| Command | Measures | Robot should be |
|---|---|---|
| `b.info()` | Firmware version, LED, BOOTSEL support | Anywhere |
| `b.pins()` | Which wheel each of GP0–GP3 drives, and which way | Wheels lifted |
| `b.deadband()` | Lowest duty that actually turns each wheel | On the floor |
| `b.straight()` | Drift over a straight run, and the trim to correct it | ~1.5 m clear floor |
| `b.ir_live()` | Live reflectance readings | Anywhere |
| `b.ir()` | Each sensor over white and over black | Over the tape |
| `b.sonar_live()` | Live distance | Anywhere |
| `b.sonar()` | Accuracy at 10, 20, 30 cm | Facing a flat object |
| `b.battery()` | Pack voltage at rest and under load | Wheels lifted, multimeter |
| `b.measure()` | Wheel track and track dimensions | Ruler |
| `b.summary()` | Everything as a markdown table → `results.md` | — |

To move one wheel by hand: `b.l(1)`, `b.r(-1)`, `b.both(1, 1)`, `b.r(0.5, 3)` for half
power for three seconds, `b.stop()` to cut the motors.

**The values measured here are not read automatically.** Copy them into `config.py` —
`b.pins()` sets `LEFT_PINS` / `RIGHT_PINS` / `*_INVERT`, and `b.deadband()` sets
`LEFT_DEADBAND` / `RIGHT_DEADBAND`. The deadbands drift as the pack drains, so re-measure
them if the robot starts behaving differently on a fresh set of batteries.

---

## Testing

Three levels, cheapest first.

**Host tests** — `make test`. `tests/host/sim.py` fakes MicroPython's `machine`, `rp2`
and timing, and models two wheels, two sensors over a tape track and the HC-SR04. The
real `src/` code drives it. No robot, no USB, runs in a second. Because `follower.py`
imports nothing from `machine`, the entire control law is covered here.

**Hardware checks** — `make hw-motors`, `hw-sensors`, `hw-sonar`, `hw-calibrate`. One
subsystem each, run over a mounted folder so nothing is copied to the Pico. Use these to
confirm wiring after any change to the chassis.

**Track tests** — deploy and drive it. Straights, gradual curves, near-90° corners, and
a figure-eight with a self-crossing. Set `DEBUG = True` in `config.py` to print state,
sensor darkness, error and wheel commands five times a second.

---

## Tuning

Everything lives in `src/config.py`. The ones worth touching:

| Setting | Default | Raise it to… |
|---|---|---|
| `FAST` | 0.30 | Go faster on straights |
| `SLOW` | 0.10 | Carry more speed through curves (overshoots sooner) |
| `CURVE_ERR` | 0.6 | Hold `FAST` further into a curve |
| `KP` | 0.6 | Steer harder — too high and it weaves |
| `KD` | 0.02 | Damp the weave; too high and it twitches on noise |
| `TURN_MAX` | 0.6 | Allow sharper correction |
| `LEFT_DEADBAND` / `RIGHT_DEADBAND` | 0.64 / 0.48 | Measured, not tuned — see bring-up |
| `STOP_CM` / `CLEAR_CM` | 15 / 25 | Stop further out / resume further out |
| `LOST_MS` | 2000 | Search longer before giving up |
| `SEARCH_SPEED` | 0.15 | Pivot faster while searching |
| `LOOP_MS` | 10 | — lower is faster; 10 ms is 100 Hz |
| `DEBUG` | False | Print state five times a second |

---

## Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| Motors buzz or hiss, nothing turns | Pack depleted, or one cell in backwards | Measure the pack **under load**, not at rest. A reversed cell reads ~3.0 V instead of 6.0 V because it subtracts |
| Pico resets at random while driving | Same as above — motor current dragging the rail down | Fresh cells; check the regulator output under load |
| One wheel stalls one way, free-spins the other | Stripped gearbox teeth | Replace the motor |
| Spins in place at a figure-eight crossing | Both sensors see the line, error goes to zero then flips sign while base speed is at `SLOW` | Known limitation of two sensors — see below |
| `Calibration failed: the sweep saw no line` | Not on the line at power-on, or sensors too far from the floor | Start it on the tape; check `make hw-sensors` shows ≥0.3 change over tape |
| Both sensors read identically | The two `A0` wires are in the same breadboard row | Separate rows |
| Steers the wrong way | Sensor wires swapped | `IR_AUTO_SIDES = True` corrects it at startup; otherwise swap `IR_LEFT_PIN` / `IR_RIGHT_PIN` |
| Never stops for an obstacle | HC-SR04 is on `VBUS`, which is dead on battery | Give it a separate 5 V supply |
| Stops and never resumes | Echo dropout released, then re-triggered the stop | Raise `CLEAR_CM`, or require more consecutive clear readings |
| `MemoryError` during calibration | Pico heap fragmented | Calibration already uses fixed `array("H")` buffers; lower `Calibration(size=800)` if it recurs |
| `mpremote: command not found` | It's installed in `~/.local/bin` or a venv that isn't on `PATH` | `export PATH="$HOME/.local/bin:$PATH"` |

---

## Known limitations

- **Intersections.** With two sensors, a crossing is indistinguishable from a line: both
  read dark, error goes to zero. A third central sensor would resolve it.
- **Obstacle detection is unreliable on battery.** The HC-SR04 has no 5 V supply unless
  USB is connected, and echo dropouts release the stop condition early.
- **Gaps in the line are not handled.** The robot treats a gap as a lost line and starts
  searching rather than maintaining heading across it.
- **No encoders**, so travel speed depends on the state of charge of the pack.
