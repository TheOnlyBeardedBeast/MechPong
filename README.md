# MechPong

MechPong is an electromechanical recreation of Atari's *Pong*. Instead of drawing
the ball on a screen, a gantry carrying the ball is moved across a physical
playfield by three stepper motors, while each player drives a motorized paddle
with a rotary encoder. A Raspberry Pi Pico (RP2040) on a custom PCB runs the game
loop, motion control, collision prediction, scoring, and sound.

## Features

- **Two-axis ball motion** — a NEMA 17 motor drives the X carriage, while two
  NEMA 23 motors move the Y gantry in lockstep.
- **Physical paddles** — two encoder-driven, NEMA 23-powered paddles with homing
  limit switches.
- **PIO-generated step pulses** — RP2040 PIO state machines toggle the step pins,
  keeping step timing precise while the CPU computes trajectories.
- **Dual-core firmware** — core 0 runs the game state machine, core 1 services the
  steppers.
- **Predictive collision detection** — hit detection projects where the ball and
  paddle will be when the ball reaches the contact line, compensating for
  acceleration and paddle motion.
- **Atari-style gameplay** — the return angle depends on where the ball strikes
  the paddle, and the serve angle depends on paddle speed at launch.
- **AI opponent** — hold a serve button for at least three seconds in standby to
  play against a predictive AI on the opposite paddle.
- **Sound** — a Robertsonics WAV Trigger board plays effects over UART.
- **Scoreboard support** — serial 7-segment display support exists in
  `lib/ScoreBoard` (currently disabled; see [Notes](#notes)).

## Gameplay

- From standby, press either player's serve button briefly (< 1 s) to start a
  two-player match.
- Hold a serve button for 1 s up to 3 s to run calibration.
- Hold a serve button for at least 3 s to start a match against an AI opponent.
  The player whose button was held keeps their paddle; the AI controls the other
  paddle. If the AI is selected to serve, it launches automatically after a short
  delay.
- During the serve state, press the shooter's button to launch the ball. The
  paddle's velocity at that moment biases the serve angle.
- The ball bounces off the top and bottom walls; the return angle is determined
  by where the ball hits the paddle.
- The first player to reach **5 points** wins. The machine then re-centers the
  playfield and returns to standby.
- Ball speed follows the Atari-style hit counter controlled by
  `SPEED_SCALING` in `lib/Utils/Configuration.hpp`: each successful paddle hit
  advances a 4-bit counter, and the speed steps non-linearly through
  `SPEED_LEVELS` for counter ranges 0–3, 4–7, 8–11, and 12+ (maximum). A base
  speed (`SPEED_BASE`) keeps the slowest serve usable. The counter stops at 12,
  and a point resets it to 0. Set `SPEED_SCALING` to `false` for constant
  speed.
- The AI predicts where the ball will meet its paddle, including wall bounces,
  and moves the paddle there. `AI_SKILL` (0–100) in
  `lib/Utils/Configuration.hpp` controls how responsive and accurate it is:
  higher values poll faster, use more of the predicted intercept and aim with
  less error. The match mode lasts until the game returns to standby or
  calibration starts.

## Hardware

### Motors and drivers

Five stepper motors move the machine:

| Axis | Motor(s) | Pico channel |
| --- | --- | --- |
| Ball X (carriage) | 1× [NEMA 17 `17HS19-2004S1-H`][nema17] | PIO SM0 — STEP 18 / DIR 19 |
| Ball Y (gantry) | 2× [NEMA 23 `23HP22-2804S`][nema23], in lockstep | PIO SM1 — STEP 21 / DIR 20 |
| Player 1 paddle | 1× [NEMA 23 `23HP22-2804S`][nema23] | PIO SM2 — STEP 4 / DIR 5 |
| Player 2 paddle | 1× [NEMA 23 `23HP22-2804S`][nema23] | PIO SM3 — STEP 10 / DIR 11 |

Motor specifications:

- **NEMA 23 P Series** — bipolar 1.8°, 1.20 Nm (169.934 oz.in), 2.8 A,
  57 × 57 × 56 mm, 4-wire.
- **NEMA 17** — 59 Ncm (84 oz.in), insulation class H (180 °C) high-temperature
  motor.

All five motors are driven by [DM542T][dm542t] digital stepper drivers
(1.0–4.2 A, 20–50 VDC). The two NEMA 23 motors on the Y axis receive the same
step/direction signals and move in lockstep.

### Power

| Rail | Load |
| --- | --- |
| 5 V | Raspberry Pi Pico and WAV Trigger |
| 24 V | DM542T stepper drivers / motors |

The Pico is mounted on the custom MechPong PCB; fabrication files are in `PCB/`.

### Pin assignments

The machine uses a Raspberry Pi Pico (RP2040); the firmware also has a Pico 2
(RP2350) environment. Pin assignments are defined in `Pong::Pong()` in
`lib/Pong/Pong.cpp`:

| Function | GPIO |
| --- | --- |
| Ball X STEP / DIR | 18 / 19 |
| Ball Y STEP / DIR | 21 / 20 |
| Ball X limit switch | 26 |
| Ball Y limit switch | 22 |
| Player 1 paddle STEP / DIR | 4 / 5 |
| Player 1 encoder A / B | 1 / 0 |
| Player 1 home limit switch | 3 |
| Player 1 serve button | 2 |
| Player 2 paddle STEP / DIR | 10 / 11 |
| Player 2 encoder A / B | 14 / 15 |
| Player 2 home limit switch | 12 |
| Player 2 serve button | 13 |
| WAV Trigger UART TX / RX (`Serial1`, 57600 baud) | 16 / 17 |
| Status LED | `LED_BUILTIN` |

`MICRO_STEP` and all playfield, ball, and paddle dimensions live in
`lib/Utils/Configuration.hpp`, expressed in microsteps.

Sound effects are numbered tracks on the WAV Trigger's SD card:

| Track | Event |
| --- | --- |
| 1 | Wall bounce |
| 2 | Paddle hit / serve |
| 3 | Point scored |
| 4 | Match start |

## How it works

### Firmware flow

- `src/main.cpp` initializes the lookup tables and creates the `Pong` game object.
  Arduino-Pico's second core is used via `setup1()` / `loop1()`.
- Core 0's `loop()` calls `Pong::run()`. `Pong` owns a shared `PongContext`
  (ball, players, score, sound, and match state) and the current `PongState`.
  Each state class — standby, calibration, centering, match init/serve/rally,
  hit/bounce progress, align, and center-standby — advances one phase and returns
  the next state, or `NULL` to stay put.
- `GameState` remains the public state id; `main.cpp` uses it to skip encoder
  target updates during calibration, when calibration owns the jog motion.
- Core 1's `loop1()` forwards encoder targets to the paddle steppers and
  services the PIO step IRQs (one per executed step); there is no stepper
  polling loop.
- In AI mode, `PongAi` writes the AI paddle's target from core 0 each game loop.
  It shares the collision predictor's stepper model (`MotionPredict`) to
  estimate the ball's Y position at its contact line, then lets the normal
  `Paddle::update()` / stepper path move the paddle.
- `Pong` owns the game context, the two `PongPlayer` instances (paddle +
  buttons), the `ScoreBoard`, and the `WavTrigger`.

Each state is a stateless singleton; match data and hardware references live in
`PongContext`, which is passed to `enter()` and `run()`. The logical transitions
are:

| State | Responsibility | Next |
| --- | --- | --- |
| `StandByState` | Wait for a serve button; short press starts a match, 1 s hold calibrates | `CenterState` or `CalibrationState` |
| `CalibrationState` | Home both paddles and the ball, then center them | `CenterState` |
| `CenterState` | Reset the score and center the paddles and ball | `MatchInitState` |
| `MatchInitState` | Choose the server, place the ball on that side, attach the paddles | `MatchServeState` |
| `MatchServeState` | Wait for the shooter's button and launch the ball | `ServeProgressState` |
| `ServeProgressState` | Wait until the ball re-enters the playfield | `MatchRunState` |
| `MatchRunState` | Detect paddle hits, points, and wall bounces | `HitProgressState`, `BounceProgressState`, `AlignBallState`, or `AlignBallEndState` |
| `HitProgressState` | Brake X onto the contact line and apply the return shot | `ServeProgressState` |
| `BounceProgressState` | Wait until the ball leaves the wall | `MatchRunState` |
| `AlignBallState` | Move the ball to the next server's side | `MatchInitState` |
| `AlignBallEndState` | Align the ball after the match ends | `CenterStandByState` |
| `CenterStandByState` | Center the field and return to standby | `StandByState` |

### Stepping and motion

`StepperBase` implements the classic AccelStepper-style API (acceleration, max
speed, target position) and PIO step generation. `PongStepper` and
`PaddleStepper` derive from it and add the ball/paddle-specific behaviour. The
pulse program in `lib/Utils/Pulse.pio` (encoded at runtime by `Pulse.cpp`) is
loaded once into `pio0`; four state machines (SM0–SM3) drive the two ball axes
and the two paddle axes. Each command word carries the step direction and the
delay until the next step. The PIO drives DIR, pulses STEP high for 5 µs, raises
its own IRQ flag, counts out the remaining interval, then pulls the next
command. The PIO runs at 1 MHz, so its timing unit is 1 µs.

The PIO IRQ handler runs on core 1. One IRQ per executed step advances the
position, recomputes the acceleration profile and pushes the next command, so
the CPU never polls a stepper for timing. If a target changes mid-move, the
next IRQ recalculates against the new target; the step already in flight still
executes, but it is counted, so the tracked position stays exact. Calibration
jogs (`runSpeed()`) remain CPU-timed and push immediate commands. The Y state
machine feeds both NEMA 23 gantry motors, keeping them in lockstep.

Collision handling in `Paddle::tryShoot()` predicts the ball's Y position and the
paddle's Y position at the moment the ball reaches the paddle contact line, using
the same acceleration/cruise/deceleration profile as the steppers. If the ball is
within the paddle's hit zone, it returns a shot angle based on the relative
contact position. The X axis then brakes onto the contact line, and the shot is
applied once X stops, so the predicted contact point matches the real one.

### Encoders

Paddle encoders are read through GPIO interrupts using a rising-edge scheme with a
16-sample moving-average pulse filter (`lib/Utils/PulseTracker.hpp`) to reject
jitter and contact bounce. Encoder input updates `futureTarget`, which is applied
to the paddle stepper by the core 1 update loop, giving smooth, rate-limited
paddle motion.

## Repository layout

| Path | Contents |
| --- | --- |
| `src/main.cpp` | Firmware entry point and dual-core setup |
| `lib/Pong` | Game context, state interface, per-state logic, and AI paddle controller |
| `lib/Ball` | Ball kinematics, shooting, bouncing, homing |
| `lib/Paddle` | Paddle control, encoder reading, collision prediction |
| `lib/PongPlayer` | Paddle + button grouping per player |
| `lib/PaddleSubscriber` | Interface for forwarding paddle target changes |
| `lib/PongStepper` | Ball-axis stepper and paddle-subscriber bridge |
| `lib/PaddleStepper` | Paddle-axis stepper with target forwarding |
| `lib/StepperBase` | Shared stepper motion control and PIO step generation |
| `lib/WavTrigger` | Robertsonics WAV Trigger serial control library |
| `lib/ScoreBoard` | Serial 7-segment score display |
| `lib/Switch` | Limit switch / button wrapper |
| `lib/Utils` | Configuration, game state, PIO programs, math and motion helpers |
| `Mechanical (3D model)/MechPong.step` | Full mechanical assembly (STEP) |
| `PCB/PongBoard.zip.zip` | PCB fabrication archive (Gerbers, drills, fabrication data) |
| `wokwi/pio-stepper-timer` | Standalone Wokwi PIO stepper-timer test project |
| `wokwi/mechpong` | Wokwi game simulation with a custom STEP/DIR playfield display |
| `platformio.ini` | PlatformIO environments and dependencies |

## Building and flashing

MechPong uses PlatformIO and the Arduino framework with the
[Arduino-Pico](https://github.com/earlephilhower/arduino-pico) core.

1. Install [PlatformIO](https://platformio.org/) (VS Code extension recommended;
   it is already listed in `.vscode/extensions.json`) or PlatformIO Core.
2. Connect the board. `upload_protocol = picotool`; if picotool cannot reset the
   board into BOOTSEL mode automatically, hold **BOOTSEL** while plugging it in.
3. Build and upload:

```sh
# Raspberry Pi Pico (RP2040)
pio run -e pico
pio run -e pico -t upload

# Raspberry Pi Pico 2 (RP2350)
pio run -e pico2
pio run -e pico2 -t upload
```

PlatformIO installs the declared libraries automatically. The `due` and
`giga_r1_m7` environments are still present in `platformio.ini`, but the current
firmware relies on RP2040 PIO and the Arduino-Pico dual-core API, so `pico` and
`pico2` are the supported targets.

## Simulation

Two Wokwi projects live under `wokwi/`:

- `wokwi/mechpong` runs the real game code on a simulated Pico and draws the
  ball and paddles on a custom STEP/DIR playfield-display chip. See its README
  for the firmware and chip build steps.
- `wokwi/pio-stepper-timer` is a focused test of the PIO step timing and IRQ.

## Calibration

On startup the machine waits in standby. Hold either serve button for at least
one second (and release before three seconds) to calibrate:

1. Both paddles retract until their home limit switches trigger.
2. The ball carriage homes X and Y against its limit switches.
3. Paddles and ball move to their center positions, then the machine proceeds to
   a new match and waits for the shooter to serve.

Re-calibrate after moving the machine or changing belts, pulleys, or limit switch
mounting. The calibration speeds and all geometry constants are in
`lib/Utils/Configuration.hpp`.

## Notes

- `ScoreBoard` targets a serial 7-segment display on `Serial2`, but the display
  writes are currently commented out, so score changes are tracked in firmware
  only.
- GPIO 27 and 28 are not used; they are reserved on the Pico board
  (see the comment in `Pong::Pong()`).
- The WAV Trigger SD card audio files are not part of this repository.

## License

MechPong is released under the GNU General Public License v3.0. See
[LICENSE](LICENSE) for the full text.

## Acknowledgements

- [WAV Trigger](https://robertsonics.com/wav-trigger/) serial control library by
  Jamie Robertson / Robertsonics, bundled in `lib/WavTrigger`.
- [Arduino-Pico](https://github.com/earlephilhower/arduino-pico) core by Earle
  Philhower.
- [PlatformIO](https://platformio.org/).

[nema17]: https://www.omc-stepperonline.com/nema-17-high-temp-stepper-motor-59ncm-84oz-in-insulation-class-h-180c-17hs19-2004s1-h
[nema23]: https://www.omc-stepperonline.com/p-series-nema-23-bipolar-1-8deg-1-20nm-169-934oz-in-2-8a-57x57x56mm-4-wires-23hp22-2804s
[dm542t]: https://www.omc-stepperonline.com/digital-stepper-driver-1-0-4-2a-20-50vdc-for-nema-17-23-24-stepper-motor-dm542t
