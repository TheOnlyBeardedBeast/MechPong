# MechPong

MechPong is an electromechanical recreation of the classic game *Pong*. Instead of drawing
the ball on a screen, a gantry carrying the ball is moved across a physical
playfield by three stepper motors, while each player drives a motorized paddle
with a rotary encoder. A Raspberry Pi Pico 2 (RP2350) on a custom PCB runs the
game loop, motion control, collision prediction, scoring, and sound; the
firmware also builds for the original Pico (RP2040) and the Waveshare
RP2350B-Plus-W (RP2350B).

## Video

[![MechPong mechanical Pong table in action](docs/mechpong-video.jpg)](https://www.youtube.com/watch?v=DTx7fZqBJQU)

Watch the working machine in action: [DIY Mechanical Pong Table - Boot, Idle, AI vs Player, Calibration](https://www.youtube.com/watch?v=DTx7fZqBJQU).

## Features

- **Two-axis ball motion** — a NEMA 17 motor drives the X carriage, while two
  NEMA 23 motors move the Y gantry in lockstep.
- **Physical paddles** — two NEMA 23-powered paddles with homing limit switches,
  each controlled by a 2-channel rotary encoder with 1200 pulses per rotation.
- **PIO-generated step pulses** — RP2350/RP2040 PIO state machines toggle the
  step pins, keeping step timing precise while the CPU computes trajectories.
- **Dual-core firmware** — core 0 runs the game state machine, core 1 services
  the steppers and PIO step interrupts, with synchronized shared motion state.
- **Homing safety** — three-pass endstop calibration (fast, medium, then fine)
  runs with a 15-second timeout per homing sequence; travel targets are clamped
  to the playfield, and a failed calibration blocks new matches until homing
  succeeds.
- **Predictive collision detection** — hit detection projects where the ball and
  paddle will be when the ball reaches the contact line, compensating for
  acceleration and paddle motion.
- **Classic paddle gameplay** — the return angle depends on where the ball strikes
  the paddle, and the serve angle depends on paddle speed at launch.
- **AI opponent** — hold a serve button for at least three seconds in standby to
  play against a predictive AI on the opposite paddle.
- **AI demo mode** — hold both serve buttons together for at least ten seconds
  in standby to run an AI-vs-AI match where both paddles are AI-controlled.
- **Sound** — a Robertsonics WAV Trigger board plays effects and looped standby
  music over UART.
- **Mechanical score displays** — four Alfa-Zeta / Flipdigits magnetic
  7-segment digit modules share the WAV Trigger UART and are addressed by
  configurable identification numbers.
- **Playfield lighting** — a 167-LED WS2812B strip on GPIO 7 shows boot,
  calibration, idle and play states, localizes impact waves to the wall or
  paddle that was hit, and strobes the strip on goals.
- **Status LED and host tests** — LED patterns show standby, gesture progress,
  AI play and calibration faults; pure gameplay logic has host-side unit tests
  and CI builds.

## Gameplay

Each player has two equivalent serve buttons (GP2/GP13 primary and GP8/GP9
additional), so left- and right-handed players can use whichever button is
more comfortable. Either serve button works for every gesture and for serving.

- From standby, press either serve button of either player briefly (< 1 s) to
  start a two-player match.
- Hold a serve button for 1 s up to 3 s to start a match against an AI
  opponent (`aiHoldMs`, default 1 s). The player whose button was held keeps
  their paddle; the AI controls the other paddle. If the AI is selected to
  serve, it launches automatically after a short delay.
- Hold a serve button for at least 3 s to run calibration (`calibrationHoldMs`,
  default 3 s).
- Hold one serve button on each player together for at least `demoHoldMs`
  (default 10 s) to enter demo mode. Both paddles are then AI-controlled and
  play each other; encoder interrupts are ignored on both sides and the AI
  serves automatically.
- During the serve state, press and release either of the shooter's serve
  buttons to launch the ball; both players can serve during a match. The
  paddle's velocity at release biases the serve angle.
- To cancel a match during the serve state, hold a serve button on the
  shooter's side for `PongConfig::serveCancelHoldMs` (default **5 s**). The
  game-over sound plays, the strip strobes, the paddles and ball center, and
  the machine returns to standby.
- The ball bounces off the top and bottom walls; the return angle is determined
  by where the ball hits the paddle.
- The first player to reach `PongConfig::winScore` points (default **5**) wins.
  The winning score stays displayed for `winnerHoldMs`, then the score resets,
  the playfield re-centers and the machine returns to standby.
- Ball speed follows the hit-counter speed ramp controlled by
  `PongConfig::speedScaling` in `lib/Utils/PongConfig.hpp`: each successful
  paddle hit advances a 4-bit counter, and the speed steps through four levels
  for counter ranges 0–3, 4–7, 8–11, and 12+ (maximum). The four levels are
  derived from the reference speed table (635–3175 step/s, scaled by
  `MICRO_STEP`): level 0 starts at 635 step/s, the top level is selected by
  `PongConfig::topSpeedIndex` (0–6, default 3 = 1717 step/s), and the
  intermediate levels are spaced evenly across the table with interpolation.
  Paddle maximum speed scales proportionally with the selected top speed
  (1400 × `MICRO_STEP` at the default level 3). The counter stops at
  `speedCounterMax`, and a point resets it to 0. Set `speedScaling` to `false`
  for constant top speed.
- The AI predicts where the ball will meet its paddle, including wall bounces,
  and moves the paddle there. `PongConfig::aiSkill` (0–100) controls how
  responsive and accurate it is: higher values poll faster, use more of the
  predicted intercept and aim with less error. Lower skill values allow the
  aiming error to exceed the paddle's hit zone, so the AI can miss and be
  beaten. The match mode lasts until the game returns to standby or
  calibration starts.

### Status LED

The on-board LED shows the machine state:

- **Standby:** a short heartbeat pulse every 1.6 s.
- **Button held:** solid while below 1 s, slow blink in the AI match range
  (1–3 s), and fast blink after 3 s when calibration is armed.
- **Both buttons held:** a double blink while the demo gesture is in progress.
- **Two-player match / setup:** solid on.
- **AI match / demo mode:** a double pulse every 1.2 s.
- **Calibration:** solid on; a failed calibration flashes five short blinks.
- After a failed calibration the machine stays in standby and only accepts a
  calibration hold (at least 3 s) until homing succeeds.

### Lighting strip

A 167-LED WS2812B strip driven from GPIO 7 shows the machine's state and
gameplay events. The lighting classes are copied from the standalone
NeoPixelRing test project and wrapped by `GameLighting`:

- **Booting:** whole strip red until the first game loop runs.
- **Standby / idle:** 3-colour circular gradient (orange → magenta → azure)
  travelling around the strip.
- **Standby hold feedback:** while one serve button is held, the strip flashes
  white once at `aiHoldMs` (the AI match becomes eligible) and flashes once
  more at `calibrationHoldMs` (calibration becomes eligible).
- **Calibration:** static orange.
- **Match:** dim 15% white glow.
- **Wall / paddle hit:** an impact wave expands from the LED index matching the
  hit position, while the dim glow stays on. The strip runs around the
  playfield in four segments:

| Hit | Input position | LED indices |
| --- | --- | --- |
| Y-minimum wall (Y = 0) | ball X 0 → `gameplayAreaX` | 2 → 43 (ascending) |
| Player 1 paddle | paddle 0 → `paddleLimit` | 48 → 81 |
| Y-maximum wall (Y = `gameplayAreaY`) | ball X 0 → `gameplayAreaX` | 127 → 86 (descending) |
| Player 2 paddle | paddle 0 → `paddleLimit` | 164 → 132 (descending) |

- **Goal:** full-strip white strobe (three blinks), then back to the dim glow.

`GameLighting` queues core 0 events and is rendered from `loop1()` on core 1 so
the strip keeps animating while core 0 blocks in goal settle, standby holds or
calibration. FastLED uses PIO1 because all four PIO0 state machines are claimed
by the steppers. Strip pin, LED count, brightness and the FastLED power limiter
are in `lib/Utils/Configuration.hpp`. The
Wokwi build compiles lighting out with `PONG_LIGHTING_ENABLED=0` because the
simulator has no WS2812 PIO peripheral.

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

### Stepper driver control signals

Driving the stepper controller inputs requires more current than the Pico's
GPIOs can provide directly. On the custom MechPong PCB, transistors are used to
control the signals to the stepper controllers: each controller signal input is
supplied with a static 5 V rail, and the transistor switches the GND line. This
allows the low-current Pico GPIOs to control the higher-current driver inputs.

### Paddle encoders

Each paddle is controlled by a 2-channel rotary encoder with 1200 pulses per
rotation. Encoder channels A and B connect to the paddle's encoder inputs listed
under [Pin assignments](#pin-assignments) and are read through GPIO interrupts.

### Ball, paddles and magnets

The ball and paddles on top of the glass are coupled magnetically to the
internal mechanism beneath the glass:

- **Ball:** a 22 mm cube containing a 2×2 square of magnets arranged in
  alternating, locking orientations.
- **Paddles:** 66 × 22 × 22 mm blocks, each using 4 magnets in alternating
  orientations.
- **Magnets:** the internal mechanism beneath the glass uses N38 magnets,
  10 × 10 × 10 mm. The matching structures on top use the same arrangement with
  10 × 10 × 2 mm magnets.

### Playfield surface

The play area is composed of two layers:

1. **3 mm Dibond (aluminium composite)** — the playfield graphics are printed
   directly onto it. This surface is extremely easy to scratch.
2. **3 mm glass** — placed on top of the printed Dibond to protect its surface.

As an additional scratch-resistance measure, the ball and paddles have felt pads
on their undersides, and the moving mechanism beneath the play area also has
felt pads.

### Power

| Rail | Load |
| --- | --- |
| 5 V | Raspberry Pi Pico 2 and WAV Trigger |
| 24 V | DM542T stepper drivers / motors |

The Pico 2 is mounted on the custom MechPong PCB; fabrication files are in `PCB/`.

### Pin assignments

The machine uses a Raspberry Pi Pico 2 (RP2350); the firmware also has Pico
(RP2040) and Waveshare RP2350B-Plus-W (RP2350B) environments. Pin assignments
are defined in `Pong::Pong()` in `lib/Pong/Pong.cpp`. On the RP2350B board the
Pico header positions for GPIO26/27/28 carry GPIO40/41/42 instead, so the ball
X limit switch uses GPIO40 there:

| Function | GPIO |
| --- | --- |
| Ball X STEP / DIR | 18 / 19 |
| Ball Y STEP / DIR | 21 / 20 |
| Ball X limit switch | 26 (40 on RP2350B / Waveshare RP2350B-Plus-W) |
| Ball Y limit switch | 22 |
| Player 1 paddle STEP / DIR | 4 / 5 |
| Player 1 encoder A / B | 1 / 0 |
| Player 1 home limit switch | 3 |
| Player 1 serve buttons (primary / additional) | 2 / 8 |
| Player 2 paddle STEP / DIR | 10 / 11 |
| Player 2 encoder A / B | 14 / 15 |
| Player 2 home limit switch | 12 |
| Player 2 serve buttons (primary / additional) | 13 / 9 |
| WAV Trigger + score display UART TX / RX (`Serial1`, 57600 baud) | 16 / 17 |
| Telemetry UART TX / RX (Waveshare RP2350B only, `Serial2`/UART1, 921600 baud) | 42 / 41 |
| Shared stepper driver enable | 6 |
| NeoPixel / WS2812B lighting strip data | 7 |
| Status LED | `LED_BUILTIN` (Pico GPIO25; Waveshare LED2 GPIO23) |

`MICRO_STEP` and all playfield, ball, and paddle dimensions are expressed in
microsteps. The default geometry values live in `lib/Utils/PongGeometry.h`
(shared with the Wokwi display chip) and initialize the runtime
`PongConfig` in `lib/Utils/PongConfig.hpp`.

GPIO 6 drives the shared enable input of all DM542T drivers: it is disabled
while the machine is idle in standby and enabled for calibration, centering
and matches. The default is active-low; set `STEPPER_ENABLE_ACTIVE_HIGH` in
`lib/Utils/Configuration.hpp` if the carrier board uses the opposite polarity.

### Unused GPIOs

On the standard Pico 2 / Pico header, every broken-out GPIO is assigned except:

- **GPIO27** — unused and reserved; do not configure it as an input, because
  the board can freeze.
- **GPIO28** — unused and reserved; same restriction as GPIO27.

GPIO23, GPIO24 and GPIO29 are not broken out on the Pico / Pico 2 header, and
GPIO25 drives the onboard status LED.

On the Waveshare RP2350B-Plus-W, GPIO40 replaces GPIO26 for the ball X limit
switch, GPIO41 (RX) and GPIO42 (TX) carry the UART1 telemetry link, and GPIO23
drives LED2. There are no unused broken-out header GPIOs on this board; the
extra pad GPIOs GPIO24–GPIO35 are unused by the firmware.

### Runtime configuration

Runtime-tunable values live in `struct PongConfig`
(`lib/Utils/PongConfig.hpp`):

- playfield geometry and paddle dimensions,
- top speed selection (derived speed levels and scaled paddle maximum speed),
  ball acceleration (`ballAcceleration`), paddle acceleration
  (`paddleAcceleration`) and paddle quick-stop acceleration
  (`quickStopAcceleration`),
- button gesture durations (`aiHoldMs`, `calibrationHoldMs`, `demoHoldMs`,
  `serveCancelHoldMs`), AI skill and AI serve delay,
- winning-score hold time (`winnerHoldMs`, default 3000 ms),
- points needed to win (`winScore`, default 5, valid 1–99),
- calibration speeds, backoff distance and timeout,
- encoder bounce threshold (`encoderMinPulseWidthUs`, default 500 µs; 0
  disables the bounce guard),
- stepper driver enable settle delay,
- identification numbers of the four serial score display modules
  (`scoreDisplayIds`: Player 1 tens, Player 1 ones, Player 2 tens, Player 2
  ones; defaults `0xF3, 0xF1, 0xF2, 0xF0`, must be unique and not the `0xFF`
  broadcast address).

`Pong` owns the active `PongConfig` and injects it into the ball, paddles,
state machine, AI and homing code via `PongContext` and object config pointers.
The future host link from the Luckfox mini computer can construct a
`PongConfig`, validate it with `isValid()`, and call
`Pong::applyConfiguration(config)`; the current configuration is available
through `Pong::configuration()`. Limits, accelerations and speed settings are
refreshed immediately, while geometry changes take effect on the next
homing/centering. Invalid updates are rejected.

Configuration that is not runtime-injectable stays compile-time:

- angle/trig table layout (`ANGLE_STEP`, `MIN_ANGLE_MUL`, `MAX_ANGLE_MUL`,
  `ANGLE_COUNT`, `DEG_RAD`) in `lib/Utils/Configuration.hpp`, because the
  lookup tables are sized and indexed at compile time;
- fixed hardware pin assignments and the driver enable polarity;
- paddle encoder increment size in microsteps (`PADDLE_ENCODER_INCREMENT`,
  currently 2);
- telemetry enablement, baud rate, pins and sample rate in
  `lib/Utils/Configuration.hpp` (enabled by default on the RP2350B where
  GPIO41/42 are available, compiled out on Pico / Pico 2);
- lighting settings (`PONG_LIGHTING_ENABLED`, `LIGHTING_LED_PIN`,
  `LIGHTING_LED_COUNT`, brightness cap and power limiter) in
  `lib/Utils/Configuration.hpp`.

Sound effects are numbered tracks on the WAV Trigger's SD card:

| Track | Event |
| --- | --- |
| 1 | Wall bounce |
| 2 | Paddle hit / serve |
| 3 | Point scored |
| 4 | Match start |
| 5 | Game over (winning point or cancelled match) |
| 6 | Idle / standby music (looped while in standby) |

Track 6 starts only once the strip enters its idle look, not during the red boot
phase, and stops when a match, calibration or demo mode starts.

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
- Core 1's `loop1()` forwards encoder targets to the paddle steppers, services
  the PIO step IRQs (one per executed step), samples telemetry when
  `TELEMETRY_ENABLED` is set, and services the lighting animation tick; there
  is no stepper polling loop. Main and core-1 loops sleep 1 ms between polls
  because the PIO IRQ owns step timing.
- Shared motion state is guarded: `gameState`, `Paddle::attached`,
  `Paddle::futureTarget` and the encoder-enable flags are `volatile`, and each
  stepper uses a Pico SDK `critical_section` so the game loop, core 1 and the
  PIO ISR never see a half-updated motion profile. Paddle target forwarding is
  also serialized with attach/detach so a point stop cannot race with a stale
  target.
- `StepperEnable` holds GPIO 6 in the disabled state during startup and
  `STAND_BY`, and enables all stepper drivers with a short settle delay before
  any calibration, centering, or match state can move an axis.
- In AI mode, `PongAi` writes the AI paddle target(s) from core 0 each game
  loop. In demo mode both sides are AI-controlled and each paddle is updated
  independently. The AI shares the collision predictor's stepper model
  (`MotionPredict`) to estimate the ball's Y position at its contact line, then
  lets the normal `Paddle::update()` / stepper path move the paddle. The
  AI-side encoder interrupts return early so they cannot race with the AI
  target updates.
- `Pong` owns the game context, the two `PongPlayer` instances (paddle +
  buttons), the `ScoreBoard`, and the `WavTrigger`.

Each state is a stateless singleton; match data and hardware references live in
`PongContext`, which is passed to `enter()` and `run()`.

```mermaid
stateDiagram-v2
    [*] --> STAND_BY

    state "Standby" as STAND_BY
    state "Calibration" as CALIBRATION
    state "Center field" as CENTER
    state "Match init" as MATCH_INIT
    state "Match serve" as MATCH_SERVE
    state "Serve progress" as SERVE_PROGRESS
    state "Match run" as MATCH_RUN
    state "Hit progress" as HIT_PROGRESS
    state "Bounce progress" as BOUNCE_PROGRESS
    state "Align ball" as ALIGN_BALL
    state "Align ball (match end)" as ALIGN_BALL_END
    state "Center for standby" as CENTER_STANDBY

    STAND_BY --> CENTER : short press (two-player)<br/>hold aiHoldMs..calibrationHoldMs (AI match)<br/>both buttons held >= demoHoldMs (AI demo)
    STAND_BY --> CALIBRATION : hold >= calibrationHoldMs<br/>(also required after a fault)
    CALIBRATION --> STAND_BY : success (centered, fault cleared)<br/>or failure (fault set)

    CENTER --> MATCH_INIT : paddles and ball centered
    MATCH_INIT --> MATCH_SERVE : ball placed, paddles attached
    MATCH_SERVE --> SERVE_PROGRESS : shooter button pressed and released<br/>or AI serve delay elapsed
    MATCH_SERVE --> CENTER_STANDBY : shooter button held >= serveCancelHoldMs (cancel match)
    SERVE_PROGRESS --> MATCH_RUN : ball enters playfield
    MATCH_RUN --> HIT_PROGRESS : paddle hit predicted
    MATCH_RUN --> BOUNCE_PROGRESS : wall contact
    MATCH_RUN --> ALIGN_BALL : point scored, no winner
    MATCH_RUN --> ALIGN_BALL_END : winning point
    HIT_PROGRESS --> SERVE_PROGRESS : X stopped at contact line
    BOUNCE_PROGRESS --> MATCH_RUN : ball leaves wall
    ALIGN_BALL --> MATCH_INIT : ball aligned
    ALIGN_BALL_END --> CENTER_STANDBY : ball stopped and winnerHoldMs elapsed
    CENTER_STANDBY --> STAND_BY : field centered

    note right of CALIBRATION
        A failed homing or centering run sets
        calibrationFault. Standby then accepts only
        a calibration hold until homing succeeds.
    end note
```

The logical transitions are:

| State | Responsibility | Next |
| --- | --- | --- |
| `StandByState` | Wait for any player serve button; short press starts a two-player match, 1–3 s hold starts an AI match, ≥3 s hold calibrates, one button on each player held for `demoHoldMs` starts AI-vs-AI demo mode; calibration fault restricts input to calibration | `CenterState`, `CalibrationState`, or stay |
| `CalibrationState` | Home both paddles and the ball, then center them | `StandByState` |
| `CenterState` | Reset the score and center the paddles and ball | `MatchInitState` |
| `MatchInitState` | Choose the server, place the ball on that side, attach the paddles | `MatchServeState` |
| `MatchServeState` | Wait for the shooter's button and launch the ball on release; holding it for `serveCancelHoldMs` cancels the match, plays the game-over sound and strobe, then centers for standby | `ServeProgressState` or `CenterStandByState` |
| `ServeProgressState` | Wait until the ball re-enters the playfield | `MatchRunState` |
| `MatchRunState` | Detect paddle hits, points, and wall bounces | `HitProgressState`, `BounceProgressState`, `AlignBallState`, or `AlignBallEndState` |
| `HitProgressState` | Brake X onto the contact line and apply the return shot | `ServeProgressState` |
| `BounceProgressState` | Wait until the ball leaves the wall | `MatchRunState` |
| `AlignBallState` | Move the ball to the next server's side | `MatchInitState` |
| `AlignBallEndState` | Align the ball after the match ends | `CenterStandByState` |
| `CenterStandByState` | Center the field and return to standby | `StandByState` |

### Stepping and motion

`StepperBase` implements the stepper motion API (max speed, target position,
acceleration profiles) and PIO step generation. `PongStepper` and
`PaddleStepper` derive from it and add the ball/paddle-specific behaviour. The
pulse program in `lib/Utils/Pulse.pio` (encoded at runtime by `Pulse.cpp`) is
loaded once into `pio0`; four state machines (SM0–SM3) drive the two ball axes
and the two paddle axes. Each command word carries the step direction and the
delay until the next step. The PIO drives DIR, pulses STEP high for 5 µs, raises
its own IRQ flag, counts out the remaining interval, then pulls the next
command. The PIO runs at 1 MHz, so its timing unit is 1 µs.

The PIO IRQ handler runs on core 1. One IRQ per executed step advances the
position, recomputes the acceleration profile and pushes the next command, so
the CPU never polls a stepper for timing. There are exactly three shared
512-entry acceleration step-interval tables: ball motion, paddle motion and
paddle quick-stop. They are built from `PongConfig::ballAcceleration`,
`PongConfig::paddleAcceleration` and `PongConfig::quickStopAcceleration`,
shared by the ball and paddle steppers respectively, and rebuilt in place when
the configuration is applied. Switching profile (for example
`Paddle::quickStop()`) only swaps the stepper's table pointer. If a target
changes mid-move, the next IRQ recalculates against the new target; the step
already in flight still executes, but it is counted, so the tracked position
stays exact. Calibration jogs (`runSpeed()`) remain CPU-timed and push
immediate commands. The Y state machine feeds both NEMA 23 gantry motors,
keeping them in lockstep.

Each axis has soft travel limits (`setPositionLimits`): ball X is clamped to
0..`gameplayAreaX`, ball Y to 0..`gameplayAreaY`, and each paddle to
0..`paddleLimit` from the active `PongConfig`. Homing positions are still
allowed outside those bounds so the post-home offsets can be represented.
Homing loops abort after `calibrationTimeoutMs` (default 15 s) and stop the
motors; centering waits use the same timeout.

Collision handling in `Paddle::tryShoot()` predicts the ball's Y position and the
paddle's Y position at the moment the ball reaches the paddle contact line, using
the same acceleration/cruise/deceleration profile as the steppers. If the ball is
within the paddle's hit zone, it returns a shot angle based on the relative
contact position. The X axis then brakes onto the contact line, and the shot is
applied once X stops, so the predicted contact point matches the real one.

### Encoders

Each paddle is controlled by a 2-channel rotary encoder with 1200 pulses per
rotation. Paddle encoder channels A and B are read through GPIO interrupts using
a rising-edge scheme with a 16-sample moving-average pulse filter
(`lib/Utils/PulseTracker.hpp`). The
average is taken over the filled samples only, so a fresh or reset window is
not biased toward zero. Edges closer than `PongConfig::encoderMinPulseWidthUs`
(default 500 µs) are rejected as contact bounce without updating the timestamp
or the window. After an idle gap longer than 250 ms the window is cleared and
the edge only re-seeds the timestamp; pulses whose moving-average interval
exceeds 80 ms (slow turning) are ignored. The filter window is also reset
whenever the paddles are attached for a new match or point. Each accepted pulse
moves `futureTarget` by `PADDLE_ENCODER_INCREMENT` microsteps (currently 2, set
in `lib/Utils/Configuration.hpp`). The updated target is applied to the paddle
stepper by the core 1 update loop, giving smooth, rate-limited paddle motion.
Interrupts for an AI-controlled paddle are ignored.

### Telemetry

Telemetry runs on UART1 through `Serial2` on **GPIO42 (TX)** and **GPIO41
(RX)** at `TELEMETRY_BAUD` (921600). Those pins are only available on the
Waveshare RP2350B-Plus-W, so telemetry is enabled by default in the `pico2b`
environment and compiled out automatically on the Pico / Pico 2 environments
where GPIO41/42 do not exist. On the RP2350B it can be disabled with
`-DTELEMETRY_ENABLED=0` in `lib/Utils/Configuration.hpp` or `build_flags`.
Because telemetry uses its own UART, it no longer shares `Serial1` with the
WAV Trigger and score displays.

When enabled, `loop1()` calls `Pong::updateTelemetry()` each millisecond on
core 1 so sampling continues while core 0 is blocked in a state transition.
Position frames are emitted at `TELEMETRY_RATE_HZ` (default 30 Hz), and
gameplay events are queued as they occur. Encoding and transmission are
non-blocking: complete frames are queued in a 128-byte ring (guarded by a
critical section because events come from core 0 and position sampling runs on
core 1) and drained to `Serial2` only while `Serial2.availableForWrite()`
reports room. When the ring is full the new frame is dropped and counted.

Every frame is fixed at 18 bytes and little-endian. The first eight bytes are
a common header, with byte 2 selecting the frame type:

| Offset | Size | Field |
| --- | --- | --- |
| 0 | 2 | Sync bytes `0xA5 0x5A` |
| 2 | 1 | Frame type: `0x01` position, `0x02` event |
| 3 | 1 | Sequence (increments per frame attempt of either type, including drops) |
| 4 | 4 | `time_us_32()` timestamp (µs) |

**Position frame (`0x01`)**

| Offset | Size | Field |
| --- | --- | --- |
| 8 | 2 | Ball X (microsteps, `int16_t`) |
| 10 | 2 | Ball Y (microsteps, `int16_t`) |
| 12 | 2 | Player 1 paddle position (microsteps, `int16_t`) |
| 14 | 2 | Player 2 paddle position (microsteps, `int16_t`) |
| 16 | 1 | `GameState` enum value |
| 17 | 1 | CRC-8 over bytes 0–16 (polynomial `0x07`, initial value `0x00`) |

**Event frame (`0x02`)**

| Offset | Size | Field |
| --- | --- | --- |
| 8 | 1 | Event code (see table below) |
| 9 | 1 | Event argument |
| 10 | 2 | Event detail (`uint16_t`, little-endian) |
| 12 | 5 | Reserved, zero |
| 17 | 1 | CRC-8 over bytes 0–16 (polynomial `0x07`, initial value `0x00`) |

| Code | Event | Argument | Detail |
| --- | --- | --- | --- |
| `0x01` | Paddle hit | Paddle index (`0`/`1`) | Outgoing shot angle in degrees |
| `0x02` | Wall bounce | Wall (`0` for `Y=0`, `1` for `Y=gameplayAreaY`) | Ball X in microsteps at contact |
| `0x03` | Goal | Scoring player (`0`/`1`) | Packed scores: Player 1 in low byte, Player 2 in high byte |
| `0x04` | State change | New `GameState` value | Previous `GameState` value |
| `0x05` | Serve | Server (`0`/`1`) | Launch angle in degrees |
| `0x06` | Match end | Winning player (`0`/`1`) | Final packed scores, same layout as Goal |

At 30 Hz the position stream is 540 B/s. The `GameState` byte lets a renderer
snap instead of interpolating across resets such as centering or ball
alignment. Paddle-hit events are timestamped when the ball's X brake finishes
at the contact line and the return shot is applied; wall-bounce events are
timestamped when the ball reaches or rebounds off the top/bottom wall. Goal
events fire as soon as the point is awarded, followed by MatchEnd when the
winning score is reached; StateChanged fires on every state-machine
transition (including after the post-goal settle delay).

### Audio

Sound commands are written to the WAV Trigger on `Serial1`. `Pong::run()`
periodically drains the serial receive path with `WavTrigger::update()` every
50 ms so replies cannot fill the UART buffer while the game loop is busy.

### Score displays

Four Alfa-Zeta / Flipdigits magnetic 7-segment digit modules share `Serial1`
with the WAV Trigger at 57600 baud. Each module has a configurable address and
uses the Alfa-Zeta 5-byte serial frame:

```text
0x80 | 0x89 | <address> | <seven-segment mask> | 0x8F
```

- `0x80` — frame start
- `0x89` — display data immediately and refresh (`0x8A` is supported by the
  Wokwi chip for delayed refresh)
- `<address>` — module identification number (`0x00`–`0xFE`; `0xFF` broadcasts)
- `<seven-segment mask>` — digit segment map `0–9` from the original
  `ScoreBoard` table (`0x3F`, `0x06`, `0x5B`, `0x4F`, `0x66`, `0x6D`, `0x7D`,
  `0x07`, `0x7F`, `0x6F`)
- `0x8F` — frame end

The WAV Trigger ignores these frames because its parser expects the `0xF0 0xAA`
preamble and resets on any other byte sequence; the segment masks are never
`0xAA`. Default module addresses are `0xF3` Player 1 tens, `0xF1` Player 1 ones
(the original Player 1 address), `0xF2` Player 2 tens and `0xF0` Player 2 ones
(the original Player 2 address). The mapping is runtime configurable through
`PongConfig::scoreDisplayIds`.

`ScoreBoard` (`lib/ScoreBoard/ScoreBoard.hpp`) writes the digit frames whenever
a score changes or the configuration is reapplied; `resetScore()` sends an
Alfa-Zeta broadcast frame so all modules show `0`. During calibration the four
digits display `CALI` (`showCalibration()`), then return to the score display
when centering begins or calibration fails. The shared protocol constants and
maps live in `lib/Utils/ScoreDisplayProtocol.h`: digits `0–9`, a full
case-insensitive A–Z letter map using readable mixed upper/lowercase glyphs
(for example capital `A` but lowercase `r`, `b`, `d`, `n`, `q`, `t`, `v`, `y`),
`-`, and blank. `ScoreBoard::showText()` sends up to four characters across the
four physical digits. The display modules are listen-only and share the same
TX/RX pair as the WAV Trigger.

## Repository layout

| Path | Contents |
| --- | --- |
| `src/main.cpp` | Firmware entry point and dual-core setup |
| `lib/Pong` | Game context, state interface, per-state logic, status LED, and AI paddle controller |
| `lib/Ball` | Ball kinematics, shooting, bouncing, homing |
| `lib/Paddle` | Paddle control, encoder reading, collision prediction |
| `lib/PongPlayer` | Paddle + button grouping per player |
| `lib/PaddleSubscriber` | Interface for forwarding paddle target changes |
| `lib/PongStepper` | Ball-axis stepper and paddle-subscriber bridge |
| `lib/PaddleStepper` | Paddle-axis stepper with target forwarding |
| `lib/StepperBase` | Shared stepper motion control, travel limits, locking, and PIO step generation |
| `lib/WavTrigger` | Robertsonics WAV Trigger serial control library |
| `lib/ScoreBoard` | In-firmware score tracking and serial mechanical display output |
| `lib/Telemetry` | Non-blocking binary position telemetry over `Serial2` (UART1, RP2350B only) |
| `lib/GameLighting` | WS2812B strip effects, hit-to-LED mapping and the queued lighting controller |
| `lib/Switch` | Limit switch / button wrapper |
| `lib/Utils` | Runtime configuration, compile-time angles/geometry, game state, PIO program, math helpers |
| `test/host` | Host-side unit tests and minimal Arduino/Pico mocks |
| `.github/workflows/ci.yml` | CI: host tests and firmware builds |
| `Mechanical (3D model)/MechPong.step` | Full mechanical assembly (STEP) |
| `PCB/PongBoard.zip.zip` | PCB fabrication archive (Gerbers, drills, fabrication data) |
| `wokwi/pio-stepper-timer` | Standalone Wokwi PIO stepper-timer test project |
| `wokwi/mechpong` | Wokwi game simulation with a custom STEP/DIR playfield display |
| `platformio.ini` | PlatformIO environments (Pico 2 default, Pico 2B and Pico) |
| `boards/`, `variants/` | Local PlatformIO board and pin variant for the Waveshare RP2350B-Plus-W |

## Building and flashing

MechPong uses PlatformIO and the Arduino framework with the
[Arduino-Pico](https://github.com/earlephilhower/arduino-pico) core.

1. Install [PlatformIO](https://platformio.org/) (VS Code extension recommended;
   it is already listed in `.vscode/extensions.json`) or PlatformIO Core.
2. Connect the board. `upload_protocol = picotool`; if picotool cannot reset the
   board into BOOTSEL mode automatically, hold **BOOTSEL** while plugging it in.
3. Build and upload:

```sh
# Raspberry Pi Pico 2 (RP2350) is the default environment
pio run
pio run -t upload

# Or select the target explicitly
pio run -e pico2
pio run -e pico2 -t upload

# Waveshare RP2350B-Plus-W (RP2350B)
pio run -e pico2b
pio run -e pico2b -t upload

# Raspberry Pi Pico (RP2040)
pio run -e pico
pio run -e pico -t upload
```

`platformio.ini` sets `default_envs = pico2`, so a plain `pio run` builds the
Pico 2 firmware. The `pico2b` environment uses the local board definition in
`boards/waveshare_rp2350b_plus_w.json` and variant in
`variants/waveshare_rp2350b_plus_w/pins_arduino.h`: it selects the RP2350B
48-GPIO package, maps the onboard status LED (LED2) to GPIO23 and defines the
board's GPIO40/41/42 header pins. When building for RP2350B, `Pong::Pong()` uses
GPIO40 for the ball X limit switch instead of GPIO26. The firmware relies on
RP2350/RP2040 PIO and the Arduino-Pico dual-core API; `pico` remains available
for RP2040 boards and the Wokwi simulation.

### Host tests

Host-side tests exercise the pure motion, speed-scaling, collision, homing,
AI, lighting-mapping and runtime-configuration code with minimal Arduino/Pico
mocks. They do not require hardware or PlatformIO:

```sh
bash test/host/run_tests.sh
```

On Windows with MSVC, compile the same sources listed in `run_tests.sh` with
`cl /std:c++17` and the `test/host/mocks` include directory. CI runs these tests
alongside `pico2` (default), `pico2b`, `pico`, and Wokwi firmware builds on
every push and pull request.

## Simulation

Two Wokwi projects live under `wokwi/`:

- `wokwi/mechpong` runs the real game code on a simulated RP2040 Pico, draws the
  ball and paddles on a custom STEP/DIR playfield-display chip, emulates the
  four active-low home limit switches so multi-pass calibration can be
  simulated, and renders the four mechanical 7-segment score digits on a custom
  scoreboard chip sharing `Serial1` with the WAV Trigger. With the auto switch
  enabled it holds both serve buttons to demonstrate the two-AI demo mode.
  The lighting strip is compiled out in this build because Wokwi has no WS2812
  PIO peripheral. See its README for the firmware and chip build steps.
- `wokwi/pio-stepper-timer` is a focused test of the PIO step timing and IRQ.

## Calibration

On startup the machine waits in standby. Hold either serve button for at least
three seconds to calibrate:

1. Both paddles retract until their home limit switches trigger.
2. The ball carriage homes Y toward its minimum end, then homes X toward the
   physical edge where the X limit switch is mounted. The X axis carries its
   own homing direction so the motor DIR output stays non-inverted for
   gameplay (the switch end is reached by negative X steps on the standard
   wiring). All limit switches use `INPUT_PULLUP` and are active-low (idle
   HIGH, pressed LOW). After the X switch triggers, ball X is assigned
   `-(ballWidthHalf())` (the half-ball safe zone past that edge), mirroring
   the Y safe-zone offset.
3. Paddles and ball move to their center positions, then the machine returns to
   standby (idle); a short button press starts the next match.

Homing uses three increasingly precise passes, like a 3D printer endstop
calibration:

1. **Rough pass** — move toward the switch at `calibrationSpeed`.
2. **Medium pass** — move away until the switch releases, retract
   `calibrationBackoffSteps` (about 2.5 cm by default), then approach at
   `calibrationSpeedMedium`.
3. **Fine pass** — repeat the retract/backoff and approach at
   `calibrationSpeedFine` to set the final home position.

Each homing sequence times out after `calibrationTimeoutMs` (default 15 s), and
centering is also timeout-protected. The switch-release part of each backoff is
bounded to four times `calibrationBackoffSteps`, so a stuck or mis-wired switch
fails the calibration quickly instead of driving the axis across the playfield
for the full timeout. On a timeout the motors stop, the LED flashes five times,
and the game returns to standby with a calibration fault.
In that state short presses are rejected and a match cannot start until a
calibration hold (at least `calibrationHoldMs`, default 3 s) completes
successfully.

Re-calibrate after moving the machine or changing belts, pulleys, or limit switch
mounting. The calibration speeds, backoff distance, timeout and geometry are
runtime fields in `lib/Utils/PongConfig.hpp`; default shared geometry used by
both the firmware and the Wokwi display chip lives in
`lib/Utils/PongGeometry.h`, while compile-time angle/trig settings live in
`lib/Utils/Configuration.hpp`.

## Notes

- `ScoreBoard` tracks the score in firmware and drives the Alfa-Zeta serial
  mechanical 7-segment modules on `Serial1`.
- Unused GPIOs are listed under [Unused GPIOs](#unused-gpios); GPIO27 and
  GPIO28 are reserved on the Pico board (see the comment in `Pong::Pong()`).
- The WAV Trigger SD card audio files are not part of this repository.

## License

MechPong is released under the GNU General Public License v3.0. See
[LICENSE](LICENSE) for the full text.

## Acknowledgements

- [WAV Trigger](https://robertsonics.com/wav-trigger/) serial control library by
  Jamie Robertson / Robertsonics, bundled in `lib/WavTrigger`.
- [FastLED](https://github.com/FastLED/FastLED) library for driving the WS2812B
  lighting strip.
- [Arduino-Pico](https://github.com/earlephilhower/arduino-pico) core by Earle
  Philhower.
- [PlatformIO](https://platformio.org/).

### Honorable mention

I would like to thank Cédric Boboch for the motivation: the project had been
stagnant for almost a year, and he took my project and built his own version,
[Smash-Makers](https://github.com/Boboch49/Smash-Makers). His feedback and
progress motivated me to finish this project.

[nema17]: https://www.omc-stepperonline.com/nema-17-high-temp-stepper-motor-59ncm-84oz-in-insulation-class-h-180c-17hs19-2004s1-h
[nema23]: https://www.omc-stepperonline.com/p-series-nema-23-bipolar-1-8deg-1-20nm-169-934oz-in-2-8a-57x57x56mm-4-wires-23hp22-2804s
[dm542t]: https://www.omc-stepperonline.com/digital-stepper-driver-1-0-4-2a-20-50vdc-for-nema-17-23-24-stepper-motor-dm542t
