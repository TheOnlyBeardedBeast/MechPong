# MechPong Wokwi Simulation

Runs the real MechPong game code in Wokwi and visualizes the machine on a custom
chip display. The chip watches the four STEP/DIR pairs (ball X, ball Y, paddle 1,
paddle 2), integrates the STEP pulses, and draws the ball and paddles on a
320x200 framebuffer. It also emulates the four active-low home limit switches,
so the firmware's multi-pass homing can run in the simulation without manual
limit-switch input.

Wokwi simulates a single Cortex-M0+ core, so this build uses a single-core
`main.cpp` that services the PIO step IRQs on core 0. The production firmware
keeps the step IRQ on core 1.

## Files

| File | Purpose |
| --- | --- |
| `src/main.cpp` | Single-core firmware: game loop, PIO IRQ enable, auto demo helper |
| `chips/mechpong-display.chip.c` | Custom chip: STEP/DIR integration and framebuffer drawing |
| `chips/mechpong-display.chip.json` | Chip pinout and 320x200 display definition |
| `chips/mechpong-scoreboard.chip.c` | Custom chip: serial mechanical 7-segment scoreboard |
| `chips/mechpong-scoreboard.chip.json` | Scoreboard chip pinout and 336x132 display definition |
| `diagram.json` | Pico, custom display chip, buttons, encoders, simulated home outputs |
| `wokwi.toml` | Firmware paths and custom chip registration |
| `platformio.ini` | Build environment; reuses the repository's `lib/` folder and disables the WS2812 lighting (`PONG_LIGHTING_ENABLED=0`) |

## Build

1. Build the firmware:

```sh
pio run -e pico
```

2. Build the custom chip WASM. Install the Wokwi CLI once
   ([download](https://github.com/wokwi/wokwi-cli/releases)); on Windows:

```powershell
iwr https://wokwi.com/ci/install.ps1 -useb | iex
```

   Then from this folder:

```sh
wokwi-cli chip compile chips/mechpong-display.chip.c -o chips/mechpong-display.chip.wasm
wokwi-cli chip compile chips/mechpong-scoreboard.chip.c -o chips/mechpong-scoreboard.chip.wasm
```

   The CLI downloads WASI-SDK and `wokwi-api.h` the first time. The generated
   `.wasm` is a build artifact and is ignored by git; rebuild it after editing
   the chip source.

3. Open this folder in VS Code and run **Wokwi: Start Simulator**. The firmware
   and chip paths are already set in `wokwi.toml`.

## Controls

| Control | Function |
| --- | --- |
| `btnP1` / `btnP2` | Player 1 / player 2 primary serve and start buttons (GP2 / GP13; the firmware's extra GP8 / GP9 buttons are not wired in the simulation) |
| `enc1` / `enc2` | Player 1 / player 2 rotary encoders (GP1,0 / GP14,15) |
| `autoSw` | Slide left = AI demo mode, right = manual paddles/buttons (GP27, simulation-only) |

With the auto switch in the left position the simulation holds both serve
buttons for the configured demo gesture (`PongConfig::demoHoldMs`, 10 seconds by
default) and enters demo mode, where the production `PongAi` controls both
paddles and plays an AI-vs-AI rally without any input. Slide the switch right to
drive the paddles with the rotary encoders and start/serve with the buttons.

Button holds follow the real machine: a short press starts a two-player match,
holding for 1–3 seconds starts a match against the AI on the opposite paddle,
holding for at least 3 seconds runs calibration, and holding both serve buttons
together for at least `demoHoldMs` (default 10 seconds) starts demo mode with two
AIs. In AI or demo mode the auto-play helper leaves AI paddles to the production
`PongAi` controller; any human paddle can still be driven by its encoder (with
the auto switch right).

To run the calibration sequence, hold a serve button for at least 3 seconds. The
display chip simulates each axis's home limit switch: when an axis reaches its
home coordinate the chip pulls the matching `*_HOME` pin low, and releases it
when the axis backs off. The firmware therefore completes its three-pass homing
sequence (coarse, medium, fine) automatically in the simulator.

## Display chip

The display chip is a step/direction position tracker, not a copy of the game
state:

- Every rising STEP edge increments or decrements an axis counter according to
  its DIR pin.
- The `*_HOME` pins are outputs that emulate active-low limit switches. When an
  axis reaches its shared post-homing coordinate, the chip clamps the axis
  there and drives its HOME pin low; the pin returns high as soon as the axis
  moves away from the endstop. This matches the firmware's three-pass homing
  and keeps the display aligned after calibration.
- The axes initialize at the center positions the game uses when a match starts
  from standby, so a normal game is aligned from the first button press.
- The ball and paddles are mapped into a centered playfield; ball and paddle Y
  use the same centered scale, matching the game's relative collision
  coordinates. Paddle 1 is drawn on the right and paddle 2 on the left, matching
  the side assignment in `MatchInitState`. Both paddles sit on the playfield
  edges, so a ball that reaches the wall on a goal lines up with the paddle
  column.

The default playfield constants come from the shared
`lib/Utils/PongGeometry.h` header, which provides the defaults for `PongConfig`
and is also compiled into the display chip. Change the default geometry there
once and both the firmware and the display chip stay in sync. The same header
defines the default post-homing positions where the simulated limit switches
trigger, matching `Ball::calibrate` / `Paddle::calibrate`. Runtime `PongConfig`
geometry overrides are not forwarded to the simulated display chip.

## Scoreboard chip

The mechanical scoreboard chip emulates the four Alfa-Zeta / Flipdigits
magnetic 7-segment digit modules on the shared `Serial1` bus (`pico:GP16` TX to
the modules' RX inputs, `pico:GP17` RX for the shared TX line; the simulated
modules are listen-only). It listens at 57600 baud for the same stream the WAV
Trigger receives and decodes Alfa-Zeta frames:

```text
0x80 | 0x89 | <address> | <seven-segment mask> | 0x8F
```

Address `0xFF` is handled as a broadcast that updates all four digits. Each of
the four digit slots has its own configurable identification number in
`diagram.json` under the chip's `attrs` (decimal values; the defaults below are
`0xF3`, `0xF1`, `0xF2`, `0xF0`):

```json
"attrs": {
  "p1TensId": "243",
  "p1OnesId": "241",
  "p2TensId": "242",
  "p2OnesId": "240"
}
```

Every module sees every frame, but only the slot whose configured address
matches the frame's `<address>` updates its segments (or all slots for a
broadcast). The layout matches the playfield sides: Player 2's two digits are
on the left (red accent) and Player 1's are on the right (blue accent). Changed
segments animate like mechanical flipping slats. Binary WAV Trigger commands on
the same TX line are ignored because they do not form valid Alfa-Zeta display
frames.

## Notes

- The production firmware defaults to Pico 2 (`pico2`, RP2350) and also builds
  for the original Pico (`pico`, RP2040). This Wokwi project only builds the
  `pico` environment, which matches Wokwi's RP2040 simulation.
- The WAV Trigger is still constructed and writes to `Serial1`, but no sound
  module is simulated. The scoreboard chip shares that UART and ignores the
  binary WAV Trigger traffic.
- If the custom chip WASM is missing, the simulator will not start; rebuild it
  with the command above.
- The simulation game loop polls every 5 ms; production `loop()`/`loop1()` poll
  every 1 ms. Stepping is still driven by the PIO IRQs. Wokwi's CPU indicator is
  dominated by the RP2040 emulator itself — a high reading does not mean the
  real hardware firmware is overloaded.
- AI mode (single opponent and two-AI demo) can be tuned with
  `PongConfig::aiSkill` in `lib/Utils/PongConfig.hpp`; higher values make the AI
  more responsive and accurate.
- Host-side unit tests for motion prediction, speed scaling, collision math,
  runtime configuration and AI targeting can be run from the repository root
  with `bash test/host/run_tests.sh`.
