# MechPong Wokwi Simulation

Runs the real MechPong game code in Wokwi and visualizes the machine on a custom
chip display. The chip watches the four STEP/DIR pairs (ball X, ball Y, paddle 1,
paddle 2), integrates the STEP pulses, and draws the ball and paddles on a
320x200 framebuffer.

Wokwi simulates a single Cortex-M0+ core, so this build uses a single-core
`main.cpp` that services the PIO step IRQs on core 0. The production firmware
keeps the step IRQ on core 1.

## Files

| File | Purpose |
| --- | --- |
| `src/main.cpp` | Single-core firmware: game loop, PIO IRQ enable, auto-play helpers |
| `chips/mechpong-display.chip.c` | Custom chip: STEP/DIR integration and framebuffer drawing |
| `chips/mechpong-display.chip.json` | Chip pinout and 320x200 display definition |
| `diagram.json` | Pico, custom display chip, buttons, encoders, home switches |
| `wokwi.toml` | Firmware paths and custom chip registration |
| `platformio.ini` | Build environment; reuses the repository's `lib/` folder |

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
```

   The CLI downloads WASI-SDK and `wokwi-api.h` the first time. The generated
   `.wasm` is a build artifact and is ignored by git; rebuild it after editing
   the chip source.

3. Open this folder in VS Code and run **Wokwi: Start Simulator**. The firmware
   and chip paths are already set in `wokwi.toml`.

## Controls

| Control | Function |
| --- | --- |
| `btnP1` / `btnP2` | Player 1 / player 2 serve and start buttons (GP2 / GP13) |
| `enc1` / `enc2` | Player 1 / player 2 rotary encoders (GP1,0 / GP14,15) |
| `autoSw` | Slide left = auto-play, right = manual paddles/buttons |
| `homeX`, `homeY`, `homeP1`, `homeP2` | Simulated limit switches; also feed the display chip's home inputs |

With the auto switch in the left position the simulation starts a two-player
match by itself, serves, and moves both paddles to follow the ball, producing a
rally without any input. Slide the switch right to drive the paddles with the
rotary encoders and start/serve with the buttons.

Button holds follow the real machine: a short press starts a two-player match,
holding for 1–3 seconds runs calibration, and holding for at least 3 seconds
starts a match against the AI on the opposite paddle. In AI mode the auto-play
helper leaves the AI paddle to the production `PongAi` controller; the human
paddle can still be driven by its encoder (with the auto switch right) or by the
auto-play helper (with the switch left).

The home buttons are meant for the calibration sequence (hold a serve button
for at least one second). Pressing one during a match resets the display chip's
axis counter but not the game's software position, so the display will be
offset afterwards. Re-run calibration to align it again.

## Display chip

The display chip is a step/direction position tracker, not a copy of the game
state:

- Every rising STEP edge increments or decrements an axis counter according to
  its DIR pin.
- The home inputs reset the matching axis to the firmware's post-homing
  position when they are pulled low. This keeps the display aligned after a
  calibration run.
- The axes initialize at the center positions the game uses when a match starts
  from standby, so a normal game is aligned from the first button press.
- The ball and paddles are mapped into a centered playfield; ball and paddle Y
  use the same centered scale, matching the game's relative collision
  coordinates. Paddle 1 is drawn on the right and paddle 2 on the left, matching
  the side assignment in `MatchInitState`. Both paddles sit on the playfield
  edges, so a ball that reaches the wall on a goal lines up with the paddle
  column.

The playfield constants (`GAMEPLAY_AREA_X`, `GAMEPLAY_AREA_Y`, `PADDLE_LIMIT`,
etc.) mirror `lib/Utils/Configuration.hpp` and must be kept in sync if the
machine geometry changes.

## Notes

- The real firmware builds for `pico` and `pico2`; this Wokwi project only
  builds the `pico` environment, which matches Wokwi's RP2040 simulation.
- The WAV Trigger is still constructed and writes to `Serial1`, but no sound
  module is simulated.
- If the custom chip WASM is missing, the simulator will not start; rebuild it
  with the command above.
- The simulation game loop polls every 5 ms; stepping is still driven by the
  PIO IRQs. Wokwi's CPU indicator is dominated by the RP2040 emulator itself —
  a high reading does not mean the real Pico firmware is overloaded.
- AI mode can be tuned with `AI_SKILL` in `lib/Utils/Configuration.hpp`; higher
  values make the AI more responsive and accurate.
