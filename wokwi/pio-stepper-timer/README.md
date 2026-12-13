# PIO Stepper Timer (Wokwi)

A standalone Wokwi/PlatformIO project that moves STEP timing into a PIO state
machine. The CPU no longer polls `stepper.run()`: the PIO pulses STEP, counts the
step interval, and raises an IRQ only when the next interval/direction needs to
be computed.

## What the PIO does

1. Wait for a command word from the CPU (`pull block`).
2. Extract the direction bit and the 31-bit delay.
3. Drive DIR, then wait 5 µs.
4. Pulse STEP high for 5 µs.
5. Drive STEP low and raise PIO IRQ 0.
6. Count down the remaining interval (1 µs per count).
7. Pull the next command; block if the CPU has not supplied one.

The IRQ is raised **before** the countdown. The PIO still waits the full
remaining interval before the next step, but the CPU gets that time to compute
the next interval and push it. If the IRQ were raised after the countdown, every
step would be delayed by the ISR latency.

When a move reaches its target, the CPU disables the PIO IRQ source and clears
the flag before returning to idle. The next `moveTo()` clears any stale flag and
re-enables the source. No interrupts are needed while the PIO is blocked on
`pull`.

## Command encoding

```
bit 0      direction (0 = negative, 1 = positive)
bits 31:1  delay in microseconds
```

`out y, 1` takes the direction bit, `out x, 31` takes the remaining 31 bits, and
`jmp x--` counts X down. The maximum delay is `2^31 - 1` µs ≈ 35.8 minutes.

## Timing

- PIO clock: 125 MHz / 125 = **1 MHz** → one PIO cycle = 1 µs.
- One step period = **17 µs + delay**.
- The 17 µs fixed part is:

| Part | Time |
| --- | --- |
| DIR setup (`mov pins, y` + `nop [3]`) | 5 µs |
| STEP high (`set pins, 1` + `nop [3]`) | 5 µs |
| STEP low | 1 µs |
| IRQ + branch/FIFO/shift overhead | 6 µs |

The CPU therefore sends:

```cpp
delay = interval_us - 17;
```

The production `StepperBase` in the main firmware uses the same 1 MHz PIO clock,
derived from the system clock so it remains 1 MHz on both RP2040 and RP2350. The
STEP pulse there is also 5 µs wide.

If you change the PIO program, the clock divider, or the system clock, update
`FIXED_OVERHEAD_US` in `src/main.cpp` and the `.pio` reference file accordingly.

The DIR change happens only after the countdown, when the PIO pulls the next
command. That means the direction-hold time after the previous step is at least
the remaining interval, and the 5 µs setup is applied before the next STEP.

## Files

| File | Purpose |
| --- | --- |
| `src/main.cpp` | PIO encoding, IRQ handler, demo motion profile, serial output |
| `stepper_timer.pio` | Reference PIO source (the C++ code encodes the same instructions) |
| `diagram.json` | Pico + logic analyzer on GP18 (STEP) and GP19 (DIR) |
| `wokwi.toml` | Wokwi VS Code build/firmware paths |
| `platformio.ini` | Standalone Pico build environment |

## Running

### Wokwi VS Code extension

1. Open this folder as the workspace (or add it as a multi-root folder).
2. Build the firmware:

```sh
pio run -e pico
```

3. Start the simulator from the Wokwi extension.
4. Open the logic analyzer: `STEP` is D0 and `DIR` is D1. You can export a VCD.
5. The serial monitor prints a sample every 20 ms and one completion line.

### Wokwi web editor

Create a Raspberry Pi Pico project, then replace `diagram.json` and paste
`src/main.cpp` as the sketch. The demo uses the Arduino-Pico core and normal PIO
APIs, so no pioasm step is needed.

## What the demo does

- Performs a single move from position 0 to 1000 steps.
- Acceleration: 20,000 steps/s².
- Maximum speed: 3,000 steps/s.
- Samples every 20 ms while moving:

  ```
  t=  20ms pos=   4 interval= 2356us speed= 424 |#####               |
  t= 240ms pos= 465 interval=  333us speed=3000 |####################|
  ```

  `interval` is the current step period in microseconds and the bar is the
  current speed scaled to the 3,000 steps/s maximum, so the acceleration and
  deceleration ramps are visible directly in the serial monitor. Change
  `SAMPLE_INTERVAL_MS` in `src/main.cpp` for a denser or sparser curve.
- Prints one `move done: ...` line when the target is reached, then goes quiet.

The logic analyzer shows the STEP pulses, the DIR level, and the direction
change timing. The serial output shows that the CPU only runs one short ISR per
step.

## Stopping mid-move

`moveTo(newTarget)` can be called while moving. The next PIO IRQ runs
`computeNewSpeed()` against the new target, so the interval and direction are
recalculated. There is one step of pipeline latency: the command already queued
in the PIO was computed for the old target and will still execute.

`stop()` is the controlled version: it calculates the braking distance from the
current speed and acceleration and moves the target there, so the normal
deceleration profile brings the motor to rest. The demo class includes this
method; the demo itself does not call it.

Position accounting is per executed step, not per target: every PIO IRQ
increments `position` before checking `moving` or `target`. The one-step pipeline
lag therefore changes the trajectory but not the step count. If you call
`moveTo(currentPosition)` for an immediate stop, the step already in flight is
still counted; the motor may take one more step before stopping. Use `stop()` for
a decelerated stop.

For an immediate halt (emergency stop), stop pushing commands, clear the TX FIFO,
and/or disable the state machine. That stops much faster but can jerk the motor
and leaves the software position tracking to reconcile the in-flight step. Do not
start a new move until that in-flight step has been accounted for.

## Scaling to four steppers

The real machine has four axes (ball X, ball Y, paddle 1, paddle 2). The same
pattern can be used with one state machine per axis:

- Use IRQ flag 0 for axis 0, flag 1 for axis 1, etc., either by loading a
  variant of the program or by patching the `irq` instruction.
- Route all four flags to `PIO0_IRQ_0`:
  ```cpp
  pio_set_irq0_source_enabled(pio0, pis_interrupt0, true);
  pio_set_irq0_source_enabled(pio0, pis_interrupt1, true);
  pio_set_irq0_source_enabled(pio0, pis_interrupt2, true);
  pio_set_irq0_source_enabled(pio0, pis_interrupt3, true);
  ```
- In the handler, read `pio0->irq`, clear the bits, and service each flag:
  ```cpp
  uint32_t flags = pio0->irq & 0xFu;
  pio0->irq = flags; // write 1 to clear
  if (flags & 1u) ballX.onIrq();
  if (flags & 2u) ballY.onIrq();
  if (flags & 4u) paddle1.onIrq();
  if (flags & 8u) paddle2.onIrq();
  ```
- Each axis has its own `PioStepper` instance and its own command encoding.

At high step rates, keep the ISR short. A future optimisation is a block
command: send a step count plus a fixed interval for constant-speed segments,
and only interrupt at the end of the block. Acceleration still needs one command
per step because the interval changes.

## Caveats

- The 5 µs direction setup and 5 µs pulse are suitable for DM542T-class drivers;
  check your driver's datasheet.
- The demo counts in 1 µs units. For finer resolution, increase the PIO clock
  (for example 2 MHz → 0.5 µs per cycle) and adjust the fixed overhead.
- Wokwi simulates a single Cortex-M0+ core. This demo is intentionally
  single-core. The real firmware runs the motion loop on core 1; on hardware the
  PIO IRQ handler runs on the core where it was registered.
- Wokwi's PIO is simulated and the PIO debugger can show the IRQ flag. rp2040js,
  the engine behind Wokwi, implements PIO IRQs, but if the CPU handler does not
  fire in Wokwi, verify on hardware while checking the logic analyzer output.
- `pio_sm_put_blocking()` is used in the ISR. One command is pushed per step, so
  the TX FIFO should never fill. If you push faster than the PIO consumes, the
  ISR can stall; add a non-blocking check/drop policy for production.
