#include <Arduino.h>
#include <Configuration.hpp>
#include <GameLighting.hpp>
#include <Pong.hpp>
#include <StepperBase.hpp>
#include <StepperEnable.hpp>
#include <TrigTables.hpp>

Pong *game;

volatile bool initialized = false;

// Core 1 runs FastLED.show() for the lighting tick and the PIO step IRQ. The
// default 2 KB core 1 stack is tight for the FastLED call chain, so give core 1
// its own 8 KB stack.
bool core1_separate_stack = true;

void setup() {
#if PONG_STARTUP_TRACE
  // Give the USB host time to enumerate and open the serial port before the
  // trace output starts, so the trace can be captured even if a later step
  // hangs with interrupts disabled.
  sleep_ms(5000);
#endif
  PONG_TRACE("setup start");
  // Reserve PIO0 for the steppers first, then light the strip red while the
  // lookup tables and game objects are initialized. The first game loop
  // switches the strip to the idle look once the game is playable.
  StepperBase::claimPioStateMachines();
  PONG_TRACE("PIO claimed");
  gameLighting().begin();
  PONG_TRACE("lighting begin done");

  // Keep the motor drivers disabled during boot and while waiting in standby.
  StepperEnable::begin();
  initTrigTables();
  PONG_TRACE("trig tables ready");

  sleep_ms(1000);
  PONG_TRACE("sleep 1 done");

  game = new Pong();
  PONG_TRACE("Pong constructed");
  initialized = true;
  sleep_ms(2000);
  PONG_TRACE("setup done");
}

void setup1()
{
  PONG_TRACE("core1 setup1 waiting");
  while (!initialized)
  {
  }
  PONG_TRACE("core1 setup1 initialized");

  // The step timing IRQ is serviced by this core, keeping the game loop on
  // core 0 free of stepper interrupts.
  StepperBase::enablePioIrq();
  PONG_TRACE("core1 PIO IRQ enabled");

  sleep_ms(2000);
  PONG_TRACE("core1 setup1 done");
}

void loop() {
  static bool firstLoop = true;
  if (firstLoop)
  {
    firstLoop = false;
    PONG_TRACE("core0 loop start");
  }
  game->run();
  // The PIO IRQ owns step timing, so the game loop only needs a modest poll
  // rate for buttons, state transitions and collision checks.
  sleep_ms(1);
}

void loop1() {
  static bool firstLoop = true;
  if (firstLoop)
  {
    firstLoop = false;
    PONG_TRACE("core1 loop1 start");
  }
  if(game->gameState != GameState::CALIBRATION)
  {
    // Stepping is driven by the PIO IRQ; only the encoder targets need to be
    // forwarded to the paddle steppers here.
    Paddle::update();
  }
#if TELEMETRY_ENABLED
  // Sample on core 1 so telemetry keeps streaming while core 0 is blocked in
  // a state transition (for example the goal hold after a point).
  game->updateTelemetry();
#endif
  // Keep the lighting strip animating while core 0 is blocked in a state
  // (goal hold, standby gesture, calibration).
  game->updateLights();
  sleep_ms(1);
}
