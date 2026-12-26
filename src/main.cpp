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
  // Reserve PIO0 for the steppers first, then light the strip red while the
  // lookup tables and game objects are initialized. The first game loop
  // switches the strip to the idle look once the game is playable.
  StepperBase::claimPioStateMachines();
  gameLighting().begin();

  // Keep the motor drivers disabled during boot and while waiting in standby.
  StepperEnable::begin();
  initTrigTables();

  sleep_ms(1000);

  game = new Pong();
  initialized = true;
  sleep_ms(2000);
}

void setup1()
{
  while (!initialized)
  {
  }

  // The step timing IRQ is serviced by this core, keeping the game loop on
  // core 0 free of stepper interrupts.
  StepperBase::enablePioIrq();

  sleep_ms(2000);
}

void loop() {
  game->run();
  // The PIO IRQ owns step timing, so the game loop only needs a modest poll
  // rate for buttons, state transitions and collision checks.
  sleep_ms(1);
}

void loop1() {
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
