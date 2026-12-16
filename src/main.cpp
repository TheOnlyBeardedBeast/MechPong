#include <Arduino.h>
#include <Configuration.hpp>
#include <Pong.hpp>
#include <StepperBase.hpp>
#include <StepperEnable.hpp>
#include <TrigTables.hpp>

Pong *game;

volatile bool initialized = false;

void setup() {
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
  sleep_ms(1);
}
