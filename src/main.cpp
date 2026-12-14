#include <Arduino.h>
#include <Pong.hpp>
#include <StepperBase.hpp>
#include <TrigTables.hpp>

Pong *game;

volatile bool initialized = false;

void setup() {
  initTrigTables();

  sleep_ms(1000);

  game = new Pong();
  pinMode(8,OUTPUT);

  pinMode(LED_BUILTIN,OUTPUT);
  digitalWrite(LED_BUILTIN,HIGH);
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
  sleep_us(1);
}

void loop1() {
  if(game->gameState != GameState::CALIBRATION)
  {
    // Stepping is driven by the PIO IRQ; only the encoder targets need to be
    // forwarded to the paddle steppers here.
    Paddle::update();
  }
  sleep_us(1);
}
