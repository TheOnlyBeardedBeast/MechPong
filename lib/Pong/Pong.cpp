#include "Pong.hpp"

#include "PongState.hpp"
#include "PongStates.hpp"

#include <Arduino.h>
#include <Configuration.hpp>
#include <Pulse.hpp>
#include <Switch.hpp>

Pong::Pong()
{
    // GPIO 27 and 28 cant be used as input
    // The board freezes
    // Further information says 27 and 28 are reserved for external memory
    WavTrigger *sound = new WavTrigger();
    sound->start();

    uint stepOffset = (uint)pio_add_program(pio0, pulseProgram());

    this->ball = new Ball();
    this->ball->init(18, 19, 21, 20);
    this->ball->instance = this->ball;
    this->ball->_xStepper->setCurrentPosition(-BALL_WIDTH_HALF);
    this->ball->limitSwitchX = new Switch(26);
    this->ball->limitSwitchY = new Switch(22);

    this->ball->_xStepper->initStepPio(pio0, 0, stepOffset);
    this->ball->_yStepper->initStepPio(pio0, 1, stepOffset);

    Paddle *paddle0 = new Paddle();
    paddle0->initializeStepper(4, 5);
    paddle0->initializeEncoder(1, 0);
    paddle0->_stepper->setCurrentPosition(-BALL_WIDTH);
    paddle0->_stepper->initStepPio(pio0, 2, stepOffset);
    paddle0->limitSwitch = new Switch(3);

    PongPlayer *player0 = new PongPlayer(paddle0, new Switch(2), new Switch(2));

    Paddle *paddle1 = new Paddle();
    paddle1->initializeStepper(10, 11);
    paddle1->initializeEncoder(14, 15);
    paddle1->_stepper->setCurrentPosition(-BALL_WIDTH);
    paddle1->_stepper->initStepPio(pio0, 3, stepOffset);
    paddle1->limitSwitch = new Switch(12);

    PongPlayer *player1 = new PongPlayer(paddle1, new Switch(13), new Switch(13));

    Paddle::instances[0] = paddle0;
    Paddle::instances[1] = paddle1;

    this->ctx.ball = this->ball;
    this->ctx.players[0] = player0;
    this->ctx.players[1] = player1;
    this->ctx.sound = sound;

    this->state = &standByState();
    this->gameState = this->state->id();
    this->state->enter(this->ctx);
}

bool Pong::isAiControlled(int side) const
{
    return this->ctx.isAiControlled(side);
}

void Pong::run()
{
    if (this->ctx.hasAi())
    {
        this->ctx.ai.update(this->ctx, this->gameState);
    }

    PongState *next = this->state->run(this->ctx);

    if (next == NULL || next == this->state)
    {
        return;
    }

    this->state = next;
    this->gameState = next->id();
    next->enter(this->ctx);
}
