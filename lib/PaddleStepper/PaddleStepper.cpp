#include "PaddleStepper.hpp"
#include <Configuration.hpp>

PaddleStepper::PaddleStepper(uint8_t pin1, uint8_t pin2)
    : StepperBase(pin1, pin2)
{
}

void PaddleStepper::onTargetChanged(long absolute)
{
    if (this->subscriber != NULL)
    {
        // TODO: handle different sizes
        this->subscriber->moveTo(absolute + BALL_WIDTH);
    }
}

void PaddleStepper::subscribe(PaddleSubscriber *subscriber)
{
    this->subscriber = subscriber;
    this->subscriber->externalUpdateDirection(this->_direction);
}

void PaddleStepper::unsubscribe()
{
    this->subscriber = NULL;
}
