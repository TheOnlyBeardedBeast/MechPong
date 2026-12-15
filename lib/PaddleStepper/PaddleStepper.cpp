#include "PaddleStepper.hpp"
#include <Configuration.hpp>

PaddleStepper::PaddleStepper(uint8_t pin1, uint8_t pin2)
    : StepperBase(pin1, pin2)
{
}

void PaddleStepper::onTargetChanged(long absolute)
{
    // StepperBase::moveTo() holds this stepper's Guard while calling us.
    if (this->subscriber != NULL)
    {
        // TODO: handle different sizes
        this->subscriber->moveTo(absolute + BALL_WIDTH);
    }
}

void PaddleStepper::subscribe(PaddleSubscriber *subscriber)
{
    Guard guard(*this);
    this->subscriber = subscriber;
    if (this->subscriber != NULL)
    {
        this->subscriber->externalUpdateDirection(this->_direction);
    }
}

void PaddleStepper::unsubscribe()
{
    Guard guard(*this);
    this->subscriber = NULL;
}
