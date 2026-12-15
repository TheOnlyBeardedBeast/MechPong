#include "PongStepper.hpp"

PongStepper::PongStepper(uint8_t pin1, uint8_t pin2)
    : StepperBase(pin1, pin2)
{
}

void PongStepper::moveTo(long absolute)
{
    StepperBase::moveTo(absolute);
}

void PongStepper::clear()
{
    StepperBase::clear();
}

void PongStepper::externalUpdateDirection(bool dir)
{
    Guard guard(*this);
    this->_futureDirection = dir;
    this->_direction = dir;
    this->writeDirectionPin();
}

void PongStepper::externalStep(long step)
{
    (void)(step); // Unused

    Guard guard(*this);
    if (this->_direction)
    {
        // Clockwise
        this->_currentPos += 1;
    }
    else
    {
        // Anticlockwise
        this->_currentPos -= 1;
    }

    this->step(this->_currentPos);
}
