#include "PaddleStepper.hpp"
#include <PongConfig.hpp>

PaddleStepper::PaddleStepper(uint8_t pin1, uint8_t pin2,
                             const PongConfig *config)
    : StepperBase(pin1, pin2), _config(config)
{
}

void PaddleStepper::onTargetChanged(long absolute)
{
    // StepperBase::moveTo() holds this stepper's Guard while calling us.
    if (this->subscriber != NULL)
    {
        const PongConfig &cfg =
            _config != nullptr ? *_config : defaultPongConfig();
        this->subscriber->moveTo(absolute + cfg.ballWidth);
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
