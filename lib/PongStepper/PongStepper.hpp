#pragma once

#include <StepperBase.hpp>
#include <PaddleSubscriber.hpp>

class PongStepper : public StepperBase, public PaddleSubscriber
{
public:
    PongStepper(uint8_t pin1 = 2, uint8_t pin2 = 3);

    // PaddleSubscriber interface
    void moveTo(long absolute) override;
    void clear() override;
    void externalUpdateDirection(bool dir) override;
    void externalStep(long step) override;
};
