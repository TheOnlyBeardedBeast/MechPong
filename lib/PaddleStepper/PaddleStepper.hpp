#pragma once

#include <StepperBase.hpp>
#include <PaddleSubscriber.hpp>

class PaddleStepper : public StepperBase
{
public:
    PaddleStepper(uint8_t pin1 = 2, uint8_t pin2 = 3);

    void subscribe(PaddleSubscriber *subscriber);
    void unsubscribe();

protected:
    void onTargetChanged(long absolute) override;

private:
    PaddleSubscriber *subscriber = NULL;
};
