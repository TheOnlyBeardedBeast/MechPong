#pragma once

#include <Arduino.h>
#include <hardware/pio.h>

/// @brief Shared AccelStepper-style motion control with PIO step generation.
///
/// Derived classes may override onTargetChanged() to react to a new target
/// position (for example, to forward it to a follower).
class StepperBase
{
public:
    StepperBase(uint8_t pin1 = 2, uint8_t pin2 = 3);
    virtual ~StepperBase() = default;

    // Motion
    void moveTo(long absolute);
    void move(long relative);
    boolean run();
    boolean runSpeed();
    void runToPosition();
    boolean runSpeedToPosition();
    void runToNewPosition(long position);
    void stop();

    // Speed and acceleration
    void setMaxSpeed(float speed);
    float maxSpeed();
    void setAcceleration(float acceleration);
    void setSpeed(float speed);
    float speed();

    // Position
    long distanceToGo();
    long targetPosition();
    long currentPosition();
    void setCurrentPosition(long position);

    // Driver pins and step timing
    void setMinPulseWidth(unsigned int minWidth);
    void setEnablePin(uint8_t enablePin = 0xff);
    void setPinsInverted(bool directionInvert = false, bool stepInvert = false, bool enableInvert = false);
    void setPinsInverted(bool pin1Invert, bool pin2Invert, bool pin3Invert, bool pin4Invert, bool enableInvert);
    void initStepPio(PIO pio, uint sm, uint offset);

    bool isRunning();
    void updateDirection();
    void clear();

    /// @brief Steps needed to brake from the current speed to a stop.
    /// Updated by computeNewSpeed().
    long stepperStepsToStop = 0;

protected:
    /// @brief Emit one step pulse. The default implementation triggers the PIO.
    virtual void step(long step);

    /// @brief Recalculate the step interval and speed for the next step.
    void computeNewSpeed();

    /// @brief Called after moveTo() changes the target position.
    virtual void onTargetChanged(long absolute) { (void)absolute; }

    /// @brief Write the current direction to the direction pin.
    void writeDirectionPin();

    boolean _direction = false; // true == clockwise
    boolean _futureDirection = false;
    long _currentPos = 0;

private:
    uint8_t _pin[2];
    uint8_t _pinInverted[2];

    long _targetPos;
    float _speed;
    float _maxSpeed;
    float _acceleration;

    uint32_t _stepInterval;
    uint32_t _lastStepTime;
    unsigned int _minPulseWidth;
    bool _enableInverted;
    uint8_t _enablePin;

    long _n;
    float _c0;
    float _cn;
    float _cmin;

    bool shouldClear = false;

    PIO _stepPio = nullptr;
    uint _stepSm = 0;
    uint _StepPioOffset = 0;
};
