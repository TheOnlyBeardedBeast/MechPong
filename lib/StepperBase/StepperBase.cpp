#include "StepperBase.hpp"

#include <Pulse.hpp>
#include <hardware/clocks.h>
#include <pico/stdlib.h>

StepperBase::StepperBase(uint8_t pin1, uint8_t pin2)
{
    _currentPos = 0;
    _targetPos = 0;
    _speed = 0.0f;
    _maxSpeed = 1.0f;
    _acceleration = 0.0f;
    _stepInterval = 0;
    _lastStepTime = 0;
    _minPulseWidth = 5;
    _enablePin = 0xff;
    _pin[0] = pin1;
    _pin[1] = pin2;
    _enableInverted = false;

    _n = 0;
    _c0 = 0.0f;
    _cn = 0.0f;
    _cmin = 1.0f;
    _direction = false;
    _futureDirection = false;

    _pinInverted[0] = 0;
    _pinInverted[1] = 0;

    _stepPio = nullptr;
    _stepSm = 0;
    _StepPioOffset = 0;

    pinMode(pin1, OUTPUT);
    pinMode(pin2, OUTPUT);

    // Some reasonable default
    setAcceleration(1);
}

void StepperBase::moveTo(long absolute)
{
    if (_targetPos != absolute)
    {
        _targetPos = absolute;
        computeNewSpeed();
        onTargetChanged(absolute);
    }
}

void StepperBase::move(long relative)
{
    moveTo(_currentPos + relative);
}

boolean StepperBase::runSpeed()
{
    // Dont do anything unless we actually have a step interval
    if (!_stepInterval)
    {
        return false;
    }

    uint32_t time = time_us_32();
    uint32_t delta = time - _lastStepTime;

    if (_futureDirection != _direction &&
        delta >= _stepInterval - 10 &&
        delta < _stepInterval)
    {
        updateDirection();
        return false;
    }

    if (delta >= _stepInterval)
    {
        if (_direction)
        {
            // Clockwise
            _currentPos += 1;
        }
        else
        {
            // Anticlockwise
            _currentPos -= 1;
        }

        step(_currentPos);

        _lastStepTime = time; // Caution: does not account for costs in step()

        return true;
    }

    return false;
}

long StepperBase::distanceToGo()
{
    return _targetPos - _currentPos;
}

long StepperBase::targetPosition()
{
    return _targetPos;
}

long StepperBase::currentPosition()
{
    return _currentPos;
}

// Useful during initialisations or after initial positioning
// Sets speed to 0
void StepperBase::setCurrentPosition(long position)
{
    _targetPos = _currentPos = position;
    _n = 0;
    _stepInterval = 0;
    _speed = 0.0f;
}

void StepperBase::clear()
{
    shouldClear = false;
    sio_hw->gpio_clr = (1 << _pin[0]);
}

void StepperBase::computeNewSpeed()
{
    long distanceTo = distanceToGo(); // +ve is clockwise from curent location

    long stepsToStop = (long)((_speed * _speed) / (2.0 * _acceleration)); // Equation 16
    this->stepperStepsToStop = stepsToStop;

    if (distanceTo == 0 && stepsToStop <= 1)
    {
        // We are at the target and its time to stop
        _stepInterval = 0;
        _speed = 0.0f;
        _n = 0;
        return;
    }

    if (distanceTo > 0)
    {
        // We are anticlockwise from the target
        // Need to go clockwise from here, maybe decelerate now
        if (_n > 0)
        {
            // Currently accelerating, need to decel now? Or maybe going the wrong way?
            if ((stepsToStop >= distanceTo) || _direction == false)
                _n = -stepsToStop; // Start deceleration
        }
        else if (_n < 0)
        {
            // Currently decelerating, need to accel again?
            if ((stepsToStop < distanceTo) && _direction == true)
                _n = -_n; // Start accceleration
        }
    }
    else if (distanceTo < 0)
    {
        // We are clockwise from the target
        // Need to go anticlockwise from here, maybe decelerate
        if (_n > 0)
        {
            // Currently accelerating, need to decel now? Or maybe going the wrong way?
            if ((stepsToStop >= -distanceTo) || _direction == true)
                _n = -stepsToStop; // Start deceleration
        }
        else if (_n < 0)
        {
            // Currently decelerating, need to accel again?
            if ((stepsToStop < -distanceTo) && _direction == false)
                _n = -_n; // Start accceleration
        }
    }

    // Need to accelerate or decelerate
    if (_n == 0)
    {
        // First step from stopped
        _cn = _c0;
        this->_futureDirection = (distanceTo > 0);
    }
    else
    {
        // Subsequent step. Works for accel (n is +_ve) and decel (n is -ve).
        _cn = _cn - ((2.0 * _cn) / ((4.0 * _n) + 1)); // Equation 13
        _cn = max(_cn, _cmin);
    }

    _n++;
    _stepInterval = _cn;
    _speed = 1000000.0 / _cn;
    if (_direction == false)
        _speed = -_speed;
}

// Run the motor to implement speed and acceleration in order to proceed to the target position
// You must call this at least once per step, preferably in your main loop
// If the motor is in the desired position, the cost is very small
// returns true if the motor is still running to the target position.
boolean StepperBase::run()
{
    if (runSpeed())
        computeNewSpeed();
    return _speed != 0.0 || distanceToGo() != 0;
}

void StepperBase::setMaxSpeed(float speed)
{
    if (speed < 0.0)
    {
        speed = -speed;
    }
    if (_maxSpeed != speed)
    {
        _maxSpeed = speed;
        _cmin = 1000000.0 / speed;
        // Recompute _n from current speed and adjust speed if accelerating or cruising
        if (_n > 0)
        {
            _n = (long)((_speed * _speed) / (2.0 * _acceleration)); // Equation 16
            computeNewSpeed();
        }
    }
}

float StepperBase::maxSpeed()
{
    return _maxSpeed;
}

void StepperBase::setAcceleration(float acceleration)
{
    if (acceleration == 0.0)
        return;
    if (acceleration < 0.0)
        acceleration = -acceleration;
    if (_acceleration != acceleration)
    {
        // Recompute _n per Equation 17
        _n = _n * (_acceleration / acceleration);
        // New c0 per Equation 7, with correction per Equation 15
        _c0 = 0.676 * sqrt(2.0 / acceleration) * 1000000.0; // Equation 15
        _acceleration = acceleration;
        computeNewSpeed();
    }
}

void StepperBase::setSpeed(float speed)
{
    if (speed == _speed)
        return;
    speed = constrain(speed, -_maxSpeed, _maxSpeed);
    if (speed == 0.0)
        _stepInterval = 0;
    else
    {
        _stepInterval = fabs(1000000.0 / speed);
        this->_futureDirection = (speed > 0.0);
    }
    _speed = speed;
}

float StepperBase::speed()
{
    return _speed;
}

void StepperBase::step(long step)
{
    (void)(step); // Unused
    pio_sm_put_blocking(_stepPio, _stepSm, 1);
}

void StepperBase::initStepPio(PIO pio, uint sm, uint offset)
{
    _stepPio = pio;
    _stepSm = sm;
    _StepPioOffset = offset;
    uint8_t pinStep = _pin[0]; // assuming _pin[0] is the step pin

    // Configure and initialize state machine
    pio_sm_config c = pulse_program_get_default_config(offset);
    sm_config_set_set_pins(&c, pinStep, 1);

    pio_gpio_init(pio, pinStep);
    pio_sm_set_consecutive_pindirs(pio, sm, pinStep, 1, true);

    // Run the PIO at 1 MHz on both RP2040 and RP2350, so one delay cycle
    // is 1 us. Pulse.pio holds STEP high for 5 cycles (5 us).
    sm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / 1000000.0f);

    pio_sm_init(pio, sm, offset, &c);
    pio_sm_set_enabled(pio, sm, true);
}

void StepperBase::setMinPulseWidth(unsigned int minWidth)
{
    _minPulseWidth = minWidth;
}

void StepperBase::setEnablePin(uint8_t enablePin)
{
    _enablePin = enablePin;

    // This happens after construction, so init pin now.
    if (_enablePin != 0xff)
    {
        pinMode(_enablePin, OUTPUT);
        digitalWrite(_enablePin, HIGH ^ _enableInverted);
    }
}

void StepperBase::setPinsInverted(bool directionInvert, bool stepInvert, bool enableInvert)
{
    _pinInverted[0] = stepInvert;
    _pinInverted[1] = directionInvert;
    _enableInverted = enableInvert;
}

void StepperBase::setPinsInverted(bool pin1Invert, bool pin2Invert, bool pin3Invert, bool pin4Invert, bool enableInvert)
{
    // Only the step/direction pins are used by this interface.
    (void)pin3Invert;
    (void)pin4Invert;

    _pinInverted[0] = pin1Invert;
    _pinInverted[1] = pin2Invert;
    _enableInverted = enableInvert;
}

// Blocks until the target position is reached and stopped
void StepperBase::runToPosition()
{
    while (run());
}

boolean StepperBase::runSpeedToPosition()
{
    if (_targetPos == _currentPos)
    {
        return false;
    }

    if (_targetPos > _currentPos)
    {
        this->_futureDirection = true;
    }
    else
    {
        this->_futureDirection = false;
    }

    return runSpeed();
}

// Blocks until the new target position is reached
void StepperBase::runToNewPosition(long position)
{
    moveTo(position);
    runToPosition();
}

void StepperBase::stop()
{
    if (_speed != 0.0)
    {
        long stepsToStop = (long)((_speed * _speed) / (2.0 * _acceleration)) + 1; // Equation 16 (+integer rounding)
        if (_speed > 0)
            move(stepsToStop);
        else
            move(-stepsToStop);
    }
}

bool StepperBase::isRunning()
{
    return !(_speed == 0.0 && _targetPos == _currentPos && !shouldClear);
}

void StepperBase::updateDirection()
{
    if (_futureDirection != _direction)
    {
        _direction = _futureDirection;
        writeDirectionPin();
    }
}

void StepperBase::writeDirectionPin()
{
    if (_direction ^ _pinInverted[1])
    {
        sio_hw->gpio_set = (1 << _pin[1]);
    }
    else
    {
        sio_hw->gpio_clr = (1 << _pin[1]);
    }
}
