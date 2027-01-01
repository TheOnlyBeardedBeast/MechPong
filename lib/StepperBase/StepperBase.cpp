#include "StepperBase.hpp"

#include <Pulse.hpp>
#include <hardware/clocks.h>
#include <hardware/irq.h>
#include <hardware/pio_instructions.h>
#include <pico/stdlib.h>

struct StepperIntervalTable
{
    float acceleration;
    float c0;
    float interval[STEPPER_INTERVAL_TABLE_SIZE];
};

namespace
{
// The PIO runs at 1 MHz, so the command delay is in microseconds. One step
// period is FIXED_OVERHEAD_US + delay:
//   5 us DIR setup + 5 us STEP high + 1 us STEP low + 6 us loop/IRQ overhead.
constexpr uint32_t FIXED_OVERHEAD_US = 17;
constexpr uint32_t MAX_DELAY_US = 0x7FFFFFFF;

constexpr uint8_t INTERVAL_TABLE_COUNT = 3;

// Exactly three shared tables: Ball, Paddle and PaddleQuickStop. Steppers
// point at one of them; a configuration change rebuilds all tables in place.
struct IntervalTableSet
{
    critical_section_t lock;
    StepperIntervalTable tables[INTERVAL_TABLE_COUNT] = {};

    IntervalTableSet()
    {
        critical_section_init(&lock);
    }

    ~IntervalTableSet()
    {
        critical_section_deinit(&lock);
    }
};

IntervalTableSet &intervalTables()
{
    static IntervalTableSet set;
    return set;
}

void buildIntervalTable(StepperIntervalTable &table, float acceleration)
{
    const float c0 =
        static_cast<float>(0.676 * sqrt(2.0 / acceleration) * 1000000.0);

    table.acceleration = acceleration;
    table.c0 = c0;

    // Full pulse-width profile in microseconds for this acceleration. Entries
    // follow the same recurrence the per-step calculation used.
    float interval = c0;
    table.interval[0] = interval;
    for (uint16_t i = 1; i < STEPPER_INTERVAL_TABLE_SIZE; i++)
    {
        interval -= (2.0f * interval) / ((4.0f * i) + 1.0f);
        table.interval[i] = interval;
    }
}
} // namespace

StepperBase *StepperBase::_irqSlots[4] = {nullptr, nullptr, nullptr, nullptr};

StepperBase::Guard::Guard(StepperBase &stepper) : _stepper(stepper)
{
    critical_section_enter_blocking(&_stepper._lock);
}

StepperBase::Guard::~Guard()
{
    critical_section_exit(&_stepper._lock);
}

StepperBase::StepperBase(uint8_t pin1, uint8_t pin2)
{
    critical_section_init(&_lock);

    _currentPos = 0;
    _targetPos = 0;
    _speed = 0.0f;
    _maxSpeed = 1.0f;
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
    _acceleration = 1.0f;
    _intervalTable = nullptr;
    _direction = false;
    _futureDirection = false;

    _pinInverted[0] = 0;
    _pinInverted[1] = 0;

    _stepPio = nullptr;
    _stepSm = 0;
    _StepPioOffset = 0;
    _lastDirection = false;
    _moving = false;
    _stepsToStop = 0;

    pinMode(pin1, OUTPUT);
    pinMode(pin2, OUTPUT);

    // Some reasonable default acceleration. The interval table stays null
    // until a profile from configureIntervalTables() is selected, so a bare
    // stepper uses the recurrence fallback.
    _c0 = static_cast<float>(0.676 * sqrt(2.0 / _acceleration) * 1000000.0);
}

StepperBase::~StepperBase()
{
    critical_section_deinit(&_lock);
}

void StepperBase::moveTo(long absolute)
{
    Guard guard(*this);
    moveToLocked(absolute);
}

void StepperBase::moveToLocked(long absolute)
{
    if (_limitsEnabled)
    {
        if (absolute < _minPosition)
        {
            absolute = _minPosition;
        }
        else if (absolute > _maxPosition)
        {
            absolute = _maxPosition;
        }
    }

    if (_targetPos != absolute)
    {
        _targetPos = absolute;

        if (_stepPio == nullptr)
        {
            // No PIO configured: keep the legacy polling behaviour.
            computeNewSpeed();
        }
        else if (!_moving)
        {
            startMove();
        }

        // While moving, the PIO already has the command for the step in
        // flight. The next IRQ recomputes the profile against the new target,
        // so there is one step of pipeline lag but the position stays exact.

        onTargetChanged(absolute);
    }
}

void StepperBase::move(long relative)
{
    Guard guard(*this);
    moveToLocked(_currentPos + relative);
}

boolean StepperBase::runSpeed()
{
    Guard guard(*this);
    return runSpeedLocked();
}

boolean StepperBase::runSpeedLocked()
{
    // CPU-timed jog only (calibration). Timed moves are stepped by the PIO IRQ
    // and must not push extra commands here.
    if (_stepPio == nullptr || _moving || !_stepInterval)
    {
        return false;
    }

    uint32_t time = time_us_32();
    uint32_t delta = time - _lastStepTime;

    if (delta >= _stepInterval)
    {
        // The direction is carried by the jog command, so changing it here is
        // enough; there is no separate DIR pin update to schedule.
        _direction = _futureDirection;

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
    Guard guard(*this);
    return _targetPos - _currentPos;
}

long StepperBase::targetPosition()
{
    Guard guard(*this);
    return _targetPos;
}

long StepperBase::currentPosition()
{
    Guard guard(*this);
    return _currentPos;
}

long StepperBase::stepsToStop()
{
    Guard guard(*this);
    return _stepsToStop;
}

// Useful during initialisations or after initial positioning
// Sets speed to 0
void StepperBase::setCurrentPosition(long position)
{
    Guard guard(*this);
    _targetPos = _currentPos = position;
    _n = 0;
    _stepInterval = 0;
    _speed = 0.0f;
    _moving = false;
    _stepsToStop = 0;
}

void StepperBase::setPositionLimits(long minPosition, long maxPosition)
{
    if (minPosition > maxPosition)
    {
        long swap = minPosition;
        minPosition = maxPosition;
        maxPosition = swap;
    }

    Guard guard(*this);
    _minPosition = minPosition;
    _maxPosition = maxPosition;
    _limitsEnabled = true;
}

void StepperBase::clear()
{
    Guard guard(*this);
    shouldClear = false;

    if (_stepPio != nullptr)
    {
        // Force STEP low without disturbing the rest of the PIO program.
        pio_sm_exec(_stepPio, _stepSm, pio_encode_set(pio_pins, 0));
        return;
    }

    sio_hw->gpio_clr = (1 << _pin[0]);
}

void StepperBase::computeNewSpeed()
{
    // Caller holds the Guard, so read the shared fields directly instead of
    // going through the locked public getter.
    long distanceTo = _targetPos - _currentPos; // +ve is clockwise from current location

    long stepsToStop = (long)((_speed * _speed) / (2.0 * _acceleration)); // Equation 16
    this->_stepsToStop = stepsToStop;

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
        bool fromTable = false;
        const float *table =
            _intervalTable != nullptr ? _intervalTable->interval : nullptr;

        if (table != nullptr)
        {
            if (_n > 0)
            {
                if (_n < (long)STEPPER_INTERVAL_TABLE_SIZE)
                {
                    _cn = table[_n];
                    fromTable = true;
                }
                else if (table[STEPPER_INTERVAL_TABLE_SIZE - 1] <= _cmin)
                {
                    // The table already covers intervals below the configured
                    // top speed, so a long cruise just stays at _cmin.
                    _cn = _cmin;
                    fromTable = true;
                }
            }
            else
            {
                const long index = -_n - 1;
                if (index < (long)STEPPER_INTERVAL_TABLE_SIZE)
                {
                    _cn = table[index];
                    fromTable = true;
                }
            }
        }

        if (!fromTable)
        {
            _cn = _cn - ((2.0f * _cn) / ((4.0f * _n) + 1.0f));
        }

        _cn = max(_cn, _cmin);
    }

    _n++;
    _stepInterval = _cn;
    _speed = 1000000.0f / _cn;
    if (_direction == false)
        _speed = -_speed;
}

void StepperBase::configureIntervalTables(float ballAcceleration,
                                          float paddleAcceleration,
                                          float paddleQuickStopAcceleration)
{
    if (ballAcceleration <= 0.0f || paddleAcceleration <= 0.0f ||
        paddleQuickStopAcceleration <= 0.0f)
    {
        return;
    }

    IntervalTableSet &set = intervalTables();
    critical_section_enter_blocking(&set.lock);

    StepperIntervalTable &ball =
        set.tables[static_cast<uint8_t>(StepperAccelerationProfile::Ball)];
    StepperIntervalTable &paddle =
        set.tables[static_cast<uint8_t>(StepperAccelerationProfile::Paddle)];
    StepperIntervalTable &quick = set.tables[static_cast<uint8_t>(
        StepperAccelerationProfile::PaddleQuickStop)];

    if (ball.acceleration != ballAcceleration ||
        paddle.acceleration != paddleAcceleration ||
        quick.acceleration != paddleQuickStopAcceleration)
    {
        buildIntervalTable(ball, ballAcceleration);
        buildIntervalTable(paddle, paddleAcceleration);
        buildIntervalTable(quick, paddleQuickStopAcceleration);
    }

    critical_section_exit(&set.lock);
}

void StepperBase::setAccelerationProfile(StepperAccelerationProfile profile)
{
    const uint8_t index = static_cast<uint8_t>(profile);
    if (index >= INTERVAL_TABLE_COUNT)
    {
        return;
    }

    StepperIntervalTable *newTable = &intervalTables().tables[index];
    Guard guard(*this);

    if (newTable->acceleration <= 0.0f)
    {
        return; // Tables have not been configured yet.
    }

    if (_intervalTable == newTable &&
        _acceleration == newTable->acceleration)
    {
        return;
    }

    // Recompute _n per Equation 17 from the previous acceleration.
    if (_acceleration > 0.0f)
    {
        _n = _n * (_acceleration / newTable->acceleration);
    }

    _c0 = newTable->c0;
    _acceleration = newTable->acceleration;
    _intervalTable = newTable;
    computeNewSpeed();
}

const float *StepperBase::intervalTable() const
{
    return _intervalTable != nullptr ? _intervalTable->interval : nullptr;
}

// Run the motor to implement speed and acceleration in order to proceed to the target position
// You must call this at least once per step, preferably in your main loop
// If the motor is in the desired position, the cost is very small
// returns true if the motor is still running to the target position.
boolean StepperBase::run()
{
    Guard guard(*this);

    if (_stepPio != nullptr)
    {
        // The PIO IRQ owns timed motion. This call is only kept for API
        // compatibility (for example, calibration busy-waits on it).
        return _moving || _targetPos != _currentPos;
    }

    if (runSpeedLocked())
        computeNewSpeed();
    return _speed != 0.0 || _targetPos != _currentPos;
}

void StepperBase::setMaxSpeed(float speed)
{
    if (speed < 0.0)
    {
        speed = -speed;
    }

    Guard guard(*this);
    if (_maxSpeed != speed)
    {
        _maxSpeed = speed;

        // Ball::shootAngle() can pass 0 for an axis with no velocity component
        // on a horizontal/vertical shot. Keep the previous _cmin in that case:
        // dividing by zero would make _cmin (and then _cn/_stepInterval)
        // infinite and corrupt the step timing of an axis that is still
        // moving while it decelerates to its new target.
        if (speed > 0.0f)
        {
            _cmin = 1000000.0 / speed;
        }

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
    Guard guard(*this);
    return _maxSpeed;
}

void StepperBase::setSpeed(float speed)
{
    Guard guard(*this);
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
    Guard guard(*this);
    return _speed;
}

float StepperBase::timeToStopSeconds()
{
    Guard guard(*this);
    if (_acceleration <= 0.0f)
    {
        return 0.0f;
    }
    return fabs(_speed) / _acceleration;
}

float StepperBase::timeToTargetSeconds()
{
    Guard guard(*this);
    const long distance = _targetPos - _currentPos;
    const float d = fabs((float)distance);
    const float a = _acceleration;
    const float vmax = _maxSpeed;

    if (d <= 0.5f || a <= 0.0f || vmax <= 0.0f)
    {
        return 0.0f;
    }

    float v = fabs(_speed);
    if (v > vmax)
    {
        v = vmax;
    }

    // Only the goal-synchronization path uses this estimate, where both axes
    // move toward their targets. If an axis is reversing, fall back to the
    // current braking time.
    const bool towardTarget =
        (distance > 0 && _speed >= 0.0f) ||
        (distance < 0 && _speed <= 0.0f);
    if (!towardTarget && v > 0.0f)
    {
        return v / a;
    }

    const float stopDist = (v * v) / (2.0f * a);
    if (d <= stopDist)
    {
        float remaining = v * v - 2.0f * a * d;
        if (remaining < 0.0f)
        {
            remaining = 0.0f;
        }
        return (v - sqrtf(remaining)) / a;
    }

    const float accelDist = (vmax * vmax - v * v) / (2.0f * a);
    const float decelDist = (vmax * vmax) / (2.0f * a);
    if (d >= accelDist + decelDist)
    {
        return (vmax - v) / a +
               (d - accelDist - decelDist) / vmax +
               vmax / a;
    }

    // Triangular profile: accelerate from v to peak, then brake to the target.
    float peak = sqrtf(a * d + 0.5f * v * v);
    if (peak > vmax)
    {
        peak = vmax;
    }
    if (peak < v)
    {
        peak = v;
    }
    return (peak - v) / a + peak / a;
}

void StepperBase::step(long step)
{
    (void)(step); // Unused

    if (_stepPio == nullptr)
    {
        return;
    }

    // Jog command: direction bit with a zero delay, so the PIO pulses
    // immediately and the CPU keeps ownership of the step timing.
    _lastDirection = _direction;
    uint32_t directionBit = _direction ^ (_pinInverted[1] != 0);
    pio_sm_put_blocking(_stepPio, _stepSm, directionBit);
}

void StepperBase::claimPioStateMachines()
{
    for (uint sm = 0; sm < 4; sm++)
    {
        if (!pio_sm_is_claimed(pio0, sm))
        {
            pio_sm_claim(pio0, sm);
        }
    }
}

void StepperBase::initStepPio(PIO pio, uint sm, uint offset)
{
    // Claim the state machine so other PIO clients (FastLED picks a free PIO
    // block) do not reuse the stepper's SM. The early setup path may already
    // have claimed it via claimPioStateMachines().
    if (!pio_sm_is_claimed(pio, sm))
    {
        pio_sm_claim(pio, sm);
    }

    _stepPio = pio;
    _stepSm = sm;
    _StepPioOffset = offset;
    uint8_t stepPin = _pin[0];
    uint8_t dirPin = _pin[1];

    // Configure and initialize state machine
    pio_sm_config c = pio_get_default_sm_config();
    sm_config_set_wrap(&c, offset, offset + PULSE_PROGRAM_LENGTH - 1);
    sm_config_set_set_pins(&c, stepPin, 1);
    sm_config_set_out_pins(&c, dirPin, 1);

    pio_gpio_init(pio, stepPin);
    pio_gpio_init(pio, dirPin);
    pio_sm_set_consecutive_pindirs(pio, sm, stepPin, 1, true);
    pio_sm_set_consecutive_pindirs(pio, sm, dirPin, 1, true);

    // Run the PIO at 1 MHz on both RP2040 and RP2350, so one delay cycle
    // is 1 us. The pulse program holds STEP high for 5 cycles (5 us).
    sm_config_set_clkdiv(&c, (float)clock_get_hz(clk_sys) / 1000000.0f);

    pio_sm_init(pio, sm, offset, &c);
    pio_sm_set_enabled(pio, sm, true);

    // The PIO raises flag (0 + SM index) % 4; keep the matching dispatcher
    // slot. SM0..SM3 map to flags 0..3.
    _irqSlots[sm & 3] = this;
}

void StepperBase::startMove()
{
    if (_targetPos == _currentPos)
    {
        return;
    }

    _n = 0;
    _speed = 0.0f;
    _direction = (_targetPos > _currentPos);
    computeNewSpeed();

    // Drop any command left over from a jog step, and its IRQ flag, so it is
    // not mistaken for the first timed step.
    pio_sm_clear_fifos(_stepPio, _stepSm);
    pio_interrupt_clear(_stepPio, _stepSm & 3);

    // The PIO counts the last interval after the final step of a move. Force
    // the delay loop to end so a new move does not sit through an interval
    // that belonged to the move that just stopped.
    pio_sm_exec(_stepPio, _stepSm, pio_encode_set(pio_x, 0));

    _moving = true;
    pushCommand();
}

void StepperBase::pushCommand()
{
    uint32_t delay = 0;

    if (_stepInterval > FIXED_OVERHEAD_US)
    {
        delay = _stepInterval - FIXED_OVERHEAD_US;

        if (delay > MAX_DELAY_US)
        {
            delay = MAX_DELAY_US;
        }
    }

    _lastDirection = _futureDirection;
    uint32_t directionBit = _futureDirection ^ (_pinInverted[1] != 0);
    pio_sm_put_blocking(_stepPio, _stepSm, (delay << 1) | directionBit);
}

void StepperBase::onPioIrq()
{
    Guard guard(*this);

    if (!_moving)
    {
        // Jog/calibration step: runSpeed() already counted it.
        return;
    }

    // Every timed IRQ is one completed step, including a step that was
    // already in flight when a new target or stop was requested.
    _currentPos += _lastDirection ? 1 : -1;
    _direction = _lastDirection;

    if (_currentPos == _targetPos)
    {
        _speed = 0.0f;
        _n = 0;
        _stepInterval = 0;
        _stepsToStop = 0;
        _moving = false;
        return; // Do not queue another command; the PIO blocks on pull.
    }

    computeNewSpeed();
    pushCommand();
}

void StepperBase::pioIrqHandler()
{
    for (uint i = 0; i < 4; i++)
    {
        uint32_t flag = 1u << i;

        if ((pio0->irq & flag) == 0)
        {
            continue;
        }

        // Clear only this flag. Writing a one-bit mask leaves the other state
        // machines' pending flags untouched, so a step IRQ cannot be lost to
        // the clear. The same state machine cannot raise its flag again until
        // its next step, far outside this read/write window.
        pio0->irq = flag;

        if (_irqSlots[i] != nullptr)
        {
            _irqSlots[i]->onPioIrq();
        }
    }
}

void StepperBase::enablePioIrq()
{
    static bool installed = false;

    if (!installed)
    {
        // Route all four IRQ flags to the PIO0_IRQ_0 line. The program uses
        // `irq ... rel`, so each state machine owns one flag.
        pio_set_irq0_source_enabled(pio0, pis_interrupt0, true);
        pio_set_irq0_source_enabled(pio0, pis_interrupt1, true);
        pio_set_irq0_source_enabled(pio0, pis_interrupt2, true);
        pio_set_irq0_source_enabled(pio0, pis_interrupt3, true);

        irq_set_exclusive_handler(PIO0_IRQ_0, pioIrqHandler);
        installed = true;
    }

    irq_set_enabled(PIO0_IRQ_0, true);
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
    while (run())
    {
        // Timed moves are stepped by the PIO IRQ, so this does not need to
        // spin at CPU speed.
        sleep_ms(1);
    }
}

boolean StepperBase::runSpeedToPosition()
{
    Guard guard(*this);
    if (_targetPos == _currentPos)
    {
        return false;
    }

    this->_futureDirection = (_targetPos > _currentPos);

    return runSpeedLocked();
}

// Blocks until the new target position is reached
void StepperBase::runToNewPosition(long position)
{
    moveTo(position);
    runToPosition();
}

void StepperBase::stop()
{
    Guard guard(*this);
    if (_speed != 0.0)
    {
        long stepsToStop = (long)((_speed * _speed) / (2.0 * _acceleration)) + 1; // Equation 16 (+integer rounding)
        long target = _currentPos + ((_speed > 0) ? stepsToStop : -stepsToStop);
        moveToLocked(target);
    }
}

bool StepperBase::isRunning()
{
    Guard guard(*this);
    if (_stepPio != nullptr)
    {
        return _moving || _speed != 0.0f || _targetPos != _currentPos;
    }

    return !(_speed == 0.0 && _targetPos == _currentPos && !shouldClear);
}

void StepperBase::updateDirection()
{
    Guard guard(*this);
    if (_futureDirection != _direction)
    {
        _direction = _futureDirection;
        writeDirectionPin();
    }
}

void StepperBase::writeDirectionPin()
{
    if (_stepPio != nullptr)
    {
        // The PIO drives DIR from each command word.
        return;
    }

    if (_direction ^ _pinInverted[1])
    {
        sio_hw->gpio_set = (1 << _pin[1]);
    }
    else
    {
        sio_hw->gpio_clr = (1 << _pin[1]);
    }
}
