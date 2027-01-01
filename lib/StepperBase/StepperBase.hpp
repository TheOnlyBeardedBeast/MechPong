#pragma once

#include <Arduino.h>
#include <hardware/pio.h>
#include <pico/critical_section.h>

constexpr uint16_t STEPPER_INTERVAL_TABLE_SIZE = 512;

struct StepperIntervalTable;

/// @brief Which of the shared acceleration profiles a stepper uses.
enum class StepperAccelerationProfile : uint8_t
{
    Ball = 0,
    Paddle = 1,
    PaddleQuickStop = 2,
};

/// @brief Shared stepper motion control with PIO step generation.
///
/// moveTo() only changes the target. When the axis is idle it also primes the
/// PIO with the first (direction, delay) command. From then on the PIO owns the
/// timing: it drives DIR, pulses STEP, raises its IRQ flag, waits out the step
/// interval and pulls the next command. The shared PIO IRQ handler advances the
/// position, recomputes the motion profile and pushes the next command.
///
/// CPU-timed jogging (calibration) still uses runSpeed(); timed moves must not
/// call it because the PIO IRQ owns those steps.
///
/// Derived classes may override onTargetChanged() to react to a new target
/// position (for example, to forward it to a follower).
class StepperBase
{
public:
    StepperBase(uint8_t pin1 = 2, uint8_t pin2 = 3);
    virtual ~StepperBase();

    StepperBase(const StepperBase &) = delete;
    StepperBase &operator=(const StepperBase &) = delete;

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
    void setSpeed(float speed);
    float speed();

    /// @brief Build (or replace) the shared acceleration tables.
    ///
    /// All steppers share three precomputed interval tables: ball motion,
    /// paddle motion and paddle quick-stop. Calling this with new values
    /// rebuilds the tables in place; call setAccelerationProfile() on the
    /// steppers to refresh their cached acceleration parameters.
    static void configureIntervalTables(float ballAcceleration,
                                        float paddleAcceleration,
                                        float paddleQuickStopAcceleration);

    /// @brief Select one of the shared acceleration tables without rebuilding.
    void setAccelerationProfile(StepperAccelerationProfile profile);

    /// @brief Shared precomputed step intervals (microseconds) in use, or null.
    const float *intervalTable() const;

    /// @brief Estimated time (seconds) until the axis comes to rest if
    /// stop() is called now.
    float timeToStopSeconds();

    /// @brief Estimated time (seconds) until the axis reaches its target.
    float timeToTargetSeconds();

    // Position
    long distanceToGo();
    long targetPosition();
    long currentPosition();
    void setCurrentPosition(long position);
    void setPositionLimits(long minPosition, long maxPosition);
    long stepsToStop();

    // Driver pins and step timing
    void setMinPulseWidth(unsigned int minWidth);
    void setEnablePin(uint8_t enablePin = 0xff);
    void setPinsInverted(bool directionInvert = false, bool stepInvert = false, bool enableInvert = false);
    void setPinsInverted(bool pin1Invert, bool pin2Invert, bool pin3Invert, bool pin4Invert, bool enableInvert);
    void initStepPio(PIO pio, uint sm, uint offset);

    /// @brief Reserve all four PIO0 state machines for the stepper axes.
    ///
    /// Safe to call more than once. Calling this before FastLED starts ensures
    /// FastLED picks a free PIO block (PIO1) for the lighting strip.
    static void claimPioStateMachines();

    /// @brief Install the shared PIO0 IRQ handler and enable PIO0_IRQ_0 on the
    /// calling core.
    ///
    /// Call this once per program, on the core that should service the step
    /// IRQs. In MechPong that is core 1 (setup1()).
    static void enablePioIrq();

    bool isRunning();
    void updateDirection();
    void clear();

protected:
    /// @brief Locks the stepper state for the lifetime of the guard.
    ///
    /// Stepper state is shared between the game loop (core 0), the paddle
    /// update loop (core 1) and the PIO step IRQ (core 1). The guard also
    /// disables interrupts on the calling core, so the PIO IRQ cannot observe
    /// a half-updated motion profile.
    class Guard
    {
    public:
        explicit Guard(StepperBase &stepper);
        ~Guard();

        Guard(const Guard &) = delete;
        Guard &operator=(const Guard &) = delete;

    private:
        StepperBase &_stepper;
    };

    /// @brief Emit one step pulse. The default implementation triggers the PIO.
    virtual void step(long step);

    /// @brief Recalculate the step interval and speed for the next step.
    /// The caller must hold a Guard.
    void computeNewSpeed();

    /// @brief Called after moveTo() changes the target position.
    /// The caller holds the stepper Guard, so derived classes may access
    /// protected state directly, but must not lock this stepper again.
    virtual void onTargetChanged(long absolute) { (void)absolute; }

    /// @brief Write the current direction to the direction pin.
    void writeDirectionPin();

    boolean _direction = false; // true == clockwise
    boolean _futureDirection = false;
    long _currentPos = 0;

private:
    /// @brief moveTo() with the state lock already held.
    void moveToLocked(long absolute);

    /// @brief runSpeed() with the state lock already held.
    boolean runSpeedLocked();

    /// @brief Start a PIO-timed move from rest. Caller holds the Guard.
    void startMove();

    /// @brief Push the next (direction, delay) command to the PIO.
    /// Caller holds the Guard.
    void pushCommand();

    /// @brief Advance the position after one completed PIO step and schedule
    /// the next step.
    void onPioIrq();

    /// @brief Shared PIO0_IRQ_0 handler; dispatches by IRQ flag.
    static void pioIrqHandler();

    /// @brief Stepper for each PIO IRQ flag (SM0 -> 0, SM1 -> 1, ...).
    static StepperBase *_irqSlots[4];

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

    // Shared acceleration step intervals indexed by signed step counter _n:
    // positive _n uses table[_n], negative _n (deceleration) uses
    // table[-_n - 1]. Entries beyond the table fall back to the recurrence
    // (low acceleration) or the minimum interval (long cruise).
    StepperIntervalTable *_intervalTable = nullptr;

    bool shouldClear = false;

    PIO _stepPio = nullptr;
    uint _stepSm = 0;
    uint _StepPioOffset = 0;

    /// @brief Direction encoded in the last command pushed to the PIO.
    bool _lastDirection = false;

    /// @brief True while the PIO IRQ owns the step timing for a timed move.
    volatile bool _moving = false;

    /// @brief Steps needed to brake from the current speed to a stop.
    /// Updated by computeNewSpeed().
    long _stepsToStop = 0;

    bool _limitsEnabled = false;
    long _minPosition = 0;
    long _maxPosition = 0;

    critical_section_t _lock;
};
