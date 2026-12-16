#include "Paddle.hpp"
#include <Configuration.hpp>
#include <Ball.hpp>
#include <Homing.hpp>
#include <MotionPredict.hpp>
#include <pico/critical_section.h>
#include "sign.hpp"

Paddle *Paddle::instances[2];
bool Paddle::calibrated = false;
volatile bool Paddle::attached = false;
volatile bool Paddle::encoderEnabled[2] = {true, true};

namespace
{
critical_section_t s_updateLock;
volatile bool s_updateLockInitialized = false;

// Encoder pulse intervals above this are treated as an idle gap: the moving
// average window is cleared and the edge only re-seeds the timestamp.
constexpr uint32_t ENCODER_IDLE_GAP_US = 250000;
// Pulses whose moving-average interval exceeds this are ignored (slow turn).
constexpr uint32_t ENCODER_SLOW_AVERAGE_US = 80000;

struct UpdateLockGuard
{
    UpdateLockGuard()
    {
        critical_section_enter_blocking(&s_updateLock);
    }

    ~UpdateLockGuard()
    {
        critical_section_exit(&s_updateLock);
    }
};

// Returns true when an encoder edge should update futureTarget.
// - Edges closer than the configured minimum pulse width are contact bounce;
//   they neither change the timestamp nor enter the average window.
// - A gap longer than ENCODER_IDLE_GAP_US clears stale samples and is not
//   counted.
// - Otherwise the interval enters the moving average and is accepted only if
//   the average does not exceed ENCODER_SLOW_AVERAGE_US.
bool encoderPulseAccepted(PulseTracker &tracker, const PongConfig &cfg)
{
    uint32_t now = time_us_32();
    uint32_t dt = now - tracker.getLastPulseTime();

    if (dt < cfg.encoderMinPulseWidthUs)
    {
        return false;
    }

    if (dt > ENCODER_IDLE_GAP_US)
    {
        tracker.reset(now);
        return false;
    }

    tracker.setPulseTime(now);

    return tracker.addPulse(dt) <= ENCODER_SLOW_AVERAGE_US;
}
} // namespace

void Paddle::initialize()
{
    if (!s_updateLockInitialized)
    {
        critical_section_init(&s_updateLock);
        s_updateLockInitialized = true;
    }
}

Paddle::Paddle()
{
    this->ptA = new PulseTracker();
    this->ptB = new PulseTracker();
}

void Paddle::initializeEncoder(int A, int B)
{
    pinMode(A, INPUT_PULLUP);
    pinMode(B, INPUT_PULLUP);

    this->_pinA = A;
    this->_pinB = B;
}

void Paddle::initializeStepper(int step, int dir, const PongConfig *config)
{
    this->_config = config != nullptr ? config : &defaultPongConfig();
    const PongConfig &cfg = configuration();

    pinMode(step, OUTPUT);
    pinMode(dir, OUTPUT);

    StepperBase::configureIntervalTables(
        static_cast<float>(cfg.acceleration),
        static_cast<float>(cfg.quickStopAcceleration));
    this->_stepper = new PaddleStepper(step, dir, this->_config);
    this->_stepper->setMaxSpeed(cfg.paddleMaxSpeed());
    this->_stepper->setAccelerationProfile(StepperAccelerationProfile::Normal);
}

void Paddle::applyConfiguration()
{
    if (this->_config == nullptr || this->_stepper == NULL)
    {
        return;
    }

    const PongConfig &cfg = configuration();
    const long clampedTarget = constrain((long)this->futureTarget,
                                         0L,
                                         (long)cfg.paddleLimit);
    this->futureTarget = clampedTarget;

    StepperBase::configureIntervalTables(
        static_cast<float>(cfg.acceleration),
        static_cast<float>(cfg.quickStopAcceleration));
    this->_stepper->setPositionLimits(0, cfg.paddleLimit);
    this->_stepper->setMaxSpeed(cfg.paddleMaxSpeed());
    this->_stepper->setAccelerationProfile(StepperAccelerationProfile::Normal);
}

void Paddle::center()
{
    this->_stepper->moveTo(this->configuration().paddleCenter());
}

void Paddle::stop()
{
    this->_stepper->stop();
}

int Paddle::readA()
{
    return digitalRead(this->_pinA);
    // return bitRead(this->_registerA, this->_bitMaskA);
}

int Paddle::readB()
{
    return digitalRead(this->_pinB);
    // return bitRead(this->_registerB, this->_bitMaskB);
}

void Paddle::increment()
{
    long next = this->futureTarget + 1;
    this->futureTarget = constrain(next, 0L,
                                   (long)this->configuration().paddleLimit);
}

void Paddle::decrement()
{
    long next = this->futureTarget - 1;
    this->futureTarget = constrain(next, 0L,
                                   (long)this->configuration().paddleLimit);
}

void Paddle::setEncoderEnabled(int side, bool enabled)
{
    if (side >= 0 && side < 2)
    {
        Paddle::encoderEnabled[side] = enabled;
    }
}

Paddle::~Paddle()
{
    delete this->ptA;
    delete this->ptB;
    delete this->_stepper;
    delete this->limitSwitch;
}

long Paddle::getPosition()
{
    return this->_stepper->currentPosition();
}

long Paddle::getCenterRelativePosition()
{
    return this->getPosition() - this->configuration().paddleCenter();
}

bool Paddle::needsToMove()
{
    return this->_stepper->isRunning();
}

void Paddle::setMaxSpeed(float speed)
{
    this->_stepper->setMaxSpeed(speed);
}

long Paddle::stepsToQuickStop()
{
    return (this->_stepper->stepsToStop() >> 2) * sign(this->_stepper->speed());
}

void Paddle::isrReadEncoder0()
{
    if (Paddle::instances[0] == NULL || !Paddle::encoderEnabled[0])
    {
        return;
    }

    int b = Paddle::instances[0]->readB();

    auto& instance = *Paddle::instances[0]->ptA;

    if (!encoderPulseAccepted(
            instance, Paddle::instances[0]->configuration()))
    {
        return;
    }
    // Paddle::instances[0]->last_pulse_time = now;

    // Paddle::instances[0]->pulse_history >>= 1;
    // if (dt <= 10000)  // 5 ms threshold
    //     Paddle::instances[0]->pulse_history |= 0x80;  // set MSB
    // // else leave MSB = 0

    // if (Paddle::instances[0]->pulse_history != 0xFF) {
    //     return;
    // }

    if (b == LOW)
    {
        Paddle::instances[0]->increment();
    }
    else
    {
        Paddle::instances[0]->decrement();
    }

}

void Paddle::isrReadEncoder01()
{
    if (Paddle::instances[0] == NULL || !Paddle::encoderEnabled[0])
    {
        return;
    }

    int a = Paddle::instances[0]->readA();

    auto& instance = *Paddle::instances[0]->ptB;

    if (!encoderPulseAccepted(
            instance, Paddle::instances[0]->configuration()))
    {
        return;
    }

    if (a == HIGH)
    {
        Paddle::instances[0]->increment();
    }
    else
    {
        Paddle::instances[0]->decrement();
    }
}

void Paddle::isrReadEncoder10()
{
    if (Paddle::instances[1] == NULL || !Paddle::encoderEnabled[1])
    {
        return;
    }

    int b = Paddle::instances[1]->readB();

    auto& instance = *Paddle::instances[1]->ptA;

    if (!encoderPulseAccepted(
            instance, Paddle::instances[1]->configuration()))
    {
        return;
    }

    if (b == LOW)
    {
        Paddle::instances[1]->increment();
    }
    else
    {
        Paddle::instances[1]->decrement();
    }
}

void Paddle::isrReadEncoder11()
{
    if (Paddle::instances[1] == NULL || !Paddle::encoderEnabled[1])
    {
        return;
    }

    int a = Paddle::instances[1]->readA();

    auto& instance = *Paddle::instances[1]->ptB;

    if (!encoderPulseAccepted(
            instance, Paddle::instances[1]->configuration()))
    {
        return;
    }

    if (a == HIGH)
    {
        Paddle::instances[1]->increment();
    }
    else
    {
        Paddle::instances[1]->decrement();
    }
}

bool Paddle::calibrate()
{
    Paddle::calibrated = false;

    Paddle *p1 = Paddle::instances[0];
    Paddle *p2 = Paddle::instances[1];

    if (p1 == NULL || p2 == NULL ||
        p1->_stepper == NULL || p2->_stepper == NULL ||
        p1->limitSwitch == NULL || p2->limitSwitch == NULL)
    {
        return false;
    }

    // Home both paddles together, with three progressively slower passes.
    Homing::Axis axes[2] = {
        {p1->_stepper, p1->limitSwitch},
        {p2->_stepper, p2->limitSwitch},
    };

    const PongConfig &cfg = p1->configuration();
    if (!Homing::homeAxes(axes, 2, cfg))
    {
        return false;
    }

    // Home positions are shared with the Wokwi display chip through
    // PongGeometry.h by default and derived from the active geometry config.
    // setCurrentPosition() resets the jog speed as well.
    p1->_stepper->setCurrentPosition(cfg.paddleHomePos());
    p2->_stepper->setCurrentPosition(p2->configuration().paddleHomePos());
    Paddle::calibrated = true;
    return true;
}

void Paddle::centerAll()
{
    Paddle *p1 = Paddle::instances[0];
    Paddle *p2 = Paddle::instances[1];

    p1->_stepper->moveTo(p1->configuration().paddleCenter());
    p2->_stepper->moveTo(p2->configuration().paddleCenter());
    sleep_ms(1);
}

void Paddle::run()
{
    Paddle::instances[0]->_stepper->run();
    Paddle::instances[1]->_stepper->run();
}

bool Paddle::isRunning()
{
    return Paddle::instances[0]->needsToMove() || Paddle::instances[1]->needsToMove();
}

void Paddle::update()
{
    if (!Paddle::attached)
    {
        return;
    }

    Paddle::initialize();

    // Serialize target forwarding with attach/detach so a detach cannot be
    // overtaken by a stale target command from core 1.
    UpdateLockGuard guard;

    if (!Paddle::attached)
    {
        return;
    }

    Paddle *p1 = Paddle::instances[0];
    Paddle *p2 = Paddle::instances[1];

    if (p1 == NULL || p2 == NULL)
    {
        return;
    }

    p1->_stepper->moveTo((long)p1->futureTarget);
    p2->_stepper->moveTo((long)p2->futureTarget);
}

void Paddle::attachPaddles()
{
    Paddle::initialize();

    {
        // Publish the starting targets before core 1 starts forwarding them.
        UpdateLockGuard guard;
        Paddle::attached = false;
        Paddle::instances[0]->futureTarget = Paddle::instances[0]->_stepper->currentPosition();
        Paddle::instances[1]->futureTarget = Paddle::instances[1]->_stepper->currentPosition();
        Paddle::instances[0]->ptA->reset();
        Paddle::instances[0]->ptB->reset();
        Paddle::instances[1]->ptA->reset();
        Paddle::instances[1]->ptB->reset();
        Paddle::attached = true;
    }

#ifdef ARDUINO_ARCH_RP2040
    attachInterrupt(
        digitalPinToInterrupt(
            Paddle::instances[0]->_pinA),
        Paddle::isrReadEncoder0, RISING);
    attachInterrupt(
        digitalPinToInterrupt(
            Paddle::instances[0]->_pinB),
        Paddle::isrReadEncoder01, RISING);
    attachInterrupt(
        digitalPinToInterrupt(
            Paddle::instances[1]->_pinA),
        Paddle::isrReadEncoder10, RISING);
    attachInterrupt(
        digitalPinToInterrupt(
            Paddle::instances[1]->_pinB),
        Paddle::isrReadEncoder11, RISING);
#endif
#ifdef ARDUINO_SAM_DUE
    attachInterrupt(
        digitalPinToInterrupt(
            Paddle::instances[0]->_pinA),
        Paddle::isrReadEncoder0, RISING);
    attachInterrupt(
        digitalPinToInterrupt(
            Paddle::instances[0]->_pinB),
        Paddle::isrReadEncoder01, RISING);
    attachInterrupt(
        digitalPinToInterrupt(
            Paddle::instances[1]->_pinA),
        Paddle::isrReadEncoder10, RISING);
    attachInterrupt(
        digitalPinToInterrupt(
            Paddle::instances[1]->_pinB),
        Paddle::isrReadEncoder11, RISING);
#endif
}

void Paddle::detachPaddles()
{
    Paddle::initialize();
    {
        UpdateLockGuard guard;
        Paddle::attached = false;
    }
    detachInterrupt(digitalPinToInterrupt(Paddle::instances[0]->_pinA));
    detachInterrupt(digitalPinToInterrupt(Paddle::instances[1]->_pinA));
    detachInterrupt(digitalPinToInterrupt(Paddle::instances[0]->_pinB));
    detachInterrupt(digitalPinToInterrupt(Paddle::instances[1]->_pinB));
}

void Paddle::quickStop()
{
    // Switches both steppers to the prebuilt quick-stop acceleration table.
    Paddle::instances[0]->_stepper->setAccelerationProfile(
        StepperAccelerationProfile::QuickStop);
    Paddle::instances[1]->_stepper->setAccelerationProfile(
        StepperAccelerationProfile::QuickStop);

    Paddle::instances[0]->_stepper->stop();
    Paddle::instances[1]->_stepper->stop();
}

void Paddle::resetAcceleration()
{
    Paddle::instances[0]->_stepper->setAccelerationProfile(
        StepperAccelerationProfile::Normal);
    Paddle::instances[1]->_stepper->setAccelerationProfile(
        StepperAccelerationProfile::Normal);
}

// ---------------------------------------------------------------------------
// Collision prediction
//
// When the trigger fires, X is exactly stepsToStopX before the paddle contact
// line. If a hit is assumed, the ball brakes from its current X speed and
// reaches the paddle after tHit = |vx| / BALL_ACCELERATION. Both the ball and
// the paddle are stepper driven, so their Y positions at tHit are predicted
// with the same acceleration/cruise/deceleration shape the steppers use.
// ---------------------------------------------------------------------------

byte Paddle::tryShoot(Ball *ball)
{
    const PongConfig &cfg = this->configuration();
    float tHit = fabsf(ball->_xStepper->speed()) /
                 (float)cfg.acceleration;

    if (tHit <= 0.0f)
    {
        return 0;
    }

    const long paddleHalf = (long)cfg.paddleWidthHalf();
    const long hitzone = paddleHalf + (long)cfg.ballWidthHalf();

    long ballPos = (long)round(MotionPredict::predictBallY(ball, tHit, cfg)) -
                   (cfg.gameplayAreaY >> 1);
    long paddlePos =
        (long)round(MotionPredict::predictPaddleY(this, tHit, cfg)) -
        cfg.paddleCenter();

    long relativePosition = ballPos - paddlePos;

    if (relativePosition < -hitzone || relativePosition > hitzone)
    {
        return 0;
    }

    relativePosition = constrain(relativePosition, -paddleHalf, paddleHalf);

    return round(map(relativePosition,
                     -paddleHalf, paddleHalf,
                     MIN_ANGLE_MUL, MAX_ANGLE_MUL)) * ANGLE_STEP;
}
