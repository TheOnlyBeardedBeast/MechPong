#include <Configuration.hpp>
#include <Homing.hpp>
#include <PongConfig.hpp>
#include <TrigTables.hpp>

#include "Ball.hpp"

int mapAngleToSpeedX(int angle, int spped)
{
    return static_cast<int>((abs(fastSin(angle))) * spped);
}

int mapAngleToSpeedY(int angle, int spped)
{
    return static_cast<int>((abs(fastCos(angle))) * spped);
}

void Ball::init(size_t stepX, size_t dirX, size_t stepY, size_t dirY,
                const PongConfig *config)
{
    this->_config = config != nullptr ? config : &defaultPongConfig();
    const PongConfig &cfg = configuration();

    // pinMode(stepX, OUTPUT);
    pinMode(dirX, OUTPUT);
    // pinMode(stepY, OUTPUT);
    pinMode(dirY, OUTPUT);

    this->_xStepper = new PongStepper(stepX, dirX);
    this->_yStepper = new PongStepper(stepY, dirY);

    this->_maxSpeed = cfg.speedScaling ? cfg.startSpeed() : cfg.topSpeed();
    StepperBase::configureIntervalTables(
        static_cast<float>(cfg.ballAcceleration),
        static_cast<float>(cfg.paddleAcceleration),
        static_cast<float>(cfg.quickStopAcceleration));
    this->_xStepper->setMaxSpeed(cfg.topSpeed());
    this->_yStepper->setMaxSpeed(cfg.topSpeed());
    this->_xStepper->setAccelerationProfile(StepperAccelerationProfile::Ball);
    this->_yStepper->setAccelerationProfile(StepperAccelerationProfile::Ball);
}

void Ball::applyConfiguration()
{
    if (this->_config == nullptr || this->_xStepper == NULL ||
        this->_yStepper == NULL)
    {
        return;
    }

    const PongConfig &cfg = configuration();

    if (_speedCounter > cfg.speedCounterMax)
    {
        _speedCounter = cfg.speedCounterMax;
    }

    _maxSpeed = cfg.speedScaling ? cfg.speedForCounter(_speedCounter)
                                 : cfg.topSpeed();

    StepperBase::configureIntervalTables(
        static_cast<float>(cfg.ballAcceleration),
        static_cast<float>(cfg.paddleAcceleration),
        static_cast<float>(cfg.quickStopAcceleration));
    this->_xStepper->setPositionLimits(0, cfg.gameplayAreaX);
    this->_yStepper->setPositionLimits(0, cfg.gameplayAreaY);
    this->_xStepper->setAccelerationProfile(StepperAccelerationProfile::Ball);
    this->_yStepper->setAccelerationProfile(StepperAccelerationProfile::Ball);
    this->resetSpeeds();
}

void Ball::setCurrentPosition(int x, int y)
{
    this->_xStepper->setCurrentPosition(x);
    this->_yStepper->setCurrentPosition(y);
}

void Ball::setposition(int x, int y)
{
    this->_xStepper->moveTo(x);
    this->_yStepper->moveTo(y);
}

void Ball::stop()
{
    this->_xStepper->stop();
    this->_yStepper->stop();
}

Point Ball::getPosition()
{
    Point result = Point();

    result.x = static_cast<int>(this->_xStepper->currentPosition());
    result.y = static_cast<int>(this->_yStepper->currentPosition());

    return result;
}

long Ball::getCenterRelativePosition()
{
    return this->_yStepper->currentPosition() -
           (this->configuration().gameplayAreaY >> 1);
}

bool Ball::calibrate()
{
    if (this->_xStepper == NULL || this->_yStepper == NULL ||
        this->limitSwitchX == NULL || this->limitSwitchY == NULL)
    {
        return false;
    }

    const PongConfig &cfg = this->configuration();

    Homing::Axis yAxis = {this->_yStepper, this->limitSwitchY, -1};
    if (!Homing::homeAxes(&yAxis, 1, cfg))
    {
        this->_xStepper->setSpeed(0);
        this->_yStepper->setSpeed(0);
        return false;
    }

    // The ball X limit switch is mounted at the far physical end of travel.
    // With the normal (non-inverted) DIR output, negative X steps drive the
    // carriage toward that switch, so X homes in the negative direction while
    // gameplay coordinates stay unchanged.
    Homing::Axis xAxis = {this->_xStepper, this->limitSwitchX, -1};
    if (!Homing::homeAxes(&xAxis, 1, cfg))
    {
        this->_xStepper->setSpeed(0);
        this->_yStepper->setSpeed(0);
        return false;
    }

    // Home positions are shared with the Wokwi display chip through
    // PongGeometry.h by default and derived from the active geometry config.
    this->_xStepper->setCurrentPosition(cfg.ballXHomePos());
    this->_yStepper->setCurrentPosition(cfg.ballYHomePos());
    return true;
}

void Ball::runCenter()
{
    this->center();
}

void Ball::center()
{
    const PongConfig &cfg = this->configuration();
    this->setposition(cfg.gameplayAreaX >> 1, cfg.gameplayAreaY >> 1);
}

bool Ball::needsToMove()
{
    return this->_xStepper->isRunning() || this->_yStepper->isRunning();
}

void Ball::bounce()
{
    uint16_t angle = (this->lastAngle < 180)
                         ? (180 - this->lastAngle)
                         : (540 - this->lastAngle);

    // cos(90) and cos(270) are exactly zero in the lookup table, so the
    // reflected shot would have no vertical component and would leave the
    // ball on the wall. Nudge it back into the playfield.
    if (fastCos(angle) == 0.0f)
    {
        const PongConfig &cfg = this->configuration();
        bool atFarWall = this->getY() >= cfg.gameplayAreaY;

        if (angle == 90)
        {
            angle += atFarWall ? ANGLE_STEP : -ANGLE_STEP;
        }
        else
        {
            angle += atFarWall ? -ANGLE_STEP : ANGLE_STEP;
        }
    }

    this->shootDeg(angle, true);
}

void Ball::shootDeg(uint16_t degrees, bool isBounce)
{
    // Serial.println("SHOOT");
    // Serial.println(degrees);
    this->lastAngle = degrees;
    this->shootAngle(0, isBounce);
}

void Ball::shootAngle(float angleRadians, bool isBounce)
{
    (void)angleRadians; // The angle is kept in lastAngle as an integer degree.

    const PongConfig &cfg = this->configuration();
    Point ballPos = this->getPosition();

    // if(this->lastAngle == 90){
    //     this->_xStepper->setMaxSpeed(mapAngleToSpeedX(this->lastAngle));
    //     this->_xStepper->moveTo(ballPos.x == cfg.gameplayAreaX ? 0 : cfg.gameplayAreaX);

    //     return;
    // }

    if ((ballPos.y == cfg.gameplayAreaY &&
         (this->lastAngle < 90 || this->lastAngle > 270)) ||
        (ballPos.y == 0 &&
         (this->lastAngle > 90 && this->lastAngle < 270)))
    {
        return this->shootDeg(this->inverseAngle(this->lastAngle), isBounce);
    }

    double dy = fastCos(this->lastAngle);
    double dx = fastSin(this->lastAngle);

    bool horizontalModifier = dy >= 0;
    bool verticalModifier = dx >= 0;

    double a = horizontalModifier ? cfg.gameplayAreaY - ballPos.y : ballPos.y;
    double o = verticalModifier ? cfg.gameplayAreaX - ballPos.x : ballPos.x;

    double ty = a / dy;
    double tx = o / dx;

    double t = min(abs(ty), abs(tx));

    // int newX = constrain(ballPos.x + round(dx * t), 0, cfg.gameplayAreaX);
    int newY = constrain(ballPos.y + round(dy * t), 0, cfg.gameplayAreaY);

    this->_xStepper->setMaxSpeed(mapAngleToSpeedX(this->lastAngle,this->_maxSpeed));
    this->_yStepper->setMaxSpeed(mapAngleToSpeedY(this->lastAngle,this->_maxSpeed));

    if (!isBounce)
    {
        this->_xStepper->moveTo(verticalModifier ? cfg.gameplayAreaX : 0);
    }
    this->_yStepper->moveTo(newY);
}

uint16_t Ball::inverseAngle(int16_t angle)
{
    if (angle < 180)
    {
        return 180 - angle;
    }

    return 540 - angle;
}

void Ball::resetSpeeds()
{
    // Apply the current game speed to both axes. This also replaces a zero
    // component speed left by a horizontal/vertical shot, and restores the
    // starting speed after resetGameSpeed() has reset a goal.
    this->_xStepper->setMaxSpeed(this->_maxSpeed);
    this->_yStepper->setMaxSpeed(this->_maxSpeed);
}

void Ball::beginGoalSync()
{
    _goalSyncActive = true;
    _goalYStopScheduled = false;
}

void Ball::updateGoalSync()
{
    if (!_goalSyncActive)
    {
        return;
    }

    if (this->_xStepper == NULL || this->_yStepper == NULL)
    {
        _goalSyncActive = false;
        return;
    }

    if (!_xStepper->isRunning())
    {
        _goalSyncActive = false;
        return;
    }

    if (_goalYStopScheduled || !_yStepper->isRunning())
    {
        return;
    }

    const float xTime = _xStepper->timeToTargetSeconds();
    const float yTime = _yStepper->timeToTargetSeconds();

    // Y finishes before (or with) X naturally; no synchronization needed.
    if (yTime <= xTime)
    {
        return;
    }

    // Y would keep moving after X reaches the goal wall. Wait until stopping Y
    // now would finish around the same time as X, then brake Y to rest at the
    // correct place instead of letting it run on or retargeting it abruptly.
    const float yStopTime = _yStepper->timeToStopSeconds();
    if (xTime <= yStopTime)
    {
        _yStepper->stop();
        _goalYStopScheduled = true;
    }
}

void Ball::run()
{
    this->_xStepper->run();
    this->_yStepper->run();
}

bool Ball::isRunning()
{
    return this->_xStepper->isRunning() || this->_yStepper->isRunning();
}

long Ball::getX()
{
    return this->_xStepper->currentPosition();
}

long Ball::getY()
{
    return this->_yStepper->currentPosition();
}

long Ball::stepsToStopX()
{
    return this->_xStepper->stepsToStop();
}

void Ball::printInfo()
{
    Serial.print("x.targetPosition:");
    Serial.println(this->_xStepper->targetPosition());
    Serial.print("x.speed:");
    Serial.println(this->_xStepper->speed());
    Serial.print("y.targetPosition:");
    Serial.println(this->_yStepper->targetPosition());
    Serial.print("y.speed:");
    Serial.println(this->_yStepper->speed());
    Serial.print("isRunning:");
    Serial.println(this->isRunning());
}

Ball::~Ball()
{
    delete this->_xStepper;
    delete this->_yStepper;
}

void Ball::increaseSpeed()
{
    const PongConfig &cfg = this->configuration();

    if (!cfg.speedScaling)
    {
        return;
    }

    // Advance the 4-bit hit counter, stopping at speedCounterMax
    // so the top speed level cannot be exceeded.
    if (_speedCounter < cfg.speedCounterMax)
    {
        _speedCounter++;
    }

    this->_maxSpeed = cfg.speedForCounter(_speedCounter);
}

void Ball::resetGameSpeed()
{
    const PongConfig &cfg = this->configuration();
    _speedCounter = 0;
    this->_maxSpeed = cfg.speedScaling ? cfg.startSpeed() : cfg.topSpeed();
}
