#include <Configuration.hpp>
#include <Homing.hpp>
#include <TrigTables.hpp>

#include "Ball.hpp"

int mapAngleToSpeedX(int angle, int spped = MAX_SPEED)
{
    return static_cast<int>((abs(fastSin(angle))) * spped);
}

int mapAngleToSpeedY(int angle, int spped = MAX_SPEED)
{
    return static_cast<int>((abs(fastCos(angle))) * spped);
}

// Atari-style 4-bit hit counter decoding: 0-3, 4-7, 8-11 and 12+ select the
// four speed levels.
static uint16_t speedForCounter(uint8_t counter)
{
    uint8_t level = counter / 4;

    if (level >= SPEED_LEVEL_COUNT)
    {
        level = SPEED_LEVEL_COUNT - 1;
    }

    return SPEED_LEVELS[level];
}

void Ball::init(size_t stepX, size_t dirX, size_t stepY, size_t dirY)
{
    // pinMode(stepX, OUTPUT);
    pinMode(dirX, OUTPUT);
    // pinMode(stepY, OUTPUT);
    pinMode(dirY, OUTPUT);

    this->_xStepper = new PongStepper(stepX, dirX);
    this->_yStepper = new PongStepper(stepY, dirY);

    this->_xStepper->setMaxSpeed(MAX_SPEED);
    this->_yStepper->setMaxSpeed(MAX_SPEED);
    this->_xStepper->setAcceleration(BALL_ACCELERATION);
    this->_yStepper->setAcceleration(BALL_ACCELERATION);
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
    return this->_yStepper->currentPosition() - (GAMEPLAY_AREA_Y >> 1);
}

bool Ball::calibrate()
{
    if (this->_xStepper == NULL || this->_yStepper == NULL ||
        this->limitSwitchX == NULL || this->limitSwitchY == NULL)
    {
        return false;
    }

    Homing::Axis yAxis = {this->_yStepper, this->limitSwitchY};
    if (!Homing::homeAxes(&yAxis, 1))
    {
        this->_xStepper->setSpeed(0);
        this->_yStepper->setSpeed(0);
        return false;
    }

    Homing::Axis xAxis = {this->_xStepper, this->limitSwitchX};
    if (!Homing::homeAxes(&xAxis, 1))
    {
        this->_xStepper->setSpeed(0);
        this->_yStepper->setSpeed(0);
        return false;
    }

    // Home positions are shared with the Wokwi display chip through
    // PongGeometry.h.
    this->_xStepper->setCurrentPosition(PONG_BALL_X_HOME_POS);
    this->_yStepper->setCurrentPosition(PONG_BALL_Y_HOME_POS);
    return true;
}

void Ball::runCenter()
{
    this->center();
}

void Ball::center()
{
    this->setposition(GAMEPLAY_AREA_X >> 1, GAMEPLAY_AREA_Y >> 1);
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
        bool atFarWall = this->getY() >= GAMEPLAY_AREA_Y;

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

    Point ballPos = this->getPosition();

    // if(this->lastAngle == 90){
    //     this->_xStepper->setMaxSpeed(mapAngleToSpeedX(this->lastAngle));
    //     this->_xStepper->moveTo(ballPos.x == GAMEPLAY_AREA_X ? 0 : GAMEPLAY_AREA_X);

    //     return;
    // }

    if ((ballPos.y == GAMEPLAY_AREA_Y &&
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

    double a = horizontalModifier ? GAMEPLAY_AREA_Y - ballPos.y : ballPos.y;
    double o = verticalModifier ? GAMEPLAY_AREA_X - ballPos.x : ballPos.x;

    double ty = a / dy;
    double tx = o / dx;

    double t = min(abs(ty), abs(tx));

    // int newX = constrain(ballPos.x + round(dx * t), 0, GAMEPLAY_AREA_X);
    int newY = constrain(ballPos.y + round(dy * t), 0, GAMEPLAY_AREA_Y);

    this->_xStepper->setMaxSpeed(mapAngleToSpeedX(this->lastAngle,this->_maxSpeed));
    this->_yStepper->setMaxSpeed(mapAngleToSpeedY(this->lastAngle,this->_maxSpeed));

    if (!isBounce)
    {
        this->_xStepper->moveTo(verticalModifier ? GAMEPLAY_AREA_X : 0);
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
    // slow START_SPEED after resetGameSpeed() has reset a goal.
    this->_xStepper->setMaxSpeed(this->_maxSpeed);
    this->_yStepper->setMaxSpeed(this->_maxSpeed);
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
    if (!SPEED_SCALING)
    {
        return;
    }

    // Advance the Atari-style 4-bit hit counter, stopping at 12 so the top
    // speed level cannot be exceeded.
    if (_speedCounter < SPEED_COUNTER_MAX)
    {
        _speedCounter++;
    }

    this->_maxSpeed = speedForCounter(_speedCounter);
}

void Ball::resetGameSpeed()
{
    _speedCounter = 0;
    this->_maxSpeed = SPEED_SCALING ? START_SPEED : MAX_SPEED;
}
