#pragma once

#include <PongConfig.hpp>
#include <PongStepper.hpp>
#include <Point.hpp>
#include <Switch.hpp>

class Ball
{
public:
    Point limits;

    void init(size_t stepX, size_t dirX, size_t stepY, size_t dirY,
              const PongConfig *config = nullptr);

    const PongConfig &configuration() const
    {
        return _config != nullptr ? *_config : defaultPongConfig();
    }

    /// @brief Re-apply limits, acceleration and speed settings after a runtime
    /// configuration change.
    void applyConfiguration();

    /// @brief Sets the target position
    /// @param x
    /// @param y
    void setposition(int x, int y);

    /// @brief Overrides the current position tracked by the stepper
    /// @param x
    /// @param y
    void setCurrentPosition(int x, int y);

    /// @brief Starts the stopping process
    /// @attention Doesnt stop the stepper immediatelly
    void stop();

    /// @brief Homes both axes. Returns false on timeout or bad setup.
    bool calibrate();

    /// @brief Gets the current cartesian position of the ball from corexy/hbot positioning
    /// @return Point which contains an X and an Y integer
    Point getPosition();

    long getCenterRelativePosition();

    /// @brief Sets the ball ball position to the playfield center
    void center();

    /// @brief Center the ball on the playfield and waits until the ball is positioned
    void runCenter();

    /// @brief Checks if the ball has any distance to make
    /// @return return true or false
    bool needsToMove();

    /// @brief angle the ball used last time
    uint16_t lastAngle = 0;

    /// @brief Bounces onn the limits
    void bounce();

    /// @brief Shoots a ball in an angle and sets its position to the limits
    /// @param degrees defines the angle of shooting
    void shootDeg(uint16_t degrees, bool isBounce);

    /// @brief Shoots a ball in an angle and sets its position to the limits
    /// @param radians defines the angle of shooting
    void shootAngle(float radians, bool isBounce);

    /// @brief Calculates the mirrored angle (Example: 30 -> 150, 210 -> 330)
    /// @param angle in degrees
    /// @return returns the mirrored value
    uint16_t inverseAngle(int16_t angle);

    void resetSpeeds();

    void run();

    bool isRunning();

    long getX();
    long getY();
    long stepsToStopX();

    void printInfo();

    PongStepper *subscriber(){
        return this->_yStepper;
    }

    ~Ball();

    PongStepper *_xStepper = NULL;
    PongStepper *_yStepper = NULL;
    Switch *limitSwitchX = NULL;
    Switch *limitSwitchY = NULL;

    void increaseSpeed();
    void resetGameSpeed();

    /// @brief Start synchronizing the Y axis end with the X goal wall.
    void beginGoalSync();

    /// @brief Call while the ball moves to a goal to keep both axes synced.
    void updateGoalSync();
private:
    const PongConfig *_config = nullptr;
    int _maxSpeed = 0;
    // 4-bit hit counter for the speed ramp; stops at speedCounterMax.
    uint8_t _speedCounter = 0;
    bool _goalSyncActive = false;
    bool _goalYStopScheduled = false;
};