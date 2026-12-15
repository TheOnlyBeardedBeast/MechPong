#pragma once

#include <PaddleStepper.hpp>
#include <PaddleSubscriber.hpp>
#include <PongConfig.hpp>
#include <Switch.hpp>
#include <PulseTracker.hpp>

using CallbackFunction = void (*)(int);

class Ball;

class Paddle
{
public:
    // variables
    byte id;
    PaddleStepper *_stepper = NULL;
    Switch *limitSwitch = NULL;

    // constructors
    Paddle();

    // methods
    void initializeEncoder(int A, int B);
    void initializeStepper(int step, int dir,
                           const PongConfig *config = nullptr);
    const PongConfig &configuration() const
    {
        return _config != nullptr ? *_config : defaultPongConfig();
    }
    void applyConfiguration();
    byte tryShoot(Ball *ball);

    void stop();
    void center();
    long getPosition();
    long getCenterRelativePosition();
    bool needsToMove();

    void setMaxSpeed(float speed);
    void setAcceleration(float acceleration);
    long stepsToQuickStop();

    static Paddle *instances[2];
    static volatile bool attached;
    static volatile bool encoderEnabled[2];
    static void initialize();
    static void setEncoderEnabled(int side, bool enabled);
    static void attachPaddles();
    static void detachPaddles();
    static void isrReadEncoder0();
    static void isrReadEncoder01();
    static void isrReadEncoder10();
    static void isrReadEncoder11();
    /// @brief Home both paddles. Returns false on timeout or bad setup.
    static bool calibrate();
    static bool calibrated;
    static void centerAll();
    static void run();
    static bool isRunning();
    static void update();
    static void quickStop();
    static void resetAcceleration();

    volatile long futureTarget = 0;
private:
    int _pinA;
    int _pinB;
    const PongConfig *_config = nullptr;

    // methods
    int readA();
    int readB();
    void increment();
    void decrement();
    PulseTracker *ptA;
    PulseTracker *ptB;

public:
    void subscribe(PaddleSubscriber *subscriber)
    {
        this->_stepper->subscribe(subscriber);
    }

    void unsubScribe()
    {
        this->_stepper->unsubscribe();
    }

    ~Paddle();
};