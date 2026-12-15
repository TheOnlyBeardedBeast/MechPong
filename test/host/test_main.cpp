#include <Arduino.h>
#include <hardware/irq.h>
#include <Ball.hpp>
#include <Configuration.hpp>
#include <Homing.hpp>
#include <MotionPredict.hpp>
#include <Paddle.hpp>
#include <PongAi.hpp>
#include <PongConfig.hpp>
#include <PongContext.hpp>
#include <PongPlayer.hpp>
#include <PulseTracker.hpp>
#include <StepperBase.hpp>
#include <StepperEnable.hpp>
#include <Switch.hpp>

#include <cmath>
#include <cstdio>

namespace
{
int g_failures = 0;
int g_checks = 0;

void check(bool condition, const char *expression, const char *file, int line)
{
    g_checks++;
    if (!condition)
    {
        g_failures++;
        std::printf("FAIL %s:%d: %s\n", file, line, expression);
    }
}

void checkNear(double actual, double expected, double tolerance,
               const char *expression, const char *file, int line)
{
    check(std::fabs(actual - expected) <= tolerance, expression, file, line);
    if (std::fabs(actual - expected) > tolerance)
    {
        std::printf("     actual=%.6f expected=%.6f tolerance=%.6f\n",
                    actual, expected, tolerance);
    }
}

#define EXPECT(condition) check((condition), #condition, __FILE__, __LINE__)
#define EXPECT_NEAR(actual, expected, tolerance) \
    checkNear((actual), (expected), (tolerance), #actual, __FILE__, __LINE__)

struct PaddleFixture
{
    Paddle p0;
    Paddle p1;

    explicit PaddleFixture(const PongConfig *config = nullptr)
    {
        Paddle::initialize();
        p0.initializeStepper(4, 5, config);
        p1.initializeStepper(10, 11, config);
        Paddle::instances[0] = &p0;
        Paddle::instances[1] = &p1;
        Paddle::attached = false;
        Paddle::encoderEnabled[0] = true;
        Paddle::encoderEnabled[1] = true;
        host_reset_time();
    }

    ~PaddleFixture()
    {
        Paddle::attached = false;
        Paddle::instances[0] = nullptr;
        Paddle::instances[1] = nullptr;
        Paddle::encoderEnabled[0] = true;
        Paddle::encoderEnabled[1] = true;
    }
};

void setAxis(StepperBase &stepper, long current, long target,
             float speed, float maxSpeed, float acceleration)
{
    stepper.setCurrentPosition(current);
    stepper.setAcceleration(acceleration);
    stepper.setMaxSpeed(maxSpeed);
    stepper.moveTo(target);
    stepper.setSpeed(speed);
}

void testSpeedRamp()
{
    host_reset_time();

    PongConfig config;
    Ball ball;
    ball.init(18, 19, 21, 20, &config);

    ball.resetSpeeds();
    EXPECT_NEAR(ball._xStepper->maxSpeed(), (float)config.startSpeed(), 0.01);
    EXPECT_NEAR(ball._yStepper->maxSpeed(), (float)config.startSpeed(), 0.01);

    if (config.speedScaling)
    {
        for (int hit = 1; hit <= 16; hit++)
        {
            ball.increaseSpeed();
            ball.resetSpeeds();

            int level = hit / 4;
            if (level >= (int)PongConfig::SPEED_LEVEL_COUNT)
            {
                level = (int)PongConfig::SPEED_LEVEL_COUNT - 1;
            }

            const float expected = (float)config.speedLevel(level);
            EXPECT_NEAR(ball._xStepper->maxSpeed(), expected, 0.01);
            EXPECT_NEAR(ball._yStepper->maxSpeed(), expected, 0.01);
        }
    }

    ball.resetGameSpeed();
    ball.resetSpeeds();

    const float expectedAfterReset =
        config.speedScaling ? (float)config.startSpeed() : (float)config.topSpeed();
    EXPECT_NEAR(ball._xStepper->maxSpeed(), expectedAfterReset, 0.01);
    EXPECT_NEAR(ball._yStepper->maxSpeed(), expectedAfterReset, 0.01);
}

void testAdvanceAxis()
{
    MotionPredict::AxisMove move = {0.0f, 0.0f, 1000.0f, 2000.0f, 1000};

    float used = MotionPredict::advanceAxis(move, 0.1f);
    EXPECT_NEAR(used, 0.1f, 0.002f);
    EXPECT_NEAR(move.vel, 200.0f, 1.0f);
    EXPECT_NEAR(move.pos, 10.0f, 0.3f);

    bool done = false;
    MotionPredict::advanceAxis(move, 5.0f, &done);
    EXPECT(done);
    EXPECT_NEAR(move.pos, 1000.0f, 0.01f);
    EXPECT_NEAR(move.vel, 0.0f, 0.01f);

    // Cruise speed is respected.
    MotionPredict::AxisMove fast = {0.0f, 0.0f, 1000.0f, 2000.0f, 100000};
    MotionPredict::advanceAxis(fast, 1.0f);
    EXPECT_NEAR(fast.vel, 1000.0f, 0.01f);
    EXPECT_NEAR(fast.pos, 750.0f, 5.0f);

    // A short move accelerates and decelerates to the exact target.
    MotionPredict::AxisMove shortMove = {0.0f, 0.0f, 1000.0f, 2000.0f, 100};
    done = false;
    MotionPredict::advanceAxis(shortMove, 1.0f, &done);
    EXPECT(done);
    EXPECT_NEAR(shortMove.pos, 100.0f, 0.01f);
    EXPECT_NEAR(shortMove.vel, 0.0f, 0.01f);
}

void testPredictPaddleY()
{
    host_reset_time();
    PongConfig config;
    Paddle paddle;
    paddle.initializeStepper(4, 5, &config);

    setAxis(*paddle._stepper, 0, 100, 0.0f, 1000.0f,
            (float)config.paddleAcceleration);

    EXPECT_NEAR(MotionPredict::predictPaddleY(&paddle, 0.0f, config), 0.0f, 0.01f);
    EXPECT_NEAR(MotionPredict::predictPaddleY(&paddle, 0.2f, config), 100.0f, 0.2f);
}

void testPredictBallYWallBounce()
{
    host_reset_time();
    PongConfig config;
    Ball ball;
    ball.init(18, 19, 21, 20, &config);

    setAxis(*ball._yStepper, 2100, config.gameplayAreaY, 500.0f, 500.0f,
            (float)config.ballAcceleration);

    EXPECT_NEAR(MotionPredict::predictBallY(&ball, 0.1f, config), 2150.0f, 2.0f);

    // The Y stepper reaches the wall in 0.2 s, then restarts from rest toward
    // the other side. In the remaining 0.1 s it covers ~46.9 steps.
    const float afterBounce = MotionPredict::predictBallY(&ball, 0.3f, config);
    EXPECT_NEAR(afterBounce, config.gameplayAreaY - 46.875f, 3.0f);
    EXPECT(afterBounce < (float)config.gameplayAreaY);
}

void testPredictBallYAtContact()
{
    host_reset_time();
    PongConfig config;
    Ball ball;
    ball.init(18, 19, 21, 20, &config);

    const long contactX = config.ballShootOffset();

    // Ball moving left toward the contact line.
    setAxis(*ball._xStepper, 1000, 0, -1000.0f, 1000.0f,
            (float)config.ballAcceleration);
    setAxis(*ball._yStepper, 500, 500, 0.0f, 1000.0f,
            (float)config.ballAcceleration);

    float predictedY = -1.0f;
    EXPECT(MotionPredict::predictBallYAtContact(&ball, contactX,
                                                &predictedY, config));
    EXPECT_NEAR(predictedY, 500.0f, 0.1f);

    // Stationary ball has no approach direction.
    setAxis(*ball._xStepper, 1000, 1000, 0.0f, 1000.0f,
            (float)config.ballAcceleration);
    EXPECT(!MotionPredict::predictBallYAtContact(&ball, contactX,
                                                 &predictedY, config));

    // Moving away from the contact line is rejected.
    setAxis(*ball._xStepper, 500, 0, 1000.0f, 1000.0f,
            (float)config.ballAcceleration);
    EXPECT(!MotionPredict::predictBallYAtContact(&ball, contactX,
                                                 &predictedY, config));

    // Target ending before the contact line is rejected.
    setAxis(*ball._xStepper, 1000, 500, -1000.0f, 1000.0f,
            (float)config.ballAcceleration);
    EXPECT(!MotionPredict::predictBallYAtContact(&ball, contactX,
                                                 &predictedY, config));

    // Long approach with a wall bounce in Y.
    setAxis(*ball._xStepper, 2100, 0, -1000.0f, 1000.0f,
            (float)config.ballAcceleration);
    setAxis(*ball._yStepper, 1800, config.gameplayAreaY, 500.0f, 500.0f,
            (float)config.ballAcceleration);

    predictedY = -1.0f;
    EXPECT(MotionPredict::predictBallYAtContact(&ball, contactX,
                                                &predictedY, config));
    EXPECT_NEAR(predictedY, 1606.875f, 5.0f);
    EXPECT(predictedY < (float)config.gameplayAreaY);
}

void testCollisionMath()
{
    host_reset_time();
    PongConfig config;
    PaddleFixture rig(&config);
    Ball ball;
    ball.init(18, 19, 21, 20, &config);

    const long paddleCenter = config.paddleCenter();
    const long paddleHalf = config.paddleWidthHalf();
    const long ballHalf = config.ballWidthHalf();
    const long areaY = config.gameplayAreaY;

    setAxis(*rig.p0._stepper, paddleCenter, paddleCenter, 0.0f,
            (float)config.paddleMaxSpeed(), (float)config.paddleAcceleration);

    // X speed gives tHit = |vx| / ballAcceleration = 0.025 s.
    auto aimBall = [&](long ballY, float xSpeed)
    {
        setAxis(*ball._xStepper, 1000, 0, xSpeed, 100000.0f,
                (float)config.ballAcceleration);
        setAxis(*ball._yStepper, ballY, ballY, 0.0f, 1000.0f,
                (float)config.ballAcceleration);
    };

    aimBall(areaY / 2, -1000.0f);
    EXPECT_NEAR(rig.p0.tryShoot(&ball), 90, 0.01);

    aimBall(areaY / 2 + paddleHalf, -1000.0f);
    EXPECT_NEAR(rig.p0.tryShoot(&ball), MAX_ANGLE, 0.01);

    aimBall(areaY / 2 - paddleHalf, -1000.0f);
    EXPECT_NEAR(rig.p0.tryShoot(&ball), MIN_ANGLE, 0.01);

    // Just inside the hit zone is clamped to the extreme paddle angle.
    aimBall(areaY / 2 + paddleHalf + ballHalf, -1000.0f);
    EXPECT_NEAR(rig.p0.tryShoot(&ball), MAX_ANGLE, 0.01);

    // Outside the hit zone misses.
    aimBall(areaY / 2 + paddleHalf + ballHalf + 1, -1000.0f);
    EXPECT_NEAR(rig.p0.tryShoot(&ball), 0, 0.01);

    // A stationary X axis cannot reach a contact time.
    aimBall(areaY / 2, 0.0f);
    EXPECT_NEAR(rig.p0.tryShoot(&ball), 0, 0.01);

    // Moving paddle changes the predicted relative hit position. With the
    // paddle stationary at center, the same ball hits at 90. Moving the paddle
    // up makes the ball relatively lower and moves the angle below 90.
    setAxis(*rig.p0._stepper, paddleCenter, paddleCenter + 1000, 1000.0f,
            (float)config.paddleMaxSpeed(), (float)config.paddleAcceleration);
    aimBall(areaY / 2, -1000.0f);
    byte movingUp = rig.p0.tryShoot(&ball);
    EXPECT(movingUp > 0 && movingUp < 90);

    setAxis(*rig.p0._stepper, paddleCenter, paddleCenter - 1000, -1000.0f,
            (float)config.paddleMaxSpeed(), (float)config.paddleAcceleration);
    aimBall(areaY / 2, -1000.0f);
    byte movingDown = rig.p0.tryShoot(&ball);
    EXPECT(movingDown > 90 && movingDown <= MAX_ANGLE);
}

uint8_t testAiSkill(const PongConfig &config)
{
    return config.aiSkill > 100 ? 100 : config.aiSkill;
}

long expectedAiTarget(const PongConfig &config, float predictedY,
                      uint32_t nowMs)
{
    const uint32_t skill = (uint32_t)testAiSkill(config);
    const long hitZone = (long)(config.paddleWidthHalf() +
                                config.ballWidthHalf());
    const long maxError = ((long)(100 - skill) * hitZone) / 100;

    const uint32_t phase = nowMs % 4000u;
    const int32_t triangle = (phase < 2000u)
                                 ? (int32_t)phase - 1000
                                 : 3000 - (int32_t)phase;
    const int32_t offset = (triangle * maxError) / 1000;

    long target = (long)lroundf(predictedY) - (long)config.ballWidth - offset;
    target = constrain(target, 0L, (long)config.paddleLimit);
    return target;
}

void testAiTracker()
{
    host_reset_time();
    PongConfig config;
    PaddleFixture rig(&config);
    Ball ball;
    ball.init(18, 19, 21, 20, &config);

    PongContext ctx;
    ctx.ball = &ball;
    ctx.config = &config;
    ctx.setAiOpponent(Player::Player1); // AI controls side 1 (left contact line)
    EXPECT(ctx.hasAi());
    EXPECT(ctx.isAiControlled(1));
    EXPECT(!ctx.isAiControlled(0));

    Paddle::attached = true;
    rig.p0.futureTarget = 777;
    rig.p1.futureTarget = 0;

    const long paddleCenter = config.paddleCenter();

    // Ball approaches the left contact line at X = ballShootOffset.
    setAxis(*ball._xStepper, 1000, 0, -1000.0f, 1000.0f,
            (float)config.ballAcceleration);
    setAxis(*ball._yStepper, 600, 600, 0.0f, 1000.0f,
            (float)config.ballAcceleration);

    host_set_millis(0);
    ctx.ai.reset();
    ctx.ai.update(ctx, GameState::MATCH_RUN);

    EXPECT_NEAR((long)rig.p1.futureTarget,
                expectedAiTarget(config, 600.0f, 0), 1.0);
    EXPECT((long)rig.p0.futureTarget == 777);

    // When the ball moves away, the AI recenters.
    setAxis(*ball._xStepper, 1000, config.gameplayAreaX, 1000.0f, 1000.0f,
            (float)config.ballAcceleration);
    host_set_millis(100);
    ctx.ai.reset();
    ctx.ai.update(ctx, GameState::MATCH_RUN);
    EXPECT((long)rig.p1.futureTarget == paddleCenter);

    // During serve, center regardless of ball motion.
    rig.p1.futureTarget = 123;
    host_set_millis(200);
    ctx.ai.reset();
    ctx.ai.update(ctx, GameState::MATCH_SERVE);
    EXPECT((long)rig.p1.futureTarget == paddleCenter);

    // Inactive states do not touch the target.
    rig.p1.futureTarget = 321;
    host_set_millis(300);
    ctx.ai.reset();
    ctx.ai.update(ctx, GameState::STAND_BY);
    EXPECT((long)rig.p1.futureTarget == 321);

    // AI controls player 1's (right side) paddle when the human is player 2.
    ctx.setAiOpponent(Player::Player2);
    EXPECT(ctx.isAiControlled(0));
    EXPECT(!ctx.isAiControlled(1));
    rig.p0.futureTarget = 0;
    rig.p1.futureTarget = 888;

    setAxis(*ball._xStepper, 1500, config.gameplayAreaX, 1000.0f, 1000.0f,
            (float)config.ballAcceleration);
    setAxis(*ball._yStepper, 800, 800, 0.0f, 1000.0f,
            (float)config.ballAcceleration);

    host_set_millis(0);
    ctx.ai.reset();
    ctx.ai.update(ctx, GameState::MATCH_RUN);
    EXPECT_NEAR((long)rig.p0.futureTarget,
                expectedAiTarget(config, 800.0f, 0), 1.0);
    EXPECT((long)rig.p1.futureTarget == 888);

    ctx.setTwoPlayer();
    EXPECT(!ctx.hasAi());
}

void testAiUpdateThrottle()
{
    host_reset_time();
    PongConfig config;
    PaddleFixture rig(&config);
    Ball ball;
    ball.init(18, 19, 21, 20, &config);

    PongContext ctx;
    ctx.ball = &ball;
    ctx.config = &config;
    ctx.setAiOpponent(Player::Player1);
    Paddle::attached = true;

    setAxis(*ball._xStepper, 1000, 0, -1000.0f, 1000.0f,
            (float)config.ballAcceleration);
    setAxis(*ball._yStepper, 600, 600, 0.0f, 1000.0f,
            (float)config.ballAcceleration);

    const uint32_t skill = (uint32_t)testAiSkill(config);
    const uint32_t interval = 5u + ((100u - skill) * 40u) / 100u;
    if (interval <= 1u)
    {
        return;
    }

    host_set_millis(0);
    ctx.ai.reset();
    ctx.ai.update(ctx, GameState::MATCH_RUN);

    rig.p1.futureTarget = 555;
    host_set_millis(interval - 1u);
    ctx.ai.update(ctx, GameState::MATCH_RUN);
    EXPECT((long)rig.p1.futureTarget == 555);

    host_set_millis(interval);
    ctx.ai.update(ctx, GameState::MATCH_RUN);
    EXPECT((long)rig.p1.futureTarget ==
           expectedAiTarget(config, 600.0f, interval));

    ctx.setTwoPlayer();
}

void testPositionLimits()
{
    host_reset_time();
    PaddleFixture rig;

    StepperBase &stepper = *rig.p0._stepper;
    stepper.setPositionLimits(100, 500);

    stepper.moveTo(50);
    EXPECT(stepper.targetPosition() == 100);

    stepper.moveTo(700);
    EXPECT(stepper.targetPosition() == 500);

    stepper.moveTo(300);
    EXPECT(stepper.targetPosition() == 300);

    stepper.setPositionLimits(800, 200);
    stepper.moveTo(1000);
    EXPECT(stepper.targetPosition() == 800);
}

void testCalibrationTimeout()
{
    host_reset_time();
    PongConfig config;
    PaddleFixture rig(&config);
    rig.p0.limitSwitch = new Switch(3);
    rig.p1.limitSwitch = new Switch(12);

    // The mock digitalRead() always returns HIGH, so the limit switches never
    // trigger. Both homing loops must time out instead of hanging forever.
    EXPECT(!Paddle::calibrate());
    EXPECT(!Paddle::calibrated);
    EXPECT(host_time_us >=
           (uint32_t)config.calibrationTimeoutMs * 1000u);

    host_reset_time();
    Ball ball;
    ball.init(18, 19, 21, 20, &config);
    ball.limitSwitchX = new Switch(26);
    ball.limitSwitchY = new Switch(22);

    EXPECT(!ball.calibrate());
    EXPECT(host_time_us >=
           (uint32_t)config.calibrationTimeoutMs * 1000u);

    delete ball.limitSwitchX;
    delete ball.limitSwitchY;
    ball.limitSwitchX = nullptr;
    ball.limitSwitchY = nullptr;
}

void testPongPlayerButtons()
{
    host_reset_time();
    Paddle paddle;
    Switch rightButton(2);
    Switch leftButton(2);
    PongPlayer player(&paddle, &rightButton, &leftButton);

    EXPECT(player.paddle == &paddle);
    EXPECT(player.shootButtonR == &rightButton);
    EXPECT(player.shootButtonL == &leftButton);
}

void triggerPioStepIrq(uint8_t slot = 0)
{
    host_pio0.irq = 1u << slot;
    if (host_pio_irq_handler != nullptr)
    {
        host_pio_irq_handler();
    }
}

uint32_t lastPioStepInterval()
{
    // Command word: bit 0 direction, bits 31:1 delay after FIXED_OVERHEAD_US.
    return (host_pio_last_command >> 1) + 17u;
}

void testStepIntervalTable()
{
    host_reset_time();

    PongStepper stepper(18, 19);
    stepper.initStepPio(pio0, 0, 0);
    StepperBase::enablePioIrq();
    stepper.setCurrentPosition(0);
    stepper.setMaxSpeed(3434);
    stepper.setAcceleration(40000);

    // The first eight acceleration intervals must follow the precomputed
    // profile (same recurrence as before the lookup table).
    const float initialC0 =
        (float)(0.676 * sqrt(2.0 / 40000.0) * 1000000.0);
    float reference = initialC0;

    host_pio_command_count = 0;
    stepper.moveTo(16);
    EXPECT(host_pio_command_count == 1);
    EXPECT(lastPioStepInterval() == (uint32_t)reference);

    for (uint8_t step = 1; step < 8; step++)
    {
        reference = reference -
                    ((2.0f * reference) / ((4.0f * step) + 1.0f));
        triggerPioStepIrq();
        EXPECT(host_pio_command_count == (uint32_t)(step + 1));
        EXPECT(lastPioStepInterval() == (uint32_t)reference);
    }

    // Finish the move so deceleration is exercised as well.
    for (uint8_t step = 8; step < 16; step++)
    {
        triggerPioStepIrq();
    }
    EXPECT(stepper.isRunning());
    EXPECT(host_pio_command_count == 16);

    triggerPioStepIrq();
    EXPECT(!stepper.isRunning());
    EXPECT(host_pio_command_count == 16);

    // A long move clamps at the configured maximum speed interval.
    stepper.setCurrentPosition(0);
    host_pio_command_count = 0;
    stepper.moveTo(100000);
    for (uint16_t i = 0; i < 200; i++)
    {
        triggerPioStepIrq();
    }
    EXPECT(host_pio_command_count > 190);
    EXPECT(lastPioStepInterval() == (uint32_t)(1000000.0f / 3434.0f));

    // Changing acceleration rebuilds the table with the new profile.
    stepper.setAcceleration(160000);
    stepper.setCurrentPosition(0);
    host_pio_command_count = 0;
    stepper.moveTo(4);
    const float fasterC0 =
        (float)(0.676 * sqrt(2.0 / 160000.0) * 1000000.0);
    EXPECT(lastPioStepInterval() == (uint32_t)fasterC0);
    EXPECT(lastPioStepInterval() < (uint32_t)initialC0);
}

void testPulseTrackerAverage()
{
    PulseTracker tracker;

    // The moving average is in microseconds and must not truncate values
    // above 65535 us; the encoder filter rejects averages over 80000 us.
    uint32_t average = 0;
    for (int i = 0; i < 16; i++)
    {
        average = tracker.addPulse(100000);
    }

    EXPECT(average == 100000);
}

struct SimHomeSwitch
{
    StepperBase *stepper;
    int pin;
    long triggerPosition;
    long releasePosition;
    bool pressed;
    int pressCount;
};

SimHomeSwitch *g_simHomeSwitches = nullptr;
int g_simHomeSwitchCount = 0;

int simulatedHomeRead(int pin)
{
    for (int i = 0; i < g_simHomeSwitchCount; i++)
    {
        SimHomeSwitch &sim = g_simHomeSwitches[i];
        if (sim.pin != pin || sim.stepper == nullptr)
        {
            continue;
        }

        const long position = sim.stepper->currentPosition();
        if (!sim.pressed && position <= sim.triggerPosition)
        {
            sim.pressed = true;
            sim.pressCount++;
        }
        else if (sim.pressed && position >= sim.releasePosition)
        {
            sim.pressed = false;
        }

        return sim.pressed ? LOW : HIGH;
    }

    return HIGH;
}

void testStepperEnable()
{
    host_reset_time();
    PongConfig config;

    const int enabledLevel = STEPPER_ENABLE_ACTIVE_HIGH ? HIGH : LOW;
    const int disabledLevel = STEPPER_ENABLE_ACTIVE_HIGH ? LOW : HIGH;

    StepperEnable::begin();
    EXPECT(!StepperEnable::isEnabled());
    EXPECT(host_pin_outputs[STEPPER_ENABLE_PIN] == disabledLevel);

    StepperEnable::setEnabled(true, config.stepperEnableSettleMs);
    EXPECT(StepperEnable::isEnabled());
    EXPECT(host_pin_outputs[STEPPER_ENABLE_PIN] == enabledLevel);
    EXPECT(host_time_us >=
           (uint32_t)config.stepperEnableSettleMs * 1000u);

    StepperEnable::setEnabled(false, config.stepperEnableSettleMs);
    EXPECT(!StepperEnable::isEnabled());
    EXPECT(host_pin_outputs[STEPPER_ENABLE_PIN] == disabledLevel);
}

void testMultiPassHoming()
{
    host_reset_time();
    PongConfig config;

    PongStepper stepper1(18, 19);
    PongStepper stepper2(21, 20);
    stepper1.setMaxSpeed(config.topSpeed());
    stepper2.setMaxSpeed(config.topSpeed());
    stepper1.initStepPio(pio0, 0, 0);
    stepper2.initStepPio(pio0, 1, 0);
    stepper1.setCurrentPosition(1000);
    stepper2.setCurrentPosition(800);

    Switch limit1(26);
    Switch limit2(22);

    SimHomeSwitch sims[2] = {
        {&stepper1, 26, 100, 110, false, 0},
        {&stepper2, 22, 80, 90, false, 0},
    };
    g_simHomeSwitches = sims;
    g_simHomeSwitchCount = 2;
    host_digital_read_hook = simulatedHomeRead;

    Homing::Axis axes[2] = {
        {&stepper1, &limit1},
        {&stepper2, &limit2},
    };
    const bool ok = Homing::homeAxes(axes, 2, config);

    host_digital_read_hook = nullptr;
    g_simHomeSwitches = nullptr;
    g_simHomeSwitchCount = 0;

    EXPECT(ok);
    EXPECT(sims[0].pressCount == 3);
    EXPECT(sims[1].pressCount == 3);
    EXPECT(sims[0].pressed);
    EXPECT(sims[1].pressed);
    EXPECT(stepper1.currentPosition() <= sims[0].triggerPosition);
    EXPECT(stepper1.currentPosition() >= sims[0].triggerPosition - 2);
    EXPECT(stepper2.currentPosition() <= sims[1].triggerPosition);
    EXPECT(stepper2.currentPosition() >= sims[1].triggerPosition - 2);
    EXPECT(host_time_us <
           (uint32_t)config.calibrationTimeoutMs * 1000u);
}

void testRuntimeConfiguration()
{
    host_reset_time();
    PongConfig config;

    EXPECT(config.isValid());
    EXPECT(config.topSpeedIndex == 3);
    EXPECT(config.startSpeed() == (uint16_t)(635 * MICRO_STEP));
    EXPECT(config.speedLevel(1) == (uint16_t)(995 * MICRO_STEP));
    EXPECT(config.speedLevel(2) == (uint16_t)(1357 * MICRO_STEP));
    EXPECT(config.topSpeed() == (uint16_t)(1717 * MICRO_STEP));
    EXPECT(config.speedForCounter(12) == config.topSpeed());
    EXPECT(config.paddleMaxSpeed() ==
           (uint16_t)(1400 * MICRO_STEP));
    EXPECT(config.gameplayAreaX == PONG_GAMEPLAY_AREA_X);
    EXPECT(config.ballWidthHalf() == PONG_BALL_WIDTH_HALF);
    EXPECT(config.paddleCenter() == PONG_PADDLE_CENTER);

    // Every reference speed can be selected as the top speed.
    uint16_t previousPaddleMax = 0;
    for (uint8_t i = 0; i < PongConfig::REFERENCE_SPEED_COUNT; i++)
    {
        PongConfig speedConfig;
        speedConfig.topSpeedIndex = i;
        EXPECT(speedConfig.isValid());
        EXPECT(speedConfig.topSpeed() ==
               (uint16_t)(speedConfig.referenceSpeed(i) * MICRO_STEP));
        EXPECT(speedConfig.startSpeed() ==
               (uint16_t)(speedConfig.referenceSpeed(0) * MICRO_STEP));
        EXPECT(speedConfig.speedLevel(0) <= speedConfig.speedLevel(1));
        EXPECT(speedConfig.speedLevel(1) <= speedConfig.speedLevel(2));
        EXPECT(speedConfig.speedLevel(2) <= speedConfig.speedLevel(3));
        EXPECT(speedConfig.speedLevel(3) == speedConfig.topSpeed());
        EXPECT(speedConfig.speedForCounter(speedConfig.speedCounterMax) ==
               speedConfig.topSpeed());
        EXPECT(speedConfig.paddleMaxSpeed() >= previousPaddleMax);
        previousPaddleMax = speedConfig.paddleMaxSpeed();
        if (i == PongConfig::DEFAULT_TOP_SPEED_INDEX)
        {
            EXPECT(speedConfig.paddleMaxSpeed() ==
                   speedConfig.paddleMaxSpeedBase);
        }
    }

    PongConfig fastestConfig;
    fastestConfig.topSpeedIndex = 6;
    EXPECT(fastestConfig.speedLevel(0) == (uint16_t)(635 * MICRO_STEP));
    EXPECT(fastestConfig.speedLevel(1) == (uint16_t)(1357 * MICRO_STEP));
    EXPECT(fastestConfig.speedLevel(2) == (uint16_t)(2078 * MICRO_STEP));
    EXPECT(fastestConfig.speedLevel(3) == (uint16_t)(3175 * MICRO_STEP));
    EXPECT(fastestConfig.paddleMaxSpeed() ==
           (uint16_t)(((uint32_t)(1400 * MICRO_STEP) * 3175u + 1717u / 2u) /
                      1717u));
    EXPECT(fastestConfig.paddleMaxSpeed() >
           PongConfig().paddleMaxSpeed());

    // Inject a custom configuration into the ball and paddle.
    config.gameplayAreaX = 1000;
    config.gameplayAreaY = 800;
    config.ballWidth = 20;
    config.paddleWidth = 100;
    config.paddleLimit = 600;
    config.topSpeedIndex = 2;
    config.ballAcceleration = 10000;
    config.paddleMaxSpeedBase = 500;
    config.paddleAcceleration = 5000;
    EXPECT(config.isValid());
    EXPECT(config.ballOffset() == 30);
    EXPECT(config.ballShootOffset() == 30);
    EXPECT(config.ballXHomePos() == -10);
    EXPECT(config.ballYHomePos() == -5);
    EXPECT(config.paddleHomePos() == -22);

    Ball ball;
    ball.init(18, 19, 21, 20, &config);
    ball.center();
    ball.resetSpeeds();
    EXPECT(ball._xStepper->targetPosition() == 500);
    EXPECT(ball._yStepper->targetPosition() == 400);
    EXPECT_NEAR(ball._xStepper->maxSpeed(), (float)config.startSpeed(), 0.01);
    EXPECT(config.topSpeed() == (uint16_t)(1357 * MICRO_STEP));

    PaddleFixture rig(&config);
    rig.p0.center();
    EXPECT(rig.p0._stepper->targetPosition() == 300);
    const uint16_t paddleMaxBeforeUpdate = config.paddleMaxSpeed();
    EXPECT_NEAR(rig.p0._stepper->maxSpeed(), (float)paddleMaxBeforeUpdate, 0.01);

    // Applying a runtime update refreshes limits and motion settings.
    config.gameplayAreaX = 1200;
    config.gameplayAreaY = 900;
    config.paddleLimit = 800;
    config.topSpeedIndex = 4;
    EXPECT(config.isValid());
    EXPECT(config.topSpeed() == (uint16_t)(2078 * MICRO_STEP));
    EXPECT(config.paddleMaxSpeed() > paddleMaxBeforeUpdate);
    ball.applyConfiguration();
    rig.p0.applyConfiguration();
    EXPECT(ball._xStepper->targetPosition() <= 1200);
    EXPECT_NEAR(rig.p0._stepper->maxSpeed(), (float)config.paddleMaxSpeed(), 0.01);
    rig.p0.center();
    EXPECT(rig.p0._stepper->targetPosition() == 400);

    // Invalid configurations are rejected.
    PongConfig bad = config;
    bad.aiSkill = 101;
    EXPECT(!bad.isValid());

    bad = config;
    bad.gameplayAreaX = 0;
    EXPECT(!bad.isValid());

    bad = config;
    bad.topSpeedIndex = PongConfig::REFERENCE_SPEED_COUNT;
    EXPECT(!bad.isValid());

    bad = config;
    bad.paddleMaxSpeedBase = 0;
    EXPECT(!bad.isValid());

    bad = config;
    bad.calibrationHoldMs = 3000;
    bad.aiHoldMs = 3000;
    EXPECT(!bad.isValid());
}
} // namespace

int main()
{
    testSpeedRamp();
    testAdvanceAxis();
    testPredictPaddleY();
    testPredictBallYWallBounce();
    testPredictBallYAtContact();
    testCollisionMath();
    testAiTracker();
    testAiUpdateThrottle();
    testPositionLimits();
    testCalibrationTimeout();
    testStepperEnable();
    testMultiPassHoming();
    testRuntimeConfiguration();
    testStepIntervalTable();
    testPongPlayerButtons();
    testPulseTrackerAverage();

    if (g_failures == 0)
    {
        std::printf("PASS: %d checks\n", g_checks);
        return 0;
    }

    std::printf("FAILED: %d of %d checks\n", g_failures, g_checks);
    return 1;
}
