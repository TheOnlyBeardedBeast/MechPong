#include <Arduino.h>
#include <hardware/irq.h>
#include <Ball.hpp>
#include <Configuration.hpp>
#include <Homing.hpp>
#include <LightMapping.hpp>
#include <MotionPredict.hpp>
#include <Paddle.hpp>
#include <PongAi.hpp>
#include <PongConfig.hpp>
#include <PongContext.hpp>
#include <PongPlayer.hpp>
#include <PongState.hpp>
#include <PongStates.hpp>
#include <PulseTracker.hpp>
#include <ScoreBoard.hpp>
#include <StepperBase.hpp>
#include <StepperEnable.hpp>
#include <Switch.hpp>
#include <Telemetry.hpp>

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

void expectSerial1Equals(const uint8_t *expected, size_t length);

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
             float speed, float maxSpeed, float acceleration,
             StepperAccelerationProfile profile =
                 StepperAccelerationProfile::Ball)
{
    stepper.setCurrentPosition(current);
    StepperBase::configureIntervalTables(acceleration, acceleration,
                                         acceleration * 4.0f);
    stepper.setAccelerationProfile(profile);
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
            (float)config.paddleAcceleration,
            StepperAccelerationProfile::Paddle);

    EXPECT_NEAR(MotionPredict::predictPaddleY(&paddle, 0.0f, config), 0.0f, 0.01f);
    EXPECT_NEAR(MotionPredict::predictPaddleY(&paddle, 0.2f, config), 100.0f, 0.2f);
}

void testPredictBallYWallBounce()
{
    host_reset_time();
    PongConfig config;
    Ball ball;
    ball.init(18, 19, 21, 20, &config);

    const float axisSpeed = 500.0f;
    const long startY = (long)config.gameplayAreaY - 100;
    setAxis(*ball._yStepper, startY, config.gameplayAreaY,
            axisSpeed, axisSpeed, (float)config.ballAcceleration);

    EXPECT_NEAR(MotionPredict::predictBallY(&ball, 0.1f, config),
                (float)startY + 50.0f, 2.0f);

    // The Y stepper reaches the wall in 0.2 s, then restarts from rest toward
    // the other side. In the remaining 0.1 s it accelerates to axisSpeed and
    // cruises.
    const float accel = (float)config.ballAcceleration;
    const float accelTime = axisSpeed / accel;
    const float remaining = 0.1f;
    const float bounceDistance =
        remaining <= accelTime
            ? 0.5f * accel * remaining * remaining
            : 0.5f * axisSpeed * axisSpeed / accel +
                  (remaining - accelTime) * axisSpeed;
    const float afterBounce = MotionPredict::predictBallY(&ball, 0.3f, config);
    EXPECT_NEAR(afterBounce,
                (float)config.gameplayAreaY - bounceDistance, 3.0f);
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
    const float xSpeed = 1000.0f;
    const float ySpeed = 500.0f;
    const float accel = (float)config.ballAcceleration;
    const long xSpan = 2000;
    const long xStart = contactX + xSpan;
    const long yStart = (long)config.gameplayAreaY - 400;
    setAxis(*ball._xStepper, xStart, 0, -xSpeed, xSpeed, accel);
    setAxis(*ball._yStepper, yStart, config.gameplayAreaY,
            ySpeed, ySpeed, accel);

    // X cruises until its remaining distance is within its braking distance,
    // then brakes for xSpeed / accel seconds while Y continues. Y reaches the
    // wall, then accelerates from rest back towards the other side.
    const float xStopDistance = xSpeed * xSpeed / (2.0f * accel);
    const float contactTime =
        ((float)xSpan - xStopDistance) / xSpeed + xSpeed / accel;
    const float timeToWall = 400.0f / ySpeed;
    float expectedY = (float)config.gameplayAreaY;

    if (contactTime <= timeToWall)
    {
        expectedY = (float)yStart + ySpeed * contactTime;
    }
    else
    {
        const float afterBounce = contactTime - timeToWall;
        const float yAccelTime = ySpeed / accel;
        const float bounceDistance =
            afterBounce <= yAccelTime
                ? 0.5f * accel * afterBounce * afterBounce
                : 0.5f * ySpeed * ySpeed / accel +
                      (afterBounce - yAccelTime) * ySpeed;
        expectedY = (float)config.gameplayAreaY - bounceDistance;
    }

    predictedY = -1.0f;
    EXPECT(MotionPredict::predictBallYAtContact(&ball, contactX,
                                                &predictedY, config));
    EXPECT_NEAR(predictedY, expectedY, 5.0f);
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
            (float)config.paddleMaxSpeed(),
            (float)config.paddleAcceleration,
            StepperAccelerationProfile::Paddle);

    // X speed gives tHit = |vx| / acceleration = 0.025 s.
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
    const float movingBallSpeed = (float)config.startSpeed();
    const long paddleTravel = config.paddleWidthHalf();
    setAxis(*rig.p0._stepper, paddleCenter, paddleCenter + paddleTravel,
            1000.0f, (float)config.paddleMaxSpeed(),
            (float)config.paddleAcceleration,
            StepperAccelerationProfile::Paddle);
    aimBall(areaY / 2, -movingBallSpeed);
    byte movingUp = rig.p0.tryShoot(&ball);
    EXPECT(movingUp > 0 && movingUp < 90);

    setAxis(*rig.p0._stepper, paddleCenter, paddleCenter - paddleTravel,
            -1000.0f, (float)config.paddleMaxSpeed(),
            (float)config.paddleAcceleration,
            StepperAccelerationProfile::Paddle);
    aimBall(areaY / 2, -movingBallSpeed);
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
    const long maxError = ((long)(100 - skill) * hitZone * 5) / 100;

    const uint32_t phase = nowMs % 4000u;
    const int32_t triangle = (phase < 2000u)
                                 ? (int32_t)phase - 1000
                                 : 3000 - (int32_t)phase;
    const int32_t offset = (triangle * maxError) / 1000;

    long target = (long)lroundf(predictedY) - (long)config.ballWidth - offset;
    target = constrain(target, 0L, (long)config.paddleLimit);
    return target;
}

void testAiSkillScaling()
{
    PongConfig config;
    const long hitZone = (long)(config.paddleWidthHalf() +
                                config.ballWidthHalf());
    const float predictedY = 600.0f;
    const long centeredTarget =
        (long)lroundf(predictedY) - (long)config.ballWidth;

    config.aiSkill = 100;
    EXPECT(expectedAiTarget(config, predictedY, 0) == centeredTarget);
    EXPECT(expectedAiTarget(config, predictedY, 2000) == centeredTarget);

    config.aiSkill = 50;
    const long mediumError =
        labs(expectedAiTarget(config, predictedY, 0) - centeredTarget);
    EXPECT(mediumError > hitZone);

    config.aiSkill = 0;
    const long lowError =
        labs(expectedAiTarget(config, predictedY, 0) - centeredTarget);
    EXPECT(lowError > mediumError);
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
    const long ballStartX = config.gameplayAreaX >> 1;
    const float ballSpeed = (float)config.startSpeed();
    setAxis(*ball._xStepper, ballStartX, 0, -ballSpeed, ballSpeed,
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
    setAxis(*ball._xStepper, ballStartX, config.gameplayAreaX,
            ballSpeed, ballSpeed, (float)config.ballAcceleration);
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

    setAxis(*ball._xStepper, ballStartX, config.gameplayAreaX,
            ballSpeed, ballSpeed, (float)config.ballAcceleration);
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

    const long ballStartX = config.gameplayAreaX >> 1;
    const float ballSpeed = (float)config.startSpeed();
    setAxis(*ball._xStepper, ballStartX, 0, -ballSpeed, ballSpeed,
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

void testAiDemoBothSides()
{
    host_reset_time();
    PongConfig config;
    PaddleFixture rig(&config);
    Ball ball;
    ball.init(18, 19, 21, 20, &config);

    PongContext ctx;
    ctx.ball = &ball;
    ctx.config = &config;
    ctx.setAiDemo();

    EXPECT(ctx.hasAi());
    EXPECT(ctx.isAiControlled(0));
    EXPECT(ctx.isAiControlled(1));
    EXPECT(ctx.isAiControlled(Player::Player1));
    EXPECT(ctx.isAiControlled(Player::Player2));
    EXPECT(!Paddle::encoderEnabled[0]);
    EXPECT(!Paddle::encoderEnabled[1]);

    Paddle::attached = true;
    const long paddleCenter = config.paddleCenter();

    // Ball heading left: P2's AI tracks the intercept, P1's AI recenters.
    rig.p0.futureTarget = 0;
    rig.p1.futureTarget = 0;
    const long ballStartX = config.gameplayAreaX >> 1;
    const float ballSpeed = (float)config.startSpeed();
    setAxis(*ball._xStepper, ballStartX, 0, -ballSpeed, ballSpeed,
            (float)config.ballAcceleration);
    setAxis(*ball._yStepper, 600, 600, 0.0f, 1000.0f,
            (float)config.ballAcceleration);

    host_set_millis(0);
    ctx.ai.reset();
    ctx.ai.update(ctx, GameState::MATCH_RUN);

    EXPECT_NEAR((long)rig.p0.futureTarget, paddleCenter, 0.01);
    EXPECT_NEAR((long)rig.p1.futureTarget,
                expectedAiTarget(config, 600.0f, 0), 1.0);

    // Ball heading right: P1's AI tracks the intercept, P2's AI recenters.
    rig.p0.futureTarget = 0;
    rig.p1.futureTarget = 0;
    setAxis(*ball._xStepper, ballStartX, config.gameplayAreaX,
            ballSpeed, ballSpeed, (float)config.ballAcceleration);
    setAxis(*ball._yStepper, 800, 800, 0.0f, 1000.0f,
            (float)config.ballAcceleration);

    host_set_millis(100);
    ctx.ai.reset();
    ctx.ai.update(ctx, GameState::MATCH_RUN);

    EXPECT_NEAR((long)rig.p0.futureTarget,
                expectedAiTarget(config, 800.0f, 100), 1.0);
    EXPECT_NEAR((long)rig.p1.futureTarget, paddleCenter, 0.01);

    // Leaving demo mode restores both encoders.
    ctx.setTwoPlayer();
    EXPECT(!ctx.hasAi());
    EXPECT(!ctx.isAiControlled(0));
    EXPECT(!ctx.isAiControlled(1));
    EXPECT(Paddle::encoderEnabled[0]);
    EXPECT(Paddle::encoderEnabled[1]);
}

uint32_t g_button0ReleaseUs = 0;
uint32_t g_button0ExtraReleaseUs = 0;
uint32_t g_button1ReleaseUs = 0;
uint32_t g_button1ExtraReleaseUs = 0;
bool g_standbyButtonsSimulated = false;

int simulatedStandbyButtons(int pin)
{
    if (!g_standbyButtonsSimulated)
    {
        return HIGH;
    }
    if (pin == 2)
    {
        return host_time_us < g_button0ReleaseUs ? LOW : HIGH;
    }
    if (pin == 8)
    {
        return host_time_us < g_button0ExtraReleaseUs ? LOW : HIGH;
    }
    if (pin == 13)
    {
        return host_time_us < g_button1ReleaseUs ? LOW : HIGH;
    }
    if (pin == 9)
    {
        return host_time_us < g_button1ExtraReleaseUs ? LOW : HIGH;
    }
    return HIGH;
}

void testStandbyDemoGesture()
{
    host_reset_time();
    PongConfig config;
    PaddleFixture rig(&config);
    Ball ball;
    ball.init(18, 19, 21, 20, &config);
    WavTrigger sound;
    Switch button0(2);
    Switch button0Extra(8);
    Switch button1(13);
    Switch button1Extra(9);
    PongPlayer player0(&rig.p0, &button0, &button0Extra);
    PongPlayer player1(&rig.p1, &button1, &button1Extra);

    PongContext ctx;
    ctx.ball = &ball;
    ctx.players[0] = &player0;
    ctx.players[1] = &player1;
    ctx.sound = &sound;
    ctx.config = &config;

    host_digital_read_hook = simulatedStandbyButtons;
    g_standbyButtonsSimulated = true;

    g_button0ReleaseUs = 0;
    g_button0ExtraReleaseUs = 0;
    g_button1ReleaseUs = 0;
    g_button1ExtraReleaseUs = 0;

    // Holding both serve buttons through demoHoldMs enters two-AI demo mode.
    host_reset_time();
    g_button0ReleaseUs =
        (uint32_t)config.demoHoldMs * 1000u + 100000u;
    g_button1ReleaseUs = g_button0ReleaseUs;
    PongState *next = standByState().run(ctx);
    EXPECT(next == &centerState());
    EXPECT(ctx.isAiControlled(0));
    EXPECT(ctx.isAiControlled(1));
    EXPECT(!Paddle::encoderEnabled[0]);
    EXPECT(!Paddle::encoderEnabled[1]);
    EXPECT((uint32_t)(host_time_us - 0u) >=
           (uint32_t)config.demoHoldMs * 1000u);
    EXPECT(host_time_us <
           (uint32_t)(config.demoHoldMs + 1000u) * 1000u);

    // Releasing both before the demo threshold does not start demo mode;
    // the long hold falls through to calibration.
    ctx.setTwoPlayer();
    host_reset_time();
    g_button0ReleaseUs =
        (uint32_t)config.demoHoldMs * 1000u - 100000u;
    g_button1ReleaseUs = g_button0ReleaseUs;
    next = standByState().run(ctx);
    EXPECT(next == &calibrationState());
    EXPECT(!ctx.hasAi());
    EXPECT(Paddle::encoderEnabled[0]);
    EXPECT(Paddle::encoderEnabled[1]);

    // A short press of one serve button still starts a two-player match.
    ctx.setTwoPlayer();
    host_reset_time();
    g_button0ReleaseUs = 100000u;
    g_button1ReleaseUs = 0u;
    next = standByState().run(ctx);
    EXPECT(next == &centerState());
    EXPECT(!ctx.hasAi());
    EXPECT(!ctx.isAiControlled(1));
    EXPECT(!ctx.isAiControlled(0));
    EXPECT(Paddle::encoderEnabled[0]);
    EXPECT(Paddle::encoderEnabled[1]);

    // A short press of either player's extra serve button starts a
    // two-player match.
    for (int extraPlayer = 0; extraPlayer < 2; extraPlayer++)
    {
        ctx.setTwoPlayer();
        host_reset_time();
        g_button0ReleaseUs = 0;
        g_button0ExtraReleaseUs = extraPlayer == 0 ? 100000u : 0;
        g_button1ReleaseUs = 0;
        g_button1ExtraReleaseUs = extraPlayer == 1 ? 100000u : 0;
        next = standByState().run(ctx);
        EXPECT(next == &centerState());
        EXPECT(!ctx.hasAi());
        EXPECT(Paddle::encoderEnabled[0]);
        EXPECT(Paddle::encoderEnabled[1]);
    }

    // Holding one serve button past aiHoldMs still starts a single-AI match.
    ctx.setTwoPlayer();
    host_reset_time();
    g_button0ReleaseUs =
        ((uint32_t)config.aiHoldMs + 500u) * 1000u;
    g_button1ReleaseUs = 0u;
    next = standByState().run(ctx);
    EXPECT(next == &centerState());
    EXPECT(ctx.isAiControlled(1));
    EXPECT(!ctx.isAiControlled(0));
    EXPECT(Paddle::encoderEnabled[0]);
    EXPECT(!Paddle::encoderEnabled[1]);

    // Holding Player 2's extra button past aiHoldMs starts an AI match on
    // Player 1's paddle.
    ctx.setTwoPlayer();
    host_reset_time();
    g_button0ReleaseUs = 0;
    g_button0ExtraReleaseUs = 0;
    g_button1ReleaseUs = 0;
    g_button1ExtraReleaseUs =
        ((uint32_t)config.aiHoldMs + 500u) * 1000u;
    next = standByState().run(ctx);
    EXPECT(next == &centerState());
    EXPECT(ctx.isAiControlled(0));
    EXPECT(!ctx.isAiControlled(1));
    EXPECT(!Paddle::encoderEnabled[0]);
    EXPECT(Paddle::encoderEnabled[1]);

    // Holding one serve button past calibrationHoldMs runs calibration.
    ctx.setTwoPlayer();
    host_reset_time();
    g_button0ReleaseUs =
        ((uint32_t)config.calibrationHoldMs + 500u) * 1000u;
    g_button1ReleaseUs = 0u;
    next = standByState().run(ctx);
    EXPECT(next == &calibrationState());
    EXPECT(!ctx.hasAi());
    EXPECT(Paddle::encoderEnabled[0]);
    EXPECT(Paddle::encoderEnabled[1]);

    // The demo gesture works with a mix of primary and extra buttons.
    ctx.setTwoPlayer();
    host_reset_time();
    g_button0ReleaseUs = 0;
    g_button0ExtraReleaseUs =
        (uint32_t)config.demoHoldMs * 1000u + 100000u;
    g_button1ReleaseUs = g_button0ExtraReleaseUs;
    g_button1ExtraReleaseUs = 0;
    next = standByState().run(ctx);
    EXPECT(next == &centerState());
    EXPECT(ctx.isAiControlled(0));
    EXPECT(ctx.isAiControlled(1));
    EXPECT(!Paddle::encoderEnabled[0]);
    EXPECT(!Paddle::encoderEnabled[1]);

    host_digital_read_hook = nullptr;
    g_standbyButtonsSimulated = false;
}

void testServeWithEitherButton()
{
    host_reset_time();
    PongConfig config;
    PaddleFixture rig(&config);
    Ball ball;
    ball.init(18, 19, 21, 20, &config);
    ball.setCurrentPosition(config.gameplayAreaX >> 1,
                            config.gameplayAreaY >> 1);
    WavTrigger sound;
    Switch button0(2);
    Switch button0Extra(8);
    Switch button1(13);
    Switch button1Extra(9);
    PongPlayer player0(&rig.p0, &button0, &button0Extra);
    PongPlayer player1(&rig.p1, &button1, &button1Extra);

    PongContext ctx;
    ctx.ball = &ball;
    ctx.players[0] = &player0;
    ctx.players[1] = &player1;
    ctx.sound = &sound;
    ctx.config = &config;

    host_digital_read_hook = simulatedStandbyButtons;
    g_standbyButtonsSimulated = true;
    g_button0ReleaseUs = 0;
    g_button0ExtraReleaseUs = 0;
    g_button1ReleaseUs = 0;
    g_button1ExtraReleaseUs = 0;

    // No button pressed: a human shooter waits.
    host_reset_time();
    ctx.shooter = Player::Player1;
    EXPECT(matchServeState().run(ctx) == NULL);

    // Player 1 serves with the extra button after releasing it normally.
    host_reset_time();
    g_button0ExtraReleaseUs = 100000u;
    EXPECT(matchServeState().run(ctx) == &serveProgressState());
    EXPECT((uint32_t)host_time_us >= 100000u);

    // Player 2 serves with the extra button.
    host_reset_time();
    g_button0ExtraReleaseUs = 0;
    g_button1ExtraReleaseUs = 100000u;
    ctx.shooter = Player::Player2;
    EXPECT(matchServeState().run(ctx) == &serveProgressState());

    // The other player's button does not serve for the shooter.
    host_reset_time();
    g_button1ExtraReleaseUs = 0;
    g_button0ReleaseUs = 100000u;
    ctx.shooter = Player::Player2;
    EXPECT(matchServeState().run(ctx) == NULL);

    host_digital_read_hook = nullptr;
    g_standbyButtonsSimulated = false;
}

void testServeFollowSpeed()
{
    host_reset_time();
    PongConfig config;
    PaddleFixture rig(&config);
    Ball ball;
    ball.init(18, 19, 21, 20, &config);
    WavTrigger sound;
    Switch button0(2);
    Switch button0Extra(8);
    Switch button1(13);
    Switch button1Extra(9);
    PongPlayer player0(&rig.p0, &button0, &button0Extra);
    PongPlayer player1(&rig.p1, &button1, &button1Extra);

    PongContext ctx;
    ctx.ball = &ball;
    ctx.players[0] = &player0;
    ctx.players[1] = &player1;
    ctx.sound = &sound;
    ctx.config = &config;
    ctx.shooter = Player::Player1;

    rig.p0._stepper->setCurrentPosition(config.paddleCenter());
    rig.p1._stepper->setCurrentPosition(config.paddleCenter());

    // Move the ball to its serve position in front of Player 1's paddle.
    PongState *init = &matchInitState();
    init->enter(ctx);
    ball._xStepper->setCurrentPosition(ball._xStepper->targetPosition());
    ball._yStepper->setCurrentPosition(ball._yStepper->targetPosition());
    EXPECT(init->run(ctx) == &matchServeState());
    EXPECT(Paddle::attached);
    EXPECT(rig.p0._stepper->maxSpeed() > (float)config.startSpeed());
    EXPECT_NEAR(ball._xStepper->maxSpeed(), (float)config.startSpeed(), 0.01);

    // While following the shooter paddle during the serve, the ball Y axis
    // uses the paddle's max speed.
    EXPECT_NEAR(ball._yStepper->maxSpeed(),
                rig.p0._stepper->maxSpeed(), 0.01);
    rig.p0._stepper->moveTo(config.paddleCenter() + 200);
    EXPECT(ball._yStepper->targetPosition() ==
           rig.p0._stepper->targetPosition() + (long)config.ballWidth);
    EXPECT_NEAR(ball._yStepper->maxSpeed(),
                rig.p0._stepper->maxSpeed(), 0.01);

    // Releasing the serve restores the ball's own speed limit for the shot
    // and stops the ball from following the paddle.
    host_digital_read_hook = simulatedStandbyButtons;
    g_standbyButtonsSimulated = true;
    g_button0ReleaseUs = 0;
    g_button0ExtraReleaseUs = 0;
    g_button1ReleaseUs = 0;
    g_button1ExtraReleaseUs = 0;
    host_reset_time();
    g_button0ExtraReleaseUs = 100000u;
    EXPECT(matchServeState().run(ctx) == &serveProgressState());
    EXPECT(ball._xStepper->maxSpeed() <=
           (float)config.startSpeed() + 0.01f);
    EXPECT(ball._yStepper->maxSpeed() <=
           (float)config.startSpeed() + 0.01f);
    EXPECT(ball._yStepper->maxSpeed() < rig.p0._stepper->maxSpeed());

    const long ballYTarget = ball._yStepper->targetPosition();
    rig.p0._stepper->moveTo(config.paddleCenter() + 400);
    EXPECT(ball._yStepper->targetPosition() == ballYTarget);

    host_digital_read_hook = nullptr;
    g_standbyButtonsSimulated = false;
}

void testServeCancelMatch()
{
    host_reset_time();
    PongConfig config;
    PaddleFixture rig(&config);
    Ball ball;
    ball.init(18, 19, 21, 20, &config);
    WavTrigger sound;
    Switch button0(2);
    Switch button0Extra(8);
    Switch button1(13);
    Switch button1Extra(9);
    PongPlayer player0(&rig.p0, &button0, &button0Extra);
    PongPlayer player1(&rig.p1, &button1, &button1Extra);

    PongContext ctx;
    ctx.ball = &ball;
    ctx.players[0] = &player0;
    ctx.players[1] = &player1;
    ctx.sound = &sound;
    ctx.config = &config;
    ctx.shooter = Player::Player1;
    ctx.lastWinner = Player::Player2;

    host_digital_read_hook = simulatedStandbyButtons;
    g_standbyButtonsSimulated = true;
    g_button0ReleaseUs = 0;
    g_button0ExtraReleaseUs = 0;
    g_button1ReleaseUs = 0;
    g_button1ExtraReleaseUs = 0;

    // Holding the non-shooter's button does not cancel or serve.
    host_reset_time();
    g_button1ReleaseUs =
        ((uint32_t)config.serveCancelHoldMs + 1000u) * 1000u;
    ctx.shooter = Player::Player1;
    EXPECT(matchServeState().run(ctx) == NULL);

    // Holding the shooter's serve button for serveCancelHoldMs cancels the
    // match and returns to the centering-to-standby state.
    Paddle::attached = true;
    host_reset_time();
    g_button1ReleaseUs = 0;
    g_button0ExtraReleaseUs =
        ((uint32_t)config.serveCancelHoldMs + 1000u) * 1000u;
    Serial1.reset();
    PongState *next = matchServeState().run(ctx);
    EXPECT(next == &centerStandByState());
    EXPECT(ctx.shooter == Player::NOONE);
    EXPECT(ctx.lastWinner == Player::NOONE);
    EXPECT(!Paddle::attached);
    EXPECT((uint32_t)host_time_us >=
           (uint32_t)(config.serveCancelHoldMs + 500u) * 1000u);

    const uint8_t gameOverExpected[] = {
        SOM1, SOM2, 0x08, CMD_TRACK_CONTROL, TRK_PLAY_POLY, 5, 0x00, EOM,
    };
    expectSerial1Equals(gameOverExpected, sizeof(gameOverExpected));

    // A match cancelled during serve leaves the ball on the safe serve line.
    // Centering can start the ball and both paddles together right away.
    const long centerX = config.gameplayAreaX >> 1;
    const long centerY = config.gameplayAreaY >> 1;
    const long safeLeftX = config.ballOffset();
    const long safeY = 1500;
    ball._xStepper->setCurrentPosition(safeLeftX);
    ball._yStepper->setCurrentPosition(safeY);
    next->enter(ctx);
    EXPECT(ball._xStepper->targetPosition() == safeLeftX);
    EXPECT(ball._yStepper->targetPosition() == safeY);
    EXPECT(rig.p0._stepper->targetPosition() != config.paddleCenter());
    EXPECT(rig.p1._stepper->targetPosition() != config.paddleCenter());

    // The ball is already on the safe line, so the first run starts centering
    // the ball and both paddles simultaneously.
    EXPECT(next->run(ctx) == NULL);
    EXPECT(ball._xStepper->targetPosition() == centerX);
    EXPECT(ball._yStepper->targetPosition() == centerY);
    EXPECT(rig.p0._stepper->targetPosition() == config.paddleCenter());
    EXPECT(rig.p1._stepper->targetPosition() == config.paddleCenter());

    // The state finishes only after the ball and both paddles have centered.
    EXPECT(next->run(ctx) == NULL);
    ball._xStepper->setCurrentPosition(centerX);
    ball._yStepper->setCurrentPosition(centerY);
    EXPECT(next->run(ctx) == NULL);
    rig.p0._stepper->setCurrentPosition(config.paddleCenter());
    rig.p1._stepper->setCurrentPosition(config.paddleCenter());
    EXPECT(next->run(ctx) == &standByState());

    host_digital_read_hook = nullptr;
    g_standbyButtonsSimulated = false;
}

void testCenterStateSequencing()
{
    host_reset_time();
    PongConfig config;
    PaddleFixture rig(&config);
    Ball ball;
    ball.init(18, 19, 21, 20, &config);

    PongContext ctx;
    ctx.ball = &ball;
    ctx.config = &config;

    const long centerX = config.gameplayAreaX >> 1;
    const long centerY = config.gameplayAreaY >> 1;
    const long safeLeftX = config.ballOffset();
    const long safeRightX =
        (long)config.gameplayAreaX - config.ballOffset();

    PongState *state = &centerState();

    // From the left goal wall the ball first retracts on X only, keeping Y.
    const long goalY = 900;
    ball._xStepper->setCurrentPosition(0);
    ball._yStepper->setCurrentPosition(goalY);
    state->enter(ctx);
    EXPECT(ball._xStepper->targetPosition() == safeLeftX);
    EXPECT(ball._yStepper->targetPosition() == goalY);
    EXPECT(rig.p0._stepper->targetPosition() != config.paddleCenter());
    EXPECT(rig.p1._stepper->targetPosition() != config.paddleCenter());

    // Paddles wait until the ball reaches the safe X line.
    EXPECT(state->run(ctx) == NULL);
    EXPECT(ball._xStepper->targetPosition() == safeLeftX);
    EXPECT(ball._yStepper->targetPosition() == goalY);
    EXPECT(rig.p0._stepper->targetPosition() != config.paddleCenter());
    EXPECT(rig.p1._stepper->targetPosition() != config.paddleCenter());

    // Once on the safe line, ball and paddles center simultaneously.
    ball._xStepper->setCurrentPosition(safeLeftX);
    EXPECT(state->run(ctx) == NULL);
    EXPECT(ball._xStepper->targetPosition() == centerX);
    EXPECT(ball._yStepper->targetPosition() == centerY);
    EXPECT(rig.p0._stepper->targetPosition() == config.paddleCenter());
    EXPECT(rig.p1._stepper->targetPosition() == config.paddleCenter());

    // Both the ball and the paddles must finish centering.
    EXPECT(state->run(ctx) == NULL);
    ball._xStepper->setCurrentPosition(centerX);
    ball._yStepper->setCurrentPosition(centerY);
    EXPECT(state->run(ctx) == NULL);
    rig.p0._stepper->setCurrentPosition(config.paddleCenter());
    rig.p1._stepper->setCurrentPosition(config.paddleCenter());
    EXPECT(state->run(ctx) == &matchInitState());

    // From the right goal wall the ball retracts to the right safe line.
    rig.p0._stepper->setCurrentPosition(0);
    rig.p1._stepper->setCurrentPosition(0);
    ball._xStepper->setCurrentPosition(config.gameplayAreaX);
    ball._yStepper->setCurrentPosition(goalY);
    state->enter(ctx);
    EXPECT(ball._xStepper->targetPosition() == safeRightX);
    EXPECT(ball._yStepper->targetPosition() == goalY);
    EXPECT(rig.p0._stepper->targetPosition() != config.paddleCenter());
    EXPECT(rig.p1._stepper->targetPosition() != config.paddleCenter());
    EXPECT(state->run(ctx) == NULL);
    EXPECT(ball._xStepper->targetPosition() == safeRightX);
    EXPECT(rig.p0._stepper->targetPosition() != config.paddleCenter());
    EXPECT(rig.p1._stepper->targetPosition() != config.paddleCenter());

    // A ball already in the safe area (for example centered in standby)
    // starts centering immediately without a pull to a side line.
    ball._xStepper->setCurrentPosition(centerX);
    ball._yStepper->setCurrentPosition(centerY);
    rig.p0._stepper->setCurrentPosition(config.paddleCenter());
    rig.p1._stepper->setCurrentPosition(config.paddleCenter());
    state->enter(ctx);
    EXPECT(ball._xStepper->targetPosition() == centerX);
    EXPECT(ball._yStepper->targetPosition() == centerY);
    EXPECT(state->run(ctx) == NULL);
    EXPECT(rig.p0._stepper->targetPosition() == config.paddleCenter());
    EXPECT(rig.p1._stepper->targetPosition() == config.paddleCenter());
    EXPECT(state->run(ctx) == &matchInitState());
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
    Switch leftButton(8);
    PongPlayer player(&paddle, &rightButton, &leftButton);

    EXPECT(player.paddle == &paddle);
    EXPECT(player.shootButtonR == &rightButton);
    EXPECT(player.shootButtonL == &leftButton);
    EXPECT(player.hasShootButton());

    host_digital_read_hook = simulatedStandbyButtons;
    g_standbyButtonsSimulated = true;
    g_button0ReleaseUs = 0;
    g_button0ExtraReleaseUs = 0;
    host_reset_time();
    EXPECT(!player.isShootButtonPressed());

    g_button0ExtraReleaseUs = 100000u;
    host_reset_time();
    EXPECT(player.isShootButtonPressed());  // extra/left pressed
    host_advance_us(100001u);
    EXPECT(!player.isShootButtonPressed());

    g_button0ExtraReleaseUs = 0;
    g_button0ReleaseUs = 100000u;
    host_reset_time();
    EXPECT(player.isShootButtonPressed());  // primary/right pressed

    g_button0ExtraReleaseUs = 100000u;
    EXPECT(player.isShootButtonPressed());  // both pressed

    host_digital_read_hook = nullptr;
    g_standbyButtonsSimulated = false;

    PongPlayer singleButton(&paddle, &rightButton, nullptr);
    EXPECT(singleButton.hasShootButton());
    EXPECT(!singleButton.isShootButtonPressed());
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
    StepperBase::configureIntervalTables(40000.0f, 40000.0f, 160000.0f);
    stepper.setAccelerationProfile(StepperAccelerationProfile::Ball);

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

    // Selecting the quick-stop profile swaps to the paddle quick-stop table.
    stepper.setAccelerationProfile(StepperAccelerationProfile::PaddleQuickStop);
    stepper.setCurrentPosition(0);
    host_pio_command_count = 0;
    stepper.moveTo(4);
    const float fasterC0 =
        (float)(0.676 * sqrt(2.0 / 160000.0) * 1000000.0);
    EXPECT(lastPioStepInterval() == (uint32_t)fasterC0);
    EXPECT(lastPioStepInterval() < (uint32_t)initialC0);
}

void testSharedIntervalTables()
{
    host_reset_time();

    StepperBase::configureIntervalTables(40000.0f, 20000.0f, 160000.0f);

    PongStepper stepperA(18, 19);
    PongStepper stepperB(21, 20);
    PongStepper stepperC(10, 11);
    PongStepper stepperD(12, 13);

    stepperA.setAccelerationProfile(StepperAccelerationProfile::Ball);
    stepperB.setAccelerationProfile(StepperAccelerationProfile::Ball);
    EXPECT(stepperA.intervalTable() != nullptr);
    EXPECT(stepperA.intervalTable() == stepperB.intervalTable());

    const float ballC0 = (float)(0.676 * sqrt(2.0 / 40000.0) * 1000000.0);
    EXPECT_NEAR(stepperA.intervalTable()[0], ballC0, 0.0001);
    EXPECT_NEAR(stepperA.intervalTable()[1], ballC0 - (2.0f * ballC0) / 5.0f,
                0.0001);

    stepperC.setAccelerationProfile(StepperAccelerationProfile::Paddle);
    const float *paddleTable = stepperC.intervalTable();
    EXPECT(paddleTable != nullptr);
    EXPECT(paddleTable != stepperA.intervalTable());
    const float paddleC0 = (float)(0.676 * sqrt(2.0 / 20000.0) * 1000000.0);
    EXPECT_NEAR(paddleTable[0], paddleC0, 0.0001);

    stepperD.setAccelerationProfile(StepperAccelerationProfile::PaddleQuickStop);
    const float *fastTable = stepperD.intervalTable();
    EXPECT(fastTable != nullptr);
    EXPECT(fastTable != stepperA.intervalTable());
    EXPECT(fastTable != paddleTable);
    const float fastC0 = (float)(0.676 * sqrt(2.0 / 160000.0) * 1000000.0);
    EXPECT_NEAR(fastTable[0], fastC0, 0.0001);

    stepperC.setAccelerationProfile(StepperAccelerationProfile::Ball);
    EXPECT(stepperC.intervalTable() == stepperA.intervalTable());

    // Ball and paddle steppers get separate tables from the same config.
    PongConfig config;
    PaddleFixture rig(&config);
    Ball ball;
    ball.init(18, 19, 21, 20, &config);
    const float *paddleNormalTable = rig.p0._stepper->intervalTable();
    const float *ballTable = ball._xStepper->intervalTable();
    EXPECT(paddleNormalTable != nullptr);
    EXPECT(paddleNormalTable != ballTable);
    EXPECT(rig.p1._stepper->intervalTable() == paddleNormalTable);
    EXPECT(ball._yStepper->intervalTable() == ballTable);
    EXPECT_NEAR(ballTable[0],
                (float)(0.676 * sqrt(2.0 / (double)config.ballAcceleration) *
                        1000000.0),
                0.0001);
    EXPECT_NEAR(paddleNormalTable[0],
                (float)(0.676 * sqrt(2.0 / (double)config.paddleAcceleration) *
                        1000000.0),
                0.0001);

    Paddle::quickStop();
    const float *quickTable = rig.p0._stepper->intervalTable();
    EXPECT(quickTable != paddleNormalTable);
    EXPECT(quickTable != ballTable);
    EXPECT(rig.p1._stepper->intervalTable() == quickTable);
    EXPECT_NEAR(quickTable[0],
                (float)(0.676 * sqrt(2.0 / (double)config.quickStopAcceleration) *
                        1000000.0),
                0.0001);

    Paddle::resetAcceleration();
    EXPECT(rig.p0._stepper->intervalTable() == paddleNormalTable);
    EXPECT(rig.p1._stepper->intervalTable() == paddleNormalTable);

    // Runtime configuration replaces all tables in place; the pointers stay
    // the same and only their pulse widths change.
    StepperBase::configureIntervalTables(60000.0f, 30000.0f, 240000.0f);
    EXPECT(ball._xStepper->intervalTable() == ballTable);
    EXPECT(rig.p0._stepper->intervalTable() == paddleNormalTable);
    EXPECT(stepperD.intervalTable() == quickTable);
    const float replacedBallC0 =
        (float)(0.676 * sqrt(2.0 / 60000.0) * 1000000.0);
    const float replacedPaddleC0 =
        (float)(0.676 * sqrt(2.0 / 30000.0) * 1000000.0);
    const float replacedQuickC0 =
        (float)(0.676 * sqrt(2.0 / 240000.0) * 1000000.0);
    EXPECT_NEAR(ballTable[0], replacedBallC0, 0.0001);
    EXPECT_NEAR(paddleNormalTable[0], replacedPaddleC0, 0.0001);
    EXPECT_NEAR(quickTable[0], replacedQuickC0, 0.0001);

    // Re-selecting the profile refreshes each stepper's cached acceleration
    // from its own configuration field.
    PongConfig replacedConfig;
    replacedConfig.ballAcceleration = 12000;
    replacedConfig.paddleAcceleration = 18000;
    PaddleFixture replacedRig(&replacedConfig);
    EXPECT(replacedRig.p0._stepper->intervalTable() == paddleNormalTable);
    EXPECT_NEAR(replacedRig.p0._stepper->intervalTable()[0],
                (float)(0.676 * sqrt(2.0 / 18000.0) * 1000000.0),
                0.0001);
    Ball replacedBall;
    replacedBall.init(18, 19, 21, 20, &replacedConfig);
    EXPECT(replacedBall._xStepper->intervalTable() == ballTable);
    EXPECT_NEAR(replacedBall._xStepper->intervalTable()[0],
                (float)(0.676 * sqrt(2.0 / 12000.0) * 1000000.0),
                0.0001);

    StepperBase::configureIntervalTables(40000.0f, 40000.0f, 160000.0f);
}

void expectSerial1Equals(const uint8_t *expected, size_t length)
{
    EXPECT(Serial1.length == length);
    for (size_t i = 0; i < length && i < Serial1.length; i++)
    {
        EXPECT(Serial1.data[i] == expected[i]);
    }
}

void testStandbyIdleMusic()
{
    host_reset_time();
    PongConfig config;
    PaddleFixture rig(&config);
    Ball ball;
    ball.init(18, 19, 21, 20, &config);
    WavTrigger sound;
    Switch button0(2);
    Switch button0Extra(8);
    Switch button1(13);
    Switch button1Extra(9);
    PongPlayer player0(&rig.p0, &button0, &button0Extra);
    PongPlayer player1(&rig.p1, &button1, &button1Extra);

    PongContext ctx;
    ctx.ball = &ball;
    ctx.players[0] = &player0;
    ctx.players[1] = &player1;
    ctx.sound = &sound;
    ctx.config = &config;

    const uint8_t startCommands[] = {
        SOM1, SOM2, 0x08, CMD_TRACK_CONTROL, TRK_PLAY_POLY, 6, 0x00, EOM,
        SOM1, SOM2, 0x08, CMD_TRACK_CONTROL, TRK_LOOP_ON, 6, 0x00, EOM,
    };
    const uint8_t stopCommands[] = {
        SOM1, SOM2, 0x08, CMD_TRACK_CONTROL, TRK_LOOP_OFF, 6, 0x00, EOM,
        SOM1, SOM2, 0x08, CMD_TRACK_CONTROL, TRK_STOP, 6, 0x00, EOM,
    };

    host_digital_read_hook = simulatedStandbyButtons;
    g_standbyButtonsSimulated = true;
    g_button0ReleaseUs = 0;
    g_button0ExtraReleaseUs = 0;
    g_button1ReleaseUs = 0;
    g_button1ExtraReleaseUs = 0;

    // Entering standby during boot does not start the music while the strip
    // is still red; the first standby run starts it with the idle look.
    Serial1.reset();
    standByState().enter(ctx);
    EXPECT(Serial1.length == 0);
    host_reset_time();
    PongState *next = standByState().run(ctx);
    EXPECT(next == NULL);
    expectSerial1Equals(startCommands, sizeof(startCommands));

    // Changing game mode stops the idle music.
    g_button0ReleaseUs = 100000u;
    host_reset_time();
    Serial1.reset();
    next = standByState().run(ctx);
    EXPECT(next == &centerState());
    expectSerial1Equals(stopCommands, sizeof(stopCommands));

    // A rejected press after a calibration fault stays in standby and keeps
    // the music playing.
    Serial1.reset();
    standByState().enter(ctx);
    ctx.calibrationFault = true;
    host_reset_time();
    next = standByState().run(ctx);
    EXPECT(next == NULL);
    expectSerial1Equals(startCommands, sizeof(startCommands));
    ctx.calibrationFault = false;

    host_digital_read_hook = nullptr;
    g_standbyButtonsSimulated = false;
}

void testScoreBoard()
{
    host_reset_time();
    PongConfig config;
    ScoreBoard board;

    EXPECT(config.scoreDisplayIds[0] == SCORE_DISPLAY_DEFAULT_ID_P1_TENS);
    EXPECT(config.scoreDisplayIds[1] == SCORE_DISPLAY_DEFAULT_ID_P1_ONES);
    EXPECT(config.scoreDisplayIds[2] == SCORE_DISPLAY_DEFAULT_ID_P2_TENS);
    EXPECT(config.scoreDisplayIds[3] == SCORE_DISPLAY_DEFAULT_ID_P2_ONES);

    Serial1.reset();
    board.setScore(0, 3);
    const uint8_t p1Expected[] = {
        0x80, 0x89, 0xF3, SCORE_DISPLAY_DIGIT_0, 0x8F,
        0x80, 0x89, 0xF1, SCORE_DISPLAY_DIGIT_3, 0x8F,
    };
    expectSerial1Equals(p1Expected, sizeof(p1Expected));

    Serial1.reset();
    board.setScore(1, 12);
    const uint8_t p2Expected[] = {
        0x80, 0x89, 0xF2, SCORE_DISPLAY_DIGIT_1, 0x8F,
        0x80, 0x89, 0xF0, SCORE_DISPLAY_DIGIT_2, 0x8F,
    };
    expectSerial1Equals(p2Expected, sizeof(p2Expected));

    Serial1.reset();
    board.resetScore();
    const uint8_t resetExpected[] = {
        0x80, 0x89, 0xFF, SCORE_DISPLAY_DIGIT_0, 0x8F};
    expectSerial1Equals(resetExpected, sizeof(resetExpected));
    EXPECT(board.getScore(0) == 0);
    EXPECT(board.getScore(1) == 0);

    // Configure custom module identification numbers.
    const uint8_t customIds[4] = {0x0C, 0x07, 0xFA, 0xFE};
    board.setAddresses(customIds);
    Serial1.reset();
    board.setScore(0, 9);
    const uint8_t customExpected[] = {
        0x80, 0x89, 0x0C, SCORE_DISPLAY_DIGIT_0, 0x8F,
        0x80, 0x89, 0x07, SCORE_DISPLAY_DIGIT_9, 0x8F,
    };
    expectSerial1Equals(customExpected, sizeof(customExpected));

    // CALI text on the four digits, left to right: P2 tens, P2 ones,
    // P1 tens, P1 ones.
    Serial1.reset();
    board.showCalibration();
    const uint8_t calibrationExpected[] = {
        0x80, 0x89, 0xFA, SCORE_DISPLAY_LETTER_C, 0x8F,
        0x80, 0x89, 0xFE, SCORE_DISPLAY_LETTER_A, 0x8F,
        0x80, 0x89, 0x0C, SCORE_DISPLAY_LETTER_L, 0x8F,
        0x80, 0x89, 0x07, SCORE_DISPLAY_LETTER_I, 0x8F,
    };
    expectSerial1Equals(calibrationExpected, sizeof(calibrationExpected));

    // Full A-Z letter map, case-insensitive, with mixed-case glyph choices.
    const uint8_t letterMasks[26] = {
        0x77, 0x7C, 0x39, 0x5E, 0x79, 0x71, 0x3D, 0x76, 0x06,
        0x1E, 0x7A, 0x38, 0x37, 0x54, 0x3F, 0x73, 0x67, 0x50,
        0x6D, 0x78, 0x3E, 0x1C, 0x2A, 0x36, 0x6E, 0x5B,
    };
    for (uint8_t i = 0; i < 26; i++)
    {
        EXPECT(scoreDisplayCharMask((char)('A' + i)) == letterMasks[i]);
        EXPECT(scoreDisplayCharMask((char)('a' + i)) == letterMasks[i]);
    }
    EXPECT(scoreDisplayCharMask('0') == SCORE_DISPLAY_DIGIT_0);
    EXPECT(scoreDisplayCharMask('9') == SCORE_DISPLAY_DIGIT_9);
    EXPECT(scoreDisplayCharMask('-') == SCORE_DISPLAY_DASH);
    EXPECT(scoreDisplayCharMask(' ') == SCORE_DISPLAY_BLANK);
    EXPECT(scoreDisplayCharMask('?') == SCORE_DISPLAY_BLANK);
    EXPECT(scoreDisplayCharMask('R') != scoreDisplayCharMask('A'));

    // Broadcast address is reserved, and duplicate module IDs are ambiguous.
    PongConfig bad = config;
    bad.scoreDisplayIds[0] = SCORE_DISPLAY_BROADCAST_ADDRESS;
    EXPECT(!bad.isValid());

    PongConfig duplicate = config;
    duplicate.scoreDisplayIds[2] = duplicate.scoreDisplayIds[0];
    EXPECT(!duplicate.isValid());

    // Configurable winning score.
    PongConfig matchConfig;
    EXPECT(matchConfig.winScore == 5);
    board.resetScore();
    board.setScore(0, 4);
    EXPECT(!board.checkForWinner());
    board.incrementScore(0);
    EXPECT(board.checkForWinner());

    matchConfig.winScore = 2;
    EXPECT(matchConfig.isValid());
    board.setWinScore(matchConfig.winScore);
    board.resetScore();
    board.setScore(1, 1);
    EXPECT(!board.checkForWinner());
    board.incrementScore(1);
    EXPECT(board.checkForWinner());

    PongConfig badWin = matchConfig;
    badWin.winScore = 0;
    EXPECT(!badWin.isValid());
    badWin.winScore = 100;
    EXPECT(!badWin.isValid());
    badWin.winScore = 99;
    EXPECT(badWin.isValid());
}

void testTelemetry()
{
    host_reset_time();

    const uint8_t crcInput[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    EXPECT(Telemetry::crc8(crcInput, sizeof(crcInput)) == 0xF4u);
    EXPECT(static_cast<uint8_t>(TelemetryEvent::PaddleHit) == 0x01);
    EXPECT(static_cast<uint8_t>(TelemetryEvent::WallBounce) == 0x02);
    EXPECT(static_cast<uint8_t>(TelemetryEvent::Goal) == 0x03);
    EXPECT(static_cast<uint8_t>(TelemetryEvent::StateChanged) == 0x04);
    EXPECT(static_cast<uint8_t>(TelemetryEvent::Serve) == 0x05);
    EXPECT(static_cast<uint8_t>(TelemetryEvent::MatchEnd) == 0x06);

    TelemetrySample sample;
    sample.timeUs = 0x12345678u;
    sample.ballX = 1000;
    sample.ballY = -5;
    sample.paddle0 = 2040;
    sample.paddle1 = -1;
    sample.state = 6;

    uint8_t frame[Telemetry::FRAME_SIZE] = {};
    Telemetry::encodeFrame(frame, sample, 7);

    EXPECT(Telemetry::FRAME_SIZE == 18);
    EXPECT(frame[0] == 0xA5);
    EXPECT(frame[1] == 0x5A);
    EXPECT(frame[2] == Telemetry::FRAME_POSITION);
    EXPECT(frame[3] == 7);
    EXPECT(frame[4] == 0x78);
    EXPECT(frame[5] == 0x56);
    EXPECT(frame[6] == 0x34);
    EXPECT(frame[7] == 0x12);
    // 1000 = 0x03E8
    EXPECT(frame[8] == 0xE8);
    EXPECT(frame[9] == 0x03);
    // -5 = 0xFFFB
    EXPECT(frame[10] == 0xFB);
    EXPECT(frame[11] == 0xFF);
    // 2040 = 0x07F8
    EXPECT(frame[12] == 0xF8);
    EXPECT(frame[13] == 0x07);
    // -1 = 0xFFFF
    EXPECT(frame[14] == 0xFF);
    EXPECT(frame[15] == 0xFF);
    EXPECT(frame[16] == 6);
    EXPECT(frame[17] == Telemetry::crc8(frame, Telemetry::FRAME_SIZE - 1));

    uint8_t eventFrame[Telemetry::FRAME_SIZE] = {};
    Telemetry::encodeEventFrame(eventFrame, 0x0A0B0C0Du,
                                TelemetryEvent::PaddleHit, 1, 150, 9);
    EXPECT(eventFrame[0] == 0xA5);
    EXPECT(eventFrame[1] == 0x5A);
    EXPECT(eventFrame[2] == Telemetry::FRAME_EVENT);
    EXPECT(eventFrame[3] == 9);
    EXPECT(eventFrame[4] == 0x0D);
    EXPECT(eventFrame[5] == 0x0C);
    EXPECT(eventFrame[6] == 0x0B);
    EXPECT(eventFrame[7] == 0x0A);
    EXPECT(eventFrame[8] == (uint8_t)TelemetryEvent::PaddleHit);
    EXPECT(eventFrame[9] == 1);
    EXPECT(eventFrame[10] == 150);
    EXPECT(eventFrame[11] == 0);
    for (size_t i = 12; i < 17; i++)
    {
        EXPECT(eventFrame[i] == 0);
    }
    EXPECT(eventFrame[17] ==
           Telemetry::crc8(eventFrame, Telemetry::FRAME_SIZE - 1));

    Serial2.reset();
    Telemetry telemetry;
    telemetry.begin(30);
    EXPECT(Serial2.txPin == TELEMETRY_TX_PIN);
    EXPECT(Serial2.rxPin == TELEMETRY_RX_PIN);
    EXPECT(Serial2.baud == TELEMETRY_BAUD);

    // 30 Hz scheduling: first call samples immediately, then every 33333 us.
    EXPECT(telemetry.sampleDue(1000000u));
    EXPECT(!telemetry.sampleDue(1010000u));
    EXPECT(!telemetry.sampleDue(1033332u));
    EXPECT(telemetry.sampleDue(1033333u));

    sample.timeUs = 1033333u;
    EXPECT(telemetry.publish(sample));
    EXPECT(telemetry.pendingBytes() == Telemetry::FRAME_SIZE);
    EXPECT(Serial2.length == 0);

    telemetry.flush();
    EXPECT(Serial2.length == Telemetry::FRAME_SIZE);
    EXPECT(telemetry.pendingBytes() == 0);
    EXPECT(telemetry.sentFrames() == 1);
    EXPECT(telemetry.droppedFrames() == 0);
    EXPECT(Serial2.data[3] == 0);

    // Backpressure: a full Serial2 output must not block or lose the queued
    // frame; it stays buffered until space opens up.
    Serial2.reset();
    Serial2.length = sizeof(Serial2.data);
    EXPECT(telemetry.publish(sample));
    telemetry.flush();
    EXPECT(Serial2.length == sizeof(Serial2.data));
    EXPECT(telemetry.pendingBytes() == Telemetry::FRAME_SIZE);
    EXPECT(telemetry.sentFrames() == 1);

    // Fill the ring: 7 complete frames fit in 128 bytes. The 8th frame is
    // dropped, but its sequence number is still consumed.
    for (int i = 0; i < 6; i++)
    {
        EXPECT(telemetry.publish(sample));
    }
    EXPECT(telemetry.pendingBytes() == 7 * Telemetry::FRAME_SIZE);
    EXPECT(!telemetry.publish(sample));
    EXPECT(telemetry.droppedFrames() == 1);
    EXPECT(telemetry.pendingBytes() == 7 * Telemetry::FRAME_SIZE);

    // Drain with room available; the ring wraps while emitting 7 frames.
    Serial2.reset();
    telemetry.flush();
    EXPECT(Serial2.length == 7 * Telemetry::FRAME_SIZE);
    EXPECT(telemetry.pendingBytes() == 0);
    EXPECT(telemetry.sentFrames() == 8);
    for (size_t i = 0; i < 7; i++)
    {
        const size_t offset = i * Telemetry::FRAME_SIZE;
        EXPECT(Serial2.data[offset] == Telemetry::SYNC0);
        EXPECT(Serial2.data[offset + 1] == Telemetry::SYNC1);
        EXPECT(Serial2.data[offset + 2] == Telemetry::FRAME_POSITION);
        EXPECT(Serial2.data[offset + 3] == (uint8_t)(i + 1));
        EXPECT(Serial2.data[offset + 17] ==
               Telemetry::crc8(&Serial2.data[offset], Telemetry::FRAME_SIZE - 1));
    }

    // Sequence 8 was dropped; the next queued frame is 9.
    EXPECT(telemetry.publish(sample));
    telemetry.flush();
    EXPECT(Serial2.length == 8 * Telemetry::FRAME_SIZE);
    EXPECT(Serial2.data[7 * Telemetry::FRAME_SIZE + 3] == 9);
    EXPECT(telemetry.sentFrames() == 9);

    // Event frames carry the publish-time timestamp and event payload.
    Serial2.reset();
    Telemetry events;
    events.begin(30);
    host_set_millis(5000);
    EXPECT(events.publishEvent(TelemetryEvent::WallBounce, 1, 1234));
    events.flush();
    EXPECT(Serial2.length == Telemetry::FRAME_SIZE);
    EXPECT(Serial2.data[0] == Telemetry::SYNC0);
    EXPECT(Serial2.data[1] == Telemetry::SYNC1);
    EXPECT(Serial2.data[2] == Telemetry::FRAME_EVENT);
    EXPECT(Serial2.data[3] == 0);
    // 5,000,000 us = 0x004C4B40
    EXPECT(Serial2.data[4] == 0x40);
    EXPECT(Serial2.data[5] == 0x4B);
    EXPECT(Serial2.data[6] == 0x4C);
    EXPECT(Serial2.data[7] == 0x00);
    EXPECT(Serial2.data[8] == (uint8_t)TelemetryEvent::WallBounce);
    EXPECT(Serial2.data[9] == 1);
    // 1234 = 0x04D2
    EXPECT(Serial2.data[10] == 0xD2);
    EXPECT(Serial2.data[11] == 0x04);
    for (size_t i = 12; i < 17; i++)
    {
        EXPECT(Serial2.data[i] == 0);
    }
    EXPECT(Serial2.data[17] ==
           Telemetry::crc8(Serial2.data, Telemetry::FRAME_SIZE - 1));

    // Position and event frames interleave on one sequence counter.
    Serial2.reset();
    Telemetry mixed;
    mixed.begin(30);
    TelemetrySample pos;
    pos.timeUs = 1000000u;
    EXPECT(mixed.publish(pos));
    host_set_millis(1001);
    EXPECT(mixed.publishEvent(TelemetryEvent::PaddleHit, 0, 210));
    EXPECT(mixed.publish(pos));
    mixed.flush();
    EXPECT(Serial2.length == 3 * Telemetry::FRAME_SIZE);
    EXPECT(Serial2.data[2] == Telemetry::FRAME_POSITION);
    EXPECT(Serial2.data[3] == 0);
    EXPECT(Serial2.data[Telemetry::FRAME_SIZE + 2] == Telemetry::FRAME_EVENT);
    EXPECT(Serial2.data[Telemetry::FRAME_SIZE + 3] == 1);
    EXPECT(Serial2.data[2 * Telemetry::FRAME_SIZE + 2] ==
           Telemetry::FRAME_POSITION);
    EXPECT(Serial2.data[2 * Telemetry::FRAME_SIZE + 3] == 2);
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

    // During warm-up the average uses only the samples already stored, so a
    // slow first pulse is not diluted by empty zero slots.
    PulseTracker warmup;
    EXPECT(warmup.addPulse(40000) == 40000);
    EXPECT(warmup.addPulse(60000) == 50000);

    // reset() clears the window and forgets the timestamp; reset(now) clears
    // the window and sets a new time reference.
    tracker.reset();
    EXPECT(tracker.getLastPulseTime() == 0);
    EXPECT(tracker.addPulse(8000) == 8000);

    tracker.reset(123456);
    EXPECT(tracker.getLastPulseTime() == 123456);
    EXPECT(tracker.addPulse(1000) == 1000);
}

int simulatedEncoderRead(int pin)
{
    // PaddleFixture encoder wiring: P1 A/B = 1/0, P2 A/B = 14/15.
    // B pins LOW make a rising edge on A increment futureTarget.
    if (pin == 0 || pin == 15)
    {
        return LOW;
    }
    return HIGH;
}

void testEncoderIsrFiltering()
{
    host_reset_time();
    PongConfig config;
    config.encoderMinPulseWidthUs = 500;
    PaddleFixture rig(&config);
    rig.p0.initializeEncoder(1, 0);
    rig.p1.initializeEncoder(14, 15);
    rig.p0.futureTarget = 100;
    rig.p1.futureTarget = 100;

    host_digital_read_hook = simulatedEncoderRead;

    // The first edge after attach only seeds the timestamp (uptime is already
    // past the idle gap); then a normal pulse counts.
    host_time_us = 1000000u;
    Paddle::isrReadEncoder0();
    EXPECT(rig.p0.futureTarget == 100);

    host_advance_us(10000);
    Paddle::isrReadEncoder0();
    EXPECT(rig.p0.futureTarget == 100 + PADDLE_ENCODER_INCREMENT);

    // An edge inside the minimum pulse width is ignored as bounce and does
    // not move the timestamp.
    host_advance_us(100);
    Paddle::isrReadEncoder0();
    EXPECT(rig.p0.futureTarget == 100 + PADDLE_ENCODER_INCREMENT);

    host_advance_us(9900);
    Paddle::isrReadEncoder0();
    EXPECT(rig.p0.futureTarget == 100 + 2 * PADDLE_ENCODER_INCREMENT);

    // The minimum pulse width is runtime configurable; an interval equal to
    // the threshold is accepted.
    config.encoderMinPulseWidthUs = 2000;
    host_advance_us(1500);
    Paddle::isrReadEncoder0();
    EXPECT(rig.p0.futureTarget == 100 + 2 * PADDLE_ENCODER_INCREMENT);

    host_advance_us(500);
    Paddle::isrReadEncoder0();
    EXPECT(rig.p0.futureTarget == 100 + 3 * PADDLE_ENCODER_INCREMENT);

    // Fill the window with fast pulses, then idle past the gap. The gap edge
    // must clear stale fast samples so the following slow pulse is rejected
    // immediately instead of being averaged against old samples.
    for (int i = 0; i < 16; i++)
    {
        host_advance_us(10000);
        Paddle::isrReadEncoder0();
    }
    const long fastTarget = rig.p0.futureTarget;
    EXPECT(fastTarget == 100 + 19 * PADDLE_ENCODER_INCREMENT);

    host_advance_us(300000);
    Paddle::isrReadEncoder0();
    EXPECT(rig.p0.futureTarget == fastTarget);

    host_advance_us(100000);
    Paddle::isrReadEncoder0();
    EXPECT(rig.p0.futureTarget == fastTarget);

    // attachPaddles() resets both trackers for the next match/point.
    Paddle::attachPaddles();
    const long attachedTarget = rig.p0.futureTarget;
    EXPECT(attachedTarget == rig.p0._stepper->currentPosition());
    host_advance_us(100000);
    Paddle::isrReadEncoder0();
    EXPECT(rig.p0.futureTarget == attachedTarget);

    host_digital_read_hook = nullptr;
}

struct SimHomeSwitch
{
    StepperBase *stepper;
    int pin;
    long triggerPosition;
    long releasePosition;
    bool pressed;
    int pressCount;
    bool atMax = false;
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
        if (sim.atMax)
        {
            if (!sim.pressed && position >= sim.triggerPosition)
            {
                sim.pressed = true;
                sim.pressCount++;
            }
            else if (sim.pressed && position <= sim.releasePosition)
            {
                sim.pressed = false;
            }
        }
        else if (!sim.pressed && position <= sim.triggerPosition)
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

bool g_stuckLow = false;

int simulatedStuckLowRead(int)
{
    return g_stuckLow ? LOW : HIGH;
}

void testMaxSideHoming()
{
    host_reset_time();
    PongConfig config;

    PongStepper stepper(18, 19);
    stepper.setMaxSpeed(config.topSpeed());
    stepper.initStepPio(pio0, 0, 0);
    stepper.setCurrentPosition(500);

    Switch limit(26);
    SimHomeSwitch sim = {&stepper, 26, 1000, 990, false, 0, true};
    g_simHomeSwitches = &sim;
    g_simHomeSwitchCount = 1;
    host_digital_read_hook = simulatedHomeRead;

    Homing::Axis axis = {&stepper, &limit, 1};
    const bool ok = Homing::homeAxes(&axis, 1, config);

    host_digital_read_hook = nullptr;
    g_simHomeSwitches = nullptr;
    g_simHomeSwitchCount = 0;

    EXPECT(ok);
    EXPECT(sim.pressCount == 3);
    EXPECT(sim.pressed);
    EXPECT(stepper.currentPosition() >= sim.triggerPosition);
    EXPECT(stepper.currentPosition() <= sim.triggerPosition + 2);
    EXPECT(host_time_us <
           (uint32_t)config.calibrationTimeoutMs * 1000u);

    // Invalid homing directions are rejected.
    Homing::Axis badAxis = {&stepper, &limit, 0};
    host_reset_time();
    EXPECT(!Homing::homeAxes(&badAxis, 1, config));
}

void testStuckLimitSwitchFailsQuickly()
{
    host_reset_time();
    PongConfig config;

    PongStepper stepper(18, 19);
    stepper.setMaxSpeed(config.topSpeed());
    stepper.initStepPio(pio0, 0, 0);
    stepper.setCurrentPosition(500);

    Switch limit(26);
    g_stuckLow = true;
    host_digital_read_hook = simulatedStuckLowRead;

    Homing::Axis axis = {&stepper, &limit, 1};
    const bool ok = Homing::homeAxes(&axis, 1, config);

    host_digital_read_hook = nullptr;
    g_stuckLow = false;

    // A switch stuck asserted must fail after the bounded release travel,
    // not drive the axis toward the opposite end for the full timeout.
    EXPECT(!ok);
    EXPECT(host_time_us <
           (uint32_t)config.calibrationTimeoutMs * 1000u / 4u);
}

void testStepperDirectionInversion()
{
    host_reset_time();
    PongConfig config;

    PongStepper normal(18, 19);
    PongStepper inverted(18, 19);
    normal.initStepPio(pio0, 0, 0);
    inverted.initStepPio(pio0, 1, 0);
    normal.setMaxSpeed(config.topSpeed());
    inverted.setMaxSpeed(config.topSpeed());
    inverted.setPinsInverted(true, false, false);

    normal.setCurrentPosition(0);
    inverted.setCurrentPosition(0);
    normal.moveTo(100);
    EXPECT((host_pio_last_command & 1u) == 1u);
    inverted.moveTo(100);
    EXPECT((host_pio_last_command & 1u) == 0u);

    normal.setCurrentPosition(100);
    inverted.setCurrentPosition(100);
    normal.moveTo(0);
    EXPECT((host_pio_last_command & 1u) == 0u);
    inverted.moveTo(0);
    EXPECT((host_pio_last_command & 1u) == 1u);

    normal.setCurrentPosition(0);
    inverted.setCurrentPosition(0);
    normal.setSpeed(100.0f);
    inverted.setSpeed(100.0f);
    host_advance_us(100000u);
    EXPECT(normal.runSpeed());
    EXPECT((host_pio_last_command & 1u) == 1u);
    host_advance_us(100000u);
    EXPECT(inverted.runSpeed());
    EXPECT((host_pio_last_command & 1u) == 0u);

    normal.setSpeed(0);
    inverted.setSpeed(0);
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
    EXPECT(config.ballXHomePos() == -(long)PONG_BALL_WIDTH_HALF);
    EXPECT(config.paddleCenter() == PONG_PADDLE_CENTER);
    EXPECT(config.serveCancelHoldMs == 5000);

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
    config.paddleAcceleration = 15000;
    config.paddleMaxSpeedBase = 500;
    config.quickStopAcceleration = 40000;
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
    bad.ballAcceleration = 0;
    EXPECT(!bad.isValid());

    bad = config;
    bad.paddleAcceleration = 0;
    EXPECT(!bad.isValid());

    bad = config;
    bad.quickStopAcceleration = 0;
    EXPECT(!bad.isValid());

    bad = config;
    bad.serveCancelHoldMs = 0;
    EXPECT(!bad.isValid());

    bad = config;
    bad.calibrationHoldMs = 3000;
    bad.aiHoldMs = 3000;
    EXPECT(!bad.isValid());

    bad = config;
    bad.demoHoldMs = bad.aiHoldMs;
    EXPECT(!bad.isValid());

    const PongConfig defaults;
    EXPECT(defaults.isValid());
    EXPECT(defaults.aiHoldMs == 1000);
    EXPECT(defaults.calibrationHoldMs == 3000);
    EXPECT(defaults.demoHoldMs == 10000);
}

void testLightMapping()
{
    const PongConfig config;

    // Y-minimum wall: ball X 0..gameplayAreaX maps to LED 2..43.
    EXPECT(LightMapping::wallBounce(0, 0, config) == 2);
    EXPECT(LightMapping::wallBounce(0, config.gameplayAreaX, config) == 43);
    EXPECT(LightMapping::wallBounce(0, -500, config) == 2);
    EXPECT(LightMapping::wallBounce(0, config.gameplayAreaX + 500, config) == 43);
    EXPECT(LightMapping::wallBounce(0, config.gameplayAreaX / 2, config) == 23);

    // Y-maximum wall: ball X 0..gameplayAreaX maps to LED 127..86.
    EXPECT(LightMapping::wallBounce(1, 0, config) == 127);
    EXPECT(LightMapping::wallBounce(1, config.gameplayAreaX, config) == 86);
    EXPECT(LightMapping::wallBounce(1, -500, config) == 127);
    EXPECT(LightMapping::wallBounce(1, config.gameplayAreaX + 500, config) == 86);
    EXPECT(LightMapping::wallBounce(1, config.gameplayAreaX / 2, config) == 107);

    // Player 1 paddle: position 0..paddleLimit maps to LED 48..81.
    EXPECT(LightMapping::paddleHit(0, 0, config) == 48);
    EXPECT(LightMapping::paddleHit(0, config.paddleLimit, config) == 81);
    EXPECT(LightMapping::paddleHit(0, -100, config) == 48);
    EXPECT(LightMapping::paddleHit(0, config.paddleLimit + 100, config) == 81);
    EXPECT(LightMapping::paddleHit(0, config.paddleLimit / 2, config) == 65);

    // Player 2 paddle: position 0..paddleLimit maps to LED 164..132.
    EXPECT(LightMapping::paddleHit(1, 0, config) == 164);
    EXPECT(LightMapping::paddleHit(1, config.paddleLimit, config) == 132);
    EXPECT(LightMapping::paddleHit(1, -100, config) == 164);
    EXPECT(LightMapping::paddleHit(1, config.paddleLimit + 100, config) == 132);
    EXPECT(LightMapping::paddleHit(1, config.paddleLimit / 2, config) == 148);

    // Every position stays inside its strip segment and all indices fit the
    // physical 167-LED strip.
    uint16_t previousWallMin = 0;
    uint16_t previousWallMax = UINT16_MAX;
    uint16_t previousPaddle1 = 0;
    uint16_t previousPaddle2 = UINT16_MAX;
    for (long x = 0; x <= config.gameplayAreaX; x += 20)
    {
        const uint16_t wallMin = LightMapping::wallBounce(0, x, config);
        const uint16_t wallMax = LightMapping::wallBounce(1, x, config);
        EXPECT(wallMin >= 2 && wallMin <= 43);
        EXPECT(wallMax >= 86 && wallMax <= 127);
        EXPECT(wallMin >= previousWallMin);
        EXPECT(wallMax <= previousWallMax);
        EXPECT(wallMin < LIGHTING_LED_COUNT);
        EXPECT(wallMax < LIGHTING_LED_COUNT);
        previousWallMin = wallMin;
        previousWallMax = wallMax;
    }
    for (long position = 0; position <= config.paddleLimit; position += 20)
    {
        const uint16_t paddle1 = LightMapping::paddleHit(0, position, config);
        const uint16_t paddle2 = LightMapping::paddleHit(1, position, config);
        EXPECT(paddle1 >= 48 && paddle1 <= 81);
        EXPECT(paddle2 >= 132 && paddle2 <= 164);
        EXPECT(paddle1 >= previousPaddle1);
        EXPECT(paddle2 <= previousPaddle2);
        EXPECT(paddle1 < LIGHTING_LED_COUNT);
        EXPECT(paddle2 < LIGHTING_LED_COUNT);
        previousPaddle1 = paddle1;
        previousPaddle2 = paddle2;
    }

    // Custom geometry scales to the configured ranges.
    PongConfig custom;
    custom.gameplayAreaX = 1000;
    custom.gameplayAreaY = 800;
    custom.paddleLimit = 600;
    EXPECT(custom.isValid());
    EXPECT(LightMapping::wallBounce(0, 0, custom) == 2);
    EXPECT(LightMapping::wallBounce(0, 1000, custom) == 43);
    EXPECT(LightMapping::wallBounce(0, 500, custom) == 23);
    EXPECT(LightMapping::wallBounce(1, 0, custom) == 127);
    EXPECT(LightMapping::wallBounce(1, 1000, custom) == 86);
    EXPECT(LightMapping::paddleHit(0, 0, custom) == 48);
    EXPECT(LightMapping::paddleHit(0, 600, custom) == 81);
    EXPECT(LightMapping::paddleHit(1, 0, custom) == 164);
    EXPECT(LightMapping::paddleHit(1, 600, custom) == 132);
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
    testAiSkillScaling();
    testAiTracker();
    testAiUpdateThrottle();
    testAiDemoBothSides();
    testStandbyDemoGesture();
    testServeWithEitherButton();
    testServeFollowSpeed();
    testServeCancelMatch();
    testCenterStateSequencing();
    testPositionLimits();
    testCalibrationTimeout();
    testStepperEnable();
    testMultiPassHoming();
    testMaxSideHoming();
    testStuckLimitSwitchFailsQuickly();
    testStepperDirectionInversion();
    testRuntimeConfiguration();
    testLightMapping();
    testStepIntervalTable();
    testSharedIntervalTables();
    testStandbyIdleMusic();
    testScoreBoard();
    testTelemetry();
    testPongPlayerButtons();
    testPulseTrackerAverage();
    testEncoderIsrFiltering();

    if (g_failures == 0)
    {
        std::printf("PASS: %d checks\n", g_checks);
        return 0;
    }

    std::printf("FAILED: %d of %d checks\n", g_failures, g_checks);
    return 1;
}
