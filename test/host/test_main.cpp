#include <Arduino.h>
#include <Ball.hpp>
#include <Configuration.hpp>
#include <Homing.hpp>
#include <MotionPredict.hpp>
#include <Paddle.hpp>
#include <PongAi.hpp>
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

    PaddleFixture()
    {
        Paddle::initialize();
        p0.initializeStepper(4, 5);
        p1.initializeStepper(10, 11);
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

    Ball ball;
    ball.init(18, 19, 21, 20);

    ball.resetSpeeds();
    EXPECT_NEAR(ball._xStepper->maxSpeed(), (float)START_SPEED, 0.01);
    EXPECT_NEAR(ball._yStepper->maxSpeed(), (float)START_SPEED, 0.01);

    if (SPEED_SCALING)
    {
        for (int hit = 1; hit <= 16; hit++)
        {
            ball.increaseSpeed();
            ball.resetSpeeds();

            int level = hit / 4;
            if (level >= (int)SPEED_LEVEL_COUNT)
            {
                level = (int)SPEED_LEVEL_COUNT - 1;
            }

            const float expected = (float)SPEED_LEVELS[level];
            EXPECT_NEAR(ball._xStepper->maxSpeed(), expected, 0.01);
            EXPECT_NEAR(ball._yStepper->maxSpeed(), expected, 0.01);
        }
    }

    ball.resetGameSpeed();
    ball.resetSpeeds();

    const float expectedAfterReset = SPEED_SCALING ? (float)START_SPEED : (float)MAX_SPEED;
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
    Paddle paddle;
    paddle.initializeStepper(4, 5);

    setAxis(*paddle._stepper, 0, 100, 0.0f, 1000.0f, (float)PADDLE_ACCELERATION);

    EXPECT_NEAR(MotionPredict::predictPaddleY(&paddle, 0.0f), 0.0f, 0.01f);
    EXPECT_NEAR(MotionPredict::predictPaddleY(&paddle, 0.2f), 100.0f, 0.2f);
}

void testPredictBallYWallBounce()
{
    host_reset_time();
    Ball ball;
    ball.init(18, 19, 21, 20);

    setAxis(*ball._yStepper, 2100, GAMEPLAY_AREA_Y, 500.0f, 500.0f,
            (float)BALL_ACCELERATION);

    EXPECT_NEAR(MotionPredict::predictBallY(&ball, 0.1f), 2150.0f, 2.0f);

    // The Y stepper reaches the wall in 0.2 s, then restarts from rest toward
    // the other side. In the remaining 0.1 s it covers ~46.9 steps.
    const float afterBounce = MotionPredict::predictBallY(&ball, 0.3f);
    EXPECT_NEAR(afterBounce, GAMEPLAY_AREA_Y - 46.875f, 3.0f);
    EXPECT(afterBounce < (float)GAMEPLAY_AREA_Y);
}

void testPredictBallYAtContact()
{
    host_reset_time();
    Ball ball;
    ball.init(18, 19, 21, 20);

    // Ball moving left toward the contact line at X = 120.
    setAxis(*ball._xStepper, 1000, 0, -1000.0f, 1000.0f,
            (float)BALL_ACCELERATION);
    setAxis(*ball._yStepper, 500, 500, 0.0f, 1000.0f,
            (float)BALL_ACCELERATION);

    float predictedY = -1.0f;
    EXPECT(MotionPredict::predictBallYAtContact(&ball, 120, &predictedY));
    EXPECT_NEAR(predictedY, 500.0f, 0.1f);

    // Stationary ball has no approach direction.
    setAxis(*ball._xStepper, 1000, 1000, 0.0f, 1000.0f,
            (float)BALL_ACCELERATION);
    EXPECT(!MotionPredict::predictBallYAtContact(&ball, 120, &predictedY));

    // Moving away from the contact line is rejected.
    setAxis(*ball._xStepper, 500, 0, 1000.0f, 1000.0f,
            (float)BALL_ACCELERATION);
    EXPECT(!MotionPredict::predictBallYAtContact(&ball, 120, &predictedY));

    // Target ending before the contact line is rejected.
    setAxis(*ball._xStepper, 1000, 500, -1000.0f, 1000.0f,
            (float)BALL_ACCELERATION);
    EXPECT(!MotionPredict::predictBallYAtContact(&ball, 120, &predictedY));

    // Long approach with a wall bounce in Y.
    setAxis(*ball._xStepper, 2100, 0, -1000.0f, 1000.0f,
            (float)BALL_ACCELERATION);
    setAxis(*ball._yStepper, 1800, GAMEPLAY_AREA_Y, 500.0f, 500.0f,
            (float)BALL_ACCELERATION);

    predictedY = -1.0f;
    EXPECT(MotionPredict::predictBallYAtContact(&ball, 120, &predictedY));
    EXPECT_NEAR(predictedY, 1606.875f, 5.0f);
    EXPECT(predictedY < (float)GAMEPLAY_AREA_Y);
}

void testCollisionMath()
{
    host_reset_time();
    PaddleFixture rig;
    Ball ball;
    ball.init(18, 19, 21, 20);

    setAxis(*rig.p0._stepper, PADDLE_CENTER, PADDLE_CENTER, 0.0f,
            (float)PADDLE_MAX_SPEED, (float)PADDLE_ACCELERATION);

    // X speed gives tHit = |vx| / BALL_ACCELERATION = 0.025 s.
    auto aimBall = [&](long ballY, float xSpeed)
    {
        setAxis(*ball._xStepper, 1000, 0, xSpeed, 100000.0f,
                (float)BALL_ACCELERATION);
        setAxis(*ball._yStepper, ballY, ballY, 0.0f, 1000.0f,
                (float)BALL_ACCELERATION);
    };

    aimBall(GAMEPLAY_AREA_Y / 2, -1000.0f);
    EXPECT_NEAR(rig.p0.tryShoot(&ball), 90, 0.01);

    aimBall(GAMEPLAY_AREA_Y / 2 + PADDLE_WIDTH_HALF, -1000.0f);
    EXPECT_NEAR(rig.p0.tryShoot(&ball), MAX_ANGLE, 0.01);

    aimBall(GAMEPLAY_AREA_Y / 2 - PADDLE_WIDTH_HALF, -1000.0f);
    EXPECT_NEAR(rig.p0.tryShoot(&ball), MIN_ANGLE, 0.01);

    // Just inside the hit zone is clamped to the extreme paddle angle.
    aimBall(GAMEPLAY_AREA_Y / 2 + PADDLE_WIDTH_HALF + BALL_WIDTH_HALF, -1000.0f);
    EXPECT_NEAR(rig.p0.tryShoot(&ball), MAX_ANGLE, 0.01);

    // Outside the hit zone misses.
    aimBall(GAMEPLAY_AREA_Y / 2 + PADDLE_WIDTH_HALF + BALL_WIDTH_HALF + 1, -1000.0f);
    EXPECT_NEAR(rig.p0.tryShoot(&ball), 0, 0.01);

    // A stationary X axis cannot reach a contact time.
    aimBall(GAMEPLAY_AREA_Y / 2, 0.0f);
    EXPECT_NEAR(rig.p0.tryShoot(&ball), 0, 0.01);

    // Moving paddle changes the predicted relative hit position. With the
    // paddle stationary at center, the same ball hits at 90. Moving the paddle
    // up makes the ball relatively lower and moves the angle below 90.
    setAxis(*rig.p0._stepper, PADDLE_CENTER, PADDLE_CENTER + 1000, 1000.0f,
            (float)PADDLE_MAX_SPEED, (float)PADDLE_ACCELERATION);
    aimBall(GAMEPLAY_AREA_Y / 2, -1000.0f);
    byte movingUp = rig.p0.tryShoot(&ball);
    EXPECT(movingUp > 0 && movingUp < 90);

    setAxis(*rig.p0._stepper, PADDLE_CENTER, PADDLE_CENTER - 1000, -1000.0f,
            (float)PADDLE_MAX_SPEED, (float)PADDLE_ACCELERATION);
    aimBall(GAMEPLAY_AREA_Y / 2, -1000.0f);
    byte movingDown = rig.p0.tryShoot(&ball);
    EXPECT(movingDown > 90 && movingDown <= MAX_ANGLE);
}

uint8_t testAiSkill()
{
    return AI_SKILL > 100 ? 100 : AI_SKILL;
}

long expectedAiTarget(float predictedY, uint32_t nowMs)
{
    const uint32_t skill = (uint32_t)testAiSkill();
    const long hitZone = (long)(PADDLE_WIDTH_HALF + BALL_WIDTH_HALF);
    const long maxError = ((long)(100 - skill) * hitZone) / 100;

    const uint32_t phase = nowMs % 4000u;
    const int32_t triangle = (phase < 2000u)
                                 ? (int32_t)phase - 1000
                                 : 3000 - (int32_t)phase;
    const int32_t offset = (triangle * maxError) / 1000;

    long target = (long)lroundf(predictedY) - (long)BALL_WIDTH - offset;
    target = constrain(target, 0L, (long)PADDLE_LIMIT);
    return target;
}

void testAiTracker()
{
    host_reset_time();
    PaddleFixture rig;
    Ball ball;
    ball.init(18, 19, 21, 20);

    PongContext ctx;
    ctx.ball = &ball;
    ctx.setAiOpponent(Player::Player1); // AI controls side 1 (left contact line)
    EXPECT(ctx.hasAi());
    EXPECT(ctx.isAiControlled(1));
    EXPECT(!ctx.isAiControlled(0));

    Paddle::attached = true;
    rig.p0.futureTarget = 777;
    rig.p1.futureTarget = 0;

    // Ball approaches the left contact line at X = BALL_SHOOT_OFFSET.
    setAxis(*ball._xStepper, 1000, 0, -1000.0f, 1000.0f,
            (float)BALL_ACCELERATION);
    setAxis(*ball._yStepper, 600, 600, 0.0f, 1000.0f,
            (float)BALL_ACCELERATION);

    host_set_millis(0);
    ctx.ai.reset();
    ctx.ai.update(ctx, GameState::MATCH_RUN);

    EXPECT_NEAR((long)rig.p1.futureTarget, expectedAiTarget(600.0f, 0), 1.0);
    EXPECT((long)rig.p0.futureTarget == 777);

    // When the ball moves away, the AI recenters.
    setAxis(*ball._xStepper, 1000, 2760, 1000.0f, 1000.0f,
            (float)BALL_ACCELERATION);
    host_set_millis(100);
    ctx.ai.reset();
    ctx.ai.update(ctx, GameState::MATCH_RUN);
    EXPECT((long)rig.p1.futureTarget == (long)PADDLE_CENTER);

    // During serve, center regardless of ball motion.
    rig.p1.futureTarget = 123;
    host_set_millis(200);
    ctx.ai.reset();
    ctx.ai.update(ctx, GameState::MATCH_SERVE);
    EXPECT((long)rig.p1.futureTarget == (long)PADDLE_CENTER);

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

    setAxis(*ball._xStepper, 1500, GAMEPLAY_AREA_X, 1000.0f, 1000.0f,
            (float)BALL_ACCELERATION);
    setAxis(*ball._yStepper, 800, 800, 0.0f, 1000.0f,
            (float)BALL_ACCELERATION);

    host_set_millis(0);
    ctx.ai.reset();
    ctx.ai.update(ctx, GameState::MATCH_RUN);
    EXPECT_NEAR((long)rig.p0.futureTarget, expectedAiTarget(800.0f, 0), 1.0);
    EXPECT((long)rig.p1.futureTarget == 888);

    ctx.setTwoPlayer();
    EXPECT(!ctx.hasAi());
}

void testAiUpdateThrottle()
{
    host_reset_time();
    PaddleFixture rig;
    Ball ball;
    ball.init(18, 19, 21, 20);

    PongContext ctx;
    ctx.ball = &ball;
    ctx.setAiOpponent(Player::Player1);
    Paddle::attached = true;

    setAxis(*ball._xStepper, 1000, 0, -1000.0f, 1000.0f,
            (float)BALL_ACCELERATION);
    setAxis(*ball._yStepper, 600, 600, 0.0f, 1000.0f,
            (float)BALL_ACCELERATION);

    const uint32_t skill = (uint32_t)testAiSkill();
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
           expectedAiTarget(600.0f, interval));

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
    PaddleFixture rig;
    rig.p0.limitSwitch = new Switch(3);
    rig.p1.limitSwitch = new Switch(12);

    // The mock digitalRead() always returns HIGH, so the limit switches never
    // trigger. Both homing loops must time out instead of hanging forever.
    EXPECT(!Paddle::calibrate());
    EXPECT(!Paddle::calibrated);
    EXPECT(host_time_us >= (uint32_t)CALIBRATION_TIMEOUT_MS * 1000u);

    host_reset_time();
    Ball ball;
    ball.init(18, 19, 21, 20);
    ball.limitSwitchX = new Switch(26);
    ball.limitSwitchY = new Switch(22);

    EXPECT(!ball.calibrate());
    EXPECT(host_time_us >= (uint32_t)CALIBRATION_TIMEOUT_MS * 1000u);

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

    const int enabledLevel = STEPPER_ENABLE_ACTIVE_HIGH ? HIGH : LOW;
    const int disabledLevel = STEPPER_ENABLE_ACTIVE_HIGH ? LOW : HIGH;

    StepperEnable::begin();
    EXPECT(!StepperEnable::isEnabled());
    EXPECT(host_pin_outputs[STEPPER_ENABLE_PIN] == disabledLevel);

    StepperEnable::setEnabled(true);
    EXPECT(StepperEnable::isEnabled());
    EXPECT(host_pin_outputs[STEPPER_ENABLE_PIN] == enabledLevel);
    EXPECT(host_time_us >= (uint32_t)STEPPER_ENABLE_SETTLE_MS * 1000u);

    StepperEnable::setEnabled(false);
    EXPECT(!StepperEnable::isEnabled());
    EXPECT(host_pin_outputs[STEPPER_ENABLE_PIN] == disabledLevel);
}

void testMultiPassHoming()
{
    host_reset_time();

    PongStepper stepper1(18, 19);
    PongStepper stepper2(21, 20);
    stepper1.setMaxSpeed(MAX_SPEED);
    stepper2.setMaxSpeed(MAX_SPEED);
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
    const bool ok = Homing::homeAxes(axes, 2);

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
    EXPECT(host_time_us < (uint32_t)CALIBRATION_TIMEOUT_MS * 1000u);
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
