#include <Arduino.h>
#include <Ball.hpp>
#include <Configuration.hpp>
#include <GameState.hpp>
#include <Paddle.hpp>
#include <Pong.hpp>
#include <PongConfig.hpp>
#include <StepperBase.hpp>
#include <TrigTables.hpp>
#include <hardware/gpio.h>
#include <pico/time.h>

namespace
{
Pong *game = nullptr;

constexpr int P1_BUTTON_PIN = 2;
constexpr int P2_BUTTON_PIN = 13;
// Keep the simulator's helper switch off the production pins (GP6 is the
// shared stepper driver enable, GP7 lighting, GP8/GP9 the players' extra
// serve buttons). GP27 exists only in the simulation harness.
constexpr int AUTO_SWITCH_PIN = 27;

constexpr uint32_t BUTTON_PRESS_MS = 120;
constexpr uint32_t PRESS_COOLDOWN_MS = 220;
constexpr uint32_t DEMO_RELEASE_MARGIN_MS = 100;

constexpr uint32_t AUTO_START_DELAY_MS = 3000;
constexpr uint32_t AUTO_SERVE_DELAY_MS = 1200;

GameState lastState = GameState::STAND_BY;
uint32_t lastActionMs = 0;
uint32_t pressStartMs = 0;
uint32_t pressDurationMs = PRESS_COOLDOWN_MS;
bool pressing = false;

bool autoEnabled()
{
    // Slide switch to GND: left = auto demo, right = use the encoders.
    return digitalRead(AUTO_SWITCH_PIN) == LOW;
}

bool demoMode()
{
    return game != nullptr && game->isAiControlled(0) &&
           game->isAiControlled(1);
}

int64_t releaseButton(alarm_id_t id, void *user_data)
{
    (void)id;
    uint pin = (uint)(uintptr_t)user_data;

    gpio_set_dir(pin, GPIO_IN);
    gpio_pull_up(pin);

    return 0;
}

void beginHold(int pin, uint32_t durationMs)
{
    // The Switch objects configured the pin as an input with a pull-up. Drive
    // it low for a moment to simulate a button press; an alarm restores the
    // input even while the game state machine is blocking in sleep_ms().
    gpio_put(pin, 0);
    gpio_set_dir(pin, GPIO_OUT);
    add_alarm_in_ms(durationMs, releaseButton, (void *)(uintptr_t)pin, false);
}

void beginPress(int pin)
{
    beginHold(pin, BUTTON_PRESS_MS);
}

void autoInput()
{
    uint32_t now = millis();

    if (game->gameState != lastState)
    {
        lastState = game->gameState;
        lastActionMs = now;
    }

    if (pressing)
    {
        if (now - pressStartMs >= pressDurationMs)
        {
            pressing = false;
        }
        return;
    }

    if (!autoEnabled())
    {
        return;
    }

    if (lastState == GameState::STAND_BY && now - lastActionMs >= AUTO_START_DELAY_MS)
    {
        // Hold both serve buttons for the demo gesture so the production
        // firmware enters two-AI demo mode. The alarm releases the simulated
        // buttons even while StandByState is polling the pins.
        const uint32_t holdMs =
            (uint32_t)game->configuration().demoHoldMs + DEMO_RELEASE_MARGIN_MS;
        beginHold(P1_BUTTON_PIN, holdMs);
        beginHold(P2_BUTTON_PIN, holdMs);
        pressing = true;
        pressStartMs = now;
        pressDurationMs = holdMs;
        lastActionMs = now;
    }
    else if (!demoMode() && lastState == GameState::MATCH_SERVE &&
             now - lastActionMs >= AUTO_SERVE_DELAY_MS)
    {
        // Fallback for a manually started two-player match with auto enabled.
        beginPress(P1_BUTTON_PIN);
        beginPress(P2_BUTTON_PIN);
        pressing = true;
        pressStartMs = now;
        pressDurationMs = PRESS_COOLDOWN_MS;
        lastActionMs = now;
    }
}

void autoPaddles()
{
    if (!autoEnabled() || !Paddle::attached)
    {
        return;
    }

    long ballY = game->ball->getY();
    long offset = 0;

    // While the shooter's paddle is subscribed to the ball Y, any offset would
    // feed back into the ball target. Keep the serve alignment neutral and add
    // variation only once the rally is running.
    if (game->gameState != GameState::MATCH_SERVE)
    {
        // Slow triangle wave, updated at 50 Hz to keep the float-free game
        // loop cheap. This makes the paddle aim slightly off center so the
        // return angles vary from rally to rally.
        static uint32_t lastOffsetMs = 0;
        static long waveOffset = 0;

        uint32_t now = millis();
        if (now - lastOffsetMs >= 20)
        {
            lastOffsetMs = now;

            uint32_t phase = now % 4000;
            long triangle = (phase < 2000)
                                ? (long)phase - 1000
                                : 3000 - (long)phase;

            waveOffset = (triangle * 110) / 1000;
        }

        offset = waveOffset;
    }

    const PongConfig &cfg = game->configuration();
    long target = constrain(ballY - (long)cfg.ballWidth + offset,
                            0L,
                            (long)cfg.paddleLimit);

    for (int i = 0; i < 2; i++)
    {
        // Let the production AI drive its own paddle(s), including both
        // paddles in demo mode.
        if (!game->isAiControlled(i))
        {
            Paddle::instances[i]->futureTarget = target;
        }
    }
}
} // namespace

void setup()
{
    Serial.begin(115200);
    delay(1000);

    initTrigTables();

    pinMode(AUTO_SWITCH_PIN, INPUT_PULLUP);

    // Use a shorter match in the simulator so games finish quickly.
    PongConfig config;
    config.winScore = 2;
    game = new Pong(config);

    // Wokwi simulates a single Cortex-M0+ core. Service the step IRQs on core
    // 0 instead of the production setup1()/loop1() pair.
    StepperBase::enablePioIrq();

    lastState = game->gameState;
    lastActionMs = millis();

    Serial.println("MechPong Wokwi simulation ready");
}

void loop()
{
    game->run();

    autoInput();
    autoPaddles();

    if (game->gameState != GameState::CALIBRATION)
    {
        Paddle::update();
    }

#if TELEMETRY_ENABLED
    game->updateTelemetry();
#endif

    // Lighting is compiled out in the Wokwi build, but keep the call here so
    // the single-core loop matches the production loop1() wiring.
    game->updateLights();

    // The PIO IRQ owns step timing, so the game loop does not need to poll at
    // kHz rates. Sleeping longer lets the Wokwi emulator idle between game
    // updates and keeps the simulated CPU/host load down.
    sleep_ms(5);
}
