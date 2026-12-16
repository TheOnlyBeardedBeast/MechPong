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
constexpr int AUTO_SWITCH_PIN = 6;

constexpr uint32_t BUTTON_PRESS_MS = 120;
constexpr uint32_t PRESS_COOLDOWN_MS = 220;

constexpr uint32_t AUTO_START_DELAY_MS = 3000;
constexpr uint32_t AUTO_SERVE_DELAY_MS = 1200;

GameState lastState = GameState::STAND_BY;
uint32_t lastActionMs = 0;
uint32_t pressStartMs = 0;
bool pressing = false;

bool autoEnabled()
{
    // Slide switch to GND: left = auto, right = use the encoders.
    return digitalRead(AUTO_SWITCH_PIN) == LOW;
}

int64_t releaseButton(alarm_id_t id, void *user_data)
{
    (void)id;
    uint pin = (uint)(uintptr_t)user_data;

    gpio_set_dir(pin, GPIO_IN);
    gpio_pull_up(pin);

    return 0;
}

void beginPress(int pin)
{
    // The Switch objects configured the pin as an input with a pull-up. Drive
    // it low for a moment to simulate a button press; an alarm restores the
    // input even while the game state machine is blocking in sleep_ms().
    gpio_put(pin, 0);
    gpio_set_dir(pin, GPIO_OUT);
    add_alarm_in_ms(BUTTON_PRESS_MS, releaseButton, (void *)(uintptr_t)pin, false);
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
        if (now - pressStartMs >= PRESS_COOLDOWN_MS)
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
        // Either player's button starts a match; pressing both covers the
        // randomly selected shooter when the serve state is reached.
        beginPress(P1_BUTTON_PIN);
        beginPress(P2_BUTTON_PIN);
        pressing = true;
        pressStartMs = now;
        lastActionMs = now;
    }
    else if (lastState == GameState::MATCH_SERVE && now - lastActionMs >= AUTO_SERVE_DELAY_MS)
    {
        beginPress(P1_BUTTON_PIN);
        beginPress(P2_BUTTON_PIN);
        pressing = true;
        pressStartMs = now;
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
        // Let the production AI drive its own paddle.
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

    // The PIO IRQ owns step timing, so the game loop does not need to poll at
    // kHz rates. Sleeping longer lets the Wokwi emulator idle between game
    // updates and keeps the simulated CPU/host load down.
    sleep_ms(5);
}
