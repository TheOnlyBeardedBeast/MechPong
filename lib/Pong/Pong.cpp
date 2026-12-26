#include "Pong.hpp"

#include "PongState.hpp"
#include "PongStates.hpp"
#include "StatusLed.hpp"

#include <Arduino.h>
#include <Configuration.hpp>
#include <Pulse.hpp>
#include <StepperEnable.hpp>
#include <Switch.hpp>

#if TELEMETRY_ENABLED
namespace
{
int16_t clampTelemetryPosition(long value)
{
    if (value > 32767L)
    {
        return 32767;
    }
    if (value < -32768L)
    {
        return -32768;
    }
    return static_cast<int16_t>(value);
}
} // namespace
#endif

Pong::Pong() : Pong(defaultPongConfig())
{
}

Pong::Pong(const PongConfig &config) : _config(config)
{
    PONG_TRACE("Pong ctor start");
    if (!this->_config.isValid())
    {
        this->_config = defaultPongConfig();
    }

    StatusLed::begin();
    StepperEnable::begin();
    Paddle::initialize();

    WavTrigger *sound = new WavTrigger();
    sound->start();
    PONG_TRACE("Pong sound started");

    uint stepOffset = (uint)pio_add_program(pio0, pulseProgram());
    PONG_TRACE("Pong PIO program added");

    const PongConfig &cfg = this->_config;

    this->ball = new Ball();
    this->ball->init(18, 19, 21, 20, &this->_config);
    this->ball->_xStepper->setCurrentPosition(-(long)cfg.ballWidthHalf());
#if defined(ARDUINO_WAVESHARE_RP2350B_PLUS_W)
    // RP2350B boards such as the Waveshare RP2350B-Plus-W expose GPIO40/41/42
    // on the Pico header positions used for GPIO26/27/28. Use the board macro
    // rather than PICO_RP2350A: the Arduino-Pico 4.x prebuilt config header
    // forces PICO_RP2350A=0 even when building for a standard Pico 2.
    this->ball->limitSwitchX = new Switch(40);
#else
    // GPIO 27 and 28 cant be used as input
    // The board freezes
    // Further information says 27 and 28 are reserved for external memory
    this->ball->limitSwitchX = new Switch(26);
#endif
    this->ball->limitSwitchY = new Switch(22);

    PONG_TRACE("Pong ball ready");
    this->ball->_xStepper->initStepPio(pio0, 0, stepOffset);
    this->ball->_yStepper->initStepPio(pio0, 1, stepOffset);

    // Hard travel targets. setCurrentPosition() is still allowed outside
    // these bounds so post-homing offsets can be represented.
    this->ball->_xStepper->setPositionLimits(0, cfg.gameplayAreaX);
    this->ball->_yStepper->setPositionLimits(0, cfg.gameplayAreaY);

    Paddle *paddle0 = new Paddle();
    paddle0->initializeStepper(4, 5, &this->_config);
    paddle0->initializeEncoder(1, 0);
    paddle0->_stepper->setCurrentPosition(-(long)cfg.ballWidth);
    paddle0->_stepper->initStepPio(pio0, 2, stepOffset);
    paddle0->_stepper->setPositionLimits(0, cfg.paddleLimit);
    paddle0->limitSwitch = new Switch(3);

    Switch *player0ButtonR = new Switch(2);
    Switch *player0ButtonL = new Switch(8);
    PongPlayer *player0 = new PongPlayer(paddle0, player0ButtonR, player0ButtonL);

    Paddle *paddle1 = new Paddle();
    paddle1->initializeStepper(10, 11, &this->_config);
    paddle1->initializeEncoder(14, 15);
    paddle1->_stepper->setCurrentPosition(-(long)cfg.ballWidth);
    paddle1->_stepper->initStepPio(pio0, 3, stepOffset);
    paddle1->_stepper->setPositionLimits(0, cfg.paddleLimit);
    paddle1->limitSwitch = new Switch(12);

    Switch *player1ButtonR = new Switch(13);
    Switch *player1ButtonL = new Switch(9);
    PongPlayer *player1 = new PongPlayer(paddle1, player1ButtonR, player1ButtonL);

    PONG_TRACE("Pong paddles ready");
    Paddle::instances[0] = paddle0;
    Paddle::instances[1] = paddle1;

    // begin() is idempotent: setup() already starts the strip red early and
    // claims the PIO0 state machines so FastLED uses PIO1. Keep the call here
    // for builds that construct Pong without that early setup path.
    GameLighting &lighting = gameLighting();
    lighting.begin();
    PONG_TRACE("Pong steppers and lighting ready");

    this->ctx.ball = this->ball;
    this->ctx.lighting = &lighting;
    this->ctx.players[0] = player0;
    this->ctx.players[1] = player1;
    this->ctx.sound = sound;
    this->ctx.config = &this->_config;
    this->ctx.score.setAddresses(this->_config.scoreDisplayIds);
    this->ctx.score.setWinScore(this->_config.winScore);
    this->ctx.score.renderAll();
    PONG_TRACE("Pong score rendered");

#if TELEMETRY_ENABLED
    // Serial1 (GP16 TX / GP17 RX) is dedicated to the Luckfox once the audio
    // and score displays run on the secondary Pico. This runs after
    // WavTrigger::start() so the telemetry baud rate wins.
    this->_telemetry.begin(TELEMETRY_RATE_HZ);
    this->ctx.telemetry = &this->_telemetry;
#endif

    this->state = &standByState();
    this->gameState = this->state->id();
    this->state->enter(this->ctx);
    PONG_TRACE("Pong ctor done");
}

bool Pong::isAiControlled(int side) const
{
    return this->ctx.isAiControlled(side);
}

bool Pong::applyConfiguration(const PongConfig &config)
{
    if (!config.isValid())
    {
        return false;
    }

    this->_config = config;

    if (this->ball != NULL)
    {
        this->ball->applyConfiguration();
    }

    for (int i = 0; i < 2; i++)
    {
        if (this->ctx.players[i] != NULL &&
            this->ctx.players[i]->paddle != NULL)
        {
            this->ctx.players[i]->paddle->applyConfiguration();
        }
    }

    // Forward updated display addresses and match length, then resend score.
    this->ctx.score.setAddresses(this->_config.scoreDisplayIds);
    this->ctx.score.setWinScore(this->_config.winScore);
    this->ctx.score.renderAll();

    return true;
}

void Pong::run()
{
    // Only standby is idle; any other state may move an axis.
    StepperEnable::setEnabled(this->gameState != GameState::STAND_BY,
                              this->_config.stepperEnableSettleMs);

    if (this->ctx.hasAi())
    {
        const GameState state = this->gameState;
        this->ctx.ai.update(this->ctx, state);
    }

    // Request the lighting state before running the state machine: standby
    // blocks while a button is held, and the strip must already be in the
    // idle look (not the red boot look) during that hold.
    gameLighting().requestGameState(this->gameState);

    PongState *next = this->state->run(this->ctx);

    if (next != NULL && next != this->state)
    {
        const GameState previous = this->gameState;
        this->state = next;
        this->gameState = next->id();
        this->ctx.emitEvent(TelemetryEvent::StateChanged,
                            static_cast<uint8_t>(this->gameState),
                            static_cast<uint16_t>(previous));
        next->enter(this->ctx);
        StepperEnable::setEnabled(this->gameState != GameState::STAND_BY,
                                  this->_config.stepperEnableSettleMs);
        gameLighting().requestGameState(this->gameState);
    }

    const uint32_t now = millis();

    // Drain any WAV Trigger replies so the UART receive buffer cannot fill up
    // while the game loop is busy. The library only reads available bytes.
    if (this->ctx.sound != NULL &&
        (uint32_t)(now - this->_lastSoundUpdateMs) >= 50u)
    {
        this->_lastSoundUpdateMs = now;
        this->ctx.sound->update();
    }

    StatusLed::update(this->gameState, this->ctx.hasAi(), now);
}

void Pong::updateTelemetry()
{
#if TELEMETRY_ENABLED
    if (this->ball == NULL || Paddle::instances[0] == NULL ||
        Paddle::instances[1] == NULL)
    {
        return;
    }

    const uint32_t now = time_us_32();

    if (this->_telemetry.sampleDue(now))
    {
        TelemetrySample sample;
        sample.timeUs = now;
        sample.ballX = clampTelemetryPosition(this->ball->getX());
        sample.ballY = clampTelemetryPosition(this->ball->getY());
        sample.paddle0 =
            clampTelemetryPosition(Paddle::instances[0]->getPosition());
        sample.paddle1 =
            clampTelemetryPosition(Paddle::instances[1]->getPosition());
        sample.state = static_cast<uint8_t>(this->gameState);
        this->_telemetry.publish(sample);
    }

    this->_telemetry.flush();
#endif
}

void Pong::updateLights()
{
    gameLighting().update(millis());
}
