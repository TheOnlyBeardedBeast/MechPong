#include <Configuration.hpp>

#if PONG_LIGHTING_ENABLED

#include "GameLightEffects.hpp"

#include <math.h>

namespace {

// Booting: the machine is not playable yet.
const CRGB kBootColor = CRGB::Red;

// Calibration: static orange strip.
const CRGB kCalibrationColor(255, 127, 0);

// Idle: 3-colour gradient spread across the whole strip.
constexpr uint8_t kIdleColorCount = 3;
const CRGB kIdleColors[kIdleColorCount] = {CRGB(255, 127, 0), CRGB::Magenta,
                                           CRGB(0, 127, 255)};

// Idle repeating mode: how many times the gradient repeats around the strip.
constexpr uint16_t kDefaultIdleRepeatCount = 4;

// Idle animation: full gradient cycles per second and minimum frame interval.
constexpr float kDefaultIdleAnimationSpeed = 0.125f;
constexpr uint32_t kIdleFrameIntervalMs = 16;

// Impact wave tuning for ball hits. Compared with the original settings the
// wave is wider (20 LEDs each way), has a much longer glowing tail (6 LEDs)
// and is rendered at full FastLED brightness while it plays so it stands out
// against the dim play glow. Only a few dozen LEDs are lit, so this stays
// well within the power budget.
constexpr float kImpactSpeedLedsPerSecond = 120.0f;
constexpr float kImpactTailLengthLeds = 6.0f;
constexpr uint16_t kImpactMaxDistanceLeds = 12;
constexpr uint32_t kImpactFrameIntervalMs = 16;
constexpr uint8_t kWaveBrightness = 255;

}  // namespace

GameLightEffects::GameLightEffects(CRGB* leds, uint16_t ledCount, CRGB playColor,
                                   uint8_t glowPercent, uint8_t goalBlinkCount,
                                   uint32_t goalBlinkIntervalMs)
    : leds_(leds),
      ledCount_(ledCount),
      playColor_(playColor),
      glowPercent_(glowPercent > 100 ? 100 : glowPercent),
      goalBlinkCount_(goalBlinkCount),
      goalBlinkIntervalMs_(goalBlinkIntervalMs),
      state_(State::Booting),
      idleMode_(IdleMode::FullStrip),
      idleRepeatCount_(kDefaultIdleRepeatCount),
      idleAnimated_(true),
      idleAnimationSpeed_(kDefaultIdleAnimationSpeed),
      idlePhase_(0.0f),
      idleFrameRendered_(false),
      idleLastFrameMs_(0),
      gradient_(leds, ledCount, kIdleColors, kIdleColorCount),
      wave_(leds, ledCount, playColor, kImpactSpeedLedsPerSecond,
            kImpactTailLengthLeds, kImpactMaxDistanceLeds,
            kImpactFrameIntervalMs),
      strobeActive_(false),
      strobePhase_(0),
      strobeLastMs_(0),
      savedBrightness_(0),
      waveBrightnessBoosted_(false),
      blinkActive_(false),
      blinkStartMs_(0),
      blinkDurationMs_(0),
      blinkColor_(CRGB::White) {
  wave_.setBaseColor(glowColor());
}

void GameLightEffects::setState(State state) {
  state_ = state;
  stopEffects();

  switch (state) {
    case State::Booting:
      fill_solid(leds_, ledCount_, kBootColor);
      FastLED.show();
      break;
    case State::Calibration:
      fill_solid(leds_, ledCount_, kCalibrationColor);
      FastLED.show();
      break;
    case State::Idle:
      idlePhase_ = 0.0f;
      idleFrameRendered_ = false;
      renderIdle();
      break;
    case State::Playing:
      wave_.setColor(playColor_);
      showGlow();
      break;
  }
}

void GameLightEffects::setIdleMode(IdleMode mode) {
  idleMode_ = mode;
  if (state_ == State::Idle) {
    setState(State::Idle);
  }
}

void GameLightEffects::setIdleRepeatCount(uint16_t count) {
  idleRepeatCount_ = count == 0 ? 1 : count;
  if (state_ == State::Idle && idleMode_ == IdleMode::Repeating) {
    setState(State::Idle);
  }
}

void GameLightEffects::setIdleAnimated(bool animated) {
  idleAnimated_ = animated;
  idleFrameRendered_ = false;
  if (!animated) {
    idlePhase_ = 0.0f;
  }
  if (state_ == State::Idle) {
    renderIdle();
  }
}

void GameLightEffects::setIdleAnimationSpeed(float cyclesPerSecond) {
  idleAnimationSpeed_ = cyclesPerSecond < 0.0f ? 0.0f : cyclesPerSecond;
}

void GameLightEffects::setPlayColor(CRGB color) {
  playColor_ = color;
  wave_.setColor(color);
  wave_.setBaseColor(waveBaseColor());
  if (state_ == State::Playing && !strobeActive_ && !wave_.isActive()) {
    showGlow();
  }
}

void GameLightEffects::setGlowPercent(uint8_t percent) {
  glowPercent_ = percent > 100 ? 100 : percent;
  wave_.setBaseColor(waveBaseColor());
  if (state_ == State::Playing && !strobeActive_ && !wave_.isActive()) {
    showGlow();
  }
}

void GameLightEffects::setGoalBlinkCount(uint8_t count) {
  goalBlinkCount_ = count;
}

void GameLightEffects::setGoalBlinkIntervalMs(uint32_t intervalMs) {
  goalBlinkIntervalMs_ = intervalMs;
}

void GameLightEffects::triggerBallHit(uint16_t ledIndex, uint32_t nowMs) {
  if (state_ != State::Playing || strobeActive_) {
    return;
  }
  boostWaveBrightness();
  wave_.setColor(playColor_);
  wave_.setBaseColor(waveBaseColor());
  wave_.trigger(ledIndex, nowMs);
}

void GameLightEffects::triggerGoal(uint32_t nowMs) {
  if (state_ != State::Playing) {
    return;
  }
  wave_.cancel();
  restoreWaveBrightness();
  wave_.setBaseColor(CRGB::Black);

  strobePhase_ = 0;
  strobeLastMs_ = nowMs;
  strobeActive_ = goalBlinkCount_ > 0;
  if (strobeActive_) {
    showFullPlayColor();
  } else {
    showGlow();
  }
}

void GameLightEffects::triggerBlink(CRGB color, uint32_t durationMs,
                                    uint32_t nowMs) {
  if (state_ != State::Idle) {
    return;
  }

  blinkActive_ = true;
  blinkStartMs_ = nowMs;
  blinkDurationMs_ = durationMs == 0 ? 1u : durationMs;
  blinkColor_ = color;
  fill_solid(leds_, ledCount_, blinkColor_);
  FastLED.show();
}

void GameLightEffects::update(uint32_t nowMs) {
  if (state_ == State::Idle) {
    if (blinkActive_) {
      if (static_cast<uint32_t>(nowMs - blinkStartMs_) >= blinkDurationMs_) {
        blinkActive_ = false;
        idleFrameRendered_ = true;
        idleLastFrameMs_ = nowMs;
        renderIdle();
      }
      return;
    }
    updateIdleAnimation(nowMs);
    return;
  }
  if (state_ != State::Playing) {
    return;
  }

  if (strobeActive_) {
    if (static_cast<uint32_t>(nowMs - strobeLastMs_) >= goalBlinkIntervalMs_) {
      strobeLastMs_ += goalBlinkIntervalMs_;
      ++strobePhase_;
      const uint16_t totalPhases = static_cast<uint16_t>(goalBlinkCount_) * 2u;
      // The last phase is the dimmed glow, which the strip stays on while
      // the game continues after the goal.
      if (strobePhase_ + 1u >= totalPhases) {
        strobeActive_ = false;
        showGlow();
      } else {
        showStrobeStep();
      }
    }
    return;
  }

  if (wave_.isActive()) {
    wave_.update(nowMs);
    if (!wave_.isActive()) {
      restoreWaveBrightness();
      showGlow();
    }
  }
}

CRGB GameLightEffects::glowColor() const {
  CRGB color = playColor_;
  const uint16_t level =
      (static_cast<uint16_t>(glowPercent_) * 255u + 50u) / 100u;
  color.nscale8_video(static_cast<uint8_t>(level));
  return color;
}

void GameLightEffects::renderIdle() {
  // Keeps the FullStrip repeat count as currently tuned (4).
  gradient_.setRepeats(idleMode_ == IdleMode::Repeating ? idleRepeatCount_ : 4);
  gradient_.setPhase(idlePhase_);
  gradient_.show();
}

void GameLightEffects::updateIdleAnimation(uint32_t nowMs) {
  if (!idleAnimated_) {
    return;
  }
  if (idleFrameRendered_ &&
      static_cast<uint32_t>(nowMs - idleLastFrameMs_) < kIdleFrameIntervalMs) {
    return;
  }
  if (idleFrameRendered_) {
    const uint32_t elapsedMs =
        static_cast<uint32_t>(nowMs - idleLastFrameMs_);
    idlePhase_ += (static_cast<float>(elapsedMs) / 1000.0f) *
                  idleAnimationSpeed_;
    idlePhase_ -= floorf(idlePhase_);
  }
  idleFrameRendered_ = true;
  idleLastFrameMs_ = nowMs;
  renderIdle();
}

void GameLightEffects::showGlow() {
  fill_solid(leds_, ledCount_, glowColor());
  FastLED.show();
}

void GameLightEffects::showFullPlayColor() {
  fill_solid(leds_, ledCount_, playColor_);
  FastLED.show();
}

void GameLightEffects::showStrobeStep() {
  // Phase 0 is the first blink at 100% play colour; odd phases switch back to
  // the dimmed play glow between blinks.
  if ((strobePhase_ % 2u) == 0u) {
    showFullPlayColor();
  } else {
    showGlow();
  }
}

CRGB GameLightEffects::waveBaseColor() const {
  CRGB base = glowColor();
  if (!waveBrightnessBoosted_ || savedBrightness_ >= kWaveBrightness) {
    return base;
  }
  // The wave renders with FastLED brightness raised, which would brighten the
  // dim base too. Scale the base buffer down so its final output matches the
  // configured glow at the saved (normal) brightness.
  const uint16_t scale =
      (static_cast<uint16_t>(savedBrightness_) * 256u + kWaveBrightness / 2u) /
      kWaveBrightness;
  base.nscale8(static_cast<uint8_t>(scale > 255 ? 255 : scale));
  return base;
}

void GameLightEffects::boostWaveBrightness() {
  if (!waveBrightnessBoosted_) {
    savedBrightness_ = FastLED.getBrightness();
    waveBrightnessBoosted_ = true;
  }
  FastLED.setBrightness(kWaveBrightness);
}

void GameLightEffects::restoreWaveBrightness() {
  if (waveBrightnessBoosted_) {
    FastLED.setBrightness(savedBrightness_);
    waveBrightnessBoosted_ = false;
  }
}

void GameLightEffects::stopEffects() {
  wave_.cancel();
  restoreWaveBrightness();
  wave_.setBaseColor(CRGB::Black);
  strobeActive_ = false;
  blinkActive_ = false;
}

#endif  // PONG_LIGHTING_ENABLED
