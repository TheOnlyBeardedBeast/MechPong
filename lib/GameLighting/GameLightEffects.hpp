#pragma once

#include <Configuration.hpp>

#if PONG_LIGHTING_ENABLED

#include <Arduino.h>
#include <FastLED.h>

#include "LedGradient.hpp"
#include "LedImpactWave.hpp"

// Drives the whole strip through a game's lighting states:
//
//   Booting: the machine is not playable yet; the whole strip is red.
//   Calibration: the whole strip is a static orange.
//   Idle:    the machine is playable but idle; shows the 3-colour circular
//            gradient (orange -> magenta -> azure -> orange) across the strip.
//            In IdleMode::Repeating the same circular gradient repeats several
//            times around the strip instead of spanning it once. When idle
//            animation is enabled the gradient travels around the loop.
//   Playing: a dim glow of the play colour (white by default, default 15%,
//            configurable). triggerBallHit() plays the impact wave on top of
//            the glow so the strip never goes black while the wave travels.
//            triggerGoal() strobes the full play colour a configurable number
//            of times (3 by default), alternating 100% brightness with the
//            dimmed glow, and finishes on the dimmed glow so the game that
//            continues after the goal resumes from the normal play look.
//
// Cooperative use (construct after FastLED.addLeds(), then render a state):
//   GameLightEffects effects(leds, kLedCount);
//   effects.setState(GameLightEffects::State::Booting);
//   // later, when the machine becomes playable:
//   effects.setState(GameLightEffects::State::Idle);
//   // when a game starts:
//   effects.setState(GameLightEffects::State::Playing);
//   // in loop():
//   effects.update(millis());
//   // on game events:
//   effects.triggerBallHit(hitLedIndex, millis());
//   effects.triggerGoal(millis());
class GameLightEffects {
 public:
  enum class State { Booting, Calibration, Idle, Playing };

  // Idle gradient layout.
  enum class IdleMode {
    FullStrip,  // one circular gradient spanning the whole strip
    Repeating,  // the circular gradient repeated idleRepeatCount() times
  };

  GameLightEffects(CRGB* leds, uint16_t ledCount,
                   CRGB playColor = CRGB::White,
                   uint8_t glowPercent = 15,
                   uint8_t goalBlinkCount = 3,
                   uint32_t goalBlinkIntervalMs = 150);

  // Switches lighting state and renders it immediately. Cancels any active
  // wave or goal strobe.
  void setState(State state);
  State state() const { return state_; }

  // Idle layout settings. Changes are applied immediately when in Idle.
  void setIdleMode(IdleMode mode);
  IdleMode idleMode() const { return idleMode_; }
  void setIdleRepeatCount(uint16_t count);  // clamped to at least 1
  uint16_t idleRepeatCount() const { return idleRepeatCount_; }
  // When enabled the idle gradient travels around the loop (see update()).
  void setIdleAnimated(bool animated);
  bool idleAnimated() const { return idleAnimated_; }
  // Travel speed in full gradient cycles per second (default 0.1 = 10 s).
  void setIdleAnimationSpeed(float cyclesPerSecond);
  float idleAnimationSpeed() const { return idleAnimationSpeed_; }

  // Play-state settings. Changes are applied immediately when the strip is
  // showing the play glow.
  void setPlayColor(CRGB color);
  void setGlowPercent(uint8_t percent);  // clamped to 0..100
  void setGoalBlinkCount(uint8_t count);
  void setGoalBlinkIntervalMs(uint32_t intervalMs);

  // Starts an impact wave from ledIndex on top of the play glow. Ignored
  // unless in Playing and no goal strobe is running.
  void triggerBallHit(uint16_t ledIndex, uint32_t nowMs);

  // Stops the wave and strobes the full play colour (100% brightness)
  // goalBlinkCount times, alternating with the dimmed play glow, ending on
  // the dimmed glow. Ignored unless in Playing.
  void triggerGoal(uint32_t nowMs);

  // Flashes the whole strip in color for durationMs, then resumes the idle
  // gradient. Ignored unless in Idle.
  void triggerBlink(CRGB color, uint32_t durationMs, uint32_t nowMs);

  // Advances the wave/strobe/idle animations. Call regularly with millis().
  void update(uint32_t nowMs);

 private:
  CRGB glowColor() const;
  CRGB waveBaseColor() const;
  void renderIdle();
  void updateIdleAnimation(uint32_t nowMs);
  void boostWaveBrightness();
  void restoreWaveBrightness();
  void showGlow();
  void showFullPlayColor();
  void showStrobeStep();
  void stopEffects();

  CRGB* leds_;
  uint16_t ledCount_;
  CRGB playColor_;
  uint8_t glowPercent_;
  uint8_t goalBlinkCount_;
  uint32_t goalBlinkIntervalMs_;

  State state_;
  IdleMode idleMode_;
  uint16_t idleRepeatCount_;
  bool idleAnimated_;
  float idleAnimationSpeed_;
  float idlePhase_;
  bool idleFrameRendered_;
  uint32_t idleLastFrameMs_;
  LedGradient gradient_;
  LedImpactWave wave_;

  bool strobeActive_;
  uint16_t strobePhase_;
  uint32_t strobeLastMs_;
  uint8_t savedBrightness_;
  bool waveBrightnessBoosted_;

  bool blinkActive_;
  uint32_t blinkStartMs_;
  uint32_t blinkDurationMs_;
  CRGB blinkColor_;
};

#endif  // PONG_LIGHTING_ENABLED
