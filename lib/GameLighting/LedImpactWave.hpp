#pragma once

#include <Configuration.hpp>

#if PONG_LIGHTING_ENABLED

#include <Arduino.h>
#include <FastLED.h>

// Expanding circular "impact" wave for a strip arranged around an arena.
//
// trigger() starts the effect at a zero-based LED index. The light expands in
// both directions from that LED with a fading tail, wraps seamlessly between
// the last and first LED, stops at maxDistanceLeds, and fades back to black.
//
// Cooperative use:
//   LedImpactWave wave(leds, kLedCount, CRGB::White);
//   wave.trigger(hitIndex, millis());
//   // call regularly in loop():
//   wave.update(millis());
class LedImpactWave {
 public:
  // speedLedsPerSecond: how fast each wave front travels along the strip.
  // tailLengthLeds:    e-folding length of the glow trailing behind the front.
  // maxDistanceLeds:   how many LEDs from the hit point the wave may reach in
  //                    each direction. 0 (or more than half the strip) lets it
  //                    travel all the way around to the opposite side.
  // frameIntervalMs:   minimum time between rendered frames.
  LedImpactWave(CRGB* leds, uint16_t ledCount, CRGB color,
                float speedLedsPerSecond = 80.0f,
                float tailLengthLeds = 14.0f,
                uint16_t maxDistanceLeds = 0,
                uint32_t frameIntervalMs = 16);

  // Starts (or restarts) the wave at zero-based ledIndex and renders the
  // first frame immediately. Does nothing if ledIndex is out of range.
  void trigger(uint16_t ledIndex, uint32_t nowMs);

  // Advances the animation without blocking. Call regularly with millis().
  // Returns true when the strip was updated.
  bool update(uint32_t nowMs);

  // Stops the animation without changing the LED buffer. The caller takes
  // over the strip again (e.g. to show a static command).
  void cancel();

  // Changes the wave colour for the next rendered frame.
  void setColor(CRGB color) { color_ = color; }

  // Colour added underneath the wave on every LED, so the strip never goes
  // dark while the wave plays. The wave also leaves the strip in this colour
  // when it ends. Default is black (wave fades to black as before).
  void setBaseColor(CRGB baseColor) { baseColor_ = baseColor; }

  bool isActive() const { return active_; }

 private:
  uint16_t circularDistance(uint16_t a, uint16_t b) const;
  void render(uint32_t elapsedMs);

  CRGB* leds_;
  uint16_t ledCount_;
  CRGB color_;
  CRGB baseColor_;
  float speedLedsPerSecond_;
  float tailLengthLeds_;
  uint16_t maxDistanceLeds_;
  uint32_t frameIntervalMs_;
  uint32_t durationMs_;
  uint16_t origin_;
  uint32_t startMs_;
  uint32_t lastFrameMs_;
  bool active_;
  bool frameRendered_;
};

#endif  // PONG_LIGHTING_ENABLED
