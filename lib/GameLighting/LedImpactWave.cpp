#include <Configuration.hpp>

#if PONG_LIGHTING_ENABLED

#include "LedImpactWave.hpp"

#include <math.h>

namespace {

// Number of tail lengths the wave travels after reaching the far side before
// the animation ends. exp(-5) leaves under 1% brightness.
constexpr float kTailLengthsBeforeEnd = 5.0f;

// Brief global fade at the very end so the last lit pixels vanish smoothly.
constexpr uint32_t kEndFadeMs = 200;

}  // namespace

LedImpactWave::LedImpactWave(CRGB* leds, uint16_t ledCount, CRGB color,
                             float speedLedsPerSecond, float tailLengthLeds,
                             uint16_t maxDistanceLeds, uint32_t frameIntervalMs)
    : leds_(leds),
      ledCount_(ledCount),
      color_(color),
      baseColor_(CRGB::Black),
      speedLedsPerSecond_(speedLedsPerSecond > 0.0f ? speedLedsPerSecond : 1.0f),
      tailLengthLeds_(tailLengthLeds > 0.0f ? tailLengthLeds : 1.0f),
      maxDistanceLeds_(0),
      frameIntervalMs_(frameIntervalMs),
      durationMs_(0),
      origin_(0),
      startMs_(0),
      lastFrameMs_(0),
      active_(false),
      frameRendered_(false) {
  // The fastest point to reach is the opposite side of the strip; a configured
  // maximum distance can only reduce how far the wave travels from the hit.
  const uint16_t halfRing = static_cast<uint16_t>(ledCount_ / 2u);
  maxDistanceLeds_ = (maxDistanceLeds == 0 || maxDistanceLeds > halfRing)
                         ? halfRing
                         : maxDistanceLeds;

  const float endRadius =
      static_cast<float>(maxDistanceLeds_) + tailLengthLeds_ * kTailLengthsBeforeEnd;
  durationMs_ = static_cast<uint32_t>((endRadius / speedLedsPerSecond_) * 1000.0f) + 1u;
}

void LedImpactWave::trigger(uint16_t ledIndex, uint32_t nowMs) {
  if (ledCount_ == 0 || ledIndex >= ledCount_) {
    return;
  }

  origin_ = ledIndex;
  startMs_ = nowMs;
  lastFrameMs_ = nowMs;
  active_ = true;
  frameRendered_ = false;

  // Render the first frame now so the hit is visible immediately.
  update(nowMs);
}

bool LedImpactWave::update(uint32_t nowMs) {
  if (!active_) {
    return false;
  }

  const uint32_t elapsedMs = static_cast<uint32_t>(nowMs - startMs_);
  if (elapsedMs >= durationMs_) {
    active_ = false;
    fill_solid(leds_, ledCount_, baseColor_);
    FastLED.show();
    return true;
  }

  if (frameRendered_ &&
      static_cast<uint32_t>(nowMs - lastFrameMs_) < frameIntervalMs_) {
    return false;
  }

  frameRendered_ = true;
  lastFrameMs_ = nowMs;
  render(elapsedMs);
  FastLED.show();
  return true;
}

void LedImpactWave::cancel() {
  active_ = false;
}

uint16_t LedImpactWave::circularDistance(uint16_t a, uint16_t b) const {
  // Shortest distance around the loop, so the wave crosses the strip ends.
  const uint16_t diff = (a >= b) ? static_cast<uint16_t>(a - b)
                                 : static_cast<uint16_t>(b - a);
  const uint16_t otherWay = static_cast<uint16_t>(ledCount_ - diff);
  return diff < otherWay ? diff : otherWay;
}

void LedImpactWave::render(uint32_t elapsedMs) {
  const float radius =
      (static_cast<float>(elapsedMs) * speedLedsPerSecond_) / 1000.0f;

  float endFade = 1.0f;
  const uint32_t remainingMs = durationMs_ - elapsedMs;
  if (remainingMs < kEndFadeMs) {
    endFade = static_cast<float>(remainingMs) / static_cast<float>(kEndFadeMs);
  }

  for (uint16_t i = 0; i < ledCount_; ++i) {
    const float distance = static_cast<float>(circularDistance(origin_, i));
    const float passed = radius - distance;  // > 0 once the front passed LED i

    uint8_t level = 0;
    if (distance <= static_cast<float>(maxDistanceLeds_) && passed >= 0.0f) {
      float intensity = expf(-passed / tailLengthLeds_) * endFade;
      if (intensity > 1.0f) {
        intensity = 1.0f;
      }
      level = static_cast<uint8_t>(intensity * 255.0f + 0.5f);
    }

    leds_[i] = color_;
    leds_[i].nscale8_video(level);
    leds_[i] += baseColor_;  // Saturating add keeps the background visible.
  }
}

#endif  // PONG_LIGHTING_ENABLED
