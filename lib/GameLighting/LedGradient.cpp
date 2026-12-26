#include <Configuration.hpp>

#if PONG_LIGHTING_ENABLED

#include "LedGradient.hpp"

#include <math.h>

namespace {

uint8_t clampColorCount(size_t count) {
  return static_cast<uint8_t>(count > LedGradient::kMaxColors
                                  ? LedGradient::kMaxColors
                                  : count);
}

}  // namespace

LedGradient::LedGradient(CRGB* leds, uint16_t ledCount, const CRGB* colors,
                         uint8_t colorCount)
    : leds_(leds), ledCount_(ledCount), colorCount_(0), repeats_(1), phase_(0.0f) {
  setColors(colors, colorCount);
}

LedGradient::LedGradient(CRGB* leds, uint16_t ledCount,
                         std::initializer_list<CRGB> colors)
    : LedGradient(leds, ledCount, colors.begin(), clampColorCount(colors.size())) {}

void LedGradient::setColors(const CRGB* colors, uint8_t colorCount) {
  if (colors == nullptr || colorCount == 0) {
    colors_[0] = CRGB::Black;
    colorCount_ = 1;
    return;
  }

  colorCount_ = colorCount > kMaxColors ? kMaxColors : colorCount;
  for (uint8_t i = 0; i < colorCount_; ++i) {
    colors_[i] = colors[i];
  }
}

void LedGradient::setColors(std::initializer_list<CRGB> colors) {
  setColors(colors.begin(), clampColorCount(colors.size()));
}

void LedGradient::setRepeats(uint16_t repeats) {
  repeats_ = repeats == 0 ? 1 : repeats;
}

void LedGradient::setPhase(float phase) {
  phase_ = phase - floorf(phase);
}

void LedGradient::show() {
  render();
  FastLED.show();
}

void LedGradient::render() {
  if (leds_ == nullptr || ledCount_ == 0) {
    return;
  }

  if (colorCount_ == 1 || ledCount_ == 1) {
    fill_solid(leds_, ledCount_, colors_[0]);
    return;
  }

  const float ledsPerCycle = static_cast<float>(ledCount_) / repeats_;
  for (uint16_t i = 0; i < ledCount_; ++i) {
    // Position inside one circular cycle, in [0, 1), shifted by the phase so
    // changing the phase makes the gradient travel around the loop.
    float cyclePos = static_cast<float>(i) / ledsPerCycle + phase_;
    cyclePos -= floorf(cyclePos);

    // Position in colour-stop units around the cycle, e.g. for 3 colours:
    // 0.0 = first colour, 1/3 = second, 2/3 = third, wrapping back to the
    // first at 1.0.
    const float stopPos = cyclePos * static_cast<float>(colorCount_);
    const uint8_t stopIndex = static_cast<uint8_t>(stopPos);
    const uint8_t stop = static_cast<uint8_t>(stopIndex % colorCount_);
    const uint8_t nextStop =
        static_cast<uint8_t>((stop + 1u) % colorCount_);
    const float frac = stopPos - static_cast<float>(stopIndex);

    // At the wrap the blend runs from the last colour back to the first.
    const uint8_t amount = static_cast<uint8_t>(frac * 255.0f + 0.5f);
    leds_[i] = blend(colors_[stop], colors_[nextStop], amount);
  }
}

#endif  // PONG_LIGHTING_ENABLED
