#pragma once

#include <Configuration.hpp>

#if PONG_LIGHTING_ENABLED

#include <Arduino.h>
#include <FastLED.h>

#include <initializer_list>

// Lights the strip with a circular gradient: the colours are spaced evenly
// around the loop, and the last colour blends back into the first across the
// wrap between the final LED and LED 0, so there is no hard jump at the seam.
//
// With colours orange -> magenta -> azure the stops sit at 0, 1/3 and 2/3 of
// the strip, and the last third blends from azure back to orange.
//
// Example (orange -> magenta -> azure):
//   LedGradient gradient(leds, kLedCount,
//                        {CRGB(255, 127, 0), CRGB::Magenta, CRGB(0, 127, 255)});
//   gradient.show();
//
// setRepeats(n) makes the gradient repeat n times around the strip instead of
// spanning the whole strip once; each repeat is still a full circular cycle.
class LedGradient {
 public:
  // Maximum number of colours a single gradient can hold.
  static constexpr uint8_t kMaxColors = 8;

  LedGradient(CRGB* leds, uint16_t ledCount, const CRGB* colors,
              uint8_t colorCount);
  LedGradient(CRGB* leds, uint16_t ledCount,
              std::initializer_list<CRGB> colors);

  // Replaces the gradient's colours (clamped to kMaxColors). Does not redraw;
  // call show() afterwards.
  void setColors(const CRGB* colors, uint8_t colorCount);
  void setColors(std::initializer_list<CRGB> colors);

  // Number of full gradient cycles around the strip. 1 = one circular
  // gradient spanning the whole strip; 0 is treated as 1.
  void setRepeats(uint16_t repeats);
  uint16_t repeats() const { return repeats_; }

  // Shifts the pattern around the loop by phase cycles (0..1 = one full
  // turn; fractional values wrap). Used to animate the gradient.
  void setPhase(float phase);
  float phase() const { return phase_; }

  uint8_t colorCount() const { return colorCount_; }

  // Writes the gradient into the LED buffer and pushes it to the strip.
  void show();

 private:
  void render();

  CRGB* leds_;
  uint16_t ledCount_;
  CRGB colors_[kMaxColors];
  uint8_t colorCount_;
  uint16_t repeats_;
  float phase_;
};

#endif  // PONG_LIGHTING_ENABLED
