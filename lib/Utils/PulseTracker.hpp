#pragma once
#include <Arduino.h>

class PulseTracker {
public:
    static constexpr uint8_t WINDOW_SIZE = 16;

    PulseTracker()
        : pulseIdx(0), filled(0), last_pulse_time(0), pulseSum(0)
    {
        for (int i = 0; i < WINDOW_SIZE; ++i) pulse_history[i] = 0;
    }

    // Call this to update last pulse time
    void setPulseTime(uint32_t now) {
        last_pulse_time = now;
    }

    // Clear the moving-average window while keeping the timestamp.
    void resetWindow() {
        for (int i = 0; i < WINDOW_SIZE; ++i) pulse_history[i] = 0;
        pulseIdx = 0;
        filled = 0;
        pulseSum = 0;
    }

    // Clear the window and forget the timestamp, so the next pulse only
    // re-seeds the time reference and is not counted.
    void reset() {
        resetWindow();
        last_pulse_time = 0;
    }

    // Clear the window and set a new time reference.
    void reset(uint32_t now) {
        resetWindow();
        last_pulse_time = now;
    }

    // Call this when a new pulse arrives; returns moving average
    uint32_t addPulse(uint32_t dt) {
        if (filled < WINDOW_SIZE) {
            // Still filling the window; average only over real samples.
            pulse_history[pulseIdx] = dt;
            pulseSum += dt;
            ++filled;
        } else {
            // Remove old value from sum
            pulseSum -= pulse_history[pulseIdx];

            // Store new value
            pulse_history[pulseIdx] = dt;
            pulseSum += dt;
        }

        // Increment index (wrap around WINDOW_SIZE)
        pulseIdx = (pulseIdx + 1) & (WINDOW_SIZE - 1);

        // Return moving average over the filled samples
        return pulseSum / filled;
    }

    uint32_t getLastPulseTime() const
    {
        return this->last_pulse_time;
    }

private:
    uint32_t pulse_history[WINDOW_SIZE];
    uint8_t pulseIdx;
    uint8_t filled;
    uint32_t last_pulse_time;
    uint32_t pulseSum;
};
