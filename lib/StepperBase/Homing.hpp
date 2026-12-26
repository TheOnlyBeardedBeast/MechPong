#pragma once

#include <stdint.h>

struct PongConfig;
class StepperBase;
class Switch;

/// @brief Multi-pass endstop homing shared by ball axes and paddles.
namespace Homing
{
struct Axis
{
    StepperBase *stepper;
    Switch *limitSwitch;
    // -1 homes toward the minimum end, +1 toward the maximum end.
    int8_t direction = -1;
};

/// @brief Homes one or more independent axes toward their limit switches.
///
/// Each axis seeks in its configured direction (-1 toward the minimum end,
/// +1 toward the maximum end). Like a 3D printer endstop calibration, each
/// axis makes three approaches:
///   1. fast seek at calibrationSpeed (rough position);
///   2. back off calibrationBackoffSteps, then seek at
///      calibrationSpeedMedium;
///   3. back off again, then seek at calibrationSpeedFine for the final
///      position.
///
/// An axis stops stepping as soon as its switch triggers. During each backoff
/// the axis first moves until its switch releases (bounded to four times the
/// configured backoff distance so a stuck switch fails fast), then retracts
/// the configured backoff distance. All speeds are set to 0 on failure.
///
/// @return false if the sequence exceeds calibrationTimeoutMs or the inputs
/// are invalid.
bool homeAxes(Axis *axes, uint8_t count, const PongConfig &config);
} // namespace Homing
