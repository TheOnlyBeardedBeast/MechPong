#pragma once

/// @brief Shared enable/disable control for all stepper motor drivers.
///
/// All MechPong drivers share one active-level enable line on
/// STEPPER_ENABLE_PIN. Drivers are disabled while the machine is idle in
/// standby, and enabled for calibration, centering, and matches.
namespace StepperEnable
{
/// @brief Configure the enable pin and leave the drivers disabled.
void begin();

/// @brief Enable or disable the stepper drivers.
///
/// Enabling waits STEPPER_ENABLE_SETTLE_MS so the drivers are ready before
/// the next step command. Calling with the current state is a no-op.
void setEnabled(bool enabled);

/// @brief Current commanded enable state.
bool isEnabled();
} // namespace StepperEnable
