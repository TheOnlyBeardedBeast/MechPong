#pragma once

class Ball;
class Paddle;
struct PongConfig;

/// @brief Shared stepper motion prediction used by collision handling and AI.
namespace MotionPredict
{
struct AxisMove
{
    float pos;   // steps
    float vel;   // steps/s, signed
    float vmax;  // steps/s, positive
    float accel; // steps/s^2, positive
    long target; // steps
};

/// @brief Advances a single stepper-like axis for at most 'seconds'.
/// @param move axis state to update
/// @param seconds time to simulate
/// @param done set to true when the target was reached
/// @return time actually simulated
float advanceAxis(AxisMove &move, float seconds, bool *done = nullptr);

/// @brief Ball Y at the moment its X axis reaches the paddle contact line.
/// @return false when the ball is not approaching contactX.
bool predictBallYAtContact(Ball *ball, long contactX, float *yOut,
                           const PongConfig &config);

/// @brief Ball Y after advancing the ball's motion for 'seconds'.
float predictBallY(Ball *ball, float seconds, const PongConfig &config);

/// @brief Paddle Y after advancing the paddle's motion for 'seconds'.
float predictPaddleY(Paddle *paddle, float seconds, const PongConfig &config);
} // namespace MotionPredict
