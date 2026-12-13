#pragma once

#include <GameState.hpp>

class PongContext;

/// @brief One logical state of the game.
///
/// run() advances the state and returns the next state, or NULL to stay in
/// the current state. enter() is called when the state becomes active.
class PongState
{
public:
    virtual ~PongState() = default;

    virtual GameState id() const = 0;
    virtual void enter(PongContext &ctx) { (void)ctx; }
    virtual PongState *run(PongContext &ctx) = 0;
};
