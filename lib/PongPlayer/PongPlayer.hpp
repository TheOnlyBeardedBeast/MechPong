#pragma once

#include <Paddle.hpp>
#include <Switch.hpp>

class PongPlayer
{
public:
    Paddle *paddle;
    Switch *shootButtonR;
    Switch *shootButtonL;

    PongPlayer(Paddle *paddle, Switch *shootButtonR, Switch *shootButtonL);

    /// @brief True when at least one serve button is configured.
    bool hasShootButton() const
    {
        return shootButtonR != nullptr || shootButtonL != nullptr;
    }

    /// @brief True when either serve button is currently pressed.
    ///
    /// Both buttons are equivalent, so left- and right-handed players can use
    /// whichever button is convenient.
    bool isShootButtonPressed() const
    {
        return (shootButtonR != nullptr && shootButtonR->isClicked()) ||
               (shootButtonL != nullptr && shootButtonL->isClicked());
    }
};