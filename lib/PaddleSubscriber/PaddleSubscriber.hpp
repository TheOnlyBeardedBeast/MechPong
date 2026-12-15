#pragma once

class PaddleSubscriber {
public:
    virtual ~PaddleSubscriber() = default;
    virtual void externalUpdateDirection(bool direction) = 0;
    virtual void externalStep(long step) = 0;
    virtual void clear() = 0;
    virtual void moveTo(long relative) = 0;
};
