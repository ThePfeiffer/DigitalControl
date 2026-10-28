#ifndef UDIF_H
#define UDIF_H

#include "main.h"

class UDifferentiator
{
private:
    float* valueToDifferentiate = nullptr;
    float sampleTime = 0.0f;

public:
    float prevValue = 0.0f;
    float currValue = 0.0f;

    float differentiate();

    void setup(float* valToDifferentiate, float sampleTimeUs);
    void reset();
};

extern UDifferentiator differentiator;

#endif // UDIF_H