
#ifndef UINTE_H
#define UINTE_H

#include "main.h"

class UIntegrator
{
private:
    float* valueToIntegrate = nullptr;
    float sampleTime = 0;
public:
    float prevValue = 0;
    float currValue = 0;

    float Total = 0;

    float integrate();
    void tick();
    void setup(float* valToIntegrate, float sampleTimeUs);
    void reset();
};


extern UIntegrator integrator;

#endif // UINTE_H
