
#ifndef UINTE_H
#define UINTE_H

#include "main.h"

class UIntegrator
{
private:
    float* valueToIntegrate = nullptr;
    float sampleTime = 0;
    bool constraintsEnabled = false;
    float lowerConstraint = 0;
    float upperConstraint = 0;
public:
    float prevValue = 0;
    float currValue = 0;

    float Total = 0;

    float integrate();
    // void tick();
    void setup(float* valToIntegrate, float sampleTimeUs);
    bool setConstraints(float lower, float upper);
    void clearConstraints();
    void reset();
};


extern UIntegrator integrator;

#endif // UINTE_H
