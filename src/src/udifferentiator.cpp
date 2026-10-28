#include "main.h"
#include "udifferentiator.h"

UDifferentiator differentiator;

float UDifferentiator::differentiate()
{
    // Store the previous value.
    prevValue = currValue;

    // Read the current input value.
    if (valueToDifferentiate != nullptr)
    {
        currValue = *valueToDifferentiate;
    }

    // Avoid division by zero if the sample time is invalid.
    if (sampleTime <= 0.0f)
    {
        return 0.0f;
    }

    // Backward finite difference:
    //
    //              x[k] - x[k-1]
    //     dx/dt = -----------------
    //                    Ts
    //
    return (currValue - prevValue) / sampleTime;
}

void UDifferentiator::setup(float* valToDifferentiate, float sampleTimeUs)
{
    valueToDifferentiate = valToDifferentiate;

    // Convert microseconds to seconds.
    sampleTime = sampleTimeUs * 1e-6f;

    // Initialize both samples to the current input value to avoid
    // an artificial derivative during the first call.
    if (valueToDifferentiate != nullptr)
    {
        currValue = *valueToDifferentiate;
        prevValue = currValue;
    }
}

void UDifferentiator::reset()
{
    prevValue = 0.0f;
    currValue = 0.0f;

    if (valueToDifferentiate != nullptr)
    {
        currValue = *valueToDifferentiate;
        prevValue = currValue;
    }
}