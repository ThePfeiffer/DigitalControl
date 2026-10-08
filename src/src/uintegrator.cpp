#include "main.h"
#include "uintegrator.h"

UIntegrator integrator;

float UIntegrator::integrate(){
    float result = sampleTime * (currValue + prevValue) / 2.0f;
    Total = Total + result;
    return Total;
}


void UIntegrator::tick(){
    prevValue = currValue;
    if (valueToIntegrate != nullptr){
        currValue = *valueToIntegrate;
    }
}

void UIntegrator::setup(float * valToIntegrate, float sampleTimeUs){
    valueToIntegrate = valToIntegrate;
    sampleTime = sampleTimeUs * 1e-6f;

    if (valueToIntegrate != nullptr){
        currValue = *valueToIntegrate;
        prevValue = currValue;
    }
}

void UIntegrator::reset(){
    Total = 0;
    prevValue = 0;
    currValue = 0;
}