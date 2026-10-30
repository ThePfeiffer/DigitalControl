#include "main.h"
#include "uintegrator.h"

UIntegrator integrator;

float UIntegrator::integrate(){
    // update integrator values
    prevValue = currValue;
    if (valueToIntegrate != nullptr){
        currValue = *valueToIntegrate;
    }

    float result = sampleTime * (currValue + prevValue) / 2.0f;
    Total = Total + result;

    if (constraintsEnabled){
        if (Total < lowerConstraint){
            Total = lowerConstraint;
        } else if (Total > upperConstraint){
            Total = upperConstraint;
        }
    }
    return Total;
}


// void UIntegrator::tick(){
//     prevValue = currValue;
//     if (valueToIntegrate != nullptr){
//         currValue = *valueToIntegrate;
//     }
// }

void UIntegrator::setup(float * valToIntegrate, float sampleTimeUs){
    valueToIntegrate = valToIntegrate;
    sampleTime = sampleTimeUs * 1e-6f;

    if (valueToIntegrate != nullptr){
        currValue = *valueToIntegrate;
        prevValue = currValue;
    }
}

bool UIntegrator::setConstraints(float lower, float upper){
    if (lower > upper){
        return false;
    }

    lowerConstraint = lower;
    upperConstraint = upper;
    constraintsEnabled = true;

    if (Total < lowerConstraint){
        Total = lowerConstraint;
    } else if (Total > upperConstraint){
        Total = upperConstraint;
    }

    return true;
}

void UIntegrator::clearConstraints(){
    constraintsEnabled = false;
}

void UIntegrator::reset(){
    Total = 0;
    prevValue = 0;
    currValue = 0;
    
    if (constraintsEnabled){
        if (Total < lowerConstraint){
            Total = lowerConstraint;
        } else if (Total > upperConstraint){
            Total = upperConstraint;
        }
    }
}