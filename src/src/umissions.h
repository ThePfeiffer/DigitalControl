#ifndef UMIS_h
#define UMIS_h

#include "main.h"

extern int state;
extern float endTime;
extern float time_sec;
extern float desiredVelocity;
extern float desiredTurnrate;
extern float desiredHeading;
extern bool useHeadingCtrl;
extern bool useTurnrateCtrl;

extern void start();
extern void stop(float after);
extern void finished();

void sequenceTwoSteps();
void sequenceTwoStepsMetersPerSecond();
void spikeSequence();
void OneStepMeters();
void TwoStepMeters();
void FinalChallenge();
void Square();
void TurnrateTest();
void HeadingTest();
void VelTest();


#endif