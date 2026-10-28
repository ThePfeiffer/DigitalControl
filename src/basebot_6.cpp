/***************************************************************************
*   Copyright (C) 2024 by DTU                             *
*   jcan@dtu.dk                                                    *
*
*   Base Teensy firmware
*   build for Teensy 4.1,
*   intended for digital control course
* 
* The MIT License (MIT)  https://mit-license.org/
* 
* Permission is hereby granted, free of charge, to any person obtaining a copy of this software
* and associated documentation files (the “Software”), to deal in the Software without restriction, 
* including without limitation the rights to use, copy, modify, merge, publish, distribute, 
* sublicense, and/or sell copies of the Software, and to permit persons to whom the Software 
* is furnished to do so, subject to the following conditions:
* 
* The above copyright notice and this permission notice shall be included in all copies 
* or substantial portions of the Software.
* 
* THE SOFTWARE IS PROVIDED “AS IS”, WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, 
* INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR 
* PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE 
* FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, 
* ARISING FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN 
* THE SOFTWARE. */

void printLog();

#include <stdbool.h>
#include <stdio.h>
#include <math.h>
#include <IntervalTimer.h>
// Support functions
#include "src/udisplay.h"
#include "src/urobot.h"
#include "src/uusb.h"
#include "src/umotor.h"
#include "src/uimu2.h"
#include "src/uencoder.h"
#include "src/uintegrator.h"
#include "src/udifferentiator.h"

/**
 * Global variables */
// Sample time can not go lower than 300us
const uint32_t sampleTimeUs = 10*1000; // desired sample time in us // 10ms = 0.010s
// const float ts = sampleTimeUs * 1e-6; // sample time in seconds
// Robot configuration
const float gear = 9.6;
const float wheelRadius = 0.0315; // (m)
const float wheelBase = 0.145;
const float r2m = wheelRadius/gear;
// pose values
float distA = 0; // trip distance
float pose[4] = {0,0,0,0}; // X,Y,Z,H
float poseVel[2] = {0,0}; // linear and angular velocity
float xVel = 0;
float yVel = 0;
bool velSaturated = false;
float P_term_L_int = 0;
float P_term_R_int = 0;
float P_term_T_int = 0;
float P_term_H_int = 0;
float P_term_H_diff = 0;


UIntegrator TurnrateIntegrator;
UIntegrator yVelIntegrator;
UIntegrator xVelIntegrator;
UIntegrator CtrlIntegratorLeft;
UIntegrator CtrlIntegratorRight;
UIntegrator CtrlIntegratorTurn;
UIntegrator CtrlIntegratorHead;
UDifferentiator CtrlDifferentiatorHead;

bool useHeadingCtrl = false;

// ////////////////////////////////////////
// define a structure for log elements
typedef struct
{
  float time;
  int state;
  float desiredValue;
  float desiredHeading;
  float desiredTurnrate;
  float motorVel[2];
  float motorVolt[2];
  int32_t encoder[2];
  float motorCurrent[2];
  float battery;
  float pose[4];
  float distA;
  float poseVel[2];
  float inVelLeft;
  float inVelRight;
  float gyro[3];
  float headU;
  float accVel;
  float accTurn;
} LogData;
//
// allocate memory for data log in memory block 2 available only through malloc/new
// (specific for this micro processor, a Teensy 4)
const int logsMax = 400000 / sizeof(LogData); // allocates 400kBytes
LogData * logs = (LogData*)malloc(logsMax * sizeof(LogData));
int logsCnt = 0; // next log entry to use / i.e. number of used log entries

void printLog()
{
  LogData * d = logs;
  Serial.print("% Basebot log for ");
  Serial.println(robot.getRobotName());
  // hard-coded settings
  Serial.print("% Sample time ");  Serial.print(sampleTimeUs);
  Serial.print(" us, Gear ");  Serial.print(gear);
  Serial.print(", Wheels ");  Serial.print(wheelRadius);
  Serial.print(" m, PPR ");  Serial.println(encoder.pulsPerRev);
  Serial.print("% maximum log samples ");  Serial.print(logsMax);
  Serial.print(" each sized ");  Serial.print(sizeof(LogData)); Serial.println(" bytes");
  // Columns
  Serial.println("% 1 time (sec)");
  Serial.println("% 2 state");
  Serial.println("% 3   Desired value");
  Serial.println("% 4-5 motor voltage (left,right) (V)");
  Serial.println("% 6-7 Encoder count (left, right)");
  Serial.println("% 8-9 motor vel (left, right) (rad/s)");
  Serial.println("% 10  Battery voltage (V)");
  Serial.println("% 11-13 Gyro (x,y,z)(x, tilt, turnrate) (deg/s)");
  Serial.println("% 14-15 Motor current (left, right) (A)");
  Serial.println("% 16-19 Pose (X,Y,Z,H) (m,m,m,rad)");
  Serial.println("% 20-21 Pose velocity (linear, turnrate) (m/s, rad/s)");
  Serial.println("% 22  Desired turnrate (rad/s)");

  for (int i = 0; i < logsCnt; i++)
  {
    // Serial.print(" ");
    Serial.print(d->time,4);    // 1
    Serial.print(" ");    Serial.print(d->state);          // 2
    Serial.print(" ");    Serial.print(d->desiredValue,2); // 3
    Serial.print(" ");    Serial.print(d->motorVolt[0],2); // 4 (V)
    Serial.print(" ");    Serial.print(d->motorVolt[1],2); // 5 (V)
    Serial.print(" ");    Serial.print(d->encoder[0]);     // 6
    Serial.print(" ");    Serial.print(d->encoder[1]);     // 7
    Serial.print(" ");    Serial.print(d->motorVel[0],2);  // 8 (rad/s)
    Serial.print(" ");    Serial.print(d->motorVel[1],2);  // 9 (rad/s)
    Serial.print(" ");    Serial.print(d->battery,2);      // 10 (V)
    Serial.print(" ");    Serial.print(d->gyro[0],2);      // 11 (deg/s)
    Serial.print(" ");    Serial.print(d->gyro[1],2);      // 12 (deg/s)
    Serial.print(" ");    Serial.print(d->gyro[2],2);      // 13 (deg/s)
    Serial.print(" ");    Serial.print(d->motorCurrent[0],2); // 14 (A)
    Serial.print(" ");    Serial.print(d->motorCurrent[1],2); // 15 (A)
    Serial.print(" ");    Serial.print(d->pose[0],4);      // 16 (m)
    Serial.print(" ");    Serial.print(d->pose[1],4);      // 17 (m)
    Serial.print(" ");    Serial.print(d->pose[2],4);      // 18 (m)
    Serial.print(" ");    Serial.print(d->pose[3],4);      // 19 (rad)
    Serial.print(" ");    Serial.print(d->poseVel[0],4);   // 20 (m/s)
    Serial.print(" ");    Serial.print(d->poseVel[1],4);   // 21 (rad/s)
    Serial.print(" ");    Serial.print(d->desiredTurnrate, 2); //22 (rad/s)
    Serial.println("");
    d++;
  }
  Serial.print("% sent ");
  Serial.print(logsCnt);
  Serial.println(" log lines");
}

// ////////////////////////////////////////

/**
 * Global variables for timing */
bool isSampleTime = false;
float time_sec = 0;

// Timer that controls sample time (interrupt based)
IntervalTimer sampleTimer;

void timerInterrupt()
{
  isSampleTime = true;
  time_sec += sampleTimeUs / 1e6;
}
/**
 * declaration, that there is a reset function */
void reset();

/**
 * Global variables for state machine */
int state = 0;               // actual sequence state
float endTime = 0;           // for current state
float desiredValue = 0;      // desired (reference) value send to controller
float desiredHeading = 0;    // desired (reference) value send to controller
float desiredTurnrate = 0;   // desired (reference) value send to controller

void start()
{ // Start timing
  // reset log and encoders
  logsCnt = 0;
  // change motor PWM frequency for sampling time test
  // should not be above 100000 (100kHz), default is 80kHz.
  motor.setPWMfrq(80000); // was 80000
  time_sec = 0;
  encoder.encoder[0] = 0; // left motor encoder
  encoder.encoder[1] = 0; // right motor encoder
  // Update of display takes too long for fast sampling
  // so, disable during sequence.
  display.useDisplay = false;
  pose[0] = 0;
  pose[1] = 0;
  pose[2] = 0;
  pose[3] = 0;
  poseVel[0] = 0; // linear velocity
  poseVel[1] = 0; // turnrate
  xVelIntegrator.reset();
  yVelIntegrator.reset();
  TurnrateIntegrator.reset();
  CtrlIntegratorHead.reset();
  CtrlIntegratorLeft.reset();
  CtrlIntegratorRight.reset();
  CtrlIntegratorTurn.reset();
  CtrlDifferentiatorHead.reset();
  
  useHeadingCtrl = false;
}

void stop(float after)
{ // stop, but allow continued logging for a while
  state = 2;
  desiredValue = 0;
  // end log after an additional short time
  endTime = time_sec + after;
}

void finished()
{ // prepare for a new start
  // stop motors
  motor.motorVoltage[0] = 0; // left motor
  motor.motorVoltage[1] = 0;  // right motor
  // set default PWM frequency
  motor.setPWMfrq(80000);
  // start updating display
  display.useDisplay = true;
  // wait for next button press
  state = 0;
  printLog();
}

/**
 * Simple 2-step sequence */
void sequenceTwoSteps()
{ // this function is called at every sample time
  // and should never wait in a loop.
  // Update variables as needed and return.
  bool button;
  //
  // this is a state machine
  // state 0: wait for start button press
  // other states are part of a sequence
  switch (state)
  { // run mission, initial value
    case 0: // State 0 is just inactive, waiting for the start signal.
      button = digitalReadFast(PIN_START_BUTTON);
      if (button or robot.missionStart)
      { // starting by a short time to get zero velocity data to the log
        // reset for new run
        start();
        // Prepare next state
        desiredValue = 0; // reference value to the controller
        // to get start the log with no velocity
        endTime = time_sec + 0.020; // new state to end after 20ms
        state = 10;
      }
      break;
    case 10: // Waiting for first step (zero velocity to log) to finish.
      if (time_sec > endTime)
      { // change to next values - drive
        desiredValue = 1.5;  // should be in meters/sec, but is motor voltage for now,
        endTime = time_sec + 0.48 ; // ~ 0.5 second
        state = 11;
      }
      break;
    case 11: // First step
      // test if ready for next state
      if (time_sec > endTime)
      { // change to next values
        desiredValue = 3;
        endTime = time_sec + 0.50;
        state = 12;
      }
      break;
    case 12: // Second step
      // test if this state is finished
      if (time_sec > endTime)
      { // change to next values
        desiredValue = 6;
        endTime = time_sec + 0.5;
        state = 100;
      }
      break;
    case 100: // Maintain last step
      // stop after end time
      if (time_sec > endTime)
      { // stop, but continue logging for a while (0.3 sec)
        stop(0.3); // actually sets state to 999 (i.e. default:)
      }
      break;
    default: // Hold until finished
      // this state is needed to enable a new start
      if (time_sec > endTime)
        finished();
      break;
  }
}

void sequenceTwoStepsMetersPerSecond()
{ // this function is called at every sample time
  // and should never wait in a loop.
  // Update variables as needed and return.
  bool button;
  //
  // this is a state machine
  // state 0: wait for start button press
  // other states are part of a sequence
  switch (state)
  { // run mission, initial value
    case 0: // State 0 is just inactive, waiting for the start signal.
      button = digitalReadFast(PIN_START_BUTTON);
      if (button or robot.missionStart)
      { // starting by a short time to get zero velocity data to the log
        // reset for new run
        start();
        // Prepare next state
        desiredValue = 0; // reference value to the controller
        // to get start the log with no velocity
        endTime = time_sec + 0.020; // new state to end after 20ms
        state = 10;
      }
      break;
    case 10: // Waiting for first step (zero velocity to log) to finish.
      if (time_sec > endTime)
      { // change to next values - drive
        desiredValue = 0.3;  // should be in meters/sec
        endTime = time_sec + 0.48 ; // ~ 0.5 second
        state = 11;
      }
      break;
    case 11: // First step
      // test if ready for next state
      if (time_sec > endTime)
      { // change to next values
        desiredValue = 0.6;
        endTime = time_sec + 0.50;
        state = 12;
      }
      break;
    case 12: // Second step
      // test if this state is finished
      if (time_sec > endTime)
      { // change to next values
        desiredValue = 0.9;
        endTime = time_sec + 0.5;
        state = 100;
      }
      break;
    case 100: // Maintain last step
      // stop after end time
      if (time_sec > endTime)
      { // stop, but continue logging for a while (0.3 sec)
        stop(0.3); // actually sets state to 999 (i.e. default:)
      }
      break;
    default: // Hold until finished
      // this state is needed to enable a new start
      if (time_sec > endTime)
        finished();
      break;
  }
}

void spikeSequence()
  { // this function is called at every sample time
  // and should never wait in a loop.
  // Update variables as needed and return.
  bool button;
  //
  // this is a state machine
  // state 0: wait for start button press
  // other states are part of a sequence
  switch (state)
  { // run mission, initial value
    case 0: // State 0 is just inactive, waiting for the start signal.
      button = digitalReadFast(PIN_START_BUTTON);
      if (button or robot.missionStart)
      { // starting by a short time to get zero velocity data to the log
        // reset for new run
        start();
        // Prepare next state
        desiredValue = 0; // reference value to the controller
        // to get start the log with no velocity
        endTime = time_sec + 0.020; // new state to end after 20ms
        state = 10;
      }
      break;
    case 10: // Waiting for first step (zero velocity to log) to finish.
      if (time_sec > endTime)
      { // change to next values - drive
        desiredValue = 6;  // should be in meters/sec, but is motor voltage for now,
        endTime = time_sec + 0.010 ; // ~ 10 ms
        state = 11;
      }
      break;
    case 11: // First step
      // test if ready for next state
      if (time_sec > endTime)
      { // change to next values
        desiredValue = 0;
        endTime = time_sec + 0.300; //~ 300ms
        state = 12;
      }
      break;
    case 12: // Second step
      // test if this state is finished
      if (time_sec > endTime)
      { // change to next values
        desiredValue = 6;
        endTime = time_sec + 0.010;
        state = 13;
      }
      break;
    case 13: // Second step
      // test if this state is finished
      if (time_sec > endTime)
      { // change to next values
        desiredValue = 0;
        endTime = time_sec + 0.300;
        state = 14;
      }
      break;
    case 14: // Second step
      // test if this state is finished
      if (time_sec > endTime)
      { // change to next values
        desiredValue = 6;
        endTime = time_sec + 0.010;
        state = 100;
      }
      break;
    case 100: // Maintain last step
      // stop after end time
      if (time_sec > endTime)
      { // stop, but continue logging for a while (0.3 sec)
        stop(0.3); // actually sets state to 999 (i.e. default:)
      }
      break;
    default: // Hold until finished
      // this state is needed to enable a new start
      if (time_sec > endTime)
        finished();
      break;
  }
}

void OneStepMeters()
{ // this function is called at every sample time
  // and should never wait in a loop.
  // Update variables as needed and return.
  bool button;
  //
  // this is a state machine
  // state 0: wait for start button press
  // other states are part of a sequence
  switch (state)
  { // run mission, initial value
    case 0: // State 0 is just inactive, waiting for the start signal.
      button = digitalReadFast(PIN_START_BUTTON);
      if (button or robot.missionStart)
      { // starting by a short time to get zero velocity data to the log
        // reset for new run
        start();
        // Prepare next state
        desiredValue = 0; // reference value to the controller
        desiredTurnrate = 0;

        // to get start the log with no velocity
        endTime = time_sec + 0.020; // new state to end after 20ms
        state = 10;
      }
      break;
    case 10: // Waiting for first step (zero velocity to log) to finish.
      if (time_sec > endTime)
      { // change to next values - drive
        desiredValue = 0.1;  // should be in meters/sec
        desiredTurnrate = 180.0f / 180.0f * M_PI;  // should be in rad/s

        endTime = time_sec + 2.98 ; // ~ 3 second
        state = 100;
      }
      break;
    case 100: // Maintain last step
      // stop after end time
      if (time_sec > endTime)
      { // stop, but continue logging for a while (0.3 sec)
        stop(0.3); // actually sets state to 999 (i.e. default:)
      }
      break;
    default: // Hold until finished
      // this state is needed to enable a new start
      if (time_sec > endTime)
        finished();
      break;
  }
}

void TwoStepMeters()
{ // this function is called at every sample time
  // and should never wait in a loop.
  // Update variables as needed and return.
  bool button;
  //
  // this is a state machine
  // state 0: wait for start button press
  // other states are part of a sequence
  switch (state)
  { // run mission, initial value
    case 0: // State 0 is just inactive, waiting for the start signal.
      button = digitalReadFast(PIN_START_BUTTON);
      if (button or robot.missionStart)
      { // starting by a short time to get zero velocity data to the log
        // reset for new run
        start();
        // Prepare next state
        desiredValue = 0; // reference value to the controller
        desiredTurnrate = 0;

        // to get start the log with no velocity
        endTime = time_sec + 0.020; // new state to end after 20ms
        state = 10;
      }
      break;
    case 10: // Waiting for first step (zero velocity to log) to finish.
      if (time_sec > endTime)
      { // change to next values - drive
        desiredValue = 0.2;  // should be in meters/sec
        desiredTurnrate = 0;  // should be in rad/s

        endTime = time_sec + 0.98 ; // ~ 3 second
        state = 11;
      }
      break;
      case 11: // Waiting for first step (zero velocity to log) to finish.
      if (time_sec > endTime)
      { // change to next values - drive
        desiredValue = 0.2;  // should be in meters/sec
        desiredTurnrate = 180.0f / 180.0f * M_PI;  // should be in rad/s

        endTime = time_sec + 2.98 ; // ~ 3 second
        state = 100;
      }
      break;
    case 100: // Maintain last step
      // stop after end time
      if (time_sec > endTime)
      { // stop, but continue logging for a while (0.3 sec)
        stop(0.3); // actually sets state to 999 (i.e. default:)
      }
      break;
    default: // Hold until finished
      // this state is needed to enable a new start
      if (time_sec > endTime)
        finished();
      break;
  }
}


void FinalChallenge()
{ // this function is called at every sample time
  // and should never wait in a loop.
  // Update variables as needed and return.
  bool button;
  float turnRadius = 1;
  //
  // this is a state machine
  // state 0: wait for start button press
  // other states are part of a sequence
  switch (state)
  { // run mission, initial value
    case 0: // State 0 is just inactive, waiting for the start signal.
      button = digitalReadFast(PIN_START_BUTTON);
      if (button or robot.missionStart)
      { // starting by a short time to get zero velocity data to the log
        // reset for new run
        start();
        // Prepare next state
        desiredValue = 0; // reference value to the controller
        desiredTurnrate = 0;

        // to get start the log with no velocity
        endTime = time_sec + 0.020; // new state to end after 20ms
        state = 10;
      }
      break;
    case 10: // Drive straight for 1m
      if (time_sec > endTime)
      { // change to next values - drive straight for 1 m.
        desiredValue = 1;  // should be in meters/sec
        desiredTurnrate = 0;  // should be in rad/s
        desiredHeading = 0;
        // useHeadingCtrl = true;

        endTime = time_sec + 1/desiredValue; // ~ 1 meter
        state = 11;
      }
      break;
    case 11: // Turn right to align with circle
      if (time_sec > endTime)
      { // change to next values
        turnRadius = 1;
        desiredValue = 1;  // should be in meters/sec
        desiredTurnrate = -desiredValue/turnRadius; // rad/s

        endTime = time_sec + 0.1*2*M_PI/abs(desiredTurnrate); // ~ 0.1 revolution
        state = 12;
      }
      break;
    case 12: // Drive counter clock-wise in circle with 0.5m radius
      if (time_sec > endTime)
      { // change to next values - drive
        turnRadius = 0.5;
        desiredValue = desiredValue;  // should be in meters/sec
        desiredTurnrate = desiredValue/turnRadius; // rad/s

        endTime = time_sec + 0.9*2*M_PI/desiredTurnrate ; // ~ 0.9 revolution
        state = 13;
      }
      break;
    case 13: // turn right to align with straight line
      if (time_sec > endTime)
      { // change to next values - drive
        turnRadius = 1;
        desiredValue = 1;  // should be in meters/sec
        desiredTurnrate = -desiredValue/turnRadius; // rad/s

        endTime = time_sec + 0.1*2*M_PI/abs(desiredTurnrate); // ~ 0.1 revolution
        state = 14;
      }
      break;
    case 14: // Drive straight for 1m
      if (time_sec > endTime)
      { // change to next values - drive
        desiredValue = 1;  // should be in meters/sec
        desiredTurnrate = 0;  // should be in rad/s
        desiredHeading = M_PI; // rad
        // useHeadingCtrl = true;
        
        endTime = time_sec + 1.5/desiredValue; 
        state = 100;
      }
      break;
    case 100: // Maintain last step
      // stop after end time
      if (time_sec > endTime)
      { // stop, but continue logging for a while (0.3 sec)
        stop(0.3); // actually sets state to 999 (i.e. default:)
      }
      break;
    default: // Hold until finished
      // this state is needed to enable a new start
      if (time_sec > endTime)
        finished();
      break;
  }
}

void Square()
{ // this function is called at every sample time
  // and should never wait in a loop.
  // Update variables as needed and return.
  bool button;
  // float turnRadius = 1;
  //
  // this is a state machine
  // state 0: wait for start button press
  // other states are part of a sequence
  switch (state)
  { // run mission, initial value
    case 0: // State 0 is just inactive, waiting for the start signal.
      button = digitalReadFast(PIN_START_BUTTON);
      if (button or robot.missionStart)
      { // starting by a short time to get zero velocity data to the log
        // reset for new run
        start();
        // Prepare next state
        desiredValue = 0; // reference value to the controller
        desiredHeading = 0;
        useHeadingCtrl = true;

        // to get start the log with no velocity
        endTime = time_sec + 0.020; // new state to end after 20ms
        state = 10;
      }
      break;
    case 10: // Drive straight for 1m
      if (time_sec > endTime)
      { // change to next values - drive straight for 1 m.
        
        desiredValue = 1;  // should be in meters/sec
        desiredHeading = 0;
        
        endTime = time_sec + 1/desiredValue; // ~ 1 meter
        state = 11;
      }
      break;
    case 11: // do left turn
      if (time_sec > endTime)
      { // change to next values
        
        desiredValue = 1;  // should be in meters/sec
        desiredHeading = 90 / 180 * M_PI; // rad/s

        endTime = time_sec + 1;
        state = 12;
      }
      break;
    case 12: 
      if (time_sec > endTime)
      { // change to next values - drive
        desiredValue = 1;  // should be in meters/sec
        desiredHeading = 0;
        
        endTime = time_sec + 1/desiredValue; // ~ 1 meter
        state = 13;
      }
      break;
    case 13: // turn right to align with straight line
      if (time_sec > endTime)
      { // change to next values - drive
        desiredValue = 1;  // should be in meters/sec
        desiredHeading = 90 / 180 * M_PI; // rad/s

        endTime = time_sec + 1;
        state = 14;
      }
      break;
    case 14: // Drive straight for 1m
      if (time_sec > endTime)
      { // change to next values - drive straight for 1 m.
        
        desiredValue = 1;  // should be in meters/sec
        desiredHeading = 0;
        
        endTime = time_sec + 1/desiredValue; // ~ 1 meter
        state = 15;
      }
      break;
    case 15: // do left turn
      if (time_sec > endTime)
      { // change to next values
        
        desiredValue = 1;  // should be in meters/sec
        desiredHeading = 90 / 180 * M_PI; // rad/s

        endTime = time_sec + 1;
        state = 16;
      }
      break;
    case 16: 
      if (time_sec > endTime)
      { // change to next values - drive
        desiredValue = 1;  // should be in meters/sec
        desiredHeading = 0;
        
        endTime = time_sec + 1/desiredValue; // ~ 1 meter
        state = 17;
      }
      break;
    case 17: // turn right to align with straight line
      if (time_sec > endTime)
      { // change to next values - drive
        desiredValue = 1;  // should be in meters/sec
        desiredHeading = 90 / 180 * M_PI; // rad/s

        endTime = time_sec + 1;
        state = 18;
      }
      break;
    case 18: 
      if (time_sec > endTime)
      { // change to next values - drive
        desiredValue = 1;  // should be in meters/sec
        desiredHeading = 0;
        
        endTime = time_sec + 1/desiredValue; // ~ 1 meter
        state = 100;
      }
      break;
    case 100: // Maintain last step
      // stop after end time
      if (time_sec > endTime)
      { // stop, but continue logging for a while (0.3 sec)
        stop(0.3); // actually sets state to 999 (i.e. default:)
      }
      break;
    default: // Hold until finished
      // this state is needed to enable a new start
      if (time_sec > endTime)
        finished();
      break;
  }
}

/**
 * make the control */
void controlUpdate()
{ // do control during a mission only.
  // called at every tick

  // reference given in missions
  float velRef = desiredValue; //m/s /r2m; //convert from m/s to rad/s
  float turnRef = desiredTurnrate;

  if (useHeadingCtrl){
  // PI-controller, Heading -> motor velocity.
  const float Kp_h = 0.35;
  const float tau_h = 0.02;
  const float alpha_h = 0.01;
  const float taud_h = 0.1;

  // calculate control error:
  float error_H = desiredHeading-pose[3]; // desired - current

  // get P-term by multiplying with Kp
  float P_term_H = Kp_h*error_H;

  // Calculate Lead term
  float Lead_term_H = (taud_h * CtrlDifferentiatorHead.differentiate() + 1)/ (alpha_h*taud_h * CtrlDifferentiatorHead.differentiate() + 1);
  
  // // Calculate I term
  // P_term_H_int = P_term_H * 1/tau_h;
  // float I_term_H = CtrlIntegratorHead.integrate();

  // add sum
  // float headRef = P_term_H + I_term_H;
  float headRef = P_term_H + Lead_term_H;

  turnRef = headRef;
  }
  else
  { // use turnrate controller.
  // PI-controller , Turnrate
  const float Kp_t = 0.35;
  const float TauI_t = 0.02;

  // calculate control error:
  float error_T = turnRef-poseVel[1]; // desired - current

  // get P-term by multiplying with Kp
  float P_term_T = Kp_t*error_T;

  // Calculate I term
  P_term_T_int = P_term_T * 1/TauI_t;
  float I_term_T = CtrlIntegratorTurn.integrate();

  // add sum
  turnRef = P_term_T + I_term_T;
  }
 
  

  // adjust references based on the turnRate, convert to rad/s.
  float velRefL = (velRef - (turnRef * wheelBase/2)) / r2m;
  float velRefR = (velRef + (turnRef * wheelBase/2)) / r2m;

  // Measured wheel velocity (positive is forward)
  float velLeft = -encoder.motorVelocity[0];
  float velRight = encoder.motorVelocity[1];

  // motor voltage limits(-9V to +9V)
  const float maxMotorVoltage = 9.0;

  /* Not in use. Needs velRef in rad/s
  // P-controller
  const float Kp = 0.0135;

  // calculate control error:
  float error_L = velRef-velLeft; 
  float error_R = velRef-velRight;

  // apply motor voltage, constrained to +-9V
  motor.motorVoltage[0] = constrain(-(Kp * error_L), -maxMotorVoltage, maxMotorVoltage);
  motor.motorVoltage[1] = constrain(Kp * error_R,-maxMotorVoltage, maxMotorVoltage);
  
  // // apply motor voltage, not contstrained
  // motor.motorVoltage[0] = Kp*error_L;
  // motor.motorVoltage[1] = Kp*error_R;

  */


  // PI-controller , Velocity
  // const float Kp = 0.0135;
  // const float TauI = 0.033;

  //
  const float Kp_v = 0.0075;
  const float tau_v = 0.035;

  // calculate control error:
  float error_L = velRefL-velLeft; 
  float error_R = velRefR-velRight;

  // get P-term by multiplying with Kp
  float P_term_L = Kp_v*error_L;
  float P_term_R = Kp_v*error_R;

  // update integtrators with new P_terms
  // CtrlIntegratorLeft.tick();
  // CtrlIntegratorRight.tick();

  // get I term
  P_term_L_int = P_term_L * 1/tau_v;
  P_term_R_int = P_term_R * 1/tau_v;

  float I_term_L = CtrlIntegratorLeft.integrate();
  float I_term_R = CtrlIntegratorRight.integrate();

  // apply motor voltage, constrained to +-9V
  motor.motorVoltage[0] = constrain(-(P_term_L + I_term_L), -maxMotorVoltage, maxMotorVoltage);
  motor.motorVoltage[1] = constrain(P_term_R + I_term_R, -maxMotorVoltage, maxMotorVoltage);
  

  // in the main loop, there is a motor.tick() that actually send the
  // values to the motor.
}

void updateLog()
{ // step response mode
  if (state > 0 and logsCnt < logsMax)
  { // save data for this sample into dataLog structure
    logs[logsCnt].time = time_sec;
    logs[logsCnt].state = state;
    logs[logsCnt].desiredValue = desiredValue;
    logs[logsCnt].motorVolt[0] = -motor.motorVoltage[0]; // The left motor runs backwards, therefore the sign.
    logs[logsCnt].motorVolt[1] = motor.motorVoltage[1];
    logs[logsCnt].encoder[0] = -encoder.encoder[0];
    logs[logsCnt].encoder[1] = encoder.encoder[1];
    logs[logsCnt].motorVel[0] = -encoder.motorVelocity[0];
    logs[logsCnt].motorVel[1] = encoder.motorVelocity[1];
    logs[logsCnt].battery = robot.batteryVoltage;
    // the last part is offset of current measurement (in Amps)
    // take the initial current readings and add or subtract as needed
    // these values fits Tania: (+0.260A, -0.275A)
    logs[logsCnt].desiredHeading = desiredHeading;
    logs[logsCnt].desiredTurnrate = desiredTurnrate;

    logs[logsCnt].motorCurrent[0] = -(analogRead(A1) - 2048) * 0.0045 + 0.260;
    logs[logsCnt].motorCurrent[1] =  (analogRead(A0) - 2048) * 0.0045 - 0.275;
    logs[logsCnt].poseVel[0] = poseVel[0];
    logs[logsCnt].poseVel[1] = poseVel[1];
    // add more items as needed, NB! also the the struct definition at top.
    // Gyro
    logs[logsCnt].gyro[0] = imu2.gyro[0];
    logs[logsCnt].gyro[1] = imu2.gyro[1];
    logs[logsCnt].gyro[2] = imu2.gyro[2];
    //pose
    logs[logsCnt].pose[0] = pose[0];
    logs[logsCnt].pose[1] = pose[1];
    logs[logsCnt].pose[2] = pose[2];
    logs[logsCnt].pose[3] = pose[3];


    logsCnt++;
  }
}

void updatePose(){
  float velLeft = -encoder.motorVelocity[0]*r2m; //m/s
  float velRight = encoder.motorVelocity[1]*r2m; //m/s

  poseVel[0] = (velLeft + velRight)/2; //linear Vel
  // poseVel[1] = (velRight - velLeft)/wheelBase; //turnrate rad/s
  poseVel[1] = imu2.gyro[2];

  // TurnrateIntegrator.tick(); // Update the integrator value with the current turnrate
  pose[3] = TurnrateIntegrator.integrate(); //Heading //rad

  yVel = sin(pose[3]) * poseVel[0]; // m/s
  xVel = cos(pose[3]) * poseVel[0]; // m/s
  // yVelIntegrator.tick();
  // xVelIntegrator.tick();

  pose[0] = xVelIntegrator.integrate();//X
  pose[1] = yVelIntegrator.integrate();//Y
  pose[2] = 0; //Z
  
}


void setup()   // INITIALIZATION
{ // to be able to print to USB interface
  Serial.begin(12000000);
  sampleTimer.begin(timerInterrupt, sampleTimeUs);
  // initialize sensors, safety and display
  robot.setup(); // alive LED, display and battery
  motor.setup(); // motor voltage
  encoder.setup(); // motor encoders to velocity
  encoder.pulsPerRev = 48;
  imu2.setup(); // gyro and accelerometer
  motor.setPWMfrq(0x13000); // 0x13000 = 77824 Hz
  usb.setup();
  display.useDisplay = true;

  TurnrateIntegrator.setup(&poseVel[1], sampleTimeUs);
  yVelIntegrator.setup(&yVel, sampleTimeUs);
  xVelIntegrator.setup(&xVel, sampleTimeUs);

  CtrlIntegratorLeft.setup(&P_term_L_int, sampleTimeUs);
  CtrlIntegratorRight.setup(&P_term_R_int, sampleTimeUs);
  CtrlIntegratorLeft.setConstraints(-8.0f, 8.0f);
  CtrlIntegratorRight.setConstraints(-8.0f, 8.0f);

  CtrlIntegratorTurn.setup(&P_term_T_int, sampleTimeUs);
  CtrlIntegratorTurn.setConstraints(-2.0f, 2.0f);

  CtrlIntegratorHead.setup(&P_term_H_int, sampleTimeUs);
  CtrlIntegratorHead.setConstraints(-2.0f, 2.0f);

  CtrlDifferentiatorHead.setup(&P_term_H_diff, sampleTimeUs);
}

/**
* Main loop
* */
void loop( void )
{ // init sample time
  while ( true )
  { // main loop
    // loop until time for next sample
    if (isSampleTime) // start of new control cycle
    { // time for next tick
      isSampleTime = false;
      // read sensors
      imu2.tick();
      encoder.tick();
      updatePose();

      // sequenceTwoSteps();
      // sequenceTwoStepsMetersPerSecond();
      // spikeSequence();
      // OneStepMeters();
      TwoStepMeters();
      //
      if (state > 0)
      { // Only if started
        // Calculate new motor voltage
        controlUpdate();
      }
      // give value to actuators
      motor.tick();
      // save relevant values
      updateLog();
      // support functions
      robot.tick();   // measure battery voltage etc.
      display.tick(); // update O-LED display
    }
    usb.tick(); // listen to incoming from USB
  }
}

/////////////////////////////////////////////////////////////////
