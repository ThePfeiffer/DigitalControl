#include "main.h"
#include "umissions.h"
#include "urobot.h"
#include "math.h"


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
        desiredVelocity = 0; // reference value to the controller
        // to get start the log with no velocity
        endTime = time_sec + 0.020; // new state to end after 20ms
        state = 10;
      }
      break;
    case 10: // Waiting for first step (zero velocity to log) to finish.
      if (time_sec > endTime)
      { // change to next values - drive
        desiredVelocity = 1.5;  // should be in meters/sec, but is motor voltage for now,
        endTime = time_sec + 0.48 ; // ~ 0.5 second
        state = 11;
      }
      break;
    case 11: // First step
      // test if ready for next state
      if (time_sec > endTime)
      { // change to next values
        desiredVelocity = 3;
        endTime = time_sec + 0.50;
        state = 12;
      }
      break;
    case 12: // Second step
      // test if this state is finished
      if (time_sec > endTime)
      { // change to next values
        desiredVelocity = 6;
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
        desiredVelocity = 0; // reference value to the controller
        // to get start the log with no velocity
        endTime = time_sec + 0.020; // new state to end after 20ms
        state = 10;
      }
      break;
    case 10: // Waiting for first step (zero velocity to log) to finish.
      if (time_sec > endTime)
      { // change to next values - drive
        desiredVelocity = 0.3;  // should be in meters/sec
        endTime = time_sec + 0.48 ; // ~ 0.5 second
        state = 11;
      }
      break;
    case 11: // First step
      // test if ready for next state
      if (time_sec > endTime)
      { // change to next values
        desiredVelocity = 0.6;
        endTime = time_sec + 0.50;
        state = 12;
      }
      break;
    case 12: // Second step
      // test if this state is finished
      if (time_sec > endTime)
      { // change to next values
        desiredVelocity = 0.9;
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
        desiredVelocity = 0; // reference value to the controller
        // to get start the log with no velocity
        endTime = time_sec + 0.020; // new state to end after 20ms
        state = 10;
      }
      break;
    case 10: // Waiting for first step (zero velocity to log) to finish.
      if (time_sec > endTime)
      { // change to next values - drive
        desiredVelocity = 6;  // should be in meters/sec, but is motor voltage for now,
        endTime = time_sec + 0.010 ; // ~ 10 ms
        state = 11;
      }
      break;
    case 11: // First step
      // test if ready for next state
      if (time_sec > endTime)
      { // change to next values
        desiredVelocity = 0;
        endTime = time_sec + 0.300; //~ 300ms
        state = 12;
      }
      break;
    case 12: // Second step
      // test if this state is finished
      if (time_sec > endTime)
      { // change to next values
        desiredVelocity = 6;
        endTime = time_sec + 0.010;
        state = 13;
      }
      break;
    case 13: // Second step
      // test if this state is finished
      if (time_sec > endTime)
      { // change to next values
        desiredVelocity = 0;
        endTime = time_sec + 0.300;
        state = 14;
      }
      break;
    case 14: // Second step
      // test if this state is finished
      if (time_sec > endTime)
      { // change to next values
        desiredVelocity = 6;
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
        desiredVelocity = 0; // reference value to the controller
        // desiredTurnrate = 0;
        desiredHeading = 0;
        useHeadingCtrl = true;

        // to get start the log with no velocity
        endTime = time_sec + 0.020; // new state to end after 20ms
        state = 10;
      }
      break;
    case 10: // Waiting for first step (zero velocity to log) to finish.
      if (time_sec > endTime)
      { // change to next values - drive
        desiredVelocity = 3;  // should be in meters/sec
        // desiredTurnrate = 180.0f / 180.0f * M_PI;  // should be in rad/s
        desiredHeading = 0;  // should be in rad/s

        endTime = time_sec + 1.5 ; // ~ 3 second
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
        desiredVelocity = 0; // reference value to the controller
        desiredTurnrate = 0;

        // to get start the log with no velocity
        endTime = time_sec + 0.020; // new state to end after 20ms
        state = 10;
      }
      break;
    case 10: // Waiting for first step (zero velocity to log) to finish.
      if (time_sec > endTime)
      { // change to next values - drive
        desiredVelocity = 0.2;  // should be in meters/sec
        desiredTurnrate = 0;  // should be in rad/s

        endTime = time_sec + 0.98 ; // ~ 3 second
        state = 11;
      }
      break;
      case 11: // Waiting for first step (zero velocity to log) to finish.
      if (time_sec > endTime)
      { // change to next values - drive
        desiredVelocity = 0.2;  // should be in meters/sec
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
  float turnRadius = 0.5;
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
        desiredVelocity = 0; // reference value to the controller
        desiredTurnrate = 0;

        // to get start the log with no velocity
        endTime = time_sec + 0.020; // new state to end after 20ms
        state = 10;
      }
      break;
    case 10: // Drive straight for 1m
      if (time_sec > endTime)
      { // change to next values - drive straight for 1 m.
        desiredVelocity = 1;  // should be in meters/sec
        desiredTurnrate = 0;  // should be in rad/s
        desiredHeading = 0;
        // useHeadingCtrl = true;

        endTime = time_sec + 0.9/desiredVelocity; // ~ 1 meter
        state = 100;
      }
      break;
    case 11: // Turn right to align with circle
      if (time_sec > endTime)
      { // change to next values
        turnRadius = 0.2;
        desiredVelocity = 1;  // should be in meters/sec
        desiredTurnrate = -desiredVelocity/turnRadius; // rad/s

        endTime = time_sec + 0.1*2*M_PI/abs(desiredTurnrate); // ~ 0.1 revolution
        state = 12;
      }
      break;
    case 12: // Drive counter clock-wise in circle with 0.5m radius
      if (time_sec > endTime)
      { // change to next values - drive
        turnRadius = 0.5;
        desiredVelocity = 1;  // should be in meters/sec
        desiredTurnrate = desiredVelocity/turnRadius; // rad/s

        endTime = time_sec + 0.8*2*M_PI/desiredTurnrate ; // ~ 0.9 revolution
        state = 13;
      }
      break;
    case 13: // turn right to align with straight line
      if (time_sec > endTime)
      { // change to next values - drive
        turnRadius = 0.2;
        desiredVelocity = 1;  // should be in meters/sec
        desiredTurnrate = -desiredVelocity/turnRadius; // rad/s

        endTime = time_sec + 0.1*2*M_PI/abs(desiredTurnrate); // ~ 0.1 revolution
        state = 14;
      }
      break;
    case 14: // Drive straight for 1.5m
      if (time_sec > endTime)
      { // change to next values - drive
        desiredVelocity = 1;  // should be in meters/sec
        desiredTurnrate = 0;  // should be in rad/s
        desiredHeading = M_PI; // rad
        // useHeadingCtrl = true;
        
        endTime = time_sec + 1.5/desiredVelocity; 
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
{
  static int sideCount = 0;
  bool button;

  switch (state)
  {
    case 0:
      button = digitalReadFast(PIN_START_BUTTON);

      if (button or robot.missionStart)
      {
        start();

        sideCount = 0;
        desiredVelocity = 0;
        desiredHeading = 0;
        useHeadingCtrl = true;

        endTime = time_sec + 0.020;
        state = 10;
      }
      break;

    case 10: // Drive one side
      if (time_sec > endTime)
      {
        desiredVelocity = 0.5;

        endTime = time_sec + 0.75 / desiredVelocity; // side is 0.5m
        state = 11;
      }
      break;

    case 11: // Turn 90 degrees
      if (time_sec > endTime)
      {
        sideCount++;

        if (sideCount >= 2)
        {
          // The square is complete.
          desiredVelocity = 0;
          endTime = time_sec;
          state = 100;
        }
        else
        {
          // desiredHeading is an absolute heading.
          desiredHeading += M_PI / 2.0f;

          desiredVelocity = 0.5;
          endTime = time_sec + 0.1;
          state = 10;
        }

        
      }
      break;

    case 100:
      if (time_sec > endTime)
      {
        stop(0.3);
      }
      break;

    default:
      if (time_sec > endTime)
      {
        finished();
      }
      break;
  }
}


void TurnrateTest()
{
  bool button;

  switch (state)
  {
    case 0:
      button = digitalReadFast(PIN_START_BUTTON);

      if (button or robot.missionStart)
      {
        start(); // initialize mission

        desiredVelocity = 0;
        desiredHeading = 0;
        desiredTurnrate = 0;

        endTime = time_sec + 0.020; // wait for initialization
        state = 10;
      }
      break;

    case 10: // 
      if (time_sec > endTime) // drive for 1 m
      {
        
        desiredVelocity = 1.1;  // should be in meters/sec
        desiredHeading = 0;
        useHeadingCtrl = true;

        endTime = time_sec + 0.8/desiredVelocity; // approximatly 1m
        state = 11;
      }
      break;
    case 11: // 
      if (time_sec > endTime) // turn to initilize cricle
      {
        
        desiredVelocity = 0.6;  // should be in meters/sec
        desiredHeading = 0; // -0.305
        useHeadingCtrl = true;

        endTime = time_sec + 0.15/desiredVelocity;
        state = 111;
      }
      break;
    case 111: // 
      if (time_sec > endTime) // turn to initilize cricle
      {
        
        desiredVelocity = 0.5;  // should be in meters/sec
        desiredHeading = -0.7; // -0.305
        useHeadingCtrl = true;

        endTime = time_sec + 0.6;
        state = 12;
      }
      break;
    case 12: // turn in circle with diameter 1m
      if (time_sec > endTime)
      {
        float turnRadius = 0.5;
        useHeadingCtrl = false;
        useTurnrateCtrl = true;
        desiredVelocity = 0.9;  // should be in meters/sec
        desiredTurnrate = desiredVelocity/turnRadius; // rad/s

        endTime = time_sec + 0.73 * 2*M_PI/desiredTurnrate ; // ~ revolution
        state = 13;
      }
      break;
    case 13: // 
      if (time_sec > endTime) // turn to end circle
      {
        desiredTurnrate = 0;
        desiredVelocity = 0.5;  // should be in meters/sec
        desiredHeading = 2.8; // 
        useHeadingCtrl = true;
        useTurnrateCtrl = false;

        endTime = time_sec + 0.5;
        state = 14;
      }
      break;
    case 14: // 
      if (time_sec > endTime) // 
      {
        
        desiredVelocity = 1;  // should be in meters/sec
        // desiredHeading = M_PI;
        // useHeadingCtrl = true;

        endTime = time_sec + 1.32/desiredVelocity; // approximatly 1.5m
        state = 100;
      }
      break;
    case 100:
      if (time_sec > endTime)
      {
        stop(0.5);
      }
      break;

    default:
      if (time_sec > endTime)
      {
        finished();
      }
      break;
  }
}

void HeadingTest()
{
  bool button;

  switch (state)
  {
    case 0:
      button = digitalReadFast(PIN_START_BUTTON);

      if (button or robot.missionStart)
      {
        start();

        desiredVelocity = 0;
        desiredHeading = 0;
    
        endTime = time_sec + 0.020;
        state = 10;
      }
      break;

    case 10: // 
      if (time_sec > endTime)
      {
        desiredVelocity = 1;  // should be in meters/sec
        desiredHeading = 0;
        useHeadingCtrl = true;

        endTime = time_sec + 1/desiredVelocity; // approximatly 1m
        state = 11;
      }
      break;
    
    case 11: 
      if (time_sec > endTime)
      {
        
        desiredVelocity = 0.5;  // should be in meters/sec
        desiredHeading = 0;
        // desiredTurnrate = desiredVelocity/turnRadius; // rad/s

        endTime = time_sec + 0.15;
        state = 12;
      }
      break;
    
    case 12: 
      if (time_sec > endTime)
      {
        
        desiredVelocity = 0.5;  // should be in meters/sec
        desiredHeading = -M_PI/2;
        // desiredTurnrate = desiredVelocity/turnRadius; // rad/s

        endTime = time_sec + 1.5;
        state = 100;
      }
      break;
    case 100:
      if (time_sec > endTime)
      {
        stop(0.3);
      }
      break;

    default:
      if (time_sec > endTime)
      {
        finished();
      }
      break;
  }
}


void VelTest()
{ 
  bool button;
  switch (state)
  { // run mission, initial value
    case 0: // State 0 is just inactive, waiting for the start signal.
      button = digitalReadFast(PIN_START_BUTTON);
      if (button or robot.missionStart)
      { // starting by a short time to get zero velocity data to the log
        // reset for new run
        start();
        
        desiredVelocity = 0;
        endTime = time_sec + 0.020; // new state to end after 20ms
        state = 10;
      }
      break;
    case 10: // Waiting for first step (zero velocity to log) to finish.
      if (time_sec > endTime)
      { // change to next values - drive
        desiredVelocity = 1.3;
        endTime = time_sec + 0.6 ; // ~ 0.5 second
        state = 11;
      }
      break;
    case 11: // First step
      if (time_sec > endTime)
      { // change to next values
        desiredVelocity = 0.8;
        endTime = time_sec + 0.3;
        state = 12;
      }
      break;
    case 12: // Second step
      // test if this state is finished
      if (time_sec > endTime)
      { // change to next values
        desiredVelocity = 0.3;
        endTime = time_sec + 0.3;
        state = 100;
      }
      break;
    case 13: // Second step
      // test if this state is finished
      if (time_sec > endTime)
      { // change to next values
        desiredVelocity = 0.3;
        endTime = time_sec + 0.3;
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