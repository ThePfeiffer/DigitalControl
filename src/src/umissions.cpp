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
