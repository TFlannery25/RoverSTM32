/*
 * DriveControl.h
 *
 *  Created on: Dec 18, 2026
 *      Author: Tim Flannery
 */

#ifndef INC_DRIVECONTROL_H_
#define INC_DRIVECONTROL_H_

#include "WheelSensor.h"   // for Wheel, NUM_WHEELS

// Decides what each wheel should do this tick, given the latest Pi command
// and each wheel's own measured speed. Doesn't touch any GPIO/PWM/HAL itself --
// MotorTestTask still owns actually applying the result (setMotor() /
// setMotorBrake() / the STBY pin write), exactly like it already does for
// every other mode. This file is purely the decision, not the actuation.
struct DriveDecision {
    int32_t duty[NUM_WHEELS];  // PWM compare value per wheel, signed, already
                                 // within the actuator's real range
    bool stbyOn;                 // false => real hardware e-stop (timeout)
    bool brakeAll;                // true  => short brake all four (enabled=0)
};

// Call once, before the first DriveControl_Update(), with the PWM
// autoreload value (the same `arr` MotorTestTask already reads at startup) --
// the four PidController instances need to know their real output range
// before they can be constructed.
void DriveControl_Init(uint32_t arr);

// Call once per 20ms tick while mode 6 is active.
DriveDecision DriveControl_Update();

// Call whenever mode 6 is (re-)entered, or any other time the drive history
// should be forgotten entirely -- mirrors PidController::reset(), just for
// all four wheels at once.
void DriveControl_Reset();



#endif /* INC_DRIVECONTROL_H_ */
