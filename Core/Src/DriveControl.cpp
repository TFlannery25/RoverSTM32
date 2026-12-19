/*
 * DriveControl.cpp
 *
 *  Created on: Dec 18, 2026
 *      Author: Tim Flannery
 */

#include "DriveControl.h"
#include "PidController.h"
#include "PiLink.h"
#include "WheelSensor.h"

volatile float g_wheelTargetCps[NUM_WHEELS] = {0};

namespace {
PidController* wheelPids[NUM_WHEELS] = {nullptr};

}

void DriveControl_Init(uint32_t arr) {
	if(wheelPids[0] == nullptr)
	{
		const float outMax = static_cast<float>(arr);
		const float outMin = -outMax;

		wheelPids[0] = new PidController(8.0f, 15.0f, 0.15f, 0.02f, outMin, outMax);
		wheelPids[1] = new PidController(8.0f, 15.0f, 0.15f, 0.02f, outMin, outMax);
		wheelPids[2] = new PidController(8.0f, 15.0f, 0.15f, 0.02f, outMin, outMax);
		wheelPids[3] = new PidController(8.0f, 15.0f, 0.15f, 0.02f, outMin, outMax);
	}
}

void DriveControl_Reset() {
	for (int i = 0; i < NUM_WHEELS; i++)
	{
		wheelPids[i]->reset();
	}
}

DriveDecision DriveControl_Update() {
    DriveDecision d{};

    PiLink::DriveCommand dc = PiLink::getDriveCommand();

    if (dc.ageMs > PiLink::kCmdTimeoutMs) {
        // Hardware e-stop: outputs disabled, no brake request, no duty.
        d.stbyOn = false;
        d.brakeAll = false;
        for (int i = 0; i < NUM_WHEELS; ++i) d.duty[i] = 0;
        DriveControl_Reset();
    } else if (!dc.enabled) {
        // Commanded stop: short brake -- driver stays enabled (STBY high),
        // IN1/IN2 both driven high is what setMotorBrake() does with this.
        d.stbyOn = true;
        d.brakeAll = true;
        for (int i = 0; i < NUM_WHEELS; ++i) d.duty[i] = 0;
        DriveControl_Reset();
    } else {
        // Enabled and fresh: per-wheel PID drive.
        d.stbyOn = true;
        d.brakeAll = false;

        for (int i = 0; i < NUM_WHEELS; ++i) {
            // LF/LR chase the left-side target, RF/RR chase the right-side
            // target. dc.leftTarget/rightTarget are wire units (0.1 counts/s);
            // WheelSensor_GetCountsPerSec() is real counts/s, so divide by 10
            // before they reach the same update() call.
            float targetCps = (i == LF || i == LR) ? (dc.leftTarget / 10.0f)
                                                    : (dc.rightTarget / 10.0f);
            g_wheelTargetCps[i] = targetCps;
            float measuredCps = WheelSensor_GetCountsPerSec((Wheel)i);

            float output = wheelPids[i]->update(targetCps, measuredCps);
            d.duty[i] = static_cast<int32_t>(output);
        }
    }

    return d;
}


