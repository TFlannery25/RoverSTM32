/*
 * PidController.cpp
 *
 *  Created on: Dec 17, 2026
 *      Author: Tim Flannery
 */

#include "PidController.h"

PidController::PidController(float kp, float ki, float kd, float sampleTimeS,
                              float outputMin, float outputMax)
    : kp(kp), ki(ki), kd(kd), sampleTimeS(sampleTimeS),
      outputMin(outputMin), outputMax(outputMax)
{
    reset();
}

void PidController::reset() {
	accumulated_total = 0;
	prev = false;
}

float PidController::update(float target, float measured) {
    float error = target - measured;

    // --- P ---
    float p = kp * error;

    // --- D ---
    float D = 0;
    if(prev)
    {
    	D = kd * (-(measured - prev_measured)/ sampleTimeS);
    }

    prev_measured = measured;
    prev = true;

    // --- I ---
    float I = ki * accumulated_total;

    float temp_output = p + I + D;
    if(!(temp_output >= outputMax && error > 0) && !(temp_output <= outputMin && error < 0))
    {
    	accumulated_total = accumulated_total + error * sampleTimeS;
    	I = ki * accumulated_total;
    }

    float output = p + I + D;

    if(output > outputMax)
    {
    	output = outputMax;
    }
    if(output < outputMin)
    {
    	output = outputMin;
    }

    return output;
}


