// WheelSensor.h
#pragma once
#include <cstdint>

enum Wheel { LF = 0, LR, RF, RR, NUM_WHEELS };

void     WheelSensor_Init();
void    WheelSensor_SetDirection(Wheel w, int8_t dir);
float    WheelSensor_GetRpm(Wheel w);
int32_t WheelSensor_GetCount(Wheel w);


