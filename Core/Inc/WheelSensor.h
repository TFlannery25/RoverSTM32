// WheelSensor.h
#pragma once
#include <cstdint>

enum Wheel { LF = 0, LR, RF, RR, NUM_WHEELS };

void     WheelSensor_Init();
void    WheelSensor_SetDirection(Wheel w, int8_t dir);
float    WheelSensor_GetRpm(Wheel w);
int32_t WheelSensor_GetCount(Wheel w);
float WheelSensor_GetCountsPerSec(Wheel w);

struct WheelSnapshot {
    int32_t  count[NUM_WHEELS];
    uint32_t timestampMs;
};

WheelSnapshot WheelSensor_GetSnapshot();
