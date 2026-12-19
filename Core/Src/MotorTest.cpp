// MotorTest.cpp
#include "main.h"
#include "cmsis_os.h"
#include <cstdlib>
#include "WheelSensor.h"
#include "PiLink.h"
#include "DriveControl.h"

extern ADC_HandleTypeDef hadc1;
extern TIM_HandleTypeDef htim1;

struct MotorChannel {
    uint32_t      timChannel;
    GPIO_TypeDef* in1Port; uint16_t in1Pin;
    GPIO_TypeDef* in2Port; uint16_t in2Pin;
    int8_t        invert;    // -1 if this wheel runs backward for "forward"
};


static MotorChannel wheels[NUM_WHEELS] = {
    { TIM_CHANNEL_1, LF_IN1_GPIO_Port, LF_IN1_Pin, LF_IN2_GPIO_Port, LF_IN2_Pin,  1 },
    { TIM_CHANNEL_2, LR_IN1_GPIO_Port, LR_IN1_Pin, LR_IN2_GPIO_Port, LR_IN2_Pin,  1 },
    { TIM_CHANNEL_3, RF_IN1_GPIO_Port, RF_IN1_Pin, RF_IN2_GPIO_Port, RF_IN2_Pin,  1 },
    { TIM_CHANNEL_4, RR_IN1_GPIO_Port, RR_IN1_Pin, RR_IN2_GPIO_Port, RR_IN2_Pin,  1 },
};

volatile int32_t g_dutyPercent = 0;
volatile int32_t g_mode        = 0;
static const int32_t NUM_MODES = 7;

volatile int32_t g_wheelCount[NUM_WHEELS] = {0};
volatile float    g_wheelRpm[NUM_WHEELS]   = {0};
volatile float g_wheelCps[NUM_WHEELS] = {0};

static constexpr int32_t kDutySlewPercentPerTick = 25; // placeholder ramp rate, %/tick (20ms tick)

// one persistent duty value per wheel, carried across loop iterations
// (previous modes don't use this — they drive from the knob directly each tick)
static int32_t s_driveDuty[NUM_WHEELS] = {0, 0, 0, 0};

static void setMotor(Wheel w, const MotorChannel& m, int32_t duty, uint32_t arr)
{
    duty *= m.invert;
    if (duty > 0) {
        WheelSensor_SetDirection(w, 1);
        HAL_GPIO_WritePin(m.in1Port, m.in1Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(m.in2Port, m.in2Pin, GPIO_PIN_RESET);
    } else if (duty < 0) {
        WheelSensor_SetDirection(w, -1);
        HAL_GPIO_WritePin(m.in1Port, m.in1Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(m.in2Port, m.in2Pin, GPIO_PIN_SET);
        duty = -duty;
    } else {
        // coast: leave direction as whatever it last was — a freewheeling
        // wheel keeps spinning the way it was already going, not "direction 0"
        HAL_GPIO_WritePin(m.in1Port, m.in1Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(m.in2Port, m.in2Pin, GPIO_PIN_RESET);
    }
    if ((uint32_t)duty > arr) duty = (int32_t)arr;
    __HAL_TIM_SET_COMPARE(&htim1, m.timChannel, (uint32_t)duty);
}

static int32_t readKnobDuty(uint32_t arr)
{
    const int32_t deadband = 150;
    HAL_ADC_Start(&hadc1);
    int32_t raw = 2048;
    if (HAL_ADC_PollForConversion(&hadc1, 5) == HAL_OK) {
        raw = (int32_t)HAL_ADC_GetValue(&hadc1);
    }
    int32_t centered = raw - 2048;
    if (std::abs(centered) <= deadband) return 0;
    int32_t mag  = std::abs(centered) - deadband;
    int32_t duty = (int32_t)((int64_t)mag * arr / (2047 - deadband));
    return centered < 0 ? -duty : duty;
}

// Moves `current` toward `target` by at most `step`, without overshoot.
static int32_t slewToward(int32_t current, int32_t target, int32_t step) {
    if (current < target) {
        current += step;
        if (current > target) current = target;
    } else if (current > target) {
        current -= step;
        if (current < target) current = target;
    }
    return current;
}

static void setMotorBrake(const MotorChannel& m) {
    // short brake: both legs driven high, PWM compare irrelevant while braking
    HAL_GPIO_WritePin(m.in1Port, m.in1Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(m.in2Port, m.in2Pin, GPIO_PIN_SET);
    __HAL_TIM_SET_COMPARE(&htim1, m.timChannel, 0);
}

extern "C" void MotorTestTask(void* /*arg*/)
{
    const uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim1);

    DriveControl_Init(arr);

    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
    HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, GPIO_PIN_SET);

    GPIO_PinState lastButton = GPIO_PIN_SET;   // B1 is active low
    int32_t lastMode = g_mode;


    for (;;) {
        GPIO_PinState b = HAL_GPIO_ReadPin(USER_BUTTON_GPIO_PORT, USER_BUTTON_PIN);
        if (lastButton == GPIO_PIN_SET && b == GPIO_PIN_RESET) {
            g_mode = (g_mode + 1) % NUM_MODES;
        }
        lastButton = b;

        if (g_mode == 6 && lastMode != 6) {
            DriveControl_Reset();
        }
        lastMode = g_mode;

        bool    stbyOn   = true;
        bool    brakeAll = false;
        int32_t cmd[NUM_WHEELS] = {0, 0, 0, 0};

        if (g_mode == 6) {

            DriveDecision d = DriveControl_Update();

            stbyOn = d.stbyOn;
            brakeAll = d.brakeAll;

            if (!stbyOn)
            {
                s_driveDuty[LF] = s_driveDuty[LR] = s_driveDuty[RF] = s_driveDuty[RR] = 0;
            }
            else if (brakeAll)
            {
                s_driveDuty[LF] = s_driveDuty[LR] = s_driveDuty[RF] = s_driveDuty[RR] = 0;
            }
            else
            {
                int32_t step = kDutySlewPercentPerTick * (int32_t)arr / 100;

                s_driveDuty[LF] = slewToward(s_driveDuty[LF], d.duty[0], step);
                s_driveDuty[LR] = slewToward(s_driveDuty[LR], d.duty[1], step);
                s_driveDuty[RF] = slewToward(s_driveDuty[RF], d.duty[2], step);
                s_driveDuty[RR] = slewToward(s_driveDuty[RR], d.duty[3], step);

            }

            cmd[LF] = s_driveDuty[LF]; cmd[LR] = s_driveDuty[LR];
            cmd[RF] = s_driveDuty[RF]; cmd[RR] = s_driveDuty[RR];

            g_dutyPercent = cmd[LF] * 100 / (int32_t)arr;  // display: left-side duty while Pi-driving

        }
        else {
            int32_t duty = readKnobDuty(arr);

            switch (g_mode) {
                case 0: cmd[LF] = cmd[LR] = cmd[RF] = cmd[RR] = duty; break;
                case 1: cmd[LF] = duty; break;
                case 2: cmd[LR] = duty; break;
                case 3: cmd[RF] = duty; break;
                case 4: cmd[RR] = duty; break;
                case 5: cmd[LF] = cmd[LR] = -duty; cmd[RF] = cmd[RR] = duty; break;
            }

            g_dutyPercent = duty * 100 / (int32_t)arr;
        }

        HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin, stbyOn ? GPIO_PIN_SET : GPIO_PIN_RESET);

        for (int i = 0; i < NUM_WHEELS; ++i) {
            if (brakeAll) {
                setMotorBrake(wheels[i]);
            } else {
                setMotor((Wheel)i, wheels[i], cmd[i], arr);
            }
        }

        WheelSnapshot snap = WheelSensor_GetSnapshot();
        for (int i = 0; i < NUM_WHEELS; ++i) {
            g_wheelCount[i] = snap.count[i];
            g_wheelRpm[i]   = WheelSensor_GetRpm((Wheel)i);
            g_wheelCps[i] = WheelSensor_GetCountsPerSec((Wheel)i);
        }
        PiLink::sendWheelsFrame(snap.timestampMs, snap.count[LF], snap.count[LR], snap.count[RF], snap.count[RR]);

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
