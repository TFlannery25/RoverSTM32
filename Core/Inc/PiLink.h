/*
 * PiLink.h
 *
 * Pi <-> STM32 serial protocol: CRC16, frame packing, and the
 *  dedicated UART-TX task/queue so IMU and wheel/status
 *  frames never interleave on the wire.
 *
 *  Created on: Oct 11, 2026
 *      Author: Tim Flannery
 */

#ifndef INC_PILINK_H_
#define INC_PILINK_H_

 #include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"

class PiLink {
public:
    // Call once from main(), in USER CODE BEGIN 2, alongside the existing
    // xTaskCreate(ImuTask, ...) call — before osKernelStart().
    static void init();

    // Call from ImuTask every loop iteration — no throttling. This is the
    // real 50 Hz telemetry stream, not the old once-per-second debug print.
    // yawUnwrapped is the filter's internal, unwrapped yaw; this wraps it
    // to [-pi, +pi] itself right before it goes on the wire, so ImuTask's
    // own yaw state is never touched.
    static void sendImuFrame(uint32_t timestampMs, float yawUnwrapped,
                              float gxRadS, float gyRadS, float gzRadS,
                              float axMs2, float ayMs2, float azMs2);

    // Call once per loop with a single WheelSensor_GetSnapshot() result's
    // fields, so the four counts and the timestamp are from the same instant.
    static void sendWheelsFrame(uint32_t timestampMs,
                                int32_t lf, int32_t lr, int32_t rf, int32_t rr);

    // Call from HAL_UART_TxCpltCallback() in main.cpp's USER CODE BEGIN 4,
    // guarded by `if (huart->Instance == USART2)`.
    static void onTxComplete();

    // Decoded, most recent valid 0x10 (velocity command) frame. ageMs is
    // computed fresh on every call (HAL_GetTick() - time of last good frame),
    // so callers do the 250 ms timeout check themselves rather than PiLink
    // knowing anything about motors/STBY/brake — same separation as
    // WheelSensor owning sensors and MotorTest owning actuation.
    struct DriveCommand {
        bool     enabled;      // flags bit 0
        int16_t  leftTarget;   // 0.1 counts/s, signed, negative = reverse
        int16_t  rightTarget;  // 0.1 counts/s, signed
        uint8_t  seq;
        uint32_t ageMs;        // ms since received; UINT32_MAX if never received
    };
    static constexpr uint32_t kCmdTimeoutMs = 250;

    static DriveCommand getDriveCommand();

    // Call from HAL_UART_RxCpltCallback() in main.cpp's USER CODE BEGIN 4,
    // guarded by `if (huart->Instance == USART2)` — the RX counterpart to
    // onTxComplete(), a different HAL callback (HAL_UART_RxCpltCallback vs
    // HAL_UART_TxCpltCallback).
    static void onRxByte();

private:
    static constexpr uint8_t kSync          = 0xA5;
    static constexpr uint8_t kMsgImu        = 0x01;
    static constexpr size_t  kImuPayloadLen = 33;  // seq+ts+yaw+gyro(3)+accel(3)
    static constexpr size_t  kImuFrameLen   = 3 + kImuPayloadLen + 2;  // 38

    static constexpr uint8_t kMsgWheels        = 0x02;
    static constexpr size_t  kWheelsPayloadLen = 21;  // seq+ts+4*i32
    static constexpr size_t  kWheelsFrameLen   = 3 + kWheelsPayloadLen + 2;  // 26

    static constexpr size_t kTxQueueLen = 4;   // frames allowed in flight
    static constexpr size_t kMaxFrameLen = 48; // headroom over the 38-byte IMU frame

    static constexpr uint8_t  kMsgDrive        = 0x10;
    static constexpr size_t   kDrivePayloadLen = 6;   // seq+flags+left+right
    static constexpr size_t   kDriveFrameLen   = 3 + kDrivePayloadLen + 2;  // 11

    static constexpr size_t kRxBufLen       = 32;  // generous over the 11-byte frame
    static constexpr size_t kRxByteQueueLen = 64;

    struct TxItem {
        uint8_t data[kMaxFrameLen];
        size_t  len;
    };

    static uint16_t crc16CcittFalse(const uint8_t* data, size_t len);
    static float    wrapToPi(float angle);
    static void     uartTxTask(void* argument);

    static void uartRxTask(void* argument);

    static QueueHandle_t     txQueue_;
    static SemaphoreHandle_t txDoneSem_;
    static uint8_t imuSeq_;
    static uint8_t wheelsSeq_;

    static QueueHandle_t rxByteQueue_;
    static uint8_t       rxByte_;       // single-byte IT receive target, reused every byte

    static uint8_t  driveFlags_;
    static int16_t  driveLeft_;
    static int16_t  driveRight_;
    static uint8_t  driveSeq_;
    static uint32_t driveRxMs_;   // HAL_GetTick() at last valid 0x10 frame; 0 = none yet
};

#endif /* INC_PILINK_H_ */
