/*
 * PiLink.cpp
 *
 *  Created on: Oct 11, 2026
 *      Author: Tim Flannery
 */


#include "PiLink.h"
#include "task.h"
#include <cstring>
#include <cmath>

extern UART_HandleTypeDef huart2;  // declared in main.cpp

QueueHandle_t     PiLink::txQueue_   = nullptr;
SemaphoreHandle_t PiLink::txDoneSem_ = nullptr;
uint8_t           PiLink::imuSeq_    = 0;
uint8_t PiLink::wheelsSeq_ = 0;

QueueHandle_t PiLink::rxByteQueue_ = nullptr;
uint8_t       PiLink::rxByte_      = 0;

uint8_t  PiLink::driveFlags_ = 0;
int16_t  PiLink::driveLeft_  = 0;
int16_t  PiLink::driveRight_ = 0;
uint8_t  PiLink::driveSeq_   = 0;
uint32_t PiLink::driveRxMs_  = 0;

void PiLink::init() {
    txQueue_     = xQueueCreate(kTxQueueLen, sizeof(TxItem));
    txDoneSem_   = xSemaphoreCreateBinary();
    rxByteQueue_ = xQueueCreate(kRxByteQueueLen, sizeof(uint8_t));

    xTaskCreate(uartTxTask, "UartTxTask", 256, nullptr, tskIDLE_PRIORITY + 1, nullptr);
    xTaskCreate(uartRxTask, "UartRxTask", 256, nullptr, tskIDLE_PRIORITY + 1, nullptr);

    HAL_UART_Receive_IT(&huart2, &rxByte_, 1);  // first byte armed; re-armed in onRxByte()
}

void PiLink::onRxByte() {
    BaseType_t higherPriorityWoken = pdFALSE;
    xQueueSendFromISR(rxByteQueue_, &rxByte_, &higherPriorityWoken);
    HAL_UART_Receive_IT(&huart2, &rxByte_, 1);  // re-arm immediately for the next byte
    portYIELD_FROM_ISR(higherPriorityWoken);
}

void PiLink::uartRxTask(void*) {
    uint8_t buf[kRxBufLen];
    size_t  len = 0;

    for (;;) {
        uint8_t b;
        if (xQueueReceive(rxByteQueue_, &b, portMAX_DELAY) != pdTRUE) continue;

        if (len >= kRxBufLen) len = 0;  // shouldn't happen at these sizes/rates
        buf[len++] = b;

        for (;;) {
            size_t idx = 0;
            bool found = false;
            for (; idx < len; idx++) { if (buf[idx] == kSync) { found = true; break; } }
            if (!found) { len = 0; break; }
            if (idx > 0) { std::memmove(buf, buf + idx, len - idx); len -= idx; }

            if (len < 3) break;  // need sync+type+length at least

            uint8_t msgType = buf[1];
            uint8_t plen    = buf[2];
            size_t  frameLen = 3 + plen + 2;

            if (frameLen > kRxBufLen) {
                // a garbled length byte can't be a real frame — drop just the
                // sync byte and keep scanning
                std::memmove(buf, buf + 1, len - 1); len -= 1;
                continue;
            }
            if (len < frameLen) break;  // wait for the rest of this frame

            uint16_t crcRx   = buf[3 + plen] | (static_cast<uint16_t>(buf[3 + plen + 1]) << 8);
            uint16_t crcCalc = crc16CcittFalse(&buf[1], 2 + plen);

            if (crcRx != crcCalc) {
                // bad frame: drop just the one sync byte, resync from the next
                std::memmove(buf, buf + 1, len - 1); len -= 1;
                continue;
            }

            if (msgType == kMsgDrive && plen == kDrivePayloadLen) {
                const uint8_t* p = &buf[3];
                taskENTER_CRITICAL();
                driveSeq_   = p[0];
                driveFlags_ = p[1];
                std::memcpy(&driveLeft_,  p + 2, 2);
                std::memcpy(&driveRight_, p + 4, 2);
                driveRxMs_  = HAL_GetTick();
                taskEXIT_CRITICAL();
            }
            // valid CRC but a type/length we don't handle: consumed, ignored

            std::memmove(buf, buf + frameLen, len - frameLen);
            len -= frameLen;
        }
    }
}

PiLink::DriveCommand PiLink::getDriveCommand() {
    DriveCommand cmd;
    taskENTER_CRITICAL();
    cmd.enabled     = (driveFlags_ & 0x01) != 0;
    cmd.leftTarget  = driveLeft_;
    cmd.rightTarget = driveRight_;
    cmd.seq         = driveSeq_;
    uint32_t rxMs   = driveRxMs_;
    taskEXIT_CRITICAL();

    cmd.ageMs = (rxMs == 0) ? UINT32_MAX : (HAL_GetTick() - rxMs);
    return cmd;
}

uint16_t PiLink::crc16CcittFalse(const uint8_t* data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                                 : static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

float PiLink::wrapToPi(float angle) {
    while (angle > static_cast<float>(M_PI))  angle -= 2.0f * static_cast<float>(M_PI);
    while (angle < -static_cast<float>(M_PI)) angle += 2.0f * static_cast<float>(M_PI);
    return angle;
}

void PiLink::sendImuFrame(uint32_t timestampMs, float yawUnwrapped,
                           float gxRadS, float gyRadS, float gzRadS,
                           float axMs2, float ayMs2, float azMs2) {
    if (txQueue_ == nullptr) return;  // init() not called yet — drop silently

    TxItem  item;
    uint8_t payload[kImuPayloadLen];
    size_t  p = 0;

    payload[p++] = imuSeq_++;  // wraps at 256 on its own

    std::memcpy(&payload[p], &timestampMs, 4); p += 4;

    float yaw = wrapToPi(yawUnwrapped);
    std::memcpy(&payload[p], &yaw, 4); p += 4;

    std::memcpy(&payload[p], &gxRadS, 4); p += 4;
    std::memcpy(&payload[p], &gyRadS, 4); p += 4;
    std::memcpy(&payload[p], &gzRadS, 4); p += 4;
    std::memcpy(&payload[p], &axMs2, 4); p += 4;
    std::memcpy(&payload[p], &ayMs2, 4); p += 4;
    std::memcpy(&payload[p], &azMs2, 4); p += 4;  // p == 33

    size_t f = 0;
    item.data[f++] = kSync;
    item.data[f++] = kMsgImu;
    item.data[f++] = static_cast<uint8_t>(kImuPayloadLen);
    std::memcpy(&item.data[f], payload, kImuPayloadLen); f += kImuPayloadLen;

    uint16_t crc = crc16CcittFalse(&item.data[1], 2 + kImuPayloadLen);  // type+len+payload
    item.data[f++] = crc & 0xFF;
    item.data[f++] = (crc >> 8) & 0xFF;
    item.len = f;  // 38

    // Non-blocking: if the queue is already full (TX falling behind), drop
    // this frame rather than stall ImuTask. The seq gap tells the Pi a
    // frame was lost.
    xQueueSend(txQueue_, &item, 0);
}

void PiLink::sendWheelsFrame(uint32_t timestampMs,
                              int32_t lf, int32_t lr, int32_t rf, int32_t rr)
{
    if (txQueue_ == nullptr) return;  // init() not called yet — drop silently

    TxItem  item;
    uint8_t payload[kWheelsPayloadLen];
    size_t  p = 0;

    payload[p++] = wheelsSeq_++;  // wraps at 256 on its own, separate from imuSeq_

    std::memcpy(&payload[p], &timestampMs, 4); p += 4;
    std::memcpy(&payload[p], &lf, 4); p += 4;
    std::memcpy(&payload[p], &lr, 4); p += 4;
    std::memcpy(&payload[p], &rf, 4); p += 4;
    std::memcpy(&payload[p], &rr, 4); p += 4;  // p == 21

    size_t f = 0;
    item.data[f++] = kSync;
    item.data[f++] = kMsgWheels;
    item.data[f++] = static_cast<uint8_t>(kWheelsPayloadLen);
    std::memcpy(&item.data[f], payload, kWheelsPayloadLen); f += kWheelsPayloadLen;

    uint16_t crc = crc16CcittFalse(&item.data[1], 2 + kWheelsPayloadLen);  // type+len+payload
    item.data[f++] = crc & 0xFF;
    item.data[f++] = (crc >> 8) & 0xFF;
    item.len = f;  // 26

    // Non-blocking: cumulative counts mean a dropped frame costs nothing —
    // the next frame carries the correct running total.
    xQueueSend(txQueue_, &item, 0);
}

void PiLink::onTxComplete() {
    BaseType_t higherPriorityWoken = pdFALSE;
    xSemaphoreGiveFromISR(txDoneSem_, &higherPriorityWoken);
    portYIELD_FROM_ISR(higherPriorityWoken);
}

void PiLink::uartTxTask(void*) {
    TxItem item;
    for (;;) {
        if (xQueueReceive(txQueue_, &item, portMAX_DELAY) == pdTRUE) {
        	if (HAL_UART_Transmit_DMA(&huart2, item.data, item.len) == HAL_OK) {
        		xSemaphoreTake(txDoneSem_, portMAX_DELAY);  // waits for HAL_UART_TxCpltCallback
        	}
        	// if it wasn't HAL_OK, the transfer never started — drop this
        	// frame and move on instead of blocking on a completion that
        	// will never arrive
        }
    }
}

