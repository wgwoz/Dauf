/*******************************************************************************
Copyright � 2015, STMicroelectronics International N.V.
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:
    * Redistributions of source code must retain the above copyright
      notice, this list of conditions and the following disclaimer.
    * Redistributions in binary form must reproduce the above copyright
      notice, this list of conditions and the following disclaimer in the
      documentation and/or other materials provided with the distribution.
    * Neither the name of STMicroelectronics nor the
      names of its contributors may be used to endorse or promote products
      derived from this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE, AND
NON-INFRINGEMENT OF INTELLECTUAL PROPERTY RIGHTS ARE DISCLAIMED.
IN NO EVENT SHALL STMICROELECTRONICS INTERNATIONAL N.V. BE LIABLE FOR ANY
DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES
(INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND
ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
(INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
********************************************************************************/

/**
 * @file VL53L0X_i2c.c
 *
 * Copyright (C) 2014 ST MicroElectronics
 *
 * provide variable word size byte/Word/dword VL6180x register access via i2c
 *
 */
// Replaces Api/platform/src/vl53l0x_platform.c
// I2cDevAddr holds the 7-bit address (default 0x29)
#include <string.h>
#include "vl53l0x_platform.h"
#include "vl53l0x_api.h"
#include "hardware/i2c.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#define TOF_I2C     i2c0   // change to match your wiring
#define TIMEOUT_US  10000
#define MAX_XFER    64

static SemaphoreHandle_t bus_mutex;

// Pass in the mutex that already guards the bus (i2c_mutex in Dauf.c)
void vl53l0x_bus_init(SemaphoreHandle_t mutex) {
    configASSERT(mutex);
    bus_mutex = mutex;
}

VL53L0X_Error VL53L0X_LockSequenceAccess(VL53L0X_DEV Dev) { (void)Dev; return VL53L0X_ERROR_NONE; }
VL53L0X_Error VL53L0X_UnlockSequenceAccess(VL53L0X_DEV Dev) { (void)Dev; return VL53L0X_ERROR_NONE; }

VL53L0X_Error VL53L0X_WriteMulti(VL53L0X_DEV Dev, uint8_t index, uint8_t *pdata, uint32_t count) {
    uint8_t buf[MAX_XFER + 1];
    if (count > MAX_XFER) return VL53L0X_ERROR_INVALID_PARAMS;
    buf[0] = index;
    memcpy(&buf[1], pdata, count);

    xSemaphoreTake(bus_mutex, portMAX_DELAY);
    int n = i2c_write_timeout_us(TOF_I2C, Dev->I2cDevAddr, buf, count + 1, false, TIMEOUT_US);
    xSemaphoreGive(bus_mutex);

    return n == (int)(count + 1) ? VL53L0X_ERROR_NONE : VL53L0X_ERROR_CONTROL_INTERFACE;
}

VL53L0X_Error VL53L0X_ReadMulti(VL53L0X_DEV Dev, uint8_t index, uint8_t *pdata, uint32_t count) {
    xSemaphoreTake(bus_mutex, portMAX_DELAY);
    int n = i2c_write_timeout_us(TOF_I2C, Dev->I2cDevAddr, &index, 1, true, TIMEOUT_US);
    if (n == 1)
        n = i2c_read_timeout_us(TOF_I2C, Dev->I2cDevAddr, pdata, count, false, TIMEOUT_US);
    xSemaphoreGive(bus_mutex);

    return n == (int)count ? VL53L0X_ERROR_NONE : VL53L0X_ERROR_CONTROL_INTERFACE;
}

VL53L0X_Error VL53L0X_WrByte(VL53L0X_DEV Dev, uint8_t index, uint8_t data) {
    return VL53L0X_WriteMulti(Dev, index, &data, 1);
}

VL53L0X_Error VL53L0X_WrWord(VL53L0X_DEV Dev, uint8_t index, uint16_t data) {
    uint8_t b[2] = { data >> 8, data & 0xFF };
    return VL53L0X_WriteMulti(Dev, index, b, 2);
}

VL53L0X_Error VL53L0X_WrDWord(VL53L0X_DEV Dev, uint8_t index, uint32_t data) {
    uint8_t b[4] = { data >> 24, data >> 16, data >> 8, data };
    return VL53L0X_WriteMulti(Dev, index, b, 4);
}

VL53L0X_Error VL53L0X_RdByte(VL53L0X_DEV Dev, uint8_t index, uint8_t *data) {
    return VL53L0X_ReadMulti(Dev, index, data, 1);
}

VL53L0X_Error VL53L0X_RdWord(VL53L0X_DEV Dev, uint8_t index, uint16_t *data) {
    uint8_t b[2];
    VL53L0X_Error e = VL53L0X_ReadMulti(Dev, index, b, 2);
    if (e == VL53L0X_ERROR_NONE) *data = ((uint16_t)b[0] << 8) | b[1];
    return e;
}

VL53L0X_Error VL53L0X_RdDWord(VL53L0X_DEV Dev, uint8_t index, uint32_t *data) {
    uint8_t b[4];
    VL53L0X_Error e = VL53L0X_ReadMulti(Dev, index, b, 4);
    if (e == VL53L0X_ERROR_NONE)
        *data = ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8) | b[3];
    return e;
}

VL53L0X_Error VL53L0X_UpdateByte(VL53L0X_DEV Dev, uint8_t index, uint8_t AndData, uint8_t OrData) {
    uint8_t d;
    VL53L0X_Error e = VL53L0X_RdByte(Dev, index, &d);
    if (e != VL53L0X_ERROR_NONE) return e;
    return VL53L0X_WrByte(Dev, index, (d & AndData) | OrData);
}

VL53L0X_Error VL53L0X_PollingDelay(VL53L0X_DEV Dev) {
    (void)Dev;
    vTaskDelay(pdMS_TO_TICKS(2));
    return VL53L0X_ERROR_NONE;
}