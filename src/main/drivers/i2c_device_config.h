/*
 * This file is part of INAV.
 *
 * INAV is free software: you can redistribute it and/or modify this software
 * under the terms of the GNU General Public License as published by the Free
 * Software Foundation, either version 3 of the License, or (at your option) any
 * later version.
 *
 * INAV is distributed in the hope that it will be useful, but WITHOUT ANY
 * WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR
 * A PARTICULAR PURPOSE. See the GNU General Public License for more details.
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "platform.h"

#ifdef USE_I2C_DEVICE_CONFIG

#include "config/parameter_group.h"

#include "drivers/bus.h"

#define I2C_DEVICE_CONFIG_SLOT_COUNT 8
#define I2C_DEVICE_NONE 0

typedef struct i2cDeviceConfig_s {
    uint8_t device;     // I2C_DEVICE_NONE in an empty slot
    uint8_t bus;        // hardware I2C bus number, counted from 1
} i2cDeviceConfig_t;

PG_DECLARE_ARRAY(i2cDeviceConfig_t, I2C_DEVICE_CONFIG_SLOT_COUNT, i2cDeviceConfig);

const char *i2cDeviceConfigName(uint8_t device);
uint8_t i2cDeviceConfigFind(const char *name, size_t length);
bool i2cDeviceConfigHasDescriptor(uint8_t device);
bool i2cDeviceConfigBusIsEnabled(int bus);
I2CDevice i2cDeviceConfigBus(devHardwareType_e devHw, I2CDevice defaultBus);

#endif
