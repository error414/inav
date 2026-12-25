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

#include <stdint.h>

#include "platform.h"

#ifdef USE_I2C_DEVICE_CONFIG

#include "config/parameter_group.h"

#include "drivers/bus.h"
#include "drivers/resource.h"

#define I2C_DEVICE_CONFIG_BUS_DEFAULT 0     // keep the bus the target defines

// The order is the order of the fields in the stored configuration.
// Add new families at the end only, never reorder or remove entries.
typedef enum {
    I2C_DEVICE_FAMILY_BARO = 0,
    I2C_DEVICE_FAMILY_MAG,
    I2C_DEVICE_FAMILY_PITOT,
    I2C_DEVICE_FAMILY_RANGEFINDER,
    I2C_DEVICE_FAMILY_TEMPERATURE,
    I2C_DEVICE_FAMILY_CURRENT_METER,
    I2C_DEVICE_FAMILY_OLED,
    I2C_DEVICE_FAMILY_IRLOCK,
    I2C_DEVICE_FAMILY_IO_EXPANDER,
    I2C_DEVICE_FAMILY_COUNT
} i2cDeviceFamily_e;

typedef struct i2cDeviceConfig_s {
    uint8_t bus[I2C_DEVICE_FAMILY_COUNT];   // hardware I2C bus number counted from 1, I2C_DEVICE_CONFIG_BUS_DEFAULT for the target bus
} i2cDeviceConfig_t;

PG_DECLARE(i2cDeviceConfig_t, i2cDeviceConfig);

I2CDevice i2cDeviceConfigBus(resourceOwner_e owner, I2CDevice defaultBus);

#endif
