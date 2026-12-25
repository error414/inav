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

#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#ifdef USE_I2C_DEVICE_CONFIG

#include "config/parameter_group.h"
#include "config/parameter_group_ids.h"

#include "drivers/bus.h"
#include "drivers/i2c_device_config.h"

#define I2C_DEVICE_FAMILY_UNKNOWN I2C_DEVICE_FAMILY_COUNT

PG_REGISTER(i2cDeviceConfig_t, i2cDeviceConfig, PG_I2C_DEVICE_CONFIG, 0);

// The family follows from the owner the driver passes to busDeviceInit()
static i2cDeviceFamily_e i2cDeviceFamily(resourceOwner_e owner)
{
    switch (owner) {
    case OWNER_BARO:
        return I2C_DEVICE_FAMILY_BARO;
    case OWNER_COMPASS:
        return I2C_DEVICE_FAMILY_MAG;
    case OWNER_AIRSPEED:
        return I2C_DEVICE_FAMILY_PITOT;
    case OWNER_RANGEFINDER:
        return I2C_DEVICE_FAMILY_RANGEFINDER;
    case OWNER_TEMPERATURE:
    case OWNER_1WIRE:
        return I2C_DEVICE_FAMILY_TEMPERATURE;
    case OWNER_CURRENT_METER:
        return I2C_DEVICE_FAMILY_CURRENT_METER;
    case OWNER_OLED_DISPLAY:
        return I2C_DEVICE_FAMILY_OLED;
    case OWNER_IRLOCK:
        return I2C_DEVICE_FAMILY_IRLOCK;
    case OWNER_IO_EXPANDER:
        return I2C_DEVICE_FAMILY_IO_EXPANDER;
    default:
        return I2C_DEVICE_FAMILY_UNKNOWN;
    }
}

static bool i2cDeviceConfigBusIsEnabled(uint8_t bus)
{
    switch (bus) {
#ifdef USE_I2C_DEVICE_1
    case 1:
        return true;
#endif
#ifdef USE_I2C_DEVICE_2
    case 2:
        return true;
#endif
#ifdef USE_I2C_DEVICE_3
    case 3:
        return true;
#endif
#ifdef USE_I2C_DEVICE_4
    case 4:
        return true;
#endif
    default:
        return false;
    }
}

I2CDevice i2cDeviceConfigBus(resourceOwner_e owner, I2CDevice defaultBus)
{
    const i2cDeviceFamily_e family = i2cDeviceFamily(owner);

    if (family == I2C_DEVICE_FAMILY_UNKNOWN) {
        return defaultBus;
    }

    const uint8_t bus = i2cDeviceConfig()->bus[family];

    if (bus == I2C_DEVICE_CONFIG_BUS_DEFAULT || !i2cDeviceConfigBusIsEnabled(bus)) {
        return defaultBus;
    }

    return (I2CDevice)(bus - 1);
}

#endif
