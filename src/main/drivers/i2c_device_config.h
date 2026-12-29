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
#include <stdint.h>

#include "platform.h"

#include "drivers/bus.h"

// No bus to look for the device on. I2CINVALID cannot mark it: it is also BUS_I2C_EMULATED (soft I2C)
#define I2C_DEVICE_NO_BUS   ((I2CDevice)I2CDEV_COUNT)

#ifdef USE_I2C_DEVICE_CONFIG

#include "config/parameter_group.h"

#include "drivers/resource.h"

#define I2C_DEVICE_CONFIG_BUS_DEFAULT       0   // keep the bus the target defines
#define I2C_DEVICE_CONFIG_ADDRESS_DEFAULT   0   // keep the address the target defines

// The order is the order of the fields in the stored configuration.
// Add new families at the end only, never reorder or remove entries. A new family changes the
// layout of i2cDeviceConfig_t (address[] and baroBusType move), so bump the PG version with it.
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

// Where the devices of a family are looked for
typedef enum {
    I2C_DEVICE_BUS_TYPE_BOARD = 0,  // the descriptor of the board when there is one (SPI), otherwise I2C
    I2C_DEVICE_BUS_TYPE_I2C,        // I2C only, the descriptors of the board are skipped
} i2cDeviceBusType_e;

typedef struct i2cDeviceConfig_s {
    uint8_t bus[I2C_DEVICE_FAMILY_COUNT];       // hardware I2C bus number counted from 1, I2C_DEVICE_CONFIG_BUS_DEFAULT for the target bus
    uint8_t address[I2C_DEVICE_FAMILY_COUNT];   // 7-bit I2C address, I2C_DEVICE_CONFIG_ADDRESS_DEFAULT for the target address
    uint8_t baroBusType;                        // i2cDeviceBusType_e
} i2cDeviceConfig_t;

PG_DECLARE(i2cDeviceConfig_t, i2cDeviceConfig);

// I2C_DEVICE_NO_BUS when the user set a bus the board does not have
I2CDevice i2cDeviceConfigBus(resourceOwner_e owner, I2CDevice defaultBus);
uint8_t i2cDeviceConfigAddress(resourceOwner_e owner, uint8_t defaultAddress);

// True when the user set the I2C address of the owner's family
bool i2cDeviceConfigAddressIsSet(resourceOwner_e owner);

// True when the devices of the owner's family are looked for on I2C only
bool i2cDeviceConfigI2COnly(resourceOwner_e owner);

#endif
