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
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#ifdef USE_I2C_DEVICE_CONFIG

#include "common/string_light.h"
#include "common/utils.h"

#include "config/parameter_group.h"
#include "config/parameter_group_ids.h"

#include "drivers/bus.h"
#include "drivers/i2c_device_config.h"

typedef struct i2cDeviceEntry_s {
    const char *name;
    uint8_t devHwFirst;
    uint8_t devHwCount;     // chips registered once per possible address take several consecutive DEVHW values
} i2cDeviceEntry_t;

// The device number stored in the configuration is the position in this table + 1.
// Add new devices at the end only, never reorder or remove entries.
static const i2cDeviceEntry_t i2cDeviceTable[] = {
    { "BMP085",         DEVHW_BMP085,               1 },
    { "BMP280",         DEVHW_BMP280,               1 },
    { "BMP388",         DEVHW_BMP388,               1 },
    { "SPL06",          DEVHW_SPL06,                1 },
    { "MS5607",         DEVHW_MS5607,               1 },
    { "MS5611",         DEVHW_MS5611,               1 },
    { "DPS310",         DEVHW_DPS310_0,             2 },
    { "B2SMPB",         DEVHW_B2SMPB,               1 },
    { "HMC5883",        DEVHW_HMC5883,              1 },
    { "QMC5883",        DEVHW_QMC5883,              1 },
    { "QMC5883P",       DEVHW_QMC5883P,             1 },
    { "AK8963",         DEVHW_AK8963,               1 },
    { "AK8975",         DEVHW_AK8975,               1 },
    { "MAG3110",        DEVHW_MAG3110,              1 },
    { "LIS2MDL",        DEVHW_LIS2MDL,              1 },
    { "LIS3MDL",        DEVHW_LIS3MDL,              1 },
    { "IST8310",        DEVHW_IST8310_0,            2 },
    { "IST8308",        DEVHW_IST8308,              1 },
    { "VCM5883",        DEVHW_VCM5883,              1 },
    { "MLX90393",       DEVHW_MLX90393,             1 },
    { "MS4525",         DEVHW_MS4525,               1 },
    { "MS5525",         DEVHW_MS5525,               1 },
    { "DLVR",           DEVHW_DLVR,                 1 },
    { "SRF10",          DEVHW_SRF10,                1 },
    { "VL53L0X",        DEVHW_VL53L0X,              1 },
    { "VL53L1X",        DEVHW_VL53L1X,              1 },
    { "US42",           DEVHW_US42,                 1 },
    { "TERARANGER_EVO", DEVHW_TERARANGER_EVO_I2C,   1 },
    { "TOF10120",       DEVHW_TOF10120_I2C,         1 },
    { "LM75",           DEVHW_LM75_0,               8 },
    { "DS2482",         DEVHW_DS2482,               1 },
    { "UG2864",         DEVHW_UG2864,               1 },
    { "IRLOCK",         DEVHW_IRLOCK,               1 },
    { "PCF8574",        DEVHW_PCF8574,              1 },
    { "INA226",         DEVHW_INA226,               1 },
};

PG_REGISTER_ARRAY(i2cDeviceConfig_t, I2C_DEVICE_CONFIG_SLOT_COUNT, i2cDeviceConfig, PG_I2C_DEVICE_CONFIG, 0);

static const i2cDeviceEntry_t *i2cDeviceEntry(uint8_t device)
{
    if (device == I2C_DEVICE_NONE || device > ARRAYLEN(i2cDeviceTable)) {
        return NULL;
    }

    return &i2cDeviceTable[device - 1];
}

static bool i2cDeviceEntryCovers(const i2cDeviceEntry_t *entry, devHardwareType_e devHw)
{
    const int offset = entry ? (int)devHw - entry->devHwFirst : -1;

    return offset >= 0 && offset < entry->devHwCount;
}

const char *i2cDeviceConfigName(uint8_t device)
{
    const i2cDeviceEntry_t *entry = i2cDeviceEntry(device);

    return entry ? entry->name : "NONE";
}

uint8_t i2cDeviceConfigFind(const char *name, size_t length)
{
    for (uint8_t i = 0; i < ARRAYLEN(i2cDeviceTable); i++) {
        if (strlen(i2cDeviceTable[i].name) == length && sl_strncasecmp(name, i2cDeviceTable[i].name, length) == 0) {
            return i + 1;
        }
    }

    return I2C_DEVICE_NONE;
}

bool i2cDeviceConfigHasDescriptor(uint8_t device)
{
    const i2cDeviceEntry_t *entry = i2cDeviceEntry(device);

    for (const busDeviceDescriptor_t *descriptor = __busdev_registry_start; descriptor < __busdev_registry_end; descriptor++) {
        if (descriptor->busType == BUSTYPE_I2C && i2cDeviceEntryCovers(entry, descriptor->devHwType)) {
            return true;
        }
    }

    return false;
}

bool i2cDeviceConfigBusIsEnabled(int bus)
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

I2CDevice i2cDeviceConfigBus(devHardwareType_e devHw, I2CDevice defaultBus)
{
    for (uint8_t i = 0; i < I2C_DEVICE_CONFIG_SLOT_COUNT; i++) {
        const i2cDeviceConfig_t *slot = i2cDeviceConfig(i);

        if (i2cDeviceEntryCovers(i2cDeviceEntry(slot->device), devHw) && i2cDeviceConfigBusIsEnabled(slot->bus)) {
            return (I2CDevice)(slot->bus - 1);
        }
    }

    return defaultBus;
}

#endif
