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

#include <stdint.h>
#include <string.h>

#include "platform.h"

#ifdef USE_I2C

#include "common/utils.h"

#include "drivers/bus.h"
#include "drivers/i2c_device_config.h"
#include "target/common_i2c_devices.h"

// A family without an I2C bus on this target. I2CINVALID cannot mark it: it is also BUS_I2C_EMULATED (soft I2C)
#define I2C_TABLE_NO_BUS    ((I2CDevice)I2CDEV_COUNT)

// Default bus of the barometers, a target may move a single chip with <CHIP>_I2C_BUS
#if defined(BARO_I2C_BUS)
#define I2C_TABLE_BARO_BUS  BARO_I2C_BUS
#else
#define I2C_TABLE_BARO_BUS  I2C_TABLE_NO_BUS
#endif

#ifndef BMP085_I2C_BUS
#define BMP085_I2C_BUS      I2C_TABLE_BARO_BUS
#endif
#ifndef BMP085_I2C_ADDR
#define BMP085_I2C_ADDR     0x77
#endif

#ifndef BMP280_I2C_BUS
#define BMP280_I2C_BUS      I2C_TABLE_BARO_BUS
#endif
#ifndef BMP280_I2C_ADDR
#define BMP280_I2C_ADDR     0x76
#endif

#ifndef BMP388_I2C_BUS
#define BMP388_I2C_BUS      I2C_TABLE_BARO_BUS
#endif
#ifndef BMP388_I2C_ADDR
#define BMP388_I2C_ADDR     0x76
#endif

#ifndef SPL06_I2C_BUS
#define SPL06_I2C_BUS       I2C_TABLE_BARO_BUS
#endif
#ifndef SPL06_I2C_ADDR
#define SPL06_I2C_ADDR      0x76
#endif

#ifndef MS5607_I2C_BUS
#define MS5607_I2C_BUS      I2C_TABLE_BARO_BUS
#endif
#ifndef MS5607_I2C_ADDR
#define MS5607_I2C_ADDR     0x77
#endif

#ifndef MS5611_I2C_BUS
#define MS5611_I2C_BUS      I2C_TABLE_BARO_BUS
#endif
#ifndef MS5611_I2C_ADDR
#define MS5611_I2C_ADDR     0x77
#endif

#ifndef DPS310_I2C_BUS
#define DPS310_I2C_BUS      I2C_TABLE_BARO_BUS
#endif

#ifndef B2SMPB_I2C_BUS
#define B2SMPB_I2C_BUS      I2C_TABLE_BARO_BUS
#endif
#ifndef B2SMPB_I2C_ADDR
#define B2SMPB_I2C_ADDR     0x70
#endif

// Default bus of the compasses, a target may move a single chip with <CHIP>_I2C_BUS
#if defined(MAG_I2C_BUS)
#define I2C_TABLE_MAG_BUS   MAG_I2C_BUS
#else
#define I2C_TABLE_MAG_BUS   I2C_TABLE_NO_BUS
#endif

#ifndef HMC5883_I2C_BUS
#define HMC5883_I2C_BUS     I2C_TABLE_MAG_BUS
#endif
#ifndef QMC5883_I2C_BUS
#define QMC5883_I2C_BUS     I2C_TABLE_MAG_BUS
#endif
#ifndef QMC5883P_I2C_BUS
#define QMC5883P_I2C_BUS    I2C_TABLE_MAG_BUS
#endif
#ifndef AK8963_I2C_BUS
#define AK8963_I2C_BUS      I2C_TABLE_MAG_BUS
#endif
#ifndef AK8975_I2C_BUS
#define AK8975_I2C_BUS      I2C_TABLE_MAG_BUS
#endif
#ifndef MAG3110_I2C_BUS
#define MAG3110_I2C_BUS     I2C_TABLE_MAG_BUS
#endif
#ifndef LIS2MDL_I2C_BUS
#define LIS2MDL_I2C_BUS     I2C_TABLE_MAG_BUS
#endif
#ifndef LIS3MDL_I2C_BUS
#define LIS3MDL_I2C_BUS     I2C_TABLE_MAG_BUS
#endif
#ifndef IST8310_I2C_BUS
#define IST8310_I2C_BUS     I2C_TABLE_MAG_BUS
#endif
#ifndef IST8308_I2C_BUS
#define IST8308_I2C_BUS     I2C_TABLE_MAG_BUS
#endif
#ifndef VCM5883_I2C_BUS
#define VCM5883_I2C_BUS     I2C_TABLE_MAG_BUS
#endif
#ifndef MLX90393_I2C_BUS
#define MLX90393_I2C_BUS    I2C_TABLE_MAG_BUS
#endif

// Default bus of the rangefinders, a target may move a single chip with <CHIP>_I2C_BUS
#if defined(RANGEFINDER_I2C_BUS)
#define I2C_TABLE_RANGEFINDER_BUS   RANGEFINDER_I2C_BUS
#else
#define I2C_TABLE_RANGEFINDER_BUS   I2C_TABLE_NO_BUS
#endif

#ifndef SRF10_I2C_BUS
#define SRF10_I2C_BUS               I2C_TABLE_RANGEFINDER_BUS
#endif
#ifndef VL53L0X_I2C_BUS
#define VL53L0X_I2C_BUS             I2C_TABLE_RANGEFINDER_BUS
#endif
#ifndef VL53L1X_I2C_BUS
#define VL53L1X_I2C_BUS             I2C_TABLE_RANGEFINDER_BUS
#endif
#ifndef US42_I2C_BUS
#define US42_I2C_BUS                I2C_TABLE_RANGEFINDER_BUS
#endif
#ifndef TERARANGER_EVO_I2C_BUS
#define TERARANGER_EVO_I2C_BUS      I2C_TABLE_RANGEFINDER_BUS
#endif
#ifndef TOF10120_I2C_BUS
#define TOF10120_I2C_BUS            I2C_TABLE_RANGEFINDER_BUS
#endif

// Default bus of the airspeed sensors, a target may move a single chip with <CHIP>_I2C_BUS
#if defined(PITOT_I2C_BUS)
#define I2C_TABLE_PITOT_BUS         PITOT_I2C_BUS
#else
#define I2C_TABLE_PITOT_BUS         I2C_TABLE_NO_BUS
#endif

#ifndef MS4525_I2C_BUS
#define MS4525_I2C_BUS              I2C_TABLE_PITOT_BUS
#endif
#ifndef MS5525_I2C_BUS
#define MS5525_I2C_BUS              I2C_TABLE_PITOT_BUS
#endif
#ifndef DLVR_I2C_BUS
#define DLVR_I2C_BUS                I2C_TABLE_PITOT_BUS
#endif

#if defined(DEFAULT_I2C_BUS)
#define I2C_TABLE_DEFAULT_BUS       DEFAULT_I2C_BUS
#else
#define I2C_TABLE_DEFAULT_BUS       I2C_TABLE_NO_BUS
#endif

// The OLED display goes with the compass by default
#ifndef UG2864_I2C_BUS
#if defined(MAG_I2C_BUS)
#define UG2864_I2C_BUS              MAG_I2C_BUS
#else
#define UG2864_I2C_BUS              I2C_TABLE_DEFAULT_BUS
#endif
#endif

// IRLOCK and the I/O expander are external devices: EXTERNAL_I2C_BUS if the board has one
#ifndef IRLOCK_I2C_BUS
#if defined(EXTERNAL_I2C_BUS)
#define IRLOCK_I2C_BUS              EXTERNAL_I2C_BUS
#else
#define IRLOCK_I2C_BUS              I2C_TABLE_DEFAULT_BUS
#endif
#endif

#ifndef PCF8574_I2C_BUS
#if defined(EXTERNAL_I2C_BUS)
#define PCF8574_I2C_BUS             EXTERNAL_I2C_BUS
#else
#define PCF8574_I2C_BUS             I2C_TABLE_DEFAULT_BUS
#endif
#endif

// Default bus of the current meters, a target may move a single chip with <CHIP>_I2C_BUS
#if defined(CURRENT_METER_I2C_BUS)
#define I2C_TABLE_CURRENT_METER_BUS CURRENT_METER_I2C_BUS
#else
#define I2C_TABLE_CURRENT_METER_BUS I2C_TABLE_NO_BUS
#endif

#ifndef INA226_I2C_BUS
#define INA226_I2C_BUS              I2C_TABLE_CURRENT_METER_BUS
#endif
#ifndef INA226_I2C_ADDR
#define INA226_I2C_ADDR             0x40        // A0 and A1 select 0x40 to 0x4F, current_meter_i2c_address picks another one
#endif

// Default bus of the temperature sensors and the 1-Wire bridge, a target may move a single chip with <CHIP>_I2C_BUS
#if defined(TEMPERATURE_I2C_BUS)
#define I2C_TABLE_TEMPERATURE_BUS   TEMPERATURE_I2C_BUS
#else
#define I2C_TABLE_TEMPERATURE_BUS   I2C_TABLE_NO_BUS
#endif

#ifndef LM75_I2C_BUS
#define LM75_I2C_BUS                I2C_TABLE_TEMPERATURE_BUS
#endif
#ifndef DS2482_I2C_BUS
#define DS2482_I2C_BUS              I2C_TABLE_TEMPERATURE_BUS
#endif

typedef struct i2cDeviceTableEntry_s {
    devHardwareType_e   hw;
    uint8_t             tag;        // a chip with several possible addresses has one entry per address
    I2CDevice           bus;
    uint8_t             address;
    uint8_t             flags;
} i2cDeviceTableEntry_t;

// Only the chips compiled into the firmware. LPS25H and RM3100 have only an SPI variant.
static const i2cDeviceTableEntry_t i2cDeviceTable[] = {
    // Barometers
#ifdef USE_BARO_BMP085
    { DEVHW_BMP085,     0,  BMP085_I2C_BUS,     BMP085_I2C_ADDR,    DEVFLAGS_NONE },
#endif
#ifdef USE_BARO_BMP280
    { DEVHW_BMP280,     0,  BMP280_I2C_BUS,     BMP280_I2C_ADDR,    DEVFLAGS_NONE },
#endif
#ifdef USE_BARO_BMP388
    { DEVHW_BMP388,     0,  BMP388_I2C_BUS,     BMP388_I2C_ADDR,    DEVFLAGS_NONE },
#endif
#ifdef USE_BARO_SPL06
    { DEVHW_SPL06,      0,  SPL06_I2C_BUS,      SPL06_I2C_ADDR,     DEVFLAGS_NONE },
#endif
#ifdef USE_BARO_MS5607
    { DEVHW_MS5607,     0,  MS5607_I2C_BUS,     MS5607_I2C_ADDR,    DEVFLAGS_USE_RAW_REGISTERS },
#endif
#ifdef USE_BARO_MS5611
    { DEVHW_MS5611,     0,  MS5611_I2C_BUS,     MS5611_I2C_ADDR,    DEVFLAGS_USE_RAW_REGISTERS },
#endif
#ifdef USE_BARO_DPS310
#ifdef DPS310_I2C_ADDR
    { DEVHW_DPS310,     0,  DPS310_I2C_BUS,     DPS310_I2C_ADDR,    DEVFLAGS_NONE },
#else
    // SDO low selects 0x76, SDO high 0x77; boards ship with both, so the driver probes both
    { DEVHW_DPS310,     0,  DPS310_I2C_BUS,     0x76,               DEVFLAGS_NONE },
    { DEVHW_DPS310,     1,  DPS310_I2C_BUS,     0x77,               DEVFLAGS_NONE },
#endif
#endif
#ifdef USE_BARO_B2SMPB
    { DEVHW_B2SMPB,     0,  B2SMPB_I2C_BUS,     B2SMPB_I2C_ADDR,    DEVFLAGS_NONE },
#endif

    // Compasses
#ifdef USE_MAG_HMC5883
    { DEVHW_HMC5883,    0,  HMC5883_I2C_BUS,    0x1E,               DEVFLAGS_NONE },
#endif
#ifdef USE_MAG_QMC5883
    { DEVHW_QMC5883,    0,  QMC5883_I2C_BUS,    0x0D,               DEVFLAGS_NONE },
#endif
#ifdef USE_MAG_QMC5883P
    { DEVHW_QMC5883P,   0,  QMC5883P_I2C_BUS,   0x2C,               DEVFLAGS_NONE },
#endif
#ifdef USE_MAG_AK8963
    { DEVHW_AK8963,     0,  AK8963_I2C_BUS,     0x0C,               DEVFLAGS_NONE },
#endif
#ifdef USE_MAG_AK8975
    { DEVHW_AK8975,     0,  AK8975_I2C_BUS,     0x0C,               DEVFLAGS_NONE },
#endif
#ifdef USE_MAG_MAG3110
    { DEVHW_MAG3110,    0,  MAG3110_I2C_BUS,    0x0E,               DEVFLAGS_NONE },
#endif
#ifdef USE_MAG_LIS2MDL
    { DEVHW_LIS2MDL,    0,  LIS2MDL_I2C_BUS,    0x1E,               DEVFLAGS_NONE },
#endif
#ifdef USE_MAG_LIS3MDL
    // The SDO/SA1 pin selects 0x1E or 0x1C, only 0x1E is probed
    { DEVHW_LIS3MDL,    0,  LIS3MDL_I2C_BUS,    0x1E,               DEVFLAGS_NONE },
#endif
#ifdef USE_MAG_IST8310
    { DEVHW_IST8310,    0,  IST8310_I2C_BUS,    0x0C,               DEVFLAGS_NONE },
    { DEVHW_IST8310,    1,  IST8310_I2C_BUS,    0x0E,               DEVFLAGS_NONE },
#endif
#ifdef USE_MAG_IST8308
    { DEVHW_IST8308,    0,  IST8308_I2C_BUS,    0x0C,               DEVFLAGS_NONE },
#endif
#ifdef USE_MAG_VCM5883
    { DEVHW_VCM5883,    0,  VCM5883_I2C_BUS,    0x0C,               DEVFLAGS_NONE },
#endif
#ifdef USE_MAG_MLX90393
    { DEVHW_MLX90393,   0,  MLX90393_I2C_BUS,   0x0C,               DEVFLAGS_NONE },
#endif

    // Rangefinders (the UART ones do not use the bus layer)
#ifdef USE_RANGEFINDER_SRF10
    { DEVHW_SRF10,              0,  SRF10_I2C_BUS,          0x70,   DEVFLAGS_NONE },
#endif
#ifdef USE_RANGEFINDER_VL53L0X
    { DEVHW_VL53L0X,            0,  VL53L0X_I2C_BUS,        0x29,   DEVFLAGS_NONE },
#endif
#ifdef USE_RANGEFINDER_VL53L1X
    { DEVHW_VL53L1X,            0,  VL53L1X_I2C_BUS,        0x29,   DEVFLAGS_USE_RAW_REGISTERS },
#endif
#ifdef USE_RANGEFINDER_US42
    { DEVHW_US42,               0,  US42_I2C_BUS,           0x70,   DEVFLAGS_USE_RAW_REGISTERS },     // requires null data to pass through
#endif
#ifdef USE_RANGEFINDER_TERARANGER_EVO_I2C
    { DEVHW_TERARANGER_EVO_I2C, 0,  TERARANGER_EVO_I2C_BUS, 0x31,   DEVFLAGS_NONE },
#endif
#ifdef USE_RANGEFINDER_TOF10120_I2C
    { DEVHW_TOF10120_I2C,       0,  TOF10120_I2C_BUS,       0x52,   DEVFLAGS_USE_RAW_REGISTERS },
#endif

    // Airspeed sensors
#ifdef USE_PITOT_MS4525
    { DEVHW_MS4525,     0,  MS4525_I2C_BUS,     0x28,               DEVFLAGS_USE_RAW_REGISTERS },     // requires 0xFF to pass through
#endif
#ifdef USE_PITOT_MS5525
    // The primary address 0x76 first, then the secondary 0x77
    { DEVHW_MS5525,     0,  MS5525_I2C_BUS,     0x76,               DEVFLAGS_NONE },
    { DEVHW_MS5525,     1,  MS5525_I2C_BUS,     0x77,               DEVFLAGS_NONE },
#endif
#ifdef USE_PITOT_DLVR
    { DEVHW_DLVR,       0,  DLVR_I2C_BUS,       0x28,               DEVFLAGS_USE_RAW_REGISTERS },     // requires 0xFF to pass through
#endif

    // Temperature sensors. The LM75 address is picked by temp_sensor (partial address 0..7 = tag)
#ifdef USE_TEMPERATURE_LM75
    { DEVHW_LM75,       0,  LM75_I2C_BUS,       0x48,               DEVFLAGS_NONE },
    { DEVHW_LM75,       1,  LM75_I2C_BUS,       0x49,               DEVFLAGS_NONE },
    { DEVHW_LM75,       2,  LM75_I2C_BUS,       0x4A,               DEVFLAGS_NONE },
    { DEVHW_LM75,       3,  LM75_I2C_BUS,       0x4B,               DEVFLAGS_NONE },
    { DEVHW_LM75,       4,  LM75_I2C_BUS,       0x4C,               DEVFLAGS_NONE },
    { DEVHW_LM75,       5,  LM75_I2C_BUS,       0x4D,               DEVFLAGS_NONE },
    { DEVHW_LM75,       6,  LM75_I2C_BUS,       0x4E,               DEVFLAGS_NONE },
    { DEVHW_LM75,       7,  LM75_I2C_BUS,       0x4F,               DEVFLAGS_NONE },
#endif
#if defined(USE_1WIRE) && defined(USE_1WIRE_DS2482)
    { DEVHW_DS2482,     0,  DS2482_I2C_BUS,     0x18,               DEVFLAGS_USE_RAW_REGISTERS },
#endif

    // Current meters
#ifdef USE_INA226
    { DEVHW_INA226,     0,  INA226_I2C_BUS,     INA226_I2C_ADDR,    DEVFLAGS_NONE },
#endif

    // Other devices
#ifdef USE_OLED_UG2864
    { DEVHW_UG2864,     0,  UG2864_I2C_BUS,     0x3C,               DEVFLAGS_USE_RAW_REGISTERS },
#endif
#ifdef USE_IRLOCK
    { DEVHW_IRLOCK,     0,  IRLOCK_I2C_BUS,     0x54,               DEVFLAGS_USE_RAW_REGISTERS },
#endif
#ifdef USE_I2C_IO_EXPANDER
    { DEVHW_PCF8574,    0,  PCF8574_I2C_BUS,    0x20,               DEVFLAGS_NONE },
#endif
    { DEVHW_NONE,       0,  I2C_TABLE_NO_BUS,   0,                  DEVFLAGS_NONE },
};

// A target with I2C has at least one chip row (normally INA226 or a barometer), the memory below must not be a zero-length array
STATIC_ASSERT(ARRAYLEN(i2cDeviceTable) > 1, i2c_device_table_has_no_chip);

// One device context per chip entry, like the static memory of a descriptor
static busDevice_t i2cDeviceTableMemory[ARRAYLEN(i2cDeviceTable) - 1];

busDevice_t * i2cDeviceTableInit(devHardwareType_e hw, uint8_t tag, resourceOwner_e owner)
{
    for (unsigned i = 0; i2cDeviceTable[i].hw != DEVHW_NONE; i++) {
        const i2cDeviceTableEntry_t * entry = &i2cDeviceTable[i];

        if (entry->hw != hw || entry->tag != tag) {
            continue;
        }

#ifdef USE_I2C_DEVICE_CONFIG
        // An address set by the user replaces all the addresses of the chip, only the first tag is probed
        if (entry->tag > 0 && i2cDeviceConfigAddressIsSet(owner)) {
            return NULL;
        }

        const I2CDevice bus = i2cDeviceConfigBus(owner, entry->bus);
        const uint8_t address = i2cDeviceConfigAddress(owner, entry->address);
#else
        const I2CDevice bus = entry->bus;
        const uint8_t address = entry->address;
#endif

        if (bus == I2C_TABLE_NO_BUS) {
            return NULL;
        }

        busDevice_t * dev = &i2cDeviceTableMemory[i];

        memset(dev, 0, sizeof(busDevice_t));
        dev->busType = BUSTYPE_I2C;
        dev->flags = entry->flags;
        dev->busdev.i2c.i2cBus = bus;
        dev->busdev.i2c.address = address;
        return dev;
    }

    UNUSED(owner);
    return NULL;
}

#endif
