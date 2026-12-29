/*
 * This file is part of INAV.
 *
 * INAV is free software: you can redistribute it and/or modify this software
 * under the terms of the GNU General Public License as published by the Free
 * Software Foundation, either version 3 of the License, or (at your option) any
 * later version.
 *
 * INAV is distributed in the hope that it will be useful, but WITHOUT ANY
 * WARRANTY; without even the implied warranty of FITNESS FOR A PARTICULAR
 * PURPOSE. See the GNU General Public License for more details.
 */

#include "gtest/gtest.h"

extern "C" {
    #include <stdbool.h>
    #include <stdint.h>

    #include "drivers/bus.h"
    #include "drivers/i2c_device_config.h"
    #include "target/common_i2c_devices.h"
}

// Chips compiled in by the test definitions (see CMakeLists.txt):
//  - DPS310 with BARO_I2C_BUS = BUS_I2C1: two addresses, tag 0 = 0x76, tag 1 = 0x77
//  - BMP280 on the barometer bus too, one address 0x76
//  - HMC5883 with no MAG_I2C_BUS: the compass family has no bus on this target
//  - MS5611 moved to bus 2 by its own MS5611_I2C_BUS, flag USE_RAW_REGISTERS
// The board has I2C buses 1 and 2.

class I2cDeviceTableTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        *i2cDeviceConfigMutable() = i2cDeviceConfig_t();
    }
};

TEST_F(I2cDeviceTableTest, DefaultsComeFromTable)
{
    busDevice_t *dev = i2cDeviceTableInit(DEVHW_BMP280, 0, OWNER_BARO);
    ASSERT_NE(nullptr, dev);
    EXPECT_EQ(BUSTYPE_I2C, dev->busType);
    EXPECT_EQ(BUS_I2C1, dev->busdev.i2c.i2cBus);
    EXPECT_EQ(0x76, dev->busdev.i2c.address);
    EXPECT_EQ(DEVFLAGS_NONE, dev->flags);
}

TEST_F(I2cDeviceTableTest, PerChipBusAndFlagsComeFromTable)
{
    busDevice_t *dev = i2cDeviceTableInit(DEVHW_MS5611, 0, OWNER_BARO);
    ASSERT_NE(nullptr, dev);
    EXPECT_EQ(BUS_I2C2, dev->busdev.i2c.i2cBus);
    EXPECT_EQ(0x77, dev->busdev.i2c.address);
    EXPECT_EQ(DEVFLAGS_USE_RAW_REGISTERS, dev->flags);
}

TEST_F(I2cDeviceTableTest, UserBusOverridesTableBus)
{
    i2cDeviceConfigMutable()->bus[I2C_DEVICE_FAMILY_BARO] = 2;
    busDevice_t *dev = i2cDeviceTableInit(DEVHW_BMP280, 0, OWNER_BARO);
    ASSERT_NE(nullptr, dev);
    EXPECT_EQ(BUS_I2C2, dev->busdev.i2c.i2cBus);
    EXPECT_EQ(0x76, dev->busdev.i2c.address);
}

TEST_F(I2cDeviceTableTest, UserAddressOverridesTableAddress)
{
    i2cDeviceConfigMutable()->address[I2C_DEVICE_FAMILY_BARO] = 0x77;
    busDevice_t *dev = i2cDeviceTableInit(DEVHW_BMP280, 0, OWNER_BARO);
    ASSERT_NE(nullptr, dev);
    EXPECT_EQ(BUS_I2C1, dev->busdev.i2c.i2cBus);
    EXPECT_EQ(0x77, dev->busdev.i2c.address);
}

TEST_F(I2cDeviceTableTest, UserSettingOfOtherFamilyIsIgnored)
{
    i2cDeviceConfigMutable()->bus[I2C_DEVICE_FAMILY_MAG] = 2;
    i2cDeviceConfigMutable()->address[I2C_DEVICE_FAMILY_MAG] = 0x55;
    busDevice_t *dev = i2cDeviceTableInit(DEVHW_BMP280, 0, OWNER_BARO);
    ASSERT_NE(nullptr, dev);
    EXPECT_EQ(BUS_I2C1, dev->busdev.i2c.i2cBus);
    EXPECT_EQ(0x76, dev->busdev.i2c.address);
}

TEST_F(I2cDeviceTableTest, MultiAddressChipHasOneEntryPerTag)
{
    busDevice_t *dev0 = i2cDeviceTableInit(DEVHW_DPS310, 0, OWNER_BARO);
    ASSERT_NE(nullptr, dev0);
    EXPECT_EQ(0x76, dev0->busdev.i2c.address);
    EXPECT_EQ(BUS_I2C1, dev0->busdev.i2c.i2cBus);

    busDevice_t *dev1 = i2cDeviceTableInit(DEVHW_DPS310, 1, OWNER_BARO);
    ASSERT_NE(nullptr, dev1);
    EXPECT_EQ(0x77, dev1->busdev.i2c.address);
    EXPECT_NE(dev0, dev1);
}

TEST_F(I2cDeviceTableTest, MultiAddressChipUnknownTagGivesNull)
{
    EXPECT_EQ(nullptr, i2cDeviceTableInit(DEVHW_DPS310, 2, OWNER_BARO));
}

TEST_F(I2cDeviceTableTest, UserAddressSkipsSecondTag)
{
    i2cDeviceConfigMutable()->address[I2C_DEVICE_FAMILY_BARO] = 0x77;

    // The user address replaces every address of the chip, only tag 0 is probed (with that address)
    busDevice_t *dev0 = i2cDeviceTableInit(DEVHW_DPS310, 0, OWNER_BARO);
    ASSERT_NE(nullptr, dev0);
    EXPECT_EQ(0x77, dev0->busdev.i2c.address);
    EXPECT_EQ(nullptr, i2cDeviceTableInit(DEVHW_DPS310, 1, OWNER_BARO));
}

TEST_F(I2cDeviceTableTest, SecondTagReturnedWhenNoUserAddress)
{
    // The user changes only the bus: both addresses are still probed
    i2cDeviceConfigMutable()->bus[I2C_DEVICE_FAMILY_BARO] = 2;
    busDevice_t *dev1 = i2cDeviceTableInit(DEVHW_DPS310, 1, OWNER_BARO);
    ASSERT_NE(nullptr, dev1);
    EXPECT_EQ(BUS_I2C2, dev1->busdev.i2c.i2cBus);
    EXPECT_EQ(0x77, dev1->busdev.i2c.address);
}

TEST_F(I2cDeviceTableTest, UnknownBusGivesNull)
{
    i2cDeviceConfigMutable()->bus[I2C_DEVICE_FAMILY_BARO] = 3;   // the board has only 1 and 2
    EXPECT_EQ(nullptr, i2cDeviceTableInit(DEVHW_BMP280, 0, OWNER_BARO));
    EXPECT_EQ(nullptr, i2cDeviceTableInit(DEVHW_DPS310, 0, OWNER_BARO));
}

TEST_F(I2cDeviceTableTest, UnknownHardwareGivesNull)
{
    EXPECT_EQ(nullptr, i2cDeviceTableInit(DEVHW_BMP388, 0, OWNER_BARO));   // chip not compiled in
    EXPECT_EQ(nullptr, i2cDeviceTableInit(DEVHW_NONE, 0, OWNER_BARO));
}

TEST_F(I2cDeviceTableTest, FamilyWithoutBusGivesNull)
{
    EXPECT_EQ(nullptr, i2cDeviceTableInit(DEVHW_HMC5883, 0, OWNER_COMPASS));
}

TEST_F(I2cDeviceTableTest, FamilyWithoutBusGetsDeviceOnceUserSetsBus)
{
    i2cDeviceConfigMutable()->bus[I2C_DEVICE_FAMILY_MAG] = 2;
    busDevice_t *dev = i2cDeviceTableInit(DEVHW_HMC5883, 0, OWNER_COMPASS);
    ASSERT_NE(nullptr, dev);
    EXPECT_EQ(BUS_I2C2, dev->busdev.i2c.i2cBus);
    EXPECT_EQ(0x1E, dev->busdev.i2c.address);
}

TEST_F(I2cDeviceTableTest, RepeatedInitRebuildsTheDevice)
{
    busDevice_t *dev = i2cDeviceTableInit(DEVHW_BMP280, 0, OWNER_BARO);
    ASSERT_NE(nullptr, dev);
    dev->busdev.i2c.address = 0x01;     // a driver scribbling on it must not leak into the next init

    busDevice_t *again = i2cDeviceTableInit(DEVHW_BMP280, 0, OWNER_BARO);
    ASSERT_NE(nullptr, again);
    EXPECT_EQ(0x76, again->busdev.i2c.address);
}
