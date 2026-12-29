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
}

// Build with USE_I2C_DEVICE_CONFIG USE_I2C_DEVICE_BUS_CONFIG USE_I2C_DEVICE_1 USE_I2C_DEVICE_2:
// the board has buses 1 and 2 only.

class I2cDeviceConfigTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        // The PG has no reset template, all zero is the default configuration
        *i2cDeviceConfigMutable() = i2cDeviceConfig_t();
    }

    static void setBus(i2cDeviceFamily_e family, uint8_t bus) { i2cDeviceConfigMutable()->bus[family] = bus; }
    static void setAddress(i2cDeviceFamily_e family, uint8_t address) { i2cDeviceConfigMutable()->address[family] = address; }
};

TEST_F(I2cDeviceConfigTest, BusDefaultWhenNotConfigured)
{
    EXPECT_EQ(I2CDEV_1, i2cDeviceConfigBus(OWNER_BARO, I2CDEV_1));
    EXPECT_EQ(I2CDEV_2, i2cDeviceConfigBus(OWNER_BARO, I2CDEV_2));
}

TEST_F(I2cDeviceConfigTest, BusConfiguredIsOneBased)
{
    setBus(I2C_DEVICE_FAMILY_BARO, 1);
    EXPECT_EQ(I2CDEV_1, i2cDeviceConfigBus(OWNER_BARO, I2CDEV_2));

    setBus(I2C_DEVICE_FAMILY_BARO, 2);
    EXPECT_EQ(I2CDEV_2, i2cDeviceConfigBus(OWNER_BARO, I2CDEV_1));
}

TEST_F(I2cDeviceConfigTest, BusTheBoardDoesNotHaveGivesNoBus)
{
    setBus(I2C_DEVICE_FAMILY_BARO, 3);   // only USE_I2C_DEVICE_1 and _2 are defined
    EXPECT_EQ(I2C_DEVICE_NO_BUS, i2cDeviceConfigBus(OWNER_BARO, I2CDEV_1));

    setBus(I2C_DEVICE_FAMILY_BARO, 4);
    EXPECT_EQ(I2C_DEVICE_NO_BUS, i2cDeviceConfigBus(OWNER_BARO, I2CDEV_1));

    setBus(I2C_DEVICE_FAMILY_BARO, 200);
    EXPECT_EQ(I2C_DEVICE_NO_BUS, i2cDeviceConfigBus(OWNER_BARO, I2CDEV_1));
}

TEST_F(I2cDeviceConfigTest, BusSettingOfOneFamilyDoesNotAffectAnother)
{
    setBus(I2C_DEVICE_FAMILY_BARO, 2);
    EXPECT_EQ(I2CDEV_1, i2cDeviceConfigBus(OWNER_COMPASS, I2CDEV_1));
    EXPECT_EQ(I2CDEV_2, i2cDeviceConfigBus(OWNER_BARO, I2CDEV_1));
}

TEST_F(I2cDeviceConfigTest, OwnerWithoutFamilyKeepsDefaults)
{
    // Whatever is configured, an owner that is not an I2C device family is left alone
    for (int family = 0; family < I2C_DEVICE_FAMILY_COUNT; family++) {
        setBus((i2cDeviceFamily_e)family, 2);
        setAddress((i2cDeviceFamily_e)family, 0x55);
    }

    EXPECT_EQ(I2CDEV_1, i2cDeviceConfigBus(OWNER_FREE, I2CDEV_1));
    EXPECT_EQ(I2CDEV_1, i2cDeviceConfigBus(OWNER_MPU, I2CDEV_1));
    EXPECT_EQ(0x33, i2cDeviceConfigAddress(OWNER_FREE, 0x33));
    EXPECT_EQ(0x33, i2cDeviceConfigAddress(OWNER_MPU, 0x33));
    EXPECT_FALSE(i2cDeviceConfigAddressIsSet(OWNER_FREE));
    EXPECT_FALSE(i2cDeviceConfigAddressIsSet(OWNER_MPU));
}

TEST_F(I2cDeviceConfigTest, AddressZeroGivesDefault)
{
    EXPECT_EQ(0x76, i2cDeviceConfigAddress(OWNER_BARO, 0x76));
    EXPECT_FALSE(i2cDeviceConfigAddressIsSet(OWNER_BARO));
}

TEST_F(I2cDeviceConfigTest, AddressSetOverridesDefault)
{
    setAddress(I2C_DEVICE_FAMILY_BARO, 0x77);
    EXPECT_EQ(0x77, i2cDeviceConfigAddress(OWNER_BARO, 0x76));
    EXPECT_TRUE(i2cDeviceConfigAddressIsSet(OWNER_BARO));

    // Other families are unaffected
    EXPECT_EQ(0x1E, i2cDeviceConfigAddress(OWNER_COMPASS, 0x1E));
    EXPECT_FALSE(i2cDeviceConfigAddressIsSet(OWNER_COMPASS));
}

TEST_F(I2cDeviceConfigTest, EachOwnerMapsToItsFamily)
{
    static const struct { resourceOwner_e owner; i2cDeviceFamily_e family; } map[] = {
        { OWNER_BARO,          I2C_DEVICE_FAMILY_BARO },
        { OWNER_COMPASS,       I2C_DEVICE_FAMILY_MAG },
        { OWNER_AIRSPEED,      I2C_DEVICE_FAMILY_PITOT },
        { OWNER_RANGEFINDER,   I2C_DEVICE_FAMILY_RANGEFINDER },
        { OWNER_TEMPERATURE,   I2C_DEVICE_FAMILY_TEMPERATURE },
        { OWNER_CURRENT_METER, I2C_DEVICE_FAMILY_CURRENT_METER },
        { OWNER_OLED_DISPLAY,  I2C_DEVICE_FAMILY_OLED },
        { OWNER_IRLOCK,        I2C_DEVICE_FAMILY_IRLOCK },
        { OWNER_IO_EXPANDER,   I2C_DEVICE_FAMILY_IO_EXPANDER },
    };

    for (const auto &m : map) {
        *i2cDeviceConfigMutable() = i2cDeviceConfig_t();
        setBus(m.family, 2);
        setAddress(m.family, 0x42);
        EXPECT_EQ(I2CDEV_2, i2cDeviceConfigBus(m.owner, I2CDEV_1)) << "owner " << m.owner;
        EXPECT_EQ(0x42, i2cDeviceConfigAddress(m.owner, 0x10)) << "owner " << m.owner;
        EXPECT_TRUE(i2cDeviceConfigAddressIsSet(m.owner)) << "owner " << m.owner;
    }
}

TEST_F(I2cDeviceConfigTest, TemperatureAndOneWireShareFamily)
{
    setBus(I2C_DEVICE_FAMILY_TEMPERATURE, 2);
    setAddress(I2C_DEVICE_FAMILY_TEMPERATURE, 0x4A);

    EXPECT_EQ(I2CDEV_2, i2cDeviceConfigBus(OWNER_TEMPERATURE, I2CDEV_1));
    EXPECT_EQ(I2CDEV_2, i2cDeviceConfigBus(OWNER_1WIRE, I2CDEV_1));
    EXPECT_EQ(0x4A, i2cDeviceConfigAddress(OWNER_TEMPERATURE, 0x48));
    EXPECT_EQ(0x4A, i2cDeviceConfigAddress(OWNER_1WIRE, 0x18));
    EXPECT_TRUE(i2cDeviceConfigAddressIsSet(OWNER_1WIRE));
}

TEST_F(I2cDeviceConfigTest, I2COnlyIsBaroOnlyAndNeedsSetting)
{
    EXPECT_FALSE(i2cDeviceConfigI2COnly(OWNER_BARO));

    i2cDeviceConfigMutable()->baroBusType = I2C_DEVICE_BUS_TYPE_I2C;
    EXPECT_TRUE(i2cDeviceConfigI2COnly(OWNER_BARO));

    // The setting is a barometer one, other owners never report I2C only
    EXPECT_FALSE(i2cDeviceConfigI2COnly(OWNER_COMPASS));
    EXPECT_FALSE(i2cDeviceConfigI2COnly(OWNER_AIRSPEED));
    EXPECT_FALSE(i2cDeviceConfigI2COnly(OWNER_FREE));

    i2cDeviceConfigMutable()->baroBusType = I2C_DEVICE_BUS_TYPE_BOARD;
    EXPECT_FALSE(i2cDeviceConfigI2COnly(OWNER_BARO));
}
