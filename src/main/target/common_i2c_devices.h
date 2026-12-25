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

#include "drivers/bus.h"
#include "drivers/resource.h"

#ifdef USE_I2C

/*
 * The I2C chips the firmware knows without a hardware descriptor: chip type, tag (one per address the chip may have),
 * default address and flags. The bus is the default bus of the owner's family (BARO_I2C_BUS, ...) or <CHIP>_I2C_BUS,
 * the I2C device configuration (baro_i2c_bus, baro_i2c_address, ...) may change bus and address.
 */

// Builds the I2C device of the chip, NULL when the chip is not in the table or its family has no I2C bus
busDevice_t * i2cDeviceTableInit(devHardwareType_e hw, uint8_t tag, resourceOwner_e owner);

#endif
