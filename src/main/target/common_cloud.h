/*
 * This file is part of INAV.
 *
 * INAV is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * INAV is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with INAV.  If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

// What a cloud build can switch on.
//
// A cloud build compiles with -DCLOUD_BUILD instead of common_build.h, so all of these
// start off; the service passes -D<KEY> for each tag the user picks. Every commented
// '// #define' below is one tag, and this file switches nothing on by itself.
// An #if around a tag says on which MCUs it can be switched on at all; it may test
// only what cmake defines for the MCU (family, MCU_FLASH_SIZE, MCU_RAM_SIZE), as
// target.h is not included yet. The cloud build catalog generator reads this file.

// Receiver protocols
// #define USE_SERIALRX_CRSF
// #define USE_SERIALRX_SBUS
// #define USE_SERIALRX_GHST
// #define USE_SERIALRX_FPORT
// #define USE_SERIALRX_FPORT2
// #define USE_SERIALRX_IBUS
// #define USE_SERIALRX_SRXL2
// #define USE_SERIALRX_JETIEXBUS
// #define USE_RX_MSP

// Telemetry
// #define USE_TELEMETRY_CRSF
// #define USE_TELEMETRY_SMARTPORT
// #define USE_MSP_OVER_TELEMETRY
// #define USE_TELEMETRY_MAVLINK
// #define USE_TELEMETRY_LTM
// #define USE_TELEMETRY_GHST
// #define USE_TELEMETRY_IBUS
// #define USE_TELEMETRY_JETIEXBUS
#if defined(STM32F7) || defined(STM32H7) || defined(RP2350)
// #define USE_TELEMETRY_SBUS2          // needs a bi-directional inverter
#endif

// Rangefinders
// #define USE_RANGEFINDER_MSP
// #define USE_RANGEFINDER_BENEWAKE
// #define USE_RANGEFINDER_VL53L0X
// #define USE_RANGEFINDER_VL53L1X
// #define USE_RANGEFINDER_US42
// #define USE_RANGEFINDER_TOF10120_I2C
// #define USE_RANGEFINDER_TERARANGER_EVO_I2C
// #define USE_RANGEFINDER_USD1_V0
// #define USE_RANGEFINDER_NANORADAR

// Optical flow
// #define USE_OPFLOW_CXOF
// #define USE_OPFLOW_MSP

// Airspeed sensors
// #define USE_PITOT_ADC
// #define USE_PITOT_MS4525
// #define USE_PITOT_MS5525
// #define USE_PITOT_MSP
// #define USE_PITOT_DLVR
// #define USE_PITOT_VIRTUAL

// Optional features
// #define USE_ADSB                     // needs USE_TELEMETRY_MAVLINK
// #define USE_DASHBOARD
// #define USE_TERRAIN                  // needs USE_BARO and USE_SDCARD of target.h

// Too big for the 512 KB boards
#if (MCU_FLASH_SIZE > 512)
// #define USE_SERIALRX_SPEKTRUM
// #define USE_SERIALRX_SUMD
// #define USE_SERIALRX_MAVLINK
// #define USE_TELEMETRY_SRXL
// #define USE_TELEMETRY_HOTT
// #define USE_TELEMETRY_SIM
// #define USE_AUTO_TRANSITION
#endif
