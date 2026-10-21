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

// Optional features of a normal (not cloud) build. Everything here is a tag a cloud
// build can switch on by itself (common_cloud.h lists them); a cloud build does not
// include this file. What one tag needs of another is settled in common_post.h.

// Receiver protocols
#define USE_SERIALRX_CRSF
#define USE_SERIALRX_SBUS           // Very common protocol
#define USE_SERIALRX_GHST
#define USE_SERIALRX_FPORT
#define USE_SERIALRX_FPORT2
#define USE_SERIALRX_IBUS           // Cheap FlySky & Turnigy receivers
#define USE_SERIALRX_SRXL2          // Spektrum SRXL2 protocol
#define USE_SERIALRX_JETIEXBUS
#define USE_RX_MSP                  // Rather exotic

// Telemetry
#define USE_TELEMETRY_CRSF
#define USE_TELEMETRY_SMARTPORT
#define USE_MSP_OVER_TELEMETRY
#define USE_TELEMETRY_LTM
#define USE_TELEMETRY_GHST
#define USE_TELEMETRY_IBUS
#define USE_TELEMETRY_JETIEXBUS
#if defined(STM32F7) || defined(STM32H7) || defined(RP2350)
#define USE_TELEMETRY_SBUS2         // needs a bi-directional inverter, F4 and AT32F43x have none
#endif

// Rangefinders
#define USE_RANGEFINDER_MSP
#define USE_RANGEFINDER_BENEWAKE
#define USE_RANGEFINDER_VL53L0X
#define USE_RANGEFINDER_VL53L1X
#define USE_RANGEFINDER_US42
#define USE_RANGEFINDER_TOF10120_I2C
#define USE_RANGEFINDER_TERARANGER_EVO_I2C
#define USE_RANGEFINDER_USD1_V0
#define USE_RANGEFINDER_NANORADAR

// Optical flow
#define USE_OPFLOW_CXOF
#define USE_OPFLOW_MSP

// Airspeed sensors
#define USE_PITOT_ADC
#define USE_PITOT_MS4525
#define USE_PITOT_MS5525
#define USE_PITOT_MSP
#define USE_PITOT_DLVR
#define USE_PITOT_VIRTUAL

// Optional features
#define USE_ADSB                    // fed by MAVLink only, common_post.h drops it without
#define USE_DASHBOARD

// Kept off the 512 KB boards to preserve flash space
#if (MCU_FLASH_SIZE > 512)
#define USE_SERIALRX_SPEKTRUM       // Cheap and fairly common protocol
#define USE_SERIALRX_SUMD
#define USE_SERIALRX_MAVLINK
#define USE_TELEMETRY_SRXL
#define USE_TELEMETRY_MAVLINK
#define USE_TELEMETRY_HOTT
#define USE_TELEMETRY_SIM
#define USE_AUTO_TRANSITION
#endif

// The grid cache needs RAM; common_post.h drops it without a baro and an SD card
#if (MCU_RAM_SIZE > 256)
#define USE_TERRAIN
#endif
