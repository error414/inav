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

#include <platform.h>
#include "drivers/io.h"
#include "drivers/bus.h"
#include "drivers/sensor.h"

// Descriptors of the SPI devices only. The I2C devices have no descriptor, they are in common_i2c_devices.c

#if !defined(USE_TARGET_HARDWARE_DESCRIPTORS)

/** IMU **/
#if !defined(USE_TARGET_IMU_HARDWARE_DESCRIPTORS)

    #if defined(USE_IMU_MPU6000)
        #if !defined(MPU6000_EXTI_PIN)
            #define MPU6000_EXTI_PIN NONE
        #endif
        BUSDEV_REGISTER_SPI(busdev_mpu6000,     DEVHW_MPU6000,      MPU6000_SPI_BUS,    MPU6000_CS_PIN,     MPU6000_EXTI_PIN,  DEVFLAGS_NONE,  IMU_MPU6000_ALIGN);
    #endif

    #if defined(USE_IMU_MPU6500)
        #if defined(MPU6500_SPI_BUS)
        #if !defined(MPU6500_EXTI_PIN)
            #define MPU6500_EXTI_PIN NONE
        #endif
        BUSDEV_REGISTER_SPI(busdev_mpu6500,     DEVHW_MPU6500,      MPU6500_SPI_BUS,    MPU6500_CS_PIN,     MPU6500_EXTI_PIN,  DEVFLAGS_NONE,  IMU_MPU6500_ALIGN);
        #endif
    #endif

    #if defined(USE_IMU_MPU9250)
        #if defined(MPU9250_SPI_BUS)
        #if !defined(MPU9250_EXTI_PIN)
            #define MPU9250_EXTI_PIN NONE
        #endif
        BUSDEV_REGISTER_SPI(busdev_mpu9250,     DEVHW_MPU9250,      MPU9250_SPI_BUS,    MPU9250_CS_PIN,     MPU9250_EXTI_PIN,  DEVFLAGS_NONE,  IMU_MPU9250_ALIGN);
        #endif
    #endif

    #if defined(USE_IMU_ICM20689)
        #if !defined(ICM20689_EXTI_PIN)
            #define ICM20689_EXTI_PIN NONE
        #endif
        BUSDEV_REGISTER_SPI(busdev_icm20689,    DEVHW_ICM20689,     ICM20689_SPI_BUS,   ICM20689_CS_PIN,    ICM20689_EXTI_PIN,  DEVFLAGS_NONE,  IMU_ICM20689_ALIGN);
    #endif

    #if defined(USE_IMU_ICM42605)
        #if !defined(ICM42605_EXTI_PIN)
            #define ICM42605_EXTI_PIN NONE
        #endif
        BUSDEV_REGISTER_SPI(busdev_icm42605,    DEVHW_ICM42605,     ICM42605_SPI_BUS,   ICM42605_CS_PIN,    ICM42605_EXTI_PIN,  DEVFLAGS_NONE,  IMU_ICM42605_ALIGN);
    #endif

    #if defined(USE_IMU_BMI160)
        #if defined(BMI160_SPI_BUS)
        BUSDEV_REGISTER_SPI(busdev_bmi160,      DEVHW_BMI160,       BMI160_SPI_BUS,     BMI160_CS_PIN,      NONE,  DEVFLAGS_NONE,  IMU_BMI160_ALIGN);
        #endif
    #endif

    #if defined(USE_IMU_BMI088)
        #if defined(BMI088_SPI_BUS)
        BUSDEV_REGISTER_SPI(busdev_bmi088_gyro, DEVHW_BMI088_GYRO,  BMI088_SPI_BUS,     BMI088_GYRO_CS_PIN, NONE,  DEVFLAGS_NONE,  IMU_BMI088_ALIGN);
        BUSDEV_REGISTER_SPI(busdev_bmi088_acc,  DEVHW_BMI088_ACC,   BMI088_SPI_BUS,     BMI088_ACC_CS_PIN,  NONE,  DEVFLAGS_NONE,  IMU_BMI088_ALIGN);
        #endif
    #endif

    #if defined(USE_IMU_BMI270)
        #if !defined(BMI270_EXTI_PIN)
            #define BMI270_EXTI_PIN NONE
        #endif
        BUSDEV_REGISTER_SPI(busdev_bmi270,      DEVHW_BMI270,       BMI270_SPI_BUS,     BMI270_CS_PIN,      BMI270_EXTI_PIN,  DEVFLAGS_NONE,  IMU_BMI270_ALIGN);
    #endif

    #if defined(USE_IMU_LSM6DXX)
        #if !defined(LSM6DXX_EXTI_PIN)
            #define LSM6DXX_EXTI_PIN NONE
        #endif
        BUSDEV_REGISTER_SPI(busdev_lsm6dxx,      DEVHW_LSM6D,       LSM6DXX_SPI_BUS,     LSM6DXX_CS_PIN,      LSM6DXX_EXTI_PIN,  DEVFLAGS_NONE,  IMU_LSM6DXX_ALIGN);
    #endif

    #if defined(USE_IMU_ICM45686)
        #if !defined(ICM45686_EXTI_PIN)
            #define ICM45686_EXTI_PIN NONE
        #endif
        BUSDEV_REGISTER_SPI(busdev_icm45686,    DEVHW_ICM45686,     ICM45686_SPI_BUS,   ICM45686_CS_PIN,    ICM45686_EXTI_PIN,  DEVFLAGS_NONE,  IMU_ICM45686_ALIGN);
    #endif

#endif


/** BAROMETERS **/

#if defined(USE_BARO_BMP280) && defined(BMP280_SPI_BUS)
    BUSDEV_REGISTER_SPI(busdev_bmp280,      DEVHW_BMP280,       BMP280_SPI_BUS,     BMP280_CS_PIN,      NONE,           DEVFLAGS_NONE,      0);
#endif

#if defined(USE_BARO_BMP388) && defined(BMP388_SPI_BUS)
    BUSDEV_REGISTER_SPI(busdev_bmp388,      DEVHW_BMP388,       BMP388_SPI_BUS,     BMP388_CS_PIN,      NONE,           DEVFLAGS_NONE,      0);
#endif

#if defined(USE_BARO_SPL06) && defined(SPL06_SPI_BUS)
    BUSDEV_REGISTER_SPI(busdev_spl06,       DEVHW_SPL06,        SPL06_SPI_BUS,      SPL06_CS_PIN,       NONE,           DEVFLAGS_NONE,      0);
#endif

#if defined(USE_BARO_LPS25H) && defined(LPS25H_SPI_BUS)
    BUSDEV_REGISTER_SPI(busdev_lps25h,      DEVHW_LPS25H,       LPS25H_SPI_BUS,     LPS25H_CS_PIN,      NONE,           DEVFLAGS_NONE,      0);
#endif

#if defined(USE_BARO_MS5611) && defined(MS5611_SPI_BUS)
    BUSDEV_REGISTER_SPI(busdev_ms5611,      DEVHW_MS5611,       MS5611_SPI_BUS,     MS5611_CS_PIN,      NONE,           DEVFLAGS_USE_RAW_REGISTERS, 0);
#endif

#if defined(USE_BARO_DPS310) && defined(DPS310_SPI_BUS)
    BUSDEV_REGISTER_SPI(busdev_dps310,      DEVHW_DPS310,       DPS310_SPI_BUS,     DPS310_CS_PIN,      NONE,           DEVFLAGS_NONE,      0);
#endif

#if defined(USE_BARO_B2SMPB) && defined(B2SMPB_SPI_BUS)
    BUSDEV_REGISTER_SPI(busdev_b2smpb,      DEVHW_B2SMPB,       B2SMPB_SPI_BUS,     B2SMPB_CS_PIN,      NONE,           DEVFLAGS_NONE,      0);
#endif

/** COMPASS SENSORS **/

#if defined(USE_MAG_AK8963) && defined(AK8963_SPI_BUS)
    BUSDEV_REGISTER_SPI(busdev_ak8963,      DEVHW_AK8963,       AK8963_SPI_BUS,     AK8963_CS_PIN,      NONE,           DEVFLAGS_NONE,  0);
#endif

#if defined(USE_MAG_AK8975) && defined(AK8975_SPI_BUS)
    BUSDEV_REGISTER_SPI(busdev_ak8975,      DEVHW_AK8975,       AK8975_SPI_BUS,     AK8975_CS_PIN,      NONE,           DEVFLAGS_NONE,  0);
#endif

#if defined(USE_MAG_RM3100) && defined(RM3100_SPI_BUS)
    BUSDEV_REGISTER_SPI(busdev_rm3100,      DEVHW_RM3100,       RM3100_SPI_BUS,     RM3100_CS_PIN,      NONE,           DEVFLAGS_NONE,  0);
#endif


/** OTHER HARDWARE **/

#if defined(USE_MAX7456)
    BUSDEV_REGISTER_SPI(busdev_max7456,     DEVHW_MAX7456,      MAX7456_SPI_BUS,    MAX7456_CS_PIN,     NONE,           DEVFLAGS_USE_RAW_REGISTERS | DEVFLAGS_SPI_MODE_0,  0);
#endif

#if defined(USE_FLASH_M25P16) && defined(M25P16_SPI_BUS)
    BUSDEV_REGISTER_SPI(busdev_m25p16,      DEVHW_M25P16,       M25P16_SPI_BUS,     M25P16_CS_PIN,      NONE,           DEVFLAGS_NONE,  0);
#endif

#if defined(USE_FLASH_W25N01G)
    BUSDEV_REGISTER_SPI(busdev_w25n01g,     DEVHW_W25N,      W25N01G_SPI_BUS,    W25N01G_CS_PIN,     NONE,           DEVFLAGS_NONE,  0);
#endif

#if defined(USE_FLASH_W25N02K)
    BUSDEV_REGISTER_SPI(busdev_w25n02k,     DEVHW_W25N,      W25N02K_SPI_BUS,    W25N02K_CS_PIN,     NONE,           DEVFLAGS_NONE,  0);
#endif

#if defined(USE_SDCARD) && defined(USE_SDCARD_SPI)
    BUSDEV_REGISTER_SPI(busdev_sdcard_spi,  DEVHW_SDCARD,       SDCARD_SPI_BUS,     SDCARD_CS_PIN,      NONE,           DEVFLAGS_SPI_MODE_0,  0);
#endif

/*
// FIXME(digitalentity): This is unnecessary at the moment as SDIO is not part of BusDevice infrastructure
#if defined(USE_SDCARD) && defined(USE_SDCARD_SDIO)
    BUSDEV_REGISTER_SDIO(busdev_sdcard_sdio,DEVHW_SDCARD,       SDCARD_SDIO_BUS,    SDCARD_CS_PIN,      NONE,           DEVFLAGS_USE_MANUAL_DEVICE_SELECT);
#endif
*/

#endif  // USE_TARGET_HARDWARE_DESCRIPTORS

