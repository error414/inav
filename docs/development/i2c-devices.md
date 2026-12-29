# I2C devices

How INAV finds the I2C bus and address of a sensor or other I2C device, and
how to add a new chip or a new device family.

## Overview

SPI and I2C devices are found differently:

| Bus | Where it is defined | Why |
|---|---|---|
| SPI | A descriptor (`BUSDEV_REGISTER_SPI`) in `src/main/target/common_hardware.c` or in a target's own `target.c` | The chip-select pin is wired on the board, so the target must give it. |
| I2C | A row of the I2C device table in `src/main/target/common_i2c_devices.c` | Any I2C chip can be on any bus. The bus and the address are configuration, not hardware description. |

A driver asks for its device the same way for both buses:

```c
baro->busDev = busDeviceInit(BUSTYPE_ANY, DEVHW_BMP280, 0, OWNER_BARO);
```

`busDeviceInit()` (`src/main/drivers/bus.c`) first looks for an SPI
descriptor of the chip. If there is none, it builds the I2C device from the
table (`i2cDeviceTableInit()`). The driver never sets a bus or an address
itself.

## Where the bus and the address come from

For an I2C device, in order of priority:

1. **The user**, per device family, from the CLI or the configurator:
   `baro_i2c_bus`, `baro_i2c_address`, `mag_i2c_bus`, ... (PG
   `i2cDeviceConfig`, `src/main/drivers/i2c_device_config.c`). `0` keeps
   the default. On a bus the board does not have the device is not found. The `*_i2c_bus`
   settings exist only on boards with at least two hardware I2C buses.
2. **The target**, per chip: `<CHIP>_I2C_BUS` and `<CHIP>_I2C_ADDR` in
   `target.h`, for example `SPL06_I2C_BUS` or `DPS310_I2C_ADDR`.
3. **The target**, per family: `BARO_I2C_BUS`, `MAG_I2C_BUS`,
   `PITOT_I2C_BUS`, `RANGEFINDER_I2C_BUS`, `TEMPERATURE_I2C_BUS`,
   `CURRENT_METER_I2C_BUS`. Every one of them that the target does not set
   falls back to `DEFAULT_I2C_BUS` (`src/main/target/common_post.h`).
   Three devices have their fallback in `common_i2c_devices.c` instead: the
   OLED display goes with the compass (`MAG_I2C_BUS`), IRLOCK and the PCF8574
   I/O expander use `EXTERNAL_I2C_BUS` when the board has one. All three end
   at `DEFAULT_I2C_BUS`.
4. **The table**, the default address of the chip.

A family-wide address set by the user replaces every address of every chip
of the family, and only tag 0 of a chip is probed (see "Chips with several
addresses"). With `*_hardware = AUTO` every chip of the family is then
probed at that one address, so set the chip (`mag_hardware`,
`baro_hardware`, ...) together with the address.

What can be set per family:

| Family | Owner | Bus setting | Address setting | Other |
|---|---|---|---|---|
| Barometer | `OWNER_BARO` | `baro_i2c_bus` | `baro_i2c_address` | `baro_bus_type` |
| Compass | `OWNER_COMPASS` | `mag_i2c_bus` | `mag_i2c_address` | |
| Airspeed (pitot) | `OWNER_AIRSPEED` | `pitot_i2c_bus` | `pitot_i2c_address` | |
| Rangefinder | `OWNER_RANGEFINDER` | `rangefinder_i2c_bus` | none | |
| Temperature (LM75, DS2482) | `OWNER_TEMPERATURE`, `OWNER_1WIRE` | `temperature_i2c_bus` | none | |
| Current meter (INA226) | `OWNER_CURRENT_METER` | `current_meter_i2c_bus` | `current_meter_i2c_address` | |
| OLED display (UG2864) | `OWNER_OLED_DISPLAY` | `oled_i2c_bus` | `oled_i2c_address` | |
| IRLOCK | `OWNER_IRLOCK` | `irlock_i2c_bus` | none | |
| I/O expander (PCF8574) | `OWNER_IO_EXPANDER` | `io_expander_i2c_bus` | none | |

A setting exists only when the firmware has the family (`USE_BARO`,
`USE_MAG`, `USE_INA226`, ...). The bus settings also need
`USE_I2C_DEVICE_BUS_CONFIG`, that is at least two hardware I2C buses.

Some families have no address setting on purpose:

- **Temperature**: `temp_sensor` already gives every LM75 its own partial
  address (tag 0 to 7 = 0x48 to 0x4F), and several of them run at the same
  time. A family address would leave only tag 0 and would also move the
  DS2482 1-Wire bridge, which is in the same family.
- **Rangefinder, IRLOCK, I/O expander**: only the default address of the
  chip is supported, an address setting has not been needed so far.

The `address[]` field of `i2cDeviceConfig_t` still has a slot for every
family. The slots without a setting stay `0`.

`baro_bus_type = I2C` makes the barometer skip the board's SPI descriptors,
so that an external I2C barometer can be used on a board with an SPI one.
With the default `BOARD`, the SPI descriptor wins when the board has one.

## Settings

All settings are in the `PG_I2C_DEVICE_CONFIG` group. They exist only on
boards with hardware I2C (`USE_I2C`, not SITL) and only when the firmware
has the family.

| Setting | Type | Values | Default | Boards |
|---|---|---|---|---|
| `baro_bus_type` | table | `BOARD`, `I2C` | `BOARD` | `USE_BARO` |
| `baro_i2c_bus` | uint8 | 0 to 4 | 0 | `USE_BARO`, 2+ I2C buses |
| `baro_i2c_address` | uint8 | 0 to 127 | 0 | `USE_BARO` |
| `mag_i2c_bus` | uint8 | 0 to 4 | 0 | `USE_MAG`, 2+ I2C buses |
| `mag_i2c_address` | uint8 | 0 to 127 | 0 | `USE_MAG` |
| `pitot_i2c_bus` | uint8 | 0 to 4 | 0 | `USE_PITOT`, 2+ I2C buses |
| `pitot_i2c_address` | uint8 | 0 to 127 | 0 | `USE_PITOT` |
| `rangefinder_i2c_bus` | uint8 | 0 to 4 | 0 | `USE_RANGEFINDER`, 2+ I2C buses |
| `temperature_i2c_bus` | uint8 | 0 to 4 | 0 | `USE_TEMPERATURE_SENSOR`, 2+ I2C buses |
| `current_meter_i2c_bus` | uint8 | 0 to 4 | 0 | `USE_INA226`, 2+ I2C buses |
| `current_meter_i2c_address` | uint8 | 0 to 127, the INA226 is probed only at 64 to 79 (0x40 to 0x4F) | 0 | `USE_INA226` |
| `oled_i2c_bus` | uint8 | 0 to 4 | 0 | `USE_OLED_UG2864`, 2+ I2C buses |
| `oled_i2c_address` | uint8 | 0 to 127 | 0 | `USE_OLED_UG2864` |
| `irlock_i2c_bus` | uint8 | 0 to 4 | 0 | `USE_IRLOCK`, 2+ I2C buses |
| `io_expander_i2c_bus` | uint8 | 0 to 4 | 0 | `USE_I2C_IO_EXPANDER`, 2+ I2C buses |

`0` keeps the bus or the address of the target. The bus is the hardware I2C
bus number counted from 1 (`1` = I2C1). "2+ I2C buses" is
`USE_I2C_DEVICE_BUS_CONFIG`.

Removed settings:

| Removed | Replacement |
|---|---|
| `ina_bus` | `current_meter_i2c_bus`, same bus number, `0` = the target bus |
| `ina_address` | `current_meter_i2c_address`, same address, `0` = 0x40 |
| `mag_to_use` (REVO only) | `mag_i2c_bus`: `mag_to_use = 0` (onboard, I2C1) is `0` or `1`, `mag_to_use = 1` (external, I2C2) is `2` |

## Adding an I2C chip to an existing family

Example: a new barometer `XYZ123` at address 0x76.

1. **Hardware type**: add `DEVHW_XYZ123` to `devHardwareType_e` in
   `src/main/drivers/bus.h`, in the block of its family.
2. **Driver**: in `src/main/drivers/barometer/barometer_xyz123.c`, get the
   device with `busDeviceInit(BUSTYPE_ANY, DEVHW_XYZ123, 0, OWNER_BARO)`.
   Use `BUSTYPE_I2C` instead if the chip has no SPI interface. On a failed
   detection call `busDeviceDeInit()`.
3. **Table row**: in `src/main/target/common_i2c_devices.c`, add the
   per-chip default bus with the other `#ifndef <CHIP>_I2C_BUS` blocks of
   the family:

   ```c
   #ifndef XYZ123_I2C_BUS
   #define XYZ123_I2C_BUS      I2C_TABLE_BARO_BUS
   #endif
   #ifndef XYZ123_I2C_ADDR
   #define XYZ123_I2C_ADDR     0x76
   #endif
   ```

   Then add the row to `i2cDeviceTable[]` in the section of the family:

   ```c
   #ifdef USE_BARO_XYZ123
       { DEVHW_XYZ123,     0,  XYZ123_I2C_BUS,     XYZ123_I2C_ADDR,    DEVFLAGS_NONE },
   #endif
   ```

   Use `DEVFLAGS_USE_RAW_REGISTERS` when the driver reads without sending a
   register address first (sample-only chips such as MS4525, OLED status
   reads).
4. **SPI variant** (only if the chip has one): add a descriptor to
   `src/main/target/common_hardware.c`:

   ```c
   #if defined(USE_BARO_XYZ123) && defined(XYZ123_SPI_BUS)
       BUSDEV_REGISTER_SPI(busdev_xyz123, DEVHW_XYZ123, XYZ123_SPI_BUS, XYZ123_CS_PIN, NONE, DEVFLAGS_NONE, 0);
   #endif
   ```

5. **Enable it** on targets with `USE_BARO_XYZ123` (or through
   `USE_BARO_ALL` in `common_post.h`). A row exists only for chips that are
   compiled in, so a target pays RAM only for its own chips: one
   `busDevice_t` per row.

## Chips with several addresses

A chip whose address pins allow several addresses has one row per address.
The rows share the hardware type and differ in the tag:

```c
{ DEVHW_DPS310,     0,  DPS310_I2C_BUS,     0x76,   DEVFLAGS_NONE },
{ DEVHW_DPS310,     1,  DPS310_I2C_BUS,     0x77,   DEVFLAGS_NONE },
```

The driver tries the tags in order:

```c
for (uint8_t tag = 0; tag < XYZ123_ADDRESS_COUNT && !dev; tag++) {
    busDevice_t * candidate = busDeviceInit(BUSTYPE_I2C, DEVHW_XYZ123, tag, OWNER_BARO);
    ...
}
```

Existing examples: DPS310, IST8310, MS5525 and LM75 (tags 0 to 7 are the
partial address given by `temp_sensor`). Every row has its own device
memory, so several tags of one chip can be in use at the same time.

When the user sets the family address (`baro_i2c_address`, ...), only tag 0
resolves. The others return `NULL`, so the same address is not probed
twice.

When the board has the chip on SPI (a descriptor with tag 0), the other tags
are not looked for on I2C either: they are the other I2C addresses of the
same chip, not a second one.

## Adding a new device family

A family is the set of chips that share a default bus and the user's
`*_i2c_bus` / `*_i2c_address` settings. It is selected by the resource owner
the driver passes to `busDeviceInit()`.

1. **Owner**: if the devices have no owner of their own yet, add one to
   `resourceOwner_e` in `src/main/drivers/resource.h` and its name to
   `ownerNames[]` in `src/main/drivers/resource.c` (same position).
2. **Family**: add `I2C_DEVICE_FAMILY_<NAME>` at the end of
   `i2cDeviceFamily_e` in `src/main/drivers/i2c_device_config.h`, never in
   the middle (the order is the layout of the stored configuration). Map the
   owner to it in `i2cDeviceFamily()` in
   `src/main/drivers/i2c_device_config.c`. A new family moves `address[]`
   and `baroBusType` inside `i2cDeviceConfig_t`, so bump the version in
   `PG_REGISTER(i2cDeviceConfig_t, ...)` in the same change; without it the
   stored addresses would be read from the wrong place.
3. **Settings**: add `<name>_i2c_bus` and, if the address can change,
   `<name>_i2c_address` to the `PG_I2C_DEVICE_CONFIG` group in
   `src/main/fc/settings.yaml`. Copy an existing pair. The bus setting has
   the condition `USE_I2C_DEVICE_BUS_CONFIG`. Then regenerate
   `docs/Settings.md` with `python3 src/utils/update_cli_docs.py`.
4. **Default bus**: add `<NAME>_I2C_BUS` with a `DEFAULT_I2C_BUS` fallback to
   `src/main/target/common_post.h`. In `common_i2c_devices.c` add the
   family macro the rows use:

   ```c
   #if defined(<NAME>_I2C_BUS)
   #define I2C_TABLE_<NAME>_BUS    <NAME>_I2C_BUS
   #else
   #define I2C_TABLE_<NAME>_BUS    I2C_TABLE_NO_BUS
   #endif
   ```

   `I2C_TABLE_NO_BUS` marks a family without a bus on the target; such rows
   resolve to `NULL`. Do not use `I2CINVALID` for that: it is also
   `BUS_I2C_EMULATED`, the software I2C bus of some targets.
5. **Rows**: add the chips as described above.

## Checklist

- No `busdev.i2c.address` or `busdev.i2c.i2cBus` assignment in a driver.
  The address of a chip with several addresses is the tag.
- No I2C descriptor in `target.c`. A target only sets `*_I2C_BUS` and
  `<CHIP>_I2C_ADDR` defines in `target.h`.
- The new chip shows up with `status` on a board, and with
  `<family>_i2c_bus` / `<family>_i2c_address` on another bus or address.
  Without the real part, the I2C device simulator of the INAV Debug Tool can
  stand in for it.
- `docs/Settings.md` regenerated when `settings.yaml` changed.

## Related

- [non-blocking-i2c.md](non-blocking-i2c.md): how drivers transfer data
  without blocking the scheduler.
- [targets/creating-targets.md](targets/creating-targets.md): how to create
  a target.
- [targets/common-issues.md](targets/common-issues.md): mistakes with the
  `*_I2C_BUS` and `<CHIP>_I2C_ADDR` defines in `target.h`.
