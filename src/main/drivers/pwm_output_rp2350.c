/*
 * This file is part of INAV Project.
 *
 * This Source Code Form is subject to the terms of the Mozilla Public
 * License, v. 2.0. If a copy of the MPL was not distributed with this file,
 * You can obtain one at http://mozilla.org/MPL/2.0/.
 *
 * Alternatively, the contents of this file may be used under the terms
 * of the GNU General Public License Version 3, as described below:
 *
 * This file is free software: you may copy, redistribute and/or modify
 * it under the terms of the GNU General Public License as published by the
 * Free Software Foundation, either version 3 of the License, or (at your
 * option) any later version.
 *
 * This file is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General
 * Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program. If not, see http://www.gnu.org/licenses/.
 */

/*
 * RP2350 motor output — DShot 600 via PIO0 — Milestone 7
 *
 * Maps INAV's motor output API onto PIO0 state machines using the DShot 600
 * protocol.  One SM per motor; up to 4 motors on a single PIO block.
 *
 * Motor pin assignments (from target.h):
 *   M1 → MOTOR1_PIN (GP8)    M2 → MOTOR2_PIN (GP9)
 *   M3 → MOTOR3_PIN (GP10)   M4 → MOTOR4_PIN (GP11)
 *
 * All SMs are stopped, their TX FIFOs loaded, then restarted together via
 * pio_enable_sm_mask_in_sync() so every motor frame begins on the same
 * system-clock edge — required by multirotor ESC sync expectations.
 *
 * PIO program is pre-assembled from betaflight/src/platform/PICO/dshot.pio
 * (program "dshot_600").  Embedding pre-assembled instructions avoids a
 * pioasm build step and matches the approach used by uart_pio_rp2350.c.
 *
 * DShot packet format (16 bits, MSB first):
 *   [15:5]  11-bit throttle (0 = stop, 1-47 = commands, 48-2047 = throttle)
 *   [4]     telemetry request
 *   [3:0]   4-bit XOR checksum of bits [15:4], inverted for bidirectional DShot
 *
 * Bidirectional DShot (dshot_bidir_enabled) loads a second PIO program
 * instead, which sends the inverted frame and records the ESC's eRPM reply on
 * the same pin; see dshotBidirProgramInstructions[] below.
 */

#include "platform.h"

#ifdef RP2350

#include <stdbool.h>
#include <stdint.h>

#include "build/build_config.h"

#include "common/utils.h"

#include "drivers/dshot/bidir_dshot.h"
#include "drivers/dshot/dshot_pio_decode.h"
#include "drivers/io_def.h"
#include "drivers/io_types.h"
#include "drivers/pwm_mapping.h"
#include "drivers/pwm_output.h"
#include "drivers/time.h"
#include "drivers/timer.h"

#include "flight/mixer.h"

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "hardware/pwm.h"

/* ── Pre-assembled DShot 600 PIO program ─────────────────────────────────────
 *
 * Source: betaflight/src/platform/PICO/dshot.pio, program "dshot_600"
 * Compiled with: pioasm dshot.pio /dev/stdout
 * Copyright (c) 2021-2024 Betaflight contributors.  GPL-3.0.
 *
 * Bit period = DSHOT_BIT_PERIOD (40) PIO cycles.  The SM clock divider is set
 * so one PIO cycle ≈ 1.667 µs / 40 ≈ 41.67 ns at the configured system clock
 * (currently 192 MHz → clkdiv = 8.0 exactly).
 *
 * Signal encoding (non-bidirectional):
 *   '1' bit → pin HIGH for 30 cycles then LOW for 10
 *   '0' bit → pin HIGH for 15 cycles then LOW for 25
 *
 * The SM blocks on a TX-FIFO pull.  It discards the top 16 bits of the
 * 32-bit word ("out y, 16") then shifts out the lower 16, MSB first.
 *
 * INAV addition, the keep-alive head (instructions 0-3) and the shared frame
 * end (17).  Every frame ends at 17, the wrap top, so the wrap bottom alone
 * selects what follows a frame:
 *   wrap bottom 4  normal: short gap, then wait for the next packet
 *   wrap bottom 0  keep-alive: 960 cycle gap (40 us at DShot 600, as on the
 *                  STM32 targets), then "pull noblock", which takes register
 *                  X when the FIFO is empty, so the frame in X repeats with
 *                  no help from the CPU.  See pwmSetMotorDMACircular().
 */
#define DSHOT_BIT_PERIOD        40   /* PIO cycles per DShot bit */
#define DSHOT_KEEPALIVE_TARGET  0    /* wrap bottom: keep-alive */
#define DSHOT_NORMAL_TARGET     4    /* wrap bottom and entry point: normal */
#define DSHOT_WRAP              17
/* One keep-alive frame with its gap, in bit periods, rounded up */
#define DSHOT_KEEPALIVE_PERIOD_BITS 42

/* Bidirectional program, see dshotBidirProgramInstructions[] */
#define DSHOT_BIDIR_PROGRAM_LENGTH  28
#define DSHOT_BIDIR_WRAP            (DSHOT_BIDIR_PROGRAM_LENGTH - 1)
#define DSHOT_BIDIR_IDLE_PC         0    /* "pull block": exchange over */
/* Cycles of one iteration of the reply wait loop */
#define DSHOT_BIDIR_WAIT_LOOP_CYCLES 2
/* How long after its frame the ESC may start its reply.  The reply comes
 * about 30 us after the frame, as on the STM32 targets (45 us there). */
#define DSHOT_BIDIR_REPLY_WAIT_US   45
/* Autopush threshold: six 5-bit run fields to an RX FIFO word */
#define DSHOT_BIDIR_PUSH_BITS       (DSHOT_PIO_FIELDS_PER_WORD * DSHOT_PIO_FIELD_BITS)

/* DShot command queue, the same timing as dshot.c on STM32/AT32: the repeats
 * of a command 1 ms apart with no frames in between, 10 ms without frames
 * after it, up to 8 commands waiting.  After a beacon tone the next command
 * waits 100 ms, the ESC beeps and ignores commands meanwhile. */
#define DSHOT_COMMAND_DELAY_US      1000
#define DSHOT_COMMAND_INTERVAL_US   10000
#define DSHOT_COMMAND_BEEP_INTERVAL_US 100000
#define DSHOT_COMMAND_QUEUE_LENGTH  8

static const uint16_t dshotProgramInstructions[] = {
    0xe05f, //  0: set    y, 31                       — keep-alive gap counter
    0x1d81, //  1: jmp    y--, 1                 [29] — 32 x 30 cycles, line low
    0x8080, //  2: pull   noblock                     — FIFO empty: OSR = X
    0x0007, //  3: jmp    7
    0xff00, //  4: set    pins, 0                [31] — inter-frame gap (low)
    0xb442, //  5: nop                           [20] — extend gap to ≥2 µs
    0x80a0, //  6: pull   block                       — wait for next packet
    0x6050, //  7: out    y, 16                       — discard top 16 bits
    0x6041, //  8: out    y, 1                        — shift next bit into y
    0x006e, //  9: jmp    !y, 14                      — branch on bit=0
    0xfd01, // 10: set    pins, 1                [29] — bit=1: high for 30 cyc
    0xe600, // 11: set    pins, 0                [6]  — then low for 10 cyc
    0x00e8, // 12: jmp    !osre, 8                    — more bits? loop
    0x0011, // 13: jmp    17                          — frame done
    0xee01, // 14: set    pins, 1                [14] — bit=0: high for 15 cyc
    0xf400, // 15: set    pins, 0                [20] — then low for 25 cyc
    0x01e8, // 16: jmp    !osre, 8               [1]  — more bits? loop
    0xe000, // 17: set    pins, 0                     — frame done, .wrap
};

static const struct pio_program dshotProgram = {
    .instructions = dshotProgramInstructions,
    .length       = 18,
    .origin       = -1,
    .pio_version  = 0,
#if PICO_PIO_VERSION > 0
    .used_gpio_ranges = 0x0,
#endif
};

static inline pio_sm_config dshotGetDefaultConfig(uint offset)
{
    pio_sm_config c = pio_get_default_sm_config();
    sm_config_set_wrap(&c, offset + DSHOT_NORMAL_TARGET,
                           offset + DSHOT_WRAP);
    return c;
}

#ifdef USE_DSHOT_BIDIR_PIO
/* ── Bidirectional DShot PIO program ─────────────────────────────────────────
 *
 * INAV's own, hand-assembled like the one above.  Same 40 cycle DShot bit and
 * the same clock divider, signalling inverted: the line idles high, a '1' bit
 * is low for 30 cycles then high for 10, a '0' low for 15 then high for 25.
 * The pin is one pin for set, out, jmp pin; pull-up on, so the line stays
 * high while the state machine listens or waits with the pin as input.
 *
 * TX FIFO word:  [31:16] reply wait, in wait loop iterations (2 cycles)
 *                [15:0]  DShot packet, inverted: "out pins" sends it as is
 *
 *  0 pull:     pull   block                 wait for a frame (idle, pin input)
 *  1           set    pindirs, 1            drive the line, latch is high
 *  2           out    x, 16                 reply wait
 *  3 bitloop:  set    pins, 0       [14]    bit starts: 15 cycles low
 *  4           out    pins, 1       [14]    inverted bit: 15 cycles low ('1') or high ('0')
 *  5           set    pins, 1       [8]     9 cycles high
 *  6           jmp    !osre, bitloop        + 1 = 40
 *  7           set    pindirs, 0    [7]     release the line, let it settle
 *  8 wait:     jmp    x--, wait_chk
 *  9           jmp    pull                  no reply: leaves the RX FIFO empty
 * 10 wait_chk: jmp    pin, wait             still high: 2 cycles a check
 * 11           set    y, 23                 start bit seen: 24 fields to store
 * 12 low:      set    x, 31
 * 13 low_lp:   jmp    x--, low_chk
 * 14           jmp    fill                  low 31 checks: recording over
 * 15 low_chk:  jmp    pin, low_end
 * 16           jmp    low_lp        [1]     4 cycles a check
 * 17 low_end:  in     x, 5
 * 18           jmp    y--, high             (fields left: always, y is odd here)
 * 19 high:     set    x, 31
 * 20 high_lp:  jmp    x--, high_chk [1]
 * 21           jmp    fill                  high 31 checks: the reply is over
 * 22 high_chk: jmp    pin, high_lp  [1]     4 cycles a check
 * 23           in     x, 5
 * 24           jmp    y--, low
 * 25           jmp    pull                  24 fields stored
 * 26 fill:     in     x, 5                  X wrapped to all ones: field 31
 * 27           jmp    y--, fill             .wrap (to 0)
 *
 * Every wait is counted, so the state machine always gets back to "pull" on
 * its own, whether the ESC replies or not; a reply is exactly four RX FIFO
 * words (autopush at 30 bits), see dshot_pio_decode.h.  From the check that
 * saw a run start to the one that saw it end the cycles are 4 per check plus
 * DSHOT_PIO_*_RUN_OFFSET: the first low run has 4 cycles (10 to 15) before
 * its first check, the other low runs 6 (22 to 15, the delay of 22 counts on
 * the fall-through as well), the high runs 6 (15 to 22).
 */
static const uint16_t dshotBidirProgramInstructions[] = {
    0x80a0, //  0: pull   block
    0xe081, //  1: set    pindirs, 1
    0x6030, //  2: out    x, 16
    0xee00, //  3: set    pins, 0                [14]
    0x6e01, //  4: out    pins, 1                [14]
    0xe801, //  5: set    pins, 1                [8]
    0x00e3, //  6: jmp    !osre, 3
    0xe780, //  7: set    pindirs, 0             [7]
    0x004a, //  8: jmp    x--, 10
    0x0000, //  9: jmp    0
    0x00c8, // 10: jmp    pin, 8
    0xe057, // 11: set    y, 23
    0xe03f, // 12: set    x, 31
    0x004f, // 13: jmp    x--, 15
    0x001a, // 14: jmp    26
    0x00d1, // 15: jmp    pin, 17
    0x010d, // 16: jmp    13                     [1]
    0x4025, // 17: in     x, 5
    0x0093, // 18: jmp    y--, 19
    0xe03f, // 19: set    x, 31
    0x0156, // 20: jmp    x--, 22                [1]
    0x001a, // 21: jmp    26
    0x01d4, // 22: jmp    pin, 20                [1]
    0x4025, // 23: in     x, 5
    0x008c, // 24: jmp    y--, 12
    0x0000, // 25: jmp    0
    0x4025, // 26: in     x, 5
    0x009a, // 27: jmp    y--, 26
};

STATIC_ASSERT(ARRAYLEN(dshotBidirProgramInstructions) == DSHOT_BIDIR_PROGRAM_LENGTH, dshot_bidir_program_length);

static const struct pio_program dshotBidirProgram = {
    .instructions = dshotBidirProgramInstructions,
    .length       = DSHOT_BIDIR_PROGRAM_LENGTH,
    .origin       = -1,
    .pio_version  = 0,
#if PICO_PIO_VERSION > 0
    .used_gpio_ranges = 0x0,
#endif
};
#endif /* USE_DSHOT_BIDIR_PIO */

/* ── Module state ────────────────────────────────────────────────────────── */

#define DSHOT_MAX_MOTORS 4

typedef struct {
    uint     pin;
    uint     sm;
    uint16_t value;
    bool     requestTelemetry;
} dshotMotor_t;

static dshotMotor_t dshotMotors[DSHOT_MAX_MOTORS];
static uint         dshotMotorCount  = 0;
static bool         dshotInitialized = false;
static bool         dshotEnabled     = true;
/* Bidirectional program loaded instead of the plain one */
static bool         dshotBidir       = false;
/* dshotBidirProgram's reply wait, in wait loop iterations */
static uint32_t     dshotBidirReplyWait;
static uint         dshotProgramOffset;
/* Frame spacing, same rule as pwm_output.c. 0 = not set up. */
static timeUs_t     dshotUpdateIntervalUs = 0;
static timeUs_t     dshotLastUpdateUs     = 0;

static motorPwmProtocolTypes_e initProtocol = PWM_TYPE_STANDARD;
static pwmInitError_e          rp2350PwmError = PWM_INIT_ERROR_NONE;

/* ── Standard-PWM motor state ────────────────────────────────────────────── */

/*
 * Non-DShot motor protocols (Standard PWM, Oneshot125, Brushed, etc.) use
 * the same RP2350 hardware PWM peripheral as servos, on the motor GPIO pins
 * assigned from timerHardware[].
 *
 * Update rate 400 Hz → period = 2.5 ms; with 1 µs/tick: wrap = 2499.
 * pwm_set_gpio_level(pin, us) writes pulse width in µs directly.
 * The INAV motor value passed to pwmWriteMotor() is already in µs (1000–2000).
 */
#define MOTOR_PWM_WRAP   2499u   /* 2.5 ms period = 400 Hz at 1 µs/tick */
#define MOTOR_MIN_US     1000u
#define MOTOR_MAX_US     2000u

static uint8_t motorPwmPins[DSHOT_MAX_MOTORS];
static uint8_t motorPwmCount       = 0;
static bool    motorPwmInitialized = false;
static bool    motorPwmEnabled     = true;

/* ── Servo state ─────────────────────────────────────────────────────────── */

/*
 * Servo PWM via hardware PWM slices (NOT PIO — different from DShot motors).
 * 8 slices × 2 channels = 16 possible servo outputs.
 *
 * Timing: clkdiv = sysHz / 1_000_000 → 1 µs per tick; wrap = 19999 → 50 Hz.
 * pwm_set_gpio_level(pin, us) sets pulse width directly in microseconds.
 */
#define RP2350_MAX_SERVOS    8u
#define SERVO_PWM_WRAP       19999u   /* 20 ms period = 50 Hz at 1 µs/tick */
#define SERVO_MIN_US         750u
#define SERVO_MAX_US         2250u
#define SERVO_DEFAULT_US     1500u    /* center pulse */

static uint8_t servoHwPins[RP2350_MAX_SERVOS];
static uint8_t servoCount     = 0;
static bool    servoInitialized = false;

/* Snapshot of the resolved motor/servo → timerHardware assignment, kept in
 * sync with pwmMotorAndServoInit().  Backs MSP2_INAV_OUTPUT_ASSIGNMENT and
 * MSP2_INAV_QUERY_OUTPUT_ASSIGNMENT (pwmGetOutputAssignment()).
 */
static timMotorServoHardware_t rp2350OutputAssignment;

/* DShot commands (spin direction, EDT enable, beacon tones) waiting to go
 * out, and the one going out: a later command must not replace an earlier
 * one, at arming the beacon tone follows the EDT request right away */
static dshotCommands_e dshotCommandQueue[DSHOT_COMMAND_QUEUE_LENGTH];
static uint8_t         dshotCommandQueueHead  = 0;
static uint8_t         dshotCommandQueueCount = 0;
static dshotCommands_e dshotCommandCurrent    = 0;
static int             dshotCommandRepeatsLeft = 0;
static timeUs_t        dshotCommandLastSentUs  = 0;
static timeUs_t        dshotCommandPostDelayUs = 0;
/* Least time from the last command frame to the next command */
static timeUs_t        dshotCommandIntervalUs  = DSHOT_COMMAND_INTERVAL_US;

static bool dshotCommandsExecute(timeUs_t currentTimeUs, bool *isCommand);

/* ── DShot packet construction ───────────────────────────────────────────── */

static uint16_t prepareDshotPacket(uint16_t value, bool requestTelemetry)
{
    uint16_t packet = ((uint16_t)(value << 1)) | (requestTelemetry ? 1u : 0u);
    uint16_t csum = 0;
    uint16_t csum_data = packet;
    for (int i = 0; i < 3; i++) {
        csum ^= csum_data;
        csum_data >>= 4;
    }
    if (dshotBidir) {
        /* The inverted checksum is what asks the ESC for the eRPM reply */
        csum = ~csum;
    }
    csum &= 0xfu;
    return (packet << 4) | csum;
}

#ifdef USE_DSHOT_BIDIR_PIO
/* The bidirectional state machine waits for its next frame at "pull" with an
 * empty TX FIFO once the exchange, reply included, is over */
static bool dshotBidirMotorIdle(const dshotMotor_t *motor)
{
    return pio_sm_is_tx_fifo_empty(pio0, motor->sm) &&
           pio_sm_get_pc(pio0, motor->sm) == dshotProgramOffset + DSHOT_BIDIR_IDLE_PC;
}

/* The reply the idle state machine recorded to its last frame, to the bidir layer */
static void dshotBidirProcessReply(uint motorIndex)
{
    const uint sm = dshotMotors[motorIndex].sm;
    const uint level = pio_sm_get_rx_fifo_level(pio0, sm);

    if (level == 0) {
        dshotProcessPacket(DSHOT_TELEMETRY_NOEDGE, (uint8_t)motorIndex);
        return;
    }

    if (level != DSHOT_PIO_REPLY_WORDS) {
        /* Cannot happen, a reply is always the whole four words */
        pio_sm_clear_fifos(pio0, sm);
        dshotProcessPacket(DSHOT_TELEMETRY_INVALID, (uint8_t)motorIndex);
        return;
    }

    uint32_t words[DSHOT_PIO_REPLY_WORDS];
    for (uint i = 0; i < DSHOT_PIO_REPLY_WORDS; i++) {
        words[i] = pio_sm_get(pio0, sm);
    }

    const uint32_t gcr = dshotPioDecodeReply(words);
    dshotProcessPacket((gcr == DSHOT_PIO_GCR_INVALID) ? DSHOT_TELEMETRY_INVALID : dshotDecodeGcr(gcr),
                       (uint8_t)motorIndex);
}
#endif

/* ── Motor output API ────────────────────────────────────────────────────── */

void pwmWriteMotor(uint8_t index, uint16_t value)
{
    if (dshotInitialized) {
        if (dshotEnabled && index < dshotMotorCount) {
            dshotMotors[index].value = value;
        }
    } else if (motorPwmInitialized && motorPwmEnabled && index < motorPwmCount) {
        /* value=0 means disarmed; output minimum throttle pulse */
        uint16_t us = (value == 0) ? MOTOR_MIN_US
                                   : (uint16_t)constrain(value, MOTOR_MIN_US, MOTOR_MAX_US);
        pwm_set_gpio_level(motorPwmPins[index], us);
    }
}

void pwmShutdownPulsesForAllMotors(uint8_t motorCount)
{
    if (dshotInitialized) {
        for (uint8_t i = 0; i < motorCount && i < dshotMotorCount; i++) {
            dshotMotors[i].value = 0;
        }
        pwmCompleteMotorUpdate();
    } else if (motorPwmInitialized) {
        for (uint8_t i = 0; i < motorCount && i < motorPwmCount; i++) {
            pwm_set_gpio_level(motorPwmPins[i], MOTOR_MIN_US);
        }
    }
}

void pwmCompleteMotorUpdate(void)
{
    /* Standard PWM: pwm_set_gpio_level() takes effect immediately — no work needed */
    if (!dshotInitialized || !dshotEnabled || dshotMotorCount == 0) {
        return;
    }

    /*
     * Called from the scheduler's busy loop, not once per PID loop.  Without
     * this limit the SMs are stopped and their OSR reloaded every few
     * microseconds, in the middle of a frame, and no frame ever completes.
     */
    const timeUs_t currentTimeUs = micros();
    if ((dshotUpdateIntervalUs == 0) || ((currentTimeUs - dshotLastUpdateUs) <= dshotUpdateIntervalUs)) {
        return;
    }

#ifdef USE_DSHOT_BIDIR_PIO
    if (dshotBidir) {
        /* A frame, the turnaround and the reply take longer than the frame
         * interval: the next frame waits for every motor's exchange to end,
         * which the state machines do on their own, reply or not */
        for (uint i = 0; i < dshotMotorCount; i++) {
            if (!dshotBidirMotorIdle(&dshotMotors[i])) {
                return;
            }
        }
        /* Frame success % per second (MSP2_INAV_ESC_RPM), as dshot.c does */
        escSensorFrameWindowUpdate(currentTimeUs / 1000);
        for (uint i = 0; i < dshotMotorCount; i++) {
            dshotBidirProcessReply(i);
        }
    }
#endif

    bool isCommand;
    if (!dshotCommandsExecute(currentTimeUs, &isCommand)) {
        return;
    }

    dshotLastUpdateUs = currentTimeUs;

    uint32_t motorMask = 0;
    for (uint i = 0; i < dshotMotorCount; i++) {
        motorMask |= 1u << dshotMotors[i].sm;
    }

    /* Stop all SMs before loading FIFOs — required for simultaneous restart */
    pio_set_sm_mask_enabled(pio0, motorMask, false);

    for (uint i = 0; i < dshotMotorCount; i++) {
        uint16_t value = dshotMotors[i].value;
        bool telemetry = dshotMotors[i].requestTelemetry;

        if (isCommand) {
            value    = (uint16_t)dshotCommandCurrent;
            telemetry = true;
        }

        uint16_t packet = prepareDshotPacket(value, telemetry);
        uint32_t word;
        if (dshotBidir) {
            /* The program sends the packet inverted, with the reply wait on top */
            word = (dshotBidirReplyWait << 16) | (uint16_t)~packet;
        } else {
            /* PIO discards top 16 bits ("out y, 16") — packet in lower half */
            word = packet;
            /* Discard any stale packet left in the FIFO from a missed cycle */
            pio_sm_drain_tx_fifo(pio0, dshotMotors[i].sm);
        }
        pio_sm_put(pio0, dshotMotors[i].sm, word);
        dshotMotors[i].requestTelemetry = false;
    }

    pio_enable_sm_mask_in_sync(pio0, motorMask);
}

/* ── Motor enable / disable ──────────────────────────────────────────────── */

/* GPIO of a motor output, -1 when there is no such motor */
static int motorGpio(int motorIndex)
{
    if (motorIndex < 0) {
        return -1;
    }
    if (dshotInitialized) {
        return ((uint)motorIndex < dshotMotorCount) ? (int)dshotMotors[motorIndex].pin : -1;
    }
    if (motorPwmInitialized) {
        return (motorIndex < motorPwmCount) ? (int)motorPwmPins[motorIndex] : -1;
    }
    return -1;
}

/*
 * Only the ESC passthrough (4-way interface) calls this.  It drives the motor
 * pins as plain GPIO afterwards, but IOConfigGPIO() leaves the pin function
 * alone once one is selected, so the pins would stay with the PIO / PWM
 * slice.  Hand them to SIO here (input, output latch low); the pull-down from
 * the init keeps the line low until the 4-way interface sets its pull-up.
 * pwmRestoreMotorPin() gives them back.
 */
void pwmDisableMotors(void)
{
    dshotEnabled    = false;
    motorPwmEnabled = false;
    for (int i = 0; motorGpio(i) >= 0; i++) {
        gpio_init((uint)motorGpio(i));
    }
}

void pwmEnableMotors(void)
{
    dshotEnabled    = true;
    motorPwmEnabled = true;
}

/* Length of one DShot bit of the configured protocol */
static float dshotBitPeriodUs(void)
{
    switch (initProtocol) {
        case PWM_TYPE_DSHOT150: return 6.666667f;
        case PWM_TYPE_DSHOT300: return 3.333333f;
        default:                return 1.666667f; /* DShot 600 */
    }
}

/*
 * Keep-alive for the config save.  The flash erase / program stalls the CPU
 * with the interrupts off, so nothing feeds the TX FIFOs; the PIO keeps
 * running.  There is no DMA here, the name comes from the STM32 targets:
 * the state machines are switched to the keep-alive wrap, where they repeat
 * the motor-stop frame from register X on their own, see the PIO program.
 */
void pwmSetMotorDMACircular(bool circular)
{
    /* Bidirectional: as on the STM32 targets, no keep-alive.  The exchange in
     * flight ends on its own and the pins wait as inputs with the pull-up
     * until the next frame. */
    if (!dshotInitialized || dshotBidir) {
        return;
    }

    for (uint i = 0; i < dshotMotorCount; i++) {
        const uint sm = dshotMotors[i].sm;
        /* The wrap bottom is only looked at when a frame ends, so both
         * switches are safe at any moment, also in the middle of a frame. */
        pio_sm_set_wrap(pio0, sm,
                        dshotProgramOffset + (circular ? DSHOT_KEEPALIVE_TARGET : DSHOT_NORMAL_TARGET),
                        dshotProgramOffset + DSHOT_WRAP);
        if (circular) {
            /* A state machine waiting for a packet needs one to reach the
             * frame end; a motor-stop frame, the same as the ones that follow */
            pio_sm_put(pio0, sm, 0u);
        }
    }

    if (!circular) {
        /* Let the last keep-alive frame and its gap pass, so that the next
         * pwmCompleteMotorUpdate() finds idle state machines */
        delayMicroseconds((timeUs_t)(DSHOT_KEEPALIVE_PERIOD_BITS * dshotBitPeriodUs()) + 1);
    }
}

/* ── Protocol queries ────────────────────────────────────────────────────── */

bool isMotorProtocolDshot(void)
{
    switch (initProtocol) {
        case PWM_TYPE_DSHOT150:
        case PWM_TYPE_DSHOT300:
        case PWM_TYPE_DSHOT600:
            return true;
        default:
            return false;
    }
}

bool isMotorProtocolDigital(void)
{
    return isMotorProtocolDshot();
}

/* ── DShot command queue ─────────────────────────────────────────────────── */

void initDShotCommands(void)
{
    dshotCommandQueueHead   = 0;
    dshotCommandQueueCount  = 0;
    dshotCommandRepeatsLeft = 0;
    dshotCommandPostDelayUs = 0;
}

void sendDShotCommand(dshotCommands_e cmd)
{
    if (dshotCommandQueueCount >= DSHOT_COMMAND_QUEUE_LENGTH) {
        return;     /* full: dropped, as the circular buffer in dshot.c does */
    }
    dshotCommandQueue[(dshotCommandQueueHead + dshotCommandQueueCount) % DSHOT_COMMAND_QUEUE_LENGTH] = cmd;
    dshotCommandQueueCount++;
}

/* Settings the ESC stores are sent 10 times, it takes them only after 6;
 * beacon tones once */
static int dshotCommandRepeats(dshotCommands_e cmd)
{
    switch (cmd) {
        case DSHOT_CMD_EXTENDED_TELEMETRY_ENABLE:
        case DSHOT_CMD_SPIN_DIRECTION_NORMAL:
        case DSHOT_CMD_SPIN_DIRECTION_REVERSED:
            return 10;
        default:
            return 1;
    }
}

/*
 * executeDShotCommands() of dshot.c.  True when a frame goes out now, and
 * *isCommand says whether it is the command frame; false in the gaps around
 * and between the command repeats, where no frame goes out at all.
 */
static bool dshotCommandsExecute(timeUs_t currentTimeUs, bool *isCommand)
{
    *isCommand = false;

    if (dshotCommandRepeatsLeft == 0) {
        if (dshotCommandQueueCount > 0 && (currentTimeUs - dshotCommandLastSentUs > dshotCommandIntervalUs)) {
            dshotCommandCurrent = dshotCommandQueue[dshotCommandQueueHead];
            dshotCommandQueueHead = (dshotCommandQueueHead + 1) % DSHOT_COMMAND_QUEUE_LENGTH;
            dshotCommandQueueCount--;
            dshotCommandRepeatsLeft = dshotCommandRepeats(dshotCommandCurrent);
            dshotCommandPostDelayUs = DSHOT_COMMAND_INTERVAL_US;
            dshotCommandIntervalUs = (dshotCommandCurrent >= DSHOT_CMD_BEACON1 && dshotCommandCurrent <= DSHOT_CMD_BEACON5)
                                     ? DSHOT_COMMAND_BEEP_INTERVAL_US : DSHOT_COMMAND_INTERVAL_US;
        } else {
            if (dshotCommandPostDelayUs) {
                if (currentTimeUs - dshotCommandLastSentUs < dshotCommandPostDelayUs) {
                    return false;
                }
                dshotCommandPostDelayUs = 0;
            }
            return true;
        }
    }

    if (currentTimeUs - dshotCommandLastSentUs < DSHOT_COMMAND_DELAY_US) {
        return false;
    }
    dshotCommandRepeatsLeft--;
    dshotCommandLastSentUs = currentTimeUs;
    *isCommand = true;
    return true;
}

/* ── Telemetry / pin tag ─────────────────────────────────────────────────── */

void pwmRequestMotorTelemetry(int motorIndex)
{
    if ((uint)motorIndex < dshotMotorCount) {
        dshotMotors[motorIndex].requestTelemetry = true;
    }
}

/* Helper for the ESC passthrough */
ioTag_t pwmGetMotorPinTag(int motorIndex)
{
    const int gpio = motorGpio(motorIndex);
    if (gpio < 0) {
        return IOTAG_NONE;
    }
    return (ioTag_t)DEFIO_TAG_MAKE(gpio / 16, gpio % 16);
}

/*
 * Helper for the ESC passthrough: the pin goes back to its PIO state machine
 * or PWM slice.  The state machine was left waiting for a frame with the pin
 * low and still has the pin direction, only the function and the pull, which
 * the 4-way interface turned into a pull-up, have to be put back.  The
 * bidirectional one waits with the pin as input, on the pull-up.
 */
void pwmRestoreMotorPin(int motorIndex)
{
    const int gpio = motorGpio(motorIndex);
    if (gpio < 0) {
        return;
    }
    if (dshotInitialized) {
        gpio_set_pulls((uint)gpio, dshotBidir, !dshotBidir);
        pio_gpio_init(pio0, (uint)gpio);
        if (dshotBidir) {
            /* A reply recorded while the 4-way interface had the pin is not
             * one to any frame of ours; the state machine is idle by now */
            pio_sm_clear_fifos(pio0, dshotMotors[motorIndex].sm);
        }
    } else {
        gpio_set_pulls((uint)gpio, false, false);
        pwm_set_gpio_level((uint)gpio, MOTOR_MIN_US);
        gpio_set_function((uint)gpio, GPIO_FUNC_PWM);
    }
}

/* ── GPIO helpers ────────────────────────────────────────────────────────── */

/*
 * Convert an INAV ioTag_t to the raw RP2350 GPIO number.
 *
 * ioTag_t encoding: ((gpioid + 1) << 4) | pin
 *   gpioid 0 → Port A (GPIO 0–15)
 *   gpioid 1 → Port B (GPIO 16–31)
 *   gpioid 2 → Port C (GPIO 32–47, RP2350B only)
 *
 * So GPIO number = gpioid * 16 + pin
 *   PA8  (GPIO 8)  → gpioid=0, pin=8  → 0*16+8  = 8
 *   PB0  (GPIO 16) → gpioid=1, pin=0  → 1*16+0  = 16
 */
static inline uint ioTagToGpioNum(ioTag_t tag)
{
    return (uint)(DEFIO_TAG_GPIOID(tag) * 16 + DEFIO_TAG_PIN(tag));
}

/* ── Motor and servo initialisation ─────────────────────────────────────────
 *
 * Iterates timerHardware[] (populated in target.c) to assign each GPIO
 * to motor or servo output.  The assignment for each PWM slice is decided
 * once (when the first pin of that slice is processed) based on:
 *
 *   timerOverrides(sliceId)->outputMode
 *     OUTPUT_MODE_MOTORS  → whole slice is motor output
 *     OUTPUT_MODE_SERVOS  → whole slice is servo output
 *     OUTPUT_MODE_AUTO    → motor if motors still needed, servo otherwise
 *
 * Both channels on a slice always receive the same assignment because they
 * share clkdiv/wrap registers and must run at the same update rate.
 *
 * Called from fc_init.c after the mixer has been configured, so
 * getMotorCount() returns the correct value.
 */

/* Per-slice assignment state (only used inside pwmMotorAndServoInit) */
typedef enum {
    SLICE_UNASSIGNED = 0,
    SLICE_AS_MOTOR,
    SLICE_AS_SERVO,
} sliceAssign_e;

bool pwmMotorAndServoInit(void)
{
    if (dshotInitialized || motorPwmInitialized) {
        return true;  /* already initialized */
    }

    initProtocol = motorConfig()->motorPwmProtocol;
    bool dshot   = isMotorProtocolDshot();
    uint motorCount = (uint)getMotorCount();

    /* ── DShot: load PIO program once ────────────────────────────────── */

#ifdef USE_DSHOT_BIDIR_PIO
    /* Before escSensorInitialize(), which takes the motor line telemetry as
     * its source when this is set */
    dshotBidir = dshot && motorConfig()->useDshotTelemetry;
    dshotTelemetrySetActive(dshotBidir);
#endif

    float dshotClkdiv = 0.0f;
    if (dshot) {
        /*
         * RP2350 PIO GPIO base: the only legal values are 0 (GP0–GP31) or 16
         * (GP16–GP47).  Base 0 covers every pin of an RP2350A; on an RP2350B
         * motor pins must be below GP32 (pio_sm_init() fails otherwise).
         */
        if (pio_set_gpio_base(pio0, 0u) != PICO_OK) {
            rp2350PwmError = PWM_INIT_ERROR_TIMER_INIT_FAILED;
            return false;
        }
        const struct pio_program *program = &dshotProgram;
#ifdef USE_DSHOT_BIDIR_PIO
        if (dshotBidir) {
            program = &dshotBidirProgram;
        }
#endif
        int offset = pio_add_program(pio0, program);
        if (offset < 0) {
            rp2350PwmError = PWM_INIT_ERROR_TIMER_INIT_FAILED;
            return false;
        }
        dshotProgramOffset = (uint)offset;

        /*
         * Bit period varies by protocol; the PIO program uses DSHOT_BIT_PERIOD
         * (40) cycles per bit.  Adjust clkdiv so one PIO cycle equals the
         * required nanoseconds for the selected speed:
         *   DShot 150: 6.667 µs / 40 = 166.7 ns/cycle → clkdiv = 32.0 @ 192 MHz
         *   DShot 300: 3.333 µs / 40 =  83.3 ns/cycle → clkdiv = 16.0 @ 192 MHz
         *   DShot 600: 1.667 µs / 40 =  41.7 ns/cycle → clkdiv =  8.0 @ 192 MHz
         */
        const float bitPeriodUs = dshotBitPeriodUs();
        float clocks_per_us = (float)clock_get_hz(clk_sys) / 1000000.0f;
        dshotClkdiv = (bitPeriodUs / (float)DSHOT_BIT_PERIOD) * clocks_per_us;
        dshotUpdateIntervalUs = 1000000u / getEscUpdateFrequency();
        /* State machine cycles per microsecond, over the wait loop */
        dshotBidirReplyWait = (uint32_t)(DSHOT_BIDIR_REPLY_WAIT_US * (float)DSHOT_BIT_PERIOD / bitPeriodUs)
                              / DSHOT_BIDIR_WAIT_LOOP_CYCLES;
    }

    /* ── Shared hardware-PWM clock divider (1 µs/tick) ───────────────── */

    float clkdiv = (float)clock_get_hz(clk_sys) / 1000000.0f;

    /* ── Slice assignment tracking ────────────────────────────────────── */

    sliceAssign_e sliceAssign[HARDWARE_TIMER_DEFINITION_COUNT];
    for (int s = 0; s < HARDWARE_TIMER_DEFINITION_COUNT; s++) {
        sliceAssign[s] = SLICE_UNASSIGNED;
    }

    uint32_t motorSliceInitMask = 0;
    uint32_t servoSliceInitMask = 0;
    uint motorIdx = 0;
    uint servoIdx = 0;

    /* ── Main assignment loop ─────────────────────────────────────────── */

    for (int i = 0; i < timerHardwareCount; i++) {
        const timerHardware_t *timHw = &timerHardware[i];
        uint8_t sliceId = timer2id(timHw->tim);
        if (sliceId >= HARDWARE_TIMER_DEFINITION_COUNT) {
            continue;  /* safety: unknown slice */
        }
        uint gpio = ioTagToGpioNum(timHw->tag);

        /* First pin on this slice: determine assignment for the whole slice */
        if (sliceAssign[sliceId] == SLICE_UNASSIGNED) {
            uint8_t mode = timerOverrides(sliceId)->outputMode;
            if (mode == OUTPUT_MODE_MOTORS) {
                sliceAssign[sliceId] = SLICE_AS_MOTOR;
            } else if (mode == OUTPUT_MODE_SERVOS) {
                sliceAssign[sliceId] = SLICE_AS_SERVO;
            } else {
                /* AUTO: motor if we still need motors, servo otherwise */
                sliceAssign[sliceId] = (motorIdx < motorCount) ? SLICE_AS_MOTOR
                                                                : SLICE_AS_SERVO;
            }
        }

        if (sliceAssign[sliceId] == SLICE_AS_MOTOR) {
            if (motorIdx >= DSHOT_MAX_MOTORS) {
                rp2350PwmError = PWM_INIT_ERROR_TOO_MANY_MOTORS;
                return false;
            }
            if (dshot) {
                /* ── DShot motor via PIO ─────────────────────────────── */
                int sm = pio_claim_unused_sm(pio0, false);
                if (sm < 0) {
                    rp2350PwmError = PWM_INIT_ERROR_TIMER_INIT_FAILED;
                    return false;
                }
                if (dshotBidir) {
#ifdef USE_DSHOT_BIDIR_PIO
                    pio_sm_config cfg = pio_get_default_sm_config();
                    sm_config_set_wrap(&cfg, dshotProgramOffset, dshotProgramOffset + DSHOT_BIDIR_WRAP);
                    sm_config_set_set_pins(&cfg, gpio, 1);
                    sm_config_set_out_pins(&cfg, gpio, 1);
                    sm_config_set_jmp_pin(&cfg, gpio);
                    pio_gpio_init(pio0, gpio);
                    /* Input with the pull-up: idle high, the line the ESC
                     * looks for at power-up to pick bidirectional DShot */
                    pio_sm_set_consecutive_pindirs(pio0, (uint)sm, gpio, 1, false);
                    gpio_set_pulls(gpio, true, false);
                    sm_config_set_out_shift(&cfg, false, false, 32);  /* left shift, no autopull */
                    sm_config_set_in_shift(&cfg, false, true, DSHOT_BIDIR_PUSH_BITS); /* left shift, autopush */
                    sm_config_set_clkdiv(&cfg, dshotClkdiv);
                    if (pio_sm_init(pio0, (uint)sm, dshotProgramOffset, &cfg) != PICO_OK) {
                        rp2350PwmError = PWM_INIT_ERROR_TIMER_INIT_FAILED;
                        return false;
                    }
                    /* Output latch high, for when a frame drives the pin */
                    pio_sm_exec(pio0, (uint)sm, pio_encode_set(pio_pins, 1));
                    pio_sm_set_enabled(pio0, (uint)sm, true);
#endif
                } else {
                    pio_sm_config cfg = dshotGetDefaultConfig(dshotProgramOffset);
                    sm_config_set_set_pins(&cfg, gpio, 1);
                    pio_gpio_init(pio0, gpio);
                    pio_sm_set_consecutive_pindirs(pio0, (uint)sm, gpio, 1, true);
                    gpio_set_pulls(gpio, false, true);            /* pulldown — idle low */
                    sm_config_set_out_shift(&cfg, false, false, 32); /* left shift, no autopull */
                    sm_config_set_fifo_join(&cfg, PIO_FIFO_JOIN_TX);
                    sm_config_set_clkdiv(&cfg, dshotClkdiv);
                    if (pio_sm_init(pio0, (uint)sm, dshotProgramOffset + DSHOT_NORMAL_TARGET, &cfg) != PICO_OK) {
                        rp2350PwmError = PWM_INIT_ERROR_TIMER_INIT_FAILED;
                        return false;
                    }
                    /* Keep-alive frame: the motor-stop packet (value 0, no
                     * telemetry request, checksum 0) is all zeros */
                    pio_sm_exec(pio0, (uint)sm, pio_encode_set(pio_x, 0));
                    pio_sm_set_enabled(pio0, (uint)sm, true);
                }

                dshotMotors[motorIdx].pin              = gpio;
                dshotMotors[motorIdx].sm               = (uint)sm;
                dshotMotors[motorIdx].value            = 0;
                dshotMotors[motorIdx].requestTelemetry = false;
            } else {
                /* ── Standard hardware-PWM motor ─────────────────────── */
                gpio_set_function(gpio, GPIO_FUNC_PWM);
                uint slice = pwm_gpio_to_slice_num(gpio);
                /* Init each slice only once — both channels share clkdiv/wrap */
                if (!(motorSliceInitMask & (1u << slice))) {
                    pwm_config cfg = pwm_get_default_config();
                    pwm_config_set_clkdiv(&cfg, clkdiv);
                    pwm_config_set_wrap(&cfg, MOTOR_PWM_WRAP);
                    pwm_init(slice, &cfg, false);
                    motorSliceInitMask |= (1u << slice);
                }
                pwm_set_gpio_level(gpio, MOTOR_MIN_US);
                pwm_set_enabled(slice, true);
                motorPwmPins[motorIdx] = (uint8_t)gpio;
            }
            motorIdx++;

        } else { /* SLICE_AS_SERVO */
            if (servoIdx >= RP2350_MAX_SERVOS) {
                continue;  /* silently skip: more pins than servo slots */
            }
            gpio_set_function(gpio, GPIO_FUNC_PWM);
            uint slice = pwm_gpio_to_slice_num(gpio);
            /* Init each slice only once — both channels share clkdiv/wrap */
            if (!(servoSliceInitMask & (1u << slice))) {
                pwm_config cfg = pwm_get_default_config();
                pwm_config_set_clkdiv(&cfg, clkdiv);
                pwm_config_set_wrap(&cfg, SERVO_PWM_WRAP);
                pwm_init(slice, &cfg, false);
                servoSliceInitMask |= (1u << slice);
            }
            pwm_set_gpio_level(gpio, SERVO_DEFAULT_US); /* center pulse before enabling */
            pwm_set_enabled(slice, true);
            servoHwPins[servoIdx++] = (uint8_t)gpio;
        }
    }

    /* ── Resolve timerHardware usageFlags ────────────────────────────── */
    /* STM32's pwm_mapping.c updates usageFlags after resolving AUTO so    */
    /* that MSP2_INAV_OUTPUT_MAPPING_EXT2 reports the actual assignment.   */
    /* Do the same here: replace AUTO with the resolved MOTOR or SERVO     */
    /* flag so the configurator displays outputs in the correct order.     */
    for (int i = 0; i < timerHardwareCount; i++) {
        uint8_t sid = timer2id(timerHardware[i].tim);
        if (sid >= HARDWARE_TIMER_DEFINITION_COUNT) {
            continue;
        }
        if (sliceAssign[sid] == SLICE_AS_MOTOR) {
            timerHardware[i].usageFlags = TIM_USE_MOTOR;
        } else if (sliceAssign[sid] == SLICE_AS_SERVO) {
            timerHardware[i].usageFlags = TIM_USE_SERVO;
        }
    }

    /* ── Commit counts ────────────────────────────────────────────────── */

    if (dshot) {
        dshotMotorCount  = motorIdx;
        dshotInitialized = true;
    } else {
        motorPwmCount       = (uint8_t)motorIdx;
        motorPwmInitialized = true;
    }
    servoCount       = (uint8_t)servoIdx;
    servoInitialized = true;

    return true;
}

/* ── Output assignment reporting (MSP2_INAV_OUTPUT_ASSIGNMENT) ─────────────
 *
 * Shared fc_msp.c calls pwmGetOutputAssignment() / pwmCalculateAssignment()
 * to back MSP2_INAV_OUTPUT_ASSIGNMENT (READ) and MSP2_INAV_QUERY_OUTPUT_
 * ASSIGNMENT.  On RP2350 there is no pwm_mapping.c; the authoritative
 * assignment is whatever pwmMotorAndServoInit() resolved into
 * timerHardware[].usageFlags (TIM_USE_MOTOR / TIM_USE_SERVO per pin), so we
 * rebuild the report from those flags.  The simulation flavour
 * (pwmCalculateAssignment) mirrors the same slice-resolution rules that
 * pwmMotorAndServoInit() applies, driven by the proposed override modes,
 * without touching live state.
 * ────────────────────────────────────────────────────────────────────────── */

static void rp2350BuildOutputAssignment(timMotorServoHardware_t *out)
{
    out->maxTimMotorCount = 0;
    out->maxTimServoCount = 0;

    for (int i = 0; i < timerHardwareCount; i++) {
        const uint32_t flags = timerHardware[i].usageFlags;
        if (TIM_IS_MOTOR_ONLY(flags) && out->maxTimMotorCount < MAX_PWM_OUTPUTS) {
            out->timMotors[out->maxTimMotorCount++] = &timerHardware[i];
        } else if (TIM_IS_SERVO_ONLY(flags) && (uint)out->maxTimServoCount < RP2350_MAX_SERVOS) {
            out->timServos[out->maxTimServoCount++] = &timerHardware[i];
        }
    }
}

const timMotorServoHardware_t *pwmGetOutputAssignment(void)
{
    /*
     * usageFlags only carry the resolved MOTOR/SERVO roles after a successful
     * pwmMotorAndServoInit().  MSP servers start post-init, so by the time
     * this is queried the flags reflect the real assignment.  Rebuild on
     * every call (≤10 entries) so reports stay current after re-init.
     */
    rp2350BuildOutputAssignment(&rp2350OutputAssignment);
    return &rp2350OutputAssignment;
}

void pwmCalculateAssignment(timMotorServoHardware_t *out, const uint8_t *proposedModes)
{
    out->maxTimMotorCount = 0;
    out->maxTimServoCount = 0;

    if (proposedModes == NULL) {
        return;
    }

    const uint8_t motorCount = getMotorCount();
    sliceAssign_e sliceAssign[HARDWARE_TIMER_DEFINITION_COUNT];
    for (int s = 0; s < HARDWARE_TIMER_DEFINITION_COUNT; s++) {
        sliceAssign[s] = SLICE_UNASSIGNED;
    }

    uint motorIdx = 0;

    for (int i = 0; i < timerHardwareCount; i++) {
        const timerHardware_t *timHw = &timerHardware[i];
        const uint8_t sliceId = timer2id(timHw->tim);
        if (sliceId >= HARDWARE_TIMER_DEFINITION_COUNT) {
            continue;  /* safety: unknown slice */
        }

        /* First pin on this slice: resolve the role for the whole slice. */
        if (sliceAssign[sliceId] == SLICE_UNASSIGNED) {
            const uint8_t mode = proposedModes[sliceId];
            if (mode == OUTPUT_MODE_MOTORS) {
                sliceAssign[sliceId] = SLICE_AS_MOTOR;
            } else if (mode == OUTPUT_MODE_SERVOS) {
                sliceAssign[sliceId] = SLICE_AS_SERVO;
            } else {
                /* AUTO: motor if we still need motors, servo otherwise */
                sliceAssign[sliceId] = (motorIdx < motorCount) ? SLICE_AS_MOTOR
                                                                : SLICE_AS_SERVO;
            }
        }

        if (sliceAssign[sliceId] == SLICE_AS_MOTOR) {
            /*
             * Hardware limit: the driver can drive at most DSHOT_MAX_MOTORS
             * motor pins (PIO SMs / PWM registers).  Real init() would fail
             * past this point; for the preview just stop listing motors.
             */
            if (motorIdx < DSHOT_MAX_MOTORS && out->maxTimMotorCount < MAX_PWM_OUTPUTS) {
                out->timMotors[out->maxTimMotorCount++] = timHw;
            }
            motorIdx++;
        } else {
            if ((uint)out->maxTimServoCount < RP2350_MAX_SERVOS && out->maxTimServoCount < MAX_PWM_OUTPUTS) {
                out->timServos[out->maxTimServoCount++] = timHw;
            }
        }
    }
}

/* ── ESC update frequency ────────────────────────────────────────────────── */

uint32_t getEscUpdateFrequency(void)
{
    switch (initProtocol) {
        case PWM_TYPE_DSHOT600: return 16000;
        case PWM_TYPE_DSHOT300: return  8000;
        case PWM_TYPE_DSHOT150: return  4000;
        default:                return    400;
    }
}

/* ── Init error reporting ────────────────────────────────────────────────── */

pwmInitError_e getPwmInitError(void)
{
    return rp2350PwmError;
}

const char *getPwmInitErrorMessage(void)
{
    static const char *const msgs[] = {
        [PWM_INIT_ERROR_NONE]                     = "No error",
        [PWM_INIT_ERROR_TOO_MANY_MOTORS]          = "Too many motors",
        [PWM_INIT_ERROR_TOO_MANY_SERVOS]          = "Too many servos",
        [PWM_INIT_ERROR_NOT_ENOUGH_MOTOR_OUTPUTS] = "Not enough motor outputs",
        [PWM_INIT_ERROR_NOT_ENOUGH_SERVO_OUTPUTS] = "Not enough servo outputs",
        [PWM_INIT_ERROR_TIMER_INIT_FAILED]        = "Motor init failed",
    };
    if ((size_t)rp2350PwmError >= ARRAYLEN(msgs) || !msgs[rp2350PwmError]) {
        return "Unknown error";
    }
    return msgs[rp2350PwmError];
}

/* ── Servo output ────────────────────────────────────────────────────────── */

void pwmWriteServo(uint8_t index, uint16_t value)
{
    if (!servoInitialized || index >= servoCount) {
        return;
    }
    /*
     * value=0 means "disarm / center" — output center pulse.
     * Non-zero values are pulse widths in µs, clamped to servo range.
     * At 1 µs/tick, pwm_set_gpio_level(pin, us) sets the pulse directly.
     */
    uint16_t us = (value == 0) ? SERVO_DEFAULT_US
                               : (uint16_t)constrain(value, SERVO_MIN_US, SERVO_MAX_US);
    pwm_set_gpio_level(servoHwPins[index], us);
}

/* ── Beeper stubs (hardware not yet implemented) ─────────────────────────── */

void pwmWriteBeeper(bool onoffBeep)
{
    UNUSED(onoffBeep);
}

bool beeperPwmInit(ioTag_t tag, uint16_t frequency)
{
    UNUSED(tag);
    UNUSED(frequency);

    // Beeper PWM is not implemented on RP2350; report failure so the caller
    // does not believe a PWM beeper is active.
    return false;
}

#endif /* RP2350 */
