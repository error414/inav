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

#include <stdint.h>

/*
 * Bidirectional DSHOT reply as the RP2350 PIO program in pwm_output_rp2350.c records it.
 *
 * The state machine times every run of the reply line, low and high in turn, starting with
 * the low run the start bit opens. A run is counted in pin checks DSHOT_PIO_LOOP_CYCLES
 * apart, in register X counting down from DSHOT_PIO_RUN_COUNT_START, and the value of X at
 * the check that sees the line change is stored as a 5-bit field: 30 for a change at the
 * first check, 0 for one at the 31st. A run still going at the 31st check ends the
 * recording, and the state machine pads the rest of the fields with
 * DSHOT_PIO_FIELD_TIMEOUT: normally this is the last high run, which runs into the idle
 * line. Exactly DSHOT_PIO_REPLY_FIELDS fields are stored, DSHOT_PIO_FIELDS_PER_WORD to a
 * word with the first one on top (autopush at 30 bits, left shift), so a reply is always
 * DSHOT_PIO_REPLY_WORDS words in the RX FIFO. No reply at all leaves the FIFO empty.
 *
 * All timings are in state machine cycles, 40 to a DSHOT bit; a GCR bit of the reply is
 * four fifths of that.
 */

#define DSHOT_PIO_REPLY_WORDS       4
#define DSHOT_PIO_FIELDS_PER_WORD   6
#define DSHOT_PIO_FIELD_BITS        5
#define DSHOT_PIO_REPLY_FIELDS      (DSHOT_PIO_REPLY_WORDS * DSHOT_PIO_FIELDS_PER_WORD)
#define DSHOT_PIO_FIELD_TIMEOUT     31
#define DSHOT_PIO_RUN_COUNT_START   31

#define DSHOT_PIO_BIT_CYCLES        40
#define DSHOT_PIO_GCR_BIT_CYCLES    (DSHOT_PIO_BIT_CYCLES * 4 / 5)
#define DSHOT_PIO_LOOP_CYCLES       4

// Cycles from the check that saw a run start to the one that saw it end, beyond
// DSHOT_PIO_LOOP_CYCLES per check, set by the instructions between the two loops. The
// first run starts at the check of the 2-cycle reply wait loop, so it also takes the mean
// detection delay difference of the two loops (1 cycle against 2), rounded.
#define DSHOT_PIO_FIRST_RUN_OFFSET  (-1)
#define DSHOT_PIO_LOW_RUN_OFFSET    2
#define DSHOT_PIO_HIGH_RUN_OFFSET   2

// Start bit and four 5-bit GCR symbols, DSHOT_TELEMETRY_GCR_BITS of bidir_dshot.h
#define DSHOT_PIO_GCR_BITS          21

// Never a decoded reply: those always have the start bit, bit 20, set
#define DSHOT_PIO_GCR_INVALID       0

/*
 * The recorded runs of a reply to its 21 GCR bits in the form dshotDecodeGcr() takes
 * (start bit on top, each run of the line packed as 1 followed by zeros), or
 * DSHOT_PIO_GCR_INVALID for runs that are no GCR reply.
 */
uint32_t dshotPioDecodeReply(const uint32_t words[DSHOT_PIO_REPLY_WORDS]);
