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

#include <stdbool.h>
#include <stdint.h>

#include "drivers/dshot/dshot_pio_decode.h"

#define DSHOT_PIO_FIELD_MASK        ((1u << DSHOT_PIO_FIELD_BITS) - 1)
// GCR never has more than two zeros in a row, so no run of the line is longer
#define DSHOT_PIO_MAX_RUN_BITS      3

uint32_t dshotPioDecodeReply(const uint32_t words[DSHOT_PIO_REPLY_WORDS])
{
    uint32_t value = 0;
    int bits = 0;

    for (int i = 0; i < DSHOT_PIO_REPLY_FIELDS; i++) {
        const int shift = (DSHOT_PIO_FIELDS_PER_WORD - 1 - i % DSHOT_PIO_FIELDS_PER_WORD) * DSHOT_PIO_FIELD_BITS;
        const uint32_t field = (words[i / DSHOT_PIO_FIELDS_PER_WORD] >> shift) & DSHOT_PIO_FIELD_MASK;
        // The runs alternate, starting with the low run of the start bit
        const bool lowRun = (i % 2) == 0;
        int len;

        if (field == DSHOT_PIO_FIELD_TIMEOUT) {
            if (lowRun) {
                // The line stayed low: no ESC drives a reply like that
                return DSHOT_PIO_GCR_INVALID;
            }
            // The last high run ran into the idle line and holds whatever is left of the reply
            len = DSHOT_PIO_GCR_BITS - bits;
        } else {
            const int checks = DSHOT_PIO_RUN_COUNT_START - (int)field;
            const int offset = (i == 0) ? DSHOT_PIO_FIRST_RUN_OFFSET : (lowRun ? DSHOT_PIO_LOW_RUN_OFFSET : DSHOT_PIO_HIGH_RUN_OFFSET);
            const int cycles = checks * DSHOT_PIO_LOOP_CYCLES + offset;
            // Each run on its own, rounded, so the ESC clock error does not add up over the reply
            len = (cycles + DSHOT_PIO_GCR_BIT_CYCLES / 2) / DSHOT_PIO_GCR_BIT_CYCLES;
        }

        if (len < 1 || len > DSHOT_PIO_MAX_RUN_BITS) {
            return DSHOT_PIO_GCR_INVALID;
        }

        value = (value << len) | (1u << (len - 1));
        bits += len;

        if (bits >= DSHOT_PIO_GCR_BITS) {
            return (bits == DSHOT_PIO_GCR_BITS) ? value : DSHOT_PIO_GCR_INVALID;
        }
    }

    // Every field used and still short of a reply
    return DSHOT_PIO_GCR_INVALID;
}
