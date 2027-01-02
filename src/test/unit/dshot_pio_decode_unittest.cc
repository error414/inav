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

#include <cmath>
#include <cstdint>
#include <vector>

extern "C" {
#include "drivers/dshot/dshot_pio_decode.h"
}

#include "gtest/gtest.h"

// Nibble to GCR symbol, the ESC side of bidir_dshot.c's gcrDecode[]
static const uint32_t gcrEncode[16] = {
    0x19, 0x1b, 0x12, 0x13, 0x1d, 0x15, 0x16, 0x17,
    0x1a, 0x09, 0x0a, 0x0b, 0x1e, 0x0d, 0x0e, 0x0f,
};

// The 21 bits an ESC sends for a 12-bit telemetry value: start bit, then the GCR symbols
// of the value and its inverted nibble checksum. A 1 is a change of the line, so this is
// also exactly the value dshotPioDecodeReply() has to return.
static uint32_t replyBits(uint32_t value12)
{
    const uint32_t csum = ~(value12 ^ (value12 >> 4) ^ (value12 >> 8)) & 0xf;
    const uint32_t value16 = (value12 << 4) | csum;
    uint32_t gcr = 0;
    for (int nibble = 3; nibble >= 0; nibble--) {
        gcr = (gcr << 5) | gcrEncode[(value16 >> (4 * nibble)) & 0xf];
    }
    return (1u << 20) | gcr;
}

// Run lengths in GCR bits of a reply, the last one running into the idle line
static std::vector<int> replyRuns(uint32_t bits21)
{
    std::vector<int> runs;
    for (int i = 20; i >= 0; i--) {
        if ((bits21 >> i) & 1) {
            runs.push_back(1);
        } else {
            runs.back()++;
        }
    }
    return runs;
}

// What the PIO program stores for those runs at an ESC clock off by clockError
// (see dshot_pio_decode.h): the last run, into the idle line, always times out
static void recordRuns(const std::vector<int> &runs, double clockError, uint32_t words[DSHOT_PIO_REPLY_WORDS], bool lastRunTimesOut = true)
{
    std::vector<uint32_t> fields;
    for (size_t i = 0; i < runs.size(); i++) {
        const int offset = (i == 0) ? DSHOT_PIO_FIRST_RUN_OFFSET : ((i % 2 == 0) ? DSHOT_PIO_LOW_RUN_OFFSET : DSHOT_PIO_HIGH_RUN_OFFSET);
        const double cycles = runs[i] * DSHOT_PIO_GCR_BIT_CYCLES * (1.0 + clockError);
        const long checks = lround((cycles - offset) / DSHOT_PIO_LOOP_CYCLES);
        const bool last = (i + 1 == runs.size());
        if ((last && lastRunTimesOut) || checks > DSHOT_PIO_RUN_COUNT_START) {
            break;
        }
        fields.push_back(DSHOT_PIO_RUN_COUNT_START - checks);
    }
    while (fields.size() < DSHOT_PIO_REPLY_FIELDS) {
        fields.push_back(DSHOT_PIO_FIELD_TIMEOUT);
    }
    fields.resize(DSHOT_PIO_REPLY_FIELDS);

    for (int w = 0; w < DSHOT_PIO_REPLY_WORDS; w++) {
        words[w] = 0;
        for (int f = 0; f < DSHOT_PIO_FIELDS_PER_WORD; f++) {
            words[w] = (words[w] << DSHOT_PIO_FIELD_BITS) | fields[w * DSHOT_PIO_FIELDS_PER_WORD + f];
        }
    }
}

TEST(DshotPioDecodeTest, EveryValueDecodes)
{
    for (const double clockError : { -0.08, -0.03, 0.0, 0.03, 0.08 }) {
        for (uint32_t value = 0; value < 4096; value++) {
            const uint32_t bits = replyBits(value);
            std::vector<int> runs = replyRuns(bits);
            if (runs.size() % 2 != 0) {
                // The reply ends low: the ESC lets go, the rising edge closes the last
                // run, and the idle line after it is a high run of its own
                runs.push_back(3);
            }
            uint32_t words[DSHOT_PIO_REPLY_WORDS];
            recordRuns(runs, clockError, words);
            ASSERT_EQ(dshotPioDecodeReply(words), bits) << "value " << value << " clock error " << clockError;
        }
    }
}

TEST(DshotPioDecodeTest, LineStuckLowIsInvalid)
{
    uint32_t words[DSHOT_PIO_REPLY_WORDS];
    recordRuns({ 5 }, 0.0, words, false);
    EXPECT_EQ(dshotPioDecodeReply(words), (uint32_t)DSHOT_PIO_GCR_INVALID);

    // A later low run that does not end
    recordRuns({ 1, 2, 5 }, 0.0, words, false);
    EXPECT_EQ(dshotPioDecodeReply(words), (uint32_t)DSHOT_PIO_GCR_INVALID);
}

TEST(DshotPioDecodeTest, ImpossibleRunsAreInvalid)
{
    uint32_t words[DSHOT_PIO_REPLY_WORDS];

    // Four bits, longer than any GCR run, but still within the 31 checks
    const uint32_t fourBitLow = DSHOT_PIO_RUN_COUNT_START - (4 * DSHOT_PIO_GCR_BIT_CYCLES - DSHOT_PIO_FIRST_RUN_OFFSET) / DSHOT_PIO_LOOP_CYCLES + 1;
    words[0] = (fourBitLow << 25) | (DSHOT_PIO_FIELD_TIMEOUT << 20) | (DSHOT_PIO_FIELD_TIMEOUT << 15) |
               (DSHOT_PIO_FIELD_TIMEOUT << 10) | (DSHOT_PIO_FIELD_TIMEOUT << 5) | DSHOT_PIO_FIELD_TIMEOUT;
    words[1] = words[2] = words[3] = 0x3fffffff;
    EXPECT_EQ(dshotPioDecodeReply(words), (uint32_t)DSHOT_PIO_GCR_INVALID);

    // A glitch: a change at the first check, far below half a bit
    words[0] = (30u << 25) | (DSHOT_PIO_FIELD_TIMEOUT << 20) | (DSHOT_PIO_FIELD_TIMEOUT << 15) |
               (DSHOT_PIO_FIELD_TIMEOUT << 10) | (DSHOT_PIO_FIELD_TIMEOUT << 5) | DSHOT_PIO_FIELD_TIMEOUT;
    EXPECT_EQ(dshotPioDecodeReply(words), (uint32_t)DSHOT_PIO_GCR_INVALID);
}

TEST(DshotPioDecodeTest, WrongLengthIsInvalid)
{
    uint32_t words[DSHOT_PIO_REPLY_WORDS];

    // Runs closed by edges past the 21 bits: 11 runs of two are 22
    recordRuns(std::vector<int>(11, 2), 0.0, words, false);
    EXPECT_EQ(dshotPioDecodeReply(words), (uint32_t)DSHOT_PIO_GCR_INVALID);

    // Timed out high run with more than three bits left to fill: the reply broke off
    recordRuns({ 2, 1, 2, 1, 2 }, 0.0, words, false);
    EXPECT_EQ(dshotPioDecodeReply(words), (uint32_t)DSHOT_PIO_GCR_INVALID);
}
