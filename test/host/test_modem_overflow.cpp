// Arithmetic safety of the demodulator: any int16 input, in every modem and filter setting, must run
// without signed overflow (UBSan stops the run) and without wrapping in the int16 stores.
#include <cmath>
#include <cstdint>
#include <random>
#include <vector>
#include "modem.h"
#include "modem_harness.h"
#include "test.h"

static void feedStress(HostModem m, bool flat, uint8_t fx25)
{
    hostModemSetup(m, fx25, flat);
    std::mt19937 rng(9);
    std::uniform_int_distribution<int> any(-32768, 32767);
    // full-scale square waves at many periods (pass band and edges of every filter)
    for (int period = 2; period <= 64; period++)
        for (int i = 0; i < 4000; i++)
            MODEM_DECODE((i / (period / 2 ? period / 2 : 1)) % 2 ? 32767 : -32768, 100);
    // full-scale tones at the AFSK frequencies (fs 9600; 38400 for 9600 Bd is just faster)
    for (double f : {300.0, 1200.0, 1300.0, 1600.0, 1800.0, 2100.0, 2200.0, 3000.0})
        for (int i = 0; i < 9600; i++)
            MODEM_DECODE((int16_t)std::lround(32767 * std::sin(2 * M_PI * f * i / 9600.0)), 100);
    // impulses and random full-scale samples
    for (int i = 0; i < 20000; i++)
        MODEM_DECODE(i % 37 == 0 ? 32767 : (i % 41 == 0 ? -32768 : 0), 100);
    for (int i = 0; i < 100000; i++)
        MODEM_DECODE((int16_t)any(rng), 100);
    hostReadFrames(); // drop whatever noise decoded
    CHECK(true);
}

TEST(modem_overflow_1200) { feedStress(HOST_MODEM_1200, false, 0); }          // pre-emphasis + flat
TEST(modem_overflow_1200_flat_in) { feedStress(HOST_MODEM_1200, true, 0); }   // de-emphasis + flat
TEST(modem_overflow_1200_fx25) { feedStress(HOST_MODEM_1200, true, 2); }
TEST(modem_overflow_v23) { feedStress(HOST_MODEM_V23, false, 0); }
TEST(modem_overflow_300) { feedStress(HOST_MODEM_300, false, 0); }
TEST(modem_overflow_9600) { feedStress(HOST_MODEM_9600, false, 0); }
