// RX front end (rx_frontend.cpp): with the v1.8d options it must feed MODEM_DECODE() exactly what the
// inline code of AFSK_Poll() fed it before the move. The reference below is that code, copied from
// AFSK.cpp v1.8d (classic ESP32 with ADC_SAMPLE, and the ADC continuous path of S3/C3/C6).
#include <cmath>
#include <cstring>
#include <random>
#include <vector>
#include "rx_frontend.h"
#include "test.h"

namespace legacy
{
// ---- copied from AFSK.cpp v1.8d ----
#define TCB_AVG_N 125
#define FILTER_TAPS 8
#define AGC_TARGET_RMS 0.2f
#define AGC_ATTACK 0.02f
#define AGC_RELEASE 0.001f
#define AGC_MAX_GAIN 10.0f
#define AGC_MIN_GAIN 0.1f
static uint16_t BLOCK_SIZE, RESAMPLE_RATIO;
static bool modem9600, adcSample;
static const float resample_coeffs[FILTER_TAPS] = {0.003560, 0.038084, 0.161032, 0.297324,
                                                   0.297324, 0.161032, 0.038084, 0.003560};
static float audio_buffer[576];
static float agc_gain;
static int offset, mVrms, mVsumCount;
static long mVsum;
static uint8_t dcd_cnt;
static struct
{
    uint16_t avg;
    int avg_sum;
    uint16_t avg_buf[TCB_AVG_N];
    uint8_t avg_idx;
    int cdt_lvl;
    uint8_t cdt;
} tcb, *tp = &tcb;
static int cali(int raw) { return (int)std::lround(raw * 950.0 / 4095.0); }

static void resample_audio(float *input_buffer)
{
    for (int i = 0; i < BLOCK_SIZE / RESAMPLE_RATIO; i++)
    {
        float sum = 0;
        for (int j = 0; j < FILTER_TAPS; j++)
        {
            int index = i * RESAMPLE_RATIO + j;
            if (index < BLOCK_SIZE)
                sum += input_buffer[index] * resample_coeffs[j];
        }
        input_buffer[i] = sum;
    }
}
static float update_agc(float *input_buffer, size_t len)
{
    float sum_sq = 0;
    for (int i = 0; i < (int)len; i++)
        sum_sq += input_buffer[i] * input_buffer[i];
    float rms = sqrtf(sum_sq / len);
    float error = AGC_TARGET_RMS / (rms + 1e-6f);
    float rate = (error < 1.0f) ? AGC_RELEASE : AGC_ATTACK;
    agc_gain = agc_gain * (1.0f - rate) + (agc_gain * error) * rate;
    agc_gain = fmaxf(fminf(agc_gain, AGC_MAX_GAIN), AGC_MIN_GAIN);
    return agc_gain;
}
static void reset(uint16_t block, uint16_t ratio, bool m9600, bool mvInput)
{
    BLOCK_SIZE = block;
    RESAMPLE_RATIO = ratio;
    modem9600 = m9600;
    adcSample = mvInput;
    std::memset(&tcb, 0, sizeof(tcb));
    std::memset(audio_buffer, 0, sizeof(audio_buffer));
    tp->avg = 2048;
    agc_gain = 1.0f;
    offset = mVrms = mVsumCount = 0;
    mVsum = 0;
    dcd_cnt = 0;
}
template <typename F> static void block(const int16_t *in, F MODEM_DECODE)
{
    int mV, adcVal;
    mVsum = 0;
    mVsumCount = 0;
    for (int x = 0; x < BLOCK_SIZE; x++)
    {
        int16_t adc = in[x];
        tp->avg_sum += adc - tp->avg_buf[tp->avg_idx];
        tp->avg_buf[tp->avg_idx++] = adc;
        if (tp->avg_idx >= TCB_AVG_N)
            tp->avg_idx -= TCB_AVG_N;
        tp->avg = tp->avg_sum / TCB_AVG_N;
        adcVal = (int)adc - (int)tp->avg;
        int m = 1;
        if ((RESAMPLE_RATIO > 1) || modem9600)
            m = 4;
        if (x % m == 0)
        {
            mV = adcSample ? adc : cali(adc);
            mV -= offset;
            mVsum += mV * mV;
            mVsumCount++;
        }
        float sample = (float)adcVal / 2048.0f * agc_gain;
        audio_buffer[x] = sample;
    }
    update_agc(audio_buffer, BLOCK_SIZE);
    offset = adcSample ? tp->avg : cali(tp->avg);
    if (mVsumCount > 0)
    {
        tp->cdt_lvl = mVrms = sqrtl(mVsum / mVsumCount);
        mVsum = 0;
        mVsumCount = 0;
        if (mVrms > 10)
        {
            if (dcd_cnt < 100)
                dcd_cnt++;
        }
        else if (mVrms < 5)
        {
            if (dcd_cnt > 0)
                dcd_cnt--;
        }
    }
    if ((dcd_cnt > 3) || modem9600)
    {
        tp->cdt = true;
        if (RESAMPLE_RATIO > 1)
            resample_audio(audio_buffer);
        int16_t sample;
        for (int i = 0; i < BLOCK_SIZE / RESAMPLE_RATIO; i++)
        {
            sample = (int16_t)(audio_buffer[i] * 2048.0F);
            MODEM_DECODE(sample, mVrms);
        }
    }
    else
        tp->cdt = false;
}
// ---- end of copy ----
} // namespace legacy

static std::vector<std::pair<int16_t, uint16_t>> gotNew;
static void sinkNew(int16_t s, uint16_t mv) { gotNew.push_back({s, mv}); }
static int cali(int raw) { return (int)std::lround(raw * 950.0 / 4095.0); }

// Input: silence, a burst of tones, loud clipped audio, noise, silence again (exercises the AGC,
// the level detector in both directions and the DC average)
static std::vector<int16_t> signal(bool mvInput, int blocks, int block)
{
    std::mt19937 rng(3);
    std::normal_distribution<double> n(0, 1);
    std::vector<int16_t> v;
    double bias = mvInput ? 500 : 2048, amp = mvInput ? 450 : 1900;
    for (int i = 0; i < blocks * block; i++)
    {
        double t = i / 9600.0, x;
        int seg = (i / block) % 40;
        if (seg < 8)
            x = n(rng) * 0.002; // closed squelch
        else if (seg < 20)
            x = 0.6 * sin(2 * M_PI * ((i / 8) % 2 ? 1200 : 2200) * t);
        else if (seg < 26)
            x = 1.8 * sin(2 * M_PI * 1200 * t); // clipped by the ADC
        else if (seg < 34)
            x = n(rng) * 0.3;
        else
            x = 0;
        double y = bias + amp * x;
        double top = mvInput ? 950 : 4095;
        v.push_back((int16_t)std::lround(y < 0 ? 0 : (y > top ? top : y)));
    }
    return v;
}

static void compare(uint16_t block, uint16_t ratio, bool m9600, bool mvInput)
{
    auto in = signal(mvInput, 200, block);
    legacy::reset(block, ratio, m9600, mvInput);
    std::vector<std::pair<int16_t, uint16_t>> gotOld;
    for (size_t b = 0; b + block <= in.size(); b += block)
        legacy::block(&in[b], [&](int16_t s, int mv) { gotOld.push_back({s, (uint16_t)mv}); });

    static float work[576];
    RxFrontEnd fe;
    rxFeInit(&fe, work, block, ratio, mvInput, m9600, mvInput ? nullptr : cali);
    gotNew.clear();
    for (size_t b = 0; b + block <= in.size(); b += block)
    {
        for (int i = 0; i < block; i++)
            rxFePush(&fe, in[b + i]);
        rxFeEndBlock(&fe, sinkNew);
        CHECK(fe.avg == legacy::tp->avg || b + block < in.size()); // final state compared below
    }
    CHECK(gotOld.size() > 1000);
    CHECK(gotOld.size() == gotNew.size());
    size_t diff = 0;
    for (size_t i = 0; i < gotOld.size() && i < gotNew.size(); i++)
        diff += gotOld[i] != gotNew[i];
    CHECK(diff == 0);
    CHECK(fe.avg == legacy::tp->avg);
    CHECK(fe.mVrms == legacy::mVrms);
    CHECK(fe.offsetMv == legacy::offset);
    CHECK(fe.cdt == (bool)legacy::tp->cdt);
}

TEST(rxfrontend_same_as_v18d_classic_esp32) { compare(384, 1, false, true); }      // 9600 Hz, mV input
TEST(rxfrontend_same_as_v18d_s3_28k8) { compare(576, 3, false, false); }           // 28.8 kHz raw, /3
TEST(rxfrontend_same_as_v18d_c3_19k2) { compare(384, 2, false, false); }           // 19.2 kHz raw, /2
TEST(rxfrontend_same_as_v18d_9600_baud) { compare(384, 1, true, false); }          // G3RUH, 38.4 kHz

// Extreme input with the legacy AGC at its maximum gain: samples must saturate at the int16 limits
// with the right sign, never wrap (float -> int16 out of range is undefined behaviour)
static int16_t exMin, exMax;
static long exWrong;
static int exSign;
static void sinkEx(int16_t s, uint16_t)
{
    if (s < exMin)
        exMin = s;
    if (s > exMax)
        exMax = s;
    if ((exSign > 0 && s < 0) || (exSign < 0 && s > 0))
        exWrong++;
}
TEST(rxfrontend_extremes_saturate)
{
    static float work[576];
    RxFrontEnd fe;
    rxFeInit(&fe, work, 576, 1, false, false, cali); // raw counts, no decimation: sign is per sample
    fe.alwaysFeed = true;
    fe.agcGain = 10.0f;
    exMin = 0, exMax = 0, exWrong = 0;
    // DC average still at 0 (start-up), full-scale raw input: 4095 * 10 / 2048 * 2048 = 40950
    exSign = 1;
    for (int i = 0; i < 576; i++)
        rxFePush(&fe, 4095);
    rxFeEndBlock(&fe, sinkEx);
    CHECK(exMax == 32767);
    CHECK(exWrong == 0);
    // big negative step against a settled DC average
    rxFeInit(&fe, work, 576, 1, false, false, cali);
    fe.alwaysFeed = true;
    for (int b = 0; b < 3; b++)
    {
        for (int i = 0; i < 576; i++)
            rxFePush(&fe, 4095);
        rxFeEndBlock(&fe, [](int16_t, uint16_t) {});
    }
    fe.agcGain = 10.0f;
    exSign = -1;
    exMin = 0;
    for (int i = 0; i < 100; i++)
        rxFePush(&fe, 0);
    fe.fill = 576; // end the block early: only the first 100 samples were pushed
    for (int i = 100; i < 576; i++)
        work[i] = work[99];
    rxFeEndBlock(&fe, sinkEx);
    CHECK(exMin == -32768);
    CHECK(exWrong == 0);
}

// Decimation FIR (S3: 28.8 kHz / 3): a steady tone (1234.5 Hz, not locked to the 20 ms block) must come out with a steady amplitude. v1.8d
// dropped taps at the end of every block, so the last outputs of each block were too small.
static std::vector<int16_t> firOut;
static void sinkFir(int16_t s, uint16_t) { firOut.push_back(s); }
static double envelopeRipple(bool firState)
{
    static float work[576];
    RxFrontEnd fe;
    rxFeInit(&fe, work, 576, 3, false, false, cali);
    fe.agcMode = RXFE_AGC_OFF;
    fe.alwaysFeed = true;
    fe.firState = firState;
    firOut.clear();
    for (int b = 0; b < 60; b++)
    {
        for (int i = 0; i < 576; i++)
        {
            long n = (long)b * 576 + i;
            rxFePush(&fe, (int16_t)std::lround(2048 + 1200 * std::sin(2 * M_PI * 1234.5 * n / 28800.0)));
        }
        rxFeEndBlock(&fe, sinkFir);
    }
    // mean power at each position within the 192-output block, over the last 40 blocks: a dropped
    // tap shows as a weak position; the tone is not locked to the block, so positions average out
    double pw[192] = {0}, mean = 0;
    for (size_t i = 20 * 192; i < firOut.size(); i++)
        pw[i % 192] += (double)firOut[i] * firOut[i];
    double mn = 1e300;
    for (double p : pw)
    {
        mean += p / 192;
        mn = std::min(mn, p);
    }
    return mn / mean; // 1.0 = every position as strong as the average
}
TEST(rxfrontend_fir_state_no_block_steps)
{
    double legacy = envelopeRipple(false), fixed = envelopeRipple(true);
    std::printf("    weakest block position / mean power: v1.8d %.3f, with FIR state %.3f\n", legacy, fixed);
    CHECK(legacy < 0.5); // the defect is visible
    CHECK(fixed > 0.9);  // every position about as strong as the others
}

// Level detector: it needs more than 10 mV RMS for 4 blocks before v1.8d fed the modem at all, so
// a quieter packet was never demodulated. With alwaysFeed the modem gets every block.
#include "modem.h"
#include "modem_harness.h"
static int weakDecoded(bool alwaysFeed, double mVpeak)
{
    hostModemSetup(HOST_MODEM_1200, 2, false);
    std::vector<uint8_t> dac = hostTransmit({"N0CALL-9>APE32A,WIDE1-1:>level detector test"});
    static float work[384];
    RxFrontEnd fe;
    rxFeInit(&fe, work, 384, 1, true, false, nullptr); // classic ESP32: 9600 Hz, mV samples
    fe.alwaysFeed = alwaysFeed;
    std::vector<int16_t> mv(9600, 500); // 1 s of closed squelch (bias only)
    for (size_t i = 0; i + 4 <= dac.size(); i += 4)
    {
        double x = ((dac[i] + dac[i + 1] + dac[i + 2] + dac[i + 3]) / 4.0 - 127.5) / 128.0;
        mv.push_back((int16_t)std::lround(500 + x * mVpeak));
    }
    mv.insert(mv.end(), 9600, 500);
    for (size_t b = 0; b + 384 <= mv.size(); b += 384)
    {
        for (int i = 0; i < 384; i++)
            rxFePush(&fe, mv[b + i]);
        rxFeEndBlock(&fe, [](int16_t s, uint16_t m) { MODEM_DECODE(s, m); });
    }
    return (int)hostReadFrames().size();
}
TEST(rxfrontend_always_feed_weak_signal)
{
    CHECK_EQ_INT(weakDecoded(false, 10), 0); // v1.8d: below the level detector, lost
    CHECK_EQ_INT(weakDecoded(true, 10), 1);
    CHECK_EQ_INT(weakDecoded(false, 300), 1); // loud: both
    CHECK_EQ_INT(weakDecoded(true, 300), 1);
}

// Constant gain: same gain on every block (no climb in silence); a loud or quiet packet after 10 s
// of silence is decoded exactly once (v1.8d: AGC at x10 when the packet starts)
#include "AX25.h"
std::vector<float> hostResample(const std::vector<float> &in, double inRate, double outRate, double cutoffHz);
static uint8_t silenceBitmap(uint8_t agcMode, double mVpeak, bool fir = true, size_t silence = 28800 * 10)
{
    hostModemSetup(HOST_MODEM_1200, 2, false);
    std::vector<uint8_t> dac = hostTransmit({"N0CALL-9>APE32A,WIDE1-1:>after a long silence"});
    static float work[576];
    RxFrontEnd fe;
    rxFeInit(&fe, work, 576, 3, false, false, cali); // S3: raw counts, 28.8 kHz
    fe.alwaysFeed = true;
    fe.firState = fir;
    fe.agcMode = agcMode;
    fe.fixedGain = RXFE_DEFAULT_GAIN;
    if (agcMode == RXFE_AGC_FIXED)
        fe.agcGain = RXFE_DEFAULT_GAIN;
    std::vector<int16_t> raw(silence, 2155); // silence at the bias (500 mV)
    std::vector<float> f;
    for (uint8_t d : dac)
        f.push_back((d - 127.5f) / 128.0f);
    for (float x : hostResample(f, 38400.0, 28800.0, 12000.0)) // 38.4 kHz DAC -> 28.8 kHz ADC
        raw.push_back((int16_t)std::lround((500 + x * mVpeak) * 4095.0 / 950.0));
    raw.insert(raw.end(), 28800, 2155);
    Ax25ClearReceivedFrameBitmap();
    uint8_t bm = 0;
    for (size_t b = 0; b + 576 <= raw.size(); b += 576)
    {
        for (int i = 0; i < 576; i++)
            rxFePush(&fe, raw[b + i]);
        rxFeEndBlock(&fe, [](int16_t s, uint16_t m) { MODEM_DECODE(s, m); });
        bm |= Ax25GetReceivedFrameBitmap();
        Ax25ClearReceivedFrameBitmap();
        if (agcMode == RXFE_AGC_FIXED)
            CHECK(fe.agcGain == RXFE_DEFAULT_GAIN);
    }
    CHECK_EQ_INT(hostReadFrames().size(), 1);
    return bm;
}
TEST(rxfrontend_fixed_gain_after_silence)
{
    // decoded once (checked inside), gain constant; which demodulator gets a single clean packet
    // first varies with tiny changes, so only "at least one" is checked
    CHECK(silenceBitmap(RXFE_AGC_FIXED, 450) != 0);
    CHECK(silenceBitmap(RXFE_AGC_FIXED, 30) != 0);
}
