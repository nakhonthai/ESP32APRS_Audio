// DSP bench: decodes a WAV through the firmware's real modem + AX.25 code, with or without a
// copy of the firmware's RX front end (AFSK.cpp, AFSK_Poll RX branch, classic ESP32, 1200 Bd),
// and counts frames per variant and per demodulator.
//
//   dsp_bench <file.wav> [mVpeak] [-v]
//   dsp_bench --squelch <txdelay_ms> [mVpeak] [deemph] [noise] [-v]
//       100 packets from the firmware modulator, each after 0.5 s of silence (closed squelch).
//       deemph=1: one-pole 300 Hz low-pass (speaker audio, space/mark ~ -5 dB);
//       noise: white noise std as a fraction of full scale, during the packets only
//
// mVpeak: ADC input in mV for a full-scale WAV sample (default 300). The ADC model is the
// production setup: 0 dB attenuation (about 0..950 mV), bias 600 mV, 12 bits.
//
// Variants:
//   ideal      : no front end: ideal low-pass resample to 9600 Hz, x2048 (what wav_decode does)
//   fw         : copy of the firmware front end: ADC 28.8 kHz, 576-sample blocks, 125-sample
//                DC average, AGC, level gate (dcd_cnt), 8-tap FIR decimation by 3 per block
//   fw-nogate  : fw, modem fed even when the level gate is closed
//   fw-noagc   : fw, AGC gain fixed at 1
//   fw-fir     : fw, decimation FIR keeps its state across blocks
//   fw-fixed   : fw with all three changes
//
// Keep the front-end copy in sync with AFSK.cpp; it is a model for experiments, not the code
// that runs on the ESP32.
#include <Arduino.h>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <random>
#include <set>
#include <string>
#include <vector>
#include "AX25.h"
#include "modem.h"
#include "modem_harness.h"
#include "wav_decode.h"

std::vector<float> hostResample(const std::vector<float> &in, double inRate, double outRate, double cutoffHz);

struct Result
{
    std::string name;
    int frames = 0;
    std::map<int, int> byDemod; // bitmap of demodulators that decoded the frame -> count
    std::set<std::string> ids;  // "tnc2" (dedup key across variants)
};

// ---- copy of the firmware RX front end (AFSK.cpp) ----
struct FrontEnd
{
    bool gate = true, agc = true, firState = false;
    double mVpeak = 300;

    static const int SR = 28800, BLOCK = 576, RR = 3, AVGN = 125, TAPS = 8;
    uint16_t avg_buf[AVGN] = {0};
    int avg_sum = 0;
    uint8_t avg_idx = 0;
    uint16_t avg = 0;
    int offset = 0;
    uint8_t dcd_cnt = 0;
    float agc_gain = 1.0f;
    int mVrms = 0;
    float audio[BLOCK];
    float hist[TAPS] = {0}; // fw-fir: last inputs of the previous block
    const float coeffs[TAPS] = {0.003560, 0.038084, 0.161032, 0.297324, 0.297324, 0.161032, 0.038084, 0.003560};

    static uint16_t toAdc(float x, double mVpeak)
    {
        double mV = 600.0 + x * mVpeak; // bias 600 mV
        if (mV < 0)
            mV = 0;
        if (mV > 950)
            mV = 950; // 0 dB attenuation full scale
        return (uint16_t)std::lround(mV * 4095.0 / 950.0);
    }
    static int toMv(int raw) { return (int)std::lround(raw * 950.0 / 4095.0); } // adc_cali_raw_to_voltage

    void updateAgc()
    {
        float sum_sq = 0;
        for (int i = 0; i < BLOCK; i++)
            sum_sq += audio[i] * audio[i];
        float rms = sqrtf(sum_sq / BLOCK);
        float error = 0.2f / (rms + 1e-6f);
        float rate = (error < 1.0f) ? 0.001f : 0.02f;
        agc_gain = agc_gain * (1.0f - rate) + (agc_gain * error) * rate;
        agc_gain = fmaxf(fminf(agc_gain, 10.0f), 0.1f);
    }

    // resample_audio(): FIR + decimate in place; the firmware truncates at the block end
    int decimate(float *out)
    {
        int n = 0;
        if (!firState)
        {
            for (int i = 0; i < BLOCK / RR; i++)
            {
                float sum = 0;
                for (int j = 0; j < TAPS; j++)
                {
                    int index = i * RR + j;
                    if (index < BLOCK)
                        sum += audio[index] * coeffs[j];
                }
                out[n++] = sum;
            }
            return n;
        }
        // same filter and phase, but the window continues into the next block
        static float ext[TAPS + BLOCK];
        std::memcpy(ext, hist, sizeof(hist));
        std::memcpy(ext + TAPS, audio, sizeof(audio));
        // output i uses inputs i*RR .. i*RR+7 of the stream; shift by TAPS so the last outputs
        // of the previous block (which needed this block) come out now
        for (int i = 0; i < BLOCK / RR; i++)
        {
            float sum = 0;
            for (int j = 0; j < TAPS; j++)
                sum += ext[i * RR + j] * coeffs[j];
            out[n++] = sum;
        }
        std::memcpy(hist, audio + BLOCK - TAPS, sizeof(hist));
        return n;
    }

    template <typename F> void block(const uint16_t *adc, F feed)
    {
        long mVsum = 0;
        int mVsumCount = 0;
        for (int x = 0; x < BLOCK; x++)
        {
            avg_sum += adc[x] - avg_buf[avg_idx];
            avg_buf[avg_idx++] = adc[x];
            if (avg_idx >= AVGN)
                avg_idx -= AVGN;
            avg = avg_sum / AVGN;
            int adcVal = (int)adc[x] - (int)avg;
            if (x % 4 == 0)
            {
                int mV = toMv(adc[x]) - offset;
                mVsum += mV * mV;
                mVsumCount++;
            }
            audio[x] = (float)adcVal / 2048.0f * agc_gain;
        }
        if (agc)
            updateAgc();
        offset = toMv(avg);
        if (mVsumCount > 0)
        {
            mVrms = sqrtl(mVsum / mVsumCount);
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
        if (dcd_cnt > 3 || !gate)
        {
            float out[BLOCK / RR];
            int n = decimate(out);
            for (int i = 0; i < n; i++)
                feed((int16_t)(out[i] * 2048.0F), mVrms);
        }
    }
};

static void collect(Result &r, double t, bool verbose, int bitmap)
{
    for (auto &p : hostReadFrames())
    {
        r.frames++;
        r.ids.insert(hostTnc2(p));
        if (verbose)
            std::printf("  %-9s %8.2f %s\n", r.name.c_str(), t, hostTnc2(p).c_str());
    }
    (void)bitmap;
}

static Result run(const std::string &name, const std::vector<float> &wav, uint32_t rate, int kind, const FrontEnd &proto,
                  bool verbose, bool deemph = false)
{
    Result r;
    r.name = name;
    // production: FX.25 RX+TX, audioLPF off -> pre-emphasis + flat demodulators.
    // deemph: "flat audio input" pair (de-emphasis + flat); needs FX.25 off, see ModemInit()
    hostModemSetup(HOST_MODEM_1200, deemph ? 0 : 2, deemph);
    auto feed = [&](int16_t s, int mV) {
        MODEM_DECODE(s, (uint16_t)mV);
        uint8_t bm = Ax25GetReceivedFrameBitmap();
        if (bm)
        {
            r.byDemod[bm]++;
            Ax25ClearReceivedFrameBitmap();
        }
    };
    if (kind == 0)
    {
        std::vector<float> s = hostResample(wav, rate, 9600.0, 4000.0);
        for (size_t i = 0; i < s.size(); i++)
        {
            feed((int16_t)std::lround(s[i] * 2048.0f), 100);
            if ((i & 1023) == 0)
                collect(r, i / 9600.0, verbose, 0);
        }
    }
    else
    {
        FrontEnd fe = proto;
        std::vector<float> s = hostResample(wav, rate, FrontEnd::SR, 12000.0); // ADC anti-alias (radio + RC)
        std::vector<uint16_t> adc(FrontEnd::BLOCK);
        for (size_t b = 0; b + FrontEnd::BLOCK <= s.size(); b += FrontEnd::BLOCK)
        {
            for (int i = 0; i < FrontEnd::BLOCK; i++)
                adc[i] = FrontEnd::toAdc(s[b + i], fe.mVpeak);
            fe.block(adc.data(), feed);
            collect(r, b / (double)FrontEnd::SR, verbose, 0);
        }
    }
    collect(r, wav.size() / (double)rate, verbose, 0);
    return r;
}

int main(int argc, char **argv)
{
    if (argc < 2)
    {
        std::printf("usage: dsp_bench <file.wav> [mVpeak] [-v]\n");
        return 2;
    }
    double mVpeak = 300;
    bool verbose = false;
    for (int i = 2; i < argc; i++)
    {
        if (!std::strcmp(argv[i], "-v"))
            verbose = true;
        else
            mVpeak = std::atof(argv[i]);
    }
    std::vector<float> wav;
    uint32_t rate = 0;
    if (!std::strcmp(argv[1], "--squelch") && argc >= 3)
    {
        int txd = std::atoi(argv[2]);
        mVpeak = argc >= 4 && std::strcmp(argv[3], "-v") ? std::atof(argv[3]) : 300;
        bool de = argc >= 5 && std::atoi(argv[4]) == 1;
        double nstd = argc >= 6 ? std::atof(argv[5]) : 0.0;
        std::mt19937 rng(7);
        std::normal_distribution<float> nd(0.0f, 1.0f);
        hostModemSetup(HOST_MODEM_1200, 0, false);
        Ax25TxDelay(txd);
        rate = 38400;
        for (int i = 0; i < 100; i++)
        {
            wav.insert(wav.end(), rate / 2, 0.0f); // closed squelch: digital silence
            char pkt[96];
            std::snprintf(pkt, sizeof(pkt), "LU1ABC-9>APE32A,WIDE1-1:>squelch test %03d", i);
            float y = 0;
            const float a = expf(-2.0f * (float)M_PI * 300.0f / 38400.0f);
            std::vector<float> pk;
            for (uint8_t v : hostTransmit({pkt}))
            {
                float x = (v - 127.5f) / 128.0f;
                if (de)
                {
                    y = a * y + (1 - a) * x;
                    x = y * 4.0f; // back to about full scale at 1200 Hz
                }
                pk.push_back(x + (float)nstd * nd(rng));
            }
            wav.insert(wav.end(), pk.begin(), pk.end());
        }
        wav.insert(wav.end(), rate / 2, 0.0f);
    }
    else if (!hostReadWav(argv[1], wav, rate))
    {
        std::printf("cannot read %s\n", argv[1]);
        return 1;
    }
    struct V
    {
        const char *name;
        int kind;
        bool gate, agc, fir, deemph;
    } vs[] = {{"ideal", 0, 1, 1, 0, 0},    {"fw", 1, 1, 1, 0, 0},     {"fw-nogate", 1, 0, 1, 0, 0},
              {"fw-noagc", 1, 1, 0, 0, 0}, {"fw-fir", 1, 1, 1, 1, 0}, {"fw-fixed", 1, 0, 0, 1, 0},
              {"ideal-de", 0, 1, 1, 0, 1}, {"fw-de", 1, 1, 1, 0, 1},  {"fw-fixed-de", 1, 0, 0, 1, 1}};
    std::vector<Result> res;
    std::set<std::string> all;
    for (auto &v : vs)
    {
        FrontEnd fe;
        fe.gate = v.gate;
        fe.agc = v.agc;
        fe.firState = v.fir;
        fe.mVpeak = mVpeak;
        res.push_back(run(v.name, wav, rate, v.kind, fe, verbose, v.deemph));
        all.insert(res.back().ids.begin(), res.back().ids.end());
    }
    std::printf("file=%s rate=%u mVpeak=%.0f unique_frames_all_variants=%zu\n", argv[1], rate, mVpeak, all.size());
    std::printf("%-10s %6s %6s  %s\n", "variant", "frames", "unique", "demod bitmap (1=pre/de-emph only, 2=flat only, 3=both)");
    for (auto &r : res)
    {
        std::printf("%-10s %6d %6zu  ", r.name.c_str(), r.frames, r.ids.size());
        for (auto &kv : r.byDemod)
            std::printf("[%d]=%d ", kv.first, kv.second);
        // frames this variant found that the plain firmware copy did not
        if (r.name != "fw")
        {
            int gain = 0, loss = 0;
            for (auto &id : r.ids)
                gain += !res[1].ids.count(id);
            for (auto &id : res[1].ids)
                loss += !r.ids.count(id);
            std::printf(" vs fw: +%d -%d", gain, loss);
        }
        std::printf("\n");
    }
    return 0;
}
