// DSP bench: the firmware's RX front end (rx_frontend.cpp), modem and AX.25 code on the PC.
//
//   dsp_bench wav <file.wav> [--target classic|s3] [--mv N] [-v]
//   dsp_bench matrix [--target classic|s3] [--only NAME]
//
// --target classic : ESP32 with ADC_SAMPLE: 9600 Hz, analogReadMilliVolts (mV), 384-sample blocks
// --target s3      : ESP32-S3 ADC continuous: 28.8 kHz raw 12-bit, 576-sample blocks, /3 decimation
// ADC model (both): 0 dB attenuation, 0..950 mV, bias 500 mV. --mv: mV peak for a full-scale
// WAV sample (default 300).
//
// Front-end variants (rx_frontend options):
//   v18d   : v1.8d (legacy AGC, level gate, FIR without state)
//   noagc  : AGC off
//   fir    : FIR keeps its state across blocks
//   feed   : modem fed even when the level detector says "no signal"
//   fixed  : all fixes: constant gain x8 (RXFE_DEFAULT_GAIN) + fir + feed
//   --set agc: gain strategies (v1.8d AGC, none, fixed x2/x4/x8/x16) with fir + feed
//
// matrix: synthetic packets from the firmware's own modulator, each with a unique text, so every
// decoded frame is checked: expected, duplicate (same frame twice) or false (not sent).
#include <Arduino.h>
#include <cmath>
#include <complex>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <random>
#include <set>
#include <string>
#include <vector>
#include "AX25.h"
#include "modem.h"
#include "modem_harness.h"
#include "rx_frontend.h"
#include "wav_decode.h"

std::vector<float> hostResample(const std::vector<float> &in, double inRate, double outRate, double cutoffHz);

// ---------------------------------------------------------------- hardware model
struct Target
{
    const char *name;
    double rate;
    uint16_t block;
    uint8_t ratio;
    bool mvInput;
};
static const Target CLASSIC = {"classic", 9600, 384, 1, true};
static const Target S3 = {"s3", 28800, 576, 3, false};

static int caliS3(int raw) { return (int)std::lround(raw * 950.0 / 4095.0); }
static int16_t adcSample(const Target &t, double x, double mVpeak)
{
    double mV = 500.0 + x * mVpeak;
    if (mV < 0)
        mV = 0;
    if (mV > 950)
        mV = 950;
    return t.mvInput ? (int16_t)std::lround(mV) : (int16_t)std::lround(mV * 4095.0 / 950.0);
}

struct Variant
{
    const char *name;
    uint8_t agc;
    bool fir, feed;
    float gain; // RXFE_AGC_FIXED gain
};
static std::vector<Variant> VARIANTS = {
    {"v18d", RXFE_AGC_LEGACY, false, false, 0}, {"noagc", RXFE_AGC_OFF, false, false, 0},
    {"fir", RXFE_AGC_LEGACY, true, false, 0},   {"feed", RXFE_AGC_LEGACY, false, true, 0},
    {"fixed", RXFE_AGC_FIXED, true, true, RXFE_DEFAULT_GAIN}, // firmware default after these fixes
};
// --set agc: gain strategies, all with the FIR state and the modem always fed
static const std::vector<Variant> AGC_SET = {
    {"v18d", RXFE_AGC_LEGACY, false, false, 0}, {"legacy", RXFE_AGC_LEGACY, true, true, 0},
    {"off", RXFE_AGC_OFF, true, true, 0},       {"fix2", RXFE_AGC_FIXED, true, true, 2},
    {"fix4", RXFE_AGC_FIXED, true, true, 4},    {"fix8", RXFE_AGC_FIXED, true, true, 8},
    {"fix16", RXFE_AGC_FIXED, true, true, 16},
};

// ---------------------------------------------------------------- decoding
struct Result
{
    int frames = 0, expected = 0, dup = 0, falsePos = 0;
    int byDemod[4] = {0, 0, 0, 0}; // [bitmap] 1 = demod 0 only, 2 = demod 1 only, 3 = both
    long blocks = 0, dcdBlocks = 0; // blocks ending with the modem DCD on (channel busy for TX)
    std::set<std::string> ids;
};

static Result *cur;
static void sink(int16_t s, uint16_t mv)
{
    MODEM_DECODE(s, mv);
    uint8_t bm = Ax25GetReceivedFrameBitmap();
    if (bm)
    {
        cur->byDemod[bm & 3]++;
        Ax25ClearReceivedFrameBitmap();
    }
}

static void drain(Result &r, const std::set<std::string> *sent, bool verbose, double t)
{
    for (auto &p : hostReadFrames())
    {
        std::string id = hostTnc2(p);
        r.frames++;
        if (sent && !sent->count(id))
            r.falsePos++;
        else if (r.ids.count(id))
            r.dup++;
        else if (sent)
            r.expected++;
        r.ids.insert(id);
        if (verbose)
            std::printf("  %8.2f %s\n", t, id.c_str());
    }
}

// audio: samples at the target rate, x in [-1, 1] = +-mVpeak
static Result decode(const Target &t, const Variant &v, const std::vector<float> &audio, double mVpeak,
                     const std::set<std::string> *sent, bool verbose = false)
{
    Result r;
    cur = &r;
    // production pair: FX.25 RX+TX, audioLPF off -> pre-emphasis + flat demodulators
    hostModemSetup(HOST_MODEM_1200, 2, false);
    static float work[576];
    RxFrontEnd fe;
    rxFeInit(&fe, work, t.block, t.ratio, t.mvInput, false, t.mvInput ? nullptr : caliS3);
    fe.agcMode = v.agc;
    fe.firState = v.fir;
    fe.alwaysFeed = v.feed;
    fe.fixedGain = v.gain;
    if (v.agc == RXFE_AGC_FIXED)
        fe.agcGain = v.gain;
    for (size_t b = 0; b + t.block <= audio.size(); b += t.block)
    {
        for (int i = 0; i < t.block; i++)
            rxFePush(&fe, adcSample(t, audio[b + i], mVpeak));
        rxFeEndBlock(&fe, sink);
        r.blocks++;
        r.dcdBlocks += ModemDcdState() ? 1 : 0;
        drain(r, sent, verbose, b / t.rate);
    }
    drain(r, sent, verbose, audio.size() / t.rate);
    return r;
}

// ---------------------------------------------------------------- synthetic signals (38.4 kHz)
struct Gen
{
    int packets = 100;
    int txdelayMs = 250;
    double gapS = 0.5;                  // silence before each packet (closed squelch)
    bool speaker = true;                // receiver de-emphasis (one pole, 300 Hz)
    double twistDb = 0;                 // extra space/mark level, dB (after the de-emphasis)
    double noise = 0.05;                // white noise std, fraction of full scale, during packets
    double noiseGap = 0;                // noise during the gaps (open squelch)
    bool fx25 = false;
    int offset = 0;                     // extra samples of silence at the start (block position)
    std::vector<double> levels = {1.0}; // per-packet relative level (signal and noise), cycled
};

// one-pole low-pass or one-zero boost giving 'db' at 2200 Hz relative to 1200 Hz, unity at 1200 Hz
struct Tilt
{
    bool boost = false;
    double k = 0, a = 0, g = 1, y = 0, xp = 0;
    static double resp(bool boost, double p, double f)
    {
        std::complex<double> z = std::exp(std::complex<double>(0, -2 * M_PI * f / 38400.0));
        return boost ? std::abs(1.0 + p * (1.0 - z)) : std::abs((1 - p) / (1.0 - p * z));
    }
    void setup(double db)
    {
        if (std::fabs(db) < 1e-9)
            return;
        boost = db > 0;
        double want = std::pow(10, db / 20), lo = 0, hi = boost ? 50 : 0.9999;
        for (int i = 0; i < 100; i++)
        {
            double m = (lo + hi) / 2, r = resp(boost, m, 2200) / resp(boost, m, 1200);
            if ((boost && r < want) || (!boost && r > want))
                lo = m;
            else
                hi = m;
        }
        (boost ? k : a) = (lo + hi) / 2;
        g = 1.0 / resp(boost, boost ? k : a, 1200);
    }
    double run(double x)
    {
        if (k == 0 && a == 0)
            return x;
        double o = boost ? x + k * (x - xp) : (y = a * y + (1 - a) * x);
        xp = x;
        return o * g;
    }
};

static std::vector<float> generate(const Gen &g, std::set<std::string> &sent, unsigned seed)
{
    std::mt19937 rng(seed);
    std::normal_distribution<double> nd(0, 1);
    std::uniform_int_distribution<int> pad(0, 120);
    hostModemSetup(HOST_MODEM_1200, g.fx25 ? 2 : 0, false);
    Ax25TxDelay(g.txdelayMs);
    std::vector<float> out(g.offset, 0.0f);
    const double a = std::exp(-2 * M_PI * 300.0 / 38400.0);
    double de = 0;
    Tilt tilt;
    tilt.setup(g.twistDb);
    static const char *fill = "0123456789abcdefghijklmnopqrstuvwxyz0123456789abcdefghijklmnopqrstuvwxyz"
                              "0123456789abcdefghijklmnopqrstuvwxyz0123456789";
    for (int i = 0; i < g.packets; i++)
    {
        for (int k = 0; k < (int)(g.gapS * 38400); k++)
            out.push_back((float)(g.noiseGap * nd(rng)));
        char pkt[200];
        std::snprintf(pkt, sizeof(pkt), "N0CALL-9>APE32A,WIDE1-1:>bench %04d %.*s", i, pad(rng), fill);
        std::string s = pkt;
        sent.insert(s);
        double lvl = g.levels[i % g.levels.size()];
        for (uint8_t v : hostTransmit({s}))
        {
            double x = (v - 127.5) / 128.0;
            if (g.speaker)
            {
                de = a * de + (1 - a) * x;
                x = de * 4.0; // about full scale at 1200 Hz again
            }
            x = (tilt.run(x) + g.noise * nd(rng)) * lvl; // same SNR at every level
            out.push_back((float)x);
        }
    }
    for (int k = 0; k < 38400; k++)
        out.push_back((float)(g.noiseGap * nd(rng)));
    return out;
}

// ---------------------------------------------------------------- reports
static void header()
{
    std::printf("%-27s %-6s %5s %5s %4s %5s %5s  %s\n", "scenario", "var", "ok", "of", "dup", "false", "dcd%",
                "demod d0 only / d1 only / both");
}
static void row(const std::string &sc, const Variant &v, const Result &r, int of)
{
    std::printf("%-27s %-6s %5d %5d %4d %5d %5.1f  %d / %d / %d\n", sc.c_str(), v.name, r.expected, of, r.dup,
                r.falsePos, r.blocks ? 100.0 * r.dcdBlocks / r.blocks : 0.0, r.byDemod[1], r.byDemod[2], r.byDemod[3]);
    std::fflush(stdout);
}

static void runScenario(const Target &t, const std::string &name, const Gen &g, double mVpeak, const char *only)
{
    if (only && name.find(only) == std::string::npos)
        return;
    std::set<std::string> sent;
    std::vector<float> a38 = generate(g, sent, 11);
    std::vector<float> a = hostResample(a38, 38400.0, t.rate, t.rate == 9600 ? 4000.0 : 12000.0);
    for (auto &v : VARIANTS)
    {
        Result r = decode(t, v, a, mVpeak, &sent);
        row(name, v, r, (int)sent.size());
        if (getenv("BENCH_MISSING")) // which packets were lost (number = position in the sequence)
        {
            std::printf("    missing:");
            for (auto &id : sent)
                if (!r.ids.count(id))
                    std::printf(" %s", id.substr(id.find("bench ") + 6, 4).c_str());
            std::printf("\n");
        }
    }
}

static void matrix(const Target &t, const char *only)
{
    std::printf("target=%s (%g Hz, block %u, /%u)  d0 = pre-emphasis demodulator, d1 = flat\n", t.name, t.rate,
                t.block, t.ratio);
    header();
    Gen base;
    // amplitude; the ADC clips above ~450 mV peak (bias 500 mV, range 0..950 mV)
    for (double mv : {10.0, 30.0, 100.0, 300.0, 450.0, 700.0, 1000.0})
        runScenario(t, "level " + std::to_string((int)mv) + " mV", base, mv, only);
    // long silence before each packet
    {
        Gen g = base;
        g.packets = 30;
        g.gapS = 10;
        runScenario(t, "silence 10 s, 300 mV", g, 300, only);
        runScenario(t, "silence 10 s, 450 mV", g, 450, only);
    }
    // abrupt level changes, packet to packet, almost no gap
    {
        Gen g = base;
        g.gapS = 0.02;
        g.levels = {0.07, 1.0};
        runScenario(t, "levels 30/450 mV, no gap", g, 450, only);
        g.levels = {1.0, 0.2, 0.05};
        runScenario(t, "levels 450/90/22 mV", g, 450, only);
    }
    // noise (SNR)
    for (double n : {0.1, 0.2, 0.3, 0.4})
    {
        Gen g = base;
        g.noise = n;
        char nm[40];
        std::snprintf(nm, sizeof(nm), "noise %.1f, 300 mV", n);
        runScenario(t, nm, g, 300, only);
    }
    // open squelch: noise between packets too
    {
        Gen g = base;
        g.noise = 0.2;
        g.noiseGap = 0.3;
        runScenario(t, "open squelch, noise 0.3", g, 300, only);
    }
    // tone imbalance (on top of the speaker de-emphasis), and flat audio
    for (double tw : {-9.0, -6.0, -3.0, 3.0, 6.0, 9.0})
    {
        Gen g = base;
        g.noise = 0.15;
        g.twistDb = tw;
        char nm[40];
        std::snprintf(nm, sizeof(nm), "twist %+.0f dB, noise 0.15", tw);
        runScenario(t, nm, g, 300, only);
    }
    {
        Gen g = base;
        g.speaker = false;
        g.noise = 0.15;
        runScenario(t, "flat audio, noise 0.15", g, 300, only);
    }
    // block position: shift the whole signal by part of a block
    for (int off : {0, 97, 191, 283})
    {
        Gen g = base;
        g.offset = off * 4; // 38.4 kHz samples
        g.noise = 0.2;
        runScenario(t, "offset " + std::to_string(off) + ", noise 0.2", g, 300, only);
    }
    // FX.25
    {
        Gen g = base;
        g.fx25 = true;
        g.noise = 0.3;
        runScenario(t, "FX.25, noise 0.3", g, 300, only);
    }
    // false positives: 10 minutes of noise only (open squelch)
    if (!only || std::string("noise only").find(only) != std::string::npos)
    {
        std::mt19937 rng(5);
        std::normal_distribution<double> nd(0, 1);
        std::vector<float> a((size_t)(600 * t.rate));
        for (auto &x : a)
            x = (float)(0.3 * nd(rng));
        std::set<std::string> none;
        for (auto &v : VARIANTS)
            row("noise only 10 min", v, decode(t, v, a, 300, &none), 0);
        // closed squelch: ADC noise only (about 1 mV)
        for (auto &x : a)
            x = (float)(0.003 * nd(rng));
        for (auto &v : VARIANTS)
            row("silence only 10 min", v, decode(t, v, a, 300, &none), 0);
    }
}

static void wav(const Target &t, const char *path, double mVpeak, bool verbose)
{
    std::vector<float> w;
    uint32_t rate = 0;
    if (!hostReadWav(path, w, rate))
    {
        std::printf("cannot read %s\n", path);
        return;
    }
    std::vector<float> a = hostResample(w, rate, t.rate, t.rate == 9600 ? 4000.0 : 12000.0);
    std::printf("file=%s target=%s mVpeak=%.0f\n", path, t.name, mVpeak);
    std::printf("%-6s %6s %6s  %s\n", "var", "frames", "unique", "demod d0 only / d1 only / both");
    std::set<std::string> base;
    for (auto &v : VARIANTS)
    {
        Result r = decode(t, v, a, mVpeak, nullptr, verbose);
        if (base.empty())
            base = r.ids;
        int gain = 0, loss = 0;
        for (auto &id : r.ids)
            gain += !base.count(id);
        for (auto &id : base)
            loss += !r.ids.count(id);
        std::printf("%-6s %6d %6zu  %d / %d / %d   vs v18d +%d -%d\n", v.name, r.frames, r.ids.size(), r.byDemod[1],
                    r.byDemod[2], r.byDemod[3], gain, loss);
        std::fflush(stdout);
    }
}

int main(int argc, char **argv)
{
    if (argc < 2)
    {
        std::printf("usage: dsp_bench wav <file.wav> [--target classic|s3] [--mv N] [-v]\n"
                    "       dsp_bench matrix [--target classic|s3] [--only NAME]\n");
        return 2;
    }
    Target t = CLASSIC;
    double mv = 300;
    bool verbose = false;
    const char *only = nullptr, *file = nullptr;
    for (int i = 2; i < argc; i++)
    {
        if (!std::strcmp(argv[i], "--target") && i + 1 < argc)
            t = std::strcmp(argv[++i], "s3") ? CLASSIC : S3;
        else if (!std::strcmp(argv[i], "--mv") && i + 1 < argc)
            mv = std::atof(argv[++i]);
        else if (!std::strcmp(argv[i], "--only") && i + 1 < argc)
            only = argv[++i];
        else if (!std::strcmp(argv[i], "--set") && i + 1 < argc && !std::strcmp(argv[++i], "agc"))
            VARIANTS = AGC_SET;
        else if (!std::strcmp(argv[i], "-v"))
            verbose = true;
        else
            file = argv[i];
    }
    if (!std::strcmp(argv[1], "matrix"))
        matrix(t, only);
    else if (!std::strcmp(argv[1], "wav") && file)
        wav(t, file, mv, verbose);
    else
        return 2;
    return 0;
}
