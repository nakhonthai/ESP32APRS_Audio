// RX audio front end: ADC samples -> samples for MODEM_DECODE().
// Portable (no ESP-IDF calls) so the host tests run the same code as the firmware.
// AFSK_Poll() pushes one block of ADC samples, then ends the block.
#pragma once
#include <stdint.h>

#define RXFE_AVG_N 125     // DC average length (samples)
#define RXFE_FIR_TAPS 8    // decimation FIR length

typedef int (*RxFeRawToMv)(int raw);                      // ADC reading -> mV (calibration)
typedef void (*RxFeSink)(int16_t sample, uint16_t mVrms); // normally MODEM_DECODE()

struct RxFrontEnd
{
    // configuration
    uint16_t blockSize;    // samples per block
    uint8_t resampleRatio; // decimation to 9600 Hz (1 = none)
    bool inputMv;          // samples are already mV (classic ESP32: analogReadMilliVolts)
    bool modem9600;        // G3RUH: level every 4th sample, modem always fed
    RxFeRawToMv rawToMv;   // used when !inputMv
    // options
    uint8_t agcMode;  // RXFE_AGC_*
    float fixedGain;  // gain for RXFE_AGC_FIXED
    bool firState;    // decimation FIR keeps its history across blocks
    bool alwaysFeed;  // feed the modem even when the level detector says "no signal"

    // state
    uint16_t avgBuf[RXFE_AVG_N];
    int avgSum;
    uint8_t avgIdx;
    uint16_t avg;      // DC average (ADC units)
    int offsetMv;      // DC average in mV, from the previous block
    int64_t mVsum;     // sum of squares for the level, this block (long is 32-bit on ESP32)
    int mVsumCount;
    int mVrms;         // level of the last block, mV RMS
    uint8_t dcdCnt;    // level detector counter
    bool cdt;          // level detector: signal present
    float agcGain;
    uint16_t fill;     // samples pushed in this block
    float *work;       // blockSize floats, owned by the caller
    float firHist[RXFE_FIR_TAPS];
};

enum
{
    RXFE_AGC_OFF = 0,    // gain 1
    RXFE_AGC_LEGACY = 1, // v1.8d AGC (gain up to 10, also climbs during silence)
    RXFE_AGC_FIXED = 2,  // constant gain (fixedGain)
};

// Front-end gain for the demodulator (dsp_bench, WA8LMF tracks 1 and 2, classic and S3, 30-300 mV):
// the modem's integer arithmetic loses resolution on small samples (classic ESP32: +-mV), so a gain
// is needed; a constant x8 decoded the most frames (9028, v1.8d AGC 9014, no gain 7893).
#define RXFE_DEFAULT_GAIN 8.0f

// Clears the state and sets the configuration; options keep the v1.8d behaviour.
// work: blockSize floats, kept by the caller while the front end is used
void rxFeInit(struct RxFrontEnd *fe, float *work, uint16_t blockSize, uint8_t resampleRatio, bool inputMv,
              bool modem9600, RxFeRawToMv rawToMv);
// One ADC sample of the current block
void rxFePush(struct RxFrontEnd *fe, int16_t adc);
// Ends the block: level, AGC, level detector, decimation, then sink() for each output sample
void rxFeEndBlock(struct RxFrontEnd *fe, RxFeSink sink);
