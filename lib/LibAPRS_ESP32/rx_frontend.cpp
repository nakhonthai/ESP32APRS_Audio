// RX audio front end, moved out of AFSK_Poll() (AFSK.cpp) without behaviour changes.
#include "rx_frontend.h"
#include <math.h>
#include <string.h>

#define AGC_TARGET_RMS 0.2f // Target RMS level (-10dBFS)
#define AGC_ATTACK 0.02f    // Fast attack rate
#define AGC_RELEASE 0.001f  // Slow release rate
#define AGC_MAX_GAIN 10.0f
#define AGC_MIN_GAIN 0.1f

static const float resample_coeffs[RXFE_FIR_TAPS] = {
    0.003560, 0.038084, 0.161032, 0.297324, 0.297324, 0.161032, 0.038084, 0.003560};

void rxFeInit(struct RxFrontEnd *fe, float *work, uint16_t blockSize, uint8_t resampleRatio, bool inputMv,
              bool modem9600, RxFeRawToMv rawToMv)
{
    memset(fe, 0, sizeof(*fe));
    fe->work = work;
    fe->blockSize = blockSize;
    fe->resampleRatio = resampleRatio ? resampleRatio : 1;
    fe->inputMv = inputMv;
    fe->modem9600 = modem9600;
    fe->rawToMv = rawToMv;
    fe->agcMode = RXFE_AGC_LEGACY;
    fe->avg = 2048;
    fe->agcGain = 1.0f;
}

static int toMv(const struct RxFrontEnd *fe, int raw)
{
    if (fe->inputMv || fe->rawToMv == 0)
        return raw;
    return fe->rawToMv(raw);
}

void rxFePush(struct RxFrontEnd *fe, int16_t adc)
{
    if (fe->work == 0 || fe->fill >= fe->blockSize)
        return;
    uint16_t x = fe->fill++;
    fe->avgSum += adc - fe->avgBuf[fe->avgIdx];
    fe->avgBuf[fe->avgIdx++] = adc;
    if (fe->avgIdx >= RXFE_AVG_N)
        fe->avgIdx -= RXFE_AVG_N;
    fe->avg = fe->avgSum / RXFE_AVG_N;

    int adcVal = (int)adc - (int)fe->avg;
    int m = 1;
    if ((fe->resampleRatio > 1) || fe->modem9600)
        m = 4;
    if (x % m == 0)
    {
        int mV = toMv(fe, adc) - fe->offsetMv;
        fe->mVsum += (int64_t)mV * mV;
        fe->mVsumCount++;
    }
    fe->work[x] = (float)adcVal / 2048.0f * fe->agcGain;
}

static void updateAgc(struct RxFrontEnd *fe)
{
    float sum_sq = 0;
    for (int i = 0; i < fe->blockSize; i++)
        sum_sq += fe->work[i] * fe->work[i];
    float rms = sqrtf(sum_sq / fe->blockSize);
    float error = AGC_TARGET_RMS / (rms + 1e-6f);
    float rate = (error < 1.0f) ? AGC_RELEASE : AGC_ATTACK;
    fe->agcGain = fe->agcGain * (1.0f - rate) + (fe->agcGain * error) * rate;
    fe->agcGain = fmaxf(fminf(fe->agcGain, AGC_MAX_GAIN), AGC_MIN_GAIN);
}

// Anti-alias FIR + decimation, in place.
// v1.8d: output i uses inputs i*R .. i*R+7 of this block only; the last outputs of every block lose
// taps (a level step every block). firState: output i uses inputs i*R-7 .. i*R, the ones before
// the block coming from the previous block.
static int decimate(struct RxFrontEnd *fe)
{
    const int R = fe->resampleRatio;
    const int n = fe->blockSize / R;
    if (fe->firState)
    {
        // outputs 0..3 read inputs that the in-place writes reach first: keep a copy of them
        float head[12];
        int nh = fe->blockSize < 12 ? fe->blockSize : 12;
        for (int k = 0; k < nh; k++)
            head[k] = fe->work[k];
        float next[RXFE_FIR_TAPS]; // last inputs of this block, for the next one
        for (int j = 0; j < RXFE_FIR_TAPS; j++)
            next[j] = fe->work[fe->blockSize - RXFE_FIR_TAPS + j];
        for (int i = 0; i < n; i++)
        {
            float sum = 0;
            for (int j = 0; j < RXFE_FIR_TAPS; j++)
            {
                int k = i * R - j; // input index in this block (negative: previous block)
                float v = (k < 0) ? fe->firHist[RXFE_FIR_TAPS + k] : (k < nh ? head[k] : fe->work[k]);
                sum += v * resample_coeffs[j];
            }
            fe->work[i] = sum;
        }
        for (int j = 0; j < RXFE_FIR_TAPS; j++)
            fe->firHist[j] = next[j];
        return n;
    }
    for (int i = 0; i < n; i++)
    {
        float sum = 0;
        for (int j = 0; j < RXFE_FIR_TAPS; j++)
        {
            int index = i * R + j;
            if (index < fe->blockSize)
                sum += fe->work[index] * resample_coeffs[j];
        }
        fe->work[i] = sum;
    }
    return n;
}

void rxFeEndBlock(struct RxFrontEnd *fe, RxFeSink sink)
{
    fe->fill = 0;
    if (fe->work == 0)
        return;
    if (fe->agcMode == RXFE_AGC_LEGACY)
        updateAgc(fe);
    fe->offsetMv = toMv(fe, fe->avg);

    if (fe->mVsumCount > 0)
    {
        fe->mVrms = (int)sqrtl((long double)(fe->mVsum / fe->mVsumCount));
        fe->mVsum = 0;
        fe->mVsumCount = 0;
        if (fe->mVrms > 10) // >-40dBm
        {
            if (fe->dcdCnt < 100)
                fe->dcdCnt++;
        }
        else if (fe->mVrms < 5) // <-46dBm
        {
            if (fe->dcdCnt > 0)
                fe->dcdCnt--;
        }
    }

    if ((fe->dcdCnt > 3) || fe->modem9600)
        fe->cdt = true;
    else
        fe->cdt = false;
    if (fe->agcMode == RXFE_AGC_FIXED)
        fe->agcGain = fe->fixedGain > 0 ? fe->fixedGain : 1.0f; // for the next block
    else if (fe->agcMode == RXFE_AGC_OFF)
        fe->agcGain = 1.0f;

    if (fe->cdt || fe->alwaysFeed)
    {
        int n = fe->blockSize;
        if (fe->resampleRatio > 1)
            n = decimate(fe);
        for (int i = 0; i < n; i++)
        {
            // back to ADC units; float -> int16 out of range is undefined behaviour, so saturate
            float v = fe->work[i] * 2048.0F;
            int16_t sample = (v >= 32767.0f) ? 32767 : ((v <= -32768.0f) ? -32768 : (int16_t)v);
            sink(sample, (uint16_t)(fe->mVrms > 65535 ? 65535 : fe->mVrms));
        }
    }
}
