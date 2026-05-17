#include "MAX30102.h"
#include <string.h>
#include <math.h>
#include <stdlib.h>

/* ==================== Static Helpers ==================== */

static HAL_StatusTypeDef WriteReg(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(hi2c, MAX30102_I2C_ADDR << 1, reg,
                              I2C_MEMADD_SIZE_8BIT, &val, 1, 100);
}

static HAL_StatusTypeDef ReadReg(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t *val)
{
    return HAL_I2C_Mem_Read(hi2c, MAX30102_I2C_ADDR << 1, reg,
                             I2C_MEMADD_SIZE_8BIT, val, 1, 100);
}

static HAL_StatusTypeDef ReadMulti(I2C_HandleTypeDef *hi2c, uint8_t reg,
                                    uint8_t *buf, uint8_t len)
{
    return HAL_I2C_Mem_Read(hi2c, MAX30102_I2C_ADDR << 1, reg,
                             I2C_MEMADD_SIZE_8BIT, buf, len, 100);
}

/* ==================== Public API ==================== */

HAL_StatusTypeDef MAX30102_Reset(I2C_HandleTypeDef *hi2c)
{
    return WriteReg(hi2c, MAX30102_REG_MODECONFIG, MAX30102_RESET_MASK);
}

HAL_StatusTypeDef MAX30102_Init(I2C_HandleTypeDef *hi2c)
{
    uint8_t partId;
    HAL_StatusTypeDef status;

    /* Check device presence */
    if (HAL_I2C_IsDeviceReady(hi2c, MAX30102_I2C_ADDR << 1, 3, 100) != HAL_OK)
        return HAL_ERROR;

    /* Verify Part ID (should be 0x15) */
    status = ReadReg(hi2c, MAX30102_REG_PARTID, &partId);
    if (status != HAL_OK || partId != 0x15)
        return HAL_ERROR;

    /* Reset device */
    MAX30102_Reset(hi2c);
    HAL_Delay(10);

    /* FIFO configuration: 4-sample averaging, no rollover */
    WriteReg(hi2c, MAX30102_REG_FIFOCONFIG,
             MAX30102_FIFO_AVG_4 | MAX30102_FIFO_ROLLOVER_EN);

    /* SpO2 configuration: 400Hz sample rate, 411us pulse width, 16-bit ADC */
    WriteReg(hi2c, MAX30102_REG_SPO2CONFIG,
             MAX30102_SPO2_SR_400 | MAX30102_SPO2_PW_411 | MAX30102_SPO2_ADC_16384);

    /* LED pulse amplitudes: IR ~12mA, Red ~12mA */
    WriteReg(hi2c, MAX30102_REG_LED1_PA, 0x40);  /* Red LED */
    WriteReg(hi2c, MAX30102_REG_LED2_PA, 0x40);  /* IR LED */

    /* Multi-LED mode: slot1=Red, slot2=IR (standard SpO2 mode handles this) */

    /* Enable PPG_RDY interrupt */
    WriteReg(hi2c, MAX30102_REG_INTENABLE1, MAX30102_INT_PPG_RDY);

    /* Clear FIFO pointers */
    WriteReg(hi2c, MAX30102_REG_FIFOWRPTR, 0);
    WriteReg(hi2c, MAX30102_REG_FIFORDPTR, 0);
    WriteReg(hi2c, MAX30102_REG_FIFOOVFCTR, 0);

    /* Enter SpO2 mode */
    WriteReg(hi2c, MAX30102_REG_MODECONFIG, MAX30102_MODE_SPO2);

    HAL_Delay(5);
    return HAL_OK;
}

uint8_t MAX30102_GetFIFOSampleCount(I2C_HandleTypeDef *hi2c)
{
    uint8_t wrPtr = 0, rdPtr = 0;
    ReadReg(hi2c, MAX30102_REG_FIFOWRPTR, &wrPtr);
    ReadReg(hi2c, MAX30102_REG_FIFORDPTR, &rdPtr);

    if (wrPtr >= rdPtr)
        return wrPtr - rdPtr;
    else
        return (32 + wrPtr) - rdPtr;
}

HAL_StatusTypeDef MAX30102_ReadFIFO(I2C_HandleTypeDef *hi2c,
                                     MAX30102_Sample *samples, uint8_t count)
{
    if (count == 0 || count > 32)
        return HAL_ERROR;

    uint8_t buf[192]; /* 32 samples * 6 bytes */
    uint8_t bytesToRead = count * 6;

    HAL_StatusTypeDef status = ReadMulti(hi2c, MAX30102_REG_FIFODATA, buf, bytesToRead);
    if (status != HAL_OK)
        return status;

    for (uint8_t i = 0; i < count; i++) {
        uint8_t *p = &buf[i * 6];
        /* Each channel is 18-bit, left-justified in 3 bytes */
        samples[i].ir   = ((uint32_t)p[0] << 16) | ((uint32_t)p[1] << 8) | p[2];
        samples[i].red  = ((uint32_t)p[3] << 16) | ((uint32_t)p[4] << 8) | p[5];
        /* Mask to 18 bits */
        samples[i].ir  &= 0x0003FFFF;
        samples[i].red &= 0x0003FFFF;
    }

    return HAL_OK;
}

HAL_StatusTypeDef MAX30102_ReadTemperature(I2C_HandleTypeDef *hi2c, float *temp)
{
    uint8_t tint, tfrac;

    /* Trigger temperature measurement */
    WriteReg(hi2c, MAX30102_REG_TEMPCONFIG, 0x01);
    HAL_Delay(1);

    if (ReadReg(hi2c, MAX30102_REG_TEMPINTEGER, &tint) != HAL_OK)
        return HAL_ERROR;
    if (ReadReg(hi2c, MAX30102_REG_TEMPFRAC, &tfrac) != HAL_OK)
        return HAL_ERROR;

    *temp = (float)tint + (float)tfrac * 0.0625f;
    return HAL_OK;
}

/* ==================== Signal Processing ==================== */

/* DC removal filter state */
typedef struct {
    float x_prev;
    float y_prev;
    uint8_t initialized;
} DCFilter;

static DCFilter dc_ir  = {0, 0, 0};
static DCFilter dc_red = {0, 0, 0};

/* Apply first-order high-pass filter: y = x - x_prev + alpha * y_prev */
static float dc_remove(float x, DCFilter *f)
{
    if (!f->initialized) {
        f->x_prev = x;
        f->y_prev = 0;
        f->initialized = 1;
        return 0;
    }
    float y = x - f->x_prev + 0.95f * f->y_prev;
    f->x_prev = x;
    f->y_prev = y;
    return y;
}

/* Moving average filter ring buffer
 * At 100Hz effective rate, 16 samples = 160ms window, good for cardiac signal */
#define MA_WINDOW 16
typedef struct {
    float buf[MA_WINDOW];
    uint8_t idx;
    uint8_t filled;
    float sum;
} MAFilter;

static MAFilter ma_ir  = {{0}, 0, 0, 0};
static MAFilter ma_red = {{0}, 0, 0, 0};

static float moving_avg(float x, MAFilter *f)
{
    f->sum -= f->buf[f->idx];
    f->buf[f->idx] = x;
    f->sum += x;
    f->idx = (f->idx + 1) % MA_WINDOW;
    if (f->filled < MA_WINDOW)
        f->filled++;
    return f->sum / f->filled;
}

/* Peak detection for heart rate */
#define HR_PEAK_WINDOW  100
typedef struct {
    float values[HR_PEAK_WINDOW];
    uint16_t idx;
    uint16_t count;
    uint16_t samplesSincePeak;
    float threshold;
    uint32_t lastPeakSample;
    float peakIntervals[5];
    uint8_t peakIntervalIdx;
} HRDetector;

static HRDetector hr_det = {{0}, 0, 0, 0, 0, 0, {0}, 0};
static uint32_t globalSampleCount = 0;

/* DC estimation for SpO2 */
static float dc_ir_est  = 0;
static float dc_red_est = 0;
static float ac_ir_est  = 0;
static float ac_red_est = 0;

/* Envelope detectors for AC amplitude (fast attack, slow decay) */
static float env_ir  = 0;
static float env_red = 0;

void MAX30102_ProcessData(MAX30102_Sample *raw, uint16_t bufLen,
                           MAX30102_Result *result)
{
    result->heartRate   = 0;
    result->spo2        = 0;
    result->dataReady   = 0;

    float irSignal, redSignal;
    float irFilt, redFilt;
    float irSmooth, redSmooth;

    for (uint16_t i = 0; i < bufLen; i++) {
        irSignal  = (float)raw[i].ir;
        redSignal = (float)raw[i].red;

        /* Step 1: DC removal */
        irFilt  = dc_remove(irSignal, &dc_ir);
        redFilt = dc_remove(redSignal, &dc_red);

        /* Step 2: Moving average smoothing */
        irSmooth  = moving_avg(irFilt, &ma_ir);
        redSmooth = moving_avg(redFilt, &ma_red);

        /* Step 3: Estimate DC (slow-moving average of raw signal) */
        dc_ir_est  = 0.995f * dc_ir_est  + 0.005f * irSignal;
        dc_red_est = 0.995f * dc_red_est + 0.005f * redSignal;

        /* Step 4: Estimate AC via envelope detector
         * Fast attack on rising amplitude, slow decay (time const ~200 samples) */
        float absIR  = fabsf(irSmooth);
        float absRED = fabsf(redSmooth);
        if (absIR > env_ir)  env_ir  = absIR;   else env_ir  *= 0.995f;
        if (absRED > env_red) env_red = absRED;  else env_red *= 0.995f;

        ac_ir_est  = 0.95f * ac_ir_est  + 0.05f * env_ir;
        ac_red_est = 0.95f * ac_red_est + 0.05f * env_red;

        globalSampleCount++;

        /* Step 5: Peak detection on IR for heart rate */
        hr_det.values[hr_det.idx] = irSmooth;
        hr_det.idx = (hr_det.idx + 1) % HR_PEAK_WINDOW;
        if (hr_det.count < HR_PEAK_WINDOW)
            hr_det.count++;

        hr_det.samplesSincePeak++;

        /* Adaptive threshold */
        float avgVal = 0;
        uint16_t n = hr_det.count;
        for (uint16_t j = 0; j < n; j++)
            avgVal += hr_det.values[j];
        avgVal /= n;
        hr_det.threshold = avgVal * 0.6f;

        /* Min peak spacing: 50 samples at 100Hz → max HR ~120 bpm */
        if (irSmooth > hr_det.threshold && hr_det.samplesSincePeak > 50) {
            uint32_t interval = hr_det.lastPeakSample > 0
                                ? (globalSampleCount - hr_det.lastPeakSample)
                                : 0;

            hr_det.lastPeakSample = globalSampleCount;
            hr_det.samplesSincePeak = 0;

            if (interval > 0) {
                hr_det.peakIntervals[hr_det.peakIntervalIdx] = (float)interval;
                hr_det.peakIntervalIdx = (hr_det.peakIntervalIdx + 1) % 5;

                /* Calculate average interval */
                float avgInterval = 0;
                uint8_t validIntervals = 0;
                for (uint8_t k = 0; k < 5; k++) {
                    if (hr_det.peakIntervals[k] > 0) {
                        avgInterval += hr_det.peakIntervals[k];
                        validIntervals++;
                    }
                }
                if (validIntervals >= 2 && avgInterval > 0) {
                    avgInterval /= validIntervals;
                    /* Effective sample rate = 400Hz / 4-avg = 100Hz */
                    result->heartRate = 100.0f * 60.0f / avgInterval;

                    /* Step 6: SpO2 calculation */
                    if (dc_ir_est > 1000 && dc_red_est > 1000) {
                        float ratio = (ac_red_est / dc_red_est) /
                                      (ac_ir_est / dc_ir_est);
                        /* Empirical SpO2 calibration formula */
                        result->spo2 = (int32_t)(104.0f - 17.0f * ratio);
                        if (result->spo2 < 0)  result->spo2 = 0;
                        if (result->spo2 > 100) result->spo2 = 100;
                    }

                    result->dataReady = 1;
                }
            }
        }
    }
}
