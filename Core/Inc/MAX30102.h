#ifndef __MAX30102_H
#define __MAX30102_H

#include "stm32u5xx_hal.h"

/* MAX30102 I2C 7-bit address */
#define MAX30102_I2C_ADDR       0x57

/* ==================== Register Map ==================== */
#define MAX30102_REG_INTSTAT1       0x00
#define MAX30102_REG_INTSTAT2       0x01
#define MAX30102_REG_INTENABLE1     0x02
#define MAX30102_REG_INTENABLE2     0x03

#define MAX30102_REG_FIFOWRPTR      0x04
#define MAX30102_REG_FIFOOVFCTR     0x05
#define MAX30102_REG_FIFORDPTR      0x06
#define MAX30102_REG_FIFODATA       0x07

#define MAX30102_REG_FIFOCONFIG     0x08
#define MAX30102_REG_MODECONFIG     0x09
#define MAX30102_REG_SPO2CONFIG     0x0A

#define MAX30102_REG_LED1_PA        0x0C
#define MAX30102_REG_LED2_PA        0x0D
#define MAX30102_REG_LED3_PA        0x0E

#define MAX30102_REG_MULTILED1      0x11
#define MAX30102_REG_MULTILED2      0x12

#define MAX30102_REG_TEMPINTEGER    0x1F
#define MAX30102_REG_TEMPFRAC       0x20
#define MAX30102_REG_TEMPCONFIG     0x21

#define MAX30102_REG_REVISIONID     0xFE
#define MAX30102_REG_PARTID         0xFF

/* ==================== Interrupt Masks ==================== */
#define MAX30102_INT_A_FULL         (1 << 7)
#define MAX30102_INT_PPG_RDY        (1 << 6)
#define MAX30102_INT_ALC_OVF        (1 << 5)
#define MAX30102_INT_DIE_TEMP_RDY   (1 << 1)

/* ==================== Mode Config ==================== */
#define MAX30102_MODE_HR             0x02
#define MAX30102_MODE_SPO2           0x03
#define MAX30102_MODE_MULTILED       0x07
#define MAX30102_RESET_MASK          0x40

/* ==================== SpO2 Config ==================== */
#define MAX30102_SPO2_ADC_4096       0x00
#define MAX30102_SPO2_ADC_8192       0x20
#define MAX30102_SPO2_ADC_16384      0x40
#define MAX30102_SPO2_ADC_32768      0x60

#define MAX30102_SPO2_SR_50          0x00
#define MAX30102_SPO2_SR_100         0x04
#define MAX30102_SPO2_SR_200         0x08
#define MAX30102_SPO2_SR_400         0x0C
#define MAX30102_SPO2_SR_800         0x10
#define MAX30102_SPO2_SR_1000        0x14
#define MAX30102_SPO2_SR_1600        0x18
#define MAX30102_SPO2_SR_3200        0x1C

#define MAX30102_SPO2_PW_69          0x00
#define MAX30102_SPO2_PW_118         0x01
#define MAX30102_SPO2_PW_215         0x02
#define MAX30102_SPO2_PW_411         0x03

/* ==================== FIFO Config ==================== */
#define MAX30102_FIFO_AVG_1          0x00
#define MAX30102_FIFO_AVG_2          0x20
#define MAX30102_FIFO_AVG_4          0x40
#define MAX30102_FIFO_AVG_8          0x60
#define MAX30102_FIFO_AVG_16         0x80
#define MAX30102_FIFO_AVG_32         0xA0
#define MAX30102_FIFO_ROLLOVER_EN    0x10

/* ==================== Data Structures ==================== */
typedef struct {
    uint32_t ir;
    uint32_t red;
} MAX30102_Sample;

typedef struct {
    float heartRate;
    int32_t spo2;
    float temperature;
    uint8_t dataReady;
} MAX30102_Result;

/* ==================== Public Functions ==================== */
HAL_StatusTypeDef MAX30102_Init(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef MAX30102_Reset(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef MAX30102_ReadFIFO(I2C_HandleTypeDef *hi2c, MAX30102_Sample *samples, uint8_t count);
uint8_t MAX30102_GetFIFOSampleCount(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef MAX30102_ReadTemperature(I2C_HandleTypeDef *hi2c, float *temp);

void MAX30102_ProcessData(MAX30102_Sample *raw, uint16_t bufLen, MAX30102_Result *result);

#endif /* __MAX30102_H */
