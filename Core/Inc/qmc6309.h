#ifndef __QMC6309_H
#define __QMC6309_H

#include "stm32h7xx_hal.h"
#include <stdint.h>


#define QMC6309_I2C_ADDR_7B 0x7C

typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint8_t addr7;
} QMC6309_t;

typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
} QMC6309_MagData_t;

// API
HAL_StatusTypeDef QMC6309_Init(QMC6309_t *q, I2C_HandleTypeDef *hi2c, uint8_t addr7);
HAL_StatusTypeDef QMC6309_ReadMagData(QMC6309_t *q, QMC6309_MagData_t *out);
HAL_StatusTypeDef QMC6309_ReadStatus(QMC6309_t *q, uint8_t *status);
uint8_t QMC6309_IsDataReady(QMC6309_t *q);

// DMA模式函数
HAL_StatusTypeDef QMC6309_ReadMagData_DMA(QMC6309_t *dev, QMC6309_MagData_t *data);
HAL_StatusTypeDef QMC6309_StartRead_DMA(QMC6309_t *dev);
HAL_StatusTypeDef QMC6309_GetResult_DMA(QMC6309_t *dev, QMC6309_MagData_t *data);

#endif
