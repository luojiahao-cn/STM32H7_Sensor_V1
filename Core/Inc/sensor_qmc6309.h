#pragma once
#include "qmc6309.h"
#include "tca9548.h"
#include "i2c.h"

// 批量初始化所有QMC6309（IIC1通道1~6，IIC2通道1~6）
void Sensor_QMC6309_Init_All(void);

// 按IIC和通道读取QMC6309数据
void Sensor_QMC6309_ReadAndPrint(I2C_HandleTypeDef *hi2c, uint8_t tca_ch_mask);

// DMA模式读取并打印
void Sensor_QMC6309_ReadAndPrint_DMA(I2C_HandleTypeDef *hi2c, uint8_t tca_ch_mask);

// 流水线式DMA读取
void Sensor_QMC6309_ReadAll_Pipeline_DMA(void);
