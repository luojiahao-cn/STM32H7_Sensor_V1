#pragma once
#include "qmc6309.h"
#include "tca9548.h"
#include "i2c.h"
#include <stddef.h>
#include <stdint.h>

typedef struct
{
	uint8_t sensor_id;
	uint8_t bus;
	uint8_t channel;
	uint8_t mask;
	int16_t x;
	int16_t y;
	int16_t z;
	uint8_t ok;
} qmc6309_sample_t;

// 批量初始化所有QMC6309（IIC1通道1~6，IIC2通道1~6）
void Sensor_QMC6309_Init_All(void);

// 按IIC和通道读取QMC6309数据
void Sensor_QMC6309_ReadAndPrint(I2C_HandleTypeDef *hi2c, uint8_t tca_ch_mask);

// 读取一次QMC6309并生成一行CSV（不直接发送），返回写入字节数，失败返回0
int Sensor_QMC6309_ReadToCSV(I2C_HandleTypeDef *hi2c, uint8_t tca_ch_mask,
							 char *out_line, size_t out_size);

uint8_t Sensor_QMC6309_GetCount(void);
HAL_StatusTypeDef Sensor_QMC6309_SetContinuous_All(void);
HAL_StatusTypeDef Sensor_QMC6309_TriggerSingle_Broadcast_All(void);
int Sensor_QMC6309_ReadArray(qmc6309_sample_t *samples, uint8_t max_samples);
int Sensor_QMC6309_ReadArrayToBinary(uint8_t *out, size_t out_size, uint32_t *seq,
									 uint32_t *frames, uint32_t *skipped,
									 uint32_t *errors);

// DMA模式读取并打印
void Sensor_QMC6309_ReadAndPrint_DMA(I2C_HandleTypeDef *hi2c, uint8_t tca_ch_mask);

// 流水线式DMA读取
void Sensor_QMC6309_ReadAll_Pipeline_DMA(void);
