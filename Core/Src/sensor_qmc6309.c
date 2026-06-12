/***************** sensor_qmc6309.c *****************/
#include "stm32h7xx_hal.h"
#include <stdio.h>
#include <string.h>
#include <stdarg.h>

#include "main.h"
#include "i2c.h"
#include "usart.h"
#include "qmc6309.h"
#include "sensor_qmc6309.h"
#include "tca9548.h"
#include "usbd_cdc_if.h"
#include "binary_writer.h"

extern void USB_Send_String(char *str);

// ========= 可配置宏 =========
#define TCA_ADDR_7B 0x70      // TCA9548A 的 7-bit 地址（固定）
#define QMC_ADDR_7B 0x7C      // QMC6309 固定 7-bit 地址
#define QMC_ADDR_8B (QMC_ADDR_7B << 1)
#define QMC_TOTAL_NUM 12      // 总共12个QMC
#define QMC_TCA_ACTIVE_MASK 0x7EU

typedef struct {
    QMC6309_t qmc;
    uint8_t inited;
    I2C_HandleTypeDef *i2c;
    uint8_t tca_ch_mask;
} QMC6309_Instance_t;

static QMC6309_Instance_t g_qmc_list[QMC_TOTAL_NUM];

// ========= 私有工具 =========
static HAL_StatusTypeDef qmc_select_bus(I2C_HandleTypeDef *hi2c, uint8_t tca_ch_mask)
{
    if (TCA9548_Select(hi2c, TCA_ADDR_7B, tca_ch_mask) != HAL_OK)
        return HAL_ERROR;
    return HAL_OK;
}

// 查找或分配一个QMC实例
static QMC6309_Instance_t* find_or_alloc_qmc(I2C_HandleTypeDef *hi2c, uint8_t tca_ch_mask)
{
    // 查找已存在实例
    for (int i = 0; i < QMC_TOTAL_NUM; i++) {
        if (g_qmc_list[i].inited &&
            g_qmc_list[i].i2c == hi2c &&
            g_qmc_list[i].tca_ch_mask == tca_ch_mask)
        {
            return &g_qmc_list[i];
        }
    }
    // 分配新实例
    for (int i = 0; i < QMC_TOTAL_NUM; i++) {
        if (!g_qmc_list[i].inited) {
            g_qmc_list[i].i2c = hi2c;
            g_qmc_list[i].tca_ch_mask = tca_ch_mask;
            return &g_qmc_list[i];
        }
    }
    return NULL; // 没有空位
}


void Sensor_QMC6309_Init(I2C_HandleTypeDef *hi2c, uint8_t tca_ch_mask)
{
    QMC6309_Instance_t *inst = find_or_alloc_qmc(hi2c, tca_ch_mask);
    if (inst == NULL)
        return;
    if (inst->inited)
        return;

    if (qmc_select_bus(hi2c, tca_ch_mask) != HAL_OK)
        return;

    if (HAL_I2C_IsDeviceReady(hi2c, QMC_ADDR_8B, 3, 100) != HAL_OK)
        return;

    if (QMC6309_Init(&inst->qmc, hi2c, QMC_ADDR_7B) == HAL_OK)
        inst->inited = 1;
}

// 批量初始化所有QMC6309（IIC1通道1~6，IIC2通道1~6）
void Sensor_QMC6309_Init_All(void)
{
    // IIC1下6个QMC（通道1~6）
    for (uint8_t ch = 1; ch < 7; ch++)
    {
        Sensor_QMC6309_Init(&hi2c1, 1 << ch);
    }
    // IIC2下6个QMC（通道1~6）
    for (uint8_t ch = 1; ch < 7; ch++)
    {
        Sensor_QMC6309_Init(&hi2c2, 1 << ch);
    }
}

uint8_t Sensor_QMC6309_GetCount(void)
{
    uint8_t count = 0;

    for (uint8_t i = 0; i < QMC_TOTAL_NUM; i++)
    {
        if (g_qmc_list[i].inited)
            count++;
    }
    return count;
}

HAL_StatusTypeDef Sensor_QMC6309_SetContinuous_All(void)
{
    HAL_StatusTypeDef status = HAL_OK;

    for (uint8_t i = 0; i < QMC_TOTAL_NUM; i++)
    {
        if (g_qmc_list[i].inited)
        {
            if (qmc_select_bus(g_qmc_list[i].i2c, g_qmc_list[i].tca_ch_mask) != HAL_OK ||
                QMC6309_SetContinuousMode(&g_qmc_list[i].qmc) != HAL_OK)
            {
                status = HAL_ERROR;
            }
        }
    }

    (void)TCA9548_Select(&hi2c1, TCA_ADDR_7B, 0U);
    (void)TCA9548_Select(&hi2c2, TCA_ADDR_7B, 0U);
    return status;
}

HAL_StatusTypeDef Sensor_QMC6309_TriggerSingle_Broadcast_All(void)
{
    HAL_StatusTypeDef status = HAL_OK;

    if (TCA9548_Select(&hi2c1, TCA_ADDR_7B, QMC_TCA_ACTIVE_MASK) != HAL_OK ||
        QMC6309_TriggerSingleOnBus(&hi2c1, QMC_ADDR_7B) != HAL_OK)
    {
        status = HAL_ERROR;
    }

    if (TCA9548_Select(&hi2c2, TCA_ADDR_7B, QMC_TCA_ACTIVE_MASK) != HAL_OK ||
        QMC6309_TriggerSingleOnBus(&hi2c2, QMC_ADDR_7B) != HAL_OK)
    {
        status = HAL_ERROR;
    }

    (void)TCA9548_Select(&hi2c1, TCA_ADDR_7B, 0U);
    (void)TCA9548_Select(&hi2c2, TCA_ADDR_7B, 0U);
    return status;
}

// 轮询读取一次（独立访问每个QMC实例）
void Sensor_QMC6309_ReadAndPrint(I2C_HandleTypeDef *hi2c, uint8_t tca_ch_mask)
{
    QMC6309_Instance_t *inst = find_or_alloc_qmc(hi2c, tca_ch_mask);
    if (inst == NULL)
        return;
    if (!inst->inited)
    {
        Sensor_QMC6309_Init(hi2c, tca_ch_mask);
        if (!inst->inited)
            return;
    }

    if (qmc_select_bus(hi2c, tca_ch_mask) != HAL_OK)
        return;

    QMC6309_MagData_t m;
    HAL_StatusTypeDef st = QMC6309_ReadMagData(&inst->qmc, &m);
    if (st == HAL_OK)
    {
        char line[96];
        int n = snprintf(line, sizeof(line), "%d,%d,%lu,%d,%d,%d\r\n",
                         (hi2c == &hi2c1 ? 1 : 2),
                         __builtin_ctz(tca_ch_mask), 
                         (unsigned long)HAL_GetTick(), m.x, m.y, m.z);
        if (n > 0)
            USB_Send_String(line);
    }
}

int Sensor_QMC6309_ReadToCSV(I2C_HandleTypeDef *hi2c, uint8_t tca_ch_mask,
                             char *out_line, size_t out_size)
{
    if (!out_line || out_size < 32)
        return 0;

    QMC6309_Instance_t *inst = find_or_alloc_qmc(hi2c, tca_ch_mask);
    if (inst == NULL)
        return 0;
    if (!inst->inited)
    {
        Sensor_QMC6309_Init(hi2c, tca_ch_mask);
        if (!inst->inited)
            return 0;
    }

    if (qmc_select_bus(hi2c, tca_ch_mask) != HAL_OK)
        return 0;

    QMC6309_MagData_t m;
    if (QMC6309_ReadMagData(&inst->qmc, &m) != HAL_OK)
        return 0;

    int n = snprintf(out_line, out_size, "%d,%d,%lu,%d,%d,%d\r\n",
                     (hi2c == &hi2c1 ? 1 : 2),
                     __builtin_ctz(tca_ch_mask),
                     (unsigned long)HAL_GetTick(), m.x, m.y, m.z);
    return (n > 0) ? n : 0;
}

int Sensor_QMC6309_ReadArray(qmc6309_sample_t *samples, uint8_t max_samples)
{
    uint8_t count = 0;

    if (samples == NULL || max_samples == 0U)
        return 0;

    for (uint8_t ch = 1; ch < 7 && count < max_samples; ch++)
    {
        I2C_HandleTypeDef *buses[2] = {&hi2c1, &hi2c2};
        for (uint8_t bi = 0; bi < 2 && count < max_samples; bi++)
        {
            uint8_t mask = (uint8_t)(1U << ch);
            QMC6309_Instance_t *inst = find_or_alloc_qmc(buses[bi], mask);
            qmc6309_sample_t *s = &samples[count];

            memset(s, 0, sizeof(*s));
            s->sensor_id = (uint8_t)(count + 1U);
            s->bus = (uint8_t)(bi + 1U);
            s->channel = ch;
            s->mask = mask;

            if (inst == NULL)
            {
                count++;
                continue;
            }
            if (!inst->inited)
            {
                Sensor_QMC6309_Init(buses[bi], mask);
            }
            if (inst->inited && qmc_select_bus(buses[bi], mask) == HAL_OK)
            {
                QMC6309_MagData_t m;
                if (QMC6309_ReadMagData(&inst->qmc, &m) == HAL_OK)
                {
                    s->x = m.x;
                    s->y = m.y;
                    s->z = m.z;
                    s->ok = 1U;
                }
            }
            count++;
        }
    }

    return count;
}

int Sensor_QMC6309_ReadArrayToBinary(uint8_t *out, size_t out_size, uint32_t *seq,
                                     uint32_t *frames, uint32_t *skipped,
                                     uint32_t *errors)
{
    qmc6309_sample_t samples[QMC_TOTAL_NUM];
    uint8_t payload[3U + QMC_TOTAL_NUM * 11U];
    size_t poff = 0;
    size_t off = 0;
    uint16_t bitmap = 0U;
    int count;

    if (out == NULL || seq == NULL)
        return 0;

    count = Sensor_QMC6309_ReadArray(samples, QMC_TOTAL_NUM);
    if (count <= 0)
    {
        if (errors != NULL)
            (*errors)++;
        (void)BinaryWriter_AppendError(out, out_size, &off, (*seq)++, HAL_GetTick(),
                                       BINARY_ERR_SOURCE_QMC, 1U, 0U);
        return (int)off;
    }

    BinaryWriter_PutU8(payload, &poff, (uint8_t)count);
    for (int i = 0; i < count; i++)
    {
        if (samples[i].ok != 0U)
            bitmap |= (uint16_t)(1U << i);
    }
    BinaryWriter_PutU16(payload, &poff, bitmap);

    for (int i = 0; i < count; i++)
    {
        BinaryWriter_PutU8(payload, &poff, samples[i].sensor_id);
        BinaryWriter_PutU8(payload, &poff, samples[i].bus);
        BinaryWriter_PutU8(payload, &poff, samples[i].mask);
        BinaryWriter_PutI16(payload, &poff, samples[i].x);
        BinaryWriter_PutI16(payload, &poff, samples[i].y);
        BinaryWriter_PutI16(payload, &poff, samples[i].z);
        BinaryWriter_PutU8(payload, &poff, samples[i].ok);
        BinaryWriter_PutU8(payload, &poff, samples[i].ok ? 0U : 1U);
    }

    if (!BinaryWriter_AppendFrame(out, out_size, &off, BINARY_FRAME_TYPE_QMC_ARRAY,
                                  (*seq)++, HAL_GetTick(), payload, (uint16_t)poff))
    {
        if (skipped != NULL)
            (*skipped)++;
        return 0;
    }
    if (frames != NULL)
        (*frames)++;
    if (errors != NULL && bitmap != ((uint16_t)((1U << count) - 1U)))
        (*errors)++;

    return (int)off;
}
