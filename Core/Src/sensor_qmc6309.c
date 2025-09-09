/***************** sensor_qmc6309.c *****************/
#include "stm32h7xx_hal.h"
#include <stdio.h>
#include <string.h>
#include <stdarg.h>

#include "main.h"
#include "i2c.h"
#include "usart.h"
#include "qmc6309.h"
#include "tca9548.h"
#include "usbd_cdc_if.h"

extern void USB_Send_String(char *str);

// ========= 可配置宏 =========
#define TCA_ADDR_7B 0x70      // TCA9548A 的 7-bit 地址（固定）
#define QMC_ADDR_7B 0x7C      // QMC6309 固定 7-bit 地址
#define QMC_ADDR_8B (QMC_ADDR_7B << 1)
#define QMC_TOTAL_NUM 12      // 总共12个QMC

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

// ========= 对外接口 =========
// 初始化：独立管理每个QMC实例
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

// DMA模式读取并打印（修正版本）
void Sensor_QMC6309_ReadAndPrint_DMA(I2C_HandleTypeDef *hi2c, uint8_t tca_ch_mask)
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
    // 暂时使用普通模式代替DMA
    HAL_StatusTypeDef st = QMC6309_ReadMagData(&inst->qmc, &m);
    if (st == HAL_OK)
    {
        char line[96];
        int n = snprintf(line, sizeof(line), "MAG,IIC%d,CH%d,%lu,%d,%d,%d\r\n",
                         (hi2c == &hi2c1 ? 1 : 2),
                         __builtin_ctz(tca_ch_mask),
                         (unsigned long)HAL_GetTick(), m.x, m.y, m.z);
        if (n > 0)
            USB_Send_String(line);
    }
}

// 流水线式DMA读取（修正版本）
void Sensor_QMC6309_ReadAll_Pipeline_DMA(void)
{
    static uint8_t current_ch_i2c1 = 1;
    static uint8_t current_ch_i2c2 = 1;
    static uint8_t first_run = 1;
    
    // I2C1流水线
    QMC6309_Instance_t *inst1 = find_or_alloc_qmc(&hi2c1, 1 << current_ch_i2c1);
    if (inst1 && inst1->inited) {
        qmc_select_bus(&hi2c1, 1 << current_ch_i2c1);
        
        QMC6309_MagData_t data1;
        if (QMC6309_GetResult_DMA(&inst1->qmc, &data1) == HAL_OK) {
            // 打印当前通道数据
            char line[96];
            int n = snprintf(line, sizeof(line), "1,%d,%lu,%d,%d,%d\r\n",
                           current_ch_i2c1, (unsigned long)HAL_GetTick(), 
                           data1.x, data1.y, data1.z);
            if (n > 0) USB_Send_String(line);
        }
        
        // 启动下一个通道的DMA读取
        current_ch_i2c1++;
        if (current_ch_i2c1 > 6) current_ch_i2c1 = 1;
        
        QMC6309_Instance_t *next_inst1 = find_or_alloc_qmc(&hi2c1, 1 << current_ch_i2c1);
        if (next_inst1 && next_inst1->inited) {
            qmc_select_bus(&hi2c1, 1 << current_ch_i2c1);
            QMC6309_StartRead_DMA(&next_inst1->qmc);
        }
    }
    
    // I2C2流水线（类似操作）
    QMC6309_Instance_t *inst2 = find_or_alloc_qmc(&hi2c2, 1 << current_ch_i2c2);
    if (inst2 && inst2->inited) {
        qmc_select_bus(&hi2c2, 1 << current_ch_i2c2);
        
        QMC6309_MagData_t data2;
        if (QMC6309_GetResult_DMA(&inst2->qmc, &data2) == HAL_OK) {
            char line[96];
            int n = snprintf(line, sizeof(line), "2,%d,%lu,%d,%d,%d\r\n",
                           current_ch_i2c2, (unsigned long)HAL_GetTick(), 
                           data2.x, data2.y, data2.z);
            if (n > 0) USB_Send_String(line);
        }
        
        current_ch_i2c2++;
        if (current_ch_i2c2 > 6) current_ch_i2c2 = 1;
        
        QMC6309_Instance_t *next_inst2 = find_or_alloc_qmc(&hi2c2, 1 << current_ch_i2c2);
        if (next_inst2 && next_inst2->inited) {
            qmc_select_bus(&hi2c2, 1 << current_ch_i2c2);
            QMC6309_StartRead_DMA(&next_inst2->qmc);
        }
    }
}




