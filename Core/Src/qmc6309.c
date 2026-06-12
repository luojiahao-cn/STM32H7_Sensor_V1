#include "qmc6309.h"

// —— 寄存器映射 ——
#define QMC_REG_CHIP_ID 0x00
#define QMC_REG_X_L 0x01
#define QMC_REG_X_H 0x02
#define QMC_REG_Y_L 0x03
#define QMC_REG_Y_H 0x04
#define QMC_REG_Z_L 0x05
#define QMC_REG_Z_H 0x06
#define QMC_REG_STATUS 0x09
#define QMC_REG_CTRL1 0x0A
#define QMC_REG_CTRL2 0x0B

// —— 位域定义 ——
#define QMC_MODE_SUSPEND 0x00
#define QMC_MODE_NORMAL 0x01
#define QMC_MODE_SINGLE 0x02
#define QMC_MODE_CONTINUOUS 0x03

#define QMC_OSR1(v) ((uint8_t)((v) & 0x03) << 3)
#define QMC_OSR2(v) ((uint8_t)((v) & 0x07) << 5)
#define QMC_ODR(code) ((uint8_t)((code) & 0x07) << 4)
#define QMC_RNG(code) ((uint8_t)((code) & 0x03) << 2)
#define QMC_SOFT_RST 0x80

extern I2C_HandleTypeDef hi2c1;
extern I2C_HandleTypeDef hi2c2;


static HAL_StatusTypeDef w8(QMC6309_t *q, uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return HAL_I2C_Master_Transmit(q->hi2c, (q->addr7 << 1), buf, 2, 10); // 减少到10ms
}

static HAL_StatusTypeDef rN(QMC6309_t *q, uint8_t reg, uint8_t *buf, uint16_t n)
{
    if (HAL_I2C_Master_Transmit(q->hi2c, (q->addr7 << 1), &reg, 1, 10) != HAL_OK)
        return HAL_ERROR;
    return HAL_I2C_Master_Receive(q->hi2c, (q->addr7 << 1), buf, n, 10); // 减少到10ms
}

static HAL_StatusTypeDef rN_fast(QMC6309_t *q, uint8_t reg, uint8_t *buf, uint16_t n)
{
    // 使用内存读取模式，一次完成地址+数据传输
    return HAL_I2C_Mem_Read(q->hi2c, (q->addr7 << 1), reg, I2C_MEMADD_SIZE_8BIT, buf, n, 10);
}

static uint8_t qmc_ctrl1_for_mode(uint8_t mode)
{
    return (uint8_t)(QMC_OSR2(0x03) | QMC_OSR1(0x00) | (mode & 0x03U));
}

HAL_StatusTypeDef QMC6309_Init(QMC6309_t *dev, I2C_HandleTypeDef *i2c, uint8_t addr)
{
    dev->hi2c = i2c;
    dev->addr7 = addr;

    // 1) 校验 Chip ID
    uint8_t id = 0;
    if (rN(dev, QMC_REG_CHIP_ID, &id, 1) != HAL_OK || id != 0x90)
        return HAL_ERROR;

    // 2) 软复位
    if (w8(dev, QMC_REG_CTRL2, QMC_SOFT_RST) != HAL_OK)
        return HAL_ERROR;
    HAL_Delay(2); // 减少延时
    if (w8(dev, QMC_REG_CTRL2, 0x00) != HAL_OK)
        return HAL_ERROR;

    // 3) 配置最高速率：ODR=200Hz，RNG=±32G
    uint8_t ctrl2 = QMC_ODR(0x04) | QMC_RNG(0x00);
    if (w8(dev, QMC_REG_CTRL2, ctrl2) != HAL_OK)
        return HAL_ERROR;

    // 4) 配置连续模式，最佳OSR设置
    uint8_t ctrl1 = qmc_ctrl1_for_mode(QMC_MODE_CONTINUOUS);
    if (w8(dev, QMC_REG_CTRL1, ctrl1) != HAL_OK)
        return HAL_ERROR;

    return HAL_OK;
}

HAL_StatusTypeDef QMC6309_SetContinuousMode(QMC6309_t *q)
{
    return w8(q, QMC_REG_CTRL1, qmc_ctrl1_for_mode(QMC_MODE_CONTINUOUS));
}

HAL_StatusTypeDef QMC6309_TriggerSingle(QMC6309_t *q)
{
    return w8(q, QMC_REG_CTRL1, qmc_ctrl1_for_mode(QMC_MODE_SINGLE));
}

HAL_StatusTypeDef QMC6309_TriggerSingleOnBus(I2C_HandleTypeDef *hi2c, uint8_t addr7)
{
    uint8_t buf[2] = {QMC_REG_CTRL1, qmc_ctrl1_for_mode(QMC_MODE_SINGLE)};
    return HAL_I2C_Master_Transmit(hi2c, (uint16_t)(addr7 << 1), buf, sizeof(buf), 10);
}

HAL_StatusTypeDef QMC6309_ReadMagData(QMC6309_t *dev, QMC6309_MagData_t *data)
{
    uint8_t raw[6];
    if (rN_fast(dev, QMC_REG_X_L, raw, 6) != HAL_OK)
        return HAL_ERROR;

    data->x = (int16_t)((raw[1] << 8) | raw[0]);
    data->y = (int16_t)((raw[3] << 8) | raw[2]);
    data->z = (int16_t)((raw[5] << 8) | raw[4]);

    return HAL_OK;
}

HAL_StatusTypeDef QMC6309_ReadStatus(QMC6309_t *q, uint8_t *status)
{
    return rN(q, QMC_REG_STATUS, status, 1);
}

uint8_t QMC6309_IsDataReady(QMC6309_t *q)
{
    uint8_t st = 0;
    if (QMC6309_ReadStatus(q, &st) != HAL_OK)
        return 0;
    return (st & 0x01) ? 1 : 0;
}


