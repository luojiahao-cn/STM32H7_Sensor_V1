#include "icm42670.h"

static inline void CS_L(icm42670_t *c) { HAL_GPIO_WritePin(c->cs_port, c->cs_pin, GPIO_PIN_RESET); }
static inline void CS_H(icm42670_t *c) { HAL_GPIO_WritePin(c->cs_port, c->cs_pin, GPIO_PIN_SET); }

static HAL_StatusTypeDef spi_rw(icm42670_t *c, uint8_t reg, uint8_t *buf, uint16_t n, uint8_t rd)
{
    uint8_t hdr = rd ? (0x80 | (reg & 0x7F)) : (reg & 0x7F); // MSB=1 读
    CS_L(c);
    HAL_StatusTypeDef st;
    if (HAL_SPI_Transmit(c->hspi, &hdr, 1, 10) != HAL_OK)
    {
        CS_H(c);
        return HAL_ERROR;
    }
    st = rd ? HAL_SPI_Receive(c->hspi, buf, n, 10)
            : HAL_SPI_Transmit(c->hspi, buf, n, 10);
    CS_H(c);
    return st;
}
static HAL_StatusTypeDef w8(icm42670_t *c, uint8_t reg, uint8_t v) { return spi_rw(c, reg, &v, 1, 0); }
static HAL_StatusTypeDef rN(icm42670_t *c, uint8_t reg, uint8_t *buf, uint16_t n) { return spi_rw(c, reg, buf, n, 1); }

HAL_StatusTypeDef ICM42670_Init(icm42670_t *icm)
{
    // ★SPI1 必须 8-bit 数据宽度、Mode 0 或 3；本芯片寄存器 DEVICE_CONFIG.bit0=0 表示支持 Mode0/3
    // 1) 软件复位（SIGNAL_PATH_RESET. SOFT_RESET_DEVICE_CONFIG=1）
    if (w8(icm, 0x02, 0x10) != HAL_OK)
        return HAL_ERROR; //
    HAL_Delay(30);

    // 2) 选择 4-wire SPI & 保持 Mode0/3 (DEVICE_CONFIG = 0x04)
    if (w8(icm, 0x01, 0x04) != HAL_OK)
        return HAL_ERROR; //

    // 3) 校验 WHO_AM_I = 0x67
    uint8_t who = 0;
    if (rN(icm, 0x75, &who, 1) != HAL_OK || who != 0x67)
        return HAL_ERROR; //

    // 4) 量程与 ODR：陀螺 ±1000 dps，ODR=200 Hz；加速度 ±4g，ODR=200 Hz
    if (w8(icm, 0x20, (1 << 5) | 0x08) != HAL_OK)
        return HAL_ERROR; //
    if (w8(icm, 0x21, (2 << 5) | 0x08) != HAL_OK)
        return HAL_ERROR; //

    // 5) 打开 6-axis 低噪声模式 (PWR_MGMT0: GYRO_MODE=11, ACCEL_MODE=11)
    if (w8(icm, 0x1F, 0x0F) != HAL_OK)
        return HAL_ERROR; //
    HAL_Delay(45);        // 陀螺上电最短时间建议                                       //
    return HAL_OK;
}

HAL_StatusTypeDef ICM42670_ReadRaw(icm42670_t *icm, icm42670_raw_t *out)
{
    // 连续读 TEMP(0x09..0x0A)+ACCEL(0x0B..0x10)+GYRO(0x11..0x16)
    uint8_t b[14];
    if (rN(icm, 0x09, b, sizeof(b)) != HAL_OK)
        return HAL_ERROR;                      //
    out->temp = (int16_t)((b[0] << 8) | b[1]); // 公式见数据手册
    out->ax = (int16_t)((b[2] << 8) | b[3]);
    out->ay = (int16_t)((b[4] << 8) | b[5]);
    out->az = (int16_t)((b[6] << 8) | b[7]);
    out->gx = (int16_t)((b[8] << 8) | b[9]);
    out->gy = (int16_t)((b[10] << 8) | b[11]);
    out->gz = (int16_t)((b[12] << 8) | b[13]);
    return HAL_OK;
}
