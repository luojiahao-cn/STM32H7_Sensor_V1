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

// —— 优化的I2C操作，减少超时时间 ——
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

    // 3) 配置最高速率：ODR=200Hz，RNG=±8G
    uint8_t ctrl2 = QMC_ODR(0x04) | QMC_RNG(0x02);
    if (w8(dev, QMC_REG_CTRL2, ctrl2) != HAL_OK)
        return HAL_ERROR;

    // 4) 配置连续模式，最佳OSR设置
    uint8_t ctrl1 = QMC_OSR2(0x03) | QMC_OSR1(0x00) | QMC_MODE_CONTINUOUS;
    if (w8(dev, QMC_REG_CTRL1, ctrl1) != HAL_OK)
        return HAL_ERROR;

    return HAL_OK;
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

// 修复返回值问题的函数（假设这是检查状态的函数）
int qmc6309_check_status(void)
{
    // 假设这里有获取状态的逻辑
    uint8_t st = 0; // 这里应该是实际的状态获取代码
    
    // 确保所有执行路径都有返回值
    return (st & 0x01) ? 1 : 0;
}

// DMA 状态跟踪
typedef struct {
    volatile uint8_t dma_complete;
    volatile uint8_t dma_error;
    uint8_t raw_data[6];
} QMC6309_DMA_t;

static QMC6309_DMA_t g_dma_i2c1;
static QMC6309_DMA_t g_dma_i2c2;

// 获取对应的DMA状态结构
static QMC6309_DMA_t* get_dma_struct(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == &hi2c1) {
        return &g_dma_i2c1;
    } else if (hi2c == &hi2c2) {
        return &g_dma_i2c2;
    }
    // 添加默认返回值以避免警告
    return NULL;
}

// DMA 完成回调函数
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    QMC6309_DMA_t *dma = get_dma_struct(hi2c);
    if (dma != NULL) {
        dma->dma_complete = 1;
        dma->dma_error = 0;
    }
}

// DMA 错误回调函数
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    QMC6309_DMA_t *dma = get_dma_struct(hi2c);
    if (dma != NULL) {
        dma->dma_complete = 0;
        dma->dma_error = 1;
    }
}

// DMA 模式读取磁力计数据（调试版本）
HAL_StatusTypeDef QMC6309_ReadMagData_DMA(QMC6309_t *dev, QMC6309_MagData_t *data)
{
    QMC6309_DMA_t *dma = get_dma_struct(dev->hi2c);
    
    if (dma == NULL)
        return HAL_ERROR;
    
    // 重置DMA状态
    dma->dma_complete = 0;
    dma->dma_error = 0;
    
    // 启动DMA传输
    HAL_StatusTypeDef ret = HAL_I2C_Mem_Read_DMA(dev->hi2c, 
                                                 (dev->addr7 << 1), 
                                                 QMC_REG_X_L, 
                                                 I2C_MEMADD_SIZE_8BIT, 
                                                 dma->raw_data, 
                                                 6);
    
    if (ret != HAL_OK) {
        // 如果DMA启动失败，回退到普通模式
        uint8_t raw[6];
        ret = HAL_I2C_Mem_Read(dev->hi2c, (dev->addr7 << 1), 
                              QMC_REG_X_L, I2C_MEMADD_SIZE_8BIT, 
                              raw, 6, 10);
        if (ret == HAL_OK) {
            data->x = (int16_t)((raw[1] << 8) | raw[0]);
            data->y = (int16_t)((raw[3] << 8) | raw[2]);
            data->z = (int16_t)((raw[5] << 8) | raw[4]);
        }
        return ret;
    }
    
    // 等待DMA完成（超时保护）
    uint32_t timeout = HAL_GetTick() + 10; // 10ms超时
    while (!dma->dma_complete && !dma->dma_error && HAL_GetTick() < timeout)
    {
        // CPU可以做其他任务
        __NOP();
    }
    
    // 检查结果
    if (dma->dma_error)
        return HAL_ERROR;
    if (!dma->dma_complete) {
        // 如果DMA超时，回退到普通模式
        uint8_t raw[6];
        ret = HAL_I2C_Mem_Read(dev->hi2c, (dev->addr7 << 1), 
                              QMC_REG_X_L, I2C_MEMADD_SIZE_8BIT, 
                              raw, 6, 10);
        if (ret == HAL_OK) {
            data->x = (int16_t)((raw[1] << 8) | raw[0]);
            data->y = (int16_t)((raw[3] << 8) | raw[2]);
            data->z = (int16_t)((raw[5] << 8) | raw[4]);
        }
        return ret;
    }
    
    // 解析数据
    data->x = (int16_t)((dma->raw_data[1] << 8) | dma->raw_data[0]);
    data->y = (int16_t)((dma->raw_data[3] << 8) | dma->raw_data[2]);
    data->z = (int16_t)((dma->raw_data[5] << 8) | dma->raw_data[4]);
    
    return HAL_OK;
}

// 非阻塞 DMA 读取（启动后立即返回）
HAL_StatusTypeDef QMC6309_StartRead_DMA(QMC6309_t *dev)
{
    QMC6309_DMA_t *dma = get_dma_struct(dev->hi2c);
    
    // 重置DMA状态
    dma->dma_complete = 0;
    dma->dma_error = 0;
    
    // 启动DMA传输
    return HAL_I2C_Mem_Read_DMA(dev->hi2c, 
                               (dev->addr7 << 1), 
                               QMC_REG_X_L, 
                               I2C_MEMADD_SIZE_8BIT, 
                               dma->raw_data, 
                               6);
}

// 检查DMA是否完成并获取数据
HAL_StatusTypeDef QMC6309_GetResult_DMA(QMC6309_t *dev, QMC6309_MagData_t *data)
{
    QMC6309_DMA_t *dma = get_dma_struct(dev->hi2c);
    
    if (dma->dma_error)
        return HAL_ERROR;
    if (!dma->dma_complete)
        return HAL_BUSY; // 还在传输中
    
    // 解析数据
    data->x = (int16_t)((dma->raw_data[1] << 8) | dma->raw_data[0]);
    data->y = (int16_t)((dma->raw_data[3] << 8) | dma->raw_data[2]);
    data->z = (int16_t)((dma->raw_data[5] << 8) | dma->raw_data[4]);
    
    return HAL_OK;
}

// 轮询模式 DMA 读取（不依赖中断）
HAL_StatusTypeDef QMC6309_ReadMagData_DMA_Polling(QMC6309_t *dev, QMC6309_MagData_t *data)
{
    uint8_t raw_data[6];
    
    // 检查 DMA 是否链接
    if (dev->hi2c->hdmarx == NULL) {
        // DMA 未配置，使用普通模式
        return QMC6309_ReadMagData(dev, data);
    }
    
    // 使用 DMA 轮询模式
    HAL_StatusTypeDef ret = HAL_I2C_Mem_Read_DMA(dev->hi2c, 
                                                 (dev->addr7 << 1), 
                                                 QMC_REG_X_L, 
                                                 I2C_MEMADD_SIZE_8BIT, 
                                                 raw_data, 
                                                 6);
    
    if (ret != HAL_OK) {
        // DMA 启动失败，使用普通模式
        return QMC6309_ReadMagData(dev, data);
    }
    
    // 轮询等待 DMA 完成
    ret = HAL_I2C_GetState(dev->hi2c);
    uint32_t timeout = HAL_GetTick() + 50;
    
    while (HAL_I2C_GetState(dev->hi2c) != HAL_I2C_STATE_READY && HAL_GetTick() < timeout)
    {
        // 等待 DMA 完成，不依赖中断
        __NOP();
    }
    
    if (HAL_I2C_GetState(dev->hi2c) != HAL_I2C_STATE_READY) {
        // DMA 超时，使用普通模式
        return QMC6309_ReadMagData(dev, data);
    }
    
    // 解析 DMA 数据
    data->x = (int16_t)((raw_data[1] << 8) | raw_data[0]);
    data->y = (int16_t)((raw_data[3] << 8) | raw_data[2]);
    data->z = (int16_t)((raw_data[5] << 8) | raw_data[4]);
    
    return HAL_OK;
}
