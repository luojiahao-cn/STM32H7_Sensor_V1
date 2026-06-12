/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "i2c.h"
#include "spi.h"
#include "usart.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "sensor_qmc6309.h"
#include "tca9548.h"
#include "icm42670.h"
#include "binary_writer.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include "usbd_cdc_if.h"
#include "usbd_cdc.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define TCA9548_ADDR1 0x70 // I2C1上的TCA9548地址
#define TCA9548_ADDR2 0x70 // I2C2上的TCA9548地址（如不同可改）
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
uint8_t usb_rx_buffer[256];
uint8_t usb_tx_buffer[256];
volatile uint8_t usb_rx_flag = 0;
uint32_t usb_rx_length = 0;

icm42670_raw_t imu;
icm42670_t icm = {
    .hspi = &hspi1,
    .cs_port = SPI1_CS_GPIO_Port,
    .cs_pin = SPI1_CS_Pin};

static uint32_t g_binary_seq = 0U;
static uint32_t g_qmc_frames = 0U;
static uint32_t g_icm_frames = 0U;
static uint32_t g_skipped = 0U;
static uint32_t g_errors = 0U;
static uint32_t g_last_stats_ms = 0U;
static uint32_t g_led_activity_until_ms = 0U;
static uint32_t g_led_error_until_ms = 0U;
static uint32_t g_led_next_update_ms = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#ifndef SENSOR_OUTPUT_FORMAT
#define SENSOR_OUTPUT_FORMAT SENSOR_OUTPUT_FORMAT_BINARY
#endif

#define QMC_ARRAY_OUTPUT_HZ 200U
#define ICM_OUTPUT_HZ 200U
#define MAGGRAD_PROJECT_NAME "MagGrad"
#define MAGGRAD_BOARD_NAME "MagGrad_QMC_V1"
#define MAGGRAD_PROTOCOL_NAME "maggrad_binary_v1"
#define CONT_DEFAULT_HZ QMC_ARRAY_OUTPUT_HZ
#define TRIG_AUTO_DEFAULT_HZ 100U
#define TRIG_AUTO_MIN_HZ 1U
#define TRIG_AUTO_MAX_HZ 500U
#define RUNTIME_RATE_MIN_HZ 1U
#define RUNTIME_RATE_MAX_HZ 1000U
#define QMC_TRIGGER_SETTLE_MS 5U
#define LED_ACTIVE GPIO_PIN_RESET
#define LED_INACTIVE GPIO_PIN_SET
#define LED_ACTIVITY_MS 80U
#define LED_ERROR_MS 2000U
#define LED_UPDATE_MS 50U

typedef enum {
    RT_STRATEGY_IDLE = 0,
    RT_STRATEGY_CONT,
    RT_STRATEGY_TRIG,
    RT_STRATEGY_TRIG_AUTO
} runtime_strategy_t;

typedef enum {
    RT_PROFILE_AUTO = 0,
    RT_PROFILE_LOW_NOISE,
    RT_PROFILE_STABLE
} runtime_profile_t;

#define RT_SENSOR_QMC 0x01U
#define RT_SENSOR_ICM 0x02U
#define RT_SENSOR_ALL (RT_SENSOR_QMC | RT_SENSOR_ICM)

typedef struct {
    runtime_strategy_t strategy;
    uint8_t sensor_mask;
    uint32_t trigger_hz;
    uint32_t next_qmc_cycle;
    uint32_t next_icm_cycle;
    uint32_t next_trigger_cycle;
    uint8_t qmc_initialized;
    uint8_t icm_initialized;
    uint8_t manual_trigger_pending;
    uint32_t target_hz;
    uint32_t icm_hz;
    runtime_profile_t requested_profile;
    runtime_profile_t active_profile;
    char profile_status[16];
    char profile_id[40];
    char fallback_from[16];
    char warning[40];
} runtime_state_t;

static runtime_state_t g_rt = {
    .strategy = RT_STRATEGY_IDLE,
    .sensor_mask = 0U,
    .trigger_hz = TRIG_AUTO_DEFAULT_HZ,
    .target_hz = CONT_DEFAULT_HZ,
    .icm_hz = ICM_OUTPUT_HZ,
    .requested_profile = RT_PROFILE_AUTO,
    .active_profile = RT_PROFILE_LOW_NOISE,
    .profile_status = "low_noise",
    .profile_id = "qmc_odr200_osr_current",
    .fallback_from = "NONE",
    .warning = "NONE"
};

extern USBD_HandleTypeDef hUsbDeviceFS;

static int USB_CDC_IsBusy(void)
{
    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    return (hcdc != NULL && hcdc->TxState != 0U);
}

static void USB_Send_Buffer(const uint8_t *buf, uint16_t len)
{
    uint16_t sent = 0U;

    while (sent < len)
    {
        uint16_t chunk = (uint16_t)(len - sent);
        uint32_t start = HAL_GetTick();

        while (USB_CDC_IsBusy())
        {
            if ((HAL_GetTick() - start) > 100U)
            {
                g_skipped++;
                return;
            }
        }

        start = HAL_GetTick();
        while (CDC_Transmit_FS((uint8_t *)(buf + sent), chunk) == USBD_BUSY)
        {
            if ((HAL_GetTick() - start) > 100U)
            {
                g_skipped++;
                return;
            }
        }
        sent = (uint16_t)(sent + chunk);
    }
}

static int USB_Wait_TxReady(uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();

    while (USB_CDC_IsBusy())
    {
        if ((HAL_GetTick() - start) > timeout_ms)
        {
            g_skipped++;
            return 0;
        }
    }
    return 1;
}

void USB_Send_String(char *str)
{
    size_t len = strlen(str);
    if (len > UINT16_MAX)
        len = UINT16_MAX;
    USB_Send_Buffer((const uint8_t *)str, (uint16_t)len);
}

static void USB_Send_Raw(const uint8_t *buf, uint16_t len)
{
    USB_Send_Buffer(buf, len);
}

int _write(int file, char *ptr, int len)
{
    (void)file;
    if (len > 0)
    {
        int left = len;
        while (left > 0)
        {
            uint16_t chunk = (left > UINT16_MAX) ? UINT16_MAX : (uint16_t)left;
            USB_Send_Buffer((const uint8_t *)ptr, chunk);
            ptr += chunk;
            left -= chunk;
        }
    }
    return len;
}

static void Main_DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static int Main_DWT_Due(uint32_t *next_cycle, uint32_t period_cycles)
{
    uint32_t now = DWT->CYCCNT;

    if (*next_cycle == 0U)
    {
        *next_cycle = now;
    }
    if ((int32_t)(now - *next_cycle) < 0)
    {
        return 0;
    }

    *next_cycle += period_cycles;
    if ((int32_t)(now - *next_cycle) >= 0)
    {
        *next_cycle = now + period_cycles;
    }
    return 1;
}

static void Runtime_SendLine(const char *line)
{
    char out[512];
    int n = snprintf(out, sizeof(out), "%s\r\n", line);
    if (n > 0)
    {
        USB_Send_String(out);
    }
}

static void Runtime_SetLed(uint8_t red_on, uint8_t green_on, uint8_t blue_on)
{
    HAL_GPIO_WritePin(LEDR_GPIO_Port, LEDR_Pin, red_on ? LED_ACTIVE : LED_INACTIVE);
    HAL_GPIO_WritePin(LEDG_GPIO_Port, LEDG_Pin, green_on ? LED_ACTIVE : LED_INACTIVE);
    HAL_GPIO_WritePin(LEDB_GPIO_Port, LEDB_Pin, blue_on ? LED_ACTIVE : LED_INACTIVE);
}

static void Runtime_MarkActivity(void)
{
    g_led_activity_until_ms = HAL_GetTick() + LED_ACTIVITY_MS;
}

static void Runtime_MarkError(void)
{
    g_led_error_until_ms = HAL_GetTick() + LED_ERROR_MS;
}

static void Runtime_UpdateLed(void)
{
    uint32_t now = HAL_GetTick();

    if ((int32_t)(now - g_led_next_update_ms) < 0)
        return;
    g_led_next_update_ms = now + LED_UPDATE_MS;

    if ((int32_t)(now - g_led_error_until_ms) < 0)
    {
        Runtime_SetLed(((now / 100U) & 1U) == 0U, 0U, 0U);
        return;
    }

    if ((int32_t)(now - g_led_activity_until_ms) < 0)
    {
        Runtime_SetLed(0U, 1U, 0U);
        return;
    }

    switch (g_rt.strategy)
    {
    case RT_STRATEGY_IDLE:
        Runtime_SetLed(0U, 0U, ((now / 1000U) & 1U) == 0U);
        break;
    case RT_STRATEGY_CONT:
        Runtime_SetLed(0U, 1U, 0U);
        break;
    case RT_STRATEGY_TRIG:
        Runtime_SetLed(0U, 0U, 1U);
        break;
    case RT_STRATEGY_TRIG_AUTO:
        Runtime_SetLed(0U, 1U, 1U);
        break;
    default:
        Runtime_SetLed(1U, 0U, 0U);
        break;
    }
}

static const char *Runtime_StrategyName(runtime_strategy_t strategy)
{
    switch (strategy)
    {
    case RT_STRATEGY_IDLE: return "IDLE";
    case RT_STRATEGY_CONT: return "CONT";
    case RT_STRATEGY_TRIG: return "TRIG";
    case RT_STRATEGY_TRIG_AUTO: return "TRIG_AUTO";
    default: return "?";
    }
}

static const char *Runtime_SensorName(uint8_t mask)
{
    switch (mask)
    {
    case RT_SENSOR_QMC: return "QMC";
    case RT_SENSOR_ICM: return "ICM";
    case RT_SENSOR_ALL: return "ALL";
    case 0U: return "NONE";
    default: return "CUSTOM";
    }
}

static const char *Runtime_ProfileName(runtime_profile_t profile)
{
    switch (profile)
    {
    case RT_PROFILE_AUTO: return "AUTO";
    case RT_PROFILE_LOW_NOISE: return "LOW_NOISE";
    case RT_PROFILE_STABLE: return "STABLE";
    default: return "?";
    }
}

static void Runtime_Uppercase(char *s)
{
    while (*s != '\0')
    {
        if (*s >= 'a' && *s <= 'z')
            *s = (char)(*s - ('a' - 'A'));
        s++;
    }
}

static int Runtime_ParseSensors(const char *s, uint8_t *mask)
{
    if (strcmp(s, "QMC") == 0 || strcmp(s, "MAG") == 0)
        *mask = RT_SENSOR_QMC;
    else if (strcmp(s, "ICM") == 0 || strcmp(s, "IMU") == 0)
        *mask = RT_SENSOR_ICM;
    else if (strcmp(s, "QMC_ICM") == 0 || strcmp(s, "MAG_ICM") == 0 || strcmp(s, "ALL") == 0)
        *mask = RT_SENSOR_ALL;
    else
        return 0;
    return 1;
}

static int Runtime_ParseHz(const char *s, uint32_t *hz)
{
    char *end = NULL;
    unsigned long v = strtoul(s, &end, 10);

    if (s == end || end == NULL || *end != '\0' ||
        v < RUNTIME_RATE_MIN_HZ || v > RUNTIME_RATE_MAX_HZ)
    {
        return 0;
    }
    *hz = (uint32_t)v;
    return 1;
}

static int Runtime_ParseProfile(const char *s, runtime_profile_t *profile)
{
    if (strcmp(s, "AUTO") == 0)
        *profile = RT_PROFILE_AUTO;
    else if (strcmp(s, "LOW_NOISE") == 0)
        *profile = RT_PROFILE_LOW_NOISE;
    else if (strcmp(s, "STABLE") == 0)
        *profile = RT_PROFILE_STABLE;
    else
        return 0;
    return 1;
}

static void Runtime_ClearWarning(void)
{
    strncpy(g_rt.warning, "NONE", sizeof(g_rt.warning));
    strncpy(g_rt.fallback_from, "NONE", sizeof(g_rt.fallback_from));
    strncpy(g_rt.profile_status, "low_noise", sizeof(g_rt.profile_status));
}

static void Runtime_SelectProfile(uint8_t sensor_mask, uint32_t hz)
{
    (void)sensor_mask;
    g_rt.active_profile = (g_rt.requested_profile == RT_PROFILE_STABLE)
        ? RT_PROFILE_STABLE
        : RT_PROFILE_LOW_NOISE;
    if (g_rt.active_profile == RT_PROFILE_STABLE || hz > 200U)
    {
        strncpy(g_rt.profile_id, "qmc_stable_current", sizeof(g_rt.profile_id));
        strncpy(g_rt.profile_status, "unverified", sizeof(g_rt.profile_status));
        g_rt.active_profile = RT_PROFILE_STABLE;
    }
    else
    {
        strncpy(g_rt.profile_id, "qmc_odr200_osr_current", sizeof(g_rt.profile_id));
        strncpy(g_rt.profile_status, "unverified", sizeof(g_rt.profile_status));
    }
}

static int Runtime_EnsureSensors(uint8_t sensor_mask, runtime_strategy_t strategy)
{
    int ok = 1;

    if ((sensor_mask & RT_SENSOR_QMC) != 0U && g_rt.qmc_initialized == 0U)
    {
        Sensor_QMC6309_Init_All();
        if (Sensor_QMC6309_GetCount() > 0U)
            g_rt.qmc_initialized = 1U;
        else
            ok = 0;
    }

    if ((sensor_mask & RT_SENSOR_ICM) != 0U && g_rt.icm_initialized == 0U)
    {
        if (ICM42670_Init(&icm) == HAL_OK)
            g_rt.icm_initialized = 1U;
        else
            ok = 0;
    }

    if (ok != 0 && (sensor_mask & RT_SENSOR_QMC) != 0U &&
        strategy == RT_STRATEGY_CONT)
    {
        if (Sensor_QMC6309_SetContinuous_All() != HAL_OK)
            ok = 0;
    }

    return ok;
}

static void Runtime_SendStatus(void)
{
    char line[320];
    snprintf(line, sizeof(line),
             "OK STATUS strategy=%s sensors=%s mask=0x%02X target_hz=%lu actual_hz=%lu icm_hz=%lu icm_actual_hz=%lu profile=%s profile_id=%s profile_status=%s fallback_from=%s warning=%s init=QMC:%u,ICM:%u frames=QMC:%lu,ICM:%lu skipped=%lu errors=%lu",
             Runtime_StrategyName(g_rt.strategy),
             Runtime_SensorName(g_rt.sensor_mask),
             g_rt.sensor_mask,
             (unsigned long)g_rt.target_hz,
             (unsigned long)g_rt.target_hz,
             (unsigned long)g_rt.icm_hz,
             (unsigned long)g_rt.icm_hz,
             Runtime_ProfileName(g_rt.active_profile),
             g_rt.profile_id,
             g_rt.profile_status,
             g_rt.fallback_from,
             g_rt.warning,
             g_rt.qmc_initialized,
             g_rt.icm_initialized,
             (unsigned long)g_qmc_frames,
             (unsigned long)g_icm_frames,
             (unsigned long)g_skipped,
             (unsigned long)g_errors);
    Runtime_SendLine(line);
}

static void Runtime_SetIdle(void)
{
    g_rt.strategy = RT_STRATEGY_IDLE;
    g_rt.sensor_mask = 0U;
    g_rt.manual_trigger_pending = 0U;
    g_rt.next_qmc_cycle = 0U;
    g_rt.next_icm_cycle = 0U;
    g_rt.next_trigger_cycle = 0U;
}

static void Runtime_SetMode(runtime_strategy_t strategy, uint8_t sensor_mask, uint32_t hz)
{
    g_rt.strategy = strategy;
    g_rt.sensor_mask = sensor_mask;
    g_rt.trigger_hz = hz;
    g_rt.target_hz = hz;
    g_rt.manual_trigger_pending = 0U;
    g_rt.next_qmc_cycle = 0U;
    g_rt.next_icm_cycle = 0U;
    g_rt.next_trigger_cycle = 0U;
}

static void Runtime_HandleCommand(char *line)
{
    char *tok[4] = {0};
    int ntok = 0;

    Runtime_Uppercase(line);
    for (char *p = strtok(line, " \t"); p != NULL && ntok < 4; p = strtok(NULL, " \t"))
        tok[ntok++] = p;

    if (ntok == 0)
        return;
    if (strcmp(tok[0], "STATUS") == 0)
    {
        Runtime_SendStatus();
        return;
    }
    if (strcmp(tok[0], "INFO") == 0)
    {
        Runtime_SendLine("OK INFO project=" MAGGRAD_PROJECT_NAME " board=" MAGGRAD_BOARD_NAME " protocol=" MAGGRAD_PROTOCOL_NAME " sensors=QMC,ICM");
        return;
    }
    if (strcmp(tok[0], "CAPS") == 0)
    {
        Runtime_SendLine("OK CAPS profiles=AUTO,LOW_NOISE,STABLE cont_hz=1..1000 trig_auto_hz=1..500 qmc_profiles=qmc_odr200_osr_current:1..200:unverified,qmc_stable_current:201..500:unverified icm_profile=low_noise");
        return;
    }
    if (strcmp(tok[0], "PROFILE") == 0)
    {
        runtime_profile_t profile;
        if (ntok < 2 || !Runtime_ParseProfile(tok[1], &profile))
        {
            Runtime_MarkError();
            Runtime_SendLine("ERR BAD_PROFILE");
            return;
        }
        g_rt.requested_profile = profile;
        Runtime_ClearWarning();
        Runtime_SelectProfile(g_rt.sensor_mask, g_rt.target_hz);
        char out[64];
        snprintf(out, sizeof(out), "OK PROFILE %s", Runtime_ProfileName(profile));
        Runtime_SendLine(out);
        return;
    }
    if (strcmp(tok[0], "MODE") == 0)
    {
        runtime_strategy_t strategy;
        uint8_t mask;
        uint32_t hz = g_rt.trigger_hz;

        if (ntok >= 2 && strcmp(tok[1], "IDLE") == 0)
        {
            Runtime_SetIdle();
            Runtime_SendLine("OK MODE IDLE");
            return;
        }
        if (ntok < 3)
        {
            Runtime_MarkError();
            Runtime_SendLine("ERR BAD_MODE");
            return;
        }
        if (strcmp(tok[1], "CONT") == 0)
            strategy = RT_STRATEGY_CONT;
        else if (strcmp(tok[1], "TRIG") == 0)
            strategy = RT_STRATEGY_TRIG;
        else if (strcmp(tok[1], "TRIG_AUTO") == 0)
        {
            strategy = RT_STRATEGY_TRIG_AUTO;
            hz = TRIG_AUTO_DEFAULT_HZ;
        }
        else
        {
            Runtime_MarkError();
            Runtime_SendLine("ERR BAD_MODE");
            return;
        }
        if (!Runtime_ParseSensors(tok[2], &mask))
        {
            Runtime_MarkError();
            Runtime_SendLine("ERR BAD_SENSOR");
            return;
        }
        if ((strategy == RT_STRATEGY_CONT || strategy == RT_STRATEGY_TRIG_AUTO) &&
            ntok >= 4 && !Runtime_ParseHz(tok[3], &hz))
        {
            Runtime_MarkError();
            Runtime_SendLine("ERR BAD_RATE");
            return;
        }
        if (strategy == RT_STRATEGY_CONT && ntok < 4)
            hz = g_rt.target_hz;
        if (strategy == RT_STRATEGY_TRIG_AUTO && hz > TRIG_AUTO_MAX_HZ)
        {
            Runtime_MarkError();
            Runtime_SendLine("ERR BAD_RATE");
            return;
        }
        Runtime_SelectProfile(mask, hz);
        if (!Runtime_EnsureSensors(mask, strategy))
        {
            Runtime_MarkError();
            Runtime_SendLine("ERR SENSOR_INIT");
            return;
        }
        Runtime_SetMode(strategy, mask, hz);
        char out[72];
        snprintf(out, sizeof(out), "OK MODE %s %s %lu",
                 Runtime_StrategyName(strategy), Runtime_SensorName(mask), (unsigned long)hz);
        Runtime_SendLine(out);
        return;
    }
    if (strcmp(tok[0], "RATE") == 0)
    {
        uint32_t hz;
        if (ntok < 2 || !Runtime_ParseHz(tok[1], &hz) || g_rt.strategy == RT_STRATEGY_TRIG)
        {
            Runtime_MarkError();
            Runtime_SendLine("ERR BAD_RATE");
            return;
        }
        if (g_rt.strategy == RT_STRATEGY_TRIG_AUTO && hz > TRIG_AUTO_MAX_HZ)
        {
            Runtime_MarkError();
            Runtime_SendLine("ERR BAD_RATE");
            return;
        }
        g_rt.target_hz = hz;
        g_rt.trigger_hz = hz;
        g_rt.next_trigger_cycle = 0U;
        g_rt.next_qmc_cycle = 0U;
        Runtime_SelectProfile(g_rt.sensor_mask, hz);
        char out[48];
        snprintf(out, sizeof(out), "OK RATE %lu", (unsigned long)hz);
        Runtime_SendLine(out);
        return;
    }

    if (strcmp(tok[0], "ICM_RATE") == 0)
    {
        uint32_t hz;
        if (ntok < 2 || !Runtime_ParseHz(tok[1], &hz))
        {
            Runtime_MarkError();
            Runtime_SendLine("ERR BAD_RATE");
            return;
        }
        g_rt.icm_hz = hz;
        g_rt.next_icm_cycle = 0U;
        char out[56];
        snprintf(out, sizeof(out), "OK ICM_RATE %lu", (unsigned long)hz);
        Runtime_SendLine(out);
        return;
    }
    if (strcmp(tok[0], "TRIG") == 0)
    {
        if (g_rt.strategy != RT_STRATEGY_TRIG && g_rt.strategy != RT_STRATEGY_TRIG_AUTO)
        {
            Runtime_MarkError();
            Runtime_SendLine("ERR BAD_MODE");
            return;
        }
        g_rt.manual_trigger_pending = 1U;
        Runtime_SendLine("OK TRIG");
        return;
    }

    Runtime_MarkError();
    Runtime_SendLine("ERR UNKNOWN");
}

static void Runtime_ProcessCommands(void)
{
    char line[128];
    while (USB_CDC_ReadLine(line, sizeof(line)) != 0)
    {
        Runtime_HandleCommand(line);
    }
}

static void Runtime_ReadQMC(uint8_t *frame, size_t frame_size)
{
    if (!USB_Wait_TxReady(100U))
        return;
    int n = Sensor_QMC6309_ReadArrayToBinary(frame, frame_size, &g_binary_seq,
                                             &g_qmc_frames, &g_skipped, &g_errors);
    if (n > 0)
    {
        USB_Send_Raw(frame, (uint16_t)n);
        Runtime_MarkActivity();
    }
}

static void Runtime_TriggerQMCAndRead(uint8_t *frame, size_t frame_size)
{
    if ((g_rt.sensor_mask & RT_SENSOR_QMC) == 0U)
        return;
    if (!USB_Wait_TxReady(100U))
        return;
    if (Sensor_QMC6309_TriggerSingle_Broadcast_All() != HAL_OK)
    {
        g_errors++;
        Runtime_MarkError();
        return;
    }
    HAL_Delay(QMC_TRIGGER_SETTLE_MS);
    Runtime_ReadQMC(frame, frame_size);
}

static void Runtime_ReadICM(uint8_t *frame, size_t frame_size)
{
    if (!USB_Wait_TxReady(100U))
        return;
    int n = ICM42670_ReadToBinary(&icm, frame, frame_size, &g_binary_seq,
                                  &g_icm_frames, &g_skipped, &g_errors);
    if (n > 0)
    {
        USB_Send_Raw(frame, (uint16_t)n);
        Runtime_MarkActivity();
    }
}

static void Runtime_SendStatsIfDue(uint8_t *frame, size_t frame_size)
{
    uint32_t now = HAL_GetTick();
    size_t off = 0;

    if (g_rt.strategy == RT_STRATEGY_IDLE || (now - g_last_stats_ms) < 1000U)
        return;
    if (!USB_Wait_TxReady(100U))
        return;
    if (BinaryWriter_AppendStats(frame, frame_size, &off, g_binary_seq++, now,
                                 g_qmc_frames, g_icm_frames, g_skipped, g_errors))
    {
        USB_Send_Raw(frame, (uint16_t)off);
    }
    g_last_stats_ms = now;
}

/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void)
{

    /* USER CODE BEGIN 1 */

    /* USER CODE END 1 */

    /* MPU Configuration--------------------------------------------------------*/
    MPU_Config();

    /* MCU Configuration--------------------------------------------------------*/

    /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
    HAL_Init();

    /* USER CODE BEGIN Init */

    /* USER CODE END Init */

    /* Configure the system clock */
    SystemClock_Config();
    Main_DWT_Init();

    /* USER CODE BEGIN SysInit */

    /* USER CODE END SysInit */

    /* Initialize all configured peripherals */
    MX_GPIO_Init();
    MX_DMA_Init();
    MX_I2C1_Init();
    MX_I2C2_Init();
    MX_SPI1_Init();
    MX_USART1_UART_Init();
    MX_USB_DEVICE_Init();
    /* USER CODE BEGIN 2 */

    HAL_GPIO_WritePin(LEDR_GPIO_Port, LEDR_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LEDG_GPIO_Port, LEDG_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(LEDB_GPIO_Port, LEDB_Pin, GPIO_PIN_SET);

    HAL_Delay(500);
    Runtime_SetIdle();
    Runtime_SendLine("OK BOOT IDLE");

    /* USER CODE END 2 */

    /* Infinite loop */
    /* USER CODE BEGIN WHILE */

    while (1)
    {
        static uint8_t binary_frame[512];

        Runtime_ProcessCommands();

        if (g_rt.strategy != RT_STRATEGY_IDLE &&
            (g_rt.sensor_mask & RT_SENSOR_ICM) != 0U &&
            Main_DWT_Due(&g_rt.next_icm_cycle, SystemCoreClock / g_rt.icm_hz))
        {
            Runtime_ReadICM(binary_frame, sizeof(binary_frame));
        }

        if (g_rt.strategy == RT_STRATEGY_CONT)
        {
            if ((g_rt.sensor_mask & RT_SENSOR_QMC) != 0U &&
                Main_DWT_Due(&g_rt.next_qmc_cycle, SystemCoreClock / g_rt.target_hz))
            {
                Runtime_ReadQMC(binary_frame, sizeof(binary_frame));
            }
        }
        else if (g_rt.strategy == RT_STRATEGY_TRIG)
        {
            if (g_rt.manual_trigger_pending != 0U)
            {
                g_rt.manual_trigger_pending = 0U;
                Runtime_TriggerQMCAndRead(binary_frame, sizeof(binary_frame));
            }
        }
        else if (g_rt.strategy == RT_STRATEGY_TRIG_AUTO)
        {
            uint32_t period_cycles = SystemCoreClock / g_rt.trigger_hz;
            if (g_rt.manual_trigger_pending != 0U ||
                Main_DWT_Due(&g_rt.next_trigger_cycle, period_cycles))
            {
                g_rt.manual_trigger_pending = 0U;
                Runtime_TriggerQMCAndRead(binary_frame, sizeof(binary_frame));
            }
        }

        Runtime_SendStatsIfDue(binary_frame, sizeof(binary_frame));
        Runtime_UpdateLed();
    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    /* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    /** Supply configuration update enable
     */
    HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

    /** Configure the main internal regulator output voltage
     */
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

    while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY))
    {
    }

    /** Initializes the RCC Oscillators according to the specified parameters
     * in the RCC_OscInitTypeDef structure.
     */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = 5;
    RCC_OscInitStruct.PLL.PLLN = 48;
    RCC_OscInitStruct.PLL.PLLP = 2;
    RCC_OscInitStruct.PLL.PLLQ = 5;
    RCC_OscInitStruct.PLL.PLLR = 2;
    RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;
    RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
    RCC_OscInitStruct.PLL.PLLFRACN = 0;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    /** Initializes the CPU, AHB and APB buses clocks
     */
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2 | RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV4;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV4;
    RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
    {
        Error_Handler();
    }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/* MPU Configuration */

void MPU_Config(void)
{
    MPU_Region_InitTypeDef MPU_InitStruct = {0};

    /* Disables the MPU */
    HAL_MPU_Disable();

    /** Initializes and configures the Region and the memory to be protected
     */
    MPU_InitStruct.Enable = MPU_REGION_ENABLE;
    MPU_InitStruct.Number = MPU_REGION_NUMBER0;
    MPU_InitStruct.BaseAddress = 0x0;
    MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
    MPU_InitStruct.SubRegionDisable = 0x87;
    MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
    MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
    MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
    MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
    MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
    MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

    HAL_MPU_ConfigRegion(&MPU_InitStruct);
    /* Enables the MPU */
    HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void)
{
    /* USER CODE BEGIN Error_Handler_Debug */
    __disable_irq();
    // 持续亮红灯
    HAL_GPIO_WritePin(LEDR_GPIO_Port, LEDR_Pin, GPIO_PIN_RESET);
    while (1)
    {
        HAL_Delay(1000);
    }
    /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
/**
 * @brief  Reports the name of the source file and the source line number
 *         where the assert_param error has occurred.
 * @param  file: pointer to the source file name
 * @param  line: assert_param error line source number
 * @retval None
 */
void assert_failed(uint8_t *file, uint32_t line)
{
    /* USER CODE BEGIN 6 */
    /* User can add his own implementation to report the file name and line number,
       ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
    /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
