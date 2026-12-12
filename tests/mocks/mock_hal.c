#include "mock_hal.h"
#include "mock_periphs.h"
#include <string.h>

TIM_TypeDef mock_tim2_regs = {0};
TIM_TypeDef mock_tim3_regs = {0};
CAN_TypeDef mock_can_regs = {0};

CAN_HandleTypeDef hcan = { .Instance = &mock_can_regs };
TIM_HandleTypeDef htim2 = { .Instance = &mock_tim2_regs };
TIM_HandleTypeDef htim3 = { .Instance = &mock_tim3_regs };
ADC_HandleTypeDef hadc1 = {0};
I2C_HandleTypeDef hi2c2 = {0};
UART_HandleTypeDef huart1 = {0};

uint32_t mock_tick_ms = 0;
uint32_t mock_primask = 0;
bool mock_pwm_running[2][4] = {0};

uint32_t mock_can_tx_id = 0;
uint8_t  mock_can_tx_dlc = 0;
uint8_t  mock_can_tx_data[8] = {0};
uint32_t mock_can_tx_count = 0;

CAN_RxHeaderTypeDef mock_can_rx_hdr = {0};
uint8_t mock_can_rx_data[8] = {0};
bool mock_can_rx_pending = false;

uint8_t mock_mpu_raw[6] = {0};
bool mock_i2c_ok = true;

void Mock_Reset(void)
{
    memset(&mock_tim2_regs, 0, sizeof(mock_tim2_regs));
    memset(&mock_tim3_regs, 0, sizeof(mock_tim3_regs));
    memset(&mock_can_regs, 0, sizeof(mock_can_regs));
    memset(mock_pwm_running, 0, sizeof(mock_pwm_running));
    mock_tick_ms = 0;
    mock_primask = 0;
    mock_can_tx_id = 0;
    mock_can_tx_dlc = 0;
    memset(mock_can_tx_data, 0, sizeof(mock_can_tx_data));
    mock_can_tx_count = 0;
    memset(&mock_can_rx_hdr, 0, sizeof(mock_can_rx_hdr));
    memset(mock_can_rx_data, 0, sizeof(mock_can_rx_data));
    mock_can_rx_pending = false;
    memset(mock_mpu_raw, 0, sizeof(mock_mpu_raw));
    mock_i2c_ok = true;
}

void Mock_InjectCanRx(uint32_t std_id, const uint8_t *data, uint8_t dlc)
{
    mock_can_rx_hdr.StdId = std_id;
    mock_can_rx_hdr.IDE = CAN_ID_STD;
    mock_can_rx_hdr.DLC = dlc;
    memcpy(mock_can_rx_data, data, dlc);
    mock_can_rx_pending = true;
}

void Mock_SetAccelG(float ax_g, float ay_g, float az_g)
{
    /* Scale +/-8g -> 4096 LSB/g */
    int16_t rx = (int16_t)(ax_g * 4096.0f);
    int16_t ry = (int16_t)(ay_g * 4096.0f);
    int16_t rz = (int16_t)(az_g * 4096.0f);
    mock_mpu_raw[0] = (uint8_t)((rx >> 8) & 0xFF);
    mock_mpu_raw[1] = (uint8_t)(rx & 0xFF);
    mock_mpu_raw[2] = (uint8_t)((ry >> 8) & 0xFF);
    mock_mpu_raw[3] = (uint8_t)(ry & 0xFF);
    mock_mpu_raw[4] = (uint8_t)((rz >> 8) & 0xFF);
    mock_mpu_raw[5] = (uint8_t)(rz & 0xFF);
}

uint32_t HAL_GetTick(void) { return mock_tick_ms; }
void HAL_Delay(uint32_t Delay) { mock_tick_ms += Delay; }
HAL_StatusTypeDef HAL_Init(void) { return HAL_OK; }
HAL_StatusTypeDef HAL_RCC_OscConfig(RCC_OscInitTypeDef *s) { (void)s; return HAL_OK; }
HAL_StatusTypeDef HAL_RCC_ClockConfig(RCC_ClkInitTypeDef *s, uint32_t l) { (void)s; (void)l; return HAL_OK; }
HAL_StatusTypeDef HAL_RCCEx_PeriphCLKConfig(RCC_PeriphCLKInitTypeDef *s) { (void)s; return HAL_OK; }

static int tim_idx(TIM_HandleTypeDef *htim) { return (htim->Instance == &mock_tim2_regs) ? 0 : 1; }
static int ch_idx(uint32_t ch) { return (int)(ch / 4U); }

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t ch)
{
    mock_pwm_running[tim_idx(htim)][ch_idx(ch)] = true;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *htim, uint32_t ch)
{
    mock_pwm_running[tim_idx(htim)][ch_idx(ch)] = false;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef *hadc, uint32_t *buf, uint32_t len)
{
    (void)hadc; (void)buf; (void)len;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *h, CAN_FilterTypeDef *f) { (void)h; (void)f; return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *h, uint32_t i) { (void)h; (void)i; return HAL_OK; }
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *h) { (void)h; return 3U; }

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h, const CAN_TxHeaderTypeDef *hdr, const uint8_t data[], uint32_t *mb)
{
    (void)h;
    if (mb) *mb = 0;
    mock_can_tx_id = hdr->StdId;
    mock_can_tx_dlc = (uint8_t)hdr->DLC;
    memcpy(mock_can_tx_data, data, hdr->DLC);
    mock_can_tx_count++;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h, uint32_t fifo, CAN_RxHeaderTypeDef *hdr, uint8_t data[])
{
    (void)h; (void)fifo;
    if (!mock_can_rx_pending) return HAL_ERROR;
    *hdr = mock_can_rx_hdr;
    memcpy(data, mock_can_rx_data, hdr->DLC);
    mock_can_rx_pending = false;
    return HAL_OK;
}

uint8_t HAL_CAN_GetState(CAN_HandleTypeDef *h) { (void)h; return 2U; }

HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *hi2c, uint16_t addr, uint16_t reg, uint16_t sz, uint8_t *buf, uint16_t len, uint32_t to)
{
    (void)hi2c; (void)addr; (void)reg; (void)sz; (void)to;
    if (!mock_i2c_ok) return HAL_ERROR;
    memcpy(buf, mock_mpu_raw, len);
    return HAL_OK;
}

HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *hi2c, uint16_t addr, uint16_t reg, uint16_t sz, uint8_t *buf, uint16_t len, uint32_t to)
{
    (void)hi2c; (void)addr; (void)reg; (void)sz; (void)buf; (void)len; (void)to;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size, uint32_t Timeout)
{
    (void)huart; (void)pData; (void)Size; (void)Timeout;
    return HAL_OK;
}

void MX_GPIO_Init(void) {}
void MX_DMA_Init(void) {}
void MX_CAN_Init(void) {}
void MX_TIM2_Init(void) {}
void MX_TIM3_Init(void) {}
void MX_ADC1_Init(void) {}
void MX_I2C2_Init(void) {}
void MX_USART1_UART_Init(void) {}
