#ifndef MOCK_STM32F1XX_HAL_H
#define MOCK_STM32F1XX_HAL_H

#include <stdint.h>
#include <stddef.h>

typedef enum { HAL_OK = 0x00U, HAL_ERROR = 0x01U } HAL_StatusTypeDef;
typedef enum { DISABLE = 0U, ENABLE = 1U } FunctionalState;

#define GPIO_PIN_4 ((uint16_t)0x0010U)
#define GPIO_PIN_5 ((uint16_t)0x0020U)

#define TIM_CHANNEL_1 0x0000U
#define TIM_CHANNEL_2 0x0004U
#define TIM_CHANNEL_3 0x0008U
#define TIM_CHANNEL_4 0x000CU

#define CAN_ID_STD 0U
#define CAN_RTR_DATA 0U
#define CAN_RX_FIFO0 0U
#define CAN_FILTER_ENABLE 1U
#define CAN_FILTERMODE_IDMASK 0U
#define CAN_FILTERMODE_IDLIST 1U
#define CAN_FILTERSCALE_32BIT 1U
#define CAN_IT_RX_FIFO0_MSG_PENDING 1U
#define CAN_FLAG_FOV0 1U

#define RCC_OSCILLATORTYPE_HSE 1U
#define RCC_HSE_ON 1U
#define RCC_HSE_PREDIV_DIV1 0U
#define RCC_HSI_ON 1U
#define RCC_PLL_ON 1U
#define RCC_PLLSOURCE_HSE 1U
#define RCC_PLL_MUL9 1U
#define RCC_CLOCKTYPE_HCLK 1U
#define RCC_CLOCKTYPE_SYSCLK 2U
#define RCC_CLOCKTYPE_PCLK1 4U
#define RCC_CLOCKTYPE_PCLK2 8U
#define RCC_SYSCLKSOURCE_PLLCLK 1U
#define RCC_SYSCLK_DIV1 0U
#define RCC_HCLK_DIV2 1U
#define RCC_HCLK_DIV1 0U
#define FLASH_LATENCY_2 2U
#define RCC_PERIPHCLK_ADC 1U
#define RCC_ADCPCLK2_DIV6 1U
#define HAL_MAX_DELAY 0xFFFFFFFFU

typedef struct {
    volatile uint32_t ESR;
} CAN_TypeDef;

typedef struct {
    CAN_TypeDef *Instance;
} CAN_HandleTypeDef;

typedef struct {
    uint32_t StdId;
    uint32_t ExtId;
    uint32_t IDE;
    uint32_t RTR;
    uint32_t DLC;
    FunctionalState TransmitGlobalTime;
} CAN_TxHeaderTypeDef;

typedef struct {
    uint32_t StdId;
    uint32_t ExtId;
    uint32_t IDE;
    uint32_t RTR;
    uint32_t DLC;
} CAN_RxHeaderTypeDef;

typedef struct {
    uint32_t FilterActivation;
    uint32_t FilterBank;
    uint32_t FilterFIFOAssignment;
    uint32_t FilterIdHigh;
    uint32_t FilterIdLow;
    uint32_t FilterMaskIdHigh;
    uint32_t FilterMaskIdLow;
    uint32_t FilterMode;
    uint32_t FilterScale;
    uint32_t SlaveStartFilterBank;
} CAN_FilterTypeDef;

typedef struct {
    volatile uint32_t CCR1;
    volatile uint32_t CCR2;
    volatile uint32_t CCR3;
    volatile uint32_t CCR4;
} TIM_TypeDef;

typedef struct {
    TIM_TypeDef *Instance;
} TIM_HandleTypeDef;

typedef struct { int dummy; } ADC_HandleTypeDef;
typedef struct { int dummy; } I2C_HandleTypeDef;
typedef struct { int dummy; } UART_HandleTypeDef;

typedef struct {
    uint32_t OscillatorType, HSEState, HSEPredivValue, HSIState;
    struct { uint32_t PLLState, PLLSource, PLLMUL; } PLL;
} RCC_OscInitTypeDef;

typedef struct {
    uint32_t ClockType, SYSCLKSource, AHBCLKDivider, APB1CLKDivider, APB2CLKDivider;
} RCC_ClkInitTypeDef;

typedef struct {
    uint32_t PeriphClockSelection, AdcClockSelection;
} RCC_PeriphCLKInitTypeDef;

extern TIM_TypeDef mock_tim2_regs;
extern TIM_TypeDef mock_tim3_regs;
extern CAN_TypeDef mock_can_regs;
#define TIM2 (&mock_tim2_regs)

extern uint32_t mock_primask;   /* 1 = interrupts masked */
static inline void __disable_irq(void) { mock_primask = 1U; }
static inline void __enable_irq(void) { mock_primask = 0U; }
static inline uint32_t __get_PRIMASK(void) { return mock_primask; }
static inline void __set_PRIMASK(uint32_t v) { mock_primask = v; }

uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t Delay);
HAL_StatusTypeDef HAL_Init(void);
HAL_StatusTypeDef HAL_RCC_OscConfig(RCC_OscInitTypeDef *s);
HAL_StatusTypeDef HAL_RCC_ClockConfig(RCC_ClkInitTypeDef *s, uint32_t lat);
HAL_StatusTypeDef HAL_RCCEx_PeriphCLKConfig(RCC_PeriphCLKInitTypeDef *s);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t ch);
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *htim, uint32_t ch);
HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef *hadc, uint32_t *buf, uint32_t len);
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *hcan, CAN_FilterTypeDef *f);
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *hcan);
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *hcan, uint32_t its);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *hcan);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *hcan, const CAN_TxHeaderTypeDef *hdr, const uint8_t data[], uint32_t *mb);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *hcan, uint32_t fifo, CAN_RxHeaderTypeDef *hdr, uint8_t data[]);
uint8_t HAL_CAN_GetState(CAN_HandleTypeDef *hcan);
HAL_StatusTypeDef HAL_I2C_Mem_Read(I2C_HandleTypeDef *hi2c, uint16_t addr, uint16_t reg, uint16_t sz, uint8_t *buf, uint16_t len, uint32_t to);
HAL_StatusTypeDef HAL_I2C_Mem_Write(I2C_HandleTypeDef *hi2c, uint16_t addr, uint16_t reg, uint16_t sz, uint8_t *buf, uint16_t len, uint32_t to);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size, uint32_t Timeout);

#define __HAL_CAN_CLEAR_FLAG(hcan, flag) ((void)(hcan), (void)(flag))
#define __HAL_TIM_SET_COMPARE(htim, ch, val) do { \
    if ((ch) == TIM_CHANNEL_1) (htim)->Instance->CCR1 = (val); \
    else if ((ch) == TIM_CHANNEL_2) (htim)->Instance->CCR2 = (val); \
    else if ((ch) == TIM_CHANNEL_3) (htim)->Instance->CCR3 = (val); \
    else if ((ch) == TIM_CHANNEL_4) (htim)->Instance->CCR4 = (val); \
} while (0)

#endif /* MOCK_STM32F1XX_HAL_H */
