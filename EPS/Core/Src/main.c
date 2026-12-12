/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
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
#include "adc.h"
#include "can.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
volatile uint16_t adc_values[2]; // DMA ghi: [0] vô lăng (IN0), [1] phanh (IN1)

CAN_TxHeaderTypeDef TxHeader; // Header cho bản tin CAN truyền
uint8_t TxData[8]; // Dữ liệu truyền (Ga, Phanh, Vô lăng)
uint32_t TxMailbox; // Mailbox cho bản tin CAN truyền

uint32_t last_can_tx_time = 0; // Thời gian truyền CAN trước

/* Low Power / Idle Mode Variables */
uint32_t last_active_time = 0; // Thời gian hoạt động trước
uint8_t is_idle_mode = 0; // Trạng thái idle
volatile uint8_t eps_emergency_stop = 0; // Trạng thái khẩn cấp từ ADAS (0: Normal, 1: Emergency)       
volatile uint32_t racing_start_offset = 0; // Lưu mốc thời gian reset vòng đua (0: Normal, 1: Emergency)
uint16_t last_adc_values[2] = {0, 0}; // Giá trị ADC trước đó (Vô lăng, Phanh)
volatile uint8_t log_emergency_pending = 0; // Set trong ISR CAN, in log ở EPS_Step
volatile uint8_t log_recovery_pending = 0;  // (không gọi printf chặn trong ISR)
const uint16_t ADC_NOISE_THRESHOLD = 20; // Ngưỡng nhiễu ADC (20: Ngưỡng nhiễu)
const uint32_t IDLE_TIMEOUT_MS = 3000; // Thời gian idle (3000ms: 3s)
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
// Ánh xạ giá trị ADC sang PWM
long map(long x, long in_min, long in_max, long out_min, long out_max) 
{
  return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min; 
} 

void EPS_Step(void)
{
    if (log_emergency_pending) {
        log_emergency_pending = 0;
        printf("[EMERGENCY] Airbag crash: disabling servo PWM\r\n");
    }
    if (log_recovery_pending) {
        log_recovery_pending = 0;
        printf("[RECOVERY] Airbag safe: resuming servo control\r\n");
    }

    uint8_t activity_detected = 0;
    for (int i = 0; i < 2; i++) {
        int diff = (int)adc_values[i] - (int)last_adc_values[i];
        if (diff > ADC_NOISE_THRESHOLD || diff < -ADC_NOISE_THRESHOLD) {
            activity_detected = 1;
            last_adc_values[i] = adc_values[i];
        }
    }

    if (activity_detected) {
        last_active_time = HAL_GetTick();
        if (is_idle_mode && !eps_emergency_stop) {
            is_idle_mode = 0;
            HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
            printf("WAKE UP - Exit Idle Mode\r\n");
        }
    } else {
        if (!is_idle_mode && (HAL_GetTick() - last_active_time > IDLE_TIMEOUT_MS)) {
            is_idle_mode = 1;
            HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_1);
            printf("ENTER SLEEP MODE - Servo PWM Stopped\r\n");
        }
    }

    static uint32_t last_eps_update = 0;
    if (!is_idle_mode && !eps_emergency_stop && (HAL_GetTick() - last_eps_update >= 20)) {
        last_eps_update = HAL_GetTick();

        static float smoothed_adc = 2048.0f;
        smoothed_adc = (0.15f * adc_values[0]) + (0.85f * smoothed_adc);

        uint32_t target_duty = (uint32_t)map((uint16_t)smoothed_adc, 0, 4095, 1000, 2000);
        static uint32_t last_duty = 1500;
        int32_t diff = (int32_t)target_duty - (int32_t)last_duty;

        if (diff > 5 || diff < -5) {
            if (diff > 30) {
                last_duty += 30;
            } else if (diff < -30) {
                last_duty -= 30;
            } else {
                last_duty = target_duty;
            }
            __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, last_duty);
        }
    }

    uint32_t tx_interval = is_idle_mode ? 500 : 50;
    if (HAL_GetTick() - last_can_tx_time >= tx_interval)
    {
      last_can_tx_time = HAL_GetTick();

      uint32_t current_time = (HAL_GetTick() - racing_start_offset) % 30000;
      uint8_t throttle_percent = 0;

      if (current_time < 5000) {
          throttle_percent = (current_time * 100) / 5000;
      } else if (current_time < 5500) {
          throttle_percent = 40;
      } else if (current_time < 12000) {
          uint32_t val = 40 + ((current_time - 5500) * 60) / 6500;
          throttle_percent = val > 100 ? 100 : val;
      } else if (current_time < 12500) {
          throttle_percent = 60;
      } else if (current_time < 20000) {
          uint32_t val = 60 + ((current_time - 12500) * 40) / 7500;
          throttle_percent = val > 100 ? 100 : val;
      } else if (current_time < 20500) {
          throttle_percent = 80;
      } else if (current_time < 26000) {
          uint32_t val = 80 + ((current_time - 20500) * 20) / 5500;
          throttle_percent = val > 100 ? 100 : val;
      } else {
          uint32_t t = current_time - 26000;
          if (t < 400) {
              throttle_percent = 100 - (t * 80) / 400;
          } else if (t < 800) {
              throttle_percent = 70 - ((t - 400) * 55) / 400;
          } else if (t < 1100) {
              throttle_percent = 40 - ((t - 800) * 30) / 300;
          } else {
              uint8_t rumble = (t % 150 < 50) ? 14 : ((t % 100 < 30) ? 8 : 11);
              throttle_percent = rumble;
          }
      }

      uint16_t brake_adc = adc_values[1];
      uint8_t brake_percent = (uint8_t)map(brake_adc, 0, 4095, 0, 100);
      uint8_t steering_can = (uint8_t)map(adc_values[0], 0, 4095, 0, 255);

      if (eps_emergency_stop) {
          throttle_percent = 0;
          brake_percent = 100;
      }

      TxData[0] = throttle_percent;
      TxData[1] = brake_percent;
      TxData[2] = steering_can;

      static uint32_t last_log_time = 0;
      if (!is_idle_mode && (HAL_GetTick() - last_log_time >= 500U)) {
          last_log_time = HAL_GetTick();
          printf("[EPS] Steer=%u Throttle=%u%% Brake=%u%% CAN_Steer=%u\r\n", 
                 adc_values[0], throttle_percent, brake_percent, steering_can);
      }

      if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) > 0)
      {
        HAL_CAN_AddTxMessage(&hcan, &TxHeader, TxData, &TxMailbox);
      }
    }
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

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_CAN_Init();
  MX_ADC1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  printf("System Init OK. UART Log Ready.\r\n"); // Log thông báo khởi động thành công

  /* Khởi động TIM3_CH1 PWM trên chân PA6 (Điều khiển Servo) */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);

  /* Khởi động ADC1 quét 2 kênh liên tục bằng DMA (Vô lăng, Phanh) */
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)(uintptr_t)adc_values, 2); 

  /* Configure CAN Filter (IDLIST: accept only 0x010 Airbag emergency frame) */
  CAN_FilterTypeDef canfilterconfig = {0};
  canfilterconfig.FilterActivation = CAN_FILTER_ENABLE;
  canfilterconfig.FilterBank = 0;
  canfilterconfig.FilterFIFOAssignment = CAN_RX_FIFO0;
  canfilterconfig.FilterIdHigh = (0x010U << 5);
  canfilterconfig.FilterIdLow = 0;
  canfilterconfig.FilterMaskIdHigh = (0x010U << 5);
  canfilterconfig.FilterMaskIdLow = 0;
  canfilterconfig.FilterMode = CAN_FILTERMODE_IDLIST;
  canfilterconfig.FilterScale = CAN_FILTERSCALE_32BIT;
  canfilterconfig.SlaveStartFilterBank = 14;
  HAL_CAN_ConfigFilter(&hcan, &canfilterconfig);

  HAL_CAN_Start(&hcan);
  HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING);

  TxHeader.StdId = 0x100;
  TxHeader.ExtId = 0;
  TxHeader.RTR = CAN_RTR_DATA;
  TxHeader.IDE = CAN_ID_STD;
  TxHeader.DLC = 3;
  TxHeader.TransmitGlobalTime = DISABLE;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    EPS_Step();
  }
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
  CAN_RxHeaderTypeDef RxHeader;
  uint8_t RxData[8];

  // Khắc phục lỗi kẹt FIFO Overrun
  __HAL_CAN_CLEAR_FLAG(hcan, CAN_FLAG_FOV0);

  if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &RxHeader, RxData) != HAL_OK)
  {
    return;
  }

  // Nhận bản tin khẩn cấp từ Node Airbag (ID 0x010)
  if (RxHeader.StdId == 0x010 && RxHeader.DLC >= 1U)
  {
    if (RxData[0] == 1)
    {
       if (eps_emergency_stop == 0) {
           eps_emergency_stop = 1;
           log_emergency_pending = 1;
           HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_1);   /* fast safe reaction: register write only */
       }
    }
    else if (RxData[0] == 0)
    {
       if (eps_emergency_stop == 1) {
           eps_emergency_stop = 0;
           racing_start_offset = HAL_GetTick();
           log_recovery_pending = 1;
           if (!is_idle_mode) {
             HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
           }
       }
    }
  }
}

int __io_putchar(int ch)
{
  extern UART_HandleTypeDef huart1;
  HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
  return ch;
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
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
