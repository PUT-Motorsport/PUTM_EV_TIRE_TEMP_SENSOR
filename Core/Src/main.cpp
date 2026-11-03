/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.cpp
  * @brief          : Tire Temperature Sensor v3.0 - MLX90621 -> 8 stref -> CAN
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
#include "fdcan.h"
#include "i2c.h"
#include "lptim.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "PUTM_EV_CAN_LIBRARY/include/can_driver.hpp"
#include "PUTM_EV_CAN_LIBRARY/database/generated/PUTM_CAN_M.h"

#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ZONE_COLD_REJECT_C   10.0f   /* drop pixels colder than zone median - 10 C */
#define CAN_ERROR_VALUE      255
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
tts_state_t tts;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static void sort_floats(float *a, int n)
{
    for (int i = 1; i < n; i++) {
        float v = a[i];
        int j = i - 1;
        for (; j >= 0 && a[j] > v; j--) a[j + 1] = a[j];
        a[j + 1] = v;
    }
}

static float median_sorted(const float *a, int n)
{
    if (n <= 0) return NAN;
    return (n % 2) ? a[n / 2] : 0.5f * (a[n / 2 - 1] + a[n / 2]);
}

/* 16 columns -> 8 zones of 2 columns x 4 rows. Median, drop pixels much
   colder than it (background / tyre edge), median again. NaN pixels are
   skipped; a zone with no valid pixel is NaN. */
extern "C" void Tts_ProcessZones(const float *to, float *zones)
{
    for (int z = 0; z < TTS_ZONES; z++) {
        float px[2 * MLX_ROWS];
        int n = 0;
        for (int col = 2 * z; col < 2 * z + 2; col++) {
            for (int row = 0; row < MLX_ROWS; row++) {
                float t = to[MLX_Index(row, col)];
                if (!isnan(t)) px[n++] = t;
            }
        }
        sort_floats(px, n);
        const float limit = median_sorted(px, n) - ZONE_COLD_REJECT_C;

        int first_warm = 0;
        while (first_warm < n && px[first_warm] < limit) first_warm++;
        zones[z] = median_sorted(px + first_warm, n - first_warm);
    }
}

/* 0..254 C, 255 = no valid measurement */
static uint8_t to_can_byte(float t)
{
    if (isnan(t)) return CAN_ERROR_VALUE;
    if (t <= 0.0f) return 0;
    if (t >= 254.0f) return 254;
    return (uint8_t)(t + 0.5f);
}

static void measure(void)
{
    const uint32_t reinits = tts.mlx.stats.reinits;

    tts.sensor_status = MLX_Update(&tts.mlx, &hi2c2);
    if (tts.mlx.stats.reinits != reinits) {
        Diag_Printf("[INFO] MLX re-init #%lu: %s\r\n",
                    (unsigned long)tts.mlx.stats.reinits, MLX_StatusStr(tts.sensor_status));
    }

    if (tts.sensor_status == MLX_OK) {
        Tts_ProcessZones(tts.mlx.to, tts.zones);
    } else {
        for (int z = 0; z < TTS_ZONES; z++) tts.zones[z] = NAN;
    }
    for (int z = 0; z < TTS_ZONES; z++) {
        tts.zone_bytes[z] = to_can_byte(tts.zones[z]);
    }
}

/* Keeps a fixed 1 s grid. If a cycle overran (sensor re-init waits ~1 s),
   missed slots are skipped instead of running back-to-back. */
static void wait_next_cycle(uint32_t *next_tick)
{
    int32_t wait;
    do {
        *next_tick += TTS_PERIOD_MS;
        wait = (int32_t)(*next_tick - HAL_GetTick());
    } while (wait <= 0);
    Diag_Delay((uint32_t)wait);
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
  Diag_Init();
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_FDCAN1_Init();
  MX_I2C2_Init();
  MX_LPTIM1_Init();
  MX_TIM1_Init();
  MX_USART5_UART_Init();
  /* USER CODE BEGIN 2 */
  tts.sensor_status = MLX_ERR_I2C;
  tts.can_id = PUTM_CAN_M_TIRE_TEMP_RR_FRAME_ID;
  Diag_Boot();

  putm_ev_can::CanDriver can_m;
  if (!can_m.Init(&hfdcan1)) {
    // Blad inicjalizacji (np. zablokowany sprzet)
    Diag_Printf("[FAIL] CAN driver init\r\n");
    Error_Handler();
  }
  Diag_Printf("[ OK ] CAN driver init\r\n");
  Diag_Printf("--- start petli (%lu ms), h = komendy ---\r\n", (unsigned long)TTS_PERIOD_MS);

  uint32_t next_tick = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    const uint32_t t0 = HAL_GetTick();
    measure();

    PUTM_CAN_M_tire_temp_rr_t tire_temp_msg =
    {
        .tire_temp_rr_1 = tts.zone_bytes[0],
        .tire_temp_rr_2 = tts.zone_bytes[1],
        .tire_temp_rr_3 = tts.zone_bytes[2],
        .tire_temp_rr_4 = tts.zone_bytes[3],
        .tire_temp_rr_5 = tts.zone_bytes[4],
        .tire_temp_rr_6 = tts.zone_bytes[5],
        .tire_temp_rr_7 = tts.zone_bytes[6],
        .tire_temp_rr_8 = tts.zone_bytes[7],
    };

    tts.can_last_ok = can_m.Send(PUTM_CAN_M_TIRE_TEMP_RR_FRAME_ID, tire_temp_msg);
    if (tts.can_last_ok) tts.can_tx_ok++; else tts.can_tx_fail++;

    tts.cycle_ms = HAL_GetTick() - t0;
    Diag_AfterCycle();
    tts.cycle_cnt++;

    wait_next_cycle(&next_tick);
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

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM2 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM2)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  Diag_Panic("Error_Handler - plytka zatrzymana");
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
