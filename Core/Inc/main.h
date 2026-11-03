/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32g0xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "mlx90621.h"
/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */
#define TTS_ZONES      8
#define TTS_PERIOD_MS  1000U

/* Filled by main.cpp, read by diag.c */
typedef struct {
    mlx_t        mlx;
    mlx_status_t sensor_status;
    float        zones[TTS_ZONES];
    uint8_t      zone_bytes[TTS_ZONES];   /* payload of the CAN frame */
    uint16_t     can_id;
    uint8_t      can_last_ok;
    uint32_t     can_tx_ok, can_tx_fail;
    uint32_t     cycle_ms, cycle_cnt;
} tts_state_t;

extern tts_state_t tts;
/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */
void Tts_ProcessZones(const float *to, float *zones);

/* diag.c - UART diagnostics, command list at the top of the file */
void Diag_Init(void);
void Diag_Boot(void);
void Diag_AfterCycle(void);
void Diag_Delay(uint32_t ms);
void Diag_Printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void Diag_Panic(const char *msg);
/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
