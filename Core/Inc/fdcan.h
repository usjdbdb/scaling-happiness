/**
  ******************************************************************************
  * @file    fdcan.h
  * @brief   This file contains all the function prototypes for
  *          the fdcan.c file
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
  *
  ******************************************************************************
  */
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __FDCAN_H__
#define __FDCAN_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

#include <stdint.h>

/* USER CODE END Includes */

extern FDCAN_HandleTypeDef hfdcan1;

/* USER CODE BEGIN Private defines */

#define FDCAN1_RX_ID_MIN 0x200U
#define FDCAN1_RX_ID_MAX 0x2FFU
#define FDCAN1_TX_ID 0x321U
#define FDCAN1_TX_DATA_BYTES 8U
#define FDCAN1_RX_DATA_BYTES 8U

/* USER CODE END Private defines */

void MX_FDCAN1_Init(void);

/* USER CODE BEGIN Prototypes */

  extern FDCAN_TxHeaderTypeDef g_fdcan1_tx_header;
  extern FDCAN_RxHeaderTypeDef g_fdcan1_rx_header;
  extern uint8_t g_fdcan1_tx_data[FDCAN1_TX_DATA_BYTES];
  extern uint8_t g_fdcan1_rx_data[FDCAN1_RX_DATA_BYTES];
  extern volatile uint32_t g_fdcan1_rx_id;
  extern volatile uint8_t g_fdcan1_rx_length;
  extern volatile uint8_t g_fdcan1_rx_new_data;
  extern volatile float g_fdcan1_vdc_voltage;

  void FDCAN1_UserConfig(void);
  HAL_StatusTypeDef FDCAN1_SendVdc(float vdc_voltage);
  void FDCAN1_ReadRxFifo0(void);

/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __FDCAN_H__ */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
