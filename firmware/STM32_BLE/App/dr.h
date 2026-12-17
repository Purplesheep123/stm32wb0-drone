/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    DR.h
  * @author  MCD Application Team
  * @brief   Header for DR.c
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
#ifndef DR_H
#define DR_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "ble_status.h"
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported defines ----------------------------------------------------------*/
/* USER CODE BEGIN ED */
#define DR_CMOP_THROTTLE 0x01
#define DR_CMOP_START 0x02
#define DR_CMOP_END 0x03
#define DR_CMD_MOTORC 4
/* USER CODE END ED */

/* Exported types ------------------------------------------------------------*/
typedef enum
{
  DR_CMD,
  DR_TELEM,

  /* USER CODE BEGIN Service1_CharOpcode_t */

  /* USER CODE END Service1_CharOpcode_t */

  DR_CHAROPCODE_LAST
} DR_CharOpcode_t;

typedef enum
{
  DR_TELEM_NOTIFY_ENABLED_EVT,
  DR_TELEM_NOTIFY_DISABLED_EVT,

  /* USER CODE BEGIN Service1_OpcodeEvt_t */

  /* USER CODE END Service1_OpcodeEvt_t */

  DR_BOOT_REQUEST_EVT
} DR_OpcodeEvt_t;

typedef struct
{
  uint8_t *p_Payload;
  uint8_t Length;

  /* USER CODE BEGIN Service1_Data_t */

  /* USER CODE END Service1_Data_t */

} DR_Data_t;

typedef struct
{
  DR_OpcodeEvt_t       EvtOpcode;
  DR_Data_t             DataTransfered;
  uint16_t                ConnectionHandle;
  uint16_t                AttributeHandle;
  uint8_t                 ServiceInstance;

  /* USER CODE BEGIN Service1_NotificationEvt_t */

  /* USER CODE END Service1_NotificationEvt_t */

} DR_NotificationEvt_t;

/* USER CODE BEGIN ET */
typedef struct
{
uint8_t opcode;
uint8_t seq;
uint8_t Throttle[4];
uint8_t Flags;
uint32_t RxTick;
} DR_Cmd_t;
/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* External variables --------------------------------------------------------*/
/* USER CODE BEGIN EV */

/* USER CODE END EV */

/* Exported macros -----------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions ------------------------------------------------------- */
void DR_Init(void);
void DR_Notification(DR_NotificationEvt_t *p_Notification);
tBleStatus DR_UpdateValue(DR_CharOpcode_t CharOpcode, DR_Data_t *pData);
tBleStatus DR_NotifyValue(DR_CharOpcode_t CharOpcode, DR_Data_t *pData, uint16_t ConnectionHandle);
/* USER CODE BEGIN EF */
const DR_Cmd_t *DR_GetCmd(void);
uint16_t DR_GetCMDR(void);
/* USER CODE END EF */

#ifdef __cplusplus
}
#endif

#endif /*DR_H */
