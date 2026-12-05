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
#include "stm32g4xx_hal.h"

#include "stm32g4xx_nucleo.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdint.h>
/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* ===========================================================================
 * GUI wire protocol (LPUART1, 8 Mbaud 8N1). Must match python_gui byte for
 * byte. All multi-byte fields little-endian (native Cortex-M4 order).
 * Checksum of every frame = (sum of bytes [2 .. len-2]) & 0xFF, i.e. every
 * byte after the two sync bytes up to, but excluding, the checksum byte.
 * ======================================================================== */
#define PROTO_SYNC0               0xA5U
#define PROTO_SYNC1_STREAM        0x5AU   /* device -> host */
#define PROTO_SYNC1_STATUS        0x5BU   /* device -> host */
#define PROTO_SYNC1_ACK           0x5CU   /* device -> host */
#define PROTO_SYNC1_IDENT         0x5DU   /* device -> host */
#define PROTO_SYNC1_CMD           0xC3U   /* host -> device */

#define PROTO_STREAM_SAMPLES      8U      /* samples (Ia,Ib,Ic) per STREAM frame */
#define PROTO_IDENT_LEN           16U
#define PROTO_IDENT_STRING        "HCA1001_3PH_V2"

/* Host -> device command codes */
#define CMD_PING                  0x01U
#define CMD_STREAM_START          0x02U
#define CMD_STREAM_STOP           0x03U
#define CMD_HEARTBEAT             0x04U   /* link keep-alive, param unused, ACK only */
#define CMD_MOTOR_START           0x10U
#define CMD_MOTOR_STOP            0x11U
#define CMD_E_STOP                0x12U
#define CMD_SET_SPEED             0x13U   /* param: rpm (mechanical) */
#define CMD_SET_RAMP              0x14U   /* param: rpm/s, must be > 0 */
#define CMD_RECAL                 0x15U
#define CMD_CLEAR_FAULT           0x16U

/* ACK result codes */
#define ACK_OK                    0U
#define ACK_REJECTED              1U
#define ACK_BAD_FRAME             2U      /* bad checksum or unknown command */

/* fault_flags bits */
#define FAULT_OVERCURRENT         0x01U   /* bit0: |i| > limit (fatal)          */
#define FAULT_CSS                 0x02U   /* bit1: HSE clock failure (fatal)    */
#define FAULT_ADC_OVERRUN         0x04U   /* bit2: ADC not ready / ISR > 25 us  */
#define FAULT_LINK_LOST           0x08U   /* bit3: no valid command for > 1 s while active (fatal) */

/* motor_state values */
#define MOTOR_STOPPED             0U
#define MOTOR_ALIGN               1U
#define MOTOR_RAMP                2U
#define MOTOR_RUN                 3U
#define MOTOR_STOPPING            4U
#define MOTOR_FAULT               5U

/** STREAM (0xA5 0x5A), 55 bytes: 8 samples x (Ia, Ib, Ic) in mA, sample-major. */
typedef struct __attribute__((packed))
{
  uint8_t  sync0;                              /* 0xA5 */
  uint8_t  sync1;                              /* 0x5A */
  uint32_t seq;                                /* +1 per frame, also for dropped ones */
  int16_t  cur[PROTO_STREAM_SAMPLES][3];       /* mA, saturated to +-32767 */
  uint8_t  chk;
} proto_stream_frame_t;
_Static_assert(sizeof(proto_stream_frame_t) == 55U, "STREAM frame must be 55 bytes");

/** STATUS (0xA5 0x5B), 51 bytes, 10 Hz, always sent. */
typedef struct __attribute__((packed))
{
  uint8_t  sync0;                              /* 0xA5 */
  uint8_t  sync1;                              /* 0x5B */
  uint32_t timestamp_ms;
  uint8_t  motor_state;
  uint8_t  fault_flags;
  uint8_t  stream_on;
  uint8_t  reserved;
  float    speed_ref_rpm;
  float    speed_applied_rpm;
  float    ramp_rpm_per_s;
  float    v_amp;
  float    isr_time_us;
  float    isr_time_max_us;
  float    offsets[4];                         /* ADC codes: Ia, Ib, Ic, Vref */
  uint8_t  chk;
} proto_status_frame_t;
_Static_assert(sizeof(proto_status_frame_t) == 51U, "STATUS frame must be 51 bytes");

/** ACK (0xA5 0x5C), 5 bytes. */
typedef struct __attribute__((packed))
{
  uint8_t sync0;                               /* 0xA5 */
  uint8_t sync1;                               /* 0x5C */
  uint8_t cmd;
  uint8_t result;                              /* ACK_OK / ACK_REJECTED / ACK_BAD_FRAME */
  uint8_t chk;
} proto_ack_frame_t;
_Static_assert(sizeof(proto_ack_frame_t) == 5U, "ACK frame must be 5 bytes");

/** IDENT (0xA5 0x5D), 19 bytes: reply to PING. */
typedef struct __attribute__((packed))
{
  uint8_t sync0;                               /* 0xA5 */
  uint8_t sync1;                               /* 0x5D */
  char    id[PROTO_IDENT_LEN];                 /* "HCA1001_3PH_V2", null padded */
  uint8_t chk;
} proto_ident_frame_t;
_Static_assert(sizeof(proto_ident_frame_t) == 19U, "IDENT frame must be 19 bytes");
_Static_assert(sizeof(PROTO_IDENT_STRING) <= PROTO_IDENT_LEN, "IDENT string too long");

/** Host -> device command (0xA5 0xC3), 8 bytes. */
typedef struct __attribute__((packed))
{
  uint8_t sync0;                               /* 0xA5 */
  uint8_t sync1;                               /* 0xC3 */
  uint8_t cmd;
  float   param;
  uint8_t chk;
} proto_cmd_frame_t;
_Static_assert(sizeof(proto_cmd_frame_t) == 8U, "command frame must be 8 bytes");

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */
/** 40 kHz control/measurement ISR body, called from ADC1_2_IRQHandler. */
void Control_AdcIsr(void);

/** Set by HAL_RCC_CSSCallback (NMI context) on an HSE clock failure. */
extern volatile uint8_t clock_fault_flag;
/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define RCC_OSC32_IN_Pin GPIO_PIN_14
#define RCC_OSC32_IN_GPIO_Port GPIOC
#define RCC_OSC32_OUT_Pin GPIO_PIN_15
#define RCC_OSC32_OUT_GPIO_Port GPIOC
#define RCC_OSC_IN_Pin GPIO_PIN_0
#define RCC_OSC_IN_GPIO_Port GPIOF
#define RCC_OSC_OUT_Pin GPIO_PIN_1
#define RCC_OSC_OUT_GPIO_Port GPIOF

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
