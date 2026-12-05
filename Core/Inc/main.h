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
#include <stddef.h>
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

#define PROTO_STREAM_SAMPLES      8U      /* samples per STREAM frame */
#define PROTO_STREAM_CHANNELS     6U      /* per sample: Ia, Ib, Ic, id, iq, theta */
#define PROTO_IDENT_LEN           16U
#define PROTO_IDENT_STRING        "HCA1001_3PH_V4"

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
#define CMD_SET_ANGLE_SOURCE      0x17U   /* param: 0 encoderless (observer), 1 encoder (not implemented -> REJECTED) */
#define CMD_SET_HCA               0x18U   /* param: 0 off, 1 on (FOC builds only) */

/* ACK result codes */
#define ACK_OK                    0U
#define ACK_REJECTED              1U
#define ACK_BAD_FRAME             2U      /* bad checksum or unknown command */

/* fault_flags bits */
#define FAULT_OVERCURRENT         0x01U   /* bit0: |i| > limit (fatal)          */
#define FAULT_CSS                 0x02U   /* bit1: HSE clock failure (fatal)    */
#define FAULT_ADC_OVERRUN         0x04U   /* bit2: ADC not ready / ISR > period */
#define FAULT_LINK_LOST           0x08U   /* bit3: no valid command for > 1 s while active (fatal) */
#define FAULT_OBSERVER_LOST       0x10U   /* bit4: FOC observer/PLL implausible in closed loop (fatal) */

/* motor_state values */
#define MOTOR_STOPPED             0U
#define MOTOR_ALIGN               1U
#define MOTOR_RAMP                2U
#define MOTOR_RUN                 3U
#define MOTOR_STOPPING            4U
#define MOTOR_FAULT               5U

/* STATUS angle_source */
#define ANGLE_SRC_ENCODERLESS     0U
#define ANGLE_SRC_ENCODER         1U

/* STATUS hca_state */
#define HCA_ST_OFF                0U      /* not requested */
#define HCA_ST_WAITING            1U      /* requested, waiting for conditions / init / priming */
#define HCA_ST_RAMPING            2U      /* output ramping in or out */
#define HCA_ST_ACTIVE             3U

/* STATUS foc_phase */
#define FOC_PH_NA                 0U      /* open-loop build, or not energised */
#define FOC_PH_ALIGN              1U
#define FOC_PH_IF                 2U
#define FOC_PH_HANDOVER           3U
#define FOC_PH_CLOSED_LOOP        4U

/** STREAM (0xA5 0x5A), V4, 103 bytes ("<BBI48hB"): 8 samples x 6 channels,
 *  sample-major: Ia, Ib, Ic [mA, VREF corrected], id, iq [mA, control frame],
 *  theta [round(theta/(2*pi)*65536) wrapped: the angle the modulator used]. */
typedef struct __attribute__((packed))
{
  uint8_t  sync0;                              /* 0xA5 */
  uint8_t  sync1;                              /* 0x5A */
  uint32_t seq;                                /* +1 per frame, also for dropped ones */
  int16_t  cur[PROTO_STREAM_SAMPLES][PROTO_STREAM_CHANNELS]; /* mA saturated to +-32767; [5] = angle */
  uint8_t  chk;
} proto_stream_frame_t;
_Static_assert(sizeof(proto_stream_frame_t) == 103U, "STREAM frame must be 103 bytes");
_Static_assert(offsetof(proto_stream_frame_t, seq) == 2U, "STREAM seq offset");
_Static_assert(offsetof(proto_stream_frame_t, cur) == 6U, "STREAM int16 block starts at byte 6");
_Static_assert(offsetof(proto_stream_frame_t, chk) == 102U, "STREAM checksum offset");

/** STATUS (0xA5 0x5B), V4, 67 bytes ("<BBIBBBBffffff4fBBBBfffB"), 10 Hz, always sent. */
typedef struct __attribute__((packed))
{
  uint8_t  sync0;                              /* 0xA5 */
  uint8_t  sync1;                              /* 0x5B */
  uint32_t timestamp_ms;
  uint8_t  motor_state;
  uint8_t  fault_flags;
  uint8_t  stream_on;
  uint8_t  control_type;                       /* CONTROL_TYPE: 0 open loop (V/f), 1 FOC */
  float    speed_ref_rpm;
  float    speed_applied_rpm;
  float    ramp_rpm_per_s;
  float    v_amp;
  float    isr_time_us;
  float    isr_time_max_us;
  float    offsets[4];                         /* ADC codes: Ia, Ib, Ic, Vref */
  uint8_t  angle_source;                       /* ANGLE_SRC_*: 0 encoderless, 1 encoder */
  uint8_t  hca_state;                          /* HCA_ST_*: 0 off, 1 waiting, 2 ramping, 3 active */
  uint8_t  foc_phase;                          /* FOC_PH_*: 0 n/a, 1 align, 2 I/f, 3 handover, 4 closed loop */
  uint8_t  reserved;                           /* 0 */
  float    speed_est_rpm;                      /* observer speed (mech. rpm), 0 in open loop */
  float    id_A;                               /* filtered id, control frame [A] */
  float    iq_A;                               /* filtered iq, control frame [A] */
  uint8_t  chk;
} proto_status_frame_t;
_Static_assert(sizeof(proto_status_frame_t) == 67U, "STATUS frame must be 67 bytes");
_Static_assert(offsetof(proto_status_frame_t, offsets)       == 34U, "STATUS offsets[] offset");
_Static_assert(offsetof(proto_status_frame_t, angle_source)  == 50U, "STATUS angle_source offset");
_Static_assert(offsetof(proto_status_frame_t, hca_state)     == 51U, "STATUS hca_state offset");
_Static_assert(offsetof(proto_status_frame_t, foc_phase)     == 52U, "STATUS foc_phase offset");
_Static_assert(offsetof(proto_status_frame_t, reserved)      == 53U, "STATUS reserved offset");
_Static_assert(offsetof(proto_status_frame_t, speed_est_rpm) == 54U, "STATUS speed_est offset");
_Static_assert(offsetof(proto_status_frame_t, id_A)          == 58U, "STATUS id_A offset");
_Static_assert(offsetof(proto_status_frame_t, iq_A)          == 62U, "STATUS iq_A offset");
_Static_assert(offsetof(proto_status_frame_t, chk)           == 66U, "STATUS checksum offset");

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
  char    id[PROTO_IDENT_LEN];                 /* "HCA1001_3PH_V4", null padded */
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
/** ~30 kHz control/measurement ISR body, called from ADC1_2_IRQHandler. */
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
