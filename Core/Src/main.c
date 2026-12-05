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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdbool.h>
#include <math.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* Motor states, fault bits and wire-protocol frames live in main.h. */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ARR_VAL 4249
#define SWITCH_RATE 20000.0f  // Hz, TIM8 carrier frequency (170MHz / (2*(ARR_VAL+1)))

/* Center-aligned TIM8 raises an update event at both underflow and overflow
   (RepetitionCounter = 0), so the control ISR runs at twice the carrier rate. */
#define CONTROL_RATE  (2.0f * SWITCH_RATE)   // 40 kHz
#define CONTROL_DT    (1.0f / CONTROL_RATE)  // 25 us

/* ---------------------------------------------------------------------------
 * Open-loop V/f drive parameters -- ported from foc.hvr:
 *   module openloop  = open_loop<4, 95.5m, 0.5, 300.0>
 *   module generator = PWM_generator_3phase<2k, 310>
 *   module omegaGen  = reference_generator<>
 * ------------------------------------------------------------------------ */
#define POLE_PAIRS        4.0f    /**< p: mechanical -> electrical speed */
#define K_VF              0.0955f /**< V per electrical rad/s (= magnet flux) */
#define V_BOOST           0.5f    /**< phase amplitude floor near zero speed [V] */
#define V_MAX             300.0f  /**< phase peak voltage ceiling [V] */

/* --- Hiz referansi ------------------------------------------------------- */
/* Hiz referansi ve rampa artik GUI komutlariyla gelir (SET_SPEED / SET_RAMP).
   1000 rpm = 1000 * 2*pi / 60 = 104.72 rad/s (mekanik) */
#define RPM_TO_RAD_S      0.10471975512f  /**< rpm -> rad/s */
#define RAD_S_TO_RPM      9.549296586f    /**< rad/s -> rpm */
#define SPEED_REF_DEFAULT_RPM   0.0f      /**< acilis hiz referansi [rpm] */
#define RAMP_DEFAULT_RPM_PER_S  20.0f     /**< acilis rampa hizi [rpm/s] */

/* --- Asama zamanlamalari ------------------------------------------------- */
#define T_ALIGN_S         2.0f      /**< hizalama suresi [s] */

/* --- Hizalama gerilimi ---------------------------------------------------- */
/* DIKKAT: Bu deger sargida DC akim olusturur (I = V_align / R_faz).
   Motorun faz direncini bilmiyorsaniz DUSUK baslayin (orn. 5-10V) ve
   akimi olcerek kademeli artirin. */
#define V_ALIGN           10.0f     /**< hizalama d-ekseni gerilimi [V] */

/* --- Inverter ------------------------------------------------------------- */
#define VDC               310.0f    /**< DC bara gerilimi [V]; bacak cikisi +-VDC/2 */
#define MODULATION_INDEX  1.0f      /**< SVPWM lineer bolge siniri 2/sqrt(3)=1.154 */

#define TWO_PI            6.2831853071795865f
#define INV_TWO_PI        0.15915494309189535f
#define SQRT3_OVER_2      0.8660254037844386f

#define CCR_50            ((ARR_VAL + 1U) / 2U)   /**< 50 % duty on every leg */

/* --- Current sensing: 3x LEM LESR 25-NP, 2 primary turns -> 50 mV/A ------- */
#define ADC_VREF_V        3.3f
#define ADC_FULL_SCALE    4096.0f
#define LEM_V_PER_A       0.05f
#define I_K_A_PER_LSB     (ADC_VREF_V / ADC_FULL_SCALE / LEM_V_PER_A)  /**< 16.1133 mA/LSB */
#define OC_LIMIT_A        25.0f     /**< overcurrent trip on |ia|,|ib|,|ic| [A] */

#define OFFSET_SAMPLES        1024U /**< samples averaged per offset measurement */
#define OFFSET_SETTLE_SAMPLES 40U   /**< samples discarded first (1 ms settle) */

#define ADC_SYNC_SPIN_MAX 64U       /**< bounded wait for ADC1/3/4 JEOS */
#define ISR_PERIOD_US     25.0f     /**< 1 / CONTROL_RATE in us */

/* --- GUI link (LPUART1 + DMA) --------------------------------------------- */
#define UART_RX_BUF_SIZE  128U      /**< circular RX DMA buffer, power of two */
#define UART_TX_BUF_SIZE  256U      /**< one DMA burst: control frames + stream frames */
#define STREAM_RING_LEN   64U       /**< STREAM frame ring, power of two */
#define ACK_QUEUE_LEN     8U
#define STATUS_PERIOD_MS  100U      /**< STATUS at 10 Hz */
#define BOOT_CAL_TIMEOUT_MS 200U

/* --- Link-loss watchdog ----------------------------------------------------- */
#define LINK_TIMEOUT_MS        1000U                     /**< main-loop trip */
#define LINK_ISR_BACKSTOP_MS   (LINK_TIMEOUT_MS + 500U)  /**< ISR trip if main loop stalls */

/* --- CSS reset marker (TAMP backup register, survives a system reset) ------ */
#define CSS_MARKER_REG         (TAMP->BKP0R)
#define CSS_MARKER_MAGIC       0xC55C0DE1U
#define BKUP_DBP_WAIT_LOOPS    1000U

_Static_assert((UART_RX_BUF_SIZE & (UART_RX_BUF_SIZE - 1U)) == 0U, "RX buffer must be a power of two");
_Static_assert((STREAM_RING_LEN & (STREAM_RING_LEN - 1U)) == 0U, "stream ring must be a power of two");
_Static_assert((ACK_QUEUE_LEN * sizeof(proto_ack_frame_t) + sizeof(proto_ident_frame_t)
                + sizeof(proto_status_frame_t) + sizeof(proto_stream_frame_t)) <= UART_TX_BUF_SIZE,
               "TX buffer must hold all control frames plus one stream frame");
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;
ADC_HandleTypeDef hadc3;
ADC_HandleTypeDef hadc4;

CORDIC_HandleTypeDef hcordic;

UART_HandleTypeDef hlpuart1;
DMA_HandleTypeDef hdma_lpuart1_rx;
DMA_HandleTypeDef hdma_lpuart1_tx;

TIM_HandleTypeDef htim8;

/* USER CODE BEGIN PV */
/* ===========================================================================
 * Ownership rules (race freedom):
 *  - Everything the control state machine uses is written by the ADC ISR
 *    (priority 0). The main loop only touches it inside motor_command(),
 *    which runs with interrupts disabled for a few hundred cycles.
 *  - stream_on is written by the main loop only, read by the ISR.
 *  - stream ring: ISR is the only producer (stream_head), main loop the only
 *    consumer (stream_tail).
 *  - clock_fault_flag is written by the CSS callback (NMI) only.
 * ======================================================================== */

/* Live drive state, updated by the control ISR (handy as debugger watch items) */
volatile float         ol_theta_e   = 0.0f;  /**< elektriksel aci [rad] */
volatile float         ol_omega_ref = 0.0f;  /**< uygulanan mekanik hiz [rad/s] */
volatile float         ol_rpm       = 0.0f;  /**< uygulanan mekanik hiz [rpm] */
volatile float         ol_v_amp     = 0.0f;  /**< V/f faz tepe gerilimi [V] */
volatile float         ol_run_time  = 0.0f;  /**< MOTOR_START'tan beri gecen sure [s] */
volatile uint8_t       clock_fault_flag = 0;

/* --- Motor state machine (ISR-owned) -------------------------------------- */
volatile uint8_t  motor_state       = MOTOR_STOPPED;
volatile uint8_t  fault_flags       = 0U;
volatile float    speed_ref_rpm     = SPEED_REF_DEFAULT_RPM;
volatile float    speed_applied_rpm = 0.0f;
volatile float    ramp_rpm_per_s    = RAMP_DEFAULT_RPM_PER_S;

/* --- Current measurement (ISR-owned, debug watch) ------------------------- */
volatile uint16_t adc_code_a, adc_code_b, adc_code_c;  /**< latest raw codes */
volatile uint16_t vref_code;                           /**< latest 1.65 V ref code (ADC4) */
volatile float    i_a, i_b, i_c;                       /**< primary: ref-tracked, offset corrected [A] */
volatile float    i_sum;                               /**< i_a + i_b + i_c [A] */
volatile float    i_raw_a, i_raw_b, i_raw_c;           /**< (code - off) * K [A] */
volatile float    i_cm_a, i_cm_b, i_cm_c;              /**< i_raw minus common mode [A] */
volatile float    dc_avg_a, dc_avg_b, dc_avg_c;        /**< mean of i_x over one electrical period [A] */
volatile float    off_a, off_b, off_c, off_ref;        /**< zero-current offsets [ADC codes] */
volatile uint8_t  offsets_valid     = 0U;
volatile uint8_t  cal_busy          = 0U;              /**< offset measurement running */
volatile uint32_t cal_done_count    = 0U;

/* --- ISR health ------------------------------------------------------------ */
volatile float    isr_time_us       = 0.0f;
volatile float    isr_time_max_us   = 0.0f;
volatile uint32_t isr_count         = 0U;
volatile uint32_t isr_overrun_count = 0U;  /**< ISR took longer than 25 us */
volatile uint32_t adc_sync_miss_count = 0U;/**< ADC1/3/4 JEOS not set in time */
volatile uint32_t adc_spurious_irq_count = 0U;
volatile uint32_t oc_trip_count     = 0U;

/* --- Streaming ------------------------------------------------------------- */
volatile uint8_t  stream_on             = 0U;
volatile uint32_t stream_seq            = 0U;
volatile uint32_t stream_overflow_count = 0U;  /**< frames dropped, ring full */

/* --- UART link statistics -------------------------------------------------- */
volatile uint32_t uart_rx_cmd_count     = 0U;
volatile uint32_t uart_rx_bad_chk_count = 0U;
volatile uint32_t uart_rx_restart_count = 0U;
volatile uint32_t uart_err_count        = 0U;
volatile uint32_t uart_tx_err_count     = 0U;
volatile uint32_t uart_ack_drop_count   = 0U;
volatile uint8_t  boot_cal_timeout      = 0U;

/* --- Link-loss watchdog ------------------------------------------------------ */
volatile uint32_t last_link_ms          = 0U;  /**< HAL_GetTick() of the last valid command frame (main loop writes) */
volatile uint32_t link_lost_count       = 0U;  /**< all link-loss trips */
volatile uint32_t link_lost_isr_count   = 0U;  /**< of which tripped by the ISR backstop */

/* --- CSS reset marker -------------------------------------------------------- */
volatile uint8_t  boot_after_css_reset  = 0U;  /**< this boot follows a CSS-triggered reset */

/* --- ISR-private control state --------------------------------------------- */
static float    theta_e;            /**< electrical angle [rad] */
static float    state_time_s;       /**< time spent in ALIGN [s] */
static bool     moe_enable_pending; /**< set on ALIGN entry, consumed after CCRs are written */
static volatile bool cal_then_start; /**< MOTOR_START waiting for its offset measurement */
static uint32_t cal_settle;
static uint32_t cal_count;
static uint32_t cal_sum[4];
static float    ramp_anchor_rpm;    /**< ramp is evaluated as anchor +- rate*t (no float stall) */
static uint32_t ramp_ticks;
static float    ramp_last_target;
static float    ramp_last_rate;
static bool     ramp_reanchor = true;
static float    dc_sum[3];
static uint32_t dc_n;
static bool     dc_primed;
static float    cyc_to_us = 1.0f / 170.0f;

/* --- Stream ring (SPSC: ISR produces, main loop consumes) ------------------- */
static proto_stream_frame_t stream_stage;
static uint32_t             stream_sidx;
static proto_stream_frame_t stream_ring[STREAM_RING_LEN];
static volatile uint32_t    stream_head;   /**< written by ISR only */
static volatile uint32_t    stream_tail;   /**< written by main loop only */

/* --- UART buffers (main loop only, plus DMA) -------------------------------- */
static uint8_t          uart_rx_buf[UART_RX_BUF_SIZE];
static uint32_t         uart_rx_rd;
static uint8_t          uart_rx_pkt[sizeof(proto_cmd_frame_t)];
static uint32_t         uart_rx_pkt_len;
static uint8_t          uart_tx_buf[UART_TX_BUF_SIZE];
static volatile uint8_t uart_tx_busy;      /**< set by main, cleared in HAL_UART_TxCpltCallback */
static uint8_t          ack_q_cmd[ACK_QUEUE_LEN];
static uint8_t          ack_q_res[ACK_QUEUE_LEN];
static uint32_t         ack_q_count;
static bool             ident_pending;
static bool             status_pending;
static uint32_t         status_last_ms;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM8_Init(void);
static void MX_ADC1_Init(void);
static void MX_ADC2_Init(void);
static void MX_ADC3_Init(void);
static void MX_ADC4_Init(void);
static void MX_LPUART1_UART_Init(void);
static void MX_CORDIC_Init(void);
/* USER CODE BEGIN PFP */
static void    motor_outputs_off(void);
static void    motor_enter_fault(uint8_t fault_bit);
static void    motor_enter_align(void);
static void    cal_begin(bool then_start);
static void    cal_accumulate(uint32_t ca, uint32_t cb, uint32_t cc, uint32_t cr, bool valid);
static float   ramp_step(float target);
static void    svpwm_write(float Vd_des, float Vq_des, float theta);
static void    motor_step(float ia, float ib, float ic);
static void    stream_capture(float ia, float ib, float ic);
static uint8_t motor_command(uint8_t cmd, float param);
static void    tim8_outputs_enable_moe_off(void);
static void    uart_rx_start(void);
static void    uart_rx_poll(void);
static void    uart_tx_pump(void);
static void    proto_rx_byte(uint8_t b);
static void    proto_handle_cmd(const uint8_t *pkt);
static void    ack_push(uint8_t cmd, uint8_t result);
static bool    motor_link_armed(void);
static void    link_watchdog_poll(void);
static void    bkup_write_enable(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  /* Did the previous run end in a CSS reset? Read after SystemClock_Config on
     purpose: if HSE is still dead we park in Error_Handler and the marker
     stays set, so the next successful boot still reports it. */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_RCC_RTCAPB_CLK_ENABLE();      /* APB clock of the RTC/TAMP register block */
  if (CSS_MARKER_REG == CSS_MARKER_MAGIC)
  {
    bkup_write_enable();              /* PWR_CR1.DBP = 1 */
    CSS_MARKER_REG = 0U;
    HAL_PWR_DisableBkUpAccess();
    boot_after_css_reset = 1U;
  }
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_TIM8_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_ADC3_Init();
  MX_ADC4_Init();
  MX_LPUART1_UART_Init();
  MX_CORDIC_Init();
  /* USER CODE BEGIN 2 */
  /* ---- 0. Outputs off, all legs parked at 50 % ------------------------- */
  __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim8);
  TIM8->CCR1 = CCR_50;
  TIM8->CCR2 = CCR_50;
  TIM8->CCR3 = CCR_50;

  /* ---- 1. DWT cycle counter for ISR timing ------------------------------ */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
  cyc_to_us = 1.0e6f / (float)SystemCoreClock;

  /* ---- 2. ADC calibration (ADCs are still disabled after MX init) ------- */
  if ((HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK) ||
      (HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK) ||
      (HAL_ADCEx_Calibration_Start(&hadc3, ADC_SINGLE_ENDED) != HAL_OK) ||
      (HAL_ADCEx_Calibration_Start(&hadc4, ADC_SINGLE_ENDED) != HAL_OK))
  {
    Error_Handler();
  }
  /* ADEN must not be set until 4 ADC clocks after ADCAL clears. */
  HAL_Delay(1U);

  /* ---- 3. Arm injected conversions (TIM8_TRGO), before TIM8 counts ------ */
  /* Plain (non-IT) starts: HAL_ADCEx_InjectedStart_IT would pick JEOCIE
     from EOCSelection. The interrupt enables are written by hand, BEFORE
     JADSTART is set (RM0440: IER injected bits only while JADSTART = 0);
     the plain start does not touch IER. */
  ADC1->IER = 0U;                 /* shares ADC1_2_IRQn with ADC2: keep silent */
  ADC3->IER = 0U;
  ADC4->IER = 0U;
  ADC2->IER = ADC_IER_JEOSIE;     /* the one and only 40 kHz control interrupt */
  if ((HAL_ADCEx_InjectedStart(&hadc1) != HAL_OK) ||
      (HAL_ADCEx_InjectedStart(&hadc3) != HAL_OK) ||
      (HAL_ADCEx_InjectedStart(&hadc4) != HAL_OK) ||
      (HAL_ADCEx_InjectedStart(&hadc2) != HAL_OK))
  {
    Error_Handler();
  }
  ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
  ADC2->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
  ADC3->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
  ADC4->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
  HAL_NVIC_SetPriority(ADC1_2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(ADC1_2_IRQn);

  /* ---- 4. TIM8: no update interrupt any more; counter keeps running ----- */
  __HAL_TIM_DISABLE_IT(&htim8, TIM_IT_UPDATE);
  HAL_NVIC_DisableIRQ(TIM8_UP_IRQn);
  __HAL_TIM_CLEAR_FLAG(&htim8, TIM_FLAG_UPDATE);
  tim8_outputs_enable_moe_off();  /* CH1-3 + CH1N-3N enabled, MOE = 0, CEN = 1 */

  /* ---- 5. GUI link: RX DMA (circular) ----------------------------------- */
  uart_rx_start();

  /* ---- 6. Zero-current offsets (MOE off) -------------------------------- */
  {
    const uint32_t done0 = cal_done_count;
    const uint32_t t0    = HAL_GetTick();
    __disable_irq();
    if (boot_after_css_reset != 0U)
    {
      motor_enter_fault(FAULT_CSS);   /* GUI sees why we rebooted; outputs stay off */
    }
    cal_begin(false);                 /* offsets are measured even when in FAULT */
    __enable_irq();
    while ((cal_done_count == done0) && ((HAL_GetTick() - t0) < BOOT_CAL_TIMEOUT_MS))
    {
      /* blocking wait for ~26 ms is allowed here only */
    }
    if (cal_done_count == done0)
    {
      boot_cal_timeout = 1U;   /* ADC ISR not running: MOTOR_START can never complete */
    }
  }
  /* State is MOTOR_STOPPED (or MOTOR_FAULT after a CSS reset). Nothing
     switches until MOTOR_START arrives. */
  status_last_ms = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* All modulation work happens in the ADC injected-end ISR (40 kHz).
       The main loop only services the GUI link. */
    uart_rx_poll();
    link_watchdog_poll();             /* after RX, so frames already received count */

    const uint32_t now_ms = HAL_GetTick();
    if ((now_ms - status_last_ms) >= STATUS_PERIOD_MS)
    {
      status_last_ms = now_ms;
      status_pending = true;
    }

    uart_tx_pump();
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV6;
  RCC_OscInitStruct.PLL.PLLN = 85;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enables the Clock Security System
  */
  HAL_RCC_EnableCSS();
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_InjectionConfTypeDef sConfigInjected = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.GainCompensation = 0;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc1, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Injected Channel
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_1;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_1;
  sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_24CYCLES_5;
  sConfigInjected.InjectedSingleDiff = ADC_SINGLE_ENDED;
  sConfigInjected.InjectedOffsetNumber = ADC_OFFSET_NONE;
  sConfigInjected.InjectedOffset = 0;
  sConfigInjected.InjectedNbrOfConversion = 1;
  sConfigInjected.InjectedDiscontinuousConvMode = DISABLE;
  sConfigInjected.AutoInjectedConv = DISABLE;
  sConfigInjected.QueueInjectedContext = DISABLE;
  sConfigInjected.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJEC_T8_TRGO;
  sConfigInjected.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
  sConfigInjected.InjecOversamplingMode = DISABLE;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief ADC2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC2_Init(void)
{

  /* USER CODE BEGIN ADC2_Init 0 */

  /* USER CODE END ADC2_Init 0 */

  ADC_InjectionConfTypeDef sConfigInjected = {0};

  /* USER CODE BEGIN ADC2_Init 1 */

  /* USER CODE END ADC2_Init 1 */

  /** Common config
  */
  hadc2.Instance = ADC2;
  hadc2.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc2.Init.Resolution = ADC_RESOLUTION_12B;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.GainCompensation = 0;
  hadc2.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc2.Init.LowPowerAutoWait = DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.NbrOfConversion = 1;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.DMAContinuousRequests = DISABLE;
  hadc2.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc2.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Injected Channel
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_2;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_1;
  sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_24CYCLES_5;
  sConfigInjected.InjectedSingleDiff = ADC_SINGLE_ENDED;
  sConfigInjected.InjectedOffsetNumber = ADC_OFFSET_NONE;
  sConfigInjected.InjectedOffset = 0;
  sConfigInjected.InjectedNbrOfConversion = 1;
  sConfigInjected.InjectedDiscontinuousConvMode = DISABLE;
  sConfigInjected.AutoInjectedConv = DISABLE;
  sConfigInjected.QueueInjectedContext = DISABLE;
  sConfigInjected.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJEC_T8_TRGO;
  sConfigInjected.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
  sConfigInjected.InjecOversamplingMode = DISABLE;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc2, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */

  /* USER CODE END ADC2_Init 2 */

}

/**
  * @brief ADC3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC3_Init(void)
{

  /* USER CODE BEGIN ADC3_Init 0 */

  /* USER CODE END ADC3_Init 0 */

  ADC_MultiModeTypeDef multimode = {0};
  ADC_InjectionConfTypeDef sConfigInjected = {0};

  /* USER CODE BEGIN ADC3_Init 1 */

  /* USER CODE END ADC3_Init 1 */

  /** Common config
  */
  hadc3.Instance = ADC3;
  hadc3.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc3.Init.Resolution = ADC_RESOLUTION_12B;
  hadc3.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc3.Init.GainCompensation = 0;
  hadc3.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc3.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc3.Init.LowPowerAutoWait = DISABLE;
  hadc3.Init.ContinuousConvMode = DISABLE;
  hadc3.Init.NbrOfConversion = 1;
  hadc3.Init.DiscontinuousConvMode = DISABLE;
  hadc3.Init.DMAContinuousRequests = DISABLE;
  hadc3.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc3.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc3) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the ADC multi-mode
  */
  multimode.Mode = ADC_MODE_INDEPENDENT;
  if (HAL_ADCEx_MultiModeConfigChannel(&hadc3, &multimode) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Injected Channel
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_5;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_1;
  sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_24CYCLES_5;
  sConfigInjected.InjectedSingleDiff = ADC_SINGLE_ENDED;
  sConfigInjected.InjectedOffsetNumber = ADC_OFFSET_NONE;
  sConfigInjected.InjectedOffset = 0;
  sConfigInjected.InjectedNbrOfConversion = 1;
  sConfigInjected.InjectedDiscontinuousConvMode = DISABLE;
  sConfigInjected.AutoInjectedConv = DISABLE;
  sConfigInjected.QueueInjectedContext = DISABLE;
  sConfigInjected.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJEC_T8_TRGO;
  sConfigInjected.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
  sConfigInjected.InjecOversamplingMode = DISABLE;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc3, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC3_Init 2 */

  /* USER CODE END ADC3_Init 2 */

}

/**
  * @brief ADC4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC4_Init(void)
{

  /* USER CODE BEGIN ADC4_Init 0 */

  /* USER CODE END ADC4_Init 0 */

  ADC_InjectionConfTypeDef sConfigInjected = {0};

  /* USER CODE BEGIN ADC4_Init 1 */

  /* USER CODE END ADC4_Init 1 */

  /** Common config
  */
  hadc4.Instance = ADC4;
  hadc4.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc4.Init.Resolution = ADC_RESOLUTION_12B;
  hadc4.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc4.Init.GainCompensation = 0;
  hadc4.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc4.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc4.Init.LowPowerAutoWait = DISABLE;
  hadc4.Init.ContinuousConvMode = DISABLE;
  hadc4.Init.NbrOfConversion = 1;
  hadc4.Init.DiscontinuousConvMode = DISABLE;
  hadc4.Init.DMAContinuousRequests = DISABLE;
  hadc4.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc4.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc4) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Injected Channel
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_3;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_1;
  sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_24CYCLES_5;
  sConfigInjected.InjectedSingleDiff = ADC_SINGLE_ENDED;
  sConfigInjected.InjectedOffsetNumber = ADC_OFFSET_NONE;
  sConfigInjected.InjectedOffset = 0;
  sConfigInjected.InjectedNbrOfConversion = 1;
  sConfigInjected.InjectedDiscontinuousConvMode = DISABLE;
  sConfigInjected.AutoInjectedConv = DISABLE;
  sConfigInjected.QueueInjectedContext = DISABLE;
  sConfigInjected.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJEC_T8_TRGO;
  sConfigInjected.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
  sConfigInjected.InjecOversamplingMode = DISABLE;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc4, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC4_Init 2 */

  /* USER CODE END ADC4_Init 2 */

}

/**
  * @brief CORDIC Initialization Function
  * @param None
  * @retval None
  */
static void MX_CORDIC_Init(void)
{

  /* USER CODE BEGIN CORDIC_Init 0 */

  /* USER CODE END CORDIC_Init 0 */

  /* USER CODE BEGIN CORDIC_Init 1 */

  /* USER CODE END CORDIC_Init 1 */
  hcordic.Instance = CORDIC;
  if (HAL_CORDIC_Init(&hcordic) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CORDIC_Init 2 */

  /* USER CODE END CORDIC_Init 2 */

}

/**
  * @brief LPUART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_LPUART1_UART_Init(void)
{

  /* USER CODE BEGIN LPUART1_Init 0 */

  /* USER CODE END LPUART1_Init 0 */

  /* USER CODE BEGIN LPUART1_Init 1 */

  /* USER CODE END LPUART1_Init 1 */
  hlpuart1.Instance = LPUART1;
  hlpuart1.Init.BaudRate = 8000000;
  hlpuart1.Init.WordLength = UART_WORDLENGTH_8B;
  hlpuart1.Init.StopBits = UART_STOPBITS_1;
  hlpuart1.Init.Parity = UART_PARITY_NONE;
  hlpuart1.Init.Mode = UART_MODE_TX_RX;
  hlpuart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  hlpuart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  hlpuart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  hlpuart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&hlpuart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&hlpuart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&hlpuart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN LPUART1_Init 2 */

  /* USER CODE END LPUART1_Init 2 */

}

/**
  * @brief TIM8 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM8_Init(void)
{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 0;
  htim8.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED3;
  htim8.Init.Period = 4249;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_ENABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_ENABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 191;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.BreakAFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.Break2AFMode = TIM_BREAK_AFMODE_INPUT;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim8, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */

  /* USER CODE END TIM8_Init 2 */
  HAL_TIM_MspPostInit(&htim8);

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMAMUX1_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  /* DMA1_Channel2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* ===========================================================================
 *  Clock Security System
 * ======================================================================== */

/**
 * Set PWR_CR1.DBP (backup-domain write access) and wait until it reads back
 * set, as HAL_RCC_OscConfig does before touching the backup domain.
 * Requires the PWR clock. Bounded: never hangs.
 */
static void bkup_write_enable(void)
{
    HAL_PWR_EnableBkUpAccess();
    for (uint32_t i = 0U; (i < BKUP_DBP_WAIT_LOOPS) && ((PWR->CR1 & PWR_CR1_DBP) == 0U); i++)
    {
    }
}

/**
 * HSE clock failure. Called from NMI_Handler -> HAL_RCC_NMI_IRQHandler (CSSF
 * set). The system clock has already fallen back to HSI (16 MHz), so every
 * timing in this firmware is wrong: stop everything, leave a marker in a
 * TAMP backup register (survives a system reset, not a backup-domain reset)
 * and reset. On the next boot USER CODE SysInit finds the marker and the
 * board starts in MOTOR_FAULT with FAULT_CSS set. Never returns.
 * Register-level only: no HAL calls that could wait on HAL_GetTick().
 */
void HAL_RCC_CSSCallback(void)
{
    /* 1. bridge off (NMI_Handler already did this too) */
    __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim8);
    clock_fault_flag = 1U;
    /* 2. stop the TIM8 counter: no more ADC triggers */
    TIM8->CR1 &= ~TIM_CR1_CEN;
    /* 3. no more control ISRs */
    NVIC_DisableIRQ(ADC1_2_IRQn);
    /* 4. stop UART DMA (RX channel 1, TX channel 2) */
    LPUART1->CR3 &= ~(USART_CR3_DMAT | USART_CR3_DMAR);
    DMA1_Channel1->CCR &= ~DMA_CCR_EN;
    DMA1_Channel2->CCR &= ~DMA_CCR_EN;
    /* 5. "reset caused by CSS" marker in TAMP->BKP0R:
          PWR clock (DBP lives in PWR_CR1) + RTCAPB clock (TAMP register
          interface) + DBP = 1 (backup domain write access). */
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_RCC_RTCAPB_CLK_ENABLE();
    bkup_write_enable();
    CSS_MARKER_REG = CSS_MARKER_MAGIC;
    (void)CSS_MARKER_REG;             /* read back: write has reached TAMP */
    /* 6. clear CSSF (HAL would do it after we return; we never return) */
    __HAL_RCC_CLEAR_IT(RCC_IT_CSS);
    NVIC_SystemReset();
}

/* ===========================================================================
 *  TIM8 output stage
 * ======================================================================== */

/**
 * Enable CH1..3 and CH1N..3N and start the counter WITHOUT ever setting MOE.
 * HAL_TIM_PWM_Start()/HAL_TIMEx_PWMN_Start() set MOE inside the first call,
 * which would let the legs switch for a few microseconds before it could be
 * cleared again. With MOE = 0 and OSSI = 1 the enabled outputs are driven to
 * their idle (RESET) level, i.e. all six switches off.
 */
static void tim8_outputs_enable_moe_off(void)
{
    __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim8);
    TIM8->CCER |= (TIM_CCER_CC1E | TIM_CCER_CC1NE |
                   TIM_CCER_CC2E | TIM_CCER_CC2NE |
                   TIM_CCER_CC3E | TIM_CCER_CC3NE);
    TIM_CHANNEL_STATE_SET(&htim8, TIM_CHANNEL_1, HAL_TIM_CHANNEL_STATE_BUSY);
    TIM_CHANNEL_STATE_SET(&htim8, TIM_CHANNEL_2, HAL_TIM_CHANNEL_STATE_BUSY);
    TIM_CHANNEL_STATE_SET(&htim8, TIM_CHANNEL_3, HAL_TIM_CHANNEL_STATE_BUSY);
    TIM_CHANNEL_N_STATE_SET(&htim8, TIM_CHANNEL_1, HAL_TIM_CHANNEL_STATE_BUSY);
    TIM_CHANNEL_N_STATE_SET(&htim8, TIM_CHANNEL_2, HAL_TIM_CHANNEL_STATE_BUSY);
    TIM_CHANNEL_N_STATE_SET(&htim8, TIM_CHANNEL_3, HAL_TIM_CHANNEL_STATE_BUSY);
    __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim8);
    __HAL_TIM_ENABLE(&htim8);       /* CEN: TRGO now triggers the ADCs at 40 kHz */
}

/** Kill the bridge and park all legs at 50 %. Safe from any context. */
static void motor_outputs_off(void)
{
    __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim8);
    moe_enable_pending = false;
    TIM8->CCR1 = CCR_50;
    TIM8->CCR2 = CCR_50;
    TIM8->CCR3 = CCR_50;
}

/* ===========================================================================
 *  Motor state machine helpers (ISR context, or main with IRQs disabled)
 * ======================================================================== */

static void motor_enter_fault(uint8_t fault_bit)
{
    motor_outputs_off();
    fault_flags |= fault_bit;
    motor_state = MOTOR_FAULT;
    cal_then_start = false;
    speed_applied_rpm = 0.0f;
}

static void motor_enter_align(void)
{
    theta_e = 0.0f;
    state_time_s = 0.0f;
    speed_applied_rpm = 0.0f;
    ramp_reanchor = true;
    dc_primed = false;
    ol_run_time = 0.0f;
    motor_state = MOTOR_ALIGN;
    moe_enable_pending = true;   /* MOE is set in motor_step() after the CCRs */
}

static void cal_begin(bool then_start)
{
    cal_settle = OFFSET_SETTLE_SAMPLES;
    cal_count = 0U;
    cal_sum[0] = 0U;
    cal_sum[1] = 0U;
    cal_sum[2] = 0U;
    cal_sum[3] = 0U;
    cal_then_start = then_start;
    cal_busy = 1U;
}

/** One offset-measurement sample. Only ever runs while MOE = 0 (STOPPED). */
static void cal_accumulate(uint32_t ca, uint32_t cb, uint32_t cc, uint32_t cr, bool valid)
{
    if (cal_settle > 0U)
    {
        cal_settle--;
        return;
    }
    if (!valid)
    {
        return;   /* stale data from an ADC that was not ready */
    }
    cal_sum[0] += ca;
    cal_sum[1] += cb;
    cal_sum[2] += cc;
    cal_sum[3] += cr;
    if (++cal_count >= OFFSET_SAMPLES)
    {
        const float inv_n = 1.0f / (float)OFFSET_SAMPLES;
        off_a   = (float)cal_sum[0] * inv_n;
        off_b   = (float)cal_sum[1] * inv_n;
        off_c   = (float)cal_sum[2] * inv_n;
        off_ref = (float)cal_sum[3] * inv_n;
        offsets_valid = 1U;
        cal_busy = 0U;
        cal_done_count++;
        if (cal_then_start && (motor_state == MOTOR_STOPPED))
        {
            motor_enter_align();
        }
        cal_then_start = false;
    }
}

/**
 * Move speed_applied_rpm toward target at ramp_rpm_per_s. Evaluated as
 * anchor +- rate * (ticks * dt) instead of accumulating rate*dt every tick:
 * at 25 us a small step (e.g. 20 rpm/s -> 5e-4 rpm) is below half an ULP of
 * a large speed and a plain float accumulator would stall. Snaps exactly onto
 * the target so that speed_applied == speed_ref selects RUN.
 */
static float ramp_step(float target)
{
    const float rate = ramp_rpm_per_s;
    float spd = speed_applied_rpm;

    if (ramp_reanchor || (target != ramp_last_target) || (rate != ramp_last_rate))
    {
        ramp_reanchor    = false;
        ramp_anchor_rpm  = spd;
        ramp_ticks       = 0U;
        ramp_last_target = target;
        ramp_last_rate   = rate;
    }

    if (spd != target)
    {
        if (ramp_ticks < 0xFFFFFFFFU) { ramp_ticks++; }
        const float delta = rate * ((float)ramp_ticks * CONTROL_DT);
        if (target > ramp_anchor_rpm)
        {
            spd = ramp_anchor_rpm + delta;
            if (spd > target) { spd = target; }
        }
        else
        {
            spd = ramp_anchor_rpm - delta;
            if (spd < target) { spd = target; }
        }
    }
    speed_applied_rpm = spd;
    return spd;
}

/**
 * Turn one normalised leg reference (-1..+1, where +-1 is +-VDC/2) into a
 * center-aligned compare value. This replaces the triangleWave() comparator
 * of PWM_generator_3phase: the timer's up/down counter *is* the carrier, so
 * the software only has to place the crossing point.
 *   duty = (ARR/2) * (1 + m)   ->  m = 0 gives 50%
 */
static inline uint32_t leg_compare(float m)
{
    if (m >  1.0f) { m =  1.0f; }
    if (m < -1.0f) { m = -1.0f; }
    return (uint32_t)(((float)ARR_VAL * 0.5f) * (1.0f + m));
}

/** Inverse Park + inverse Clarke + min-max zero sequence -> CCR1..3 (unchanged math). */
static void svpwm_write(float Vd_des, float Vq_des, float theta)
{
    /* --- Ters Park (dq -> alpha/beta) ------------------------------------ */
    float sin_t = sinf(theta);
    float cos_t = cosf(theta);

    float v_alpha = Vd_des * cos_t - Vq_des * sin_t;
    float v_beta  = Vd_des * sin_t + Vq_des * cos_t;

    /* --- Ters Clarke (alpha/beta -> abc) --------------------------------- */
    float ref_a = v_alpha;
    float ref_b = -0.5f * v_alpha + SQRT3_OVER_2 * v_beta;
    float ref_c = -0.5f * v_alpha - SQRT3_OVER_2 * v_beta;

    /* --- Min-max sifir bileseni enjeksiyonu (SPWM -> SVPWM) -------------- */
    float v_max_ph = ref_a;
    if (ref_b > v_max_ph) { v_max_ph = ref_b; }
    if (ref_c > v_max_ph) { v_max_ph = ref_c; }

    float v_min_ph = ref_a;
    if (ref_b < v_min_ph) { v_min_ph = ref_b; }
    if (ref_c < v_min_ph) { v_min_ph = ref_c; }

    float v_offset = -0.5f * (v_max_ph + v_min_ph);

    /* --- +-1 araligina normalize et -------------------------------------- */
    /* Bir bacak +-VDC/2 salinir, bu yuzden bolen de VDC/2 olmalidir. */
    const float inv_v_half = MODULATION_INDEX / (VDC * 0.5f);

    float m_a = (ref_a + v_offset) * inv_v_half;
    float m_b = (ref_b + v_offset) * inv_v_half;
    float m_c = (ref_c + v_offset) * inv_v_half;

    /* --- Tasiyici karsilastirmasi (donanimda) ---------------------------- */
    TIM8->CCR1 = leg_compare(m_a);
    TIM8->CCR2 = leg_compare(m_b);
    TIM8->CCR3 = leg_compare(m_c);
}

/**
 * Acik cevrim (V/f) uc fazli surus, ADC ISR'inden CONTROL_RATE hizinda.
 *   STOPPED  : MOE = 0, bacaklar %50
 *   ALIGN    : theta = 0, d-ekseninde V_ALIGN, T_ALIGN_S boyunca
 *   RAMP/RUN : speed_applied -> speed_ref_rpm, ramp_rpm_per_s ile
 *   STOPPING : speed_applied -> 0, sonra MOE = 0 -> STOPPED
 *   FAULT    : MOE = 0, sadece CLEAR_FAULT cikarir
 */
static void motor_step(float ia, float ib, float ic)
{
    const uint8_t st = motor_state;
    float Vd_des = 0.0f;
    float Vq_des = 0.0f;
    float v_amp = 0.0f;
    float omega_ref = 0.0f;
    bool  modulate = false;
    bool  rotating = false;
    bool  wrapped = false;

    switch (st)
    {
        case MOTOR_ALIGN:
            state_time_s += CONTROL_DT;
            ol_run_time  += CONTROL_DT;
            theta_e = 0.0f;               /* hizalama sirasinda aci sabit */
            Vd_des  = V_ALIGN;            /* rotoru d-eksenine cek */
            Vq_des  = 0.0f;
            v_amp   = V_ALIGN;
            modulate = true;
            if (state_time_s >= T_ALIGN_S)
            {
                speed_applied_rpm = 0.0f;
                ramp_reanchor = true;
                motor_state = (speed_ref_rpm == 0.0f) ? MOTOR_RUN : MOTOR_RAMP;
            }
            break;

        case MOTOR_RAMP:
        case MOTOR_RUN:
        case MOTOR_STOPPING:
        {
            ol_run_time += CONTROL_DT;
            const float target = (st == MOTOR_STOPPING) ? 0.0f : speed_ref_rpm;
            const float spd = ramp_step(target);

            if (st == MOTOR_STOPPING)
            {
                if (spd == 0.0f)
                {
                    motor_outputs_off();
                    motor_state = MOTOR_STOPPED;
                    break;
                }
            }
            else
            {
                motor_state = (spd == target) ? MOTOR_RUN : MOTOR_RAMP;
            }

            /* --- Senkron aci integrasyonu ------------------------------- */
            omega_ref = spd * RPM_TO_RAD_S;
            const float omega_e_ref = POLE_PAIRS * omega_ref;
            theta_e += omega_e_ref * CONTROL_DT;
            if (theta_e >= TWO_PI)    { theta_e -= TWO_PI; wrapped = true; }
            else if (theta_e < 0.0f)  { theta_e += TWO_PI; wrapped = true; }
            if (!((theta_e >= 0.0f) && (theta_e < TWO_PI)))
            {
                /* more than one turn per tick (unclamped speed ref): bounded wrap */
                theta_e -= TWO_PI * floorf(theta_e * INV_TWO_PI);
                if (!((theta_e >= 0.0f) && (theta_e < TWO_PI))) { theta_e = 0.0f; }
                wrapped = true;
            }

            /* --- V/f profili: genlik elektriksel hizla dogrusal ---------- */
            v_amp = K_VF * fabsf(omega_e_ref) + V_BOOST;
            if (v_amp > V_MAX) { v_amp = V_MAX; }
            Vd_des = 0.0f;                /* saf q-ekseni surusu */
            Vq_des = v_amp;
            modulate = true;
            rotating = (spd != 0.0f);
            break;
        }

        case MOTOR_STOPPED:
        case MOTOR_FAULT:
        default:
            motor_outputs_off();          /* re-asserted every tick */
            speed_applied_rpm = 0.0f;
            theta_e = 0.0f;
            break;
    }

    if (modulate)
    {
        svpwm_write(Vd_des, Vq_des, theta_e);
        if (moe_enable_pending)
        {
            /* The single place where MOE is ever set: first ALIGN tick after
               the MOTOR_START offset measurement. */
            moe_enable_pending = false;
            TIM8->BDTR |= TIM_BDTR_MOE;
            if (clock_fault_flag != 0U)
            {
                /* CSS NMI may have hit inside the read-modify-write above */
                __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim8);
            }
        }
    }

    /* --- Debug: DC average of each phase over one electrical period ------- */
    if (rotating)
    {
        if (wrapped)
        {
            if (dc_primed && (dc_n > 0U))
            {
                const float inv_n = 1.0f / (float)dc_n;
                dc_avg_a = dc_sum[0] * inv_n;
                dc_avg_b = dc_sum[1] * inv_n;
                dc_avg_c = dc_sum[2] * inv_n;
            }
            dc_primed = true;             /* start of a full period */
            dc_sum[0] = 0.0f;
            dc_sum[1] = 0.0f;
            dc_sum[2] = 0.0f;
            dc_n = 0U;
        }
        if (dc_primed)
        {
            dc_sum[0] += ia;
            dc_sum[1] += ib;
            dc_sum[2] += ic;
            dc_n++;
        }
    }
    else
    {
        dc_primed = false;
        dc_n = 0U;
    }

    /* --- Debug icin disari ver ------------------------------------------- */
    ol_theta_e   = theta_e;
    ol_omega_ref = omega_ref;
    ol_rpm       = omega_ref * RAD_S_TO_RPM;
    ol_v_amp     = v_amp;
}

/** Amps -> mA as int16, rounded, saturated to +-32767 in float first. */
static inline int16_t amps_to_ma(float amps)
{
    const float ma = amps * 1000.0f;
    if (ma >=  32767.0f) { return  32767; }
    if (ma <= -32767.0f) { return -32767; }
    return (int16_t)((ma >= 0.0f) ? (ma + 0.5f) : (ma - 0.5f));
}

/** Collect 8 samples, then publish one STREAM frame into the SPSC ring. */
static void stream_capture(float ia, float ib, float ic)
{
    if (stream_on == 0U)
    {
        stream_sidx = 0U;
        return;
    }
    stream_stage.cur[stream_sidx][0] = amps_to_ma(ia);
    stream_stage.cur[stream_sidx][1] = amps_to_ma(ib);
    stream_stage.cur[stream_sidx][2] = amps_to_ma(ic);
    if (++stream_sidx >= PROTO_STREAM_SAMPLES)
    {
        stream_sidx = 0U;
        const uint32_t seq = stream_seq;
        stream_seq = seq + 1U;            /* also counts dropped frames */
        stream_stage.seq = seq;
        const uint32_t head = stream_head;
        if ((head - stream_tail) < STREAM_RING_LEN)
        {
            stream_ring[head & (STREAM_RING_LEN - 1U)] = stream_stage;
            __DMB();                      /* frame contents before the index */
            stream_head = head + 1U;
        }
        else
        {
            stream_overflow_count++;
        }
    }
}

/* ===========================================================================
 *  40 kHz ADC ISR: called from ADC1_2_IRQHandler (stm32g4xx_it.c), which
 *  returns right after, so HAL_ADC_IRQHandler never runs.
 * ======================================================================== */
void Control_AdcIsr(void)
{
    const uint32_t t_start = DWT->CYCCNT;

    /* ---- 1. Source: ADC2 JEOS is the only enabled ADC interrupt --------- */
    if ((ADC2->ISR & ADC_ISR_JEOS) == 0U)
    {
        adc_spurious_irq_count++;
        return;
    }
    ADC2->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;      /* w1c */

    /* ---- 2. ADC1/3/4 share trigger, clock and sample time: bounded wait -- */
    bool adc_ready = false;
    for (uint32_t spin = 0U; spin < ADC_SYNC_SPIN_MAX; spin++)
    {
        if (((ADC1->ISR & ADC_ISR_JEOS) != 0U) &&
            ((ADC3->ISR & ADC_ISR_JEOS) != 0U) &&
            ((ADC4->ISR & ADC_ISR_JEOS) != 0U))
        {
            adc_ready = true;
            break;
        }
    }
    const uint32_t code_a = ADC1->JDR1;
    const uint32_t code_b = ADC2->JDR1;
    const uint32_t code_c = ADC3->JDR1;
    const uint32_t code_r = ADC4->JDR1;
    ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
    ADC3->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
    ADC4->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC;
    if (!adc_ready)
    {
        fault_flags |= FAULT_ADC_OVERRUN;           /* non-fatal */
        adc_sync_miss_count++;
    }

    /* ---- 3. Currents ----------------------------------------------------- */
    const float fa = (float)code_a;
    const float fb = (float)code_b;
    const float fc = (float)code_c;
    const float fr = (float)code_r;
    const float oa = off_a;
    const float ob = off_b;
    const float oc = off_c;
    const float orf = off_ref;

    /* primary: i_x = ((code_x - code_ref) - (off_x - off_ref)) * K */
    const float ia = ((fa - fr) - (oa - orf)) * I_K_A_PER_LSB;
    const float ib = ((fb - fr) - (ob - orf)) * I_K_A_PER_LSB;
    const float ic = ((fc - fr) - (oc - orf)) * I_K_A_PER_LSB;

    /* debug variants */
    const float ra = (fa - oa) * I_K_A_PER_LSB;
    const float rb = (fb - ob) * I_K_A_PER_LSB;
    const float rc = (fc - oc) * I_K_A_PER_LSB;
    const float cm = (ra + rb + rc) * (1.0f / 3.0f);

    adc_code_a = (uint16_t)code_a;
    adc_code_b = (uint16_t)code_b;
    adc_code_c = (uint16_t)code_c;
    vref_code  = (uint16_t)code_r;
    i_a = ia;
    i_b = ib;
    i_c = ic;
    i_sum = ia + ib + ic;
    i_raw_a = ra;
    i_raw_b = rb;
    i_raw_c = rc;
    i_cm_a = ra - cm;
    i_cm_b = rb - cm;
    i_cm_c = rc - cm;

    /* ---- 4. Protection --------------------------------------------------- */
    if (clock_fault_flag != 0U)
    {
        motor_enter_fault(FAULT_CSS);
    }
    if ((offsets_valid != 0U) && (cal_busy == 0U) &&
        ((fabsf(ia) > OC_LIMIT_A) || (fabsf(ib) > OC_LIMIT_A) || (fabsf(ic) > OC_LIMIT_A)))
    {
        oc_trip_count++;
        motor_enter_fault(FAULT_OVERCURRENT);
    }
    /* Link-loss backstop: normally the main loop trips at LINK_TIMEOUT_MS.
       This one fires only if the main loop itself has stalled. uwTick is the
       SysTick counter behind HAL_GetTick() (read directly: no HAL call). */
    if (motor_link_armed() && ((uwTick - last_link_ms) > LINK_ISR_BACKSTOP_MS))
    {
        link_lost_isr_count++;
        link_lost_count++;
        motor_enter_fault(FAULT_LINK_LOST);
    }

    /* ---- 5. Offset measurement ------------------------------------------- */
    if (cal_busy != 0U)
    {
        cal_accumulate(code_a, code_b, code_c, code_r, adc_ready);
    }

    /* ---- 6. State machine + V/f modulation ------------------------------- */
    motor_step(ia, ib, ic);

    /* ---- 7. Streaming ---------------------------------------------------- */
    stream_capture(ia, ib, ic);

    /* ---- 8. ISR timing --------------------------------------------------- */
    const float t_us = (float)(DWT->CYCCNT - t_start) * cyc_to_us;
    isr_time_us = t_us;
    if (t_us > isr_time_max_us)
    {
        isr_time_max_us = t_us;
    }
    if (t_us > ISR_PERIOD_US)
    {
        fault_flags |= FAULT_ADC_OVERRUN;           /* non-fatal */
        isr_overrun_count++;
    }
    isr_count++;
}

/* ===========================================================================
 *  Command application (main loop). Runs with interrupts disabled so the ISR
 *  never sees a half-applied command and the ACK result is exact.
 * ======================================================================== */
static uint8_t motor_command(uint8_t cmd, float param)
{
    uint8_t res = ACK_REJECTED;

    __disable_irq();
    const uint8_t st = motor_state;
    switch (cmd)
    {
        case CMD_MOTOR_START:
            /* Only from STOPPED: fresh offsets (MOE off), then ALIGN (ISR). */
            if ((st == MOTOR_STOPPED) && (cal_busy == 0U))
            {
                last_link_ms = HAL_GetTick();   /* watchdog arms now, fresh */
                cal_begin(true);
                res = ACK_OK;
            }
            break;

        case CMD_MOTOR_STOP:
            if (st == MOTOR_ALIGN)
            {
                motor_outputs_off();
                speed_applied_rpm = 0.0f;
                motor_state = MOTOR_STOPPED;
                res = ACK_OK;
            }
            else if ((st == MOTOR_RAMP) || (st == MOTOR_RUN))
            {
                ramp_reanchor = true;
                motor_state = MOTOR_STOPPING;
                res = ACK_OK;
            }
            else if ((st == MOTOR_STOPPING) || (st == MOTOR_STOPPED))
            {
                cal_then_start = false;   /* cancels a MOTOR_START still measuring offsets */
                res = ACK_OK;
            }
            break;

        case CMD_E_STOP:
            motor_outputs_off();
            cal_then_start = false;
            if (st != MOTOR_FAULT)
            {
                speed_applied_rpm = 0.0f;
                motor_state = MOTOR_STOPPED;
            }
            res = ACK_OK;
            break;

        case CMD_SET_SPEED:
            if (isfinite(param))
            {
                speed_ref_rpm = param;    /* no clamp, negative = reverse */
                res = ACK_OK;
            }
            break;

        case CMD_SET_RAMP:
            if (isfinite(param) && (param > 0.0f))
            {
                ramp_rpm_per_s = param;
                res = ACK_OK;
            }
            break;

        case CMD_RECAL:
            if ((st == MOTOR_STOPPED) && (cal_busy == 0U))
            {
                cal_begin(false);
                res = ACK_OK;
            }
            break;

        case CMD_CLEAR_FAULT:
            /* A CSS in THIS boot (clock_fault_flag) cannot be cleared; in
               practice the CSS callback resets the MCU first. FAULT_CSS
               restored from the backup-register marker after such a reset
               is clearable: the live condition is gone. */
            if (clock_fault_flag == 0U)
            {
                fault_flags = 0U;
                isr_time_max_us = 0.0f;
                adc_sync_miss_count = 0U;
                isr_overrun_count = 0U;
                if (st == MOTOR_FAULT)
                {
                    motor_outputs_off();
                    motor_state = MOTOR_STOPPED;
                }
                res = ACK_OK;
            }
            break;

        default:
            res = ACK_BAD_FRAME;
            break;
    }
    __enable_irq();
    return res;
}

/* ===========================================================================
 *  GUI link: protocol framing
 * ======================================================================== */

/** Sum of bytes [2 .. len-2] (everything after sync, before the checksum). */
static uint8_t proto_checksum(const uint8_t *frame, uint32_t len)
{
    uint32_t sum = 0U;
    for (uint32_t i = 2U; i < (len - 1U); i++)
    {
        sum += frame[i];
    }
    return (uint8_t)(sum & 0xFFU);
}

static uint32_t build_ack(uint8_t *dst, uint8_t cmd, uint8_t result)
{
    proto_ack_frame_t f;
    f.sync0  = PROTO_SYNC0;
    f.sync1  = PROTO_SYNC1_ACK;
    f.cmd    = cmd;
    f.result = result;
    f.chk    = 0U;
    memcpy(dst, &f, sizeof(f));
    dst[sizeof(f) - 1U] = proto_checksum(dst, sizeof(f));
    return sizeof(f);
}

static uint32_t build_ident(uint8_t *dst)
{
    proto_ident_frame_t f;
    memset(&f, 0, sizeof(f));
    f.sync0 = PROTO_SYNC0;
    f.sync1 = PROTO_SYNC1_IDENT;
    memcpy(f.id, PROTO_IDENT_STRING, sizeof(PROTO_IDENT_STRING) - 1U);
    memcpy(dst, &f, sizeof(f));
    dst[sizeof(f) - 1U] = proto_checksum(dst, sizeof(f));
    return sizeof(f);
}

static uint32_t build_status(uint8_t *dst)
{
    proto_status_frame_t f;
    f.sync0 = PROTO_SYNC0;
    f.sync1 = PROTO_SYNC1_STATUS;
    f.timestamp_ms = HAL_GetTick();
    f.reserved = 0U;
    f.stream_on = stream_on;

    __disable_irq();                 /* consistent snapshot of ISR-owned state */
    f.motor_state       = motor_state;
    f.fault_flags       = fault_flags;
    f.speed_ref_rpm     = speed_ref_rpm;
    f.speed_applied_rpm = speed_applied_rpm;
    f.ramp_rpm_per_s    = ramp_rpm_per_s;
    f.v_amp             = ol_v_amp;
    f.isr_time_us       = isr_time_us;
    f.isr_time_max_us   = isr_time_max_us;
    f.offsets[0]        = off_a;
    f.offsets[1]        = off_b;
    f.offsets[2]        = off_c;
    f.offsets[3]        = off_ref;
    __enable_irq();

    f.chk = 0U;
    memcpy(dst, &f, sizeof(f));
    dst[sizeof(f) - 1U] = proto_checksum(dst, sizeof(f));
    return sizeof(f);
}

static void ack_push(uint8_t cmd, uint8_t result)
{
    if (ack_q_count < ACK_QUEUE_LEN)
    {
        ack_q_cmd[ack_q_count] = cmd;
        ack_q_res[ack_q_count] = result;
        ack_q_count++;
    }
    else
    {
        uart_ack_drop_count++;
    }
}

/** One complete, sync-matched 8-byte command frame. */
static void proto_handle_cmd(const uint8_t *pkt)
{
    const uint8_t cmd = pkt[2];

    if (proto_checksum(pkt, sizeof(proto_cmd_frame_t)) != pkt[sizeof(proto_cmd_frame_t) - 1U])
    {
        uart_rx_bad_chk_count++;
        ack_push(cmd, ACK_BAD_FRAME);
        return;
    }

    /* Any frame with a valid checksum (known command or not) proves the link. */
    last_link_ms = HAL_GetTick();

    float param;
    memcpy(&param, &pkt[3], sizeof(param));
    uart_rx_cmd_count++;

    uint8_t res;
    switch (cmd)
    {
        case CMD_PING:
            ack_push(cmd, ACK_OK);
            ident_pending = true;
            return;

        case CMD_HEARTBEAT:
            res = ACK_OK;                /* refresh above is all it does */
            break;

        case CMD_STREAM_START:
            stream_on = 1U;
            res = ACK_OK;
            break;

        case CMD_STREAM_STOP:
            stream_on = 0U;              /* ISR produces nothing after this store */
            __DMB();
            stream_tail = stream_head;   /* drop frames still queued */
            res = ACK_OK;
            break;

        case CMD_MOTOR_START:
        case CMD_MOTOR_STOP:
        case CMD_E_STOP:
        case CMD_SET_SPEED:
        case CMD_SET_RAMP:
        case CMD_RECAL:
        case CMD_CLEAR_FAULT:
            res = motor_command(cmd, param);
            break;

        default:
            res = ACK_BAD_FRAME;         /* unknown command code */
            break;
    }
    ack_push(cmd, res);
}

/** Byte-wise receiver: resyncs on 0xA5 0xC3, then collects 6 more bytes. */
static void proto_rx_byte(uint8_t b)
{
    if (uart_rx_pkt_len == 0U)
    {
        if (b == PROTO_SYNC0) { uart_rx_pkt[uart_rx_pkt_len++] = b; }
        return;
    }
    if (uart_rx_pkt_len == 1U)
    {
        if (b == PROTO_SYNC1_CMD)  { uart_rx_pkt[uart_rx_pkt_len++] = b; }
        else if (b != PROTO_SYNC0) { uart_rx_pkt_len = 0U; }
        /* b == 0xA5: stay, it may be the real sync0 */
        return;
    }
    uart_rx_pkt[uart_rx_pkt_len++] = b;
    if (uart_rx_pkt_len >= sizeof(proto_cmd_frame_t))
    {
        uart_rx_pkt_len = 0U;
        proto_handle_cmd(uart_rx_pkt);
    }
}

/* ===========================================================================
 *  GUI link: UART DMA plumbing (main loop)
 * ======================================================================== */

static void uart_rx_start(void)
{
    uart_rx_rd = 0U;
    uart_rx_pkt_len = 0U;
    if (HAL_UART_Receive_DMA(&hlpuart1, uart_rx_buf, (uint16_t)UART_RX_BUF_SIZE) != HAL_OK)
    {
        uart_err_count++;            /* retried from uart_rx_poll() */
    }
}

static void uart_rx_poll(void)
{
    /* Any UART error with DMAR set aborts reception in HAL_UART_IRQHandler:
       restart it here so E_STOP etc. are never lost for good. */
    if (hlpuart1.RxState != HAL_UART_STATE_BUSY_RX)
    {
        uart_rx_restart_count++;
        uart_rx_start();
        return;
    }

    uint32_t wr = UART_RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(hlpuart1.hdmarx);
    if (wr >= UART_RX_BUF_SIZE)
    {
        wr = 0U;
    }
    __DMB();                         /* read the counter before the data */
    while (uart_rx_rd != wr)
    {
        proto_rx_byte(uart_rx_buf[uart_rx_rd]);
        uart_rx_rd = (uart_rx_rd + 1U) & (UART_RX_BUF_SIZE - 1U);
    }
}

/**
 * Start one TX DMA burst when the UART is idle. Priority: ACKs, IDENT,
 * STATUS, then as many STREAM frames as fit. Everything is copied into
 * uart_tx_buf, which is never touched while the DMA is in flight; ring
 * slots are released as soon as they are copied.
 */
static void uart_tx_pump(void)
{
    if (uart_tx_busy != 0U)
    {
        if (hlpuart1.gState != HAL_UART_STATE_READY)
        {
            return;                  /* transfer in flight */
        }
        uart_tx_busy = 0U;           /* TX aborted by an error path: recover */
    }

    uint32_t n = 0U;
    for (uint32_t i = 0U; i < ack_q_count; i++)
    {
        n += build_ack(&uart_tx_buf[n], ack_q_cmd[i], ack_q_res[i]);
    }
    ack_q_count = 0U;

    if (ident_pending)
    {
        n += build_ident(&uart_tx_buf[n]);
        ident_pending = false;
    }
    if (status_pending)
    {
        n += build_status(&uart_tx_buf[n]);
        status_pending = false;
    }

    const uint32_t head = stream_head;
    __DMB();                         /* index before the frame contents */
    uint32_t tail = stream_tail;
    while ((tail != head) && ((n + sizeof(proto_stream_frame_t)) <= UART_TX_BUF_SIZE))
    {
        uint8_t *f = &uart_tx_buf[n];
        memcpy(f, &stream_ring[tail & (STREAM_RING_LEN - 1U)], sizeof(proto_stream_frame_t));
        f[0] = PROTO_SYNC0;
        f[1] = PROTO_SYNC1_STREAM;
        f[sizeof(proto_stream_frame_t) - 1U] = proto_checksum(f, sizeof(proto_stream_frame_t));
        n += sizeof(proto_stream_frame_t);
        tail++;
    }
    __DMB();                         /* copies done before the slots are released */
    stream_tail = tail;

    if (n == 0U)
    {
        return;
    }
    uart_tx_busy = 1U;
    if (HAL_UART_Transmit_DMA(&hlpuart1, uart_tx_buf, (uint16_t)n) != HAL_OK)
    {
        uart_tx_busy = 0U;
        uart_tx_err_count++;
    }
}

/* ===========================================================================
 *  Link-loss watchdog
 * ======================================================================== */

/**
 * Armed while the bridge is (or is about to be) energised: ALIGN, RAMP, RUN,
 * STOPPING, or a MOTOR_START waiting for its offset measurement.
 * Never armed in plain STOPPED or FAULT, so the board can idle without a GUI.
 * Call from the ISR or with interrupts disabled for a race-free answer.
 */
static bool motor_link_armed(void)
{
    const uint8_t st = motor_state;
    return (st == MOTOR_ALIGN) || (st == MOTOR_RAMP) || (st == MOTOR_RUN) ||
           (st == MOTOR_STOPPING) ||
           ((st == MOTOR_STOPPED) && (cal_busy != 0U) && cal_then_start);
}

/**
 * Main-loop check. The cheap pre-checks run with interrupts enabled; the
 * decision is re-evaluated and applied with interrupts disabled, exactly
 * like motor_command(), so the ISR never sees a half-applied trip and a
 * state change by the ISR in between (e.g. STOPPING -> STOPPED) is honoured.
 */
static void link_watchdog_poll(void)
{
    if ((HAL_GetTick() - last_link_ms) <= LINK_TIMEOUT_MS)
    {
        return;
    }
    if (!motor_link_armed())
    {
        return;
    }
    __disable_irq();
    if (motor_link_armed() && ((HAL_GetTick() - last_link_ms) > LINK_TIMEOUT_MS))
    {
        link_lost_count++;
        motor_enter_fault(FAULT_LINK_LOST);   /* MOE off, pending start cancelled */
    }
    __enable_irq();
}

/** LPUART1 TC after the TX DMA: next burst may start. */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == LPUART1)
    {
        uart_tx_busy = 0U;
    }
}

/** RX errors abort the RX DMA; uart_rx_poll() restarts it. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == LPUART1)
    {
        uart_err_count++;
    }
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
  TIM8->BDTR &= ~TIM_BDTR_MOE;   /* bridge off before parking the CPU */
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
