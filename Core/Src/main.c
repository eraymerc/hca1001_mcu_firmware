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
#define CONTROL_TYPE_OPENLOOP 0   /* V/f open loop (current behaviour) */
#define CONTROL_TYPE_FOC      1   /* field-oriented control: encoderless observer + I/f start-up, runtime HCA */

/** Compile-time control method selection. */
#define CONTROL_TYPE CONTROL_TYPE_OPENLOOP   /* 0 = Open loop (V/f), 1 = FOC */

#if (CONTROL_TYPE != CONTROL_TYPE_OPENLOOP) && (CONTROL_TYPE != CONTROL_TYPE_FOC)
#error "CONTROL_TYPE must be 0 (Open loop) or 1 (FOC)"
#endif

#define ANGLE_MATH_CORDIC_OFF 0   /* sinf/cosf/atan2f (FPU software) */
#define ANGLE_MATH_CORDIC_ON  1   /* hardware CORDIC */

/** Compile-time angle math selection (angle_sincos / angle_atan2_mod / angle_cos). */
#define ANGLE_MATH ANGLE_MATH_CORDIC_ON   /* 0 = software, 1 = CORDIC */

#if (ANGLE_MATH != ANGLE_MATH_CORDIC_OFF) && (ANGLE_MATH != ANGLE_MATH_CORDIC_ON)
#error "ANGLE_MATH must be 0 (software) or 1 (CORDIC)"
#endif

#define ARR_VAL 5666   /* must equal htim8.Init.Period (CubeMX: TIM8 Counter Period) */
#define TIM8_CLK_HZ 170000000.0f
/** TIM8 carrier frequency: 170 MHz / (2*(ARR_VAL+1)) = 14999.1 Hz */
#define SWITCH_RATE (TIM8_CLK_HZ / (2.0f * (float)(ARR_VAL + 1U)))

/* Center-aligned TIM8 raises an update event at both underflow and overflow
   (RepetitionCounter = 0), so the control ISR runs at twice the carrier rate. */
#define CONTROL_RATE  (2.0f * SWITCH_RATE)   // ~30 kHz
#define CONTROL_DT    (1.0f / CONTROL_RATE)  // ~33.3 us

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
/* Iki adimli hizalama: once theta_e = -90 derece, sonra theta_e = 0.
   Tek adimda (theta = 0) rotor d-eksenine ~180 derece elektriksel uzakta
   duruyorsa moment ~sin(180) = 0 olur: kararsiz denge noktasi, rotor
   kipirdamayabilir ve kalkis basarisiz olur. -90 derecedeki ilk adim rotoru
   bu olu noktadan cikarir; ikinci adim 0'a 90 derecelik, tam momentli bir
   cekis yapar. */
#define T_ALIGN1_S        0.5f      /**< 1. adim: theta_e = -pi/2 [s] */
#define T_ALIGN2_S        1.5f      /**< 2. adim: theta_e = 0 [s] */
#define T_ALIGN_S         (T_ALIGN1_S + T_ALIGN2_S)  /**< toplam hizalama suresi [s] */
#define THETA_ALIGN1      (-0.25f * TWO_PI)          /**< -90 derece elektriksel [rad] */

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
#define INV_SQRT3         0.5773502691896258f
#define PI_F              3.14159265358979f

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
#define ISR_PERIOD_US     (1.0e6f / CONTROL_RATE)  /**< ISR period in us (~33.3) */

/* --- GUI link (LPUART1 + DMA) --------------------------------------------- */
#define UART_RX_BUF_SIZE  128U      /**< circular RX DMA buffer, power of two */
#define UART_TX_BUF_SIZE  512U      /**< one DMA burst: control frames + stream frames (4 x 103 B) */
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

/* ===========================================================================
 *  FOC (CONTROL_TYPE_FOC). Harmless defines in open-loop builds.
 * ======================================================================== */
/* --- Motor: MATLAB Case 1 = hover_simulations/FOC_HCA (POLE_PAIRS above) -- */
/* Controller model (decoupling, MTPA). The observer has its own *_HAT set. */
#define MOT_RS            3.1f      /**< stator resistance [ohm] */
#define MOT_LD            15.7e-3f  /**< d inductance [H] */
#define MOT_LQ            19.7e-3f  /**< q inductance [H] */
#define MOT_PSI_M         0.099f    /**< PM flux linkage [Wb] */
#define MOT_J             1.4e-3f   /**< inertia [kg m^2] */
#define MTPA_K            (MOT_PSI_M / (2.0f * (MOT_LQ - MOT_LD)))       /**< 12.375 A */

/* ===========================================================================
 * OBSERVER / START-UP TUNING — to be updated from hover_simulations/FOC_enkodersiz results
 *  Values = hover_simulations/FOC_enkodersiz stage 1 (validated), README
 *  "Firmware tuning block". The FOC implementation mirrors SensorlessFOC,
 *  ActiveFluxObserverPLL and ObserverMonitor of that deck.
 * ======================================================================== */
/* -- Observer model (ActiveFluxObserverPLL) -- */
#define RS_HAT            3.1f        /**< [ohm] */
#define LD_HAT            15.7e-3f    /**< [H] */
#define LQ_HAT            19.7e-3f    /**< [H] */
#define PSIM_HAT          0.099f      /**< [Wb] */
#define OBS_GAMMA         2.5e4f      /**< [1/(Wb^2 s)], lambda = gamma*psim^2 = 245 rad/s */
/* initial state x_hat = (PSIM_HAT, 0) + LQ_HAT*i_ab(0), i.e. theta guess 0 */
/** Age (ticks) of the commanded alpha/beta voltage the observer integrates
 *  over the interval that just ended. The sim applies v* instantly (1 =
 *  "previous tick"); on this hardware the CCRs are preloaded and take effect
 *  one tick after they are written, so the voltage actually applied over
 *  [t(k-1), t(k)] is the one computed two ISRs back (2). Same pairing of v*
 *  and i as the sim; 1 would be a one-tick mispairing (~1.2 deg at 1500 rpm). */
#define OBS_V_DELAY_TICKS 2
/* -- PLL -- */
#define PLL_KP            502.6548f   /**< 2*zeta*wn, wn = 2*pi*40 Hz, zeta = 1 [rad/s] */
#define PLL_KI            63165.47f   /**< wn^2 [rad/s^2] */
/* -- Observer-lost monitor (ObserverMonitor; closed loop incl. handover) -- */
#define OBS_FLUX_LO       0.5f        /**< |eta|/psi_a_ref below -> lost (immediately) */
#define OBS_FLUX_HI       1.5f        /**< |eta|/psi_a_ref above -> lost (immediately) */
#define OBS_EPS_LIM       0.5f        /**< |sin(theta_obs - theta_hat)| ... */
#define OBS_T_PERSIST     0.020f      /**< ... above OBS_EPS_LIM for longer than this [s] -> lost */
/* -- Current loop (Ts = 1/30 kHz, MATLAB rule BW = 2*pi*30000/25) -- */
#define KP_D              118.375f    /**< [V/A] */
#define KP_Q              148.535f    /**< [V/A] */
#define KI_D              23373.45f   /**< [V/(A s)], integrator held in volts */
#define KI_Q              23373.45f   /**< [V/(A s)] */
#define V_LIM             178.979f    /**< M*VDC/sqrt(3), M = 1: |v_dq| limit, proportional scaling */
/* anti-windup: clamping (axis integrator frozen while limited if Ki*e pushes
   further into the limit); decoupling FF: closed loop only, omega_hat_e and
   the MEASURED id/iq in the theta_hat frame */
/* -- Speed loop: SO a = 4 incl. 1/Kt and the PLL in sigma (crossover ~65 rad/s, PM ~75 deg) -- */
#define KP_S              0.14206f    /**< [A s/rad] */
#define KI_S              2.1430f     /**< [A/rad] */
#define KB_S              12.2f       /**< back-calculation [1/s] */
#define I_MAX             6.5f        /**< speed-PI output clamp [A] */
/* -- Start-up (T_ALIGN1_S / T_ALIGN2_S above: 0.5 s at -90 deg, 1.5 s at 0 deg) -- */
#define I_ALIGN           3.0f        /**< alignment d current [A] */
#define T_ALIGN_RISE_S    0.020f      /**< id_ref ramp 0 -> I_ALIGN [s] */
#define ALIGN_Q_OPEN      1           /**< 1: vq = 0 during alignment (only d regulated) */
#define I_IF              3.0f        /**< I/f current on the q axis of theta_f [A] */
#define THETA_IF0         (-0.25f * TWO_PI) /**< theta_f(0) = -90 deg: q axis on the 0 deg align axis */
#define N_HANDOVER_RPM    300.0f      /**< handover when speed reference >= this [rpm] */
#define T_HANDOVER_S      0.050f      /**< id blend id_h -> MTPA, raised cosine [s] */
/* -- Firmware-only (not in the simulation) -- */
#define N_CL_MIN_RPM      (0.8f * N_HANDOVER_RPM)  /**< closed-loop speed reference floor [rpm] */
#define N_COAST_RPM       N_HANDOVER_RPM           /**< STOPPING in closed loop: coast (MOE off) below [rpm] */
/* ======================== end of tuning block ========================== */

/* Names used by the code */
#define FOC_KP_D          KP_D
#define FOC_KP_Q          KP_Q
#define FOC_KI_D          KI_D
#define FOC_KI_Q          KI_Q
#define FOC_V_LIM         V_LIM
#define SPD_KP            KP_S
#define SPD_KI            KI_S
#define SPD_KB            KB_S
#define FOC_I_MAX         I_MAX

/* --- Firmware-only safety checks (not in the simulation) -------------------- */
#define OBS_SPEED_ERR_RPM   400.0f  /**< |omega_hat - omega_ref| implausible ... */
#define OBS_SPEED_ERR_MS    100.0f  /**< ... for longer than this -> observer lost */
#define OBS_ETA_MIN         1.0e-3f /**< |eta| below this: no PLL error update [Wb] */
#define OBS_CORDIC_SCALE    4.0f    /**< ANGLE_MATH ON: eta [Wb] * scale -> CORDIC q1.31 input (clamped +-0.7) */
#define OMEGA_E_HAT_MAX     (TWO_PI * 1000.0f)  /**< PLL output clamp [rad/s el.] */

/* --- HCA (FOC builds, runtime on/off; gain table in USER CODE 4) ----------- */
#define HCA_U_LIM           8.0f    /**< HCA output limit per axis [V] */
#define HCA_SPEED_ERR_RPM   100.0f  /**< enable: |speed error| <= this ... */
#define HCA_HOLD_S          0.05f   /**< ... continuously for this long */
#define HCA_RAMP_PER_S      20.0f   /**< output ramp in and out [1/s] */
#define HCA_NS_MIN          16U     /**< smallest accepted window (fs/fe) */
#define HCA_OVERSAMPLE      2U      /**< HCA_Init(fe, SWITCH_RATE, 2): fs = CONTROL_RATE */
#define HCA_MAX_HARM_FRAC   0.25f   /**< highest channel frequency <= fs/4 (fe <= ~395 Hz, ~5900 rpm) */

/* --- Telemetry --------------------------------------------------------------- */
#define ID_IQ_FILT_TAU_S    0.02f   /**< STATUS id_A / iq_A first-order filter [s] */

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

TIM_HandleTypeDef htim3;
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
volatile uint8_t       align_step   = 0U;    /**< 0 = hizalama yok, 1 = -90 derece, 2 = 0 derece */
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
volatile uint32_t isr_overrun_count = 0U;  /**< ISR took longer than ISR_PERIOD_US */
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

/* --- Control mode telemetry (STATUS V4); stay 0 in open-loop builds --------- */
volatile uint8_t  angle_source          = ANGLE_SRC_ENCODERLESS; /**< written by motor_command (IRQs off) */
volatile uint8_t  hca_request           = 0U;  /**< SET_HCA: written by main (IRQs off), read by ISR */
volatile uint8_t  hca_state             = HCA_ST_OFF;  /**< ISR */
volatile uint8_t  foc_phase             = FOC_PH_NA;   /**< ISR */
volatile float    speed_est_rpm         = 0.0f;  /**< observer speed, mech. rpm (ISR) */
volatile float    id_filt_A             = 0.0f;  /**< filtered id, control frame (ISR) */
volatile float    iq_filt_A             = 0.0f;  /**< filtered iq, control frame (ISR) */
volatile float    tel_id_A              = 0.0f;  /**< latest id [A] */
volatile float    tel_iq_A              = 0.0f;  /**< latest iq [A] */

#if CONTROL_TYPE == CONTROL_TYPE_FOC
/* HCA library, compiled into this translation unit on purpose: CubeMX
   regenerates the Makefile and would drop a C_SOURCES entry. hca_lib.c and
   hca_lib.h are unmodified copies from the single-phase firmware.
   Built at -O2 regardless of the Makefile's -Og: 12 HCA channels per tick
   do not fit the 33 us ISR budget at -Og (see FOC_ISR_O2 below). */
#pragma GCC push_options
#pragma GCC optimize ("O2")
#include "hca_lib.c"
#pragma GCC pop_options
#endif

/* --- ISR-private control state --------------------------------------------- */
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
static float    tel_theta_e;        /**< angle used by the modulator this tick [rad] */
static uint32_t tel_theta_u32;      /**< same as a 32-bit turn fraction */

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
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */
static void    motor_outputs_off(void);
static void    motor_enter_fault(uint8_t fault_bit);
static void    motor_enter_align(void);
static void    cal_begin(bool then_start);
static void    cal_accumulate(uint32_t ca, uint32_t cb, uint32_t cc, uint32_t cr, bool valid);
static float   ramp_step(float target);
#if CONTROL_TYPE == CONTROL_TYPE_OPENLOOP
static void    svpwm_write(float Vd_des, float Vq_des, float sin_t, float cos_t);
#endif
static void    motor_step(float ia, float ib, float ic);
static void    Control_Reset(void);
static void    Control_Idle(void);
static void    stream_capture(float ia, float ib, float ic, float id, float iq, uint32_t theta_u32);
#if CONTROL_TYPE == CONTROL_TYPE_FOC
static void    hca_service(void);
#endif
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
static bool    proto_cmd_known(uint8_t cmd);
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
  /* Flash prefetch on (hal_conf has PREFETCH_ENABLE 0): with 4 wait states at
     170 MHz the straight-line control ISR otherwise stalls on every I-cache
     miss. Pure performance setting, no functional effect. */
  __HAL_FLASH_PREFETCH_BUFFER_ENABLE();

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
  MX_TIM3_Init();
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

#if CONTROL_TYPE == CONTROL_TYPE_FOC
  /* hca_lib v2: the 4096-entry sine table is const in flash and this is a
     no-op; kept so a library swap back to v1 still builds its RAM table here,
     never in the ISR. */
  HCA_CreateLUTs();
#endif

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
  ADC2->IER = ADC_IER_JEOSIE;     /* the one and only ~30 kHz control interrupt */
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
    /* All modulation work happens in the ADC injected-end ISR (~30 kHz).
       The main loop only services the GUI link. */
    uart_rx_poll();
    link_watchdog_poll();             /* after RX, so frames already received count */
#if CONTROL_TYPE == CONTROL_TYPE_FOC
    hca_service();                    /* HCA_Init on the ISR's request (too slow for the ISR) */
#endif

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
  ADC_ChannelConfTypeDef sConfig = {0};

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
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T3_TRGO;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  hadc1.Init.OversamplingMode = ENABLE;
  hadc1.Init.Oversampling.Ratio = ADC_OVERSAMPLING_RATIO_16;
  hadc1.Init.Oversampling.RightBitShift = ADC_RIGHTBITSHIFT_4;
  hadc1.Init.Oversampling.TriggeredMode = ADC_TRIGGEREDMODE_MULTI_TRIGGER;
  hadc1.Init.Oversampling.OversamplingStopReset = ADC_REGOVERSAMPLING_RESUMED_MODE;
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

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_24CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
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

  ADC_ChannelConfTypeDef sConfig = {0};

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
  hadc2.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T3_TRGO;
  hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc2.Init.DMAContinuousRequests = DISABLE;
  hadc2.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  hadc2.Init.OversamplingMode = ENABLE;
  hadc2.Init.Oversampling.Ratio = ADC_OVERSAMPLING_RATIO_16;
  hadc2.Init.Oversampling.RightBitShift = ADC_RIGHTBITSHIFT_4;
  hadc2.Init.Oversampling.TriggeredMode = ADC_TRIGGEREDMODE_MULTI_TRIGGER;
  hadc2.Init.Oversampling.OversamplingStopReset = ADC_REGOVERSAMPLING_RESUMED_MODE;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_24CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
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
  ADC_ChannelConfTypeDef sConfig = {0};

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
  hadc3.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T3_TRGO;
  hadc3.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc3.Init.DMAContinuousRequests = DISABLE;
  hadc3.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  hadc3.Init.OversamplingMode = ENABLE;
  hadc3.Init.Oversampling.Ratio = ADC_OVERSAMPLING_RATIO_16;
  hadc3.Init.Oversampling.RightBitShift = ADC_RIGHTBITSHIFT_4;
  hadc3.Init.Oversampling.TriggeredMode = ADC_TRIGGEREDMODE_MULTI_TRIGGER;
  hadc3.Init.Oversampling.OversamplingStopReset = ADC_REGOVERSAMPLING_RESUMED_MODE;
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

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_24CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc3, &sConfig) != HAL_OK)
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

  ADC_ChannelConfTypeDef sConfig = {0};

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
  hadc4.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T3_TRGO;
  hadc4.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
  hadc4.Init.DMAContinuousRequests = DISABLE;
  hadc4.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
  hadc4.Init.OversamplingMode = ENABLE;
  hadc4.Init.Oversampling.Ratio = ADC_OVERSAMPLING_RATIO_16;
  hadc4.Init.Oversampling.RightBitShift = ADC_RIGHTBITSHIFT_4;
  hadc4.Init.Oversampling.TriggeredMode = ADC_TRIGGEREDMODE_MULTI_TRIGGER;
  hadc4.Init.Oversampling.OversamplingStopReset = ADC_REGOVERSAMPLING_RESUMED_MODE;
  if (HAL_ADC_Init(&hadc4) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_24CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc4, &sConfig) != HAL_OK)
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
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_SlaveConfigTypeDef sSlaveConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 353;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OC_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sSlaveConfig.SlaveMode = TIM_SLAVEMODE_COMBINED_RESETTRIGGER;
  sSlaveConfig.InputTrigger = TIM_TS_ITR5;
  if (HAL_TIM_SlaveConfigSynchro(&htim3, &sSlaveConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_OC1;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_TIMING;
  sConfigOC.Pulse = 353;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_OC_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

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
  htim8.Init.Period = 5666;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV2;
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
  sBreakDeadTimeConfig.DeadTime = 149;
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
    /* 1. bridge off (NMI_Handler already did this too). Direct register, not
          htim8.Instance: CSS is armed in SystemClock_Config, before
          MX_TIM8_Init fills the handle in. */
    TIM8->BDTR &= ~TIM_BDTR_MOE;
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
    __HAL_TIM_ENABLE(&htim8);       /* CEN: TRGO now triggers the ADCs at ~30 kHz */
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
    Control_Reset();             /* controller-owned angle/integrators */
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
 * at ~33 us a small step (e.g. 20 rpm/s -> 5e-4 rpm) is below half an ULP of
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

#if CONTROL_TYPE == CONTROL_TYPE_OPENLOOP
/** Inverse Park + inverse Clarke + min-max zero sequence -> CCR1..3 (unchanged
 *  math; sin/cos of the angle come from angle_sincos(), see ANGLE_MATH). */
static void svpwm_write(float Vd_des, float Vq_des, float sin_t, float cos_t)
{
    /* --- Ters Park (dq -> alpha/beta) ------------------------------------ */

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
#endif /* CONTROL_TYPE_OPENLOOP: FOC has its own modulator (foc_modulate) */

#if CONTROL_TYPE == CONTROL_TYPE_FOC
/* FOC_ISR_O2: in FOC builds the whole control path (angle helpers, FOC,
   HCA glue, state machine, streaming capture, Control_AdcIsr) is compiled at
   -O2; the Makefile's -Og gives an estimated ~33-35 us per tick with 12 HCA
   channels, i.e. no margin on the 33.3 us period. Open-loop builds are
   unchanged (-Og). Debugging these functions is harder at -O2; every value
   worth watching is published in a volatile global. */
#pragma GCC push_options
#pragma GCC optimize ("O2")
#endif

/* ===========================================================================
 *  Angle helpers (ISR only). All angle math goes through angle_sincos(),
 *  angle_atan2_mod() and angle_cos(); ANGLE_MATH picks the implementation:
 *   ANGLE_MATH_CORDIC_ON : hardware CORDIC, configured per call by register
 *     writes (no HAL in the ISR). Angles go to the CORDIC as a 32-bit turn
 *     fraction: u32 = theta/(2*pi)*2^32 is, reinterpreted as int32, exactly
 *     theta/pi in q1.31 on [-pi, pi). Every call writes both arguments and
 *     reads both results, so no state is carried between calls (the cosine
 *     modulus is always written as 1.0).
 *   ANGLE_MATH_CORDIC_OFF: newlib sinf/cosf/atan2f/sqrtf on the FPU, same
 *     conventions (u32 turn fraction in and out); the CORDIC peripheral is
 *     not touched by USER CODE.
 * ======================================================================== */
#define Q31_TO_F          (1.0f / 2147483648.0f)
#define F_TO_Q31          2147483648.0f
#define U32_TO_RAD        (TWO_PI / 4294967296.0f)
#define CORDIC_CSR_SINCOS (CORDIC_FUNCTION_COSINE | CORDIC_PRECISION_6CYCLES | CORDIC_SCALE_0 | \
                           CORDIC_NBWRITE_2 | CORDIC_NBREAD_2 | CORDIC_INSIZE_32BITS | CORDIC_OUTSIZE_32BITS)
#define CORDIC_CSR_PHASE  (CORDIC_FUNCTION_PHASE | CORDIC_PRECISION_6CYCLES | CORDIC_SCALE_0 | \
                           CORDIC_NBWRITE_2 | CORDIC_NBREAD_2 | CORDIC_INSIZE_32BITS | CORDIC_OUTSIZE_32BITS)

/** Bounded wrap of any finite angle into [0, 2*pi). */
static inline float wrap_2pi(float x)
{
    if (x >= TWO_PI)     { x -= TWO_PI; }
    else if (x < 0.0f)   { x += TWO_PI; }
    if (!((x >= 0.0f) && (x < TWO_PI)))
    {
        x -= TWO_PI * floorf(x * INV_TWO_PI);
        if (!((x >= 0.0f) && (x < TWO_PI))) { x = 0.0f; }
    }
    return x;
}

/** Angle [rad] -> 32-bit turn fraction (wraps any finite angle). */
static inline uint32_t angle_to_u32(float th)
{
    float t = th * INV_TWO_PI;                 /* turns */
    if (!((t > -1.0e6f) && (t < 1.0e6f))) { t = 0.0f; }
    t -= (float)(int32_t)t;                    /* (-1, 1) */
    if (t < 0.0f)  { t += 1.0f; }
    if (t >= 1.0f) { t = 0.0f; }
    return (uint32_t)(t * 4294967296.0f);      /* t < 1 -> < 2^32 */
}

#if ANGLE_MATH == ANGLE_MATH_CORDIC_ON
/** sin/cos of a 32-bit turn fraction on the CORDIC (~20 cycles). */
static inline void cordic_sincos(uint32_t angle, float *s, float *c)
{
    CORDIC->CSR   = CORDIC_CSR_SINCOS;
    CORDIC->WDATA = angle;                     /* theta/pi, q1.31 */
    CORDIC->WDATA = 0x7FFFFFFFU;               /* modulus ~1.0 */
    const int32_t rc = (int32_t)CORDIC->RDATA; /* cos */
    const int32_t rs = (int32_t)CORDIC->RDATA; /* sin */
    *c = (float)rc * Q31_TO_F;
    *s = (float)rs * Q31_TO_F;
}

/** atan2(y, x) as a 32-bit turn fraction, and |(x, y)|. Inputs clamped to
 *  +-0.7 so the modulus stays below 1.0 in q1.31. */
static inline void cordic_phase(float x, float y, uint32_t *angle, float *mod)
{
    if (x >  0.7f) { x =  0.7f; }
    if (x < -0.7f) { x = -0.7f; }
    if (y >  0.7f) { y =  0.7f; }
    if (y < -0.7f) { y = -0.7f; }
    CORDIC->CSR   = CORDIC_CSR_PHASE;
    CORDIC->WDATA = (uint32_t)(int32_t)(x * F_TO_Q31);
    CORDIC->WDATA = (uint32_t)(int32_t)(y * F_TO_Q31);
    *angle = CORDIC->RDATA;                    /* phase/pi, q1.31 == turns */
    *mod   = (float)(int32_t)CORDIC->RDATA * Q31_TO_F;
}
#endif /* ANGLE_MATH_CORDIC_ON */

/** sin and cos of a 32-bit turn fraction. */
static inline void angle_sincos(uint32_t angle, float *s, float *c)
{
#if ANGLE_MATH == ANGLE_MATH_CORDIC_ON
    cordic_sincos(angle, s, c);
#else
    const float th = (float)angle * U32_TO_RAD;   /* [0, 2*pi] */
    *s = sinf(th);
    *c = cosf(th);
#endif
}

/** cos of a 32-bit turn fraction. */
static inline float angle_cos(uint32_t angle)
{
#if ANGLE_MATH == ANGLE_MATH_CORDIC_ON
    float s;
    float c;
    cordic_sincos(angle, &s, &c);
    return c;
#else
    return cosf((float)angle * U32_TO_RAD);
#endif
}

/** atan2(y, x) as a 32-bit turn fraction, and |(x, y)|, for physical
 *  inputs [Wb]. CORDIC: scaled by OBS_CORDIC_SCALE and clamped to +-0.7 per
 *  axis (so |eta| saturates above ~0.175 Wb per axis; only on divergence).
 *  Software: no range limit. */
static inline void angle_atan2_mod(float x, float y, uint32_t *angle, float *mod)
{
#if ANGLE_MATH == ANGLE_MATH_CORDIC_ON
    cordic_phase(x * OBS_CORDIC_SCALE, y * OBS_CORDIC_SCALE, angle, mod);
    *mod *= (1.0f / OBS_CORDIC_SCALE);
#else
    *angle = angle_to_u32(atan2f(y, x));
    *mod   = sqrtf(x * x + y * y);
#endif
}

/* ===========================================================================
 *  Control methods
 *  One per CONTROL_TYPE, all with the same signature, so the common state
 *  machine (motor_step) just picks one at compile time. Called only while
 *  the bridge is energised (ALIGN, RAMP, RUN, STOPPING), once per control tick (~30 kHz).
 *    state     : motor_state at the START of this tick (ALIGN or rotating)
 *    speed_rpm : ramped mechanical speed reference (speed_applied_rpm)
 *    ia/ib/ic  : primary corrected phase currents [A]
 *    out       : telemetry + requests back to the common state machine
 *  Each implementation writes TIM8 CCR1..3 itself. Control_Reset() is called
 *  on ALIGN entry (MOTOR_START); Control_Idle() every tick the bridge is off.
 * ======================================================================== */
typedef struct
{
    float    theta_e;       /**< angle used by the modulator this tick [rad, 0..2pi) */
    uint32_t theta_u32;     /**< same, as a 32-bit turn fraction */
    float    id;            /**< measured d current in that frame [A] */
    float    iq;            /**< measured q current in that frame [A] */
    float    omega_ref;     /**< mechanical speed reference [rad/s] */
    float    v_amp;         /**< phase voltage amplitude [V] */
    bool     wrapped;       /**< theta crossed 0 / 2*pi this tick (one electrical period) */
    uint8_t  fault_req;     /**< FAULT_* bit to raise now (0 = none) */
    bool     request_coast; /**< STOPPING: switch off now (FOC: observer too slow below N_COAST_RPM) */
} ctrl_out_t;

/** Amplitude-invariant Clarke. */
static inline void clarke(float ia, float ib, float ic, float *i_al, float *i_be)
{
    *i_al = (2.0f * ia - ib - ic) * (1.0f / 3.0f);
    *i_be = (ib - ic) * INV_SQRT3;
}

/** Ticks of alignment step 1 (0.5 s * ~30 kHz = 14999). */
#define T_ALIGN1_TICKS    ((uint32_t)((T_ALIGN1_S * CONTROL_RATE) + 0.5f))

#if CONTROL_TYPE == CONTROL_TYPE_OPENLOOP

static float    ol_ctrl_theta;   /**< integrated electrical angle [rad] */
static uint32_t ol_align_ticks;  /**< ticks spent in ALIGN (two-step alignment) */

static void Control_Reset(void)
{
    ol_ctrl_theta = 0.0f;
    ol_align_ticks = 0U;
}

static void Control_Idle(void)
{
}

/**
 * CONTROL_TYPE_OPENLOOP: acik cevrim V/f. Akim geri beslemesi kontrolde
 * kullanilmaz; ia/ib/ic sadece telemetri (id/iq) icin Park edilir.
 *   ALIGN    : iki adim, d-ekseninde V_ALIGN: T_ALIGN1_S boyunca theta = -pi/2,
 *              sonra theta = 0 (180 derece olu noktasi icin bkz. T_ALIGN1_S)
 *   digerleri: theta += p * omega * dt, |V| = K_VF*|omega_e| + V_BOOST (<= V_MAX),
 *              saf q-ekseni
 * Sonra ters Park/Clarke + min-max sifir bileseni + leg_compare (svpwm_write).
 */
static void Execute_OpenLoop_Control(uint8_t state, float speed_rpm,
                                     float ia, float ib, float ic, ctrl_out_t *out)
{
    float Vd_des;
    float Vq_des;
    float v_amp;
    float omega_ref = 0.0f;
    float theta_cmd;                      /* angle fed to the modulator */
    bool  wrapped = false;

    if (state == MOTOR_ALIGN)
    {
        ol_ctrl_theta = 0.0f;             /* ramp starts from theta = 0 after ALIGN */
        if (ol_align_ticks < T_ALIGN1_TICKS)
        {
            theta_cmd  = THETA_ALIGN1;    /* step 1: -90 derece */
            align_step = 1U;
        }
        else
        {
            theta_cmd  = 0.0f;            /* step 2: d-ekseni */
            align_step = 2U;
        }
        if (ol_align_ticks < 0xFFFFFFFFU) { ol_align_ticks++; }
        Vd_des = V_ALIGN;                 /* rotoru vektore cek */
        Vq_des = 0.0f;
        v_amp  = V_ALIGN;
    }
    else
    {
        align_step = 0U;
        /* --- Senkron aci integrasyonu ----------------------------------- */
        omega_ref = speed_rpm * RPM_TO_RAD_S;
        const float omega_e_ref = POLE_PAIRS * omega_ref;
        ol_ctrl_theta += omega_e_ref * CONTROL_DT;
        if (ol_ctrl_theta >= TWO_PI)    { ol_ctrl_theta -= TWO_PI; wrapped = true; }
        else if (ol_ctrl_theta < 0.0f)  { ol_ctrl_theta += TWO_PI; wrapped = true; }
        if (!((ol_ctrl_theta >= 0.0f) && (ol_ctrl_theta < TWO_PI)))
        {
            /* more than one turn per tick (unclamped speed ref): bounded wrap */
            ol_ctrl_theta -= TWO_PI * floorf(ol_ctrl_theta * INV_TWO_PI);
            if (!((ol_ctrl_theta >= 0.0f) && (ol_ctrl_theta < TWO_PI))) { ol_ctrl_theta = 0.0f; }
            wrapped = true;
        }

        /* --- V/f profili: genlik elektriksel hizla dogrusal -------------- */
        v_amp = K_VF * fabsf(omega_e_ref) + V_BOOST;
        if (v_amp > V_MAX) { v_amp = V_MAX; }
        Vd_des = 0.0f;                    /* saf q-ekseni surusu */
        Vq_des = v_amp;
        theta_cmd = ol_ctrl_theta;
    }

    /* one sin/cos per tick (ANGLE_MATH): inverse Park and id/iq telemetry */
    const uint32_t th_u = angle_to_u32(theta_cmd);
    float s_t;
    float c_t;
    angle_sincos(th_u, &s_t, &c_t);

    svpwm_write(Vd_des, Vq_des, s_t, c_t);

    /* --- Telemetry only: id/iq in the open-loop frame -------------------- */
    float i_al;
    float i_be;
    clarke(ia, ib, ic, &i_al, &i_be);

    out->theta_e   = wrap_2pi(theta_cmd);
    out->theta_u32 = th_u;
    out->id        =  i_al * c_t + i_be * s_t;
    out->iq        = -i_al * s_t + i_be * c_t;
    out->omega_ref = omega_ref;
    out->v_amp     = v_amp;
    out->wrapped   = wrapped;
}

#elif CONTROL_TYPE == CONTROL_TYPE_FOC

/* ===========================================================================
 *  CONTROL_TYPE_FOC: encoderless field-oriented control. Mirrors
 *  hover_simulations/FOC_enkodersiz (stage 1): SensorlessFOC,
 *  ActiveFluxObserverPLL and ObserverMonitor. Differences are listed at the
 *  tuning block (firmware-only items) and in OBS_V_DELAY_TICKS.
 *
 *  Start-up (common state machine ALIGN -> RAMP/RUN, phases in foc_phase):
 *   ALIGN    : d-current PI, id_ref ramped to I_ALIGN in T_ALIGN_RISE_S;
 *              ALIGN_Q_OPEN = 1: vq = 0 (q integrator held at 0, the shorted
 *              q winding damps the rotor). theta = -90 deg for T_ALIGN1_S,
 *              then 0 deg.
 *   I/f      : I_IF on the q axis of theta_f, theta_f(0) = -90 deg (so the
 *              current vector stays on the 0 deg align axis); on the first
 *              I/f tick both current-PI integrators are rotated by +90 deg
 *              into the theta_f frame. theta_f advances at p*omega_ref with
 *              omega_ref = speed_applied_rpm (the ramp_rpm_per_s ramp). Both
 *              current PIs, no decoupling.
 *   handover : on the first tick with |speed reference| >= N_HANDOVER_RPM:
 *              delta = theta_f - theta_hat; both current-PI integrators and
 *              the I/f current reference (0, I_IF) are rotated into the
 *              theta_hat frame (exact: integrators in volts, Ki_d = Ki_q);
 *              the decoupling FF that switches on now (measured currents) is
 *              subtracted from the integrators so v* is continuous; speed-PI
 *              integrator = I_IF*cos(delta) - KP_S*(w_ref - w_hat_m); id
 *              blends from -I_IF*sin(delta) to MTPA over T_HANDOVER_S
 *              (raised cosine).
 *   closed   : speed PI (back-calculation, +-I_MAX) -> iq_ref, MTPA id_ref,
 *              d/q current PIs + decoupling FF (omega_hat_e, measured id/iq),
 *              |v_dq| <= V_LIM by proportional scaling, clamping anti-windup.
 *  Observer: active-flux Ortega + PLL, from the first ALIGN tick; monitor
 *  from the handover tick on.
 *  HCA (not in the simulation): two scalar HCAs in alpha/beta (orders
 *  5,7,11,13,17,19: HCA_GAINS), input -i_alpha/-i_beta, output added to
 *  v_alpha/v_beta after the inverse Park, closed loop only.
 * ======================================================================== */

#define MS_TO_TICKS(ms)   ((uint32_t)(((ms) * 1.0e-3f * CONTROL_RATE) + 0.5f))

/* --- observer + PLL --------------------------------------------------------- */
static bool     obs_started;
static float    obs_x_al, obs_x_be;          /**< stator-flux estimate x_hat [Wb] */
static float    obs_eta_al_z, obs_eta_be_z;  /**< previous tick's eta */
static float    obs_ial_z, obs_ibe_z;        /**< previous tick's i_alpha/beta */
static float    obs_id_z;                    /**< previous tick's id in the theta_hat frame */
static float    pll_theta;                   /**< theta_hat for the current tick [rad] */
static float    pll_w_int;                   /**< PLL integrator [rad/s el.] */
/** Commanded alpha/beta voltage after the limit, as the CCRs realise it:
 *  [0] written last tick, [1] the tick before (see OBS_V_DELAY_TICKS). */
static float    v_app_al[2], v_app_be[2];
_Static_assert((OBS_V_DELAY_TICKS >= 1) && (OBS_V_DELAY_TICKS <= 2), "OBS_V_DELAY_TICKS must be 1 or 2");
/* --- start-up / handover ---------------------------------------------------- */
static uint32_t foc_align_ticks;
static float    foc_if_theta;                /**< I/f frame angle theta_f [rad] */
static bool     foc_if_started;              /**< integrators already rotated into the theta_f frame */
static bool     foc_closed;
static float    foc_ho_t;                    /**< time since the handover [s] */
static float    foc_id_h;                    /**< id at the handover (theta_hat frame) */
static float    foc_dir;                     /**< direction fixed at the handover (+1/-1) */
static float    foc_theta_prev;
/* --- PIs ---------------------------------------------------------------------- */
static float    pi_d_int, pi_q_int;          /**< current-PI integrators [V] */
static float    spd_int;                     /**< speed-PI integrator [A] */
/* --- observer-lost monitor ------------------------------------------------------ */
static float    obs_t_bad;                   /**< time |eps| > OBS_EPS_LIM [s] */
static uint32_t obs_spd_bad;                 /**< firmware-only speed plausibility ticks */

/* --- debug watch ------------------------------------------------------------------ */
volatile float    foc_theta_hat, foc_theta_obs, foc_omega_e_hat;
volatile float    foc_psi_a, foc_psi_a_ref, foc_pll_err;
volatile float    foc_id_ref, foc_iq_ref, foc_vd, foc_vq, foc_delta_h, foc_flux_ratio;
volatile uint8_t  foc_v_limited;
volatile uint32_t obs_lost_count;

/* --- HCA ------------------------------------------------------------------------------
 * Ownership: the ISR touches the two handles only while hca_owned is true.
 * HCA_Init (clears a 16 KB delay line and builds the Ns/2+1-entry Ns-grid
 * phasor table with sinf/cosf: ~1-4 ms per handle, far too slow for the ISR;
 * one handle is ~36.8 KB) runs in the main loop
 * (hca_service) on request: the ISR writes hca_req_fe, then increments
 * hca_req_gen; the main loop initialises both handles, writes hca_inited_fe,
 * then sets hca_done_gen = gen. The ISR issues a request only while not owning
 * the handles and while the main loop is idle (done == req), and takes
 * ownership only when done == req and hca_inited_fe matches the wanted fe.
 * So the two sides never touch the handles at the same time. */
static HCA_Handle_t      hca_h_alpha;
static HCA_Handle_t      hca_h_beta;
static volatile uint32_t hca_req_gen;        /**< ISR writes */
static volatile uint32_t hca_done_gen;       /**< main writes */
static volatile float    hca_req_fe;         /**< ISR writes, before hca_req_gen */
static volatile float    hca_inited_fe;      /**< main writes, before hca_done_gen */
static bool              hca_owned;          /**< ISR: handles in use */
static uint32_t          hca_prime_left;     /**< ticks of window fill before output */
static float             hca_hold_s;
static float             hca_ctl;            /**< output ramp 0..1 */
volatile float           hca_u_al, hca_u_be, hca_ctl_dbg;
volatile uint32_t        hca_ns_dbg;
volatile uint8_t         hca_ref_mode_dbg;   /**< HCA_REF_MODE_* of the last init (1 = exact Ns grid) */

/* ---- HCA gain table: one channel per row, same table for alpha and beta ----
 * defaults from hover_simulations/FOC_HCA_varyant2 (1500 rpm, fe = 100 Hz)
 * (15 kHz PWM / 2 us dead time / 30 kHz control, Ns = 300, tau = 40 ms;
 *  Kp has the same angle as Ki). Designed at fe = 100 Hz only: at other
 * speeds the plant phase at k*fe differs and convergence/stability is not
 * verified. */
typedef struct
{
    uint8_t   order;    /**< harmonic order k */
    Complex_t kp;       /**< complex proportional gain */
    Complex_t ki;       /**< complex integral gain */
} hca_gain_t;

static const hca_gain_t HCA_GAINS[] =
{
    /* k        |Kp|   angle               |Ki|     angle */
    {  5U, HCA_POLAR_DEG(14.02f, 19.65f), HCA_POLAR_DEG(3505.1f, 19.65f) },
    {  7U, HCA_POLAR_DEG(14.77f, 28.91f), HCA_POLAR_DEG(3691.6f, 28.91f) },
    { 11U, HCA_POLAR_DEG(15.46f, 28.91f), HCA_POLAR_DEG(3865.0f, 28.91f) },
    { 13U, HCA_POLAR_DEG(15.87f, 28.91f), HCA_POLAR_DEG(3967.1f, 28.91f) },
    { 17U, HCA_POLAR_DEG(19.32f, 28.91f), HCA_POLAR_DEG(4829.0f, 28.91f) },
    { 19U, HCA_POLAR_DEG(20.05f, 28.91f), HCA_POLAR_DEG(5011.4f, 28.91f) },
};
#define HCA_N_CHANNELS    ((uint32_t)(sizeof(HCA_GAINS) / sizeof(HCA_GAINS[0])))
#define HCA_MAX_ORDER     19.0f     /**< highest order in HCA_GAINS */
_Static_assert((sizeof(HCA_GAINS) / sizeof(HCA_GAINS[0])) <= MAX_HARMONICS, "too many HCA channels");

static void hca_init_handle(HCA_Handle_t *h, float fe)
{
    HCA_Init(h, fe, SWITCH_RATE, HCA_OVERSAMPLE, HCA_U_LIM);
    for (uint32_t i = 0U; i < HCA_N_CHANNELS; i++)
    {
        HCA_Add_Channel(h, HCA_GAINS[i].order, HCA_GAINS[i].kp, HCA_GAINS[i].ki);
    }
}

/** Main loop: (re)initialise both HCA handles when the ISR asks for it. */
static void hca_service(void)
{
    const uint32_t g = hca_req_gen;
    if (g == hca_done_gen)
    {
        return;
    }
    __DMB();                                   /* gen before fe */
    const float fe = hca_req_fe;
    hca_init_handle(&hca_h_alpha, fe);
    hca_init_handle(&hca_h_beta, fe);
    hca_ref_mode_dbg = HCA_GetRefMode(&hca_h_alpha);
    hca_inited_fe = fe;
    __DMB();                                   /* handles + fe before done */
    hca_done_gen = g;
}

/**
 * fe from the speed reference, set to fs/Ns with Ns = round(fs/fe) so that
 * fs/fe is an integer: HCA_Init (lib v2) then takes the exact Ns-grid
 * reference path (|N - Ns| <= HCA_NS_INT_TOL*Ns, window_len = Ns). The
 * nudge below additionally keeps (uint32)(fs/fe) == Ns (it moves fe by a
 * few ulp, far inside HCA_NS_INT_TOL), so even the DDS fallback (v1 /
 * HCA_ENABLE_NS_GRID = 0, truncated window) gets the same Ns. fs/fe is
 * computed here exactly as HCA_Init does. hca_ref_mode_dbg shows the path
 * actually taken.
 */
static bool hca_fe_for(float ref_rpm, float *fe_eff, uint32_t *ns)
{
    const float loop = SWITCH_RATE * (float)HCA_OVERSAMPLE;
    const float fe = fabsf(ref_rpm) * POLE_PAIRS * (1.0f / 60.0f);
    if (!(fe > 0.0f))
    {
        return false;
    }
    const float n = loop / fe;
    if (!((n >= (float)HCA_NS_MIN) && (n <= ((float)MAX_WINDOW_SIZE - 0.5f))))
    {
        return false;
    }
    if ((HCA_MAX_ORDER * fe) > (HCA_MAX_HARM_FRAC * loop))
    {
        return false;                          /* 19th too close to Nyquist */
    }
    const uint32_t nn = (uint32_t)(n + 0.5f);
    float f = loop / (float)nn;
    for (uint32_t k = 0U; (k < 4U) && ((uint32_t)(loop / f) != nn); k++)
    {
        f = nextafterf(f, 0.0f);               /* loop/f rounded just below nn */
    }
    if ((uint32_t)(loop / f) != nn)
    {
        return false;
    }
    *fe_eff = f;
    *ns = nn;
    return true;
}

static void hca_zero_integrators(HCA_Handle_t *h)
{
    for (uint32_t i = 0U; i < h->active_channel_count; i++)
    {
        h->channels[i].integ_fx_real = 0;
        h->channels[i].integ_fx_imag = 0;
        h->channels[i].integrator_state.real = 0.0f;
        h->channels[i].integrator_state.imag = 0.0f;
    }
}

static void hca_release(void)
{
    hca_owned = false;
    hca_prime_left = 0U;
    hca_ctl = 0.0f;
    hca_u_al = 0.0f;
    hca_u_be = 0.0f;
}

/**
 * HCA enable logic and processing (ISR, closed-loop ticks only).
 *  cond = SET_HCA on AND motor RUN AND |speed error| <= HCA_SPEED_ERR_RPM.
 *  Not owned: cond held HCA_HOLD_S -> (re)init request for fe from the speed
 *  reference if needed -> take the handles, prime one full window (outputs
 *  discarded, then integrators zeroed: the first window of a sliding DFT is
 *  pure leakage of the 5 A fundamental) -> ramp the output in at
 *  HCA_RAMP_PER_S. cond lost -> ramp out, then release. The input is
 *  -i_alpha/-i_beta, NOT multiplied by the ramp (only the output is).
 */
static void hca_update(bool in_run, float ref_rpm, float speed_err_rpm,
                       float i_al, float i_be, float *u_al, float *u_be)
{
    const bool req  = (hca_request != 0U);
    const bool cond = req && in_run && (fabsf(speed_err_rpm) <= HCA_SPEED_ERR_RPM);
    *u_al = 0.0f;
    *u_be = 0.0f;

    if (hca_owned)
    {
        const float ua = HCA_Process(&hca_h_alpha, -i_al);
        const float ub = HCA_Process(&hca_h_beta,  -i_be);
        if (hca_prime_left > 0U)
        {
            hca_prime_left--;
            if (hca_prime_left == 0U)
            {
                hca_zero_integrators(&hca_h_alpha);
                hca_zero_integrators(&hca_h_beta);
            }
            if (!cond)
            {
                hca_release();
            }
            hca_state = req ? HCA_ST_WAITING : HCA_ST_OFF;
            return;
        }
        const float target = cond ? 1.0f : 0.0f;
        const float step = HCA_RAMP_PER_S * CONTROL_DT;
        if (hca_ctl < target)
        {
            hca_ctl += step;
            if (hca_ctl > target) { hca_ctl = target; }
        }
        else if (hca_ctl > target)
        {
            hca_ctl -= step;
            if (hca_ctl < target) { hca_ctl = target; }
        }
        if ((target == 0.0f) && (hca_ctl <= 0.0f))
        {
            hca_release();
            hca_hold_s = 0.0f;
            hca_state = req ? HCA_ST_WAITING : HCA_ST_OFF;
            return;
        }
        *u_al = ua * hca_ctl;
        *u_be = ub * hca_ctl;
        hca_u_al = *u_al;
        hca_u_be = *u_be;
        hca_ctl_dbg = hca_ctl;
        hca_state = (hca_ctl >= 1.0f) ? HCA_ST_ACTIVE : HCA_ST_RAMPING;
        return;
    }

    /* not owned */
    if (cond)
    {
        hca_hold_s += CONTROL_DT;
        if (hca_hold_s > 1.0f) { hca_hold_s = 1.0f; }
    }
    else
    {
        hca_hold_s = 0.0f;
    }
    if ((hca_hold_s >= HCA_HOLD_S) && (hca_done_gen == hca_req_gen))
    {
        float fe;
        uint32_t ns;
        if (hca_fe_for(ref_rpm, &fe, &ns))
        {
            if (hca_inited_fe == fe)
            {
                hca_owned = true;              /* main loop is idle and done */
                hca_prime_left = ns;
                hca_ctl = 0.0f;
                hca_ns_dbg = ns;
            }
            else
            {
                hca_req_fe = fe;
                __DMB();                       /* fe before gen */
                hca_req_gen = hca_req_gen + 1U;
            }
        }
    }
    hca_ctl_dbg = 0.0f;
    hca_state = req ? HCA_ST_WAITING : HCA_ST_OFF;
}

static void Control_Reset(void)
{
    obs_started = false;
    obs_x_al = 0.0f;
    obs_x_be = 0.0f;
    obs_eta_al_z = 0.0f;
    obs_eta_be_z = 0.0f;
    obs_ial_z = 0.0f;
    obs_ibe_z = 0.0f;
    obs_id_z = 0.0f;
    pll_theta = 0.0f;
    pll_w_int = 0.0f;
    v_app_al[0] = 0.0f;
    v_app_al[1] = 0.0f;
    v_app_be[0] = 0.0f;
    v_app_be[1] = 0.0f;
    foc_align_ticks = 0U;
    foc_if_theta = wrap_2pi(THETA_IF0);
    foc_if_started = false;
    foc_closed = false;
    foc_ho_t = 0.0f;
    foc_id_h = 0.0f;
    foc_dir = 1.0f;
    foc_theta_prev = 0.0f;
    pi_d_int = 0.0f;
    pi_q_int = 0.0f;
    spd_int = 0.0f;
    obs_t_bad = 0.0f;
    obs_spd_bad = 0U;
    hca_release();
    hca_hold_s = 0.0f;
}

/** Every tick the bridge is off (STOPPED / FAULT): drop the HCA, no phase. */
static void Control_Idle(void)
{
    hca_release();
    hca_hold_s = 0.0f;
    hca_state = (hca_request != 0U) ? HCA_ST_WAITING : HCA_ST_OFF;
    foc_phase = FOC_PH_NA;
    speed_est_rpm = 0.0f;
}

/** alpha/beta volts -> min-max SVPWM -> CCRs; returns the alpha/beta voltage
 *  the written CCRs actually produce (after leg clamping), for the observer. */
static void foc_modulate(float v_al, float v_be, float *va_app, float *vb_app)
{
    const float ref_a = v_al;
    const float ref_b = -0.5f * v_al + SQRT3_OVER_2 * v_be;
    const float ref_c = -0.5f * v_al - SQRT3_OVER_2 * v_be;

    float v_max_ph = ref_a;
    if (ref_b > v_max_ph) { v_max_ph = ref_b; }
    if (ref_c > v_max_ph) { v_max_ph = ref_c; }
    float v_min_ph = ref_a;
    if (ref_b < v_min_ph) { v_min_ph = ref_b; }
    if (ref_c < v_min_ph) { v_min_ph = ref_c; }
    const float v_offset = -0.5f * (v_max_ph + v_min_ph);

    const float k = 2.0f / VDC;               /* physical volts -> leg +-1 */
    const uint32_t ca = leg_compare((ref_a + v_offset) * k);
    const uint32_t cb = leg_compare((ref_b + v_offset) * k);
    const uint32_t cc = leg_compare((ref_c + v_offset) * k);
    TIM8->CCR1 = ca;
    TIM8->CCR2 = cb;
    TIM8->CCR3 = cc;

    /* duty = CCR/ARR -> leg voltage (duty*2 - 1) * VDC/2 */
    const float kd = 2.0f / (float)ARR_VAL;
    const float half = 0.5f * VDC;
    const float va = ((float)ca * kd - 1.0f) * half;
    const float vb = ((float)cb * kd - 1.0f) * half;
    const float vc = ((float)cc * kd - 1.0f) * half;
    *va_app = (2.0f * va - vb - vc) * (1.0f / 3.0f);
    *vb_app = (vb - vc) * INV_SQRT3;
}

static void Execute_FOC_Control(uint8_t state, float speed_rpm,
                                float ia, float ib, float ic, ctrl_out_t *out)
{
    const float dt = CONTROL_DT;

    /* ---- 1. Clarke ------------------------------------------------------- */
    float i_al;
    float i_be;
    clarke(ia, ib, ic, &i_al, &i_be);

    /* ---- 2. Active-flux observer over the interval that just ended -------
       x_k = x_{k-1} + Ts*[ v*_{k-1} - Rs*(i_{k-1}+i_k)/2
                            + (gamma/2)*eta_{k-1}*(psi_a_ref^2 - |eta_{k-1}|^2) ] */
    if (!obs_started)
    {
        obs_x_al = PSIM_HAT + LQ_HAT * i_al;    /* rotor-angle guess 0 */
        obs_x_be = LQ_HAT * i_be;
        obs_started = true;
    }
    else
    {
        const float pa_z = PSIM_HAT + (LD_HAT - LQ_HAT) * obs_id_z;
        const float g = 0.5f * OBS_GAMMA *
                        (pa_z * pa_z - (obs_eta_al_z * obs_eta_al_z + obs_eta_be_z * obs_eta_be_z));
        obs_x_al += dt * (v_app_al[OBS_V_DELAY_TICKS - 1] - RS_HAT * 0.5f * (obs_ial_z + i_al) + g * obs_eta_al_z);
        obs_x_be += dt * (v_app_be[OBS_V_DELAY_TICKS - 1] - RS_HAT * 0.5f * (obs_ibe_z + i_be) + g * obs_eta_be_z);
    }
    const float eta_al = obs_x_al - LQ_HAT * i_al;
    const float eta_be = obs_x_be - LQ_HAT * i_be;
    uint32_t th_obs_u;
    float    eta_mag;
    angle_atan2_mod(eta_al, eta_be, &th_obs_u, &eta_mag);
    const float psi_a_ref = PSIM_HAT + (LD_HAT - LQ_HAT) * obs_id_z;

    /* ---- 3. PLL on the observer angle ------------------------------------ */
    const float    theta_hat = pll_theta;
    const uint32_t th_hat_u  = angle_to_u32(theta_hat);
    float s_h;
    float c_h;
    angle_sincos(th_hat_u, &s_h, &c_h);
    float eps = 0.0f;
    if (eta_mag > OBS_ETA_MIN)
    {
        eps = (eta_be * c_h - eta_al * s_h) / eta_mag;   /* sin(theta_obs - theta_hat) */
        if (eps >  1.0f) { eps =  1.0f; }
        if (eps < -1.0f) { eps = -1.0f; }
    }
    pll_w_int += PLL_KI * dt * eps;
    if (pll_w_int >  OMEGA_E_HAT_MAX) { pll_w_int =  OMEGA_E_HAT_MAX; }
    if (pll_w_int < -OMEGA_E_HAT_MAX) { pll_w_int = -OMEGA_E_HAT_MAX; }
    float w_e_hat = PLL_KP * eps + pll_w_int;
    if (w_e_hat >  OMEGA_E_HAT_MAX) { w_e_hat =  OMEGA_E_HAT_MAX; }
    if (w_e_hat < -OMEGA_E_HAT_MAX) { w_e_hat = -OMEGA_E_HAT_MAX; }
    const float w_m_hat = w_e_hat * (1.0f / POLE_PAIRS);

    /* measured currents in the theta_hat frame: id for the next psi_a_ref,
       and the controller's measurement once closed loop */
    const float id_hat =  i_al * c_h + i_be * s_h;
    const float iq_hat = -i_al * s_h + i_be * c_h;

    /* ---- 4. Start-up sequence, control angle, current references --------- */
    const float w_ref_raw = speed_rpm * RPM_TO_RAD_S;
    float    w_ref_used = w_ref_raw;
    float    theta_c;
    uint32_t th_c_u;
    float    s_c;
    float    c_c;
    float    id_ref = 0.0f;
    float    iq_ref = 0.0f;
    float    w_ff = 0.0f;                 /* decoupling speed, 0 = off */
    bool     d_only = false;
    uint8_t  phase;

    if (state == MOTOR_ALIGN)
    {
        phase = FOC_PH_ALIGN;
        d_only = (ALIGN_Q_OPEN != 0);
        if (foc_align_ticks < T_ALIGN1_TICKS)
        {
            theta_c = wrap_2pi(THETA_ALIGN1);   /* step 1: -90 deg */
            align_step = 1U;
        }
        else
        {
            theta_c = 0.0f;                     /* step 2: 0 deg (angle step) */
            align_step = 2U;
        }
        const float t = (float)foc_align_ticks * dt;
        id_ref = (t < T_ALIGN_RISE_S) ? (I_ALIGN * t * (1.0f / T_ALIGN_RISE_S)) : I_ALIGN;
        if (foc_align_ticks < 0xFFFFFFFFU) { foc_align_ticks++; }
        foc_if_theta = wrap_2pi(THETA_IF0);     /* I/f starts at -90 deg */
        foc_if_started = false;
        th_c_u = angle_to_u32(theta_c);
        angle_sincos(th_c_u, &s_c, &c_c);
    }
    else
    {
        align_step = 0U;
        if ((!foc_closed) && (!foc_if_started))
        {
            /* first tick after ALIGN, align 2 (frame 0) -> I/f (frame
               theta_f = -90 deg): X_new = e^{j(theta_old - theta_new)} X_old,
               a +90 deg rotation of both integrators. Done before the
               handover check so a very fast ramp cannot skip it. */
            const float nd = -pi_q_int;
            pi_q_int = pi_d_int;
            pi_d_int = nd;
            foc_if_started = true;
        }
        if ((!foc_closed) && (fabsf(speed_rpm) >= N_HANDOVER_RPM))
        {
            /* ---- handover tick: re-express everything in the theta_hat frame */
            const float delta = wrap_2pi(foc_if_theta - theta_hat + PI_F) - PI_F;
            float sd;
            float cd;
            angle_sincos(angle_to_u32(delta), &sd, &cd);
            const float hd = cd * pi_d_int - sd * pi_q_int;
            const float hq = sd * pi_d_int + cd * pi_q_int;
            /* the I/f current reference (0, I_IF) in the theta_hat frame */
            foc_id_h = -sd * I_IF;
            const float iq_h = cd * I_IF;
            /* subtract the feed-forward that switches on now (measured
               currents, omega_hat_e): v* stays continuous */
            pi_d_int = hd - (-w_e_hat * MOT_LQ * iq_hat);
            pi_q_int = hq - (w_e_hat * (MOT_LD * id_hat + MOT_PSI_M));
            foc_dir = (speed_rpm >= 0.0f) ? 1.0f : -1.0f;
            float w_ref_h = w_ref_raw;
            if ((foc_dir * speed_rpm) < N_CL_MIN_RPM) { w_ref_h = foc_dir * N_CL_MIN_RPM * RPM_TO_RAD_S; }
            spd_int = iq_h - SPD_KP * (w_ref_h - w_m_hat);   /* speed-PI output = iq_h now */
            foc_ho_t = 0.0f;
            foc_closed = true;
            foc_delta_h = delta;
        }

        if (!foc_closed)
        {
            /* ---- I/f ------------------------------------------------------ */
            phase = FOC_PH_IF;
            theta_c = foc_if_theta;
            th_c_u = angle_to_u32(theta_c);
            angle_sincos(th_c_u, &s_c, &c_c);
            foc_if_theta = wrap_2pi(foc_if_theta + dt * POLE_PAIRS * w_ref_raw);
            id_ref = 0.0f;
            iq_ref = I_IF;
        }
        else
        {
            /* ---- closed loop on theta_hat --------------------------------- */
            phase = (foc_ho_t < T_HANDOVER_S) ? FOC_PH_HANDOVER : FOC_PH_CLOSED_LOOP;
            theta_c = theta_hat;
            th_c_u = th_hat_u;
            s_c = s_h;
            c_c = c_h;
            /* firmware-only: speed reference floor (the observer needs
               speed); direction fixed at the handover */
            if ((foc_dir * speed_rpm) < N_CL_MIN_RPM)
            {
                w_ref_used = foc_dir * N_CL_MIN_RPM * RPM_TO_RAD_S;
            }
            /* speed PI, clamp +-I_MAX, back-calculation anti-windup */
            const float e_w = w_ref_used - w_m_hat;
            const float u = SPD_KP * e_w + spd_int;
            float u_sat = u;
            if (u_sat >  FOC_I_MAX) { u_sat =  FOC_I_MAX; }
            if (u_sat < -FOC_I_MAX) { u_sat = -FOC_I_MAX; }
            spd_int += dt * (SPD_KI * e_w + SPD_KB * (u_sat - u));
            /* MTPA, blended in from id_h (raised cosine) */
            const float id_m = MTPA_K - sqrtf(MTPA_K * MTPA_K + u_sat * u_sat);
            float wb = 1.0f;
            if (foc_ho_t < T_HANDOVER_S)
            {
                const float x = foc_ho_t * (1.0f / T_HANDOVER_S);  /* [0, 1) */
                const float cx = angle_cos((uint32_t)(x * 2147483648.0f));  /* cos(pi*x) */
                wb = 0.5f * (1.0f - cx);
                foc_ho_t += dt;
            }
            id_ref = (1.0f - wb) * foc_id_h + wb * id_m;
            iq_ref = u_sat;
            w_ff = w_e_hat;
            if ((state == MOTOR_STOPPING) && (fabsf(speed_rpm) <= N_COAST_RPM))
            {
                out->request_coast = true;      /* firmware-only: observer unreliable below */
            }
        }
    }

    /* ---- 5. measured currents in the control frame ----------------------- */
    float idm;
    float iqm;
    if (foc_closed && (state != MOTOR_ALIGN))
    {
        idm = id_hat;
        iqm = iq_hat;
    }
    else
    {
        idm =  i_al * c_c + i_be * s_c;
        iqm = -i_al * s_c + i_be * c_c;
    }

    /* ---- 6. d/q current PIs + decoupling FF + voltage limit -------------- */
    const float ed = id_ref - idm;
    float       eq = iq_ref - iqm;
    const float ud = FOC_KP_D * ed + pi_d_int;
    const float uq = FOC_KP_Q * eq + pi_q_int;
    float vd = ud - w_ff * MOT_LQ * iqm;
    float vq = uq + w_ff * (MOT_LD * idm + MOT_PSI_M);
    if (d_only)
    {
        vq = 0.0f;                          /* ALIGN_Q_OPEN: q axis open */
        pi_q_int = 0.0f;
        eq = 0.0f;
    }
    const float vd_u = vd;
    const float vq_u = vq;
    bool limited = false;
    float vmag = sqrtf(vd * vd + vq * vq);
    if (vmag > FOC_V_LIM)
    {
        const float k = FOC_V_LIM / vmag;   /* proportional scaling (keeps the angle) */
        vd *= k;
        vq *= k;
        vmag = FOC_V_LIM;
        limited = true;
    }
    /* clamping anti-windup: hold an axis integrator while limited if its
       increment pushes further into the limit */
    float kd = FOC_KI_D * ed;
    float kq = FOC_KI_Q * eq;
    if (limited)
    {
        if (((kd * vd_u) > 0.0f) && (vd != vd_u)) { kd = 0.0f; }
        if (((kq * vq_u) > 0.0f) && (vq != vq_u)) { kq = 0.0f; }
    }
    pi_d_int += dt * kd;
    pi_q_int += dt * kq;

    /* ---- 7. inverse Park, HCA in alpha/beta, modulation ------------------ */
    float v_al = vd * c_c - vq * s_c;
    float v_be = vd * s_c + vq * c_c;
    if (phase == FOC_PH_CLOSED_LOOP)
    {
        float u_al;
        float u_be;
        hca_update(motor_state == MOTOR_RUN, w_ref_used * RAD_S_TO_RPM,
                   (w_ref_used - w_m_hat) * RAD_S_TO_RPM, i_al, i_be, &u_al, &u_be);
        v_al += u_al;
        v_be += u_be;
    }
    else
    {
        hca_release();
        hca_hold_s = 0.0f;
        hca_state = (hca_request != 0U) ? HCA_ST_WAITING : HCA_ST_OFF;
    }
    float va_app;
    float vb_app;
    foc_modulate(v_al, v_be, &va_app, &vb_app);
    v_app_al[1] = v_app_al[0];
    v_app_be[1] = v_app_be[0];
    v_app_al[0] = va_app;
    v_app_be[0] = vb_app;

    /* ---- 8. observer / PLL memory for the next tick ---------------------- */
    obs_eta_al_z = eta_al;
    obs_eta_be_z = eta_be;
    obs_id_z  = id_hat;
    obs_ial_z = i_al;
    obs_ibe_z = i_be;
    pll_theta = wrap_2pi(pll_theta + dt * w_e_hat);

    /* ---- 9. observer-lost monitor (closed loop, incl. handover) ----------
       ObserverMonitor: flux ratio out of range -> lost immediately;
       |eps| > OBS_EPS_LIM for longer than OBS_T_PERSIST -> lost.
       Firmware-only: |w_hat - w_ref| > OBS_SPEED_ERR_RPM for OBS_SPEED_ERR_MS. */
    if ((phase == FOC_PH_HANDOVER) || (phase == FOC_PH_CLOSED_LOOP))
    {
        const float ratio = (psi_a_ref > 1.0e-9f) ? (eta_mag / psi_a_ref) : 0.0f;
        bool lost = (ratio < OBS_FLUX_LO) || (ratio > OBS_FLUX_HI);
        obs_t_bad = (fabsf(eps) > OBS_EPS_LIM) ? (obs_t_bad + dt) : 0.0f;
        if (obs_t_bad > OBS_T_PERSIST) { lost = true; }
        obs_spd_bad = ((fabsf(w_m_hat - w_ref_used) * RAD_S_TO_RPM) > OBS_SPEED_ERR_RPM) ? (obs_spd_bad + 1U) : 0U;
        if (obs_spd_bad > MS_TO_TICKS(OBS_SPEED_ERR_MS)) { lost = true; }
        if (lost)
        {
            obs_lost_count++;
            out->fault_req = FAULT_OBSERVER_LOST;
        }
        foc_flux_ratio = ratio;
    }
    else
    {
        obs_t_bad = 0.0f;
        obs_spd_bad = 0U;
    }

    /* ---- 10. outputs ------------------------------------------------------ */
    out->theta_e   = theta_c;
    out->theta_u32 = th_c_u;
    out->id        = idm;
    out->iq        = iqm;
    out->omega_ref = w_ref_used;
    out->v_amp     = vmag;
    out->wrapped   = (fabsf(theta_c - foc_theta_prev) > PI_F);
    foc_theta_prev = theta_c;

    foc_phase       = phase;
    speed_est_rpm   = w_m_hat * RAD_S_TO_RPM;
    foc_theta_hat   = theta_hat;
    foc_theta_obs   = (float)th_obs_u * U32_TO_RAD;
    foc_omega_e_hat = w_e_hat;
    foc_psi_a       = eta_mag;
    foc_psi_a_ref   = psi_a_ref;
    foc_pll_err     = eps;
    foc_id_ref      = id_ref;
    foc_iq_ref      = iq_ref;
    foc_vd          = vd;
    foc_vq          = vq;
    foc_v_limited   = limited ? 1U : 0U;
}

#endif /* CONTROL_TYPE */

/**
 * Common motor state machine, ADC ISR'inden CONTROL_RATE hizinda.
 * Kontrol yontemi (CONTROL_TYPE) sadece enerjili durumlarda cagrilir.
 *   STOPPED  : MOE = 0, bacaklar %50
 *   ALIGN    : T_ALIGN_S boyunca hizalama (yontemin kendi hizalamasi)
 *   RAMP/RUN : speed_applied -> speed_ref_rpm, ramp_rpm_per_s ile
 *   STOPPING : speed_applied -> 0, sonra MOE = 0 -> STOPPED
 *              (FOC: N_COAST_RPM altinda kontrolcu istegi ile serbest durus)
 *   FAULT    : MOE = 0, sadece CLEAR_FAULT cikarir
 */
static void motor_step(float ia, float ib, float ic)
{
    const uint8_t st = motor_state;
    float spd = 0.0f;
    bool  energised = false;
    ctrl_out_t out = { 0.0f, 0U, 0.0f, 0.0f, 0.0f, 0.0f, false, 0U, false };

    switch (st)
    {
        case MOTOR_ALIGN:
            state_time_s += CONTROL_DT;
            ol_run_time  += CONTROL_DT;
            energised = true;
            if (state_time_s >= T_ALIGN_S)
            {
                /* this tick still aligns (controller gets st = ALIGN) */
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
            spd = ramp_step(target);

            if (st == MOTOR_STOPPING)
            {
                if (spd == 0.0f)
                {
                    motor_outputs_off();
                    motor_state = MOTOR_STOPPED;
                    break;                /* energised stays false */
                }
            }
            else
            {
                motor_state = (spd == target) ? MOTOR_RUN : MOTOR_RAMP;
            }
            energised = true;
            break;
        }

        case MOTOR_STOPPED:
        case MOTOR_FAULT:
        default:
            motor_outputs_off();          /* re-asserted every tick */
            speed_applied_rpm = 0.0f;
            break;
    }

    if (!energised)
    {
        align_step = 0U;                  /* controllers set 1/2 while aligning */
        Control_Idle();
        float i_al;
        float i_be;
        clarke(ia, ib, ic, &i_al, &i_be);
        out.id = i_al;                    /* telemetry: theta = 0 frame */
        out.iq = i_be;
    }
    else
    {
#if CONTROL_TYPE == CONTROL_TYPE_OPENLOOP
        Execute_OpenLoop_Control(st, spd, ia, ib, ic, &out);
#elif CONTROL_TYPE == CONTROL_TYPE_FOC
        Execute_FOC_Control(st, spd, ia, ib, ic, &out);
#endif
        if (moe_enable_pending)
        {
            /* The single place where MOE is ever set: first ALIGN tick after
               the MOTOR_START offset measurement, after the CCRs are written. */
            moe_enable_pending = false;
            TIM8->BDTR |= TIM_BDTR_MOE;
            if (clock_fault_flag != 0U)
            {
                /* CSS NMI may have hit inside the read-modify-write above */
                __HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim8);
            }
        }
        if (out.fault_req != 0U)
        {
            motor_enter_fault(out.fault_req);  /* MOE off, FAULT */
        }
        else if (out.request_coast && (motor_state == MOTOR_STOPPING))
        {
            motor_outputs_off();
            speed_applied_rpm = 0.0f;
            motor_state = MOTOR_STOPPED;
        }
    }

    /* --- Telemetry: control-frame currents and angle --------------------- */
    tel_id_A = out.id;
    tel_iq_A = out.iq;
    tel_theta_e = out.theta_e;
    tel_theta_u32 = out.theta_u32;
    {
        const float k = CONTROL_DT / ID_IQ_FILT_TAU_S;
        const float idf = id_filt_A;
        const float iqf = iq_filt_A;
        id_filt_A = idf + k * (out.id - idf);
        iq_filt_A = iqf + k * (out.iq - iqf);
    }

    /* --- Debug: DC average of each phase over one electrical period ------- */
    const bool rotating = energised && (st != MOTOR_ALIGN) && (spd != 0.0f);
    if (rotating)
    {
        if (out.wrapped)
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
    ol_theta_e   = out.theta_e;
    ol_omega_ref = out.omega_ref;
    ol_rpm       = out.omega_ref * RAD_S_TO_RPM;
    ol_v_amp     = out.v_amp;
}

/** Amps -> mA as int16, rounded, saturated to +-32767 in float first. */
static inline int16_t amps_to_ma(float amps)
{
    const float ma = amps * 1000.0f;
    if (ma >=  32767.0f) { return  32767; }
    if (ma <= -32767.0f) { return -32767; }
    return (int16_t)((ma >= 0.0f) ? (ma + 0.5f) : (ma - 0.5f));
}

/** Collect 8 samples, then publish one STREAM frame into the SPSC ring.
 *  Per sample: Ia, Ib, Ic, id, iq [mA] and the modulator angle as
 *  round(theta/(2*pi)*65536) wrapped to int16. */
static void stream_capture(float ia, float ib, float ic, float id, float iq, uint32_t theta_u32)
{
    if (stream_on == 0U)
    {
        stream_sidx = 0U;
        return;
    }
    stream_stage.cur[stream_sidx][0] = amps_to_ma(ia);
    stream_stage.cur[stream_sidx][1] = amps_to_ma(ib);
    stream_stage.cur[stream_sidx][2] = amps_to_ma(ic);
    stream_stage.cur[stream_sidx][3] = amps_to_ma(id);
    stream_stage.cur[stream_sidx][4] = amps_to_ma(iq);
    stream_stage.cur[stream_sidx][5] = (int16_t)(uint16_t)((theta_u32 + 0x8000U) >> 16);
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
 *  ~30 kHz ADC ISR: called from ADC1_2_IRQHandler (stm32g4xx_it.c), which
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
    stream_capture(ia, ib, ic, tel_id_A, tel_iq_A, tel_theta_u32);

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

#if CONTROL_TYPE == CONTROL_TYPE_FOC
#pragma GCC pop_options   /* FOC_ISR_O2 */
#endif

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

        case CMD_SET_ANGLE_SOURCE:
            /* 0 = encoderless (observer): OK only while the bridge is off and
               no start is pending. 1 = encoder: not implemented -> REJECTED.
               Open-loop builds: 0 is an OK no-op under the same rule. */
            if ((param == 0.0f) &&
                (((st == MOTOR_STOPPED) && !cal_then_start) || (st == MOTOR_FAULT)))
            {
                angle_source = ANGLE_SRC_ENCODERLESS;
                res = ACK_OK;
            }
            break;

        case CMD_SET_HCA:
#if CONTROL_TYPE == CONTROL_TYPE_FOC
            /* any state; the ISR applies it when its conditions are met */
            if (param == 0.0f)
            {
                hca_request = 0U;
                res = ACK_OK;
            }
            else if (param == 1.0f)
            {
                hca_request = 1U;
                res = ACK_OK;
            }
#endif
            break;                       /* open loop: REJECTED */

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
    f.control_type = (uint8_t)CONTROL_TYPE;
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
    f.angle_source      = angle_source;
    f.hca_state         = hca_state;
    f.foc_phase         = foc_phase;
    f.speed_est_rpm     = speed_est_rpm;
    f.id_A              = id_filt_A;
    f.iq_A              = iq_filt_A;
    __enable_irq();
    f.reserved = 0U;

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

/** true for every command code the firmware implements. */
static bool proto_cmd_known(uint8_t cmd)
{
    switch (cmd)
    {
        case CMD_PING:
        case CMD_STREAM_START:
        case CMD_STREAM_STOP:
        case CMD_HEARTBEAT:
        case CMD_MOTOR_START:
        case CMD_MOTOR_STOP:
        case CMD_E_STOP:
        case CMD_SET_SPEED:
        case CMD_SET_RAMP:
        case CMD_RECAL:
        case CMD_CLEAR_FAULT:
        case CMD_SET_ANGLE_SOURCE:
        case CMD_SET_HCA:
            return true;
        default:
            return false;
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

    /* A valid checksum AND a known command code proves the link. Unknown
       codes (ACKed BAD_FRAME) and bad checksums do not refresh it. */
    if (proto_cmd_known(cmd))
    {
        last_link_ms = HAL_GetTick();
    }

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
        case CMD_SET_ANGLE_SOURCE:
        case CMD_SET_HCA:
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
