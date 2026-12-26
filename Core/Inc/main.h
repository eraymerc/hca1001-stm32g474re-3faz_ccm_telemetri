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
#define PROTO_SYNC1_STREAM        0x5FU   /* device -> host, V6 (0x5A was the fixed-size V1..V5 frame) */
#define PROTO_SYNC1_STATUS        0x5BU   /* device -> host */
#define PROTO_SYNC1_ACK           0x5CU   /* device -> host */
#define PROTO_SYNC1_IDENT         0x5DU   /* device -> host */
#define PROTO_SYNC1_DIAG          0x5EU   /* device -> host, 50 Hz */
#define PROTO_SYNC1_STREAM_CFG    0x60U   /* device -> host, V6: telemetry settings in force */
#define PROTO_SYNC1_TIMING        0x61U   /* device -> host, V6: PWM timing measurement */
#define PROTO_SYNC1_CMD           0xC3U   /* host -> device */

#define PROTO_VERSION             6U      /* raise it, and PROTO_IDENT_STRING, whenever a frame changes */
#define PROTO_STREAM_SAMPLES      8U      /* most samples per STREAM frame */
#define PROTO_STREAM_CHANNELS     9U      /* signals that can be selected, SIG_* */

/* Signals of the STREAM frame (bit = position in the frame) */
#define SIG_IA                    0x0001U
#define SIG_IB                    0x0002U
#define SIG_IC                    0x0004U
#define SIG_ID                    0x0008U
#define SIG_IQ                    0x0010U
#define SIG_ID_REF                0x0020U
#define SIG_IQ_REF                0x0040U
#define SIG_THETA                 0x0080U
#define SIG_SPEED                 0x0100U
#define SIG_ALL                   0x01FFU
/* Selected after reset: what start-up and steady state are judged by. The
   references follow from the settings (0, I_IF, MTPA) and theta is only needed
   for frame transformations; both can be added at run time. */
#define SIG_BOOT                  (SIG_IA | SIG_IB | SIG_IC | SIG_ID | SIG_IQ | SIG_SPEED)
#define PROTO_DIAG_NHARM          6U      /* DIAG E/U entries: k = 5, 7, 11, 13, 17, 19 */

/* DIAG vlim_flags bits (sticky since the previous DIAG frame) */
#define DIAG_FLAG_VLIM            0x01U   /* voltage limit (FOC |v_dq| or V/f amplitude cap) active */
#define DIAG_FLAG_LEG_CLAMP       0x02U   /* leg +-1 / minimum-pulse clamp active */
#define PROTO_IDENT_LEN           16U
#define PROTO_IDENT_STRING        "HCA1001_3PH_V6"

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
#define CMD_SET_OC_TRIP           0x19U   /* param: 0 software overcurrent trip disabled, nonzero enabled;
                                             any state, both builds; non-finite -> REJECTED.
                                             Enabled at every boot, never persisted. Debug aid only:
                                             the inverter's own hardware current cut and fuse remain. */

/* V6 telemetry settings. param carries a uint32_t here (same 4 bytes, not a
   float); times are in control ticks (30003.53 Hz). 0x20..0x23 only store the
   value (always ACK_OK); STREAM_APPLY checks the four values together, puts
   them into force at once and is answered by ACK + STREAM_CFG, also when it is
   REJECTED (then nothing has changed). It does not start or stop streaming;
   while streaming, the unfinished frame is discarded (it has no seq yet) and
   the new settings open a new window. REJECTED if no or an unknown signal is
   selected, the mode is unknown, or in interval mode if window is 0, period is
   above STREAM_PERIOD_MAX or shorter than the window rounded up to whole
   frames of 8 (so an interval run never needs more bandwidth than real time). */
#define CMD_STREAM_SIGNALS        0x20U   /* param: SIG_* mask */
#define CMD_STREAM_WINDOW         0x21U   /* param: samples per window */
#define CMD_STREAM_PERIOD         0x22U   /* param: samples from one window start to the next */
#define CMD_STREAM_DURATION       0x23U   /* param: samples until the run ends, 0 = until stopped */
#define CMD_STREAM_APPLY          0x24U   /* param: STREAM_MODE_* */
#define CMD_STREAM_GET            0x25U   /* ACK + STREAM_CFG */
#define CMD_TIMING_GET            0x26U   /* ACK + TIMING */
#define CMD_TIMING_RESTART        0x27U   /* start the timing measurement again, ACK + TIMING */

#define STREAM_MODE_REALTIME      0U      /* every sample until stopped */
#define STREAM_MODE_INTERVAL      1U      /* one gap-free window every period */
#define STREAM_PERIOD_MAX         108000000U  /* ~1 h */

/* STREAM_CFG reason */
#define STREAM_REASON_REPORT      0U      /* answer to STREAM_GET */
#define STREAM_REASON_APPLIED     1U
#define STREAM_REASON_REJECTED    2U
#define STREAM_REASON_FINISHED    3U      /* unsolicited: the interval run has ended, all its frames are out */

/* 1 = measure when the CCR writes land relative to the PWM update (TIMING
   frame, "PWM zamanlaması" in the GUI). 0 = no measurement code. */
#ifndef LOOP_TIMING_MEAS
#define LOOP_TIMING_MEAS          1
#endif
#define TIMING_MEAS_N             65536U  /* energised ticks per measurement, 2.2 s; then it freezes */
/* TIMING flags */
#define TIMING_FLAG_BUILT         0x01U   /* LOOP_TIMING_MEAS = 1 in this build */
#define TIMING_FLAG_ENERGISED     0x02U   /* bridge on now */
#define TIMING_FLAG_STREAMING     0x04U   /* streaming now */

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

/* STATUS prot_flags bits */
#define PROT_FLAG_OC_TRIP_DISABLED 0x01U  /* bit0: software overcurrent trip disabled (CMD_SET_OC_TRIP 0) */

/* STATUS foc_phase */
#define FOC_PH_NA                 0U      /* open-loop build, or not energised */
#define FOC_PH_ALIGN              1U
#define FOC_PH_IF                 2U
#define FOC_PH_HANDOVER           3U
#define FOC_PH_CLOSED_LOOP        4U

/** STREAM (0xA5 0x5F), V6, 17 + 2 * (signals in mask) * count bytes on the wire
 *  (19..161). data[] holds count samples, one after the other, each with the
 *  signals in mask only, in SIG_* bit order:
 *   Ia, Ib, Ic      [mA, VREF corrected, trailing half-period average]
 *   id, iq          [mA, control frame]
 *   id_ref, iq_ref  [mA, current-PI references used on that tick; 0 in open loop]
 *   theta           [round(theta/(2*pi)*65536) wrapped: the angle the modulator used]
 *   speed           [round(rpm*4) = 0.25 rpm units, saturated +-32767 (+-8191.75 rpm)]:
 *          FOC closed loop (incl. handover): observer speed w_hat_m;
 *          FOC align / I/f and open loop: speed_applied_rpm (commanded ramp)
 *  mA values are round(A*1000) saturated to +-32767.
 *  The checksum byte follows the last sample directly.
 *
 *  seq counts frames, dropped ones included, and does not move during the pause
 *  between two windows: a hole in seq always means lost data. (A control tick
 *  that never ran is not a hole, tick counts the ticks that did run: it shows
 *  as FAULT_ADC_OVERRUN in STATUS.) Samples are
 *  consecutive as long as window stays the same and seq has no hole; a new
 *  window number starts a new piece, never to be joined to the one before. */
typedef struct
{
  uint8_t  sync0;                              /* 0xA5 */
  uint8_t  sync1;                              /* 0x5F */
  uint16_t mask;                               /* SIG_* carried by this frame */
  uint8_t  count;                              /* samples, 1..8; < 8 only at the end of a window */
  uint8_t  mode;                               /* STREAM_MODE_* */
  uint16_t window;                             /* +1 at every start, settings change and interval window */
  uint32_t seq;                                /* +1 per frame, also for dropped ones */
  uint32_t tick;                               /* control tick number (isr_count) of the first sample */
  int16_t  data[PROTO_STREAM_SAMPLES * PROTO_STREAM_CHANNELS];
  uint32_t pad;                                /* room for the last, unselected signals */
} proto_stream_frame_t;
#define PROTO_STREAM_HDR_LEN      16U
#define PROTO_STREAM_LEN_MAX      (PROTO_STREAM_HDR_LEN + (2U * PROTO_STREAM_SAMPLES * PROTO_STREAM_CHANNELS) + 1U)
_Static_assert(PROTO_STREAM_LEN_MAX == 161U, "longest STREAM frame must be 161 bytes");
_Static_assert(sizeof(proto_stream_frame_t) == 164U, "STREAM ring slot must be 164 bytes");
_Static_assert(offsetof(proto_stream_frame_t, data) == PROTO_STREAM_HDR_LEN, "STREAM header must be 16 bytes");

/** STREAM_CFG (0xA5 0x60), V6, 25 bytes ("<BBBBBBHIIIIB"): the telemetry
 *  settings in force when it is sent. Answer to STREAM_APPLY / STREAM_GET, unsolicited when an
 *  interval run ends by itself. */
typedef struct __attribute__((packed))
{
  uint8_t  sync0;                              /* 0xA5 */
  uint8_t  sync1;                              /* 0x60 */
  uint8_t  reason;                             /* STREAM_REASON_* */
  uint8_t  version;                            /* PROTO_VERSION */
  uint8_t  stream_on;                          /* 1 = running (also in the pause between two windows) */
  uint8_t  mode;                               /* STREAM_MODE_* */
  uint16_t mask;                               /* SIG_* */
  uint32_t window;                             /* samples, 0 in real time */
  uint32_t period;                             /* samples, 0 in real time */
  uint32_t duration;                           /* samples, 0 = until stopped */
  uint32_t timestamp_ms;
  uint8_t  chk;
} proto_stream_cfg_frame_t;
_Static_assert(sizeof(proto_stream_cfg_frame_t) == 25U, "STREAM_CFG frame must be 25 bytes");

/** TIMING (0xA5 0x61), V6, 41 bytes ("<BBBBBBHIIIIIHHHHHHB"). Energised ticks
 *  since the last restart (TIMING_RESTART, stream start / stop / settings,
 *  SET_HCA, MOTOR_START), at most TIMING_MEAS_N. Positions are timer ticks
 *  (170 MHz) after the TIM8 update the tick belongs to: 0..arr. */
typedef struct __attribute__((packed))
{
  uint8_t  sync0;                              /* 0xA5 */
  uint8_t  sync1;                              /* 0x61 */
  uint8_t  flags;                              /* TIMING_FLAG_* */
  uint8_t  foc_phase;                          /* FOC_PH_* now */
  uint8_t  hca_state;                          /* HCA_ST_* now */
  uint8_t  reserved;                           /* 0 */
  uint16_t arr;                                /* ticks between two updates = the budget */
  uint32_t n;                                  /* energised ticks measured */
  uint32_t n_hca;                              /* of which with the HCA engaged (+-1 tick) */
  uint32_t n_late;                             /* CCR written after the next update: one PWM half period late */
  uint32_t pos_sum;                            /* position of the last CCR write */
  uint32_t cyc_sum;                            /* CPU cycles from ISR entry to the last CCR write */
  uint16_t pos_min;                            /* min/max over the ticks that were not late */
  uint16_t pos_max;
  uint16_t entry_max;                          /* latest position of the ISR entry */
  uint16_t cyc_min;
  uint16_t cyc_max;
  uint16_t isr_max;                            /* longest whole ISR [CPU cycles] */
  uint8_t  chk;
} proto_timing_frame_t;
_Static_assert(sizeof(proto_timing_frame_t) == 41U, "TIMING frame must be 41 bytes");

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
  uint8_t  prot_flags;                         /* PROT_FLAG_*: bit0 = SW OC trip disabled, other bits 0 */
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
_Static_assert(offsetof(proto_status_frame_t, prot_flags)    == 53U, "STATUS prot_flags offset");
_Static_assert(offsetof(proto_status_frame_t, speed_est_rpm) == 54U, "STATUS speed_est offset");
_Static_assert(offsetof(proto_status_frame_t, id_A)          == 58U, "STATUS id_A offset");
_Static_assert(offsetof(proto_status_frame_t, iq_A)          == 62U, "STATUS iq_A offset");
_Static_assert(offsetof(proto_status_frame_t, chk)           == 66U, "STATUS checksum offset");

/** DIAG (0xA5 0x5E), 79 bytes ("<BBIfffffBBBB6f6fB"), 50 Hz, always sent.
 *  Zeros where a quantity does not exist (open loop, bridge off, HCA not
 *  running). E_mag/U_mag: alpha-axis HCA, k = 5, 7, 11, 13, 17, 19. */
typedef struct __attribute__((packed))
{
  uint8_t  sync0;                              /* 0xA5 */
  uint8_t  sync1;                              /* 0x5E */
  uint32_t timestamp_ms;
  float    pll_err;                            /* eps = sin(theta_obs - theta_hat) */
  float    flux_ratio;                         /* |eta| / psi_a_ref */
  float    vd;                                 /* [V] dq command after the limit */
  float    vq;                                 /* [V] */
  float    v_mag_unlim;                        /* [V] |v_dq| before the limit */
  uint8_t  vlim_flags;                         /* DIAG_FLAG_*, sticky since the last DIAG */
  uint8_t  n_harm;                             /* PROTO_DIAG_NHARM (6) */
  uint8_t  hca_state;                          /* HCA_ST_*, as in STATUS */
  uint8_t  reserved;                           /* 0 */
  float    E_mag[PROTO_DIAG_NHARM];            /* [A] harmonic amplitude seen by the HCA */
  float    U_mag[PROTO_DIAG_NHARM];            /* [V] injected harmonic amplitude */
  uint8_t  chk;
} proto_diag_frame_t;
_Static_assert(sizeof(proto_diag_frame_t) == 79U, "DIAG frame must be 79 bytes");
_Static_assert(offsetof(proto_diag_frame_t, timestamp_ms) == 2U,  "DIAG timestamp offset");
_Static_assert(offsetof(proto_diag_frame_t, pll_err)      == 6U,  "DIAG pll_err offset");
_Static_assert(offsetof(proto_diag_frame_t, flux_ratio)   == 10U, "DIAG flux_ratio offset");
_Static_assert(offsetof(proto_diag_frame_t, vd)           == 14U, "DIAG vd offset");
_Static_assert(offsetof(proto_diag_frame_t, vq)           == 18U, "DIAG vq offset");
_Static_assert(offsetof(proto_diag_frame_t, v_mag_unlim)  == 22U, "DIAG v_mag_unlim offset");
_Static_assert(offsetof(proto_diag_frame_t, vlim_flags)   == 26U, "DIAG vlim_flags offset");
_Static_assert(offsetof(proto_diag_frame_t, n_harm)       == 27U, "DIAG n_harm offset");
_Static_assert(offsetof(proto_diag_frame_t, hca_state)    == 28U, "DIAG hca_state offset");
_Static_assert(offsetof(proto_diag_frame_t, reserved)     == 29U, "DIAG reserved offset");
_Static_assert(offsetof(proto_diag_frame_t, E_mag)        == 30U, "DIAG E_mag offset");
_Static_assert(offsetof(proto_diag_frame_t, U_mag)        == 54U, "DIAG U_mag offset");
_Static_assert(offsetof(proto_diag_frame_t, chk)          == 78U, "DIAG checksum offset");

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
  char    id[PROTO_IDENT_LEN];                 /* PROTO_IDENT_STRING, null padded */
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
  float   param;                               /* 0x20..0x24: uint32_t in the same bytes */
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
