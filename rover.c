/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c (Final Rover Code - Copy into Core/Src/main.c)
  * @brief          : TerraNav Final Rover Firmware (Novelties 1, 3, 4, 5)
  * @board          : STM32F446RE Nucleo-64
  * @team           : Kalman X (26NGB20215)
  *
  * UPGRADES IN THIS BUILD:
  *   - Hardware TIM1/TIM2 1kHz PWM on PA8, PA9, PA10, PB3 (zero motor stutter!)
  *   - Hardware SPI1 Register Driver for SX1278 LoRa (non-blocking TX!)
  *   - Deterministic Novelty 4 Reflex Avoidance:
  *       STOP (250ms) -> STEP BACKWARD (400ms) -> DECIDE L/R & TURN (550ms) -> RESUME
  *
  * HARDWARE PINOUT:
  *   1. LoRa (SPI1)    : SCK->PA5, MISO->PA6, MOSI->PA7, NSS->PB6, RST->PC7, DIO0->PB4
  *   2. L298N Motors   : IN1->PA8, IN2->PA9, IN3->PA10, IN4->PB3
  *   3. LM393 Encoders : Left->PC0 (EXTI0 Rising), Right->PC1 (EXTI1 Rising)
  *   4. MPU-6050 (I2C1): SCL->PB8, SDA->PB9
  *   5. Ultrasonics x3 : Right (TRIG PB0, ECHO PB1)
  *                       Left  (TRIG PA4, ECHO PB10 [D6])
  *                       Centre(TRIG PA0, ECHO PA1)
  *   6. USB PuTTY      : USART2 (PA2/PA3) @ 115200 baud
  ******************************************************************************
  */
/* USER CODE END Header */

#include "main.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define USE_USB_SERIAL_DEBUG 1

/* =========================================================================
 * 1. FINAL PIN DEFINITIONS
 * ========================================================================= */
#define LEFT_INVERT         0
#define RIGHT_INVERT        1

/* 3x HC-SR04 Ultrasonics */
#define TRIG_RIGHT_PORT     GPIOB
#define TRIG_RIGHT_PIN      GPIO_PIN_0
#define ECHO_RIGHT_PORT     GPIOB
#define ECHO_RIGHT_PIN      GPIO_PIN_1

#define TRIG_LEFT_PORT      GPIOA
#define TRIG_LEFT_PIN       GPIO_PIN_4
#define ECHO_LEFT_PORT      GPIOB
#define ECHO_LEFT_PIN       GPIO_PIN_10   // Arduino D6

#define TRIG_CENTER_PORT    GPIOA
#define TRIG_CENTER_PIN     GPIO_PIN_0
#define ECHO_CENTER_PORT    GPIOA
#define ECHO_CENTER_PIN     GPIO_PIN_1

/* LoRa SX1278 (Hardware SPI1) */
#define LORA_NSS_PORT       GPIOB
#define LORA_NSS_PIN        GPIO_PIN_6
#define LORA_RST_PORT       GPIOC
#define LORA_RST_PIN        GPIO_PIN_7
#define LORA_DIO0_PORT      GPIOB
#define LORA_DIO0_PIN       GPIO_PIN_4

/* =========================================================================
 * 2. TUNING & NOVELTY PARAMETERS
 * ========================================================================= */
#define WHEEL_RADIUS_M      0.033f
#define ENCODER_PPR         20.0f
#define MPU6050_ADDR        (0x68 << 1)

/* Motor Speeds (0..100%) */
#define DRIVE_SPEED_PCT     70
#define TURN_SPEED_PCT      75
#define BACK_SPEED_PCT      65

/* Novelty 1: Slip-Aware AEKF */
#define SLIP_THRESHOLD_MPS  0.22f
#define R_ENC_NOMINAL       0.02f
#define R_ENC_INFLATED      2.00f

/* Novelty 4: Two-Zone Long-Range Obstacle Avoidance Thresholds */
#define OBSTACLE_STEER_CM   65       // Early path-change turn starts at 65 cm (before impact!)
#define SIDE_STEER_CM       45       // Early side veer starts below 45 cm
#define OBSTACLE_DIST_CM    40       // Emergency reflex: STOP -> STEP BACK -> TURN below 40 cm
#define SIDE_OBSTACLE_CM    28       // Side emergency reflex threshold

/* Novelty 3: LoRa Breadcrumb FSM & Crater Feedback */
#define MAX_BREADCRUMBS     32
#define BREADCRUMB_STEP_M   0.25f
#define WAYPOINT_REACH_M    0.18f
#define LORA_ACK_BYTE       0xAC
#define COMM_LOSS_MS        2800
#define CRATER_TILT_DEG     22.0f

/* Novelty 5: Onboard 2D Occupancy Grid & A* Path Planner */
#define GRID_N              15       // 15 x 15 cells (25 cm/cell -> 3.75m x 3.75m, <0.3ms!)
#define GRID_CELL_M         0.25f
#define GRID_HALF           (GRID_N / 2)
#define GRID_NODES          (GRID_N * GRID_N)

typedef enum {
  FSM_CONNECTED = 0,
  FSM_COMM_LOSS = 1,
  FSM_RETURNING = 2,
  FSM_RECOVERED = 3
} BreadcrumbFSM_t;

typedef enum {
  AVOID_NONE = 0,
  AVOID_STOP,
  AVOID_STEP_BACK,
  AVOID_TURN,
  AVOID_SETTLE
} AvoidState_t;

typedef struct {
  float x_m;
  float y_m;
} Waypoint_t;

/* =========================================================================
 * 3. BINARY LORA PACKET (24 BYTES - MATCHES ESP32 & DASHBOARD)
 * ========================================================================= */
typedef struct __attribute__((packed)) {
  uint8_t  sync;        // 0xAA
  int16_t  raw_x_cm;
  int16_t  raw_y_cm;
  int16_t  ekf_x_cm;
  int16_t  ekf_y_cm;
  int16_t  yaw_ddeg;
  int16_t  v_wh_cms;
  int16_t  v_ekf_cms;
  uint16_t r_enc_milli;
  uint8_t  k_gain_pct;
  uint8_t  dist_l_cm;
  uint8_t  dist_c_cm;
  uint8_t  dist_r_cm;
  uint8_t  bc_count;
  uint8_t  fsm_state;
  uint8_t  flags;
} RoverBinaryPacket;

/* =========================================================================
 * 4. GLOBALS & STATE
 * ========================================================================= */
I2C_HandleTypeDef hi2c1;

volatile uint32_t left_ticks_total  = 0;
volatile uint32_t right_ticks_total = 0;

static float bias_ax = 0.0f;
static float bias_gz = 0.0f;

static float raw_x_m     = 0.0f;
static float raw_y_m     = 0.0f;
static float ekf_x_m     = 0.0f;
static float ekf_y_m     = 0.0f;
static float ekf_v_mps   = 0.0f;
static float P_v         = 0.1f;
static float heading_rad = 0.0f;
static float R_enc_cur   = R_ENC_NOMINAL;
static float K_gain_cur  = 0.80f;

static int auto_mode      = 1;
static int manual_l       = 0;
static int manual_r       = 0;
static int speed_scale    = 10; // 3..10 (10 = 100% of configured speed)

/* Reflex Obstacle Avoidance FSM */
static AvoidState_t avoid_state = AVOID_NONE;
static uint32_t avoid_timer_ms  = 0;
static int avoid_turn_dir       = 1;  // +1: Turn Left, -1: Turn Right
static int proactive_dir        = 0;  // +1: Proactive steer Left, -1: Right

/* Flags & Sonar */
static uint8_t slip_flag   = 0;
static uint8_t bumper_flag = 0;
static uint8_t crater_flag = 0;
static uint8_t lora_ok     = 0;
static uint8_t lora_tx_busy = 0;
static uint32_t lora_tx_start_ms = 0;

static uint32_t dist_l_cm = 150;
static uint32_t dist_c_cm = 150;
static uint32_t dist_r_cm = 150;

/* Novelty 3: Circular Breadcrumb Buffer & FSM */
static Waypoint_t bc_buf[MAX_BREADCRUMBS];
static uint8_t bc_head  = 0;
static uint8_t bc_count = 0;
static float last_bc_x  = 0.0f;
static float last_bc_y  = 0.0f;
static BreadcrumbFSM_t fsm_state = FSM_CONNECTED;
static uint32_t last_ack_ms      = 0;
static uint32_t comm_loss_ts_ms  = 0;
static uint32_t recovered_ts_ms  = 0;

/* Novelty 5: 2D Local Occupancy Grid & A* Planner */
static uint8_t occ_grid[GRID_N][GRID_N];
static float astar_goal_x = 2.00f;
static float astar_goal_y = 0.00f;
static float astar_target_yaw = 0.0f;
static uint8_t astar_has_path = 0;

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);

/* =========================================================================
 * 5. BARE-METAL USART2 (PuTTY @ 115200) & DWT TIMER
 * ========================================================================= */
#if USE_USB_SERIAL_DEBUG
static void BareMetal_USART2_Init(void) {
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_USART2_CLK_ENABLE();

  GPIO_InitTypeDef g = {0};
  g.Pin       = GPIO_PIN_2 | GPIO_PIN_3;
  g.Mode      = GPIO_MODE_AF_PP;
  g.Pull      = GPIO_PULLUP;
  g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
  g.Alternate = GPIO_AF7_USART2;
  HAL_GPIO_Init(GPIOA, &g);

  USART2->CR1 = 0;
  USART2->BRR = (HAL_RCC_GetPCLK1Freq() + 57600U) / 115200U;
  USART2->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

int __io_putchar(int ch) {
  while ((USART2->SR & USART_SR_TXE) == 0);
  USART2->DR = (uint8_t)ch;
  return ch;
}

static int BareMetal_USART2_ReadByte(uint8_t *out) {
  if (USART2->SR & USART_SR_RXNE) {
    *out = (uint8_t)(USART2->DR & 0xFF);
    return 1;
  }
  return 0;
}
#endif

static void DWT_Delay_Init(void) {
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void delay_us(uint32_t us) {
  uint32_t start = DWT->CYCCNT;
  uint32_t ticks = us * (SystemCoreClock / 1000000);
  while ((DWT->CYCCNT - start) < ticks);
}

/* =========================================================================
 * 6. HARDWARE PWM MOTOR DRIVER (TIM1: PA8/9/10, TIM2: PB3) -> ZERO JITTER!
 * ========================================================================= */
static void Hardware_PWM_Init(void) {
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_TIM1_CLK_ENABLE();
  __HAL_RCC_TIM2_CLK_ENABLE();

  GPIO_InitTypeDef g = {0};
  g.Mode      = GPIO_MODE_AF_PP;
  g.Pull      = GPIO_NOPULL;
  g.Speed     = GPIO_SPEED_FREQ_HIGH;

  // PA8 (TIM1_CH1), PA9 (TIM1_CH2), PA10 (TIM1_CH3)
  g.Pin       = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10;
  g.Alternate = GPIO_AF1_TIM1;
  HAL_GPIO_Init(GPIOA, &g);

  // PB3 (TIM2_CH2)
  g.Pin       = GPIO_PIN_3;
  g.Alternate = GPIO_AF1_TIM2;
  HAL_GPIO_Init(GPIOB, &g);

  // 84 MHz / 84 = 1 MHz timer tick, ARR = 999 -> 1 kHz smooth hardware PWM
  TIM1->PSC   = 83;
  TIM1->ARR   = 999;
  TIM1->CCMR1 = (6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE |
                (6U << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
  TIM1->CCMR2 = (6U << TIM_CCMR2_OC3M_Pos) | TIM_CCMR2_OC3PE;
  TIM1->CCER  = TIM_CCER_CC1E | TIM_CCER_CC2E | TIM_CCER_CC3E;
  TIM1->BDTR  = TIM_BDTR_MOE;
  TIM1->CCR1  = 0;
  TIM1->CCR2  = 0;
  TIM1->CCR3  = 0;
  TIM1->EGR   = TIM_EGR_UG;
  TIM1->CR1   = TIM_CR1_ARPE | TIM_CR1_CEN;

  TIM2->PSC   = 83;
  TIM2->ARR   = 999;
  TIM2->CCMR1 = (6U << TIM_CCMR1_OC2M_Pos) | TIM_CCMR1_OC2PE;
  TIM2->CCER  = TIM_CCER_CC2E;
  TIM2->CCR2  = 0;
  TIM2->EGR   = TIM_EGR_UG;
  TIM2->CR1   = TIM_CR1_ARPE | TIM_CR1_CEN;
}

static void drive_pct(int left_pct, int right_pct) {
  if (LEFT_INVERT)  left_pct  = -left_pct;
  if (RIGHT_INVERT) right_pct = -right_pct;

  int l_pwm = abs(left_pct) * 10;
  int r_pwm = abs(right_pct) * 10;
  if (l_pwm > 999) l_pwm = 999;
  if (r_pwm > 999) r_pwm = 999;

  // Left Motor (PA8 = TIM1_CH1, PA9 = TIM1_CH2)
  if (left_pct > 0) {
    TIM1->CCR1 = (uint32_t)l_pwm;
    TIM1->CCR2 = 0;
  } else if (left_pct < 0) {
    TIM1->CCR1 = 0;
    TIM1->CCR2 = (uint32_t)l_pwm;
  } else {
    TIM1->CCR1 = 0;
    TIM1->CCR2 = 0;
  }

  // Right Motor (PA10 = TIM1_CH3, PB3 = TIM2_CH2)
  if (right_pct > 0) {
    TIM1->CCR3 = (uint32_t)r_pwm;
    TIM2->CCR2 = 0;
  } else if (right_pct < 0) {
    TIM1->CCR3 = 0;
    TIM2->CCR2 = (uint32_t)r_pwm;
  } else {
    TIM1->CCR3 = 0;
    TIM2->CCR2 = 0;
  }
}

/* =========================================================================
 * 7. HC-SR04 ULTRASONIC READER (12ms max echo window = ~200 cm long range)
 * ========================================================================= */
static uint32_t Sonar_Read(GPIO_TypeDef *tp, uint16_t tpin, GPIO_TypeDef *ep, uint16_t epin) {
  if (HAL_GPIO_ReadPin(ep, epin) == GPIO_PIN_SET) {
    return 200; // Guard against echo pin stuck HIGH
  }

  HAL_GPIO_WritePin(tp, tpin, GPIO_PIN_RESET);
  delay_us(2);
  HAL_GPIO_WritePin(tp, tpin, GPIO_PIN_SET);
  delay_us(10);
  HAL_GPIO_WritePin(tp, tpin, GPIO_PIN_RESET);

  uint32_t cpu_mhz = SystemCoreClock / 1000000U;
  uint32_t t0 = DWT->CYCCNT;
  uint32_t wait_rise = 5000U * cpu_mhz; // Up to 5 ms for HC-SR04 echo rise
  while (HAL_GPIO_ReadPin(ep, epin) == GPIO_PIN_RESET) {
    if ((DWT->CYCCNT - t0) > wait_rise) return 200;
  }

  uint32_t echo_start = DWT->CYCCNT;
  uint32_t max_echo = 12000U * cpu_mhz; // 12 ms (~206 cm range)
  while (HAL_GPIO_ReadPin(ep, epin) == GPIO_PIN_SET) {
    if ((DWT->CYCCNT - echo_start) > max_echo) return 200;
  }
  uint32_t pulse_us = (DWT->CYCCNT - echo_start) / cpu_mhz;
  uint32_t cm = pulse_us / 58U;
  if (cm < 2U) return 2U;
  return (cm > 200U) ? 200U : cm;
}

/* =========================================================================
 * 8. HARDWARE SPI1 + SX1278 LORA DRIVER (NON-BLOCKING TX!)
 * ========================================================================= */
#define REG_FIFO                 0x00
#define REG_OP_MODE              0x01
#define REG_FRF_MSB              0x06
#define REG_FRF_MID              0x07
#define REG_FRF_LSB              0x08
#define REG_PA_CONFIG            0x09
#define REG_LNA                  0x0C
#define REG_FIFO_ADDR_PTR        0x0D
#define REG_FIFO_TX_BASE_ADDR    0x0E
#define REG_FIFO_RX_BASE_ADDR    0x0F
#define REG_FIFO_RX_CURRENT_ADDR 0x10
#define REG_IRQ_FLAGS            0x12
#define REG_RX_NB_BYTES          0x13
#define REG_MODEM_CONFIG_1       0x1D
#define REG_MODEM_CONFIG_2       0x1E
#define REG_PAYLOAD_LENGTH       0x22
#define REG_MODEM_CONFIG_3       0x26
#define REG_SYNC_WORD            0x39
#define REG_VERSION              0x42

static void BareMetal_SPI1_Init(void) {
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_SPI1_CLK_ENABLE();

  GPIO_InitTypeDef g = {0};
  g.Pin       = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
  g.Mode      = GPIO_MODE_AF_PP;
  g.Pull      = GPIO_NOPULL;
  g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
  g.Alternate = GPIO_AF5_SPI1;
  HAL_GPIO_Init(GPIOA, &g);

  // Master, Software NSS, 8-bit, Mode 0 (CPOL=0, CPHA=0), BR = fPCLK/32 (2.6 MHz)
  SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_BR_2;
  SPI1->CR1 |= SPI_CR1_SPE;
}

static uint8_t SPI1_Transfer(uint8_t byte_out) {
  while ((SPI1->SR & SPI_SR_TXE) == 0);
  *((__IO uint8_t *)&SPI1->DR) = byte_out;
  while ((SPI1->SR & SPI_SR_RXNE) == 0);
  return *((__IO uint8_t *)&SPI1->DR);
}

static uint8_t LoRa_ReadReg(uint8_t addr) {
  HAL_GPIO_WritePin(LORA_NSS_PORT, LORA_NSS_PIN, GPIO_PIN_RESET);
  SPI1_Transfer((uint8_t)(addr & 0x7F));
  uint8_t val = SPI1_Transfer(0x00);
  HAL_GPIO_WritePin(LORA_NSS_PORT, LORA_NSS_PIN, GPIO_PIN_SET);
  return val;
}

static void LoRa_WriteReg(uint8_t addr, uint8_t val) {
  HAL_GPIO_WritePin(LORA_NSS_PORT, LORA_NSS_PIN, GPIO_PIN_RESET);
  SPI1_Transfer((uint8_t)(addr | 0x80));
  SPI1_Transfer(val);
  HAL_GPIO_WritePin(LORA_NSS_PORT, LORA_NSS_PIN, GPIO_PIN_SET);
}

static uint8_t LoRa_Init(uint8_t *out_ver) {
  BareMetal_SPI1_Init();

  HAL_GPIO_WritePin(LORA_NSS_PORT, LORA_NSS_PIN, GPIO_PIN_SET);
  HAL_GPIO_WritePin(LORA_RST_PORT, LORA_RST_PIN, GPIO_PIN_RESET);
  HAL_Delay(15);
  HAL_GPIO_WritePin(LORA_RST_PORT, LORA_RST_PIN, GPIO_PIN_SET);
  HAL_Delay(15);

  uint8_t ver = LoRa_ReadReg(REG_VERSION);
  if (out_ver) *out_ver = ver;
  if (ver != 0x12) {
    return 0;
  }

  LoRa_WriteReg(REG_OP_MODE, 0x80); // Sleep + LoRa
  HAL_Delay(5);
  LoRa_WriteReg(REG_FRF_MSB, 0x6C); // 433.0 MHz
  LoRa_WriteReg(REG_FRF_MID, 0x40);
  LoRa_WriteReg(REG_FRF_LSB, 0x00);
  LoRa_WriteReg(REG_FIFO_TX_BASE_ADDR, 0x00);
  LoRa_WriteReg(REG_FIFO_RX_BASE_ADDR, 0x00);
  LoRa_WriteReg(REG_LNA, 0x23);
  LoRa_WriteReg(REG_PA_CONFIG, 0x8F);       // +17 dBm PA_BOOST
  LoRa_WriteReg(REG_MODEM_CONFIG_1, 0x72);  // BW 125kHz, CR 4/5
  LoRa_WriteReg(REG_MODEM_CONFIG_2, 0x74);  // SF7, CRC ON
  LoRa_WriteReg(REG_MODEM_CONFIG_3, 0x04);  // AGC Auto
  LoRa_WriteReg(REG_SYNC_WORD, 0x12);
  LoRa_WriteReg(REG_OP_MODE, 0x85);         // RX Continuous
  return 1;
}

static void LoRa_StartTxBinary(const uint8_t *data, uint8_t len) {
  if (!lora_ok || lora_tx_busy) return;
  LoRa_WriteReg(REG_OP_MODE, 0x81); // Standby
  LoRa_WriteReg(REG_FIFO_ADDR_PTR, 0x00);
  for (uint8_t i = 0; i < len; i++) {
    LoRa_WriteReg(REG_FIFO, data[i]);
  }
  LoRa_WriteReg(REG_PAYLOAD_LENGTH, len);
  LoRa_WriteReg(REG_IRQ_FLAGS, 0xFF);
  LoRa_WriteReg(REG_OP_MODE, 0x83); // Start TX (returns immediately in <0.2ms!)
  lora_tx_start_ms = HAL_GetTick();
  lora_tx_busy = 1;
}

static void LoRa_ServiceTxAndRx(uint32_t now, uint8_t *has_rx, uint8_t *rx_val) {
  *has_rx = 0;
  if (!lora_ok) return;

  uint8_t irq = LoRa_ReadReg(REG_IRQ_FLAGS);
  if (lora_tx_busy) {
    if ((irq & 0x08) || (now - lora_tx_start_ms) > 100) { // TxDone or 100ms safety timeout
      LoRa_WriteReg(REG_IRQ_FLAGS, 0xFF);
      LoRa_WriteReg(REG_OP_MODE, 0x85); // Switch to RX Continuous to catch ACK
      lora_tx_busy = 0;
    }
    return;
  }

  if (irq & 0x40) { // RxDone
    uint8_t len  = LoRa_ReadReg(REG_RX_NB_BYTES);
    uint8_t addr = LoRa_ReadReg(REG_FIFO_RX_CURRENT_ADDR);
    LoRa_WriteReg(REG_FIFO_ADDR_PTR, addr);
    if (len > 0 && !(irq & 0x20)) {
      *rx_val = LoRa_ReadReg(REG_FIFO);
      *has_rx = 1;
    }
    LoRa_WriteReg(REG_IRQ_FLAGS, 0xFF);
  }
}

/* =========================================================================
 * 9. NOVELTY 3: CIRCULAR BREADCRUMB BUFFER & RETURN-TO-LINK NAVIGATION
 * ========================================================================= */
static void Breadcrumb_Push(float x_m, float y_m) {
  bc_buf[bc_head].x_m = x_m;
  bc_buf[bc_head].y_m = y_m;
  bc_head = (bc_head + 1) % MAX_BREADCRUMBS;
  if (bc_count < MAX_BREADCRUMBS) bc_count++;
  last_bc_x = x_m;
  last_bc_y = y_m;
}

static uint8_t Breadcrumb_PeekLast(Waypoint_t *wp) {
  if (bc_count == 0) return 0;
  uint8_t idx = (bc_head == 0) ? (MAX_BREADCRUMBS - 1) : (bc_head - 1);
  *wp = bc_buf[idx];
  return 1;
}

static void Breadcrumb_PopLast(void) {
  if (bc_count == 0) return;
  bc_head = (bc_head == 0) ? (MAX_BREADCRUMBS - 1) : (bc_head - 1);
  bc_count--;
}

static void Breadcrumb_NavigateReturn(int *out_l, int *out_r) {
  Waypoint_t target;
  if (!Breadcrumb_PeekLast(&target)) {
    *out_l = 0; *out_r = 0;
    return;
  }

  float dx = target.x_m - ekf_x_m;
  float dy = target.y_m - ekf_y_m;
  if (hypotf(dx, dy) < WAYPOINT_REACH_M) {
    Breadcrumb_PopLast();
    if (!Breadcrumb_PeekLast(&target)) {
      *out_l = 0; *out_r = 0;
      return;
    }
    dx = target.x_m - ekf_x_m;
    dy = target.y_m - ekf_y_m;
  }

  float target_yaw = atan2f(dy, dx);
  float err = target_yaw - heading_rad;
  while (err > M_PI)  err -= (2.0f * M_PI);
  while (err < -M_PI) err += (2.0f * M_PI);

  if (dist_c_cm < OBSTACLE_DIST_CM) {
    *out_l = -TURN_SPEED_PCT; *out_r = TURN_SPEED_PCT;
  } else if (fabsf(err) > 0.45f) {
    if (err > 0.0f) { *out_l = -TURN_SPEED_PCT; *out_r =  TURN_SPEED_PCT; }
    else            { *out_l =  TURN_SPEED_PCT; *out_r = -TURN_SPEED_PCT; }
  } else {
    *out_l = DRIVE_SPEED_PCT; *out_r = DRIVE_SPEED_PCT;
  }
}

/* =========================================================================
 * 10. NOVELTY 5: ONBOARD 2D OCCUPANCY GRID & FAST A* PATH PLANNER
 * ========================================================================= */
static int WorldToGrid(float x_m, float y_m, int *gx, int *gy) {
  int ix = (int)roundf(x_m / GRID_CELL_M) + GRID_HALF;
  int iy = (int)roundf(y_m / GRID_CELL_M) + GRID_HALF;
  if (ix < 0 || ix >= GRID_N || iy < 0 || iy >= GRID_N) return 0;
  *gx = ix; *gy = iy;
  return 1;
}

static void Grid_UpdateSonar(float rx_m, float ry_m, float yaw, uint32_t d_cm, float offset_rad) {
  if (d_cm <= 2 || d_cm >= 160) return;
  float d_m = (float)d_cm / 100.0f;
  float ang = yaw + offset_rad;
  int gx, gy;
  if (WorldToGrid(rx_m + d_m * cosf(ang), ry_m + d_m * sinf(ang), &gx, &gy)) {
    occ_grid[gy][gx] = 1;
  }
}

static void AStar_PlanStep(void) {
  int sx, sy, gx, gy;
  if (!WorldToGrid(ekf_x_m, ekf_y_m, &sx, &sy) ||
      !WorldToGrid(astar_goal_x, astar_goal_y, &gx, &gy)) {
    astar_has_path = 0;
    return;
  }

  if (hypotf(astar_goal_x - ekf_x_m, astar_goal_y - ekf_y_m) < 0.35f) {
    astar_goal_x += 1.25f * cosf(heading_rad);
    astar_goal_y += 1.25f * sinf(heading_rad);
    if (!WorldToGrid(astar_goal_x, astar_goal_y, &gx, &gy)) return;
  }

  static uint16_t g_cost[GRID_NODES];
  static uint16_t f_cost[GRID_NODES];
  static int16_t  parent[GRID_NODES];
  static uint8_t  state[GRID_NODES];

  for (int i = 0; i < GRID_NODES; i++) {
    g_cost[i] = 0xFFFF; f_cost[i] = 0xFFFF; parent[i] = -1; state[i] = 0;
  }

  int start_id = sy * GRID_N + sx;
  int goal_id  = gy * GRID_N + gx;
  g_cost[start_id] = 0;
  f_cost[start_id] = (uint16_t)(abs(gx - sx) + abs(gy - sy));
  state[start_id]  = 1;

  const int dx[4] = { 1, -1, 0,  0 };
  const int dy[4] = { 0,  0, 1, -1 };

  int found = 0;
  for (int iter = 0; iter < 120; iter++) {
    int cur = -1;
    uint16_t best_f = 0xFFFF;
    for (int i = 0; i < GRID_NODES; i++) {
      if (state[i] == 1 && f_cost[i] < best_f) { best_f = f_cost[i]; cur = i; }
    }
    if (cur < 0) break;
    if (cur == goal_id) { found = 1; break; }
    state[cur] = 2;

    int cx = cur % GRID_N, cy = cur / GRID_N;
    for (int d = 0; d < 4; d++) {
      int nx = cx + dx[d], ny = cy + dy[d];
      if (nx < 0 || nx >= GRID_N || ny < 0 || ny >= GRID_N) continue;
      if (occ_grid[ny][nx] == 1 && (nx != gx || ny != gy)) continue;
      int nid = ny * GRID_N + nx;
      if (state[nid] == 2) continue;
      uint16_t tent_g = g_cost[cur] + 1;
      if (tent_g < g_cost[nid]) {
        parent[nid] = (int16_t)cur;
        g_cost[nid] = tent_g;
        f_cost[nid] = tent_g + (uint16_t)(abs(gx - nx) + abs(gy - ny));
        state[nid]  = 1;
      }
    }
  }

  if (!found) { astar_has_path = 0; return; }
  int step = goal_id;
  while (parent[step] != -1 && parent[step] != start_id) step = parent[step];
  float wx = (float)((step % GRID_N) - GRID_HALF) * GRID_CELL_M;
  float wy = (float)((step / GRID_N) - GRID_HALF) * GRID_CELL_M;
  astar_target_yaw = atan2f(wy - ekf_y_m, wx - ekf_x_m);
  astar_has_path = 1;
}

static void Handle_DriveCommand(uint8_t c, uint32_t now) {
  if (c == LORA_ACK_BYTE) {
    last_ack_ms = now;
    if (fsm_state == FSM_COMM_LOSS || fsm_state == FSM_RETURNING) {
      fsm_state = FSM_RECOVERED;
      recovered_ts_ms = now;
      drive_pct(0, 0);
    }
    return;
  }

  switch (c) {
    case 'w': auto_mode = 1; fsm_state = FSM_CONNECTED; avoid_state = AVOID_NONE; break;
    case 's': auto_mode = 0; manual_l = -DRIVE_SPEED_PCT; manual_r = -DRIVE_SPEED_PCT; break;
    case 'a': auto_mode = 0; manual_l = -TURN_SPEED_PCT;  manual_r =  TURN_SPEED_PCT; break;
    case 'd': auto_mode = 0; manual_l =  TURN_SPEED_PCT;  manual_r = -TURN_SPEED_PCT; break;
    case 'x': case ' ': auto_mode = 0; manual_l = 0; manual_r = 0; drive_pct(0, 0); break;
    case 'r': fsm_state = FSM_RETURNING; break;
    case '+': if (speed_scale < 10) speed_scale++; break;
    case '-': if (speed_scale > 4)  speed_scale--; break;
  }
}

/* =========================================================================
 * 11. MAIN APPLICATION
 * ========================================================================= */
int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  Hardware_PWM_Init();
#if USE_USB_SERIAL_DEBUG
  BareMetal_USART2_Init();
#endif
  MX_I2C1_Init();
  DWT_Delay_Init();

  drive_pct(0, 0);
  memset(occ_grid, 0, sizeof(occ_grid));

#if USE_USB_SERIAL_DEBUG
  printf("\r\n========================================================\r\n");
  printf("   KALMAN X: FINAL ROVER FIRMWARE (HW PWM + HW SPI1)    \r\n");
  printf("========================================================\r\n");
#endif

  uint8_t lora_ver = 0;
  lora_ok = LoRa_Init(&lora_ver);
#if USE_USB_SERIAL_DEBUG
  printf(lora_ok ? "[OK] LoRa SX1278 (VER=0x%02X) @ 433 MHz\r\n"
                 : "[WARN] LoRa VER=0x%02X (expected 0x12) - check PA5/6/7, PB6, PC7\r\n", lora_ver);
  dist_l_cm = Sonar_Read(TRIG_LEFT_PORT, TRIG_LEFT_PIN, ECHO_LEFT_PORT, ECHO_LEFT_PIN);
  HAL_Delay(20);
  dist_c_cm = Sonar_Read(TRIG_CENTER_PORT, TRIG_CENTER_PIN, ECHO_CENTER_PORT, ECHO_CENTER_PIN);
  HAL_Delay(20);
  dist_r_cm = Sonar_Read(TRIG_RIGHT_PORT, TRIG_RIGHT_PIN, ECHO_RIGHT_PORT, ECHO_RIGHT_PIN);
  printf("[SONAR BOOT] L=%lu cm, C=%lu cm, R=%lu cm\r\n",
         (unsigned long)dist_l_cm, (unsigned long)dist_c_cm, (unsigned long)dist_r_cm);
  printf("[CALIB] Keep rover still for 2 seconds...\r\n");
#endif

  uint8_t pwr = 0x01, dlpf = 0x03;
  HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, 0x6B, 1, &pwr, 1, 100);
  HAL_Delay(30);
  HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, 0x1A, 1, &dlpf, 1, 100);

  float sum_ax = 0.0f, sum_gz = 0.0f;
  const int CALIB_SAMPLES = 200;
  for (int i = 0; i < CALIB_SAMPLES; i++) {
    uint8_t buf[14];
    if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, 0x3B, 1, buf, 14, 50) == HAL_OK) {
      int16_t raw_ax = (int16_t)((buf[0] << 8) | buf[1]);
      int16_t raw_gz = (int16_t)((buf[12] << 8) | buf[13]);
      sum_ax += (float)raw_ax * (9.80665f / 16384.0f);
      sum_gz += (float)raw_gz;
    }
    HAL_Delay(10);
  }
  bias_ax = sum_ax / CALIB_SAMPLES;
  bias_gz = (sum_gz / CALIB_SAMPLES) * (3.14159f / (180.0f * 131.0f));
  Breadcrumb_Push(0.0f, 0.0f);

#if USE_USB_SERIAL_DEBUG
  printf("[OK] Ready! Hardware PWM + Reflex Avoidance active.\r\n");
#endif

  uint32_t last_left_ticks  = 0;
  uint32_t last_right_ticks = 0;
  const float METERS_PER_TICK = (2.0f * M_PI * WHEEL_RADIUS_M) / ENCODER_PPR;

  uint32_t last_nav_ms = HAL_GetTick();
  uint32_t last_tx_ms  = HAL_GetTick();
  last_ack_ms          = HAL_GetTick();
  uint8_t sonar_phase  = 0;

  while (1)
  {
    uint32_t now = HAL_GetTick();

#if USE_USB_SERIAL_DEBUG
    uint8_t usb_byte;
    if (BareMetal_USART2_ReadByte(&usb_byte)) {
      Handle_DriveCommand(usb_byte, now);
    }
#endif
    uint8_t has_lora_rx = 0, lora_byte = 0;
    LoRa_ServiceTxAndRx(now, &has_lora_rx, &lora_byte);
    if (has_lora_rx) {
      Handle_DriveCommand(lora_byte, now);
    }

    // 25 Hz (40 ms) Sensor Fusion + Sonar + Reflex Avoidance Loop
    if ((now - last_nav_ms) >= 40) {
      float dt = (float)(now - last_nav_ms) / 1000.0f;
      last_nav_ms = now;

      // 1. Interleave ultrasonics: Centre -> Left -> Centre -> Right (prioritizes front!)
      if (sonar_phase == 1) {
        dist_l_cm = Sonar_Read(TRIG_LEFT_PORT, TRIG_LEFT_PIN, ECHO_LEFT_PORT, ECHO_LEFT_PIN);
        Grid_UpdateSonar(ekf_x_m, ekf_y_m, heading_rad, dist_l_cm, (float)(M_PI / 4.0));
      } else if (sonar_phase == 3) {
        dist_r_cm = Sonar_Read(TRIG_RIGHT_PORT, TRIG_RIGHT_PIN, ECHO_RIGHT_PORT, ECHO_RIGHT_PIN);
        Grid_UpdateSonar(ekf_x_m, ekf_y_m, heading_rad, dist_r_cm, (float)(-M_PI / 4.0));
      } else {
        dist_c_cm = Sonar_Read(TRIG_CENTER_PORT, TRIG_CENTER_PIN, ECHO_CENTER_PORT, ECHO_CENTER_PIN);
        Grid_UpdateSonar(ekf_x_m, ekf_y_m, heading_rad, dist_c_cm, 0.0f);
      }
      sonar_phase = (sonar_phase + 1) & 3;

      // 2. Read MPU-6050
      float accel_x_mps2 = 0.0f;
      uint8_t imu_buf[14];
      if (HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, 0x3B, 1, imu_buf, 14, 20) == HAL_OK) {
        int16_t raw_ax = (int16_t)((imu_buf[0] << 8) | imu_buf[1]);
        int16_t raw_ay = (int16_t)((imu_buf[2] << 8) | imu_buf[3]);
        int16_t raw_az = (int16_t)((imu_buf[4] << 8) | imu_buf[5]);
        int16_t raw_gz = (int16_t)((imu_buf[12] << 8) | imu_buf[13]);

        float ax_raw = (float)raw_ax * (9.80665f / 16384.0f);
        float ay_raw = (float)raw_ay * (9.80665f / 16384.0f);
        float az_raw = (float)raw_az * (9.80665f / 16384.0f);

        float tilt_deg = atan2f(sqrtf(ax_raw * ax_raw + ay_raw * ay_raw),
                                fabsf(az_raw) + 0.01f) * (180.0f / M_PI);
        crater_flag = (tilt_deg > CRATER_TILT_DEG) ? 1 : 0;

        accel_x_mps2 = ax_raw - bias_ax;
        float gz_cal = ((float)raw_gz * (3.14159f / (180.0f * 131.0f))) - bias_gz;

        heading_rad += gz_cal * dt;
        while (heading_rad > M_PI)  heading_rad -= (2.0f * M_PI);
        while (heading_rad < -M_PI) heading_rad += (2.0f * M_PI);
      }

      // 3. Read Encoders
      uint32_t cur_l = left_ticks_total;
      uint32_t cur_r = right_ticks_total;
      float d_l = (float)(cur_l - last_left_ticks) * METERS_PER_TICK;
      float d_r = (float)(cur_r - last_right_ticks) * METERS_PER_TICK;
      last_left_ticks  = cur_l;
      last_right_ticks = cur_r;

      float delta_s = (d_l + d_r) / 2.0f;
      float v_wheel_mps = delta_s / dt;

      raw_x_m += delta_s * cosf(heading_rad);
      raw_y_m += delta_s * sinf(heading_rad);

      // 4. Novelty 1: Slip-Aware Adaptive EKF
      ekf_v_mps += accel_x_mps2 * dt;
      if (ekf_v_mps < 0.0f) ekf_v_mps = 0.0f;
      P_v += 0.02f;

      float delta_v = fabsf(v_wheel_mps - ekf_v_mps);
      if (delta_v > SLIP_THRESHOLD_MPS && v_wheel_mps > 0.15f) {
        slip_flag = 1;
        R_enc_cur = R_ENC_INFLATED;
      } else {
        slip_flag = 0;
        R_enc_cur = R_ENC_NOMINAL;
      }

      K_gain_cur = P_v / (P_v + R_enc_cur);
      ekf_v_mps += K_gain_cur * (v_wheel_mps - ekf_v_mps);
      P_v        = (1.0f - K_gain_cur) * P_v;

      if (v_wheel_mps == 0.0f && fabsf(ekf_v_mps) < 0.10f) {
        ekf_v_mps = 0.0f;
      }

      ekf_x_m += ekf_v_mps * cosf(heading_rad) * dt;
      ekf_y_m += ekf_v_mps * sinf(heading_rad) * dt;

      // 5. Novelty 3: Circular Breadcrumb Storage & FSM
      if (fsm_state == FSM_CONNECTED && !crater_flag &&
          hypotf(ekf_x_m - last_bc_x, ekf_y_m - last_bc_y) >= BREADCRUMB_STEP_M) {
        Breadcrumb_Push(ekf_x_m, ekf_y_m);
      }

      if (lora_ok) {
        if (fsm_state == FSM_CONNECTED && (now - last_ack_ms) > COMM_LOSS_MS) {
          fsm_state = FSM_COMM_LOSS;
          comm_loss_ts_ms = now;
        } else if (fsm_state == FSM_COMM_LOSS && (now - comm_loss_ts_ms) > 400) {
          fsm_state = FSM_RETURNING;
        } else if (fsm_state == FSM_RECOVERED && (now - recovered_ts_ms) > 1500) {
          fsm_state = FSM_CONNECTED;
        }
      }

      // 6. Decision Priority: Crater -> Comm-Loss Pause -> Reflex Avoidance FSM -> RTL / Manual / A*
      int cmd_l = 0, cmd_r = 0;

      uint8_t hazard_hit = (dist_c_cm < OBSTACLE_DIST_CM ||
                            dist_l_cm < SIDE_OBSTACLE_CM ||
                            dist_r_cm < SIDE_OBSTACLE_CM);

      if (crater_flag) {
        bumper_flag = 1;
        cmd_l = -BACK_SPEED_PCT; cmd_r = -BACK_SPEED_PCT;
      } else if (fsm_state == FSM_COMM_LOSS) {
        bumper_flag = 0;
        cmd_l = 0; cmd_r = 0;
      } else if (!auto_mode) {
        bumper_flag = 0;
        avoid_state = AVOID_NONE;
        cmd_l = manual_l; cmd_r = manual_r;
      } else {
        // NOVELTY 4: Immediate 4-Step Reflex Obstacle Avoidance (active in Auto AND RTL!)
        if (avoid_state == AVOID_NONE && hazard_hit) {
          // Step 1: STOP cleanly first!
          avoid_state    = AVOID_STOP;
          avoid_timer_ms = now + 250;
          proactive_dir  = 0;
          bumper_flag    = 1;
#if USE_USB_SERIAL_DEBUG
          printf("[OBSTACLE] L=%lu C=%lu R=%lu -> STOP -> BACK -> TURN\r\n",
                 (unsigned long)dist_l_cm, (unsigned long)dist_c_cm, (unsigned long)dist_r_cm);
#endif
        }

        switch (avoid_state) {
          case AVOID_STOP:
            bumper_flag = 1;
            cmd_l = 0; cmd_r = 0;
            if (now >= avoid_timer_ms) {
              // Step 2: Take a step BACKWARD!
              avoid_state    = AVOID_STEP_BACK;
              avoid_timer_ms = now + 450;
            }
            break;

          case AVOID_STEP_BACK:
            bumper_flag = 1;
            cmd_l = -BACK_SPEED_PCT;
            cmd_r = -BACK_SPEED_PCT;
            if (now >= avoid_timer_ms) {
              // Step 3: Decide which side has more open space (Left vs Right)
              avoid_turn_dir = (dist_l_cm >= dist_r_cm) ? 1 : -1;
              avoid_state    = AVOID_TURN;
              avoid_timer_ms = now + 550;
            }
            break;

          case AVOID_TURN:
            bumper_flag = 1;
            if (avoid_turn_dir > 0) {
              cmd_l = -TURN_SPEED_PCT; cmd_r =  TURN_SPEED_PCT; // Turn Left
            } else {
              cmd_l =  TURN_SPEED_PCT; cmd_r = -TURN_SPEED_PCT; // Turn Right
            }
            if (now >= avoid_timer_ms) {
              avoid_state    = AVOID_SETTLE;
              avoid_timer_ms = now + 150;
            }
            break;

          case AVOID_SETTLE:
            bumper_flag = 1;
            cmd_l = 0; cmd_r = 0;
            if (now >= avoid_timer_ms) {
              avoid_state = AVOID_NONE;
              bumper_flag = 0;
            }
            break;

          case AVOID_NONE:
          default:
            bumper_flag = 0;
            // Zone 1: Early Proactive Path Change (40..65 cm front, 28..45 cm sides)
            if (dist_c_cm < OBSTACLE_STEER_CM) {
              if (proactive_dir == 0) {
                proactive_dir = (dist_l_cm >= dist_r_cm) ? 1 : -1;
#if USE_USB_SERIAL_DEBUG
                printf("[STEER] Early path change %s (L=%lu C=%lu R=%lu)\r\n",
                       proactive_dir > 0 ? "LEFT" : "RIGHT",
                       (unsigned long)dist_l_cm, (unsigned long)dist_c_cm, (unsigned long)dist_r_cm);
#endif
              }
              bumper_flag = 1;
              if (proactive_dir > 0) { cmd_l = -45; cmd_r = TURN_SPEED_PCT; }
              else                   { cmd_l = TURN_SPEED_PCT; cmd_r = -45; }
            } else if (dist_l_cm < SIDE_STEER_CM && dist_l_cm <= dist_r_cm) {
              proactive_dir = -1;
              bumper_flag = 1;
              cmd_l = TURN_SPEED_PCT; cmd_r = -40; // Veer Right away from Left obstacle
            } else if (dist_r_cm < SIDE_STEER_CM) {
              proactive_dir = 1;
              bumper_flag = 1;
              cmd_l = -40; cmd_r = TURN_SPEED_PCT; // Veer Left away from Right obstacle
            } else {
              if (dist_c_cm >= (OBSTACLE_STEER_CM + 5) &&
                  dist_l_cm >= (SIDE_STEER_CM + 5) &&
                  dist_r_cm >= (SIDE_STEER_CM + 5)) {
                proactive_dir = 0;
              }
              if (fsm_state == FSM_RETURNING) {
                Breadcrumb_NavigateReturn(&cmd_l, &cmd_r);
              } else if (astar_has_path) {
                float yaw_err = astar_target_yaw - heading_rad;
                while (yaw_err > M_PI)  yaw_err -= (2.0f * M_PI);
                while (yaw_err < -M_PI) yaw_err += (2.0f * M_PI);
                if (yaw_err > 0.35f)       { cmd_l = -TURN_SPEED_PCT; cmd_r =  TURN_SPEED_PCT; }
                else if (yaw_err < -0.35f) { cmd_l =  TURN_SPEED_PCT; cmd_r = -TURN_SPEED_PCT; }
                else                       { cmd_l =  DRIVE_SPEED_PCT; cmd_r = DRIVE_SPEED_PCT; }
              } else {
                cmd_l = DRIVE_SPEED_PCT;
                cmd_r = DRIVE_SPEED_PCT;
              }
            }
            break;
        }
      }

      drive_pct((cmd_l * speed_scale) / 10, (cmd_r * speed_scale) / 10);

      // 7. Every 250 ms (4 Hz): Run A* & Transmit LoRa Telemetry (Non-blocking!)
      if ((now - last_tx_ms) >= 250) {
        last_tx_ms = now;

        AStar_PlanStep();

        int rx_cm      = (int)(raw_x_m * 100.0f);
        int ry_cm      = (int)(raw_y_m * 100.0f);
        int ex_cm      = (int)(ekf_x_m * 100.0f);
        int ey_cm      = (int)(ekf_y_m * 100.0f);
        int y_ddeg     = (int)((heading_rad * 180.0f / M_PI) * 10.0f);
        int vw_cms     = (int)(v_wheel_mps * 100.0f);
        int ve_cms     = (int)(ekf_v_mps * 100.0f);
        uint16_t r_m   = (uint16_t)(R_enc_cur * 1000.0f);
        uint8_t k_pct  = (uint8_t)(K_gain_cur * 100.0f);
        uint8_t rtl_on = (fsm_state == FSM_COMM_LOSS || fsm_state == FSM_RETURNING) ? 1 : 0;
        uint8_t flags  = (slip_flag ? 1 : 0) |
                         (bumper_flag ? 4 : 0) |
                         (rtl_on ? 8 : 0) |
                         (crater_flag ? 16 : 0);

        RoverBinaryPacket pkt;
        pkt.sync        = 0xAA;
        pkt.raw_x_cm    = (int16_t)rx_cm;
        pkt.raw_y_cm    = (int16_t)ry_cm;
        pkt.ekf_x_cm    = (int16_t)ex_cm;
        pkt.ekf_y_cm    = (int16_t)ey_cm;
        pkt.yaw_ddeg    = (int16_t)y_ddeg;
        pkt.v_wh_cms    = (int16_t)vw_cms;
        pkt.v_ekf_cms   = (int16_t)ve_cms;
        pkt.r_enc_milli = r_m;
        pkt.k_gain_pct  = k_pct;
        pkt.dist_l_cm   = (uint8_t)(dist_l_cm > 255 ? 255 : dist_l_cm);
        pkt.dist_c_cm   = (uint8_t)(dist_c_cm > 255 ? 255 : dist_c_cm);
        pkt.dist_r_cm   = (uint8_t)(dist_r_cm > 255 ? 255 : dist_r_cm);
        pkt.bc_count    = bc_count;
        pkt.fsm_state   = (uint8_t)fsm_state;
        pkt.flags       = flags;
        LoRa_StartTxBinary((const uint8_t *)&pkt, sizeof(RoverBinaryPacket));

#if USE_USB_SERIAL_DEBUG
        int y_int = y_ddeg / 10;
        int y_dec = abs(y_ddeg) % 10;
        int r_int = r_m / 1000;
        int r_dec = r_m % 1000;
        printf("PKT,%d,%d,%d,%d,%d.%d,%d,%d,%d.%03d,%u,%lu,%lu,%lu,%u,%u,-65,%u\r\n",
               rx_cm, ry_cm, ex_cm, ey_cm, y_int, y_dec,
               vw_cms, ve_cms, r_int, r_dec, k_pct,
               (unsigned long)dist_l_cm, (unsigned long)dist_c_cm, (unsigned long)dist_r_cm,
               bc_count, (uint8_t)fsm_state, flags);
#endif
      }
    }
  }
}

/* =========================================================================
 * 12. INTERRUPTS & PERIPHERAL INITIALIZATION
 * ========================================================================= */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
  if (GPIO_Pin == GPIO_PIN_0)      left_ticks_total++;
  else if (GPIO_Pin == GPIO_PIN_1) right_ticks_total++;
}

void EXTI0_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0); }
void EXTI1_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_1); }

static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_SYSCFG_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  // Encoders: PC0 (Left EXTI0) & PC1 (Right EXTI1) -> RISING EDGE
  GPIO_InitStruct.Pin  = GPIO_PIN_0 | GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
  __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_0);
  __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_1);
  HAL_NVIC_SetPriority(EXTI0_IRQn, 2, 0); HAL_NVIC_EnableIRQ(EXTI0_IRQn);
  HAL_NVIC_SetPriority(EXTI1_IRQn, 2, 0); HAL_NVIC_EnableIRQ(EXTI1_IRQn);

  // Sonar TRIG Outputs: PB0 (Right), PA4 (Left), PA0 (Centre)
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;

  HAL_GPIO_WritePin(TRIG_RIGHT_PORT, TRIG_RIGHT_PIN, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = TRIG_RIGHT_PIN;  HAL_GPIO_Init(TRIG_RIGHT_PORT, &GPIO_InitStruct);

  HAL_GPIO_WritePin(TRIG_LEFT_PORT, TRIG_LEFT_PIN, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = TRIG_LEFT_PIN;   HAL_GPIO_Init(TRIG_LEFT_PORT, &GPIO_InitStruct);

  HAL_GPIO_WritePin(TRIG_CENTER_PORT, TRIG_CENTER_PIN, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = TRIG_CENTER_PIN; HAL_GPIO_Init(TRIG_CENTER_PORT, &GPIO_InitStruct);

  // Sonar ECHO Inputs: PB1 (Right), PB10 (Left), PA1 (Centre) -> PULLDOWN prevents floating noise
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Pin = ECHO_RIGHT_PIN;  HAL_GPIO_Init(ECHO_RIGHT_PORT, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = ECHO_LEFT_PIN;   HAL_GPIO_Init(ECHO_LEFT_PORT, &GPIO_InitStruct);
  GPIO_InitStruct.Pin = ECHO_CENTER_PIN; HAL_GPIO_Init(ECHO_CENTER_PORT, &GPIO_InitStruct);

  // LoRa Control Pins: NSS PB6, RST PC7, DIO0 PB4
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;

  HAL_GPIO_WritePin(LORA_NSS_PORT, LORA_NSS_PIN, GPIO_PIN_SET);
  GPIO_InitStruct.Pin = LORA_NSS_PIN;  HAL_GPIO_Init(LORA_NSS_PORT, &GPIO_InitStruct);

  HAL_GPIO_WritePin(LORA_RST_PORT, LORA_RST_PIN, GPIO_PIN_SET);
  GPIO_InitStruct.Pin = LORA_RST_PIN;  HAL_GPIO_Init(LORA_RST_PORT, &GPIO_InitStruct);

  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Pin = LORA_DIO0_PIN; HAL_GPIO_Init(LORA_DIO0_PORT, &GPIO_InitStruct);
}

static void MX_I2C1_Init(void)
{
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  HAL_I2C_Init(&hi2c1);
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  HAL_RCC_OscConfig(&RCC_OscInitStruct);

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2);
}

void Error_Handler(void)
{
  __disable_irq();
  while (1) {}
}
