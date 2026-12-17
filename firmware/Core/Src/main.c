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
#include "stm32wb0x_ll_i2c.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ESC_FACTORY_HAL_ADDR         (0x60U << 1)
#define ESC_PROGRAMMED_HAL_ADDR      (0x63U << 1)
#define ESC_GATE_FAULT_STATUS_REG    0xE0U
#define ESC_CTRL_FAULT_STATUS_REG    0xE2U
#define ESC_I2C_TIMEOUT_MS           25U     /* MCT8329A may stretch SCL; 10 ms was too short */
#define ESC_STARTUP_DELAY_MS         500U    /* let the driver finish booting before the first ping */

/* Zero-speed enable test (checklist Test 3) */
#define ESC_ALGO_CTRL1_REG           0xE6U   /* bit 29 CLR_FLT, bit 28 CLR_FLT_RETRY_COUNT */
#define ESC_DEVICE_CTRL_REG          0xE8U   /* bits 30-16 SPEED_CTRL, bit 15 OVERRIDE */
#define ESC_CLEAR_FAULTS             0x30000000U
#define ESC_SPEED_ZERO_OVERRIDE      0x00008000U   /* OVERRIDE = 1 (speed from I2C), SPEED_CTRL = 0 */
#define ESC_STARTUP_BAD_MASK         0x1E000000U   /* bits 25-28: GVDD_UV, BST_UV, OCP_SNS, OCP_VDS */
#define ESC_ENABLED_BAD_MASK         0x9F000000U   /* above + DRV_OFF (24) + DRIVER_FAULT (31) */
#define ESC_CTRL_BAD_MASK            0xB0FF0000U   /* real controller faults (31,29,28,23-16); ignores APP_RESET/STL bits 2-0 */
#define ESC_DRVOFF_SETTLE_MS         150U    /* DRV_OFF bit can lag the pin by up to 100 ms */
#define ESC_CHECK_MAX_ATTEMPTS       4U      /* startup fault check retries */
#define ESC_CHECK_RETRY_MS           500U    /* wait between retries */
#define DRVOFF_PORT                  GPIOB
#define DRVOFF_PIN                   GPIO_PIN_4    /* high = gate drivers off */
#define NFAULT3_PORT                 GPIOB
#define NFAULT3_PIN                  GPIO_PIN_10   /* U6 nFAULT, low = fault */

#define IMU_ADDR          (0x6A << 1)   /* LSM6DSL, SA0 tied to GND */
#define IMU_REG_WHO_AM_I  0x0F          /* reads back 0x6A */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

UART_HandleTypeDef hlpuart1;

PKA_HandleTypeDef hpka;

RNG_HandleTypeDef hrng;

TIM_HandleTypeDef htim1;

/* USER CODE BEGIN PV */
/* IMU step 1 results: watch these in Live Expressions */
volatile HAL_StatusTypeDef imu_ping = HAL_ERROR;
volatile HAL_StatusTypeDef imu_read = HAL_ERROR;
volatile uint32_t          imu_err  = 0;
volatile uint8_t           imu_id   = 0;
volatile HAL_StatusTypeDef imu_config = HAL_ERROR;
volatile HAL_StatusTypeDef imu_sample = HAL_ERROR;
volatile int16_t imu_gyro[3];
volatile int16_t imu_accel[3];
volatile uint32_t imu_samples = 0;

/* MCT8329A read-only bench check. Status words update only after a successful read. */
volatile HAL_StatusTypeDef esc_ping_60_early = HAL_ERROR;
volatile HAL_StatusTypeDef esc_ping_60_late = HAL_ERROR;
volatile HAL_StatusTypeDef esc_ping_63_late = HAL_ERROR;
volatile uint8_t esc_detected_addr;
volatile HAL_StatusTypeDef esc_gate_fault_read = HAL_ERROR;
volatile HAL_StatusTypeDef esc_ctrl_fault_read = HAL_ERROR;
volatile uint32_t esc_gate_fault_status = UINT32_MAX;
volatile uint32_t esc_ctrl_fault_status = UINT32_MAX;
volatile uint32_t esc_i2c_isr;

/* I2C health: watch these in Live Expressions */
volatile uint32_t esc_ping_err;        /* HAL error code of first ping: 0x20 = timeout (stretch), 0x04 = no reply */
volatile uint8_t  i2c_lines_before;    /* at last recovery: 3 = SCL+SDA high, 1 = SCL low, 2 = SDA low, 0 = both low */
volatile uint8_t  i2c_lines_after;     /* 3 = bus free after recovery; anything else = hardware holding a line */
volatile uint32_t i2c_recover_count;   /* bus recoveries (1 at boot is normal) */
volatile uint32_t i2c_unstick_count;   /* times the I2C peripheral was found stuck and reset */

/* Zero-speed enable test. Set esc_zero_enable_request = 1 in Expressions at the breakpoint to arm. */
volatile uint8_t           esc_zero_enable_request = 0U;
volatile uint8_t           esc_zero_result        = 0xFFU; /* 0 ran, 1 not armed, 2 startup check failed, 3 zero command failed */
volatile HAL_StatusTypeDef esc_zero_command       = HAL_ERROR;
volatile HAL_StatusTypeDef esc_zero_clear         = HAL_ERROR; /* only used if a latched fault had to be cleared */
volatile HAL_StatusTypeDef esc_zero_gate_read     = HAL_ERROR;
volatile HAL_StatusTypeDef esc_zero_ctrl_read     = HAL_ERROR;
volatile uint32_t          esc_zero_gate_first    = UINT32_MAX; /* first read while enabled, before any clear */
volatile uint32_t          esc_zero_gate_status   = UINT32_MAX; /* final read while enabled */
volatile uint32_t          esc_zero_ctrl_status   = UINT32_MAX;
volatile uint8_t           esc_zero_drvoff_pin    = 0xFFU;      /* PB4 level while enabled: expect 0 */
volatile uint8_t           esc_zero_nfault_before = 0xFFU;      /* PB10: 1 = no fault, 0 = fault */
volatile uint8_t           esc_zero_nfault_enabled = 0xFFU;
volatile uint8_t           esc_zero_enable_passed = 0U;
volatile uint8_t           esc_check_attempts     = 0U;         /* startup check attempts used: 1 = first try worked */

/* Live press test and bus scan */
volatile uint32_t          esc_live_ok            = 0U;         /* driver answered at 0x60 */
volatile uint32_t          esc_live_fail          = 0U;         /* driver did not answer */
volatile HAL_StatusTypeDef esc_live_last          = HAL_ERROR;  /* most recent ping */
volatile uint8_t           i2c_found[8];                        /* addresses that answered at boot: 0x6A = IMU, 0x60 = driver */
volatile uint8_t           i2c_found_count        = 0U;
volatile uint8_t           esc_zero_block         = 0xFFU;      /* why result = 2: 1 no addr, 2 E0 read, 4 E2 read, 8 gate fault, 0x10 ctrl fault */

volatile uint32_t esc_config_words[12];
volatile uint32_t esc_config_ok_mask;
typedef enum
{
  ESC_LIMITS_IDLE,
  ESC_LIMITS_BLOCKED,
  ESC_LIMITS_CONFIG_CHANGED,
  ESC_LIMITS_ZERO_FAILED,
  ESC_LIMITS_WRITE_FAILED,
  ESC_LIMITS_READ_FAILED,
  ESC_LIMITS_MISMATCH,
  ESC_LIMITS_VERIFIED
} EscLimitsResult;

/* Bench limits are applied automatically at boot. Set to 0 before boot to skip them. */
volatile uint8_t esc_limits_request = 1U;
volatile EscLimitsResult esc_limits_result;
volatile uint8_t esc_limits_verified_mask;
volatile uint16_t esc_limits_failed_reg;
volatile HAL_StatusTypeDef esc_limits_i2c_status;
volatile uint32_t esc_limits_readback[8];

/* Why the bench limits or the spin did not run. Check this first after any BLOCKED result. */
typedef enum
{
  ESC_BLOCK_NONE,
  ESC_BLOCK_NO_ESC,          /* no single driver address answered at boot */
  ESC_BLOCK_FAULT_READ,      /* the fault registers could not be read at boot */
  ESC_BLOCK_GATE_FAULT,      /* gate-driver fault (GVDD, boost, overcurrent): check hardware */
  ESC_BLOCK_CTRL_FAULT,      /* controller fault still set after the boot clear */
  ESC_BLOCK_CONFIG_READ,     /* a config register could not be read at boot */
  ESC_BLOCK_DRVOFF_LOW,      /* DRVOFF was not high (gates enabled) before configuring */
  ESC_BLOCK_CONFIG_CHANGED,  /* a config word differs from the expected value */
  ESC_BLOCK_LIMITS_FAILED    /* bench limits not verified (see esc_limits_result) */
} EscBlockReason;

volatile EscBlockReason esc_block_reason;
/* Boot clear of a fault latched by the previous run (the ESC stays powered across a reset). */
volatile uint32_t esc_boot_ctrl_before_clear = 0U;   /* 0 = nothing needed clearing */
volatile HAL_StatusTypeDef esc_boot_clear = HAL_ERROR;

typedef enum
{
  ESC_SPIN_IDLE,
  ESC_SPIN_BLOCKED,
  ESC_SPIN_ZERO_FAILED,
  ESC_SPIN_PRECHECK_FAILED,
  ESC_SPIN_COMMAND_FAILED,
  ESC_SPIN_NFAULT,
  ESC_SPIN_TIMEOUT,
  ESC_SPIN_TRACE_FAILED,
  ESC_SPIN_ESC_FAULT,
  ESC_SPIN_DUTY_MODE_REQUIRED,
  ESC_SPIN_HANDOFF_TIMEOUT,
  ESC_SPIN_LOST_RUN,
  ESC_SPIN_SEQUENCE_COMPLETE
} EscSpinResult;

typedef enum
{
  ESC_STEP_LOW,
  ESC_STEP_HIGH,
  ESC_STEP_RETURN_LOW,
  ESC_STEP_STOP
} EscSpinStep;

volatile uint8_t esc_spin_request;
volatile EscSpinResult esc_spin_result;
volatile uint32_t esc_spin_elapsed_ms;
volatile uint8_t esc_spin_pre_drvoff = 0xFFU;
volatile uint8_t esc_spin_pre_nfault = 0xFFU;
volatile HAL_StatusTypeDef esc_spin_pre_gate_read = HAL_ERROR;
volatile HAL_StatusTypeDef esc_spin_pre_ctrl_read = HAL_ERROR;
volatile uint32_t esc_spin_pre_gate_first = UINT32_MAX;
volatile uint32_t esc_spin_pre_gate_status = UINT32_MAX;
volatile uint32_t esc_spin_pre_ctrl_status = UINT32_MAX;
volatile uint32_t esc_spin_pre_i2c_isr;
volatile uint8_t esc_spin_pre_clear_attempted;
volatile HAL_StatusTypeDef esc_spin_pre_clear = HAL_ERROR;
volatile uint8_t esc_spin_drvoff_after;
volatile HAL_StatusTypeDef esc_spin_start_status = HAL_ERROR;
volatile HAL_StatusTypeDef esc_spin_stop_status = HAL_ERROR;
volatile HAL_StatusTypeDef esc_spin_gate_read = HAL_ERROR;
volatile HAL_StatusTypeDef esc_spin_ctrl_read = HAL_ERROR;
volatile uint32_t esc_spin_gate_status = UINT32_MAX;
volatile uint32_t esc_spin_ctrl_status = UINT32_MAX;

/* Bound both the wait for a stable handoff and the complete test. ISD_CONFIG selects double
   align: about 1.7 s for the 100 ms stationary brake and two 800 ms aligns. With the
   300 Hz/s + 5 Hz/s^2 ramp, the 600 Hz handoff comes at about 3.7 s, and the step
   sequence after it takes about 3 s. */
#define ESC_SPIN_WINDOW_MS     17000U
/* Handoff is due at about 3.7 s. With report-only lock mode the ESC keeps driving a stalled
   motor, so give up at 6 s to limit the time spent current-limited. */
#define ESC_HANDOFF_TIMEOUT_MS  6000U
/* First ESC status read. Polling did not cause the fault, so read from the start: the
   208-sample trace at 100 ms then covers 0.1-20.9 s, the whole 17 s run. */
#define ESC_FIRST_POLL_MS        100U
#define ESC_LOW_STABLE_MS        500U
#define ESC_STEP_HOLD_MS        1000U
#define ESC_STOP_OBSERVE_MS      500U
/* Match the configured 25% open-loop duty for the first running step. */
#define ESC_STEP_LOW_PERCENT      25U
#define ESC_STEP_HIGH_PERCENT     30U
#define ESC_TRACE_PERIOD_MS      100U
#define ESC_TRACE_MAX_SAMPLES    208U
#define ESC_SYS_STATUS1_REG     0xE4U
#define ESC_SYS_STATUS2_REG     0xEAU
#define ESC_CLOSED_LOOP3_REG   0x8AU
#define ESC_CLOSED_LOOP4_REG   0x8CU
#define ESC_DYN_DEGAUSS_EN     0x01U
#define ESC_BEMF_THRESHOLD_MASK ((0x3FUL << 17) | (0x3FUL << 11))   /* CLOSED_LOOP3 BEMF_THRESHOLD2/1 */
#define ESC_BEMF_THRESHOLD_1000 ((0x24UL << 17) | (0x24UL << 11))   /* code 0x24 = 1000 for both (EEPROM) */
#define ESC_DYN_VOLT_SCALING_EN (1UL << 30)
#define ESC_CONST_SPEED_REG     0x8EU
#define ESC_SYS_STATE_RUN          2U
#define ESC_SYS_STATE_FAULT        8U
#define ESC_CTRL_LOSS_OF_SYNC   (1UL << 22)

typedef struct
{
  uint32_t ms;
  uint32_t state;
  uint32_t speed_tenths_hz;
  uint32_t pvdd_tenths_v;
  EscSpinStep step;
} EscSpinTraceSample;

volatile EscSpinTraceSample esc_spin_trace[ESC_TRACE_MAX_SAMPLES];
volatile uint8_t esc_spin_trace_count;
volatile HAL_StatusTypeDef esc_spin_trace_read = HAL_ERROR;
volatile EscSpinStep esc_spin_step;
volatile HAL_StatusTypeDef esc_spin_step_write = HAL_ERROR;
/* Speed before stepping up, returning low, and commanding stop. */
volatile uint32_t esc_spin_step_speed_tenths_hz[3];
volatile uint8_t esc_spin_closed_loop_mode = 0xFFU;
volatile HAL_StatusTypeDef esc_spin_mode_read = HAL_ERROR;
volatile HAL_StatusTypeDef esc_spin_pvdd_read = HAL_ERROR;
volatile uint32_t esc_spin_min_pvdd_tenths_v = UINT32_MAX;
volatile uint32_t esc_spin_min_pvdd_ms = UINT32_MAX;
/* Report-only lock mode: the ESC keeps running and flags loss of sync in CONTROLLER_FAULT_STATUS.
   Read each trace sample: how many samples showed it, when it first appeared, and every bit seen. */
volatile uint32_t esc_spin_sync_reports;
volatile uint32_t esc_spin_first_sync_ms = UINT32_MAX;
volatile uint32_t esc_spin_ctrl_seen;
/* Time of the first status read after the start command. It can be changed in Live
   Expressions before the spin; the trace holds 20.8 s of reads from this time. */
volatile uint32_t esc_spin_first_poll_ms = ESC_FIRST_POLL_MS;

static uint8_t esc_spin_window_active;
static uint32_t esc_spin_window_start;
static EscSpinResult esc_spin_window_result;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_RNG_Init(void);
static void MX_RADIO_Init(void);
static void MX_RADIO_TIMER_Init(void);
static void MX_PKA_Init(void);
static void MX_I2C1_Init(void);
static void MX_LPUART1_UART_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* Free a stuck I2C bus by hand. PA0 = SCL, PA1 = SDA.
   Call only while I2C1 is not initialised (MX_I2C1_Init puts the pins back to I2C). */
static void i2c1_bus_recover(void)
{
  GPIO_InitTypeDef g = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0 | GPIO_PIN_1, GPIO_PIN_SET);
  g.Pin   = GPIO_PIN_0 | GPIO_PIN_1;
  g.Mode  = GPIO_MODE_OUTPUT_OD;
  g.Pull  = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &g);
  HAL_Delay(1U);

  i2c_lines_before = (uint8_t)((HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) << 1) |
                                HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1));

  /* Clock SCL until whoever holds SDA lets go (max 9 clocks) */
  for (int i = 0; i < 9 && HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1) == GPIO_PIN_RESET; i++)
  {
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_RESET); HAL_Delay(1U);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_SET);   HAL_Delay(1U);
  }
  /* STOP condition: SDA low -> high while SCL is high */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET); HAL_Delay(1U);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET);   HAL_Delay(1U);

  i2c_lines_after = (uint8_t)((HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) << 1) |
                               HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1));
  i2c_recover_count++;
}

/* A timed-out HAL call leaves I2C1 mid-transfer with BUSY set forever, so every
   later call returns HAL_BUSY. If that happened, reset the peripheral and the bus. */
static void i2c1_unstick(void)
{
  if (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) == RESET &&
      hi2c1.State == HAL_I2C_STATE_READY)
  {
    return;   /* healthy, nothing to do */
  }
  i2c_unstick_count++;
  (void)HAL_I2C_DeInit(&hi2c1);   /* PE = 0 clears the stuck BUSY flag */
  i2c1_bus_recover();
  MX_I2C1_Init();
}

/* The active spin can end even while a trace read is waiting on I2C. */
static uint8_t esc_spin_cancel_window(void)
{
  if (esc_spin_window_active == 0U)
  {
    return 0U;
  }

  const uint32_t elapsed = HAL_GetTick() - esc_spin_window_start;
  if (HAL_GPIO_ReadPin(NFAULT3_PORT, NFAULT3_PIN) == GPIO_PIN_RESET)
  {
    esc_spin_window_result = ESC_SPIN_NFAULT;
  }
  else if (elapsed >= ESC_SPIN_WINDOW_MS)
  {
    esc_spin_window_result = ESC_SPIN_TIMEOUT;
  }
  else
  {
    return 0U;
  }

  HAL_GPIO_WritePin(DRVOFF_PORT, DRVOFF_PIN, GPIO_PIN_SET);
  esc_spin_elapsed_ms = elapsed;
  esc_spin_window_active = 0U;
  return 1U;
}

/* TI specifies a gap of at least 100 us between bytes of these ESC transactions. */
static HAL_StatusTypeDef esc_i2c_wait(uint32_t flag)
{
  const uint32_t errors = I2C_ISR_NACKF | I2C_ISR_BERR | I2C_ISR_ARLO | I2C_ISR_OVR;
  uint32_t started = HAL_GetTick();

  for (;;)
  {
    if (esc_spin_cancel_window() != 0U)
    {
      esc_i2c_isr = I2C1->ISR;
      return HAL_TIMEOUT;
    }
    uint32_t flags = I2C1->ISR;
    if ((flags & errors) != 0U)
    {
      esc_i2c_isr = flags;
      return HAL_ERROR;
    }
    if ((flags & flag) != 0U)
    {
      return HAL_OK;
    }
    if ((HAL_GetTick() - started) >= ESC_I2C_TIMEOUT_MS)
    {
      esc_i2c_isr = flags;
      return HAL_TIMEOUT;
    }
  }
}

static HAL_StatusTypeDef esc_i2c_finish(HAL_StatusTypeDef status)
{
  if (status != HAL_OK)
  {
    uint32_t started = HAL_GetTick();
    if ((I2C1->ISR & (I2C_ISR_STOPF | I2C_ISR_ARLO)) == 0U &&
        LL_I2C_IsActiveFlag_BUSY(I2C1))
    {
      LL_I2C_GenerateStopCondition(I2C1);
    }
    while (LL_I2C_IsActiveFlag_BUSY(I2C1) &&
           (HAL_GetTick() - started) < ESC_I2C_TIMEOUT_MS)
    {
      if (esc_spin_cancel_window() != 0U)
      {
        status = HAL_TIMEOUT;
        break;
      }
    }
    if (LL_I2C_IsActiveFlag_RXNE(I2C1))
    {
      (void)LL_I2C_ReceiveData8(I2C1);
    }
  }

  I2C1->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_BERRCF |
              I2C_ICR_ARLOCF | I2C_ICR_OVRCF;
  return status;
}

static HAL_StatusTypeDef esc_i2c_send(uint16_t address, const uint8_t *data,
                                     unsigned count)
{
  if (LL_I2C_IsActiveFlag_BUSY(I2C1))
  {
    esc_i2c_isr = I2C1->ISR;
    return HAL_BUSY;
  }

  uint32_t start = LL_I2C_GENERATE_START_WRITE;
  for (unsigned i = 0; i < count; ++i)
  {
    uint32_t mode = (i + 1U == count) ? LL_I2C_MODE_AUTOEND : LL_I2C_MODE_RELOAD;
    LL_I2C_HandleTransfer(I2C1, address, LL_I2C_ADDRSLAVE_7BIT, 1U, mode, start);
    HAL_StatusTypeDef status = esc_i2c_wait(I2C_ISR_TXIS);
    if (status != HAL_OK)
    {
      return esc_i2c_finish(status);
    }

    /* Wait after the target ACKs the address or preceding data byte. */
    HAL_Delay(1U);
    LL_I2C_TransmitData8(I2C1, data[i]);
    status = esc_i2c_wait((mode == LL_I2C_MODE_AUTOEND) ? I2C_ISR_STOPF : I2C_ISR_TCR);
    if (status != HAL_OK)
    {
      return esc_i2c_finish(status);
    }
    start = LL_I2C_GENERATE_NOSTARTSTOP;
  }

  return esc_i2c_finish(HAL_OK);
}

static HAL_StatusTypeDef esc_i2c_receive_word(uint16_t address, uint32_t *value)
{
  uint8_t data[4];
  uint32_t start = LL_I2C_GENERATE_START_READ;

  if (LL_I2C_IsActiveFlag_BUSY(I2C1))
  {
    esc_i2c_isr = I2C1->ISR;
    return HAL_BUSY;
  }
  for (unsigned i = 0; i < sizeof data; ++i)
  {
    uint32_t mode = (i + 1U == sizeof data) ? LL_I2C_MODE_AUTOEND : LL_I2C_MODE_RELOAD;
    LL_I2C_HandleTransfer(I2C1, address, LL_I2C_ADDRSLAVE_7BIT, 1U, mode, start);
    HAL_StatusTypeDef status = esc_i2c_wait(I2C_ISR_RXNE);
    if (status != HAL_OK)
    {
      return esc_i2c_finish(status);
    }

    data[i] = LL_I2C_ReceiveData8(I2C1);
    status = esc_i2c_wait((mode == LL_I2C_MODE_AUTOEND) ? I2C_ISR_STOPF : I2C_ISR_TCR);
    if (status != HAL_OK)
    {
      return esc_i2c_finish(status);
    }

    if (mode == LL_I2C_MODE_RELOAD)
    {
      HAL_Delay(1U);
    }
    start = LL_I2C_GENERATE_NOSTARTSTOP;
  }

  *value = (uint32_t)data[0] | ((uint32_t)data[1] << 8) |
           ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);
  return esc_i2c_finish(HAL_OK);
}

static HAL_StatusTypeDef esc_read_register(uint16_t address, uint16_t reg, uint32_t *value)
{
  const uint8_t control[] = {
    0x90U,                    /* Read, CRC disabled, 32-bit data, section zero. */
    (uint8_t)(reg >> 8),       /* Page zero and high bits of the offset. */
    (uint8_t)reg
  };

  esc_i2c_isr = 0U;
  HAL_StatusTypeDef status = esc_i2c_send(address, control, sizeof control);
  if (status != HAL_OK)
  {
    return status;
  }

  /* TI allows retries of just the receive phase if the target NACKs it. */
  for (unsigned attempt = 0; attempt < 3U; ++attempt)
  {
    HAL_Delay(1U);
    esc_i2c_isr = 0U;
    status = esc_i2c_receive_word(address, value);
    if (status != HAL_ERROR || (esc_i2c_isr & I2C_ISR_NACKF) == 0U)
    {
      break;
    }
  }
  return status;
}

static void esc_check_faults(void)
{
  HAL_Delay(ESC_STARTUP_DELAY_MS);
  esc_ping_60_early = HAL_I2C_IsDeviceReady(&hi2c1, ESC_FACTORY_HAL_ADDR, 3, ESC_I2C_TIMEOUT_MS);
  esc_ping_err = HAL_I2C_GetError(&hi2c1);
  i2c1_unstick();

  /* Compare the startup ping with a second check after the supply has settled. */
  HAL_Delay(250U);
  esc_ping_60_late = HAL_I2C_IsDeviceReady(&hi2c1, ESC_FACTORY_HAL_ADDR, 3, ESC_I2C_TIMEOUT_MS);
  i2c1_unstick();
  HAL_Delay(1U);
  esc_ping_63_late = HAL_I2C_IsDeviceReady(&hi2c1, ESC_PROGRAMMED_HAL_ADDR, 3, ESC_I2C_TIMEOUT_MS);
  i2c1_unstick();

  /* Read status only when exactly one candidate address answers. */
  if ((esc_ping_60_late == HAL_OK) == (esc_ping_63_late == HAL_OK))
  {
    return;
  }

  const uint16_t address = (esc_ping_60_late == HAL_OK)
                           ? ESC_FACTORY_HAL_ADDR : ESC_PROGRAMMED_HAL_ADDR;
  esc_detected_addr = (uint8_t)(address >> 1);

  uint32_t status;
  HAL_Delay(1U);
  esc_gate_fault_read = esc_read_register(address, ESC_GATE_FAULT_STATUS_REG, &status);
  if (esc_gate_fault_read != HAL_OK)
  {
    return;
  }
  esc_gate_fault_status = status;

  HAL_Delay(1U);
  esc_ctrl_fault_read = esc_read_register(address, ESC_CTRL_FAULT_STATUS_REG, &status);
  if (esc_ctrl_fault_read == HAL_OK)
  {
    esc_ctrl_fault_status = status;
  }
}

/* Write one 32-bit MCT8329A register: CRC off, data sent LSB first. */
static HAL_StatusTypeDef esc_write_register(uint16_t address, uint16_t reg, uint32_t value)
{
  const uint8_t packet[] = {
    0x10U,                       /* Write, CRC disabled, 32-bit data, section zero */
    (uint8_t)(reg >> 8),         /* Page zero and high bits of the offset */
    (uint8_t)reg,
    (uint8_t)value, (uint8_t)(value >> 8), (uint8_t)(value >> 16), (uint8_t)(value >> 24)
  };

  esc_i2c_isr = 0U;
  return esc_i2c_send(address, packet, sizeof packet);
}

/* Checklist Test 3: with the MOTOR DISCONNECTED, command zero speed over I2C, enable
   the gate drivers (DRVOFF low), read both fault registers, then disable again.
   Does nothing unless esc_zero_enable_request was set to 1 in the debugger. */
static void esc_zero_speed_enable_test(void)
{
  uint32_t status = 0U;

  esc_zero_enable_passed = 0U;
  esc_zero_nfault_before = (uint8_t)HAL_GPIO_ReadPin(NFAULT3_PORT, NFAULT3_PIN);

  if (esc_zero_enable_request != 1U)
  {
    esc_zero_result = 1U;                 /* not armed: drivers stay off */
    return;
  }
  esc_zero_enable_request = 0U;           /* one shot: re-arm by hand for another run */

  /* Safety gate: the startup fault read (Test 2) must have passed.
     esc_zero_block says which condition failed (bits add together). */
  uint8_t block = 0U;
  if (esc_detected_addr == 0U)                                   block |= 0x01U; /* no address found */
  if (esc_gate_fault_read != HAL_OK)                             block |= 0x02U; /* 0xE0 read failed */
  if (esc_ctrl_fault_read != HAL_OK)                             block |= 0x04U; /* 0xE2 read failed */
  if ((esc_gate_fault_status & ESC_STARTUP_BAD_MASK) != 0U)      block |= 0x08U; /* GVDD/BST/OCP fault bit */
  if ((esc_ctrl_fault_status & ESC_CTRL_BAD_MASK) != 0U)         block |= 0x10U; /* controller fault bit */
  esc_zero_block = block;
  if (block != 0U)
  {
    esc_zero_result = 2U;
    return;
  }
  const uint16_t address = (uint16_t)(esc_detected_addr << 1);

  /* 1. Zero speed over I2C BEFORE enabling: pulling DRVOFF low starts the
        motor start sequence with whatever speed command is active. */
  esc_zero_command = esc_write_register(address, ESC_DEVICE_CTRL_REG, ESC_SPEED_ZERO_OVERRIDE);
  i2c1_unstick();
  if (esc_zero_command != HAL_OK)
  {
    esc_zero_result = 3U;                 /* DRVOFF never touched */
    return;
  }

  /* 2. Enable the gate drivers. */
  HAL_GPIO_WritePin(DRVOFF_PORT, DRVOFF_PIN, GPIO_PIN_RESET);
  HAL_Delay(ESC_DRVOFF_SETTLE_MS);
  esc_zero_drvoff_pin     = (uint8_t)HAL_GPIO_ReadPin(DRVOFF_PORT, DRVOFF_PIN);
  esc_zero_nfault_enabled = (uint8_t)HAL_GPIO_ReadPin(NFAULT3_PORT, NFAULT3_PIN);

  /* 3. Read faults while enabled. If something is still latched from startup,
        clear once and read again; a real fault will come straight back. */
  esc_zero_gate_read = esc_read_register(address, ESC_GATE_FAULT_STATUS_REG, &status);
  i2c1_unstick();
  if (esc_zero_gate_read == HAL_OK)
  {
    esc_zero_gate_first = status;
    if ((status & ESC_ENABLED_BAD_MASK) != 0U)
    {
      HAL_Delay(1U);
      esc_zero_clear = esc_write_register(address, ESC_ALGO_CTRL1_REG, ESC_CLEAR_FAULTS);
      i2c1_unstick();
      HAL_Delay(ESC_DRVOFF_SETTLE_MS);
      esc_zero_gate_read = esc_read_register(address, ESC_GATE_FAULT_STATUS_REG, &status);
      i2c1_unstick();
    }
    if (esc_zero_gate_read == HAL_OK)
    {
      esc_zero_gate_status = status;
    }
  }

  HAL_Delay(1U);
  esc_zero_ctrl_read = esc_read_register(address, ESC_CTRL_FAULT_STATUS_REG, &status);
  i2c1_unstick();
  if (esc_zero_ctrl_read == HAL_OK)
  {
    esc_zero_ctrl_status = status;
  }

  /* 4. Always disable the gate drivers again. Speed stays at 0 over I2C. */
  HAL_GPIO_WritePin(DRVOFF_PORT, DRVOFF_PIN, GPIO_PIN_SET);

  esc_zero_result = 0U;
  esc_zero_enable_passed = (uint8_t)(esc_zero_gate_read == HAL_OK &&
                                     esc_zero_ctrl_read == HAL_OK &&
                                     (esc_zero_gate_status & ESC_ENABLED_BAD_MASK) == 0U &&
                                     (esc_zero_ctrl_status & ESC_CTRL_BAD_MASK) == 0U &&
                                     esc_zero_drvoff_pin == 0U);
}

/* A motor-lock fault (such as loss of sync) stays latched in the ESC until CLR_FLT or a power
   cycle, and the ESC stays powered across an STM32 reset. With the gates off, command zero speed,
   clear faults once and read the status again. Gate-driver faults are never cleared here. */
static void esc_clear_latched_fault(void)
{
  if (esc_detected_addr == 0U || esc_gate_fault_read != HAL_OK || esc_ctrl_fault_read != HAL_OK ||
      esc_ctrl_fault_status == 0U || (esc_gate_fault_status & ESC_STARTUP_BAD_MASK) != 0U ||
      HAL_GPIO_ReadPin(DRVOFF_PORT, DRVOFF_PIN) != GPIO_PIN_SET)
  {
    return;
  }

  const uint16_t address = (uint16_t)esc_detected_addr << 1;
  esc_boot_ctrl_before_clear = esc_ctrl_fault_status;
  HAL_Delay(1U);
  if (esc_write_register(address, ESC_DEVICE_CTRL_REG, ESC_SPEED_ZERO_OVERRIDE) != HAL_OK)
  {
    i2c1_unstick();
    return;
  }
  HAL_Delay(1U);
  esc_boot_clear = esc_write_register(address, ESC_ALGO_CTRL1_REG, ESC_CLEAR_FAULTS);
  i2c1_unstick();
  if (esc_boot_clear != HAL_OK)
  {
    return;
  }
  HAL_Delay(ESC_DRVOFF_SETTLE_MS);

  uint32_t status = UINT32_MAX;
  esc_gate_fault_read = esc_read_register(address, ESC_GATE_FAULT_STATUS_REG, &status);
  i2c1_unstick();
  if (esc_gate_fault_read == HAL_OK)
  {
    esc_gate_fault_status = status;
  }
  HAL_Delay(1U);
  esc_ctrl_fault_read = esc_read_register(address, ESC_CTRL_FAULT_STATUS_REG, &status);
  i2c1_unstick();
  if (esc_ctrl_fault_read == HAL_OK)
  {
    esc_ctrl_fault_status = status;
  }
}

static EscBlockReason esc_boot_block_reason(void)
{
  if (esc_detected_addr == 0U)
  {
    return ESC_BLOCK_NO_ESC;
  }
  if (esc_gate_fault_read != HAL_OK || esc_ctrl_fault_read != HAL_OK)
  {
    return ESC_BLOCK_FAULT_READ;
  }
  if ((esc_gate_fault_status & ESC_STARTUP_BAD_MASK) != 0U)
  {
    return ESC_BLOCK_GATE_FAULT;
  }
  if (esc_ctrl_fault_status != 0U)
  {
    return ESC_BLOCK_CTRL_FAULT;
  }
  if (esc_config_ok_mask != 0xFFFU)
  {
    return ESC_BLOCK_CONFIG_READ;
  }
  if (HAL_GPIO_ReadPin(DRVOFF_PORT, DRVOFF_PIN) != GPIO_PIN_SET)
  {
    return ESC_BLOCK_DRVOFF_LOW;
  }
  return ESC_BLOCK_NONE;
}

/* Load temporary current limits with the motor disconnected and DRVOFF high. */
static void esc_apply_bench_limits(void)
{
  if (esc_limits_request != 1U)
  {
    return;
  }

  esc_limits_request = 0U;
  esc_limits_verified_mask = 0U;
  esc_limits_failed_reg = 0U;
  esc_limits_i2c_status = HAL_ERROR;

  esc_block_reason = esc_boot_block_reason();
  if (esc_block_reason != ESC_BLOCK_NONE)
  {
    esc_limits_result = ESC_LIMITS_BLOCKED;
    return;
  }

  /* FAULT_CONFIG1 must actively limit current. Modes 6 and above do not. */
  if (((esc_config_words[6] >> 24) & 0xFU) > 5U)
  {
    esc_limits_failed_reg = 0x92U;
    esc_limits_result = ESC_LIMITS_CONFIG_CHANGED;
    esc_block_reason = ESC_BLOCK_CONFIG_CHANGED;
    return;
  }

  const uint32_t closed_loop3 = esc_config_words[10];
  const uint32_t closed_loop4 = esc_config_words[11];
  const struct
  {
    uint8_t config_index;
    uint16_t reg;
    uint32_t startup_word;
    uint32_t bench_word;
  } limits[] = {
    /* Update the listed fields from the measured startup configuration. */
    { 9U, 0xACU, 0x000600FCU, 0x000600FFU }, /* CSA gain 40 V/V, bidirectional */
    { 1U, 0x82U, 0x6C9265B7U, 0x6C8A65B7U }, /* ALIGN_CURR_THR 0.2 V */
    /* MOTOR_STARTUP2 fields (datasheet Table 7-14): OL_DUTY[30:28] = 25%, OL_ILIMIT[27:23] = 0.2 V,
       OL_ACC_A1[22:18] = 300 Hz/s, OL_ACC_A2[17:13] = 5 Hz/s^2, OPN_CL_HANDOFF_THR[12:8] = 600 Hz,
       AUTO_HANDOFF[7] = off, MIN_DUTY[5:2] = 5%, OL_HANDOFF_CYCLES[1:0] = 6.
       The ramp reaches 600 Hz in about 2.0 s instead of 10.6 s at 30 Hz/s (0x313D3F15).
       Earlier words: 0x30BD3715 (0.1 V, 200 Hz) and 0x31BD3715 (0.3 V, 200 Hz). */
    { 2U, 0x84U, 0x332D3295U, 0x31693F15U },
    /* CLOSED_LOOP2: CBC_ILIMIT 0.3 V, INTEG_ZC_METHOD[0] = 0 (comparator zero crossing).
       Hybrid mode (0x02A1A40D, threshold 100) stalled the motor within 2 s, so it is off again. */
    { 4U, 0x88U, 0x02A1A428U, 0x02A1A40CU },
    /* CLOSED_LOOP3: dynamic degauss on. BEMF_THRESHOLD1/2 are forced back to the EEPROM value of
       1000 (code 0x24), since ESC RAM may still hold the hybrid test's 100 after an STM32 reset. */
    { 10U, ESC_CLOSED_LOOP3_REG, closed_loop3,
      (closed_loop3 & ~ESC_BEMF_THRESHOLD_MASK) | ESC_BEMF_THRESHOLD_1000 | ESC_DYN_DEGAUSS_EN },
    { 11U, ESC_CLOSED_LOOP4_REG, closed_loop4, closed_loop4 | ESC_DYN_VOLT_SCALING_EN },
    /* CLOSED_LOOP1 PWM_FREQ_OUT[17:13]: 20 kHz (code 0x0F) to 50 kHz (code 0x15). The datasheet
       advises higher PWM frequency for motors with a low L/R ratio. All other fields unchanged. */
    { 3U, 0x86U, 0x1025E600U, 0x1026A600U },
    /* FAULT_CONFIG1 MTR_LCK_MODE[6:3]: latched shutdown (0) to report only (8). The ESC still sets
       LOSS_OF_SYNC in CONTROLLER_FAULT_STATUS but keeps driving the motor. Current limits stay
       active. Bench diagnostic only. */
    { 6U, 0x92U, 0x71783604U, 0x71783644U },
  };

  for (unsigned i = 0; i < sizeof limits / sizeof limits[0]; ++i)
  {
    const uint32_t current = esc_config_words[limits[i].config_index];
    /* A debugger restart can leave the previous test settings in ESC RAM. */
    const uint8_t prior_open_loop_setting =
        (limits[i].reg == 0x84U &&
         (current == 0x31AD3295U || current == 0x31C13295U ||
          current == 0x31C12B15U || current == 0x31C13315U ||
          current == 0x31C13615U || current == 0x31C13715U ||
          current == 0x31C13915U || current == 0x31BD3715U ||
          current == 0x30BD3715U || current == 0x313D3F15U)) ||
        (limits[i].reg == 0x88U && current == 0x02A1A40DU);
    if (current != limits[i].startup_word && current != limits[i].bench_word && !prior_open_loop_setting)
    {
      esc_limits_failed_reg = limits[i].reg;
      esc_limits_result = ESC_LIMITS_CONFIG_CHANGED;
      esc_block_reason = ESC_BLOCK_CONFIG_CHANGED;
      return;
    }
  }

  const uint16_t address = (uint16_t)esc_detected_addr << 1;
  esc_limits_failed_reg = ESC_DEVICE_CTRL_REG;
  HAL_Delay(1U);
  esc_limits_i2c_status = esc_write_register(address, ESC_DEVICE_CTRL_REG, ESC_SPEED_ZERO_OVERRIDE);
  i2c1_unstick();
  if (esc_limits_i2c_status != HAL_OK)
  {
    esc_limits_result = ESC_LIMITS_ZERO_FAILED;
    esc_block_reason = ESC_BLOCK_LIMITS_FAILED;
    return;
  }

  for (unsigned i = 0; i < sizeof limits / sizeof limits[0]; ++i)
  {
    esc_limits_failed_reg = limits[i].reg;
    HAL_Delay(1U);
    esc_limits_i2c_status = esc_write_register(address, limits[i].reg, limits[i].bench_word);
    i2c1_unstick();
    if (esc_limits_i2c_status != HAL_OK)
    {
      esc_limits_result = ESC_LIMITS_WRITE_FAILED;
      esc_block_reason = ESC_BLOCK_LIMITS_FAILED;
      return;
    }

    uint32_t readback = UINT32_MAX;
    HAL_Delay(1U);
    esc_limits_i2c_status = esc_read_register(address, limits[i].reg, &readback);
    i2c1_unstick();
    esc_limits_readback[i] = readback;
    if (esc_limits_i2c_status != HAL_OK)
    {
      esc_limits_result = ESC_LIMITS_READ_FAILED;
      esc_block_reason = ESC_BLOCK_LIMITS_FAILED;
      return;
    }
    if (readback != limits[i].bench_word)
    {
      esc_limits_result = ESC_LIMITS_MISMATCH;
      esc_block_reason = ESC_BLOCK_LIMITS_FAILED;
      return;
    }
    esc_limits_verified_mask |= (uint8_t)(1U << i);
  }

  esc_limits_failed_reg = 0U;
  esc_limits_result = ESC_LIMITS_VERIFIED;
}

static HAL_StatusTypeDef esc_write_duty_command(uint16_t address, uint8_t percent)
{
  const uint32_t reference = (32767UL * percent + 50UL) / 100UL;
  return esc_write_register(address, ESC_DEVICE_CTRL_REG,
                            (reference << 16) | ESC_SPEED_ZERO_OVERRIDE);
}

/* Check fault registers with DRVOFF low and the speed command still zero. */
static EscSpinResult esc_run_enabled_spin(uint16_t address)
{
  const uint32_t drvoff_only = 0x01000000U;
  const uint32_t drvoff_with_summary = 0x81000000U;
  HAL_Delay(ESC_DRVOFF_SETTLE_MS);

  /* Read both fault words before issuing a single clear at zero speed. */
  for (unsigned attempt = 0; attempt < 2U; ++attempt)
  {
    esc_spin_pre_drvoff = (uint8_t)HAL_GPIO_ReadPin(DRVOFF_PORT, DRVOFF_PIN);
    esc_spin_pre_nfault = (uint8_t)HAL_GPIO_ReadPin(NFAULT3_PORT, NFAULT3_PIN);
    if (esc_spin_pre_drvoff != 0U)
    {
      return ESC_SPIN_PRECHECK_FAILED;
    }
    if (esc_spin_pre_nfault == 0U)
    {
      return ESC_SPIN_NFAULT;
    }

    uint32_t gate = UINT32_MAX;
    esc_spin_pre_gate_read = esc_read_register(address, ESC_GATE_FAULT_STATUS_REG, &gate);
    esc_spin_pre_i2c_isr = esc_i2c_isr;
    esc_spin_pre_gate_status = gate;
    if (attempt == 0U)
    {
      esc_spin_pre_gate_first = gate;
    }
    if (esc_spin_pre_gate_read != HAL_OK)
    {
      return ESC_SPIN_PRECHECK_FAILED;
    }

    const uint32_t fault = gate & ESC_ENABLED_BAD_MASK;
    if (fault != 0U &&
        (attempt != 0U || (fault != drvoff_only && fault != drvoff_with_summary)))
    {
      return ESC_SPIN_PRECHECK_FAILED;
    }

    uint32_t controller = UINT32_MAX;
    HAL_Delay(1U);
    esc_spin_pre_ctrl_read = esc_read_register(address, ESC_CTRL_FAULT_STATUS_REG, &controller);
    esc_spin_pre_i2c_isr = esc_i2c_isr;
    esc_spin_pre_ctrl_status = controller;
    if (esc_spin_pre_ctrl_read != HAL_OK || (controller & ESC_CTRL_BAD_MASK) != 0U)
    {
      return ESC_SPIN_PRECHECK_FAILED;
    }
    if (fault == 0U)
    {
      break;
    }

    /* DRV_OFF is the sole indication. Use the clear that passed the zero-speed test. */
    HAL_Delay(1U);
    if (HAL_GPIO_ReadPin(DRVOFF_PORT, DRVOFF_PIN) != GPIO_PIN_RESET)
    {
      return ESC_SPIN_PRECHECK_FAILED;
    }
    if (HAL_GPIO_ReadPin(NFAULT3_PORT, NFAULT3_PIN) == GPIO_PIN_RESET)
    {
      return ESC_SPIN_NFAULT;
    }
    esc_spin_pre_clear_attempted = 1U;
    esc_spin_pre_clear = esc_write_register(address, ESC_ALGO_CTRL1_REG, ESC_CLEAR_FAULTS);
    esc_spin_pre_i2c_isr = esc_i2c_isr;
    if (esc_spin_pre_clear != HAL_OK)
    {
      return ESC_SPIN_PRECHECK_FAILED;
    }
    HAL_Delay(ESC_DRVOFF_SETTLE_MS);
  }

  HAL_Delay(1U);
  if (HAL_GPIO_ReadPin(NFAULT3_PORT, NFAULT3_PIN) == GPIO_PIN_RESET)
  {
    return ESC_SPIN_NFAULT;
  }
  esc_spin_window_start = HAL_GetTick();
  esc_spin_window_active = 1U;
  esc_spin_start_status = esc_write_duty_command(address, ESC_STEP_LOW_PERCENT);
  if (esc_spin_start_status != HAL_OK)
  {
    esc_spin_window_active = 0U;
    return (esc_spin_window_result == ESC_SPIN_IDLE) ? ESC_SPIN_COMMAND_FAILED : esc_spin_window_result;
  }

  static const uint8_t next_duty[] = {
    [ESC_STEP_LOW] = ESC_STEP_HIGH_PERCENT,
    [ESC_STEP_HIGH] = ESC_STEP_LOW_PERCENT,
    [ESC_STEP_RETURN_LOW] = 0U
  };
  EscSpinStep step = ESC_STEP_LOW;
  uint32_t step_started_ms = 0U;
  uint32_t next_sample_ms = esc_spin_first_poll_ms;
  while (!esc_spin_cancel_window())
  {
    const uint32_t elapsed = HAL_GetTick() - esc_spin_window_start;
    if (step == ESC_STEP_LOW && elapsed >= ESC_HANDOFF_TIMEOUT_MS)
    {
      return ESC_SPIN_HANDOFF_TIMEOUT;
    }
    if (elapsed < next_sample_ms || esc_spin_trace_count >= ESC_TRACE_MAX_SAMPLES)
    {
      HAL_Delay(1U);
      continue;
    }

    uint32_t word;
    esc_spin_trace_read = esc_read_register(address, ESC_SYS_STATUS2_REG, &word);
    if (esc_spin_window_result != ESC_SPIN_IDLE)
    {
      return esc_spin_window_result;
    }
    if (esc_spin_trace_read != HAL_OK)
    {
      esc_spin_window_active = 0U;
      esc_spin_elapsed_ms = HAL_GetTick() - esc_spin_window_start;
      return ESC_SPIN_TRACE_FAILED;
    }

    const uint32_t state = word >> 28;
    const uint32_t speed = word & 0xFFFFU;
    const uint8_t index = esc_spin_trace_count;
    esc_spin_trace[index].ms = elapsed;
    esc_spin_trace[index].state = state;
    esc_spin_trace[index].speed_tenths_hz = speed;
    esc_spin_trace[index].pvdd_tenths_v = UINT32_MAX;
    esc_spin_trace[index].step = step;
    esc_spin_trace_count = index + 1U;
    if (state == ESC_SYS_STATE_FAULT)
    {
      esc_spin_window_active = 0U;
      esc_spin_elapsed_ms = HAL_GetTick() - esc_spin_window_start;
      return ESC_SPIN_ESC_FAULT;
    }
    uint32_t voltage_status;
    HAL_Delay(1U);
    esc_spin_pvdd_read = esc_read_register(address, ESC_SYS_STATUS1_REG, &voltage_status);
    if (esc_spin_window_result != ESC_SPIN_IDLE)
    {
      return esc_spin_window_result;
    }
    if (esc_spin_pvdd_read != HAL_OK)
    {
      esc_spin_window_active = 0U;
      esc_spin_elapsed_ms = HAL_GetTick() - esc_spin_window_start;
      return ESC_SPIN_TRACE_FAILED;
    }

    /* SYS_STATUS1.VOLT_MAG is already in tenths of a volt. */
    const uint32_t pvdd_tenths_v = voltage_status >> 16;
    esc_spin_trace[index].pvdd_tenths_v = pvdd_tenths_v;
    if (pvdd_tenths_v < esc_spin_min_pvdd_tenths_v)
    {
      esc_spin_min_pvdd_tenths_v = pvdd_tenths_v;
      esc_spin_min_pvdd_ms = HAL_GetTick() - esc_spin_window_start;
    }

    /* A failed read here only skips the record; the run continues. */
    uint32_t controller;
    HAL_Delay(1U);
    const HAL_StatusTypeDef ctrl_read = esc_read_register(address, ESC_CTRL_FAULT_STATUS_REG, &controller);
    if (esc_spin_window_result != ESC_SPIN_IDLE)
    {
      return esc_spin_window_result;
    }
    if (ctrl_read != HAL_OK)
    {
      i2c1_unstick();
    }
    else
    {
      esc_spin_ctrl_seen |= controller;
      if ((controller & ESC_CTRL_LOSS_OF_SYNC) != 0U)
      {
        if (esc_spin_sync_reports == 0U)
        {
          esc_spin_first_sync_ms = elapsed;
        }
        esc_spin_sync_reports++;
      }
    }
    next_sample_ms = elapsed + ESC_TRACE_PERIOD_MS;

    const uint8_t running = (state == ESC_SYS_STATE_RUN && speed != 0U);
    if (step == ESC_STEP_STOP)
    {
      if ((elapsed - step_started_ms) >= ESC_STOP_OBSERVE_MS)
      {
        return ESC_SPIN_SEQUENCE_COMPLETE;
      }
      continue;
    }
    if (step == ESC_STEP_LOW)
    {
      if (running == 0U)
      {
        step_started_ms = 0U;
        continue;
      }
      if (step_started_ms == 0U)
      {
        step_started_ms = elapsed;
      }
    }
    else if (running == 0U)
    {
      return ESC_SPIN_LOST_RUN;
    }

    const uint32_t hold_ms = (step == ESC_STEP_LOW) ? ESC_LOW_STABLE_MS : ESC_STEP_HOLD_MS;
    if ((elapsed - step_started_ms) < hold_ms)
    {
      continue;
    }

    esc_spin_step_speed_tenths_hz[step] = speed;
    HAL_Delay(1U);
    esc_spin_step_write = esc_write_duty_command(address, next_duty[step]);
    if (esc_spin_window_result != ESC_SPIN_IDLE)
    {
      return esc_spin_window_result;
    }
    if (esc_spin_step_write != HAL_OK)
    {
      return ESC_SPIN_COMMAND_FAILED;
    }

    step = (EscSpinStep)(step + 1);
    esc_spin_step = step;
    step_started_ms = HAL_GetTick() - esc_spin_window_start;
    next_sample_ms = step_started_ms + ESC_TRACE_PERIOD_MS;
  }

  return esc_spin_window_result;
}

/* One Motor 3 test per debugger request. Secure the motor and remove the propeller. */
static void esc_run_bench_spin(void)
{
  if (esc_spin_request != 1U)
  {
    return;
  }

  esc_spin_request = 0U;
  /* All eight bench-limit registers (bits 0-7) must have verified. If the limits were
     blocked, esc_block_reason already holds the boot reason. */
  if (esc_limits_result != ESC_LIMITS_VERIFIED || esc_limits_verified_mask != 0xFFU)
  {
    if (esc_block_reason == ESC_BLOCK_NONE)
    {
      esc_block_reason = ESC_BLOCK_LIMITS_FAILED;
    }
    esc_spin_result = ESC_SPIN_BLOCKED;
    return;
  }
  if (esc_detected_addr != 0x60U || esc_config_words[8] != 0x032184A6U ||
      esc_config_words[5] != 0x1F400640U)
  {
    esc_block_reason = ESC_BLOCK_CONFIG_CHANGED;
    esc_spin_result = ESC_SPIN_BLOCKED;
    return;
  }
  if (HAL_GPIO_ReadPin(DRVOFF_PORT, DRVOFF_PIN) != GPIO_PIN_SET)
  {
    esc_block_reason = ESC_BLOCK_DRVOFF_LOW;
    esc_spin_result = ESC_SPIN_BLOCKED;
    return;
  }

  const uint16_t address = (uint16_t)esc_detected_addr << 1;
  uint32_t const_speed;
  HAL_Delay(1U);
  esc_spin_mode_read = esc_read_register(address, ESC_CONST_SPEED_REG, &const_speed);
  if (esc_spin_mode_read != HAL_OK)
  {
    i2c1_unstick();
    esc_spin_result = ESC_SPIN_PRECHECK_FAILED;
    return;
  }
  esc_spin_closed_loop_mode = (uint8_t)(const_speed & 0x03U);
  if (esc_spin_closed_loop_mode != 0U)
  {
    esc_spin_result = ESC_SPIN_DUTY_MODE_REQUIRED;
    return;
  }

  HAL_Delay(1U);
  if (esc_write_register(address, ESC_DEVICE_CTRL_REG, ESC_SPEED_ZERO_OVERRIDE) != HAL_OK)
  {
    esc_spin_result = ESC_SPIN_ZERO_FAILED;
    return;
  }
  HAL_Delay(1U);
  HAL_GPIO_WritePin(DRVOFF_PORT, DRVOFF_PIN, GPIO_PIN_RESET);
  const EscSpinResult result = esc_run_enabled_spin(address);

  /* Disable the gates before any I2C cleanup, including on a failed command. */
  HAL_GPIO_WritePin(DRVOFF_PORT, DRVOFF_PIN, GPIO_PIN_SET);
  if (esc_spin_window_active != 0U)
  {
    esc_spin_elapsed_ms = HAL_GetTick() - esc_spin_window_start;
    esc_spin_window_active = 0U;
  }
  esc_spin_drvoff_after = (uint8_t)HAL_GPIO_ReadPin(DRVOFF_PORT, DRVOFF_PIN);
  i2c1_unstick();

  HAL_Delay(1U);
  esc_spin_stop_status = esc_write_register(address, ESC_DEVICE_CTRL_REG, ESC_SPEED_ZERO_OVERRIDE);
  i2c1_unstick();

  uint32_t status = UINT32_MAX;
  HAL_Delay(1U);
  esc_spin_gate_read = esc_read_register(address, ESC_GATE_FAULT_STATUS_REG, &status);
  i2c1_unstick();
  esc_spin_gate_status = status;

  status = UINT32_MAX;
  HAL_Delay(1U);
  esc_spin_ctrl_read = esc_read_register(address, ESC_CTRL_FAULT_STATUS_REG, &status);
  i2c1_unstick();
  esc_spin_ctrl_status = status;
  esc_spin_result = result;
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

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */
  i2c1_bus_recover();   /* free the bus in case a chip was left mid-transfer by a debugger reset */
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_RNG_Init();
  MX_RADIO_Init();
  MX_RADIO_TIMER_Init();
  MX_PKA_Init();
  MX_I2C1_Init();
  MX_LPUART1_UART_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  HAL_Delay(500);  /* your working fix: give the IMU and motor driver time to power up */

  /* Scan the whole I2C bus once and list every address that answers */
  i2c_found_count = 0U;
  for (uint8_t a = 0x08U; a < 0x78U; a++)
  {
    if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(a << 1), 2, ESC_I2C_TIMEOUT_MS) == HAL_OK)
    {
      if (i2c_found_count < 8U)
      {
        i2c_found[i2c_found_count] = a;
      }
      i2c_found_count++;
    }
    i2c1_unstick();
  }

  /* Startup fault check, retried in case the driver is still booting.
     Stops as soon as one attempt reads both fault registers. */
  esc_check_attempts = 0U;
  do
  {
    if (esc_check_attempts != 0U)
    {
      HAL_Delay(ESC_CHECK_RETRY_MS);
    }
    esc_check_attempts++;
    esc_detected_addr   = 0U;
    esc_gate_fault_read = HAL_ERROR;
    esc_ctrl_fault_read = HAL_ERROR;
    esc_check_faults();
    i2c1_unstick();   /* in case a motor-driver register read timed out */
  } while ((esc_gate_fault_read != HAL_OK || esc_ctrl_fault_read != HAL_OK) &&
           esc_check_attempts < ESC_CHECK_MAX_ATTEMPTS);

  /* Clear the loss-of-sync fault the previous run left latched, so no power cycle is needed. */
  esc_clear_latched_fault();

  static const uint16_t esc_config_regs[] = {
      0x80U, 0x82U, 0x84U,  /* ISD_CONFIG and MOTOR_STARTUP1/2 */
      0x86U, 0x88U, 0x90U,  /* CLOSED_LOOP1/2 and CONST_PWR */
      0x92U, 0x94U,         /* FAULT_CONFIG1/2 */
      0x9AU, 0xACU,         /* REF_PROFILES1 and GD_CONFIG1 */
      ESC_CLOSED_LOOP3_REG, ESC_CLOSED_LOOP4_REG  /* Phase-voltage sensing settings */
  };

  if (esc_detected_addr != 0U && esc_gate_fault_read == HAL_OK)
  {
      const uint16_t address = (uint16_t)esc_detected_addr << 1;

      for (unsigned i = 0; i < sizeof esc_config_regs / sizeof esc_config_regs[0]; ++i)
      {
          uint32_t value = UINT32_MAX;
          HAL_Delay(1U);
          if (esc_read_register(address, esc_config_regs[i], &value) == HAL_OK)
          {
              esc_config_ok_mask |= 1U << i;
          }
          esc_config_words[i] = value;
          i2c1_unstick();
      }
  }

  esc_apply_bench_limits();        /* Runs automatically at boot (esc_limits_request starts at 1). */
  esc_zero_speed_enable_test();   /* Skipped unless esc_zero_enable_request is set to 1. */
  esc_run_bench_spin();            /* ONLY BREAKPOINT: set esc_spin_request to 1 here, then step over. */

  uint8_t id = 0;
  imu_ping = HAL_I2C_IsDeviceReady(&hi2c1, IMU_ADDR, 3, 10);
  imu_read = HAL_I2C_Mem_Read(&hi2c1, IMU_ADDR, IMU_REG_WHO_AM_I,
                              I2C_MEMADD_SIZE_8BIT, &id, 1, 10);
  imu_err  = HAL_I2C_GetError(&hi2c1);
  imu_id   = id;

  if (imu_read == HAL_OK && imu_id == 0x6A)
  {
      uint8_t ctrl3 = 0x44;  /* Block data update + register auto-increment */
      uint8_t rates[] = {
          0x40,             /* CTRL1_XL: 104 Hz, +/-2 g */
          0x40              /* CTRL2_G: 104 Hz, +/-250 deg/s */
      };

      imu_config = HAL_I2C_Mem_Write(&hi2c1, IMU_ADDR, 0x12,
                                    I2C_MEMADD_SIZE_8BIT, &ctrl3, 1, 10);
      if (imu_config == HAL_OK)
      {
          imu_config = HAL_I2C_Mem_Write(&hi2c1, IMU_ADDR, 0x10,
                                        I2C_MEMADD_SIZE_8BIT, rates, sizeof rates, 10);
      }
  }

  /* USER CODE END 2 */

  /* Init code for STM32_BLE */
  MX_APPE_Init(NULL);

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */
    MX_APPE_Process();

    /* USER CODE BEGIN 3 */
    static uint32_t last_imu_poll = 0;
    uint32_t now = HAL_GetTick();

    /* Press test: ping the motor driver 10 times a second while running.
       Watch esc_live_ok / esc_live_fail and press gently on U6 and the bodge wires. */
    static uint32_t last_esc_ping = 0;
    if ((now - last_esc_ping) >= 100U)
    {
        last_esc_ping = now;
        esc_live_last = HAL_I2C_IsDeviceReady(&hi2c1, ESC_FACTORY_HAL_ADDR, 1, ESC_I2C_TIMEOUT_MS);
        if (esc_live_last == HAL_OK)
        {
            esc_live_ok++;
        }
        else
        {
            esc_live_fail++;
        }
        i2c1_unstick();
    }

    if (imu_config == HAL_OK && (now - last_imu_poll) >= 20U)
    {
        last_imu_poll = now;
        uint8_t status = 0;
        uint8_t data[12];

        imu_sample = HAL_I2C_Mem_Read(&hi2c1, IMU_ADDR, 0x1E,
                                     I2C_MEMADD_SIZE_8BIT, &status, 1, 10);

        /* Bits 0 and 1 indicate fresh accelerometer and gyro data. */
        if (imu_sample == HAL_OK && (status & 0x03U) == 0x03U)
        {
            /* Starting at OUTX_L_G: gyro X/Y/Z, then accel X/Y/Z. */
            imu_sample = HAL_I2C_Mem_Read(&hi2c1, IMU_ADDR, 0x22,
                                         I2C_MEMADD_SIZE_8BIT, data, sizeof data, 10);
            if (imu_sample == HAL_OK)
            {
                for (unsigned axis = 0; axis < 3; ++axis)
                {
                    unsigned i = 2U * axis;
                    imu_gyro[axis] = (int16_t)(data[i] | (data[i + 1] << 8));
                    imu_accel[axis] = (int16_t)(data[i + 6] | (data[i + 7] << 8));
                }
                ++imu_samples;
            }
        }
        if (imu_sample != HAL_OK)
        {
            i2c1_unstick();   /* self-heal instead of returning HAL_BUSY forever */
        }
    }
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the SYSCLKSource and SYSCLKDivider
  */
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_RC64MPLL;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_RC64MPLL_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_WAIT_STATES_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_SMPS;
  PeriphClkInitStruct.SmpsDivSelection = RCC_SMPSCLK_DIV4;

  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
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

  ADC_ChannelConfTypeDef ConfigChannel = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ConversionType = ADC_CONVERSION_WITH_DS;
  hadc1.Init.SequenceLength = 1;
  hadc1.Init.SamplingMode = ADC_SAMPLING_AT_START;
  hadc1.Init.SampleRate = ADC_SAMPLE_RATE_16;
  hadc1.Init.InvertOutputMode = ADC_DATA_INVERT_NONE;
  hadc1.Init.Overrun = ADC_NEW_DATA_IS_LOST;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DownSamplerConfig.DataWidth = ADC_DS_DATA_WIDTH_12_BIT;
  hadc1.Init.DownSamplerConfig.DataRatio = ADC_DS_RATIO_1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  ConfigChannel.Channel = ADC_CHANNEL_VINP2;
  ConfigChannel.Rank = ADC_RANK_1;
  ConfigChannel.VoltRange = ADC_VIN_RANGE_1V2;
  ConfigChannel.CalibrationPoint.Number = ADC_CALIB_NONE;
  ConfigChannel.CalibrationPoint.Gain = 0x00;
  ConfigChannel.CalibrationPoint.Offset = 0x00;
  if (HAL_ADC_ConfigChannel(&hadc1, &ConfigChannel) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x70923F5FU;  /* About 50 kHz with a 64 MHz I2C clock */
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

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
  hlpuart1.Init.BaudRate = 209700;
  hlpuart1.Init.WordLength = UART_WORDLENGTH_7B;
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
  * @brief PKA Initialization Function
  * @param None
  * @retval None
  */
static void MX_PKA_Init(void)
{

  /* USER CODE BEGIN PKA_Init 0 */

  /* USER CODE END PKA_Init 0 */

  /* USER CODE BEGIN PKA_Init 1 */

  /* USER CODE END PKA_Init 1 */
  hpka.Instance = PKA;
  if (HAL_PKA_Init(&hpka) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN PKA_Init 2 */

  /* USER CODE END PKA_Init 2 */

}

/**
  * @brief RADIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_RADIO_Init(void)
{

  /* USER CODE BEGIN RADIO_Init 0 */

  /* USER CODE END RADIO_Init 0 */

  RADIO_HandleTypeDef hradio = {0};

  /* USER CODE BEGIN RADIO_Init 1 */

  /* USER CODE END RADIO_Init 1 */

  if (__HAL_RCC_RADIO_IS_CLK_DISABLED())
  {
    /* Radio Peripheral reset */
    __HAL_RCC_RADIO_FORCE_RESET();
    __HAL_RCC_RADIO_RELEASE_RESET();

    /* Enable Radio peripheral clock */
    __HAL_RCC_RADIO_CLK_ENABLE();
  }
  hradio.Instance = RADIO;
  HAL_RADIO_Init(&hradio);
  /* USER CODE BEGIN RADIO_Init 2 */

  /* USER CODE END RADIO_Init 2 */

}

/**
  * @brief RADIO_TIMER Initialization Function
  * @param None
  * @retval None
  */
static void MX_RADIO_TIMER_Init(void)
{

  /* USER CODE BEGIN RADIO_TIMER_Init 0 */

  /* USER CODE END RADIO_TIMER_Init 0 */

  RADIO_TIMER_InitTypeDef RADIO_TIMER_InitStruct = {0};

  /* USER CODE BEGIN RADIO_TIMER_Init 1 */

  /* USER CODE END RADIO_TIMER_Init 1 */

  if (__HAL_RCC_RADIO_IS_CLK_DISABLED())
  {
    /* Radio Peripheral reset */
    __HAL_RCC_RADIO_FORCE_RESET();
    __HAL_RCC_RADIO_RELEASE_RESET();

    /* Enable Radio peripheral clock */
    __HAL_RCC_RADIO_CLK_ENABLE();
  }
  /* Wait to be sure that the Radio Timer is active */
  while(LL_RADIO_TIMER_GetAbsoluteTime(WAKEUP) < 0x10);
  RADIO_TIMER_InitStruct.XTAL_StartupTime = 320;
  RADIO_TIMER_InitStruct.enableInitialCalibration = FALSE;
  RADIO_TIMER_InitStruct.periodicCalibrationInterval = 0;
  HAL_RADIO_TIMER_Init(&RADIO_TIMER_InitStruct);
  /* USER CODE BEGIN RADIO_TIMER_Init 2 */

  /* USER CODE END RADIO_TIMER_Init 2 */

}

/**
  * @brief RNG Initialization Function
  * @param None
  * @retval None
  */
static void MX_RNG_Init(void)
{

  /* USER CODE BEGIN RNG_Init 0 */

  /* USER CODE END RNG_Init 0 */

  /* USER CODE BEGIN RNG_Init 1 */

  /* USER CODE END RNG_Init 1 */
  hrng.Instance = RNG;
  if (HAL_RNG_Init(&hrng) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN RNG_Init 2 */

  /* USER CODE END RNG_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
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
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_4, GPIO_PIN_SET);

  /*Configure GPIO pin : PA8 */
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PA2 */
  GPIO_InitStruct.Pin = GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF5_SWDIO;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB11 PB10 PB9 PB8 */
  GPIO_InitStruct.Pin = GPIO_PIN_11|GPIO_PIN_10|GPIO_PIN_9|GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PB4 */
  GPIO_InitStruct.Pin = GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /**/
  HAL_PWREx_EnableGPIOPullUp(PWR_GPIO_A, PWR_GPIO_BIT_2);

  /*RT DEBUG GPIO_Init */
  RT_DEBUG_GPIO_Init();

  /**/
  HAL_PWREx_DisableGPIOPullUp(PWR_GPIO_B, PWR_GPIO_BIT_11|PWR_GPIO_BIT_10|PWR_GPIO_BIT_9|PWR_GPIO_BIT_8
                          |PWR_GPIO_BIT_4);

  /**/
  HAL_PWREx_DisableGPIOPullDown(PWR_GPIO_B, PWR_GPIO_BIT_11|PWR_GPIO_BIT_10|PWR_GPIO_BIT_9|PWR_GPIO_BIT_8
                          |PWR_GPIO_BIT_4);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @param None
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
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
