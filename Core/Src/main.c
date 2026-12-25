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
#include "adc.h"
#include "dma.h"
#include "i2c.h"
#include "iwdg.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <stdbool.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
  STATE_NORMAL  = 0U, /* Normal çalışma */
  STATE_FAULT   = 1U, /* IMU veri kaybı / I2C hatası (Servolar durur) */
  STATE_ESTOP   = 2U, /* Donanım E-Stop butonu aktif (Servolar durur) */
  STATE_CLAMPED = 3U  /* Mekanik sınır aşımı (±60 deg clamping aktif) */
} SystemState_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* IMU (GY-91 / MPU-9250) Sabitleri */
#define IMU_I2C_ADDR            (0x68U << 1)
#define IMU_I2C_TIMEOUT_MS      5U
#define IMU_REG_CONFIG          0x1AU
#define IMU_REG_GYRO_CONFIG     0x1BU
#define IMU_REG_ACCEL_CONFIG    0x1CU
#define IMU_REG_ACCEL_XOUT_H    0x3BU
#define IMU_REG_PWR_MGMT_1      0x6BU
#define IMU_REG_WHO_AM_I        0x75U
#define IMU_MAX_CONSEC_ERRORS   3U
#define IMU_RECOVERY_TICKS      50U    /* 50 x 10ms = 500ms'de bir I2C toparlama */

/* Kontrol Döngüsü, Filtre ve Durağan Bias Takibi (ZUPT) Sabitleri */
#define LOOP_DT_SEC             0.01f  /* TIM2 = 100 Hz */
#define COMP_FILTER_ALPHA       0.96f
#define RAD_TO_DEG              57.2957795f
#define ACCEL_SENS_2G           16384.0f
#define GYRO_SENS_250DPS        131.0f
#define ZUPT_GYRO_THRESH_DPS    2.0f   /* Durağanlık tespiti jiroskop eşiği */
#define ZUPT_ACCEL_TOL_G        0.08f  /* Durağanlık tespiti ivme (1g +- tol) eşiği */
#define ZUPT_BIAS_ALPHA         0.005f /* Durağan halde canlı bias güncelleme hızı */
#define PITCH_GYRO_SIGN         1.0f   /* Pitch hareketinde ters sıçrama olursa -1.0f yapın */
#define ROLL_GYRO_SIGN          1.0f   /* Roll hareketinde ters sıçrama olursa -1.0f yapın */

/* ADC ve Kazanç Ölçekleme */
#define ADC_DMA_BUF_LEN         32U
#define GAIN_MIN                0.5f
#define GAIN_MAX                1.5f

/* Mekanik Sınırlandırma (Clamping) ve 360° Sürekli Servo Kalibrasyonu */
#define ANGLE_LIMIT_DEG         60.0f  /* Her iki servo için -60° .. +60° sınırı */
#define SERVO_MIN_US            1000U
#define SERVO_MAX_US            2000U
#define SERVO_ROLL_STOP_US      1500U  /* Alt servo (Roll) dururken kayıyorsa 1480-1520 arası ayarlayın */
#define SERVO_PITCH_STOP_US     1500U  /* Üst servo (Pitch) dururken kayıyorsa 1480-1520 arası ayarlayın */
#define SERVO_DRIVE_OFFSET_US   100U   /* Dönüş hızı darbe farkı (STOP +- 100 us) */
#define SERVO_ROLL_SPEED_DPS    120.0f /* Alt servo gerçek hızı (deg/sn) */
#define SERVO_PITCH_SPEED_DPS   120.0f /* Üst servo gerçek hızı (deg/sn) */
#define SERVO_POS_TOL_DEG       2.0f   /* Hedef açıya varış ve durma toleransı (+-2 derece) */
#define ROLL_INVERT             1.0f   /* Alt servo ters dönerse -1.0f yapın */
#define PITCH_INVERT            1.0f   /* Üst servo ters dönerse -1.0f yapın */

/* E-Stop Ayarı (33 kOhm Harici Pull-Up + NO Buton) */
#define ESTOP_ACTIVE_STATE      GPIO_PIN_RESET
#define ESTOP_AUTO_RECOVER      0U     /* 0U: Reset'e kadar kilitle | 1U: Bırakınca devam et */

/* Clamping Görsel Göstergesi (Nucleo Dahili Mavi LD2 = PB7) */
#define CLAMP_LED_PORT          GPIOB
#define CLAMP_LED_PIN           GPIO_PIN_7

/* Telemetri Hızı */
#define TELEMETRY_DIVIDER       5U     /* 100 Hz / 5 = 20 Hz */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* CubeMonitor ve Live Expressions ile izlenebilir global değişkenler */
volatile SystemState_t g_sys_state = STATE_NORMAL;
float    g_roll_deg      = 0.0f;
float    g_pitch_deg     = 0.0f;
float    g_gain          = 1.0f;
float    g_cmd_roll_deg  = 0.0f;
float    g_cmd_pitch_deg = 0.0f;
float    g_est_roll_deg  = 0.0f; /* 360° alt servonun (Roll) tahmini güncel konumu */
float    g_est_pitch_deg = 0.0f; /* 360° üst servonun (Pitch) tahmini güncel konumu */
uint16_t g_pwm_roll_us   = SERVO_ROLL_STOP_US;
uint16_t g_pwm_pitch_us  = SERVO_PITCH_STOP_US;
uint8_t  g_imu_who_am_i  = 0U;

/* Dahili sürücü ve kalibrasyon değişkenleri */
static volatile uint8_t  s_control_tick = 0U;
static uint16_t          s_adc_dma_buf[ADC_DMA_BUF_LEN];
static char              s_uart_tx_buf[128];

static float    s_gyro_bias_x    = 0.0f;
static float    s_gyro_bias_y    = 0.0f;
static float    s_gyro_bias_z    = 0.0f;
static float    s_pitch_zero_deg = 0.0f; /* Açılıştaki ilk Pitch referansı */
static float    s_roll_zero_deg  = 0.0f; /* Açılıştaki ilk Roll referansı */
static uint8_t  s_imu_err_cnt    = 0U;
static uint16_t s_recovery_cnt   = 0U;
static uint8_t  s_telem_cnt      = 0U;
static uint8_t  s_fault_blink    = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static float    ClampFloat(float val, float min_v, float max_v);
static void     Gimbal_StopAll(void);
static uint16_t Gimbal_DriveAxis360(float target_deg, float *est_deg,
                                    uint16_t stop_us, uint16_t drive_offset_us,
                                    float speed_dps, float invert_dir);
static void     Gimbal_Update360(float roll_deg, float pitch_deg);
static float    ADC_ReadGain(void);
static bool     IMU_Init(void);
static bool     IMU_ReadRaw(int16_t *ax, int16_t *ay, int16_t *az,
                            int16_t *gx, int16_t *gy, int16_t *gz);
static void     IMU_CalibrateZeroPose(void);
static void     IMU_RecoverBus(void);
static void     Telemetry_Send(void);
static void     Control_Step100Hz(void);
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
  /* Debug breakpoint sırasında IWDG'nin işlemciyi resetlemesini engeller */
  __HAL_DBGMCU_FREEZE_IWDG();
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_TIM4_Init();
  MX_USART3_UART_Init();
  MX_IWDG_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  /* 1. 360° servoları durma darbesinde (1500 us) başlat ve başlangıç konumunu 0 kabul et */
  g_est_roll_deg  = 0.0f;
  g_est_pitch_deg = 0.0f;
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);
  Gimbal_StopAll();
  HAL_GPIO_WritePin(CLAMP_LED_PORT, CLAMP_LED_PIN, GPIO_PIN_RESET);

  /* 2. Potansiyometre ADC1 Circular DMA başlat */
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_adc_dma_buf, ADC_DMA_BUF_LEN);

  /* 3. Açılışta E-Stop basılıysa doğrudan E-STOP durumuna geç */
  if (HAL_GPIO_ReadPin(ESTOP_BTN_GPIO_Port, ESTOP_BTN_Pin) == ESTOP_ACTIVE_STATE)
  {
    g_sys_state = STATE_ESTOP;
    HAL_GPIO_WritePin(NORMAL_GPIO_Port, NORMAL_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(FAULT_LED_GPIO_Port, FAULT_LED_Pin, GPIO_PIN_SET);
  }
  else if (IMU_Init())
  {
    IMU_CalibrateZeroPose();
    g_sys_state = STATE_NORMAL;
    HAL_GPIO_WritePin(NORMAL_GPIO_Port, NORMAL_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(FAULT_LED_GPIO_Port, FAULT_LED_Pin, GPIO_PIN_RESET);
  }
  else
  {
    g_sys_state = STATE_FAULT;
    HAL_GPIO_WritePin(NORMAL_GPIO_Port, NORMAL_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(FAULT_LED_GPIO_Port, FAULT_LED_Pin, GPIO_PIN_SET);
  }

  /* 4. 100 Hz deterministik kontrol zamanlayıcısını başlat */
  HAL_IWDG_Refresh(&hiwdg);
  HAL_TIM_Base_Start_IT(&htim2);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (s_control_tick != 0U)
    {
      s_control_tick = 0U;
      Control_Step100Hz();

      /* Watchdog yalnızca ana döngü kontrol adımını tamamladığında beslenir */
      HAL_IWDG_Refresh(&hiwdg);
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
static float ClampFloat(float val, float min_v, float max_v)
{
  if (val < min_v) { return min_v; }
  if (val > max_v) { return max_v; }
  return val;
}

static void Gimbal_StopAll(void)
{
  g_pwm_roll_us  = SERVO_ROLL_STOP_US;
  g_pwm_pitch_us = SERVO_PITCH_STOP_US;
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, SERVO_ROLL_STOP_US);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, SERVO_PITCH_STOP_US);
}

static uint16_t Gimbal_DriveAxis360(float target_deg, float *est_deg,
                                    uint16_t stop_us, uint16_t drive_offset_us,
                                    float speed_dps, float invert_dir)
{
  float err = target_deg - (*est_deg);

  /* Hedef açı toleransı içindeyse servoyu anında durdur */
  if (fabsf(err) <= SERVO_POS_TOL_DEG)
  {
    return stop_us;
  }

  float step_deg = speed_dps * LOOP_DT_SEC;
  float dir      = (err > 0.0f) ? 1.0f : -1.0f;

  if (fabsf(err) <= step_deg)
  {
    *est_deg = target_deg;
    return stop_us;
  }

  *est_deg += dir * step_deg;
  *est_deg  = ClampFloat(*est_deg, -ANGLE_LIMIT_DEG, ANGLE_LIMIT_DEG);

  float pwm_dir = dir * invert_dir;
  int32_t pulse = (int32_t)stop_us + ((pwm_dir > 0.0f) ? (int32_t)drive_offset_us
                                                       : -(int32_t)drive_offset_us);

  if (pulse < (int32_t)SERVO_MIN_US) { pulse = (int32_t)SERVO_MIN_US; }
  if (pulse > (int32_t)SERVO_MAX_US) { pulse = (int32_t)SERVO_MAX_US; }
  return (uint16_t)pulse;
}

static void Gimbal_Update360(float roll_deg, float pitch_deg)
{
  g_cmd_roll_deg  = ClampFloat(roll_deg,  -ANGLE_LIMIT_DEG, ANGLE_LIMIT_DEG);
  g_cmd_pitch_deg = ClampFloat(pitch_deg, -ANGLE_LIMIT_DEG, ANGLE_LIMIT_DEG);

  g_pwm_roll_us  = Gimbal_DriveAxis360(g_cmd_roll_deg,  &g_est_roll_deg,
                                       SERVO_ROLL_STOP_US, SERVO_DRIVE_OFFSET_US,
                                       SERVO_ROLL_SPEED_DPS, ROLL_INVERT);
  g_pwm_pitch_us = Gimbal_DriveAxis360(g_cmd_pitch_deg, &g_est_pitch_deg,
                                       SERVO_PITCH_STOP_US, SERVO_DRIVE_OFFSET_US,
                                       SERVO_PITCH_SPEED_DPS, PITCH_INVERT);

  /* Alt Servo (PD14 / CH3) = Roll, Üst Servo (PD15 / CH4) = Pitch */
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, g_pwm_roll_us);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, g_pwm_pitch_us);
}

static float ADC_ReadGain(void)
{
  uint32_t sum = 0U;
  for (uint32_t i = 0U; i < ADC_DMA_BUF_LEN; i++)
  {
    sum += s_adc_dma_buf[i];
  }
  float avg  = (float)sum / (float)ADC_DMA_BUF_LEN;
  float gain = GAIN_MIN + (avg / 4095.0f) * (GAIN_MAX - GAIN_MIN);
  return ClampFloat(gain, GAIN_MIN, GAIN_MAX);
}

static bool IMU_Init(void)
{
  uint8_t who = 0U;
  if (HAL_I2C_Mem_Read(&hi2c1, IMU_I2C_ADDR, IMU_REG_WHO_AM_I,
                       I2C_MEMADD_SIZE_8BIT, &who, 1U, IMU_I2C_TIMEOUT_MS) != HAL_OK)
  {
    return false;
  }

  g_imu_who_am_i = who;
  /* MPU-9250 (0x71), MPU-9255 (0x73), MPU-6500 (0x70) destekli */
  if ((who != 0x71U) && (who != 0x73U) && (who != 0x70U))
  {
    return false;
  }

  uint8_t pwr_cfg   = 0x01U; /* Auto-select clock, uyanık mod */
  uint8_t dlpf_cfg  = 0x03U; /* ~41 Hz DLPF (titreşim bastırma) */
  uint8_t gyro_cfg  = 0x00U; /* +-250 dps */
  uint8_t accel_cfg = 0x00U; /* +-2g */

  if (HAL_I2C_Mem_Write(&hi2c1, IMU_I2C_ADDR, IMU_REG_PWR_MGMT_1,   I2C_MEMADD_SIZE_8BIT, &pwr_cfg,   1U, IMU_I2C_TIMEOUT_MS) != HAL_OK) { return false; }
  if (HAL_I2C_Mem_Write(&hi2c1, IMU_I2C_ADDR, IMU_REG_CONFIG,       I2C_MEMADD_SIZE_8BIT, &dlpf_cfg,  1U, IMU_I2C_TIMEOUT_MS) != HAL_OK) { return false; }
  if (HAL_I2C_Mem_Write(&hi2c1, IMU_I2C_ADDR, IMU_REG_GYRO_CONFIG,  I2C_MEMADD_SIZE_8BIT, &gyro_cfg,  1U, IMU_I2C_TIMEOUT_MS) != HAL_OK) { return false; }
  if (HAL_I2C_Mem_Write(&hi2c1, IMU_I2C_ADDR, IMU_REG_ACCEL_CONFIG, I2C_MEMADD_SIZE_8BIT, &accel_cfg, 1U, IMU_I2C_TIMEOUT_MS) != HAL_OK) { return false; }

  return true;
}

static bool IMU_ReadRaw(int16_t *ax, int16_t *ay, int16_t *az,
                        int16_t *gx, int16_t *gy, int16_t *gz)
{
  uint8_t buf[14];
  if (HAL_I2C_Mem_Read(&hi2c1, IMU_I2C_ADDR, IMU_REG_ACCEL_XOUT_H,
                       I2C_MEMADD_SIZE_8BIT, buf, sizeof(buf), IMU_I2C_TIMEOUT_MS) != HAL_OK)
  {
    return false;
  }

  /* Tümü 0x00 veya 0xFF gelen bozuk/kablo kopuk veri kontrolü */
  bool all_zero = true;
  bool all_ff   = true;
  for (uint32_t i = 0U; i < sizeof(buf); i++)
  {
    if (buf[i] != 0x00U) { all_zero = false; }
    if (buf[i] != 0xFFU) { all_ff   = false; }
  }
  if (all_zero || all_ff)
  {
    return false;
  }

  *ax = (int16_t)(((uint16_t)buf[0]  << 8) | buf[1]);
  *ay = (int16_t)(((uint16_t)buf[2]  << 8) | buf[3]);
  *az = (int16_t)(((uint16_t)buf[4]  << 8) | buf[5]);
  *gx = (int16_t)(((uint16_t)buf[8]  << 8) | buf[9]);
  *gy = (int16_t)(((uint16_t)buf[10] << 8) | buf[11]);
  *gz = (int16_t)(((uint16_t)buf[12] << 8) | buf[13]);
  return true;
}

static void IMU_CalibrateZeroPose(void)
{
  const uint32_t samples = 400U;
  float sum_gx = 0.0f, sum_gy = 0.0f, sum_gz = 0.0f;
  float sum_pitch = 0.0f, sum_roll = 0.0f;
  uint32_t valid = 0U;

  /* Açılış titreşiminin dinmesi için kısa bekleme */
  HAL_Delay(150U);
  HAL_IWDG_Refresh(&hiwdg);

  for (uint32_t i = 0U; i < samples; i++)
  {
    int16_t ax_r, ay_r, az_r, gx_r, gy_r, gz_r;
    if (IMU_ReadRaw(&ax_r, &ay_r, &az_r, &gx_r, &gy_r, &gz_r))
    {
      float ax = (float)ax_r / ACCEL_SENS_2G;
      float ay = (float)ay_r / ACCEL_SENS_2G;
      float az = (float)az_r / ACCEL_SENS_2G;

      sum_gx    += (float)gx_r / GYRO_SENS_250DPS;
      sum_gy    += (float)gy_r / GYRO_SENS_250DPS;
      sum_gz    += (float)gz_r / GYRO_SENS_250DPS;
      /* 90 derece montaj yönüne uyumlu Pitch/Roll referansları */
      sum_pitch += atan2f(ay,  sqrtf(ax * ax + az * az)) * RAD_TO_DEG;
      sum_roll  += atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG;
      valid++;
    }
    HAL_IWDG_Refresh(&hiwdg);
    HAL_Delay(2U);
  }

  if (valid > 0U)
  {
    s_gyro_bias_x    = sum_gx    / (float)valid;
    s_gyro_bias_y    = sum_gy    / (float)valid;
    s_gyro_bias_z    = sum_gz    / (float)valid;
    s_pitch_zero_deg = sum_pitch / (float)valid;
    s_roll_zero_deg  = sum_roll  / (float)valid;
  }

  /* İlk bulunduğu konumu tam 0 derece olarak kilitle */
  g_roll_deg  = 0.0f;
  g_pitch_deg = 0.0f;
}

static void IMU_RecoverBus(void)
{
  HAL_I2C_DeInit(&hi2c1);
  MX_I2C1_Init();
}

static void Telemetry_Send(void)
{
  if (huart3.gState != HAL_UART_STATE_READY)
  {
    return; /* DMA meşgulse sistemi bloklamadan paketi atla */
  }

  const char *st_str = "NORMAL";
  if (g_sys_state == STATE_FAULT)        { st_str = "FAULT"; }
  else if (g_sys_state == STATE_ESTOP)   { st_str = "E-STOP"; }
  else if (g_sys_state == STATE_CLAMPED) { st_str = "CLAMP"; }

  int len = snprintf(s_uart_tx_buf, sizeof(s_uart_tx_buf),
                     "R:%.1f,P:%.1f,G:%.2f,CR:%.1f,CP:%.1f,ER:%.1f,EP:%.1f,ST:%s\r\n",
                     g_roll_deg, g_pitch_deg, g_gain,
                     g_cmd_roll_deg, g_cmd_pitch_deg,
                     g_est_roll_deg, g_est_pitch_deg, st_str);

  if ((len > 0) && ((size_t)len < sizeof(s_uart_tx_buf)))
  {
    (void)HAL_UART_Transmit_DMA(&huart3, (uint8_t *)s_uart_tx_buf, (uint16_t)len);
  }
}

static void Control_Step100Hz(void)
{
  g_gain = ADC_ReadGain();

  /* E-Stop donanım durumu kontrolü */
  if (HAL_GPIO_ReadPin(ESTOP_BTN_GPIO_Port, ESTOP_BTN_Pin) == ESTOP_ACTIVE_STATE)
  {
    g_sys_state = STATE_ESTOP;
  }
  else if ((g_sys_state == STATE_ESTOP) && (ESTOP_AUTO_RECOVER != 0U))
  {
    g_sys_state = STATE_NORMAL;
  }

  switch (g_sys_state)
  {
    case STATE_NORMAL:
    case STATE_CLAMPED:
    {
      int16_t ax_r, ay_r, az_r, gx_r, gy_r, gz_r;
      if (IMU_ReadRaw(&ax_r, &ay_r, &az_r, &gx_r, &gy_r, &gz_r))
      {
        s_imu_err_cnt = 0U;
        float ax = (float)ax_r / ACCEL_SENS_2G;
        float ay = (float)ay_r / ACCEL_SENS_2G;
        float az = (float)az_r / ACCEL_SENS_2G;

        float gx_raw = (float)gx_r / GYRO_SENS_250DPS;
        float gy_raw = (float)gy_r / GYRO_SENS_250DPS;
        float gz_raw = (float)gz_r / GYRO_SENS_250DPS;

        float gx = gx_raw - s_gyro_bias_x;
        float gy = gy_raw - s_gyro_bias_y;
        float gz = gz_raw - s_gyro_bias_z;

        /* Durağanlık tespiti (ZUPT): sensör hareketsizken bias'ı canlı takip et */
        float acc_norm = sqrtf(ax * ax + ay * ay + az * az);
        if ((fabsf(gx) < ZUPT_GYRO_THRESH_DPS) &&
            (fabsf(gy) < ZUPT_GYRO_THRESH_DPS) &&
            (fabsf(gz) < ZUPT_GYRO_THRESH_DPS) &&
            (fabsf(acc_norm - 1.0f) < ZUPT_ACCEL_TOL_G))
        {
          s_gyro_bias_x = (1.0f - ZUPT_BIAS_ALPHA) * s_gyro_bias_x + ZUPT_BIAS_ALPHA * gx_raw;
          s_gyro_bias_y = (1.0f - ZUPT_BIAS_ALPHA) * s_gyro_bias_y + ZUPT_BIAS_ALPHA * gy_raw;
          s_gyro_bias_z = (1.0f - ZUPT_BIAS_ALPHA) * s_gyro_bias_z + ZUPT_BIAS_ALPHA * gz_raw;
        }

        /* İlk açılış konumunu 0 derece kabul eden bağıl açılar (90 derece montaj uyumlu) */
        float acc_pitch = (atan2f(ay,  sqrtf(ax * ax + az * az)) * RAD_TO_DEG) - s_pitch_zero_deg;
        float acc_roll  = (atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD_TO_DEG) - s_roll_zero_deg;

        float next_pitch = COMP_FILTER_ALPHA * (g_pitch_deg + (PITCH_GYRO_SIGN * gx) * LOOP_DT_SEC)
                           + (1.0f - COMP_FILTER_ALPHA) * acc_pitch;
        float next_roll  = COMP_FILTER_ALPHA * (g_roll_deg  + (ROLL_GYRO_SIGN  * gy) * LOOP_DT_SEC)
                           + (1.0f - COMP_FILTER_ALPHA) * acc_roll;

        if (isfinite(next_pitch) && isfinite(next_roll))
        {
          g_pitch_deg = ClampFloat(next_pitch, -90.0f, 90.0f);
          g_roll_deg  = ClampFloat(next_roll,  -90.0f, 90.0f);

          float target_roll  = g_roll_deg  * g_gain;
          float target_pitch = g_pitch_deg * g_gain;
          bool  is_clamped   = (fabsf(target_roll) > ANGLE_LIMIT_DEG) ||
                               (fabsf(target_pitch) > ANGLE_LIMIT_DEG);

          Gimbal_Update360(target_roll, target_pitch);

          g_sys_state = is_clamped ? STATE_CLAMPED : STATE_NORMAL;
          HAL_GPIO_WritePin(NORMAL_GPIO_Port, NORMAL_Pin, GPIO_PIN_SET);
          HAL_GPIO_WritePin(FAULT_LED_GPIO_Port, FAULT_LED_Pin, GPIO_PIN_RESET);
          HAL_GPIO_WritePin(CLAMP_LED_PORT, CLAMP_LED_PIN,
                            is_clamped ? GPIO_PIN_SET : GPIO_PIN_RESET);
        }
        else
        {
          s_imu_err_cnt++;
        }
      }
      else
      {
        s_imu_err_cnt++;
      }

      if (s_imu_err_cnt >= IMU_MAX_CONSEC_ERRORS)
      {
        g_sys_state    = STATE_FAULT;
        s_recovery_cnt = 0U;
        Gimbal_StopAll();
        HAL_GPIO_WritePin(CLAMP_LED_PORT, CLAMP_LED_PIN, GPIO_PIN_RESET);
      }
      break;
    }

    case STATE_FAULT:
    {
      Gimbal_StopAll();
      HAL_GPIO_WritePin(NORMAL_GPIO_Port, NORMAL_Pin, GPIO_PIN_RESET);
      HAL_GPIO_WritePin(CLAMP_LED_PORT, CLAMP_LED_PIN, GPIO_PIN_RESET);

      /* Kırmızı LED 2.5 Hz yanıp söner */
      s_fault_blink++;
      if (s_fault_blink >= 20U)
      {
        s_fault_blink = 0U;
        HAL_GPIO_TogglePin(FAULT_LED_GPIO_Port, FAULT_LED_Pin);
      }

      /* Her 500 ms'de bir kilitlenen I2C hattını toparlamayı dene */
      s_recovery_cnt++;
      if (s_recovery_cnt >= IMU_RECOVERY_TICKS)
      {
        s_recovery_cnt = 0U;
        IMU_RecoverBus();
        if (IMU_Init())
        {
          s_imu_err_cnt = 0U;
          g_sys_state   = STATE_NORMAL;
        }
      }
      break;
    }

    case STATE_ESTOP:
    default:
    {
      Gimbal_StopAll();
      HAL_GPIO_WritePin(NORMAL_GPIO_Port, NORMAL_Pin, GPIO_PIN_RESET);
      HAL_GPIO_WritePin(CLAMP_LED_PORT, CLAMP_LED_PIN, GPIO_PIN_RESET);
      HAL_GPIO_WritePin(FAULT_LED_GPIO_Port, FAULT_LED_Pin, GPIO_PIN_SET);
      break;
    }
  }

  /* 20 Hz Seri Telemetri */
  s_telem_cnt++;
  if (s_telem_cnt >= TELEMETRY_DIVIDER)
  {
    s_telem_cnt = 0U;
    Telemetry_Send();
  }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM2)
  {
    s_control_tick = 1U;
  }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == ESTOP_BTN_Pin)
  {
    if (HAL_GPIO_ReadPin(ESTOP_BTN_GPIO_Port, ESTOP_BTN_Pin) == ESTOP_ACTIVE_STATE)
    {
      g_sys_state = STATE_ESTOP;
      Gimbal_StopAll();
      HAL_GPIO_WritePin(NORMAL_GPIO_Port, NORMAL_Pin, GPIO_PIN_RESET);
      HAL_GPIO_WritePin(CLAMP_LED_PORT, CLAMP_LED_PIN, GPIO_PIN_RESET);
      HAL_GPIO_WritePin(FAULT_LED_GPIO_Port, FAULT_LED_Pin, GPIO_PIN_SET);
    }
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
