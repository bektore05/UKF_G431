/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include <math.h>
#include <string.h>
#include <stdio.h>


#include "arm_math.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* --- CONFIGURATION --- */
#define UKF_L          7      // State: [q0, q1, q2, q3, bx, by, bz]
#define UKF_M          3      // Measure: [ax, ay, az]
#define UKF_SIGMA_CNT  (2 * UKF_L + 1)
#define ALPHA  0.1f
#define BETA   2.0f
#define KAPPA  0.0f
#define DT             0.01f  // 100Hz Loop Time

// SENSITIVITY TUNING (Based on your tests)
// If 90 deg physical = 180 deg visual, use ~277.0
// If 90 deg physical = 90 deg visual, use ~138.3
#define GYRO_DIVIDER   131.0f

// MPU Registers
#define REG_CONFIG      0x1A
#define REG_GYRO_CONFIG 0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_ACCEL_XOUT  0x3B
#define REG_USER_CTRL   0x6A
#define REG_PWR_MGMT_1  0x6B
#define REG_WHO_AM_I    0x75

// --- AK09911C MAGNETOMETER (I2C) ---
#define AK09911_I2C_ADDR    (0x0C << 1)  // 7-bit address 0x0C -> HAL uses 8-bit

// AK09911C registers
#define AK09911_REG_WIA1    0x00
#define AK09911_REG_WIA2    0x01
#define AK09911_REG_ST1     0x10
#define AK09911_REG_HXL     0x11  // HXL, HXH, HYL, HYH, HZL, HZH
#define AK09911_REG_ST2     0x18
#define AK09911_REG_CNTL2   0x31
#define AK09911_REG_CNTL3   0x32

// CNTL2 modes (MODE[4:0])
// 00000: Power-down
// 00010: Continuous 1  (10 Hz)
// 00100: Continuous 2  (20 Hz)
// 00110: Continuous 3  (50 Hz)
// 01000: Continuous 4  (100 Hz)
#define AK09911_MODE_POWERDOWN   0x00
#define AK09911_MODE_CONT_50HZ   0x06  // Continuous 3
#define AK09911_MODE_CONT_100HZ  0x08  // Continuous 4

// Sensitivity: -8190..8190 -> ±4912 µT => ≈0.6 µT/LSB
#define AK09911_LSB_TO_UT        (4912.0f / 8190.0f)


#define CS_PIN          GPIO_PIN_4
#define CS_PORT         GPIOA


/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
typedef struct {
    float x[UKF_L];       // State [q0, q1, q2, q3, bx, by, bz]
    float P[UKF_L*UKF_L]; // Covariance
    float Q[UKF_L*UKF_L]; // Process Noise
    float R[UKF_M*UKF_M]; // Measurement Noise
    float sigma_points[UKF_L * UKF_SIGMA_CNT];
    float Wm[UKF_SIGMA_CNT];
    float Wc[UKF_SIGMA_CNT];
} UKF_t;

UKF_t ukf;
float gyro_bias[3] = {0, 0, 0};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */
void MPU_Write(uint8_t reg, uint8_t data);
void MPU_Read(uint8_t reg, uint8_t *data, uint16_t len);
void MPU_Init(void);
void MPU_ReadRaw(float *accel, float *gyro);
void Calibrate_Gyro(void);
void UKF_Init(UKF_t *f);
void UKF_Predict(UKF_t *f, float gx, float gy, float gz);
void UKF_Update(UKF_t *f, float ax, float ay, float az);
int MatInv3(float *A, float *A_inv);
int Cholesky(float *A, float *L, int n);

uint8_t AK09911_Init(void);
uint8_t AK09911_ReadMag(float *mag);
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

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
  HAL_Delay(100);
  MPU_Init();
  if (!AK09911_Init()) {
      // Optional: indicate error (flash LED, etc.)
      // For now we just continue.
  }
      // 2. Calibrate Gyro
      for(int i=0; i<6; i++) {
          HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5); // LED Blink
          HAL_Delay(50);
      }
      Calibrate_Gyro();

      // 3. Init Filter
      UKF_Init(&ukf);

      float accel[3], gyro[3];
      float mag[3];
      char msg[64];

      // 4. Strict Loop Timing (100Hz)
      uint8_t ble_timer = 0;
      #define LOOP_MS 10
      uint32_t next_wake = HAL_GetTick() + LOOP_MS;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  while (1)
  {
	  // A. Read & De-Bias
	          MPU_ReadRaw(accel, gyro);
	          gyro[0] -= gyro_bias[0];
	          gyro[1] -= gyro_bias[1];
	          gyro[2] -= gyro_bias[2];

	          // B. Predict (Integrate Gyro)
	          UKF_Predict(&ukf, gyro[0], gyro[1], gyro[2]);

	          // C. Update (Correct with Gravity)
	          // Filter out heavy impacts to prevent flipping
	          float norm = sqrtf(accel[0]*accel[0] + accel[1]*accel[1] + accel[2]*accel[2]);
	          if(norm > 0.9f && norm < 1.1f) {
	              UKF_Update(&ukf, accel[0], accel[1], accel[2]);
	          }
	          if (AK09911_ReadMag(mag)) {
	              // For now we don’t feed this into the UKF yet.
	              // You can uncomment this to see values:
	              // int len = sprintf(msg, "M,%.1f,%.1f,%.1f\r\n",
	              //                   mag[0], mag[1], mag[2]);
	              // HAL_UART_Transmit(&huart1, (uint8_t*)msg, len, 10);
	          }

	          // D. Transmit (w, x, y, z)
	          ble_timer++;
	                  if (ble_timer >= 2) {
	                      sprintf(msg, "%.4f,%.4f,%.4f,%.4f\r\n",
	                              ukf.x[0], ukf.x[1], ukf.x[2], ukf.x[3]);
	                      HAL_UART_Transmit(&huart1, (uint8_t*)msg, strlen(msg), 10);

	                      ble_timer = 0; // Reset counter
	                  }

	          // E. Wait for Next Cycle
	          uint32_t now = HAL_GetTick();
	          if (now < next_wake) {
	              HAL_Delay(next_wake - now);
	          }
	          next_wake += LOOP_MS;

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV2;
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
  hi2c1.Init.Timing = 0x40621236;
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
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi1.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 460800;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart1, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart1, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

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
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(MPU_CS_GPIO_Port, MPU_CS_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : MPU_CS_Pin */
  GPIO_InitStruct.Pin = MPU_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(MPU_CS_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void MPU_Write(uint8_t reg, uint8_t data) {
    uint8_t tx[2] = {reg, data};
    HAL_GPIO_WritePin(CS_PORT, CS_PIN, 0);
    HAL_SPI_Transmit(&hspi1, tx, 2, 10);
    HAL_GPIO_WritePin(CS_PORT, CS_PIN, 1);
}
void MPU_Read(uint8_t reg, uint8_t *data, uint16_t len) {
    uint8_t tx = reg | 0x80;
    HAL_GPIO_WritePin(CS_PORT, CS_PIN, 0);
    HAL_SPI_Transmit(&hspi1, &tx, 1, 10);
    HAL_SPI_Receive(&hspi1, data, len, 20);
    HAL_GPIO_WritePin(CS_PORT, CS_PIN, 1);
}
void MPU_Init(void) {
    MPU_Write(REG_PWR_MGMT_1, 0x80); HAL_Delay(100); // Soft Reset
    MPU_Write(REG_PWR_MGMT_1, 0x01); // Clock Source
    MPU_Write(REG_CONFIG, 0x03);     // DLPF ~41Hz
    MPU_Write(REG_GYRO_CONFIG, 0x00);// +/- 250dps
    MPU_Write(REG_ACCEL_CONFIG, 0x00);// +/- 2g
    MPU_Write(REG_USER_CTRL, 0x10);  // SPI Mode Only
}
void MPU_ReadRaw(float *accel, float *gyro)
{
    uint8_t raw[14];

    // Read 14 bytes starting from ACCEL_XOUT_H
    MPU_Read(REG_ACCEL_XOUT, raw, 14);

    // Raw 16-bit measurements
    int16_t ax_raw = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t ay_raw = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t az_raw = (int16_t)((raw[4] << 8) | raw[5]);
    // skip temp: raw[6], raw[7]
    int16_t gx_raw = (int16_t)((raw[8]  << 8) | raw[9]);
    int16_t gy_raw = (int16_t)((raw[10] << 8) | raw[11]);
    int16_t gz_raw = (int16_t)((raw[12] << 8) | raw[13]);

    // --- AXIS MAPPING (your chosen body frame -> UKF frame) ---
    // Board Nose (-Y)  -> UKF +X (forward)
    // Board Left (-X)  -> UKF +Y (right)
    // Board Up   (+Z)  -> UKF +Z (down)

    // ACCEL: ±2 g => 16384 LSB/g (from MPU config: ACCEL_CONFIG = 0x00)
    accel[0] = -ay_raw / 16384.0f;   // X body
    accel[1] = -ax_raw / 16384.0f;   // Y body
    accel[2] =  az_raw / 16384.0f;   // Z body

    // GYRO: ±250 dps => 131 LSB/(°/s), but we use your tunable GYRO_DIVIDER
    // Result here is in rad/s
    const float scale = (1.0f / GYRO_DIVIDER) * 0.0174533f;  // (π/180)

    gyro[0] = -gy_raw * scale;   // X body
    gyro[1] = -gx_raw * scale;   // Y body
    gyro[2] =  gz_raw * scale;   // Z body
}

void Calibrate_Gyro(void) {
    float a[3], g[3];

    // IMPORTANT: reset accumulator
    gyro_bias[0] = 0.0f;
    gyro_bias[1] = 0.0f;
    gyro_bias[2] = 0.0f;

    // Board must be perfectly still here!
    for (int i = 0; i < 1000; i++) {   // more samples = better average
        MPU_ReadRaw(a, g);             // g[] is already in rad/s with your mapping
        gyro_bias[0] += g[0];
        gyro_bias[1] += g[1];
        gyro_bias[2] += g[2];
        HAL_Delay(1);                  // ~1 second total
    }

    gyro_bias[0] /= 1000.0f;
    gyro_bias[1] /= 1000.0f;
    gyro_bias[2] /= 1000.0f;
}

// --- AK09911C LOW-LEVEL I2C HELPERS ---
static HAL_StatusTypeDef AK09911_WriteReg(uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(&hi2c1,
                             AK09911_I2C_ADDR,
                             reg,
                             I2C_MEMADD_SIZE_8BIT,
                             &val,
                             1,
                             10);
}

static HAL_StatusTypeDef AK09911_ReadRegs(uint8_t reg, uint8_t *buf, uint8_t len)
{
    return HAL_I2C_Mem_Read(&hi2c1,
                            AK09911_I2C_ADDR,
                            reg,
                            I2C_MEMADD_SIZE_8BIT,
                            buf,
                            len,
                            10);
}

// --- AK09911C INIT ---
// Returns 1 on success, 0 on error
uint8_t AK09911_Init(void)
{
    uint8_t id[2];

    // 1) Soft reset
    if (AK09911_WriteReg(AK09911_REG_CNTL3, 0x01) != HAL_OK) {
        return 0;
    }
    HAL_Delay(10);

    // 2) Read ID (optional check)
    if (AK09911_ReadRegs(AK09911_REG_WIA1, id, 2) != HAL_OK) {
        return 0;
    }
    // Expected AK09911C ID: WIA1=0x48, WIA2=0x05
    // if (id[0] != 0x48 || id[1] != 0x05) {
    //     // Optional: debug print here
    // }

    // 3) Continuous measurement mode (100 Hz)
    uint8_t mode = AK09911_MODE_CONT_100HZ;
    if (AK09911_WriteReg(AK09911_REG_CNTL2, mode) != HAL_OK) {
        return 0;
    }

    HAL_Delay(10);
    return 1;
}

// --- AK09911C READ MAG ---
// mag[] in µT; returns 1 if new valid data, 0 otherwise
uint8_t AK09911_ReadMag(float *mag)
{
    uint8_t st1;
    if (AK09911_ReadRegs(AK09911_REG_ST1, &st1, 1) != HAL_OK) {
        return 0;
    }

    // Bit0: DRDY (data ready)
    if (!(st1 & 0x01)) {
        return 0; // no new data
    }

    uint8_t buf[8];
    if (AK09911_ReadRegs(AK09911_REG_HXL, buf, 8) != HAL_OK) {
        return 0;
    }

    int16_t hx = (int16_t)((buf[1] << 8) | buf[0]); // HXL, HXH
    int16_t hy = (int16_t)((buf[3] << 8) | buf[2]); // HYL, HYH
    int16_t hz = (int16_t)((buf[5] << 8) | buf[4]); // HZL, HZH
    uint8_t st2 = buf[7];                            // ST2

    // Overflow flag (HOFL bit in ST2, bit3)
    if (st2 & 0x08) {
        return 0; // overflow, invalid data
    }

    // Convert to µT
    float mx = hx * AK09911_LSB_TO_UT;
    float my = hy * AK09911_LSB_TO_UT;
    float mz = hz * AK09911_LSB_TO_UT;

    // --- Axis mapping ---
    // For now assume sensor axes align with your body frame.
    // We can flip / swap later if needed.
    mag[0] = mx;  // X body
    mag[1] = my;  // Y body
    mag[2] = mz;  // Z body

    return 1;
}


/* --- UKF MATH (Standard) --- */
int Cholesky(float *A, float *L, int n) {
    memset(L, 0, n*n*sizeof(float));
    for (int i=0; i<n; i++) {
        for (int j=0; j<=i; j++) {
            float sum = 0;
            for (int k=0; k<j; k++) sum += L[i*n+k] * L[j*n+k];
            if (i == j) {
                float val = A[i*n+i] - sum;
                if (val <= 0) return -1;
                L[i*n+j] = sqrtf(val);
            } else L[i*n+j] = (1.0f / L[j*n+j]) * (A[i*n+j] - sum);
        }
    }
    return 0;
}
void UKF_Init(UKF_t *f) {
    memset(f, 0, sizeof(UKF_t));
    f->x[0] = 1.0f;
    for(int i=0; i<UKF_L; i++) f->P[i*UKF_L+i] = 0.001f;

    // in UKF_Init
    for (int i=0; i<4; i++)  f->Q[i*UKF_L+i] = 1e-4f;
    for (int i=4; i<7; i++)  f->Q[i*UKF_L+i] = 1e-6f;
    for (int i=0; i<UKF_M; i++) f->R[i*UKF_M+i] = 0.01f;


    float lambda = ALPHA*ALPHA*(UKF_L + KAPPA) - UKF_L;
    f->Wm[0] = lambda / (UKF_L + lambda);
    f->Wc[0] = f->Wm[0] + (1 - ALPHA*ALPHA + BETA);
    for(int i=1; i<UKF_SIGMA_CNT; i++) f->Wm[i] = f->Wc[i] = 0.5f / (UKF_L + lambda);
}
void UKF_Predict(UKF_t *f, float gx, float gy, float gz) {
    float L[UKF_L*UKF_L];
    if (Cholesky(f->P, L, UKF_L) != 0) return;
    float c = sqrtf(UKF_L / (1 - f->Wm[0]));

    for(int j=0; j<UKF_L; j++) f->sigma_points[j] = f->x[j];
    for(int i=0; i<UKF_L; i++) {
        for(int j=0; j<UKF_L; j++) {
            f->sigma_points[(i+1)*UKF_L + j]       = f->x[j] + c * L[j*UKF_L+i];
            f->sigma_points[(i+1+UKF_L)*UKF_L + j] = f->x[j] - c * L[j*UKF_L+i];
        }
    }
    for(int i=0; i<UKF_SIGMA_CNT; i++) {
        float *sp = &f->sigma_points[i*UKF_L];
        float wx = gx - sp[4];
        float wy = gy - sp[5];
        float wz = gz - sp[6];
        float q0=sp[0], q1=sp[1], q2=sp[2], q3=sp[3];
        sp[0] += 0.5f * (-q1*wx - q2*wy - q3*wz) * DT;
        sp[1] += 0.5f * ( q0*wx - q3*wy + q2*wz) * DT;
        sp[2] += 0.5f * ( q3*wx + q0*wy - q1*wz) * DT;
        sp[3] += 0.5f * (-q2*wx + q1*wy + q0*wz) * DT;
        float norm = sqrtf(sp[0]*sp[0] + sp[1]*sp[1] + sp[2]*sp[2] + sp[3]*sp[3]);
        sp[0]/=norm; sp[1]/=norm; sp[2]/=norm; sp[3]/=norm;
    }
    memset(f->x, 0, UKF_L*sizeof(float));
    memset(f->P, 0, UKF_L*UKF_L*sizeof(float));
    for(int i=0; i<UKF_SIGMA_CNT; i++) {
        for(int j=0; j<UKF_L; j++) f->x[j] += f->Wm[i] * f->sigma_points[i*UKF_L+j];
    }
    for(int i=0; i<UKF_SIGMA_CNT; i++) {
        float diff[UKF_L];
        for(int j=0; j<UKF_L; j++) diff[j] = f->sigma_points[i*UKF_L+j] - f->x[j];
        for(int r=0; r<UKF_L; r++) {
            for(int c=0; c<UKF_L; c++) f->P[r*UKF_L+c] += f->Wc[i] * diff[r] * diff[c];
        }
    }
    for(int i=0; i<UKF_L*UKF_L; i++) f->P[i] += f->Q[i];
}
int MatInv3(float *A, float *A_inv) {
    float det = A[0]*(A[4]*A[8] - A[5]*A[7]) - A[1]*(A[3]*A[8] - A[5]*A[6]) + A[2]*(A[3]*A[7] - A[4]*A[6]);
    if (fabsf(det) < 1e-6) return -1;
    float invDet = 1.0f / det;
    A_inv[0] = (A[4]*A[8] - A[5]*A[7]) * invDet;
    A_inv[1] = (A[2]*A[7] - A[1]*A[8]) * invDet;
    A_inv[2] = (A[1]*A[5] - A[2]*A[4]) * invDet;
    A_inv[3] = (A[5]*A[6] - A[3]*A[8]) * invDet;
    A_inv[4] = (A[0]*A[8] - A[2]*A[6]) * invDet;
    A_inv[5] = (A[2]*A[3] - A[0]*A[5]) * invDet;
    A_inv[6] = (A[3]*A[7] - A[4]*A[6]) * invDet;
    A_inv[7] = (A[1]*A[6] - A[0]*A[7]) * invDet;
    A_inv[8] = (A[0]*A[4] - A[1]*A[3]) * invDet;
    return 0;
}
void UKF_Update(UKF_t *f, float ax, float ay, float az) {
    float z_sigma[UKF_SIGMA_CNT * UKF_M];
    float z_pred[UKF_M] = {0};
    for (int i = 0; i < UKF_SIGMA_CNT; i++) {
        float *sp = &f->sigma_points[i * UKF_L];
        float q0=sp[0], q1=sp[1], q2=sp[2], q3=sp[3];
        z_sigma[i*3 + 0] = 2.0f * (q1*q3 - q0*q2);
        z_sigma[i*3 + 1] = 2.0f * (q0*q1 + q2*q3);
        z_sigma[i*3 + 2] = q0*q0 - q1*q1 - q2*q2 + q3*q3;
        for(int k=0; k<3; k++) z_pred[k] += f->Wm[i] * z_sigma[i*3 + k];
    }
    float S[9] = {0}, Pxz[UKF_L * 3] = {0};
    for (int i = 0; i < UKF_SIGMA_CNT; i++) {
        float z_diff[3], x_diff[UKF_L];
        for(int k=0; k<3; k++) z_diff[k] = z_sigma[i*3 + k] - z_pred[k];
        for(int k=0; k<UKF_L; k++) x_diff[k] = f->sigma_points[i*UKF_L + k] - f->x[k];
        for(int r=0; r<3; r++) for(int c=0; c<3; c++) S[r*3+c] += f->Wc[i] * z_diff[r] * z_diff[c];
        for(int r=0; r<UKF_L; r++) for(int c=0; c<3; c++) Pxz[r*3+c] += f->Wc[i] * x_diff[r] * z_diff[c];
    }
    for(int i=0; i<9; i++) S[i] += f->R[i];
    float S_inv[9], K[UKF_L * 3];
    if(MatInv3(S, S_inv) != 0) return;
    for(int r=0; r<UKF_L; r++) for(int c=0; c<3; c++) {
        K[r*3+c] = 0; for(int k=0; k<3; k++) K[r*3+c] += Pxz[r*3+k] * S_inv[k*3+c];
    }
    float y[3] = {ax - z_pred[0], ay - z_pred[1], az - z_pred[2]};
    for(int r=0; r<UKF_L; r++) for(int c=0; c<3; c++) f->x[r] += K[r*3+c] * y[c];
    float norm = sqrtf(f->x[0]*f->x[0] + f->x[1]*f->x[1] + f->x[2]*f->x[2] + f->x[3]*f->x[3]);
    f->x[0]/=norm; f->x[1]/=norm; f->x[2]/=norm; f->x[3]/=norm;

    // 6) Covariance update: P = P - K * S * K^T
    float KS[UKF_L * UKF_M];
    for (int r = 0; r < UKF_L; r++) {
        for (int c = 0; c < UKF_M; c++) {
            float sum = 0.0f;
            for (int k = 0; k < UKF_M; k++) {
                sum += K[r*UKF_M + k] * S[k*UKF_M + c];
            }
            KS[r*UKF_M + c] = sum;
        }
    }

    float KSKT[UKF_L * UKF_L];
    memset(KSKT, 0, sizeof(KSKT));
    for (int r = 0; r < UKF_L; r++) {
        for (int c = 0; c < UKF_L; c++) {
            float sum = 0.0f;
            for (int k = 0; k < UKF_M; k++) {
                sum += KS[r*UKF_M + k] * K[c*UKF_M + k];
            }
            KSKT[r*UKF_L + c] = sum;
        }
    }

    for (int i = 0; i < UKF_L*UKF_L; i++) {
        f->P[i] -= KSKT[i];
    }

    // Optional: force symmetry numerically
    for (int r = 0; r < UKF_L; r++) {
        for (int c = r+1; c < UKF_L; c++) {
            float v = 0.5f*(f->P[r*UKF_L + c] + f->P[c*UKF_L + r]);
            f->P[r*UKF_L + c] = f->P[c*UKF_L + r] = v;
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
