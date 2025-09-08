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
#include "string.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
extern const uint8_t pmw3389_firmware_data[];
extern const int pmw3389_firmware_length;

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

// Registers
#define Product_ID_reg  0x00
#define Revision_ID_reg 0x01
#define Motion_reg  0x02
#define Delta_X_L_reg 0x03
#define Delta_X_H_reg 0x04
#define Delta_Y_L_reg 0x05
#define Delta_Y_H_reg 0x06
#define SQUAL_reg 0x07
#define Raw_Data_Sum_reg  0x08
#define Maximum_Raw_data_reg  0x09
#define Minimum_Raw_data_reg  0x0A
#define Shutter_Lower_reg 0x0B
#define Shutter_Upper_reg 0x0C
#define Ripple_Control_reg 0x0D
#define Resolution_L_reg 0x0E
#define Resolution_H_reg 0x0F
#define Config2_reg 0x10
#define Angle_Tune_reg  0x11
#define Frame_Capture_reg 0x12
#define SROM_Enable_reg 0x13
#define Run_Downshift_reg 0x14
#define Rest1_Rate_Lower_reg  0x15
#define Rest1_Rate_Upper_reg  0x16
#define Rest1_Downshift_reg 0x17
#define Rest2_Rate_Lower_reg  0x18
#define Rest2_Rate_Upper_reg  0x19
#define Rest2_Downshift_reg 0x1A
#define Rest3_Rate_Lower_reg  0x1B
#define Rest3_Rate_Upper_reg  0x1C
#define Observation_reg 0x24
#define Data_Out_Lower_reg  0x25
#define Data_Out_Upper_reg  0x26
#define SROM_ID_reg 0x2A
#define Min_SQ_Run_reg  0x2B
#define Raw_Data_Threshold_reg  0x2C
#define Control2_reg 0x2D
#define Config5_L_reg 0x2E
#define Config5_H_reg 0x2F
#define Power_Up_Reset_reg  0x3A
#define Shutdown_reg  0x3B
#define Inverse_Product_ID_reg  0x3F
#define LiftCutoff_Cal3_reg  0x41
#define Angle_Snap_reg  0x42
#define LiftCutoff_Cal1_reg  0x4A
#define Motion_Burst_reg  0x50
#define SROM_Load_Burst_reg 0x62
#define Lift_Config_reg 0x63
#define Raw_Data_Burst_reg  0x64
#define LiftCutoff_Cal2_reg  0x65
#define LiftCutoff_Cal_Timeout_reg 0x71
#define LiftCutoff_Cal_Min_Length_reg  0x72
#define PWM_Period_Cnt_reg 0x73
#define PWM_Width_Cnt_reg 0x74
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
#if defined ( __ICCARM__ ) /*!< IAR Compiler */
#pragma location=0x2007c000
ETH_DMADescTypeDef  DMARxDscrTab[ETH_RX_DESC_CNT]; /* Ethernet Rx DMA Descriptors */
#pragma location=0x2007c0a0
ETH_DMADescTypeDef  DMATxDscrTab[ETH_TX_DESC_CNT]; /* Ethernet Tx DMA Descriptors */

#elif defined ( __CC_ARM )  /* MDK ARM Compiler */

__attribute__((at(0x2007c000))) ETH_DMADescTypeDef  DMARxDscrTab[ETH_RX_DESC_CNT]; /* Ethernet Rx DMA Descriptors */
__attribute__((at(0x2007c0a0))) ETH_DMADescTypeDef  DMATxDscrTab[ETH_TX_DESC_CNT]; /* Ethernet Tx DMA Descriptors */

#elif defined ( __GNUC__ ) /* GNU Compiler */

ETH_DMADescTypeDef DMARxDscrTab[ETH_RX_DESC_CNT] __attribute__((section(".RxDecripSection"))); /* Ethernet Rx DMA Descriptors */
ETH_DMADescTypeDef DMATxDscrTab[ETH_TX_DESC_CNT] __attribute__((section(".TxDecripSection")));   /* Ethernet Tx DMA Descriptors */
#endif

ETH_TxPacketConfig TxConfig;

ETH_HandleTypeDef heth;

SPI_HandleTypeDef hspi1;

TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart3;

PCD_HandleTypeDef hpcd_USB_OTG_FS;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for LedBlinker */
osThreadId_t LedBlinkerHandle;
const osThreadAttr_t LedBlinker_attributes = {
  .name = "LedBlinker",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ETH_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USB_OTG_FS_PCD_Init(void);
static void MX_SPI1_Init(void);
static void MX_TIM3_Init(void);
void StartDefaultTask(void *argument);
void LedBlinkerTask(void *argument);

/* USER CODE BEGIN PFP */
void init_microsecond_timer(void);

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
  MX_ETH_Init();
  MX_USART3_UART_Init();
  MX_USB_OTG_FS_PCD_Init();
  MX_SPI1_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  init_microsecond_timer();

  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of LedBlinker */
  LedBlinkerHandle = osThreadNew(LedBlinkerTask, NULL, &LedBlinker_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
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

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 96;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  RCC_OscInitStruct.PLL.PLLR = 2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ETH Initialization Function
  * @param None
  * @retval None
  */
static void MX_ETH_Init(void)
{

  /* USER CODE BEGIN ETH_Init 0 */

  /* USER CODE END ETH_Init 0 */

   static uint8_t MACAddr[6];

  /* USER CODE BEGIN ETH_Init 1 */

  /* USER CODE END ETH_Init 1 */
  heth.Instance = ETH;
  MACAddr[0] = 0x00;
  MACAddr[1] = 0x80;
  MACAddr[2] = 0xE1;
  MACAddr[3] = 0x00;
  MACAddr[4] = 0x00;
  MACAddr[5] = 0x00;
  heth.Init.MACAddr = &MACAddr[0];
  heth.Init.MediaInterface = HAL_ETH_RMII_MODE;
  heth.Init.TxDesc = DMATxDscrTab;
  heth.Init.RxDesc = DMARxDscrTab;
  heth.Init.RxBuffLen = 1524;

  /* USER CODE BEGIN MACADDRESS */

  /* USER CODE END MACADDRESS */

  if (HAL_ETH_Init(&heth) != HAL_OK)
  {
    Error_Handler();
  }

  memset(&TxConfig, 0 , sizeof(ETH_TxPacketConfig));
  TxConfig.Attributes = ETH_TX_PACKETS_FEATURES_CSUM | ETH_TX_PACKETS_FEATURES_CRCPAD;
  TxConfig.ChecksumCtrl = ETH_CHECKSUM_IPHDR_PAYLOAD_INSERT_PHDR_CALC;
  TxConfig.CRCPadCtrl = ETH_CRC_PAD_INSERT;
  /* USER CODE BEGIN ETH_Init 2 */

  /* USER CODE END ETH_Init 2 */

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
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief USB_OTG_FS Initialization Function
  * @param None
  * @retval None
  */
static void MX_USB_OTG_FS_PCD_Init(void)
{

  /* USER CODE BEGIN USB_OTG_FS_Init 0 */

  /* USER CODE END USB_OTG_FS_Init 0 */

  /* USER CODE BEGIN USB_OTG_FS_Init 1 */

  /* USER CODE END USB_OTG_FS_Init 1 */
  hpcd_USB_OTG_FS.Instance = USB_OTG_FS;
  hpcd_USB_OTG_FS.Init.dev_endpoints = 6;
  hpcd_USB_OTG_FS.Init.speed = PCD_SPEED_FULL;
  hpcd_USB_OTG_FS.Init.dma_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd_USB_OTG_FS.Init.Sof_enable = ENABLE;
  hpcd_USB_OTG_FS.Init.low_power_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.lpm_enable = DISABLE;
  hpcd_USB_OTG_FS.Init.vbus_sensing_enable = ENABLE;
  hpcd_USB_OTG_FS.Init.use_dedicated_ep1 = DISABLE;
  if (HAL_PCD_Init(&hpcd_USB_OTG_FS) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USB_OTG_FS_Init 2 */

  /* USER CODE END USB_OTG_FS_Init 2 */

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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LD1_Pin|LD3_Pin|LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(pmw3389_cs_GPIO_Port, pmw3389_cs_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(USB_PowerSwitchOn_GPIO_Port, USB_PowerSwitchOn_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : USER_Btn_Pin */
  GPIO_InitStruct.Pin = USER_Btn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USER_Btn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LD1_Pin LD3_Pin LD2_Pin */
  GPIO_InitStruct.Pin = LD1_Pin|LD3_Pin|LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : pmw3389_cs_Pin */
  GPIO_InitStruct.Pin = pmw3389_cs_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(pmw3389_cs_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_PowerSwitchOn_Pin */
  GPIO_InitStruct.Pin = USB_PowerSwitchOn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(USB_PowerSwitchOn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : USB_OverCurrent_Pin */
  GPIO_InitStruct.Pin = USB_OverCurrent_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USB_OverCurrent_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */


void PMW_CS_LOW() {
	HAL_GPIO_WritePin(pmw3389_cs_GPIO_Port, pmw3389_cs_Pin, GPIO_PIN_RESET);
}
void PMW_CS_HIGH() {
	HAL_GPIO_WritePin(pmw3389_cs_GPIO_Port, pmw3389_cs_Pin, GPIO_PIN_SET);
}

void SerialPrintln(uint8_t msg, int len){
	HAL_UART_Transmit(&huart3, &msg, len, HAL_MAX_DELAY);
}

void init_microsecond_timer() {
    // Start the timer (don't use interrupts, just free-running counter)
    HAL_TIM_Base_Start(&htim3);
}

void delay_us(uint32_t us) {
    __HAL_TIM_SET_COUNTER(&htim3, 0);  // Reset counter to 0

    while (__HAL_TIM_GET_COUNTER(&htim3) < us) {
        // Wait until the counter reaches the desired microsecond value
        // Since timer is running at 1MHz, each tick = 1 microsecond
    }
}


uint8_t pmw_read_reg(uint8_t reg) {
    uint8_t read_addr = reg & 0x7F; // Ensure MSB is 0 for a read operation
    uint8_t dummy_byte = 0x00;
    uint8_t read_data;

    // Send the register address we want to read
    PMW_CS_LOW();
    HAL_SPI_Transmit(&hspi1, &read_addr, 1, HAL_MAX_DELAY);

    delay_us(35);
    // Transmit a dummy byte to receive the data
    HAL_SPI_TransmitReceive(&hspi1, &dummy_byte, &read_data, 1, HAL_MAX_DELAY);
    delay_us(1);
    PMW_CS_HIGH();
    delay_us(19);

    return read_data;
}

void pmw_write_reg(uint8_t reg, uint8_t data) {
	PMW_CS_LOW();
    uint8_t write_addr = reg | 0x80; // Set MSB to 1 for a write operation
    uint8_t buffer[2] = {write_addr, data};

    // transmit
    HAL_SPI_Transmit(&hspi1, buffer, 2, HAL_MAX_DELAY);
    delay_us(20);
    PMW_CS_HIGH();
    delay_us(100);
}

int16_t pmw_combine(int8_t hi, uint8_t lo) {
    return (int16_t)((uint16_t)((uint8_t)hi << 8) | lo);
}


void pmw_upload_firmware() {
    uint8_t msg[] = "Uploading Firmware to PMW3389...\r\n";
    HAL_UART_Transmit(&huart3, msg, sizeof(msg) - 1, HAL_MAX_DELAY);


    pmw_write_reg(Config2_reg, 0x00); // Disables rest mode

    // Clears motion regs
    pmw_read_reg(0x02); // Motion
	pmw_read_reg(0x03); // Delta_X_L
	pmw_read_reg(0x04); // Delta_X_H
	pmw_read_reg(0x05); // Delta_Y_L
	pmw_read_reg(0x06); // Delta_Y_H



    pmw_write_reg(SROM_Enable_reg, 0x1d); //Write 0x1d to to initialize

	delay_us(10000);

    pmw_write_reg(SROM_Enable_reg, 0x18); // Write 0x18 to begin SROM download



    // 4. Start SROM burst-mode write
    PMW_CS_LOW();
    uint8_t srom_addr = SROM_Load_Burst_reg | 0x80; // SROM_Load_Burst address with write bit
    HAL_SPI_Transmit(&hspi1, &srom_addr, 1, HAL_MAX_DELAY);
    delay_us(15); // Wait t_SROM_bburst (15us)

    // 5. Write the firmware data

    for (int i = 0; i < pmw3389_firmware_length; i++) {
        HAL_SPI_Transmit(&hspi1, (uint8_t*)&pmw3389_firmware_data[i], 1, HAL_MAX_DELAY);
        // Wait t_SROM_bburst (15us) between each byte
        delay_us(15);
    }
    PMW_CS_HIGH();


    osDelay(10);

    //osDelay(150);
    // 6. Read SROM_ID to check if the firmware loaded correctly (optional but recommended)
    uint8_t srom_id = pmw_read_reg(SROM_ID_reg);
    if (srom_id == 0x04) { // The SROM ID for the PMW3389 is 0x04
         uint8_t ok_msg[] = "Firmware Upload SUCCESS! SROM_ID: 0x04\r\n";
         HAL_UART_Transmit(&huart3, ok_msg, sizeof(ok_msg) - 1, HAL_MAX_DELAY);
    } else {
         uint8_t fail_msg[64];
         int len = snprintf((char*)fail_msg, sizeof(fail_msg), "Firmware Upload FAILED! Expected SROM_ID: 0x04, got: 0x%02X\r\n", srom_id);
         HAL_UART_Transmit(&huart3, fail_msg, len, HAL_MAX_DELAY);
    }

    pmw_write_reg(Config2_reg, 0x00); // Disables rest mode

}

void pmw_init() {

	PMW_CS_HIGH();
	osDelay(3);
	PMW_CS_LOW();


	pmw_write_reg(Shutdown_reg, 0xb6);
	osDelay(330);

	PMW_CS_LOW();
	delay_us(40);
	PMW_CS_HIGH();
	delay_us(40);


	pmw_write_reg(Power_Up_Reset_reg, 0x5A); // force reset
	osDelay(50);

	pmw_read_reg(0x02);
	pmw_read_reg(0x03);
	pmw_read_reg(0x04);
	pmw_read_reg(0x05);
	pmw_read_reg(0x06);

	//osDelay(300);

    // Check communication by reading Product ID. Should be 0x49.
    uint8_t pid = pmw_read_reg(0x00);
    uint8_t msg[50];
    int len = snprintf((char*)msg, sizeof(msg), "\nPMW3389 Product ID: 0x%02X\r\n", pid);
    HAL_UART_Transmit(&huart3, msg, len, HAL_MAX_DELAY);


    if (pid != 0x47) {
        uint8_t err_msg[] = "Communication failed. Halting.\r\n";
        HAL_UART_Transmit(&huart3, err_msg, sizeof(err_msg) - 1, HAL_MAX_DELAY);
        while(1);
    }

    pmw_upload_firmware();

    // Add other configurations here if needed, e.g., setting CPI
    // pmw_write_reg(0x0F, 0x0F); // Set 1600 CPI (0x0F = 1600/100 - 1)
}



/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */


	osDelay(1000); // wait for hardware to settle on
	pmw_init();

  /* Infinite loop */
  uint8_t msg[64];
  for(;;)
  {

	osDelay(50);

	uint8_t xl = pmw_read_reg(Delta_X_L_reg);
	uint8_t xh = pmw_read_reg(Delta_X_H_reg);
	uint8_t yl = pmw_read_reg(Delta_Y_L_reg);
	uint8_t yh = pmw_read_reg(Delta_Y_H_reg);

	int16_t dx = pmw_combine(xh, xl);
	int16_t dy = pmw_combine(yh, yl);

	int len = snprintf((char*)msg, sizeof(msg), "\rdx: %6d  dy: %6d", dx, dy);
	HAL_UART_Transmit(&huart3, msg, len, HAL_MAX_DELAY);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_LedBlinkerTask */
/**
* @brief Function implementing the LedBlinker thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_LedBlinkerTask */
void LedBlinkerTask(void *argument)
{
  /* USER CODE BEGIN LedBlinkerTask */
  /* Infinite loop */
  for(;;)
  {
    HAL_GPIO_WritePin(GPIOB, LD1_Pin, 1);
    osDelay(500);
    HAL_GPIO_WritePin(GPIOB, LD1_Pin, 0);
    osDelay(500);
  }
  /* USER CODE END LedBlinkerTask */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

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
