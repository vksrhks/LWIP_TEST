/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2022 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
  *tcp_write
  *TCP_TMR_INTERVAL
  *19340 1972
  *958 980
  *958
  *958
  *958
  *230223 Analog Version
  ******************************************************************************
  ******************************************************************************
  ******************************************************************************
  Trigger Version
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "lwip.h"
#include "app_touchgfx.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "FAD.h"
#include "stm32746g_discovery_qspi.h"
#include "tcpClient.h"
#include "mb.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define RXMASK1 0b00001111
#define RXMASK2 0b11111111

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */



/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */

//MEMP_MEM_MALLOC =================================== 1 confirm

/* USER CODE END Variables */



/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

CRC_HandleTypeDef hcrc;

DMA2D_HandleTypeDef hdma2d;

I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c3;

LTDC_HandleTypeDef hltdc;

QSPI_HandleTypeDef hqspi;

SPI_HandleTypeDef hspi2;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim10;
TIM_HandleTypeDef htim11;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart6;

SDRAM_HandleTypeDef hsdram1;

osThreadId defaultTaskHandle;
osThreadId ADCTaskHandle;
osThreadId GUITaskHandle;
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_CRC_Init(void);
static void MX_DMA2D_Init(void);
static void MX_FMC_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C3_Init(void);
static void MX_LTDC_Init(void);
static void MX_QUADSPI_Init(void);
static void MX_SPI2_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART6_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM10_Init(void);
static void MX_TIM11_Init(void);
void StartDefaultTask(void const * argument);
void StartTask02(void const * argument);
void StartTask03(void const * argument);

/* USER CODE BEGIN PFP */
extern void tcpecho_init();
void DACcommand(uint8_t ch, float Voltage);
#define REFRESH_COUNT        1835

#define SDRAM_TIMEOUT                            ((uint32_t)0xFFFF)
#define SDRAM_MODEREG_BURST_LENGTH_1             ((uint16_t)0x0000)
#define SDRAM_MODEREG_BURST_LENGTH_2             ((uint16_t)0x0001)
#define SDRAM_MODEREG_BURST_LENGTH_4             ((uint16_t)0x0002)
#define SDRAM_MODEREG_BURST_LENGTH_8             ((uint16_t)0x0004)
#define SDRAM_MODEREG_BURST_TYPE_SEQUENTIAL      ((uint16_t)0x0000)
#define SDRAM_MODEREG_BURST_TYPE_INTERLEAVED     ((uint16_t)0x0008)
#define SDRAM_MODEREG_CAS_LATENCY_2              ((uint16_t)0x0020)
#define SDRAM_MODEREG_CAS_LATENCY_3              ((uint16_t)0x0030)
#define SDRAM_MODEREG_OPERATING_MODE_STANDARD    ((uint16_t)0x0000)
#define SDRAM_MODEREG_WRITEBURST_MODE_PROGRAMMED ((uint16_t)0x0000)
#define SDRAM_MODEREG_WRITEBURST_MODE_SINGLE     ((uint16_t)0x0200)

static FMC_SDRAM_CommandTypeDef Command;


uint16_t Data_Avg(uint16_t arr[], uint16_t Len);
void FAD_Operate(uint8_t Mode);
void FAD_IP_Init(void);
void FAD_LWIP_ReInit(void);
void FAD_FLASH_Read(void);
void FAD_FLASH_SAVE(void);
void FAD_IP_SAVE(void);
void FAD_DATA_SAVE(void);
void Slop_data(void);
void app_close_conn(void);
void ModbusTaskON();
void AutoRemain(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* Definitions for defaultTask */
uint8_t spiTxBuffer[4] = {	0b00000110,0b01000000,0b00000000};
uint8_t spiRxBuffer[4];


uint16_t ADCVoltage[4];
uint16_t avgVoltage[4];
uint8_t ADCch = 1;
extern uint16_t vValue[3];

uint8_t relayFlag = 0;
uint8_t dofoFlag = 0;
extern int16_t OSREGISTER[101];
extern uint8_t curButton;
uint8_t flashData[FLASH_NBR];
uint8_t scheduleSTACK = 0;
uint32_t scheduleCnt[26] = {0};
uint8_t scheduleFlag = 0;
uint32_t scheduleTime[26] = {0};

uint16_t Bcaldata[2][50] = {{0},{0}};
uint16_t BdetectData = 0;
uint8_t numCnt = 0;
uint8_t timmerInterruptFlag = 0;
uint8_t remainDelayCnt = 0;
//1937  1977 958 983
//979, 994 trigger_step scheduleSTACK

uint8_t curKPa = 0;

uint8_t FAD_STATUS = 0;
uint8_t FAD_MODE = 0;
uint8_t CAL_STATUS = 0;

float BcutOFFvalue = 0;



int16_t calDATA[2] = {0};
uint16_t calDisplayDATA[4] = {0};


uint8_t detectionFlag[2] = {0};

uint16_t initBValue = 0;
uint16_t initPValue = 0;

//uint16_t MaxBValue = 0;
//uint16_t MaxPValue = 0;

float pSlopValue = 0;
float bSlopValue = 0;


uint8_t caliInitflag = 1;

uint16_t checkPoint =0;

uint16_t remainTime = 0;
uint16_t remainValue = 0;

uint16_t autoData[255];
uint16_t autoDataCnt =0;
uint8_t autoDataFlag = 0;
uint8_t errValue = 0;

uint8_t connectFlag = 0;
extern uint8_t TCPstack;


uint8_t trigger_step = 0;
void SoftReset(void)
{
	//while(QSPI_Buf.Qspi_Command != qspi_idle);
	#define AIRCR_VECTKEY_MASK (0x05FA0000)

	SCB->AIRCR= AIRCR_VECTKEY_MASK |0x04;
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

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* Enable I-Cache---------------------------------------------------------*/
  SCB_EnableICache();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
//  errValue = 0b10000000 | 0b00001000;
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_CRC_Init();
  MX_DMA2D_Init();
  MX_FMC_Init();
  MX_I2C1_Init();
  MX_I2C3_Init();
  MX_LTDC_Init();
  MX_QUADSPI_Init();
  MX_SPI2_Init();
  MX_USART1_UART_Init();
  MX_USART6_UART_Init();
  MX_TIM2_Init();
  MX_TIM10_Init();
  MX_TIM11_Init();
  MX_TouchGFX_Init();
  /* USER CODE BEGIN 2 */
//  calDATA[0] = &OSREGISTER[86];
//  HAL_UART_Transmit(&huart1, "HELLO FAD\n", 10, 10);
 // HAL_UART_Transmit(&huart6, "HELLO FAD\n", 10, 10);
//  calDATA[1] = &OSREGISTER[85];
  FAD_FLASH_Read();



//	HAL_StatusTypeDef spiStatus = HAL_ERROR;
//
//	spiStatus = HAL_SPI_TransmitReceive_DMA(&hspi2, spiTxBuffer, spiRxBuffer, 3);
  /* USER CODE END 2 */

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
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityAboveNormal, 0, 4096);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* definition and creation of ADCTask */
  osThreadDef(ADCTask, StartTask02, osPriorityIdle, 0, 1024);
  ADCTaskHandle = osThreadCreate(osThread(ADCTask), NULL);

  /* definition and creation of GUITask */
  osThreadDef(GUITask, StartTask03, osPriorityHigh, 0, 8192);
  GUITaskHandle = osThreadCreate(osThread(GUITask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
////////////////////////  /* add threads, ... */


  /* USER CODE END RTOS_THREADS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	//  if(HAL_GPIO_ReadPin(CS_GPIO_Port, CS_Pin) == GPIO_PIN_SET)
	  {
//		HAL_GPIO_WritePin(GPIOG, ARDUINO_D2_Pin, GPIO_PIN_RESET);
//
//		 // HAL_GPIO_TogglePin(GPIOG, ARDUINO_D2_Pin);
//		//HAL_Delay(10);
//		HAL_SPI_TransmitReceive_IT(&hspi2, spiTxBuffer, spiRxBuffer, 3);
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
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 400;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 9;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_6) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_LTDC|RCC_PERIPHCLK_USART1
                              |RCC_PERIPHCLK_USART6|RCC_PERIPHCLK_I2C1
                              |RCC_PERIPHCLK_I2C3;
  PeriphClkInitStruct.PLLSAI.PLLSAIN = 384;
  PeriphClkInitStruct.PLLSAI.PLLSAIR = 5;
  PeriphClkInitStruct.PLLSAI.PLLSAIQ = 2;
  PeriphClkInitStruct.PLLSAI.PLLSAIP = RCC_PLLSAIP_DIV8;
  PeriphClkInitStruct.PLLSAIDivQ = 1;
  PeriphClkInitStruct.PLLSAIDivR = RCC_PLLSAIDIVR_8;
  PeriphClkInitStruct.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK2;
  PeriphClkInitStruct.Usart6ClockSelection = RCC_USART6CLKSOURCE_PCLK2;
  PeriphClkInitStruct.I2c1ClockSelection = RCC_I2C1CLKSOURCE_PCLK1;
  PeriphClkInitStruct.I2c3ClockSelection = RCC_I2C3CLKSOURCE_PCLK1;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief CRC Initialization Function
  * @param None
  * @retval None
  */
static void MX_CRC_Init(void)
{

  /* USER CODE BEGIN CRC_Init 0 */

  /* USER CODE END CRC_Init 0 */

  /* USER CODE BEGIN CRC_Init 1 */

  /* USER CODE END CRC_Init 1 */
  hcrc.Instance = CRC;
  hcrc.Init.DefaultPolynomialUse = DEFAULT_POLYNOMIAL_ENABLE;
  hcrc.Init.DefaultInitValueUse = DEFAULT_INIT_VALUE_ENABLE;
  hcrc.Init.InputDataInversionMode = CRC_INPUTDATA_INVERSION_NONE;
  hcrc.Init.OutputDataInversionMode = CRC_OUTPUTDATA_INVERSION_DISABLE;
  hcrc.InputDataFormat = CRC_INPUTDATA_FORMAT_BYTES;
  if (HAL_CRC_Init(&hcrc) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CRC_Init 2 */

  /* USER CODE END CRC_Init 2 */

}

/**
  * @brief DMA2D Initialization Function
  * @param None
  * @retval None
  */
static void MX_DMA2D_Init(void)
{

  /* USER CODE BEGIN DMA2D_Init 0 */

  /* USER CODE END DMA2D_Init 0 */

  /* USER CODE BEGIN DMA2D_Init 1 */

  /* USER CODE END DMA2D_Init 1 */
  hdma2d.Instance = DMA2D;
  hdma2d.Init.Mode = DMA2D_M2M;
  hdma2d.Init.ColorMode = DMA2D_OUTPUT_ARGB8888;
  hdma2d.Init.OutputOffset = 0;
  hdma2d.LayerCfg[1].InputOffset = 0;
  hdma2d.LayerCfg[1].InputColorMode = DMA2D_INPUT_ARGB8888;
  hdma2d.LayerCfg[1].AlphaMode = DMA2D_NO_MODIF_ALPHA;
  hdma2d.LayerCfg[1].InputAlpha = 0;
  if (HAL_DMA2D_Init(&hdma2d) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_DMA2D_ConfigLayer(&hdma2d, 1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DMA2D_Init 2 */

  /* USER CODE END DMA2D_Init 2 */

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
  hi2c1.Init.Timing = 0x00C0EAFF;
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
  * @brief I2C3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C3_Init(void)
{

  /* USER CODE BEGIN I2C3_Init 0 */

  /* USER CODE END I2C3_Init 0 */

  /* USER CODE BEGIN I2C3_Init 1 */

  /* USER CODE END I2C3_Init 1 */
  hi2c3.Instance = I2C3;
  hi2c3.Init.Timing = 0x00C0EAFF;
  hi2c3.Init.OwnAddress1 = 0;
  hi2c3.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c3.Init.OwnAddress2 = 0;
  hi2c3.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c3.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c3) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c3, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }
  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c3, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C3_Init 2 */

  /* USER CODE END I2C3_Init 2 */

}

/**
  * @brief LTDC Initialization Function
  * @param None
  * @retval None
  */
static void MX_LTDC_Init(void)
{

  /* USER CODE BEGIN LTDC_Init 0 */

  /* USER CODE END LTDC_Init 0 */

  LTDC_LayerCfgTypeDef pLayerCfg = {0};

  /* USER CODE BEGIN LTDC_Init 1 */

  /* USER CODE END LTDC_Init 1 */
  hltdc.Instance = LTDC;
  hltdc.Init.HSPolarity = LTDC_HSPOLARITY_AL;
  hltdc.Init.VSPolarity = LTDC_VSPOLARITY_AL;
  hltdc.Init.DEPolarity = LTDC_DEPOLARITY_AL;
  hltdc.Init.PCPolarity = LTDC_PCPOLARITY_IPC;
  hltdc.Init.HorizontalSync = 40;
  hltdc.Init.VerticalSync = 9;
  hltdc.Init.AccumulatedHBP = 53;
  hltdc.Init.AccumulatedVBP = 11;
  hltdc.Init.AccumulatedActiveW = 533;
  hltdc.Init.AccumulatedActiveH = 283;
  hltdc.Init.TotalWidth = 565;
  hltdc.Init.TotalHeigh = 285;
  hltdc.Init.Backcolor.Blue = 0;
  hltdc.Init.Backcolor.Green = 0;
  hltdc.Init.Backcolor.Red = 0;
  if (HAL_LTDC_Init(&hltdc) != HAL_OK)
  {
    Error_Handler();
  }
  pLayerCfg.WindowX0 = 0;
  pLayerCfg.WindowX1 = 480;
  pLayerCfg.WindowY0 = 0;
  pLayerCfg.WindowY1 = 272;
  pLayerCfg.PixelFormat = LTDC_PIXEL_FORMAT_RGB565;
  pLayerCfg.Alpha = 255;
  pLayerCfg.Alpha0 = 0;
  pLayerCfg.BlendingFactor1 = LTDC_BLENDING_FACTOR1_PAxCA;
  pLayerCfg.BlendingFactor2 = LTDC_BLENDING_FACTOR2_PAxCA;
  pLayerCfg.FBStartAdress = 0xC0000000;
  pLayerCfg.ImageWidth = 480;
  pLayerCfg.ImageHeight = 272;
  pLayerCfg.Backcolor.Blue = 0;
  pLayerCfg.Backcolor.Green = 0;
  pLayerCfg.Backcolor.Red = 0;
  if (HAL_LTDC_ConfigLayer(&hltdc, &pLayerCfg, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN LTDC_Init 2 */

  /* USER CODE END LTDC_Init 2 */

}

/**
  * @brief QUADSPI Initialization Function
  * @param None
  * @retval None
  */
static void MX_QUADSPI_Init(void)
{

  /* USER CODE BEGIN QUADSPI_Init 0 */

  /* USER CODE END QUADSPI_Init 0 */

  /* USER CODE BEGIN QUADSPI_Init 1 */

  /* USER CODE END QUADSPI_Init 1 */
  /* QUADSPI parameter configuration*/
  hqspi.Instance = QUADSPI;
  hqspi.Init.ClockPrescaler = 1;
  hqspi.Init.FifoThreshold = 4;
  hqspi.Init.SampleShifting = QSPI_SAMPLE_SHIFTING_HALFCYCLE;
  hqspi.Init.FlashSize = 24;
  hqspi.Init.ChipSelectHighTime = QSPI_CS_HIGH_TIME_6_CYCLE;
  hqspi.Init.ClockMode = QSPI_CLOCK_MODE_0;
  hqspi.Init.FlashID = QSPI_FLASH_ID_1;
  hqspi.Init.DualFlash = QSPI_DUALFLASH_DISABLE;
  if (HAL_QSPI_Init(&hqspi) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN QUADSPI_Init 2 */
  BSP_QSPI_Init();

  BSP_QSPI_MemoryMappedMode();
 // HAL_NVIC_DisableIRQ(QUADSPI_IRQn);
  /* USER CODE END QUADSPI_Init 2 */

}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 7;
  hspi2.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi2.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 1000-1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 20-1;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM10 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM10_Init(void)
{

  /* USER CODE BEGIN TIM10_Init 0 */

  /* USER CODE END TIM10_Init 0 */

  /* USER CODE BEGIN TIM10_Init 1 */

  /* USER CODE END TIM10_Init 1 */
  htim10.Instance = TIM10;
  htim10.Init.Prescaler = 1000-1;
  htim10.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim10.Init.Period = 20-1;
  htim10.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim10.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim10) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM10_Init 2 */

  /* USER CODE END TIM10_Init 2 */

}

/**
  * @brief TIM11 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM11_Init(void)
{

  /* USER CODE BEGIN TIM11_Init 0 */

  /* USER CODE END TIM11_Init 0 */

  /* USER CODE BEGIN TIM11_Init 1 */

  /* USER CODE END TIM11_Init 1 */
  htim11.Instance = TIM11;
  htim11.Init.Prescaler = 10000-1;
  htim11.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim11.Init.Period = 200-1;
  htim11.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim11.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim11) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM11_Init 2 */

  /* USER CODE END TIM11_Init 2 */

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
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 115200;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  huart6.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart6.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

/* FMC initialization function */
static void MX_FMC_Init(void)
{

  /* USER CODE BEGIN FMC_Init 0 */

  /* USER CODE END FMC_Init 0 */

  FMC_SDRAM_TimingTypeDef SdramTiming = {0};

  /* USER CODE BEGIN FMC_Init 1 */

  /* USER CODE END FMC_Init 1 */

  /** Perform the SDRAM1 memory initialization sequence
  */
  hsdram1.Instance = FMC_SDRAM_DEVICE;
  /* hsdram1.Init */
  hsdram1.Init.SDBank = FMC_SDRAM_BANK1;
  hsdram1.Init.ColumnBitsNumber = FMC_SDRAM_COLUMN_BITS_NUM_8;
  hsdram1.Init.RowBitsNumber = FMC_SDRAM_ROW_BITS_NUM_12;
  hsdram1.Init.MemoryDataWidth = FMC_SDRAM_MEM_BUS_WIDTH_16;
  hsdram1.Init.InternalBankNumber = FMC_SDRAM_INTERN_BANKS_NUM_4;
  hsdram1.Init.CASLatency = FMC_SDRAM_CAS_LATENCY_3;
  hsdram1.Init.WriteProtection = FMC_SDRAM_WRITE_PROTECTION_DISABLE;
  hsdram1.Init.SDClockPeriod = FMC_SDRAM_CLOCK_PERIOD_2;
  hsdram1.Init.ReadBurst = FMC_SDRAM_RBURST_ENABLE;
  hsdram1.Init.ReadPipeDelay = FMC_SDRAM_RPIPE_DELAY_0;
  /* SdramTiming */
  SdramTiming.LoadToActiveDelay = 2;
  SdramTiming.ExitSelfRefreshDelay = 7;
  SdramTiming.SelfRefreshTime = 4;
  SdramTiming.RowCycleDelay = 7;
  SdramTiming.WriteRecoveryTime = 3;
  SdramTiming.RPDelay = 2;
  SdramTiming.RCDDelay = 2;

  if (HAL_SDRAM_Init(&hsdram1, &SdramTiming) != HAL_OK)
  {
    Error_Handler( );
  }

  /* USER CODE BEGIN FMC_Init 2 */
  __IO uint32_t tmpmrd = 0;

     /* Step 1: Configure a clock configuration enable command */
     Command.CommandMode            = FMC_SDRAM_CMD_CLK_ENABLE;
     Command.CommandTarget          =  FMC_SDRAM_CMD_TARGET_BANK1;
     Command.AutoRefreshNumber      = 1;
     Command.ModeRegisterDefinition = 0;

     /* Send the command */
     HAL_SDRAM_SendCommand(&hsdram1, &Command, SDRAM_TIMEOUT);

     /* Step 2: Insert 100 us minimum delay */
     /* Inserted delay is equal to 1 ms due to systick time base unit (ms) */
     HAL_Delay(1);

     /* Step 3: Configure a PALL (precharge all) command */
     Command.CommandMode            = FMC_SDRAM_CMD_PALL;
     Command.CommandTarget          = FMC_SDRAM_CMD_TARGET_BANK1;
     Command.AutoRefreshNumber      = 1;
     Command.ModeRegisterDefinition = 0;

     /* Send the command */
     HAL_SDRAM_SendCommand(&hsdram1, &Command, SDRAM_TIMEOUT);

     /* Step 4: Configure an Auto Refresh command */
     Command.CommandMode            = FMC_SDRAM_CMD_AUTOREFRESH_MODE;
     Command.CommandTarget          = FMC_SDRAM_CMD_TARGET_BANK1;
     Command.AutoRefreshNumber      = 8;
     Command.ModeRegisterDefinition = 0;

     /* Send the command */
     HAL_SDRAM_SendCommand(&hsdram1, &Command, SDRAM_TIMEOUT);

     /* Step 5: Program the external memory mode register */
     tmpmrd = (uint32_t)SDRAM_MODEREG_BURST_LENGTH_1 | \
              SDRAM_MODEREG_BURST_TYPE_SEQUENTIAL    | \
              SDRAM_MODEREG_CAS_LATENCY_3            | \
              SDRAM_MODEREG_OPERATING_MODE_STANDARD  | \
              SDRAM_MODEREG_WRITEBURST_MODE_SINGLE;

     Command.CommandMode            = FMC_SDRAM_CMD_LOAD_MODE;
     Command.CommandTarget          = FMC_SDRAM_CMD_TARGET_BANK1;
     Command.AutoRefreshNumber      = 1;
     Command.ModeRegisterDefinition = tmpmrd;

     /* Send the command */
     HAL_SDRAM_SendCommand(&hsdram1, &Command, SDRAM_TIMEOUT);

     /* Step 6: Set the refresh rate counter */
     /* Set the device refresh rate */
     HAL_SDRAM_ProgramRefreshRate(&hsdram1, REFRESH_COUNT);


     //Deactivate speculative/cache access to first FMC Bank to save FMC bandwidth
     FMC_Bank1->BTCR[0] = 0x000030D2;
  /* USER CODE END FMC_Init 2 */
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOJ_CLK_ENABLE();
  __HAL_RCC_GPIOI_CLK_ENABLE();
  __HAL_RCC_GPIOK_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIO_D_GPIO_Port, GPIO_D_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(OTG_FS_PowerSwitchOn_GPIO_Port, OTG_FS_PowerSwitchOn_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LCD_BL_CTRL_GPIO_Port, LCD_BL_CTRL_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LCD_DISP_GPIO_Port, LCD_DISP_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(DCMI_PWR_EN_GPIO_Port, DCMI_PWR_EN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_8, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(ARDUINO_D2_GPIO_Port, ARDUINO_D2_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOF, DOUT0_Pin|DOUT1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(EXT_RST_GPIO_Port, EXT_RST_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : OTG_HS_OverCurrent_Pin */
  GPIO_InitStruct.Pin = OTG_HS_OverCurrent_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(OTG_HS_OverCurrent_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : ULPI_D7_Pin ULPI_D6_Pin ULPI_D5_Pin ULPI_D3_Pin
                           ULPI_D2_Pin ULPI_D1_Pin ULPI_D4_Pin */
  GPIO_InitStruct.Pin = ULPI_D7_Pin|ULPI_D6_Pin|ULPI_D5_Pin|ULPI_D3_Pin
                          |ULPI_D2_Pin|ULPI_D1_Pin|ULPI_D4_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF10_OTG_HS;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : Pout1_Pin */
  GPIO_InitStruct.Pin = Pout1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(Pout1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SPDIF_RX0_Pin */
  GPIO_InitStruct.Pin = SPDIF_RX0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF8_SPDIFRX;
  HAL_GPIO_Init(SPDIF_RX0_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : SDMMC_CK_Pin SDMMC_D3_Pin SDMMC_D2_Pin PC9
                           PC8 */
  GPIO_InitStruct.Pin = SDMMC_CK_Pin|SDMMC_D3_Pin|SDMMC_D2_Pin|GPIO_PIN_9
                          |GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF12_SDMMC1;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : GPIO_D_Pin */
  GPIO_InitStruct.Pin = GPIO_D_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIO_D_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : DCMI_D6_Pin DCMI_D7_Pin */
  GPIO_InitStruct.Pin = DCMI_D6_Pin|DCMI_D7_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF13_DCMI;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : OTG_FS_VBUS_Pin */
  GPIO_InitStruct.Pin = OTG_FS_VBUS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(OTG_FS_VBUS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : OTG_FS_P_Pin OTG_FS_N_Pin OTG_FS_ID_Pin */
  GPIO_InitStruct.Pin = OTG_FS_P_Pin|OTG_FS_N_Pin|OTG_FS_ID_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF10_OTG_FS;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : SAI2_MCLKA_Pin SAI2_SCKA_Pin SAI2_FSA_Pin SAI2_SDA_Pin */
  GPIO_InitStruct.Pin = SAI2_MCLKA_Pin|SAI2_SCKA_Pin|SAI2_FSA_Pin|SAI2_SDA_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF10_SAI2;
  HAL_GPIO_Init(GPIOI, &GPIO_InitStruct);

  /*Configure GPIO pin : SAI2_SDB_Pin */
  GPIO_InitStruct.Pin = SAI2_SDB_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF10_SAI2;
  HAL_GPIO_Init(SAI2_SDB_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : OTG_FS_PowerSwitchOn_Pin */
  GPIO_InitStruct.Pin = OTG_FS_PowerSwitchOn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(OTG_FS_PowerSwitchOn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : DCMI_D5_Pin */
  GPIO_InitStruct.Pin = DCMI_D5_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF13_DCMI;
  HAL_GPIO_Init(DCMI_D5_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : ARDUINO_D7_Pin ARDUINO_D8_Pin */
  GPIO_InitStruct.Pin = ARDUINO_D7_Pin|ARDUINO_D8_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOI, &GPIO_InitStruct);

  /*Configure GPIO pin : uSD_Detect_Pin */
  GPIO_InitStruct.Pin = uSD_Detect_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(uSD_Detect_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LCD_BL_CTRL_Pin */
  GPIO_InitStruct.Pin = LCD_BL_CTRL_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LCD_BL_CTRL_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : DCMI_VSYNC_Pin */
  GPIO_InitStruct.Pin = DCMI_VSYNC_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF13_DCMI;
  HAL_GPIO_Init(DCMI_VSYNC_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : OTG_FS_OverCurrent_Pin */
  GPIO_InitStruct.Pin = OTG_FS_OverCurrent_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(OTG_FS_OverCurrent_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SDMMC_CMD_Pin */
  GPIO_InitStruct.Pin = SDMMC_CMD_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF12_SDMMC1;
  HAL_GPIO_Init(SDMMC_CMD_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : TP3_Pin NC2_Pin */
  GPIO_InitStruct.Pin = TP3_Pin|NC2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOH, &GPIO_InitStruct);

  /*Configure GPIO pin : LCD_DISP_Pin */
  GPIO_InitStruct.Pin = LCD_DISP_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LCD_DISP_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : DCMI_PWR_EN_Pin */
  GPIO_InitStruct.Pin = DCMI_PWR_EN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(DCMI_PWR_EN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : DCMI_D4_Pin DCMI_D3_Pin DCMI_D0_Pin DCMI_D2_Pin
                           DCMI_D1_Pin */
  GPIO_InitStruct.Pin = DCMI_D4_Pin|DCMI_D3_Pin|DCMI_D0_Pin|DCMI_D2_Pin
                          |DCMI_D1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF13_DCMI;
  HAL_GPIO_Init(GPIOH, &GPIO_InitStruct);

  /*Configure GPIO pin : PA8 */
  GPIO_InitStruct.Pin = GPIO_PIN_8;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : LCD_INT_Pin */
  GPIO_InitStruct.Pin = LCD_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_EVT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(LCD_INT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : ULPI_NXT_Pin */
  GPIO_InitStruct.Pin = ULPI_NXT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF10_OTG_HS;
  HAL_GPIO_Init(ULPI_NXT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : ARDUINO_D4_Pin RMII_RXER_Pin */
  GPIO_InitStruct.Pin = ARDUINO_D4_Pin|RMII_RXER_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /*Configure GPIO pin : ARDUINO_D2_Pin */
  GPIO_InitStruct.Pin = ARDUINO_D2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(ARDUINO_D2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : DOUT0_Pin DOUT1_Pin */
  GPIO_InitStruct.Pin = DOUT0_Pin|DOUT1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /*Configure GPIO pins : ARDUINO_A1_Pin ARDUINO_A2_Pin ARDUINO_A3_Pin */
  GPIO_InitStruct.Pin = ARDUINO_A1_Pin|ARDUINO_A2_Pin|ARDUINO_A3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /*Configure GPIO pins : ULPI_STP_Pin ULPI_DIR_Pin */
  GPIO_InitStruct.Pin = ULPI_STP_Pin|ULPI_DIR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF10_OTG_HS;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : EXT_RST_Pin */
  GPIO_InitStruct.Pin = EXT_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(EXT_RST_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : ARDUINO_A0_Pin */
  GPIO_InitStruct.Pin = ARDUINO_A0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(ARDUINO_A0_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : DCMI_HSYNC_Pin PA6 */
  GPIO_InitStruct.Pin = DCMI_HSYNC_Pin|GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF13_DCMI;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : ULPI_CLK_Pin ULPI_D0_Pin */
  GPIO_InitStruct.Pin = ULPI_CLK_Pin|ULPI_D0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF10_OTG_HS;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : Bout1_Pin */
  GPIO_InitStruct.Pin = Bout1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(Bout1_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI4_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI4_IRQn);

  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

}

/* USER CODE BEGIN 4 */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName)
{
  /* Run time stack overflow checking is performed if
   configCHECK_FOR_STACK_OVERFLOW is defined to 1 or 2. This hook function is
   called if a stack overflow is detected. */
}


void scheduleInit(void)
{
	scheduleSTACK = 0;
	memset(scheduleCnt,0,sizeof(scheduleCnt));

	for(uint8_t i = 0; i < 26 ; i ++)
	{
		//scheduleTime[i] = ((uint32_t)(((uint16_t)OSREGISTER[71 + (2*i+1)]<<16)) | (uint16_t)OSREGISTER[71 + (2*i)]);
		scheduleTime[i] = OSREGISTER[Schedule_Time_Addr + i];
		DACcommand(DAC_CH2, OSREGISTER[Schedule_B_Press_ADDR + scheduleSTACK]);
		DACcommand(DAC_CH1, OSREGISTER[Schedule_R_Press_ADDR + scheduleSTACK]);
	}


}
void scheduleOfferation(uint8_t step)
{
	if(OSREGISTER[Schedule_Flag_Addr] == 1 && HAL_GPIO_ReadPin(GPIOG, ARDUINO_D4_Pin) == GPIO_PIN_SET)
	{
		  if((scheduleTime[step] > scheduleCnt[step]) && scheduleSTACK < 26)
		  {
			  scheduleCnt[scheduleSTACK] ++;
		  }
		  else
		  {
			  if(scheduleSTACK < 26)
			  {
				  scheduleSTACK++;

				  if(scheduleSTACK > 25)
				  {
					  DACcommand(DAC_CH2, OSREGISTER[Schedule_B_Press_ADDR]);
					  DACcommand(DAC_CH1, OSREGISTER[Schedule_R_Press_ADDR]);
				  }
				  else
				  {
					  DACcommand(DAC_CH2, OSREGISTER[Schedule_B_Press_ADDR + scheduleSTACK ]);
					  DACcommand(DAC_CH1, OSREGISTER[Schedule_R_Press_ADDR + scheduleSTACK ]);
				  }

			  }
		  }
	}
	else
	{
		scheduleFlag = 0;
		//HAL_TIM_Base_Stop(&htim10);
		HAL_TIM_Base_Stop(&htim2);
	}
}

//uint8_t FAD_RelayCheck(void)
//{
//
//	  if(HAL_GPIO_ReadPin(GPIOG, ARDUINO_D4_Pin) == GPIO_PIN_RESET)
//	  {
//		  return 0;
//	  }
//	  else
//	  {
//		  return 1;
//	  }
//}

void Slop_data(void)
{
	 if(((uint8_t)flashData[P_MAX_DATA] + ((uint16_t)flashData[P_MAX_DATA+2]<<8)) > 2500  && ((uint8_t)flashData[P_MAX_DATA] + ((uint16_t)flashData[P_MAX_DATA+2]<<8)) < 3500  )
	 {
		 pSlopValue = ((float)((uint8_t)flashData[P_MAX_DATA] + ((uint16_t)flashData[P_MAX_DATA+2]<<8)) - initPValue) / 500;
	 }
	 else
	 {
		 pSlopValue = 4;
	 }
	 if(((uint8_t)flashData[B_MAX_DATA] + ((uint16_t)flashData[B_MAX_DATA+2]<<8)) > 2500 && ((uint8_t)flashData[B_MAX_DATA] + ((uint16_t)flashData[B_MAX_DATA+2]<<8)) < 3500)
	 {

		 bSlopValue = ((float)((uint8_t)flashData[B_MAX_DATA] + ((uint16_t)flashData[B_MAX_DATA+2]<<8)) - initBValue) / 500;
	 }
	 else
	 {
		 bSlopValue = 4;
	 }
}


void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
	if(hspi->Instance == SPI2)
	{
		static uint16_t ADCValue1, ADCValue2, ADCValue3  = 0;
		static uint8_t cnt[4] = {0},cntAnalog[4] = {0};
		static uint32_t sum[4] = {0},sumAnalog[4] = {0};
		static uint8_t calFlag = 0;


		ADCValue1 = (uint16_t)(spiRxBuffer[1] & RXMASK1) << 8;
		ADCValue2 = (spiRxBuffer[2] & RXMASK2);
		ADCValue3 = (ADCValue1)|ADCValue2;

		if(caliInitflag == 1)
		{
			cnt[ADCch] ++;
			sum[ADCch] += ((float)ADCValue3 * 5) / 4096 * 1000;


			if(cnt[ADCch] >= 100)
			{
				ADCVoltage[ADCch] = sum[ADCch]/ 100;

				sum[ADCch] = 0;
				cnt[ADCch] = 0;

				if(ADCch >= 2)
				{
					if(ADCVoltage[1] > 900 || ADCVoltage[2] > 900)
					{
						initPValue = ADCVoltage[1];
						initBValue = ADCVoltage[2];
						caliInitflag = 0;
						Slop_data();
					}
				}
			}


		}
		else if((caliInitflag == 2 && calFlag == 1) || ((caliInitflag == 2) && ADCch == ADC_CH2))
		{
			calFlag = 1;
			cntAnalog[ADCch] ++;
			sumAnalog[ADCch] += ((float)ADCValue3 * 5) / 4096 * 1000;


			if(cntAnalog[ADCch] >= 100)
			{
				ADCVoltage[ADCch] = sumAnalog[ADCch]/ 100;

				sumAnalog[ADCch] = 0;
				cntAnalog[ADCch] = 0;

				if(ADCch >= 2)
				{


					flashData[P_MAX_DATA] = (uint8_t)(ADCVoltage[1]);
					flashData[P_MAX_DATA + 2] = (uint8_t)(ADCVoltage[1] >> 8);


					flashData[B_MAX_DATA] = (uint8_t)(ADCVoltage[2]);
					flashData[B_MAX_DATA + 2] = (uint8_t)(ADCVoltage[2] >> 8);

					FAD_DATA_SAVE();

					Slop_data();
					calFlag = 0;
					caliInitflag = 0;


					sum[ADCch] = 0;
					cnt[ADCch] = 0;

				}

			}
		}
		else
		{

			cnt[ADCch] ++;
			sum[ADCch] += ((float)ADCValue3 * 5) / 4096 * 1000;


			if(cnt[ADCch] >= 10)
			{
				ADCVoltage[ADCch] = sum[ADCch]/ 10;

				sum[ADCch] = 0;
				cnt[ADCch] = 0;
			}
		}


//		if(ADCch == ADC_CH1)
//		{
//			ADCch = ADC_CH2;
//		}
//		else
		if(ADCch == ADC_CH2)
		{
			ADCch = ADC_CH3;
		}
		else if(ADCch == ADC_CH3)
		{
			ADCch = ADC_CH2;
		}
//		else if(ADCch == ADC_CH4)
//		{
//			ADCch = ADC_CH1;
//		}
//		if(ADCch == ADC_CH3)
//		{
//			ADCch = ADC_CH4;
//		}
//		else if(ADCch == ADC_CH4)
//		{
//			ADCch = ADC_CH3;
//		}

		HAL_GPIO_WritePin(GPIOG, ARDUINO_D2_Pin, GPIO_PIN_SET);
	}



}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	if(GPIO_Pin == Bout1_Pin && FAD_STATUS == 0)
	{
	    //timmerInterruptFlag = 1;
		FAD_STATUS = 1;
		HAL_TIM_Base_Start_IT(&htim10);
	}

}

void DACcommand(uint8_t ch, float Voltage)
{
	static uint8_t i2cTxBuffer[3] = {0b00010000, 0b00111111, 0b11000000};
    static uint8_t DAC_CMD = 0b10011000 ,err;
    uint16_t temp = 0;


    if(Voltage > 500)
    {
    	Voltage = 500;
    }
	switch(ch)
	{
	case DAC_CH1:
		i2cTxBuffer[0] = 0b00010000;
		temp = (uint16_t)((float)4095/500 * Voltage);
		break;
	case DAC_CH2:
		i2cTxBuffer[0] = 0b00010010;
		temp = (uint16_t)((float)4095/500 * Voltage);
		break;
	case DAC_CH3:
		i2cTxBuffer[0] = 0b00010100;
		temp = (uint16_t)((float)4095/500 * Voltage);
		break;
	}

	i2cTxBuffer[1] = (uint8_t)(temp>>4);
	i2cTxBuffer[2] = (uint8_t)(temp<<4);

	if(HAL_I2C_GetState(&hi2c1) == HAL_I2C_STATE_READY)
	{
		if(HAL_I2C_Master_Transmit(&hi2c1, DAC_CMD, i2cTxBuffer, 3, 20) != HAL_OK)
		{
			err ++;
			HAL_I2C_DeInit(&hi2c1);
			HAL_I2C_Init(&hi2c1);
		}

	}
	else
	{
		HAL_I2C_DeInit(&hi2c1);
		HAL_I2C_Init(&hi2c1);
	}

}
void register_copy(void)
{
//	 OSREGISTER[Cur_page_ADDR] = curButton;
//
//	 OSREGISTER[R_Alarm] = detectionFlag[0];
//	 OSREGISTER[B_Alram] = detectionFlag[1];
//
//	 OSREGISTER[Remant_Value] = remainValue;
//	 OSREGISTER[Dofo_ON_ADDR] = dofoFlag;
}
void command_Check(void)
{
	static uint8_t remainFlag = 0, fullFlag = 0, emptyFlag = 0, AnlogFlag = 0;

	register_copy();

	if(curButton == REMOTE)
	{
		if(OSREGISTER[Rement_Addr] == 1)
		{
			if(remainFlag == 0)
			{
				remainFlag = 1;
				OperateMode(FAD_DETECT);
			}
		}
		else
		{
			remainFlag = 0;
		}


		if(OSREGISTER[Full_CAL_Addr] == 1)
		{
			if(fullFlag == 0)
			{
				fullFlag = 1;

				CAL_STATUS = CAL_FULL;
				FADCALIBRAION();
			}
		}
		else
		{
			fullFlag = 0;
		}


		if(OSREGISTER[Empty_CAL_Addr] == 1)
		{
			if(emptyFlag == 0)
			{
				emptyFlag = 1;

				CAL_STATUS = CAL_EMPTY;
				FADCALIBRAION();

			}
		}
		else
		{
			emptyFlag = 0;
		}


		if(OSREGISTER[Analog_CAL_Addr] == 1)
		{
			if(AnlogFlag == 0)
			{
				AnlogFlag = 1;
				caliInitflag = 2;

			}
		}
		else
		{
			AnlogFlag = 0;
		}


		if(FAD_MODE != FAD_CALI && FAD_MODE != FAD_DETECT)
		{
			if(OSREGISTER[R_ON_OFF] == 1)
			{
				togglePrelay(PRESS_P, 1);
			}
			else
			{
				togglePrelay(PRESS_P, 0);
			}


			if(OSREGISTER[B_ON_OFF] == 1)
			{
				togglePrelay(PRESS_B, 1);
			}
			else
			{
				togglePrelay(PRESS_B, 0);
			}
		}

	}
	else
	{
		errValue += 0b10000000;
	}

}

void Detection_Check(void)
{
	static uint8_t checkCntB,  checkCntP = 0;
	if(HAL_GPIO_ReadPin(GPIOG, ARDUINO_D4_Pin) == GPIO_PIN_SET)
	{
		dofoFlag = 1;
		if(ADCVoltage[2] >= initBValue + (flashData[BDetection]* bSlopValue))
		{
			detectionFlag[1] = 0;
			checkCntB = 0;
		}
		else
		{
			if(checkCntB > 19)
			{
				detectionFlag[1] = 1;
			}
			else
			{
				checkCntB++;
			}
		}



		if(ADCVoltage[1] >= initPValue + (flashData[PDetection]* pSlopValue))
		{
			detectionFlag[0] = 0;
			checkCntP = 0;
		}
		else
		{
			if(checkCntB > 19)
			{
				detectionFlag[0] = 1;
			}
			else
			{
				checkCntP++;
			}
		}
	}
	else
	{
		dofoFlag = 0;

		detectionFlag[0] = 0;
		detectionFlag[1] = 0;
	}
}
void FAD_IP_SAVE(void)
{
	HAL_FLASH_Unlock();

	FLASH_Erase_Sector(FLASH_SECTOR_7, VOLTAGE_RANGE_3);

	for(uint8_t i = 0 ;  i < FLASH_NBR ; i ++)
	{
		HAL_FLASH_Program(FLASH_TYPEPROGRAM_BYTE, (FALSH_IP_ADDR  + i), flashData[IP_ADDR + i]);
	}
	HAL_FLASH_Lock();

	FAD_LWIP_ReInit();
}

void FAD_DATA_SAVE(void)
{
	HAL_FLASH_Unlock();

	FLASH_Erase_Sector(FLASH_SECTOR_7, VOLTAGE_RANGE_3);

	for(uint8_t i = 0 ;  i < FLASH_NBR ; i ++)
	{
		HAL_FLASH_Program(FLASH_TYPEPROGRAM_BYTE, (FALSH_IP_ADDR  + i), flashData[IP_ADDR + i]);
	}
	HAL_FLASH_Lock();

}
void FAD_FLASH_SAVE(void)
{

	HAL_FLASH_Unlock();
	FLASH_Erase_Sector(FLASH_SECTOR_7, VOLTAGE_RANGE_3);
	for(uint8_t i = 0 ;  i < FLASH_NBR ; i ++)
	{
		HAL_FLASH_Program(FLASH_TYPEPROGRAM_BYTE, (FALSH_IP_ADDR  + i), flashData[IP_ADDR + i]);
	}
	HAL_FLASH_Lock();
}


void FAD_FLASH_Read(void)
{
	for(uint8_t i = 0 ;  i < FLASH_NBR ; i ++)
	{
		flashData[IP_ADDR + i] = *(uint8_t *)(FALSH_IP_ADDR  + i);
	}

	if(flashData[INIT_TEMP] != 77)
	{
		flashData[INIT_TEMP] = 77;

		flashData[PDetection] = 25;
		flashData[BDetection] = 25;

		flashData[Repeat_Value] = 10;
		flashData[Pressure_Value] = 150;
		flashData[Range_Value] = 5;
		flashData[AutoCheck_Flag] = 1;

		//  MACAddr[0] = 0xF4;
		//  MACAddr[1] = 0x69;
		//  MACAddr[2] = 0xD5;
		//  MACAddr[3] = 0x40;
		//  MACAddr[4] = 0x21;
		//  MACAddr[5] = 0x01;

	    flashData[MAC_ADDR] = 0xF4;
	    flashData[MAC_ADDR + 1] = 0x69;
	    flashData[MAC_ADDR + 2] = 0xD5;
	    flashData[MAC_ADDR + 3] = 0x40;
	    flashData[MAC_ADDR + 4] = 0x31;
	    flashData[MAC_ADDR + 5] = 0x08;
		FAD_IP_Init();
		FAD_FLASH_SAVE();

	}
	calDATA[0] = (uint8_t)flashData[CAL_EMTPY_DATA] + ((uint16_t)flashData[CAL_EMTPY_DATA+2]<<8);
	calDATA[1] = (uint8_t)flashData[CAL_FULL_DATA] + ((uint16_t)flashData[CAL_FULL_DATA+2]<<8);

	if(calDATA[0] == calDATA[1])
	{
	 calDATA[0] = 1500;
	 calDATA[1] = 770;
	}

	calDisplayDATA[0] = calDATA[0]/100;
	calDisplayDATA[2] = (calDATA[0]/10)%10;

	calDisplayDATA[1] = calDATA[1]/100;
	calDisplayDATA[3] = (calDATA[1]/10)%10;
}
void FAD_PressureRun()
{
//	if(OSREGISTER[20] == 1)
//	{
//	    DACcommand(DAC_CH1,OSREGISTER[50] + OSREGISTER[22]);
//	    DACcommand(DAC_CH2,OSREGISTER[52] + OSREGISTER[22]);
//	    DACcommand(DAC_CH3,(OSREGISTER[54] - OSREGISTER[22]));
//	}
//	else
	{
	    DACcommand(DAC_CH1,OSREGISTER[R_Value_Addr]);
	    DACcommand(DAC_CH2,OSREGISTER[B_Value_Addr]);
	    DACcommand(DAC_CH3,(0 - OSREGISTER[V_Value_Addr]));
	}
}

void CALI_INIT(void)
{
	curKPa = 0;
	numCnt = 0;
}
void FADCALIBRAION(void)
{
	if(FAD_MODE == FAD_IDLE)
	{
		if(CAL_STATUS == CAL_EMPTY || CAL_STATUS == CAL_FULL)
		{
			DACcommand(DAC_CH2,flashData[Pressure_Value]);
			//DACcommand(DAC_CH2,200);
			CALI_INIT();
		    FAD_MODE = FAD_CALI;
		}
	}

}
void MODE_INIT(void)
{
	//DACcommand(DAC_CH2,0);

	OSREGISTER[B_ON_OFF] = 0;
	OSREGISTER[R_ON_OFF] = 0;
	HAL_GPIO_WritePin(GPIOF, B_REALAY_PIN|P_REALAY_PIN, GPIO_PIN_RESET);
	CALI_INIT();
	FAD_MODE = FAD_IDLE;
}
void togglePrelay(uint8_t index, uint8_t status)
{
	if(index == PRESS_P)
	{
		if(status == 0)
		{
			HAL_GPIO_WritePin(GPIOF, P_REALAY_PIN, GPIO_PIN_RESET);
		}
		else
		{
			HAL_GPIO_WritePin(GPIOF, P_REALAY_PIN, GPIO_PIN_SET);
		}
	}
	else if(index == PRESS_B)
	{
		if(status == 0)
		{
			HAL_GPIO_WritePin(GPIOF, B_REALAY_PIN, GPIO_PIN_RESET);
		}
		else
		{
			HAL_GPIO_WritePin(GPIOF, B_REALAY_PIN, GPIO_PIN_SET);
		}
	}
}
void OperateMode(uint8_t mode)
{


	FAD_MODE = mode;
}
void FAD_Operate(uint8_t Mode)
{

	static uint16_t DelayCnt = 0 , Delay2Cnt = 0;

	if(Mode == FAD_CALI)
	{

		  if(DelayCnt == 20)
		  {
			  HAL_GPIO_WritePin(GPIOF, B_REALAY_PIN, GPIO_PIN_RESET);

			  if(Delay2Cnt == 20)
			  {

				  Delay2Cnt = 0;
				  DelayCnt = 0;
			  }
			  else
			  {
				  Delay2Cnt++;
			  }
		  }
		  else
		  {
			  HAL_GPIO_WritePin(GPIOF, B_REALAY_PIN, GPIO_PIN_SET);
			  DelayCnt++;
		  }

	}

	if(Mode == FAD_DETECT)
	{
	      DACcommand(DAC_CH2,flashData[Pressure_Value]);

	      if(remainDelayCnt >= 20)
	      {
			  if(DelayCnt == 5)
			  {
				  HAL_GPIO_WritePin(GPIOF, B_REALAY_PIN, GPIO_PIN_RESET);

				  if(Delay2Cnt == 20)
				  {
					  //remainDelayCnt = 0;
					  Delay2Cnt = 0;
					  DelayCnt = 0;
				  }
				  else
				  {
					  Delay2Cnt++;
				  }
			  }
			  else
			  {
				  HAL_GPIO_WritePin(GPIOF, B_REALAY_PIN, GPIO_PIN_SET);
				  DelayCnt++;
			  }
	      }
	      else
	      {
	    	  remainDelayCnt++;
	      }


	}

	else if(Mode == FAD_LOCAL)
	{

		  for(uint8_t i = DAC_CH1; i < DAC_CH4 ; i ++)
		  {
			  DACcommand(i,vValue[i]);
		  }

	}

	else if(Mode == FAD_IDLE)//FAD_REMOTE
	{

		DACcommand(DAC_CH1,OSREGISTER[R_Value_Addr]);
		DACcommand(DAC_CH2,OSREGISTER[B_Value_Addr]);


		if(OSREGISTER[V_Value_Addr] < 0)
		{
			DACcommand(DAC_CH3,-OSREGISTER[V_Value_Addr]);
		}
		else
		{
			DACcommand(DAC_CH3,0);
		}

	}
}

uint32_t cutoff(uint16_t arr[], uint8_t num)
{
	uint16_t i, j, min, index, temp,cut;
	uint32_t sum = 0;
	float cal;

	for (i = 0; i < num; i++) {
		min = 65535;
		for (j = i; j < num; j++) {
			if (min > arr[j]) {
				min = arr[j];
				index = j;
			}
		}
		temp = arr[i];
		arr[i] = arr[index];
		arr[index] = temp;
	}


	cut = (uint16_t)(num/11) + 1;
	for(i = 0 ; i <num-(cut*2) ; i++)
	{
		sum += arr[cut+i];
	}
	cal = (float)sum/(num-(cut*2))*10;
	return cal;
}


void AutoRemain(void)
{
	uint16_t remainVar = 0;
	float teeemp[2];
	if(autoDataFlag == 1)
	{
		for(uint8_t i = 0; i < flashData[Repeat_Value] ; i ++)
		{
			 if(calDATA[0] < autoData[i])
			 {
				 autoData[i] = calDATA[0];
			 }
		}


		 if(flashData[Repeat_Value] < 3)
		 {
			 remainVar = autoData[autoDataCnt - 1];
		 }
		 else
		 {
			 remainVar = (uint16_t)((float)cutoff(autoData, flashData[Repeat_Value]));
		 }
		 if(calDATA[1] < calDATA[0])
		 {
			 teeemp[0] = calDATA[0] - calDATA[1];
			 teeemp[1] = remainVar - calDATA[1];
			 remainValue = (-100/teeemp[0])* teeemp[1]  + 100;
			 if(remainValue >= 100)
			 {
				 remainValue = 100;
			 }
		 }

		 memset(&autoData,0,sizeof(autoData));
		 autoDataFlag = 0;

	}
}
void LWIP_Check(void)
{
	static uint16_t lwipCnt= 0;
	static uint8_t flag = 0;
	static uint8_t conCnt = 0;

	if(OSREGISTER[Online_Addr] == 0)
	{
		if(flag == 0)
		{
			flag = 1;
			lwipCnt = 0;
		}
		else
		{
			lwipCnt ++;
		}
	}
	else
	{
		if(flag == 1)
		{
			flag = 0;
			lwipCnt = 0;
		}
		else
		{
			lwipCnt++;
		}
	}

	if(lwipCnt >= 20)
	{
		relayFlag = 0;
	}
	else
	{
		relayFlag = 1;
	}

	if(relayFlag == 0 && connectFlag == 1)
	{
		if(conCnt >= 9)
		{
			app_close_conn();
			conCnt = 0;
		}
		else
		{
			conCnt++;
		}
	}
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* init code for LWIP */
  MX_LWIP_Init();
  /* USER CODE BEGIN 5 */
  HAL_TIM_Base_Start_IT(&htim11);

  ModbusTaskON();

  /* Infinite loop */
  for(;;)
  {

	  if(flashData[TCP_MOD] == 0)
	  {
		  eMBPoll();
	  }
	  else
	  {
		  app_start_get_time();
	  }

	  osDelay(1);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartTask02 */
/**
* @brief Function implementing the EthTask thread.
*
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask02 */
void StartTask02(void const * argument)
{
  /* USER CODE BEGIN StartTask02 */
	uint8_t trigger_flag = 0;
  /* Infinite loop */
  for(;;)
  {

	  if(OSREGISTER[Schedule_Flag_Addr] == 1)
	  {
		  if(HAL_GPIO_ReadPin(GPIOG, ARDUINO_D4_Pin) == GPIO_PIN_RESET) // gpios
		  {
			  DACcommand(DAC_CH2, OSREGISTER[Schedule_B_Press_ADDR]);
			  DACcommand(DAC_CH1, OSREGISTER[Schedule_R_Press_ADDR]);
		  }
		  else
		  {
			  if(scheduleFlag == 0)
			  {
				  scheduleInit();
			//	  HAL_TIM_Base_Start_IT(&htim10);
				  HAL_TIM_Base_Start_IT(&htim2);
				  scheduleFlag = 1;
			  }
		  }
	  }
	  else if(OSREGISTER[Schedule_Flag_Addr] == 2)
	  {
		 if(trigger_flag == 0)
		 {
			 trigger_flag = 1;
			 DACcommand(DAC_CH2, OSREGISTER[Schedule_B_Press_ADDR]);
			 DACcommand(DAC_CH1, OSREGISTER[Schedule_R_Press_ADDR]);
			 HAL_TIM_Base_Start_IT(&htim2);
		 }
	  }
	  else
	  {
		  scheduleFlag = 0;

		  if(trigger_flag > 0)
		  {
			 trigger_step = 0;
			 trigger_flag = 0;
		  }
		  FAD_Operate(FAD_MODE);
	  }

	  Detection_Check();
	  command_Check();
	  AutoRemain();
	  if(flashData[TCP_MOD] != 0)
	  {
		  LWIP_Check();
	  }

    osDelay(100);

  }
  /* USER CODE END StartTask02 */
}

/* USER CODE BEGIN Header_StartTask03 */
/**
* @brief Function implementing the EthTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask03 */
void StartTask03(void const * argument)
{
  /* USER CODE BEGIN StartTask03 */
	 MX_TouchGFX_Process();
  /* Infinite loop */
  for(;;)
  {
    osDelay(100);
  }
  /* USER CODE END StartTask03 */
}

/* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();
  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x90000000;
  MPU_InitStruct.Size = MPU_REGION_SIZE_256MB;
  MPU_InitStruct.SubRegionDisable = 0x0;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_FULL_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_ENABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_NOT_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Number = MPU_REGION_NUMBER1;
  MPU_InitStruct.Size = MPU_REGION_SIZE_16MB;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_CACHEABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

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
	static uint16_t Bcnt;

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */
  if (htim->Instance == TIM2)
  {
	  static uint8_t trigger_edge_flag = 0;
	  if(OSREGISTER[Schedule_Flag_Addr] == 1)
	  {
		  scheduleOfferation(scheduleSTACK);
	  }

	 // if(GPIO_Pin == ARDUINO_D7_Pin && OSREGISTER[30] == 2)
	  else if(OSREGISTER[Schedule_Flag_Addr] == 2)
	  {
		  if(HAL_GPIO_ReadPin(GPIOI, ARDUINO_D7_Pin) == GPIO_PIN_SET && trigger_edge_flag == 0)
		  {
			trigger_edge_flag = 1;
	  		trigger_step ++;
	  		if(((OSREGISTER[Schedule_B_Press_ADDR + trigger_step] == 0) && (OSREGISTER[Schedule_R_Press_ADDR + trigger_step] == 0)) || trigger_step > 25)
	  		{
	  			trigger_step = 0;
	  			 DACcommand(DAC_CH2, OSREGISTER[Schedule_B_Press_ADDR + trigger_step]);
	  			 DACcommand(DAC_CH1, OSREGISTER[Schedule_R_Press_ADDR + trigger_step]);
	  		}
	  		else
	  		{
	  			 DACcommand(DAC_CH2, OSREGISTER[Schedule_B_Press_ADDR + trigger_step]);
	  			 DACcommand(DAC_CH1, OSREGISTER[Schedule_R_Press_ADDR + trigger_step]);
	  		}
		  }
		  else
		  {
			  if(HAL_GPIO_ReadPin(GPIOI, ARDUINO_D7_Pin) == GPIO_PIN_RESET)
			  {
				  trigger_edge_flag = 0;
			  }
		  }
	  }
  }


  if (htim->Instance == TIM10)
  {
	  static uint8_t checkFlag = 0;
	  static char Cdata[100] = {0};
	  static uint16_t remainTemp[255], remainCnt = 0, remainVar = 0;;
	  float teeemp[2];
	  if(FAD_STATUS == 1 && checkFlag == 0) // interrupt 2ea issue
	  {
		  if(HAL_GPIO_ReadPin(GPIOI, ARDUINO_D8_Pin) == GPIO_PIN_SET)
		  {
			 //Bcaldata[numCnt] = Bcnt;

			 remainTime = Bcnt;
			 //sprintf(Cdata,"%d.%dms\n",remainTime/10,remainTime%10);
			 //HAL_UART_Transmit(&huart1, Cdata, 7, 100);
			 if(((OSREGISTER[B_Value_Addr] >= flashData[Pressure_Value] - flashData[Range_Value]) && (OSREGISTER[B_Value_Addr] <= flashData[Pressure_Value] + flashData[Range_Value])) && (FAD_MODE == FAD_IDLE) && (autoDataFlag == 0) && (flashData[AutoCheck_Flag] > 0))
			 {
				 autoData[autoDataCnt] = remainTime;
				 autoDataCnt++;

				 if(autoDataCnt == flashData[Repeat_Value])
				 {
					 autoDataCnt = 0;
					 autoDataFlag = 1;
				 }
			 }
			// HAL_TIM_Base_Stop(&htim10);;

			 if(FAD_MODE == FAD_CALI)
			 {
				 Bcaldata[CAL_STATUS - CAL_EMPTY][numCnt] = Bcnt;
				 numCnt += 1;

				 if(numCnt >= 15)
				 {

					 calDATA[CAL_STATUS - CAL_EMPTY] = cutoff(Bcaldata[CAL_STATUS - CAL_EMPTY], 15);


					 calDisplayDATA[CAL_STATUS - CAL_EMPTY] = calDATA[CAL_STATUS - CAL_EMPTY]/100;
					 calDisplayDATA[CAL_STATUS - CAL_EMPTY + 2] = (calDATA[CAL_STATUS - CAL_EMPTY]/10)%10;

					 flashData[CAL_EMTPY_DATA + (CAL_STATUS - CAL_EMPTY)] = (uint8_t)(calDATA[CAL_STATUS - CAL_EMPTY]);
					 flashData[CAL_EMTPY_DATA + (CAL_STATUS - CAL_EMPTY) + 2] = (uint8_t)(calDATA[CAL_STATUS - CAL_EMPTY] >> 8);

					 autoDataCnt = 0;
					 FAD_DATA_SAVE();
					 MODE_INIT();
					 numCnt = 0;
				 }

			 }
			 else if(FAD_MODE == FAD_DETECT)
			 {
				 //cut까�??��?�� cut?��?���? ?��고리�? 구현?��면됨
				 if(calDATA[0] < Bcnt)
				 {
					 Bcnt = calDATA[0];
				 }
				 remainTemp[remainCnt] = Bcnt;
				 remainCnt++;
				 if(remainCnt >= flashData[Repeat_Value])
				 {
					 if(flashData[Repeat_Value] < 3)
					 {
						 remainVar = remainTemp[remainCnt - 1];
					 }
					 else
					 {
						 remainVar = (uint16_t)((float)cutoff(remainTemp, flashData[Repeat_Value]));
					 }
					 if(calDATA[1] < calDATA[0])
					 {
						 teeemp[0] = calDATA[0] - calDATA[1];
						 teeemp[1] = remainVar - calDATA[1];
						 remainValue = (-100/teeemp[0])* teeemp[1]  + 100;
						 if(remainValue >= 100)
						 {
							 remainValue = 100;
						 }
						 remainDelayCnt = 0;
						 remainCnt = 0;

						 memset(&remainTemp,0,sizeof(remainTemp));
						 autoDataCnt = 0;
						 MODE_INIT();
						 //remainValue = (float)100 / ((float)calDATA[1] - calDATA[0]) * ((float)calDATA[0] - Bcnt);
					 }
					 else
					 {
						 remainDelayCnt = 0;
						 remainCnt = 0;
						 memset(&remainTemp,0,sizeof(remainTemp));
						 autoDataCnt = 0;
						 MODE_INIT();
					 }
				 }

			 }
			  Bcnt = 0;
			  checkFlag = 1;
		  }
		  else
		  {
			  Bcnt ++;
		  }
	  }

	  if(HAL_GPIO_ReadPin(Bout1_GPIO_Port, Bout1_Pin) == GPIO_PIN_RESET)//
	  {

		  HAL_TIM_Base_Stop(&htim10);;
		  FAD_STATUS = 0;
		  checkFlag = 0;
	  }
  }


  if (htim->Instance == TIM11)
  {

	  if(HAL_GPIO_ReadPin(GPIOG, ARDUINO_D2_Pin) == GPIO_PIN_SET)
	  {
		 HAL_GPIO_WritePin(GPIOG, ARDUINO_D2_Pin, GPIO_PIN_RESET);

		if(ADCch == ADC_CH1)
		{
			spiTxBuffer[1] = 0b00000000;
			HAL_SPI_TransmitReceive_IT(&hspi2, spiTxBuffer, spiRxBuffer, 3);
		}
		else if(ADCch == ADC_CH2)
		{
			spiTxBuffer[1] = 0b01000000;
			HAL_SPI_TransmitReceive_IT(&hspi2, spiTxBuffer, spiRxBuffer, 3);
		}
		else if(ADCch == ADC_CH3)
		{
			spiTxBuffer[1] = 0b10000000;
			HAL_SPI_TransmitReceive_IT(&hspi2, spiTxBuffer, spiRxBuffer, 3);
		}
		else if(ADCch == ADC_CH4)
		{
			spiTxBuffer[1] = 0b11000000;
			HAL_SPI_TransmitReceive_IT(&hspi2, spiTxBuffer, spiRxBuffer, 3);
		}
	  }
  }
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

#ifdef  USE_FULL_ASSERT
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

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
