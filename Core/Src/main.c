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
#include "cmsis_os.h"
#include "fatfs.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#define SD_CS_GPIO_Port  GPIOD
#define SD_CS_Pin        GPIO_PIN_14
#define PRINT_UART huart2
#define USE_WRITE_MODE WRITE_MODE_ON

#define ADS_CMD_CONFIG  0x8400 // ???? 3.3V, Single SDO
#define ADS_DUMMY       0x0000
#define VREF_VOLTAGE    3.30f

#define ADC_CS_LOW()   HAL_GPIO_WritePin(ADC_CS_GPIO_Port, ADC_CS_Pin, GPIO_PIN_RESET)
#define ADC_CS_HIGH()  HAL_GPIO_WritePin(ADC_CS_GPIO_Port, ADC_CS_Pin, GPIO_PIN_SET)
#define FOOT_IS_PRESSED()   (HAL_GPIO_ReadPin(GPIOF, GPIO_PIN_13) == GPIO_PIN_RESET)  // pressed=0

#include "test_fnc.h"
#include "print_fnc.h"
#include "stdint.h"

volatile uint32_t g_lptim_hi = 0;        // ?????????
volatile uint32_t g_lptim_irq_cnt = 0;   // ISR ????
volatile uint32_t g_lptim_cb_cnt  = 0;   // HAL callback ??
static volatile uint8_t  rec_active = 0;   // SD ???? 1,???? 0
static volatile uint32_t rec_t0_ms  = 0;   // ???? tick
 
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
typedef StaticQueue_t osStaticMessageQDef_t;
/* USER CODE BEGIN PTD */
typedef struct {
  uint32_t block_id;   // 0 or 1
  uint32_t bytes;      // ?????? byte ?
} sd_block_msg_t;

typedef enum {
    REC_MSG_AUDIO = 0,
    REC_MSG_TIME  = 1,
    REC_MSG_STOP  = 2,
} rec_msg_type_t;

/* ?? 16 bytes,?? alignment/packing ?? */
typedef struct {
    uint32_t type;   // rec_msg_type_t
    uint32_t a;
    uint32_t b;
    uint32_t c;
} rec_msg_t;

/* ?? time.bin ????? */
typedef struct {
    uint32_t t_ms;        // ?????????
    uint32_t sample_idx;  // ?? g_adc_samples(???????)
    uint32_t event;       // 1=PRESS, 2=LONG_STOP(??)
} time_rec_t;

/* ??????(ISR ?? footQueue) */
typedef struct {
    uint32_t tick_ms;
    uint32_t sample_idx;
    uint8_t  level;       // 1=pressed, 0=released
} foot_evt_t;



/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
LPTIM_HandleTypeDef hlptim1;

SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi3;
DMA_HandleTypeDef hdma_spi3_rx;
DMA_HandleTypeDef hdma_spi3_tx;

TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart2;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* Definitions for sdTask02 */
osThreadId_t sdTask02Handle;
const osThreadAttr_t sdTask02_attributes = {
  .name = "sdTask02",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for FootTask */
osThreadId_t FootTaskHandle;
const osThreadAttr_t FootTask_attributes = {
  .name = "FootTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for RECLED */
osThreadId_t RECLEDHandle;
const osThreadAttr_t RECLED_attributes = {
  .name = "RECLED",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for sdQueue */
osMessageQueueId_t sdQueueHandle;
uint8_t sdQueueBuffer[ 32 * sizeof( rec_msg_t ) ];
osStaticMessageQDef_t sdQueueControlBlock;
const osMessageQueueAttr_t sdQueue_attributes = {
  .name = "sdQueue",
  .cb_mem = &sdQueueControlBlock,
  .cb_size = sizeof(sdQueueControlBlock),
  .mq_mem = &sdQueueBuffer,
  .mq_size = sizeof(sdQueueBuffer)
};
/* Definitions for footQueue */
osMessageQueueId_t footQueueHandle;
uint8_t footQueueBuffer[ 32 * sizeof( foot_evt_t ) ];
osStaticMessageQDef_t myQueue02ControlBlock;
const osMessageQueueAttr_t footQueue_attributes = {
  .name = "footQueue",
  .cb_mem = &myQueue02ControlBlock,
  .cb_size = sizeof(myQueue02ControlBlock),
  .mq_mem = &footQueueBuffer,
  .mq_size = sizeof(footQueueBuffer)
};
/* USER CODE BEGIN PV */
#define NUM_BLOCKS          16      // 16 ????,????? SD ??????
#define SAMPLES_PER_BLOCK   2048    
#define WORDS_PER_FRAME     3       // Dummy, CH1, CH2
#define FLAG_REC_START   (1U << 0)
#define LONG_PRESS_MS  2000U

typedef struct __attribute__((packed)) {
    uint16_t ch1;
    uint16_t ch2;
} ads_sample_t;

__attribute__((aligned(4))) static ads_sample_t sd_pool[NUM_BLOCKS][SAMPLES_PER_BLOCK];
static volatile uint8_t  wrBlockIdx = 0;
static volatile uint32_t wrSampleIdx = 0;

static uint16_t spiTx[WORDS_PER_FRAME] = {0x8400, 0, 0}; // ????
static uint16_t spiRx[WORDS_PER_FRAME];
static volatile uint8_t spiBusy = 0;

static volatile uint32_t g_adc_samples = 0;
static uint32_t sd_overflow_drop = 0;
static uint32_t dma_error_count = 0;

extern osMessageQueueId_t sdQueueHandle;

static volatile uint32_t g_pe11_last_ms = 0;   // debounce
static volatile uint8_t  g_start_lock   = 0;

static volatile uint32_t g_pf13_last_ms    = 0;   // debounce timestamp
static volatile uint8_t  g_pf13_last_level = 0xFF; // last stable level (0/1); 0xFF=unknown

static volatile uint8_t  g_foot_down      = 0;
static volatile uint8_t  g_foot_stop_sent = 0;
static volatile uint32_t g_foot_press_ms  = 0;
static volatile uint32_t g_foot_press_samp= 0;

static void Force_LPTIM1_Clock_To_LSE(void);
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_SPI3_Init(void);
static void MX_TIM6_Init(void);
static void MX_LPTIM1_Init(void);
void StartDefaultTask(void *argument);
void StartsdTask02(void *argument);
void StartFootTask(void *argument);
void StartRECLEDTask(void *argument);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

void ADS8353_Init_Blocking(void)
{
		
    uint16_t initTx[3] = { ADS_CMD_CONFIG, ADS_DUMMY, ADS_DUMMY };
    uint16_t initRx[3];

    // ??:??? CS ??
    ADC_CS_HIGH();

    osDelay(10);
    for (int i = 0; i < 3; i++)
    {
        ADC_CS_LOW();
        for (volatile int k = 0; k < 500; k++) __NOP();

        // *** ?????:? hspi3(ADC)***
        HAL_SPI_TransmitReceive(&hspi3,
                                (uint8_t*)initTx,
                                (uint8_t*)initRx,
                                3,
                                100);

        ADC_CS_HIGH();
        osDelay(20);
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    if (htim->Instance == TIM6) {
				if (!rec_active) return;   // <<< 新增：停止錄音後不再啟動 DMA
        if (spiBusy == 0) {
            spiBusy = 1;
            ADC_CS_LOW(); // ?? CS ?? ADC
            HAL_SPI_TransmitReceive_DMA(&hspi3, (uint8_t*)spiTx, (uint8_t*)spiRx, WORDS_PER_FRAME);
        } else {
            dma_error_count++; // ????? SPI ???
        }
    }
}

// SPI ????:????????
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi) {
    if (hspi->Instance == SPI3) {
        ADC_CS_HIGH(); // ?????? CS
        spiBusy = 0;
				if (!rec_active) return; 
        g_adc_samples++;

        // ?????
        sd_pool[wrBlockIdx][wrSampleIdx].ch1 = spiRx[1];
        sd_pool[wrBlockIdx][wrSampleIdx].ch2 = spiRx[2];
        wrSampleIdx++;

        // ???????,????
        if (wrSampleIdx >= SAMPLES_PER_BLOCK) {
            rec_msg_t m = {0};
						m.type = REC_MSG_AUDIO;
						m.a = wrBlockIdx;
						m.b = (SAMPLES_PER_BLOCK * sizeof(ads_sample_t));
						m.c = 0;

						if (osMessageQueuePut(sdQueueHandle, &m, 0, 0) != osOK) {
								sd_overflow_drop++;
						}
            wrBlockIdx = (wrBlockIdx + 1) % NUM_BLOCKS;
            wrSampleIdx = 0;
        }
    }
}

// ????:????? DMA ????? 0.00 Hz
void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi) {
    if (hspi->Instance == SPI3) {
        ADC_CS_HIGH();
        spiBusy = 0; // ??????
        dma_error_count++;
    }
}



void HAL_LPTIM_AutoReloadMatchCallback(LPTIM_HandleTypeDef *hlptim)
{
    if (hlptim->Instance == LPTIM1) {
        g_lptim_hi++;
        g_lptim_cb_cnt++;
    }
}


static inline uint64_t LSE_Ticks64(void)
{
    uint32_t hi1 = g_lptim_hi;
    uint32_t lo  = (uint32_t)hlptim1.Instance->CNT;
    uint32_t hi2 = g_lptim_hi;
    if (hi2 != hi1) { // rollover protection
        lo = (uint32_t)hlptim1.Instance->CNT;
        hi1 = hi2;
    }
    return ((uint64_t)hi1 << 16) | lo;
}

static inline uint32_t LSE_Ms32(void)
{
    return (uint32_t)((LSE_Ticks64() * 1000ull) / 32768ull);
}


static void lse_delay_ms(uint32_t ms)
{
    // LSE=32768Hz,Prescaler=1
    uint32_t ticks = (32768UL * ms) / 1000UL;
    uint16_t start = (uint16_t)LPTIM1->CNT;

    while ((uint16_t)((uint16_t)LPTIM1->CNT - start) < (uint16_t)ticks) {
        // busy wait, ?????
    }
}

static inline uint32_t lse_ticks_to_ms(uint64_t ticks)
{
    return (uint32_t)((ticks * 1000ULL + 16384ULL) / 32768ULL);  // round
}

static inline uint64_t lse_ms_to_ticks_ceil(uint32_t ms)
{
    // ceil(ms * 32768 / 1000)
    return (ms * 32768ULL + 999ULL) / 1000ULL;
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

  /* USER CODE BEGIN SysInit */
	Force_LPTIM1_Clock_To_LSE();
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_SPI1_Init();
  MX_USART2_UART_Init();
  MX_FATFS_Init();
  MX_SPI3_Init();
  MX_TIM6_Init();
  MX_LPTIM1_Init();
  /* USER CODE BEGIN 2 */
	
	__HAL_RCC_LPTIM1_FORCE_RESET(); 
	__HAL_RCC_LPTIM1_RELEASE_RESET(); 
	__HAL_RCC_LPTIM1_CLK_ENABLE(); 
	HAL_StatusTypeDef st = HAL_LPTIM_Counter_Start_IT(&hlptim1, 0xFFFF);
	HAL_NVIC_SetPriority(LPTIM1_IRQn, 6, 0);
	HAL_NVIC_EnableIRQ(LPTIM1_IRQn);


	print_init_block("Start");
	print_init_block("Sd_card");
	test_sd();
	print_divider();


	/*
			 
	c0 = (uint16_t)LPTIM1->CNT;
	lse_delay_ms(1000);
	c1 = (uint16_t)LPTIM1->CNT;
	printf("[LPTIM] +1000ms dticks=%u\r\n", (uint16_t)(c1 - c0)); // ?? ~32768 (?? 2???)
	*/

	

	
 
	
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

  /* Create the queue(s) */
  /* creation of sdQueue */
  sdQueueHandle = osMessageQueueNew (32, sizeof(rec_msg_t), &sdQueue_attributes);

  /* creation of footQueue */
  footQueueHandle = osMessageQueueNew (32, sizeof(foot_evt_t), &footQueue_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of sdTask02 */
  sdTask02Handle = osThreadNew(StartsdTask02, NULL, &sdTask02_attributes);

  /* creation of FootTask */
  FootTaskHandle = osThreadNew(StartFootTask, NULL, &FootTask_attributes);

  /* creation of RECLED */
  RECLEDHandle = osThreadNew(StartRECLEDTask, NULL, &RECLED_attributes);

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

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_LSE
                              |RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.LSEState = RCC_LSE_ON;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 40;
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
  HAL_RCCEx_EnableLSCO(RCC_LSCOSOURCE_LSI);
}

/**
  * @brief LPTIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_LPTIM1_Init(void)
{

  /* USER CODE BEGIN LPTIM1_Init 0 */


  /* USER CODE END LPTIM1_Init 0 */

  /* USER CODE BEGIN LPTIM1_Init 1 */

  /* USER CODE END LPTIM1_Init 1 */
  hlptim1.Instance = LPTIM1;
  hlptim1.Init.Clock.Source = LPTIM_CLOCKSOURCE_APBCLOCK_LPOSC;
  hlptim1.Init.Clock.Prescaler = LPTIM_PRESCALER_DIV1;
  hlptim1.Init.Trigger.Source = LPTIM_TRIGSOURCE_SOFTWARE;
  hlptim1.Init.OutputPolarity = LPTIM_OUTPUTPOLARITY_HIGH;
  hlptim1.Init.UpdateMode = LPTIM_UPDATE_IMMEDIATE;
  hlptim1.Init.CounterSource = LPTIM_COUNTERSOURCE_INTERNAL;
  hlptim1.Init.Input1Source = LPTIM_INPUT1SOURCE_GPIO;
  hlptim1.Init.Input2Source = LPTIM_INPUT2SOURCE_GPIO;
  if (HAL_LPTIM_Init(&hlptim1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN LPTIM1_Init 2 */
	
  /* USER CODE END LPTIM1_Init 2 */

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
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  hspi1.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief SPI3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI3_Init(void)
{

  /* USER CODE BEGIN SPI3_Init 0 */

  /* USER CODE END SPI3_Init 0 */

  /* USER CODE BEGIN SPI3_Init 1 */

  /* USER CODE END SPI3_Init 1 */
  /* SPI3 parameter configuration*/
  hspi3.Instance = SPI3;
  hspi3.Init.Mode = SPI_MODE_MASTER;
  hspi3.Init.Direction = SPI_DIRECTION_2LINES;
  hspi3.Init.DataSize = SPI_DATASIZE_16BIT;
  hspi3.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi3.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi3.Init.NSS = SPI_NSS_SOFT;
  hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
  hspi3.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi3.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi3.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi3.Init.CRCPolynomial = 7;
  hspi3.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi3.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI3_Init 2 */

  /* USER CODE END SPI3_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 79;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 124;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Channel1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Channel1_IRQn);
  /* DMA2_Channel2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Channel2_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA2_Channel2_IRQn);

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(ADC_CS_GPIO_Port, ADC_CS_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(REC_LED_GPIO_Port, REC_LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SD_card_cs_GPIO_Port, SD_card_cs_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : PA2 */
  GPIO_InitStruct.Pin = GPIO_PIN_2;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : ADC_CS_Pin */
  GPIO_InitStruct.Pin = ADC_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(ADC_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PF13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOF, &GPIO_InitStruct);

  /*Configure GPIO pin : REC_LED_Pin */
  GPIO_InitStruct.Pin = REC_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(REC_LED_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : REC_START_BTN_Pin */
  GPIO_InitStruct.Pin = REC_START_BTN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(REC_START_BTN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SD_card_cs_Pin */
  GPIO_InitStruct.Pin = SD_card_cs_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(SD_card_cs_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SD_CARD_detect_Pin */
  GPIO_InitStruct.Pin = SD_CARD_detect_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(SD_CARD_detect_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
	HAL_LPTIM_Counter_Start_IT(&hlptim1, 0xFFFF);
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

static inline uint8_t SD_Inserted(void)
{
		return (HAL_GPIO_ReadPin(SD_CARD_detect_GPIO_Port, SD_CARD_detect_Pin) == GPIO_PIN_RESET) ? 1U : 0U;
}

static inline uint32_t ms_to_ticks(uint32_t ms)
{
    uint32_t f = osKernelGetTickFreq();          // ticks per second
    return (ms * f + 999U) / 1000U;              // ceil
}

#define FOOT_DEBOUNCE_MS  30   // ?? 50,????????? 100~200

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == GPIO_PIN_13) {

				uint32_t now = LSE_Ms32();

				// debounce (LSE timebase)
				if ((uint32_t)(now - g_pf13_last_ms) < FOOT_DEBOUNCE_MS) {
						return;
				}
				g_pf13_last_ms = now;

				// Active-Low: raw=0 => pressed=1
				uint8_t level = (HAL_GPIO_ReadPin(GPIOF, GPIO_PIN_13) == GPIO_PIN_RESET) ? 1U : 0U;

				// only push when stable state changes
				if (level == g_pf13_last_level) {
						return;
				}
				g_pf13_last_level = level;

				foot_evt_t e;
				e.tick_ms    = now;            // ★一律用 LSE_Ms32 的 ms
				e.sample_idx = g_adc_samples;
				e.level      = level;

				(void)osMessageQueuePut(footQueueHandle, &e, 0, 0);
				return;
		}
		
		// ===== PE11: Start Recording Button (Active-Low) =====
    if (GPIO_Pin == GPIO_PIN_11) {

        // 1) 若 SD 不在，直接忽略（不鎖 start，避免之後插卡才突然開始）
        if (!SD_Inserted()) {
            return;
        }

        // 2) 錄音中：完全無動作
        if (rec_active) {
            return;
        }

        // 3) Start 已被鎖住（例如已按過一次，正在 mount/open 或 session 還沒結束）
        if (g_start_lock) {
            return;
        }

        // 4) debounce：50ms（你可改 30~100ms）
        uint32_t now = LSE_Ms32();
        if ((now - g_pe11_last_ms) < 50U) {
            return;
        }
        g_pe11_last_ms = now;

        // 5) 再確認一次確實是「按下」（Active-Low）
        if (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_11) != GPIO_PIN_RESET) {
            return;
        }

        // 6) 接受這次 Start：先鎖住，避免彈跳/重複按
        g_start_lock = 1;

        // 7) 通知 SD Task 開始一個 session
        (void)osThreadFlagsSet(sdTask02Handle, FLAG_REC_START);
        return;
    }
}


static void Force_LPTIM1_Clock_To_LSE(void)
{
    RCC_PeriphCLKInitTypeDef pclk = {0};
    pclk.PeriphClockSelection = RCC_PERIPHCLK_LPTIM1;
    pclk.Lptim1ClockSelection = RCC_LPTIM1CLKSOURCE_LSE;

    if (HAL_RCCEx_PeriphCLKConfig(&pclk) != HAL_OK) {
        printf("[RCC] LPTIM1 clock select LSE FAILED\r\n");
    } else {
        printf("[RCC] LPTIM1 clock select LSE OK\r\n");
    }
}

#ifndef FLAG_REC_START
#define FLAG_REC_START   (1U << 0)
#endif

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */




uint8_t raw = 0;
	


/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */

	foot_evt_t e;
	// ??? ADC
	ADC_CS_HIGH();
	ADS8353_Init_Blocking();
	
	// ?????

	
	uint32_t last_c = 0;
  /* Infinite loop */
  for(;;)
  {

    osDelay(1000);

		
		static uint32_t last_hi = 0, last_irq = 0, last_cb = 0;
		static uint32_t last_ms = 0;
		static uint32_t last_cnt = 0;


		
//		uint32_t current_c = g_adc_samples;
//		printf("Fs: %lu Hz | Drop: %u | DMA_Err: %u | Q: %u\r\n", 
//						current_c - last_c, sd_overflow_drop, dma_error_count, 
//						osMessageQueueGetCount(sdQueueHandle));
//		last_c = current_c;
		
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_StartsdTask02 */
/**
* @brief Function implementing the sdTask02 thread.
* @param argument: Not used
* @retval None
*/

FIL recFile;
FIL timeFile;
/* USER CODE END Header_StartsdTask02 */
void StartsdTask02(void *argument)
{
  /* USER CODE BEGIN StartsdTask02 */
	
	FRESULT fr = FR_OK;
  UINT bw = 0;

  rec_msg_t msg;

  FILINFO fno;
  char dir[32];
  char path_rec[64];
  char path_time[64];

  // 讓每次 session 都重新計數
  uint32_t sync_cnt = 0;
  uint32_t time_cnt = 0;

  // 可選：是否在 recdata.bin 開頭寫入 "DATA" 4 bytes
  // 注意：寫入後你的 raw 資料會整體位移 4 bytes（PC 端解析要跳過 4 bytes）
  const uint8_t write_data_header = 0;  // 0=不寫；1=寫 "DATA"
	


	for (;;) {
			// ------------------------------------------------------------
      // A) 等 SD 插入
      // ------------------------------------------------------------
      while (!SD_Inserted()) {
          rec_active = 0;
          osDelay(200);
      }

      // ------------------------------------------------------------
      // B) 等「開始錄音按鈕」(PE11 EXTI -> osThreadFlagsSet)
      // ------------------------------------------------------------
      // 多次按鈕只取一次；如果你希望按鈕連按都能觸發下一次 session，這樣即可。
      (void)osThreadFlagsWait(FLAG_REC_START, osFlagsWaitAny, osWaitForever);

      // 若按下後 SD 被拔走，回到等待
      if (!SD_Inserted()) {
          g_start_lock = 0;   // 解鎖，允許下一次 start
					continue;
      }

      // ------------------------------------------------------------
      // C) 開始一個新 session 前：清空 sdQueue 可能殘留的舊訊息
      // ------------------------------------------------------------
      while (osMessageQueueGet(sdQueueHandle, &msg, NULL, 0) == osOK) {
          // discard
      }

      // ------------------------------------------------------------
      // D) mount + 建目錄 + 開檔
      // ------------------------------------------------------------
      fr = f_mount(&USERFatFS, (TCHAR const*)USERPath, 1);
      printf("[SD] f_mount fr=%d\r\n", fr);
      if (fr != FR_OK) {
          printf("[SD] mount failed\r\n");
          // 等待下一次按鈕（或 SD 重插
					g_start_lock = 0;
          continue;
      }

      // 找第一個不存在的 RECxxx 目錄並建立
      uint32_t idx;
      for (idx = 1; idx <= 999; idx++) {
          snprintf(dir, sizeof(dir), "%s/REC%03lu", USERPath, (unsigned long)idx);
          fr = f_stat(dir, &fno);
          if (fr == FR_NO_FILE) {
              fr = f_mkdir(dir);
              printf("[SD] mkdir %s fr=%d\r\n", dir, fr);
              break;
          }
      }
      if (idx > 999 || fr != FR_OK) {
          printf("[SD] cannot create REC dir\r\n");
          (void)f_mount(NULL, (TCHAR const*)USERPath, 1);
					g_start_lock = 0;
          continue;
      }

      snprintf(path_rec,  sizeof(path_rec),  "%s/recdata.bin", dir);
      snprintf(path_time, sizeof(path_time), "%s/time.bin",    dir);

      fr = f_open(&recFile,  path_rec,  FA_CREATE_ALWAYS | FA_WRITE);
      FRESULT fr_time = f_open(&timeFile, path_time, FA_CREATE_ALWAYS | FA_WRITE);
      printf("[SD] f_open rec=%d time=%d\r\n", fr, fr_time);

      if (fr != FR_OK || fr_time != FR_OK) {
          if (fr == FR_OK)      (void)f_close(&recFile);
          if (fr_time == FR_OK) (void)f_close(&timeFile);
          (void)f_mount(NULL, (TCHAR const*)USERPath, 1);
					g_start_lock = 0;
          continue;
      }

      if (write_data_header) {
          fr = f_write(&recFile, "DATA", 4, &bw);
          printf("[SD] write header fr=%d bw=%u\r\n", fr, (unsigned)bw);
          if (fr != FR_OK) {
              (void)f_close(&recFile);
              (void)f_close(&timeFile);
              (void)f_mount(NULL, (TCHAR const*)USERPath, 1);
							g_start_lock = 0;
              continue;
          }
      }

      // ------------------------------------------------------------
      // E) 一切 OK：啟動錄音（rec_active=1），DefaultTask 會看到後啟動 TIM6
      // ------------------------------------------------------------
      rec_t0_ms  = LSE_Ms32();
      rec_active = 1;
      sync_cnt = 0;
      time_cnt = 0;

      printf("[SD] recording start, t0=%lu\r\n", (unsigned long)rec_t0_ms);
			// ===== 每次 session 都重新啟動取樣（避免只有第一輪有資料）=====
			wrBlockIdx    = 0;
			wrSampleIdx   = 0;
			g_adc_samples = 0;     // 若你想每個檔案 sample_idx 從 0 開始；若要全程累積就刪掉這行
			spiBusy       = 0;

			// 保守：先停再啟動，避免前一輪殘留狀態
			HAL_TIM_Base_Stop_IT(&htim6);
			HAL_TIM_Base_Start_IT(&htim6);

			printf("[SD] TIM6 started\r\n");
      // ------------------------------------------------------------
      // F) session loop：收 sdQueue 寫檔，直到 STOP
      // ------------------------------------------------------------
      while (rec_active && SD_Inserted())
      {
          if (osMessageQueueGet(sdQueueHandle, &msg, NULL, osWaitForever) != osOK) {
              continue;
          }

          if (msg.type == REC_MSG_AUDIO) {
              // msg.a=block_id, msg.b=bytes
              fr = f_write(&recFile, (uint8_t*)sd_pool[msg.a], msg.b, &bw);
              if (fr != FR_OK) {
                  printf("[SD] write audio fail fr=%d\r\n", fr);
                  // 強制停錄（避免 producer 一直塞）
                  rec_active = 0;
									break;
              } else {
                  if (++sync_cnt >= 4) {   // 約每 4 blocks sync 一次（你原本的策略）
                      (void)f_sync(&recFile);
                      sync_cnt = 0;
                  }
              }
          }
          else if (msg.type == REC_MSG_TIME) {
              time_rec_t t;
              t.t_ms       = msg.a;
              t.sample_idx = msg.b;
              t.event      = msg.c;

              fr = f_write(&timeFile, &t, sizeof(t), &bw);
              if (fr != FR_OK) {
                  printf("[SD] write time fail fr=%d\r\n", fr);
                  rec_active = 0;
									break;
              } else {
                  if (++time_cnt >= 8) {
                      (void)f_sync(&timeFile);
                      time_cnt = 0;
                  }
              }
          }
          else if (msg.type == REC_MSG_STOP) {
							
              // 1) 停 TIM6，阻止新的 DMA 啟動
              HAL_TIM_Base_Stop_IT(&htim6);

              // 2) 等 DMA 收尾（避免 spiBusy 卡住時死等）
              uint32_t t0 = LSE_Ms32();
              while (spiBusy && (LSE_Ms32() - t0) < 200) {
                  osDelay(1);
              }

              // 3) drain queue（把已進 queue 的最後資料寫完）
              uint32_t empty_t0 = LSE_Ms32();
              for (;;) {
                  int drained = 0;

                  while (osMessageQueueGet(sdQueueHandle, &msg, NULL, 0) == osOK) {
                      drained = 1;

                      if (msg.type == REC_MSG_AUDIO) {
                          (void)f_write(&recFile, (uint8_t*)sd_pool[msg.a], msg.b, &bw);
                      } else if (msg.type == REC_MSG_TIME) {
                          time_rec_t t;
                          t.t_ms = msg.a; t.sample_idx = msg.b; t.event = msg.c;
                          (void)f_write(&timeFile, &t, sizeof(t), &bw);
                      }
                  }

                  if (!drained) {
                      if ((LSE_Ms32() - empty_t0) >= 50) break;
                      osDelay(1);
                  } else {
                      empty_t0 = LSE_Ms32();
                  }
              }

              // 4) sync + close
              FRESULT fr1 = f_sync(&recFile);
              FRESULT fr2 = f_sync(&timeFile);
              FRESULT fr3 = f_close(&recFile);
              FRESULT fr4 = f_close(&timeFile);
              printf("[SD] STOP sync rec=%d time=%d close rec=%d time=%d\r\n", fr1, fr2, fr3, fr4);
							g_start_lock = 0;
              rec_active = 0;
              break;
          }
      }

      // ------------------------------------------------------------
      // G) session 結束：確保檔案關閉、卸載 SD
      // ------------------------------------------------------------
      if (rec_active == 0) {
          // 已在 STOP 分支 close；這裡只保守處理可能的異常狀態
      } else {
          // 例如 SD 被拔走或 write fail 導致 rec_active=0 前跳出
          (void)HAL_TIM_Base_Stop_IT(&htim6);
          (void)f_sync(&recFile);
          (void)f_sync(&timeFile);
          (void)f_close(&recFile);
          (void)f_close(&timeFile);
          rec_active = 0;
      }

      (void)f_mount(NULL, (TCHAR const*)USERPath, 1);
      g_start_lock = 0;   // ★無論正常STOP或異常結束，都解鎖
      printf("[SD] session end, unmounted\r\n");
  }
  /* USER CODE END StartsdTask02 */
}

/* USER CODE BEGIN Header_StartFootTask */
/**
* @brief Function implementing the FootTask thread.
* @param argument: Not used
* @retval None
*/



/* USER CODE END Header_StartFootTask */
void StartFootTask(void *argument)
{
  /* USER CODE BEGIN StartFootTask */
		foot_evt_t e;
    uint8_t pressed = 0;
		
  /* Infinite loop */
    for (;;)
    {
				
				
        // 5ms 週期輪詢長按（時間基準是 LSE）
        // 同時也能收 footQueue 事件；用 timeout 讓輪詢有機會跑
        if (osMessageQueueGet(footQueueHandle, &e, NULL, 5) == osOK)
        {
						printf("[FOOT] %s t=%lu ms samp=%lu raw=%u\r\n",
										 (e.level ? "PRESS" : "RELEASE"),
										 (unsigned long)e.tick_ms,
										 (unsigned long)e.sample_idx,
										 (unsigned)HAL_GPIO_ReadPin(GPIOF, GPIO_PIN_13));
            if (e.level == 1U) {
                // PRESS edge
                if (!pressed) {
                    pressed = 1U;
										
                    g_foot_down       = 1U;
                    g_foot_stop_sent  = 0U;
                    g_foot_press_ms   = e.tick_ms;
                    g_foot_press_samp = e.sample_idx;

                    // (可選) 記錄 PRESS event
                    if (rec_active) {
                        rec_msg_t m = {0};
                        m.type = REC_MSG_TIME;
                        m.a    = (g_foot_press_ms - rec_t0_ms);
                        m.b    = g_foot_press_samp;
                        m.c    = 1; // PRESS
                        (void)osMessageQueuePut(sdQueueHandle, &m, 0, 0);
                    }
                }
            } else {
                // RELEASE edge
                pressed = 0U;
                g_foot_down = 0U;
            }
        }

        // ===== 長按判定：完全用 LSE_Ms32 =====
        if (pressed && rec_active && !g_foot_stop_sent)
        {
            // 再確認腳真的仍按住（Active-Low）
            if (HAL_GPIO_ReadPin(GPIOF, GPIO_PIN_13) == GPIO_PIN_RESET)
            {
                uint32_t now = LSE_Ms32();
                uint32_t dt  = (uint32_t)(now - g_foot_press_ms);

                if (dt >= LONG_PRESS_MS)
                {
                    g_foot_stop_sent = 1U;

                    printf("[FOOT] LONG_PRESS -> STOP now=%lu press=%lu dt=%lu samp=%lu raw=0\r\n",
                           (unsigned long)now,
                           (unsigned long)g_foot_press_ms,
                           (unsigned long)dt,
                           (unsigned long)g_foot_press_samp);

                    // 可選：寫 TIME event
                    rec_msg_t m2 = {0};
                    m2.type = REC_MSG_TIME;
                    m2.a    = (now - rec_t0_ms);
                    m2.b    = g_adc_samples;
                    m2.c    = 2; // LONG_STOP
                    (void)osMessageQueuePut(sdQueueHandle, &m2, 0, 0);

                    // 送 STOP
                    rec_msg_t s = {0};
                    s.type = REC_MSG_STOP;
                    (void)osMessageQueuePut(sdQueueHandle, &s, 0, 0);
                }
            }
            else {
                // 若其實已放開（避免狀態卡住）
                pressed = 0U;
                g_foot_down = 0U;
            }
        }
    }
  /* USER CODE END StartFootTask */
}

/* USER CODE BEGIN Header_StartRECLEDTask */
/**
* @brief Function implementing the RECLED thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartRECLEDTask */
void StartRECLEDTask(void *argument)
{
  /* USER CODE BEGIN StartRECLEDTask */
	HAL_GPIO_WritePin(REC_LED_GPIO_Port, REC_LED_Pin, GPIO_PIN_RESET);
  /* Infinite loop */
  for(;;)
  {
    if (rec_active)
		{
				// 錄音中：閃爍（500ms 週期；你可改 100~1000ms）
				HAL_GPIO_TogglePin(REC_LED_GPIO_Port, REC_LED_Pin);
				osDelay(250); // 半周期
		}
		else
		{
				// 非錄音：確保熄滅
				HAL_GPIO_WritePin(REC_LED_GPIO_Port, REC_LED_Pin, GPIO_PIN_RESET);
				osDelay(50);
		}
  }
  /* USER CODE END StartRECLEDTask */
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
		printf("Error\r\n");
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
