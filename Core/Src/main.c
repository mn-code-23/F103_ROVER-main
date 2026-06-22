/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           :
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app_config.h"
#include "app_output.h"
#include "gps_rtcm.h"
#include "imu_parser.h"
#include "lcd_menu.h"
#include "Max31855.h"
#include "rs232_meteo.h"
#include "t9602.h"
#include "vector21.h"
#include "weather_station_modbus.h"
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "uart_cmd_rx.h"
#include "esp32_comm.h"
#include "app_secure_output.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
  uint8_t *buf;
  uint16_t size;
  volatile uint16_t head;
  volatile uint16_t tail;
  volatile uint32_t overflow;
} AppRxRing_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi2;

UART_HandleTypeDef huart4;
UART_HandleTypeDef huart5;
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart1_rx;

/* USER CODE BEGIN PV */

/* U8G2 display handle */
u8g2_t u8g2;

/* Current page index */
uint8_t current_page = 0;
uint32_t last_page_switch = 0;
#define PAGE_AUTO_MS 3000U

/* ── Données de démonstration réalistes ── */
GpsData_t gps_data = {0};
#if 0
GpsData_t gps_data_demo = {
    .fix      = 4,
    .sats     = 14,
    .mgrs     = "31U DQ 48517 11318",
    .lat_e7   = 367525000,     /* 36.7525°N */
    .lon_e7   =  30420000,     /*  3.0420°E */
    .alt_cm   = 12700,         /* 127 m     */
    .hdop_x10 = 8              /* HDOP 0.8  */
};
#endif

MeteoData_t meteo_data = {0};
#if 0
MeteoData_t meteo_data_demo = {
    .temp_air_x10  = 225,      /* +22.5°C       */
    .temp_pdr_x10  = 180,      /* +18.0°C poudre*/
    .wind_spd_x10  = 125,      /* 12.5 km/h     */
    .wind_dir      = 270,      /* Ouest         */
    .pressure_hpa  = 1013,
    .humidity      = 45
};
#endif

InsData_t ins_data = {0};
#if 0
InsData_t ins_data_demo = {
    .azm_x10 = 452,            /* 45.2°  */
    .elv_x10 = 128,            /* +12.8° */
    .git_x10 = -23,            /* -2.3°  */
    .cap_x10 = 450,            /* 45.0°  */
    .valid   = true
};
#endif

VectorData_t v21_data = {0};
#if 0
VectorData_t v21_data_demo = {
    .range_m  = 1250,
    .azm_x10  = 3120,          /* 312.0° */
    .elv_x10  = 52,            /* +5.2°  */
    .mgrs_tgt = "31U DQ 49200 12100",
    .valid    = true
};
#endif

TirData_t tir_data = {0};
#if 0
TirData_t tir_data_demo = {
    .nb_tirs    = 5,
    .charge     = 3,
    .hausse_mil = 120,
    .derive_mil = -5,
    .mgrs_tgt   = "31U DQ 49200 12100"
};
#endif

SysData_t sys_data = {0};
#if 0
SysData_t sys_data_demo = {
    .rtcm_ok       = true,
    .rtcm_kbps_x10 = 12,       /* 1.2 kB/s */
    .radio_ok      = true,
    .bat_mv        = 12400,    /* 12.4V    */
    .uptime_s      = 10212     /* 02:50:12 */
};
#endif

static GpsRtcmParser_t gps_parser;
static ImuParser_t imu_parser;
static Max31855Data_t max31855_data = {0};
static T9602Data_t t9602_data = {0};
static WeatherStationData weather_station_data = {0};
static WeatherStatus weather_station_status = WEATHER_STATUS_NOT_INITIALIZED;
static Vector21Parser_t vector21_parser;
static Rs232MeteoParser_t rs232_meteo_parser;

static uint8_t gps_rx_buf[4096U];
static uint8_t imu_rx_buf[1024U];
static AppRxRing_t gps_rx_ring = {gps_rx_buf, sizeof(gps_rx_buf), 0U, 0U, 0U};
static AppRxRing_t imu_rx_ring = {imu_rx_buf, sizeof(imu_rx_buf), 0U, 0U, 0U};
static uint8_t gps_irq_byte = 0U;
static uint8_t imu_irq_byte = 0U;
static uint8_t imu_dma_rx_buf[1024U];
static uint16_t imu_dma_last_pos = 0U;

static uint32_t last_lcd_update = 0U;
static uint32_t last_sensor_update = 0U;
static uint32_t last_output_update = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_SPI1_Init(void);
static void MX_UART5_Init(void);
static void MX_SPI2_Init(void);
static void MX_UART4_Init(void);
/* USER CODE BEGIN PFP */
static void App_InitModules(void);
static void App_TaskPollInputs(void);
static void App_TaskReadSensors(void);
static void App_UpdateDisplayData(void);
static void App_SendOutputs(void);
static void App_StartFastRx(void);
static void App_RingPush(AppRxRing_t *ring, uint8_t byte);
static bool App_RingPop(AppRxRing_t *ring, uint8_t *byte);
static void App_ImuOnlyInit(void);
static void App_ImuOnlyTask(void);
static void App_GpsTask(void);
static void App_MeteoTask(void);
static void App_WeatherStationInit(void);
static void App_Vector21Task(void);
static void App_ImuDmaStart(void);
static void App_ImuDmaPoll(void);
static void App_ImuDmaFeedRange(uint16_t start, uint16_t end);
static void App_Max31855GpioInit(void);
static void App_Max31855Task(void);
static void App_DebugTx(const char *line);
static void App_FormatX10Comma(int16_t value, char *out, size_t out_size);
static void App_FormatX10Dot3(int16_t value, char *out, size_t out_size);
static void App_FormatFloatDot3(float value, char *out, size_t out_size);
static void App_FormatS32X100Comma(int32_t value, char *out, size_t out_size);
static void App_FormatU32X100Comma(uint32_t value, char *out, size_t out_size);
static void App_FormatU32X10Comma(uint32_t value, char *out, size_t out_size);
static int16_t App_FloatToX10(float value);
static uint16_t App_EstimatePressureHpa(const GpsPosition_t *gps,
                                        const T9602Data_t *ambient);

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
#if !APP_MODE_IMU_ONLY || APP_ENABLE_T9602
  MX_I2C1_Init();
#endif
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
#if APP_ENABLE_MAX31855 && !APP_MAX31855_SOFT_SPI
  MX_SPI1_Init();
#endif
#if !APP_MODE_IMU_ONLY || APP_ENABLE_UART5_VECTOR21 || APP_ENABLE_UART5_RS232_METEO
  MX_UART5_Init();
#endif
#if !APP_MODE_IMU_ONLY
  MX_SPI2_Init();
#endif
#if !APP_MODE_IMU_ONLY || APP_ENABLE_GPS_UART4
  MX_UART4_Init();
#endif
  /* USER CODE BEGIN 2 */

  /* ← AJOUTER ICI — doit être après les initialisations UART */
      CmdRx_Init();
      CmdRx_Start();
      /* Probe de confirmation */
      const char *ready = "[F103] USART2 RX pret\r\n";
      HAL_UART_Transmit(&huart3, (uint8_t*)ready, strlen(ready), 100U);

#if APP_MODE_IMU_ONLY
  App_ImuOnlyInit();
#else
  App_InitModules();
  App_StartFastRx();
  LCD_Init(&u8g2);
  App_TaskReadSensors();
  App_UpdateDisplayData();
  App_SendOutputs();
  last_page_switch = HAL_GetTick();
  last_lcd_update = 0U;
  last_sensor_update = HAL_GetTick();
  last_output_update = HAL_GetTick();
#endif


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    /* ── Affichage LCD ── */
    #if APP_MODE_IMU_ONLY
    App_ImuOnlyTask();
    #else
    App_TaskPollInputs();

    if ((HAL_GetTick() - last_sensor_update) >= APP_SENSOR_UPDATE_MS) {
        last_sensor_update = HAL_GetTick();
        App_TaskReadSensors();
    }

    App_UpdateDisplayData();

    if ((HAL_GetTick() - last_output_update) >= APP_OUTPUT_UPDATE_MS) {
        last_output_update = HAL_GetTick();
        App_SendOutputs();
    }

    if ((HAL_GetTick() - last_lcd_update) >= APP_LCD_UPDATE_MS) {
        last_lcd_update = HAL_GetTick();
        LCD_DrawPage(&u8g2, (MenuPage_t)current_page,
                     &gps_data, &meteo_data, &ins_data,
                     &v21_data, &tir_data, &sys_data);
    }

    /* Auto-cycle des pages toutes les 3 secondes */
    if ((HAL_GetTick() - last_page_switch) >= PAGE_AUTO_MS) {
        current_page = (current_page + 1) % LCD_NUM_PAGES;
        last_page_switch = HAL_GetTick();
    }

    HAL_Delay(2);
    #endif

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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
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
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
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
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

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
  hspi2.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}

/**
  * @brief UART4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART4_Init(void)
{

  /* USER CODE BEGIN UART4_Init 0 */

  /* USER CODE END UART4_Init 0 */

  /* USER CODE BEGIN UART4_Init 1 */

  /* USER CODE END UART4_Init 1 */
  huart4.Instance = UART4;
  huart4.Init.BaudRate = 115200;
  huart4.Init.WordLength = UART_WORDLENGTH_8B;
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Parity = UART_PARITY_NONE;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART4_Init 2 */

  /* USER CODE END UART4_Init 2 */

}

/**
  * @brief UART5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART5_Init(void)
{

  /* USER CODE BEGIN UART5_Init 0 */

  /* USER CODE END UART5_Init 0 */

  /* USER CODE BEGIN UART5_Init 1 */

  /* USER CODE END UART5_Init 1 */
  huart5.Instance = UART5;
  huart5.Init.BaudRate = 9600;
  huart5.Init.WordLength = UART_WORDLENGTH_8B;
  huart5.Init.StopBits = UART_STOPBITS_1;
  huart5.Init.Parity = UART_PARITY_NONE;
  huart5.Init.Mode = UART_MODE_TX_RX;
  huart5.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart5.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart5) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART5_Init 2 */

  /* USER CODE END UART5_Init 2 */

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
#if APP_ENABLE_WEATHER_STATION
  huart1.Init.BaudRate = 9600;
#else
  huart1.Init.BaudRate = 115200;
#endif
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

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
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12|GPIO_PIN_14, GPIO_PIN_RESET);

#if APP_ENABLE_WEATHER_STATION
  HAL_GPIO_WritePin(RS485_DE_GPIO_Port, RS485_DE_Pin, GPIO_PIN_RESET);
  if ((RS485_NRE_GPIO_Port != RS485_DE_GPIO_Port)
      || (RS485_NRE_Pin != RS485_DE_Pin)) {
    HAL_GPIO_WritePin(RS485_NRE_GPIO_Port, RS485_NRE_Pin, GPIO_PIN_RESET);
  }
#endif

  /*Configure GPIO pin : PA4 */
  GPIO_InitStruct.Pin = GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB12 PB14 */
  GPIO_InitStruct.Pin = GPIO_PIN_12|GPIO_PIN_14;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

#if APP_ENABLE_WEATHER_STATION
  GPIO_InitStruct.Pin = RS485_DE_Pin;
  if (RS485_NRE_GPIO_Port == RS485_DE_GPIO_Port) {
    GPIO_InitStruct.Pin |= RS485_NRE_Pin;
  }
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(RS485_DE_GPIO_Port, &GPIO_InitStruct);

  if (RS485_NRE_GPIO_Port != RS485_DE_GPIO_Port) {
    GPIO_InitStruct.Pin = RS485_NRE_Pin;
    HAL_GPIO_Init(RS485_NRE_GPIO_Port, &GPIO_InitStruct);
  }
#endif

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
static void App_ImuOnlyInit(void)
{
#if APP_ENABLE_GPS_UART4
  GpsRtcm_Init(&gps_parser);
  gps_rx_ring.head = 0U;
  gps_rx_ring.tail = 0U;
  gps_rx_ring.overflow = 0U;
  __HAL_UART_CLEAR_OREFLAG(&huart4);
  __HAL_UART_CLEAR_FEFLAG(&huart4);
  __HAL_UART_CLEAR_NEFLAG(&huart4);
  (void)HAL_UART_Receive_IT(&huart4, &gps_irq_byte, 1U);
  App_DebugTx("#GPS_START\r\n");
#endif

  ImuParser_Init(&imu_parser);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12|GPIO_PIN_14, GPIO_PIN_RESET);

#if APP_ENABLE_MAX31855
  App_Max31855GpioInit();
  max31855_begin();
  App_DebugTx("#TC_START\r\n");
#endif
#if APP_ENABLE_WEATHER_STATION || APP_ENABLE_T9602
  App_DebugTx("#METEO_START\r\n");
#endif
#if APP_ENABLE_WEATHER_STATION
  App_WeatherStationInit();
#endif
#if APP_ENABLE_UART5_VECTOR21
  Vector21_Init(&vector21_parser);
  App_DebugTx("#V21_START\r\n");
#endif
#if APP_ENABLE_IMU_USART1
  App_ImuDmaStart();
  App_DebugTx("#IMU_ONLY_START\r\n");
#else
  App_DebugTx("#USART1_WEATHER_START\r\n");
#endif

  /* ─── CORRECTION : démarrer USART2 RX pour recevoir WL5MOC ─── */
  CmdRx_Init();
  CmdRx_Start();
  {
      const char *msg = "[F103] USART2 RX IT started\r\n";
      HAL_UART_Transmit(&huart3, (uint8_t*)msg, strlen(msg), 100U);
  }
  /* ──────────────────────────────────────────────────────────── */

  App_Max31855Task();
  App_MeteoTask();
  App_Vector21Task();
}
//static void App_ImuOnlyInit(void)
//{
//#if APP_ENABLE_GPS_UART4
//  GpsRtcm_Init(&gps_parser);
//  gps_rx_ring.head = 0U;
//  gps_rx_ring.tail = 0U;
//  gps_rx_ring.overflow = 0U;
//  __HAL_UART_CLEAR_OREFLAG(&huart4);
//  __HAL_UART_CLEAR_FEFLAG(&huart4);
//  __HAL_UART_CLEAR_NEFLAG(&huart4);
//  (void)HAL_UART_Receive_IT(&huart4, &gps_irq_byte, 1U);
//  App_DebugTx("#GPS_START\r\n");
//#endif
//
//  ImuParser_Init(&imu_parser);
//  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12|GPIO_PIN_14, GPIO_PIN_RESET);
//
//  /* ← AJOUTER CES DEUX LIGNES */
////  CmdRx_Init();
////  CmdRx_Start();   /* USART2 RX IT — commandes + RTCM depuis WL5MOC */
//
//#if APP_ENABLE_MAX31855
//  App_Max31855GpioInit();
//  max31855_begin();
//  App_DebugTx("#TC_START\r\n");
//#endif
//#if APP_ENABLE_WEATHER_STATION || APP_ENABLE_T9602
//  App_DebugTx("#METEO_START\r\n");
//#endif
//#if APP_ENABLE_WEATHER_STATION
//  App_WeatherStationInit();
//#endif
//#if APP_ENABLE_UART5_VECTOR21
//  Vector21_Init(&vector21_parser);
//  App_DebugTx("#V21_START\r\n");
//#endif
//#if APP_ENABLE_IMU_USART1
//  App_ImuDmaStart();
//  App_DebugTx("#IMU_ONLY_START\r\n");
//#else
//  App_DebugTx("#USART1_WEATHER_START\r\n");
//#endif
//  App_Max31855Task();
//  App_MeteoTask();
//  App_Vector21Task();
//}

static void App_ImuOnlyTask(void)
{
  static uint32_t last_frame_count = 0U;
  static uint32_t last_wait_ms = 0U;
  static uint32_t last_stats_ms = 0U;
  char line[220];
  char gite[16];
  char elevation[16];
  char azimuth[16];
  uint32_t now;

#if APP_ENABLE_IMU_USART1
  App_ImuDmaPoll();
#endif
  App_Max31855Task();
  App_MeteoTask();
  App_GpsTask();
  App_Vector21Task();

#if APP_ENABLE_IMU_USART1
  if (imu_parser.data.frame_count == last_frame_count) {
    now = HAL_GetTick();
    if ((now - last_wait_ms) >= 1000U) {
      last_wait_ms = now;
      snprintf(line, sizeof(line), "#IMU_WAIT,%lu,%lu,%u\r\n",
               (unsigned long)imu_parser.data.rx_bytes,
               (unsigned long)imu_parser.data.parse_errors,
               (unsigned int)imu_parser.line_len);
      App_DebugTx(line);
    }
    return;
  }
  last_frame_count = imu_parser.data.frame_count;
  last_wait_ms = HAL_GetTick();
  App_FormatX10Comma(imu_parser.data.roll_x10, gite, sizeof(gite));
  App_FormatX10Comma(imu_parser.data.pitch_x10, elevation, sizeof(elevation));
  App_FormatX10Comma(imu_parser.data.yaw_x10, azimuth, sizeof(azimuth));

  snprintf(line, sizeof(line),
           "#IMU;gite=%s;azimuth=%s;direction=%s;elevation=%s\r\n",
           gite,
           azimuth,
           imu_parser.data.orientation_geo,
           elevation);
  App_DebugTx(line);
#else
  (void)last_frame_count;
  (void)last_wait_ms;
  (void)line;
  (void)gite;
  (void)elevation;
  (void)azimuth;
  (void)now;
#endif
}

static void App_GpsTask(void)
{
#if APP_ENABLE_GPS_UART4
  static uint32_t last_pos_ms = 0U;
  static uint32_t last_wait_ms = 0U;
#if APP_ENABLE_USART2_RTCM_OUT || APP_ENABLE_USART3_RTCM_OUT
  static uint32_t last_rtcm_msg = 0U;
#endif
  UART_HandleTypeDef *rtcm_out_a = NULL;
  UART_HandleTypeDef *rtcm_out_b = NULL;
  const GpsPosition_t *pos;
  const RtcmStats_t *rtcm;
  uint8_t byte;
  uint32_t now;
  char line[190];

#if APP_ENABLE_USART2_RTCM_OUT
  rtcm_out_a = &huart2;
#endif
#if APP_ENABLE_USART3_RTCM_OUT
  if (rtcm_out_a == NULL) {
    rtcm_out_a = &huart3;
  } else {
    rtcm_out_b = &huart3;
  }
#endif

  for (uint16_t i = 0U; i < APP_UART_POLL_BURST; i++) {
    if (!App_RingPop(&gps_rx_ring, &byte)) {
      break;
    }
    GpsRtcm_FeedByteDual(&gps_parser, byte, rtcm_out_a, rtcm_out_b);
  }

  pos = GpsRtcm_Position(&gps_parser);
  rtcm = GpsRtcm_RtcmStats(&gps_parser);
  now = HAL_GetTick();

#if APP_ENABLE_USART2_RTCM_OUT || APP_ENABLE_USART3_RTCM_OUT
  if (rtcm->msg_total != last_rtcm_msg) {
    last_rtcm_msg = rtcm->msg_total;
    snprintf(line, sizeof(line),
             "#RTCM;type=%u;len=%u;msgs=%lu;out=%lu;err=%lu\r\n",
             rtcm->last_type,
             rtcm->last_len,
             (unsigned long)rtcm->msg_total,
             (unsigned long)rtcm->bytes_rtcm_out,
             (unsigned long)rtcm->parse_errors);
    App_DebugTx(line);
  }
#else
  (void)rtcm;
#endif

  if ((pos->last_update_ms != 0U) && (pos->last_update_ms != last_pos_ms)) {
    last_pos_ms = pos->last_update_ms;
    if (pos->valid) {
      snprintf(line, sizeof(line),
               "#GPS;fix=%u;sats=%u;lat=%ld;lon=%ld;utm=%02u%c %lu %lu;mgrs=%s;alt_cm=%ld\r\n",
               pos->fix,
               pos->sats,
               (long)pos->lat_e7,
               (long)pos->lon_e7,
               pos->zone,
               pos->band,
               (unsigned long)pos->east_m,
               (unsigned long)pos->north_m,
               pos->mgrs,
               (long)pos->alt_cm);
    } else {
      snprintf(line, sizeof(line),
               "#GPS;fix=%u;sats=%u;valid=0;bytes=%lu;gga=%lu;ubx=%lu;err=%lu\r\n",
               pos->fix,
               pos->sats,
               (unsigned long)rtcm->bytes_in,
               (unsigned long)rtcm->nmea_gga_total,
               (unsigned long)rtcm->ubx_nav_pvt_total,
               (unsigned long)rtcm->parse_errors);
    }
    App_DebugTx(line);
    return;
  }

  if ((now - last_wait_ms) >= 1000U) {
    last_wait_ms = now;
    snprintf(line, sizeof(line),
             "#GPS_WAIT,%lu,%lu,%lu,%lu\r\n",
             (unsigned long)rtcm->bytes_in,
             (unsigned long)rtcm->nmea_gga_total,
             (unsigned long)rtcm->ubx_nav_pvt_total,
             (unsigned long)rtcm->parse_errors);
    App_DebugTx(line);
  }
#endif
}

static void App_MeteoTask(void)
{
#if APP_ENABLE_WEATHER_STATION
  static uint32_t last_meteo_ms = 0U;
  static bool first_read = true;
  uint32_t now = HAL_GetTick();
  char temp[16];
  char hum[16];
  char pressure[16];
  char wind_speed[16];
  char wind_dir[16];
  char line[160];

  if (!first_read && ((now - last_meteo_ms) < APP_SENSOR_UPDATE_MS)) {
    return;
  }
  first_read = false;
  last_meteo_ms = now;

  weather_station_status = WeatherStation_ReadRealtime(&weather_station_data);
  if (weather_station_status == WEATHER_STATUS_OK) {
    App_FormatS32X100Comma(weather_station_data.temperature_c_x100,
                           temp, sizeof(temp));
    App_FormatU32X100Comma(weather_station_data.humidity_pct_x100,
                           hum, sizeof(hum));
    App_FormatU32X10Comma(weather_station_data.pressure_hpa_x10,
                          pressure, sizeof(pressure));
    App_FormatU32X100Comma(weather_station_data.wind_speed_m_s_x100,
                           wind_speed, sizeof(wind_speed));
    App_FormatU32X10Comma(weather_station_data.wind_direction_deg_x10,
                          wind_dir, sizeof(wind_dir));
  } else {
    strcpy(temp, "0,00");
    strcpy(hum, "0,00");
    strcpy(pressure, "0,0");
    strcpy(wind_speed, "0,00");
    strcpy(wind_dir, "0,0");
  }

  snprintf(line, sizeof(line),
           "#METEO;ambiante=%s;humidite=%s;pression_hpa=%s;vent_ms=%s;vent_dir=%s\r\n",
           temp,
           hum,
           pressure,
           wind_speed,
           wind_dir);
  App_DebugTx(line);
#elif APP_ENABLE_T9602
  static uint32_t last_meteo_ms = 0U;
  static bool first_read = true;
  const GpsPosition_t *gps;
  uint32_t now = HAL_GetTick();
  uint16_t pressure_hpa;
  char temp[16];
  char line[128];

  if (!first_read && ((now - last_meteo_ms) < APP_SENSOR_UPDATE_MS)) {
    return;
  }
  first_read = false;
  last_meteo_ms = now;

  if (T9602_Read(&hi2c1, &t9602_data)) {
    gps = GpsRtcm_Position(&gps_parser);
    pressure_hpa = App_EstimatePressureHpa(gps, &t9602_data);
    App_FormatX10Comma(t9602_data.temp_air_x10, temp, sizeof(temp));
    snprintf(line, sizeof(line),
             "#METEO;ambiante=%s;humidite=%u;pression_hpa=%u;alt_cm=%ld\r\n",
             temp,
             t9602_data.humidity,
             pressure_hpa,
             gps && gps->valid ? (long)gps->alt_cm : 0L);
  } else {
    snprintf(line, sizeof(line),
             "#METEO;ambiante=ERR;humidite=0;pression_hpa=0;alt_cm=0\r\n");
  }
  App_DebugTx(line);
#endif
}

static void App_WeatherStationInit(void)
{
#if APP_ENABLE_WEATHER_STATION
  WeatherStationConfig weather_config = {
      .modbus_uart = &huart1,
      .de_port = RS485_DE_GPIO_Port,
      .de_pin = RS485_DE_Pin,
      .nre_port = RS485_NRE_GPIO_Port,
      .nre_pin = RS485_NRE_Pin,
      .slave_id = 0xFFU,
      .rx_timeout_ms = 300U,
      .turnaround_delay_ms = 0U
  };

  WeatherStation_Init(&weather_config);
#endif
}

static void App_Vector21Task(void)
{
#if APP_ENABLE_UART5_VECTOR21
  static uint32_t last_v21_ms = 0U;
  static uint32_t last_wait_ms = 0U;
  uint32_t now;
  char line[240];
  char distance[16];
  char azimuth[16];
  char elevation[16];
  char denivelee[16];
  char gisement[16];
  char site[16];
  char dist_3d[16];
  char dist_h[16];

  Vector21_Poll(&vector21_parser, &huart5, APP_UART_POLL_BURST);
  now = HAL_GetTick();

  if ((vector21_parser.data.last_update_ms != 0U)
      && (vector21_parser.data.last_update_ms != last_v21_ms)) {
    last_v21_ms = vector21_parser.data.last_update_ms;
    App_FormatFloatDot3(vector21_parser.data.range_precise_m,
                        distance, sizeof(distance));
    App_FormatX10Dot3(vector21_parser.data.azm_x10,
                      azimuth, sizeof(azimuth));
    App_FormatX10Dot3(vector21_parser.data.elv_x10,
                      elevation, sizeof(elevation));
    App_FormatFloatDot3(vector21_parser.data.calc_denivelee_m,
                        denivelee, sizeof(denivelee));
    App_FormatFloatDot3(vector21_parser.data.calc_gisement_deg,
                        gisement, sizeof(gisement));
    App_FormatFloatDot3(vector21_parser.data.calc_site_deg,
                        site, sizeof(site));
    App_FormatFloatDot3(vector21_parser.data.calc_dist_3d_m,
                        dist_3d, sizeof(dist_3d));
    App_FormatFloatDot3(vector21_parser.data.calc_dist_horiz_m,
                        dist_h, sizeof(dist_h));
    snprintf(line, sizeof(line),
             "#V21;distance_m=%s;azimuth=%s;elevation=%s;horizontal=%u;calc=%u;denivelee=%s;gisement=%s;site=%s;dist3d=%s;disth=%s\r\n",
             distance,
             azimuth,
             elevation,
             vector21_parser.data.range_is_horizontal ? 1U : 0U,
             vector21_parser.data.calc_valid ? 1U : 0U,
             denivelee,
             gisement,
             site,
             dist_3d,
             dist_h);
    App_DebugTx(line);
    return;
  }

  if ((now - last_wait_ms) >= 1000U) {
    last_wait_ms = now;
    snprintf(line, sizeof(line),
             "#V21;distance_m=0.000;azimuth=0.000;elevation=0.000;horizontal=0;calc=0;denivelee=0.000;gisement=0.000;site=0.000;dist3d=0.000;disth=0.000\r\n");
    App_DebugTx(line);
  }
#endif
}

static void App_ImuDmaStart(void)
{
  imu_dma_last_pos = 0U;
  memset(imu_dma_rx_buf, 0, sizeof(imu_dma_rx_buf));

  __HAL_UART_CLEAR_OREFLAG(&huart1);
  __HAL_UART_CLEAR_FEFLAG(&huart1);
  __HAL_UART_CLEAR_NEFLAG(&huart1);

  if (HAL_UART_Receive_DMA(&huart1, imu_dma_rx_buf,
                           (uint16_t)sizeof(imu_dma_rx_buf)) != HAL_OK) {
    App_DebugTx("#IMU_DMA_ERR\r\n");
  }
}

static void App_ImuDmaPoll(void)
{
  uint16_t pos;

  if (huart1.hdmarx == NULL) {
    return;
  }

  pos = (uint16_t)(sizeof(imu_dma_rx_buf)
                   - __HAL_DMA_GET_COUNTER(huart1.hdmarx));
  if (pos > sizeof(imu_dma_rx_buf)) {
    pos = 0U;
  }

  if (pos == imu_dma_last_pos) {
    return;
  }

  if (pos > imu_dma_last_pos) {
    App_ImuDmaFeedRange(imu_dma_last_pos, pos);
  } else {
    App_ImuDmaFeedRange(imu_dma_last_pos,
                        (uint16_t)sizeof(imu_dma_rx_buf));
    App_ImuDmaFeedRange(0U, pos);
  }

  imu_dma_last_pos = pos;
}

static void App_ImuDmaFeedRange(uint16_t start, uint16_t end)
{
  for (uint16_t i = start; i < end; i++) {
    ImuParser_FeedByte(&imu_parser, imu_dma_rx_buf[i]);
  }
}

static void App_Max31855GpioInit(void)
{
#if APP_ENABLE_MAX31855
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();

  HAL_GPIO_WritePin(SPI1_CS_GPIO_Port, SPI1_CS_Pin, GPIO_PIN_SET);

  GPIO_InitStruct.Pin = SPI1_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(SPI1_CS_GPIO_Port, &GPIO_InitStruct);

#if APP_MAX31855_SOFT_SPI
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);

  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_6;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
#endif
#endif
}

static void App_Max31855Task(void)
{
#if APP_ENABLE_MAX31855
  static uint32_t last_tc_ms = 0U;
  static bool first_read = true;
  char line[96];
  char thermocouple[16];
  char internal[16];
  uint32_t now = HAL_GetTick();

  if (!first_read && ((now - last_tc_ms) < APP_SENSOR_UPDATE_MS)) {
    return;
  }
  first_read = false;
  last_tc_ms = now;

  max31855_readData(&max31855_data);
  App_FormatX10Comma(App_FloatToX10(max31855_data.internal_c),
                     internal, sizeof(internal));

  if (max31855_data.valid) {
    App_FormatX10Comma(App_FloatToX10(max31855_data.thermocouple_c),
                       thermocouple, sizeof(thermocouple));
    snprintf(line, sizeof(line),
             "#TC;thermocouple=%s;interne=%s;fault=0;raw=0x%08lX\r\n",
             thermocouple,
             internal,
             (unsigned long)max31855_data.raw);
  } else {
    snprintf(line, sizeof(line),
             "#TC;thermocouple=ERR;interne=%s;fault=%u;raw=0x%08lX\r\n",
             internal,
             max31855_data.fault,
             (unsigned long)max31855_data.raw);
  }
  App_DebugTx(line);
#endif
}

static void App_DebugTx(const char *line)
{
#if APP_ENABLE_USART3_OUTPUT
    AppSecureOutput_Send(line);
    HAL_UART_Transmit(&huart3, (uint8_t *)line,
                      (uint16_t)strlen(line), 200U);
#endif
}
static void App_FormatX10Comma(int16_t value, char *out, size_t out_size)
{
  long v = value;
  const char *sign = "";
  long whole;
  long frac;

  if (v < 0) {
    sign = "-";
    v = -v;
  }

  whole = v / 10L;
  frac = v % 10L;
  snprintf(out, out_size, "%s%ld,%ld", sign, whole, frac);
}

static void App_FormatX10Dot3(int16_t value, char *out, size_t out_size)
{
  long v = value;
  const char *sign = "";
  long whole;
  long frac_milli;

  if (v < 0) {
    sign = "-";
    v = -v;
  }

  whole = v / 10L;
  frac_milli = (v % 10L) * 100L;
  snprintf(out, out_size, "%s%ld.%03ld", sign, whole, frac_milli);
}

static void App_FormatFloatDot3(float value, char *out, size_t out_size)
{
  long milli = lroundf(value * 1000.0f);
  const char *sign = "";
  long whole;
  long frac;

  if (milli < 0L) {
    sign = "-";
    milli = -milli;
  }

  whole = milli / 1000L;
  frac = milli % 1000L;
  snprintf(out, out_size, "%s%ld.%03ld", sign, whole, frac);
}

static void App_FormatS32X100Comma(int32_t value, char *out,
                                   size_t out_size)
{
  int32_t v = value;
  const char *sign = "";
  int32_t whole;
  int32_t frac;

  if (v < 0) {
    sign = "-";
    v = -v;
  }

  whole = v / 100;
  frac = v % 100;
  snprintf(out, out_size, "%s%ld,%02ld", sign, (long)whole, (long)frac);
}

static void App_FormatU32X100Comma(uint32_t value, char *out,
                                   size_t out_size)
{
  snprintf(out, out_size, "%lu,%02lu",
           (unsigned long)(value / 100U),
           (unsigned long)(value % 100U));
}

static void App_FormatU32X10Comma(uint32_t value, char *out,
                                  size_t out_size)
{
  snprintf(out, out_size, "%lu,%lu",
           (unsigned long)(value / 10U),
           (unsigned long)(value % 10U));
}

static void App_StartFastRx(void)
{
#if APP_ENABLE_GPS_UART4
  (void)HAL_UART_Receive_IT(&huart4, &gps_irq_byte, 1U);
#endif

#if APP_ENABLE_IMU_USART1
  (void)HAL_UART_Receive_IT(&huart1, &imu_irq_byte, 1U);
#endif

CmdRx_Init();
CmdRx_Start();   /* Lance USART2 RX IT pour commandes depuis WL5MOC */
}

static void App_RingPush(AppRxRing_t *ring, uint8_t byte)
{
  uint16_t next = (uint16_t)(ring->head + 1U);

  if (next >= ring->size) {
    next = 0U;
  }

  if (next == ring->tail) {
    ring->overflow++;
    return;
  }

  ring->buf[ring->head] = byte;
  ring->head = next;
}

static bool App_RingPop(AppRxRing_t *ring, uint8_t *byte)
{
  uint16_t tail = ring->tail;

  if (tail == ring->head) {
    return false;
  }

  *byte = ring->buf[tail];
  tail = (uint16_t)(tail + 1U);
  if (tail >= ring->size) {
    tail = 0U;
  }
  ring->tail = tail;
  return true;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  /* ─── CORRECTION : USART2 EN PREMIER avant tout early return ─── */
  if (huart->Instance == USART2) {
      CmdRx_Feed(s_cmd_rx_byte);
      HAL_UART_Receive_IT(&huart2, &s_cmd_rx_byte, 1U);
      return;
  }
  /* ──────────────────────────────────────────────────────────────── */

#if APP_ENABLE_GPS_UART4
  if (huart->Instance == UART4) {
    App_RingPush(&gps_rx_ring, gps_irq_byte);
    if (gps_rx_ring.overflow != 0U) {
      gps_parser.rtcm.parse_errors++;
      gps_rx_ring.overflow = 0U;
    }
    (void)HAL_UART_Receive_IT(&huart4, &gps_irq_byte, 1U);
    return;
  }
#endif

#if APP_MODE_IMU_ONLY
  (void)huart;
  return;
#else
#if APP_ENABLE_IMU_USART1
  if (huart->Instance == USART1) {
    App_RingPush(&imu_rx_ring, imu_irq_byte);
    if (imu_rx_ring.overflow != 0U) {
      imu_parser.data.parse_errors++;
      imu_rx_ring.overflow = 0U;
    }
    (void)HAL_UART_Receive_IT(&huart1, &imu_irq_byte, 1U);
    return;
  }
#endif
#endif
}

//void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
//{
//
//	/* ← AJOUTER CES 4 LIGNES AVANT TOUT AUTRE CODE */
//	    if (huart->Instance == USART2) {
//	        CmdRx_Feed(s_cmd_rx_byte);
//	        HAL_UART_Receive_IT(&huart2, &s_cmd_rx_byte, 1U);
//	        return;
//	    }
//
//#if APP_ENABLE_GPS_UART4
//  if (huart->Instance == UART4) {
//    App_RingPush(&gps_rx_ring, gps_irq_byte);
//    if (gps_rx_ring.overflow != 0U) {
//      gps_parser.rtcm.parse_errors++;
//      gps_rx_ring.overflow = 0U;
//    }
//    (void)HAL_UART_Receive_IT(&huart4, &gps_irq_byte, 1U);
//    return;
//  }
//#endif
//
//#if APP_MODE_IMU_ONLY
//  (void)huart;
//  return;
//#else
//#if APP_ENABLE_IMU_USART1
//  if (huart->Instance == USART1) {
//    App_RingPush(&imu_rx_ring, imu_irq_byte);
//    if (imu_rx_ring.overflow != 0U) {
//      imu_parser.data.parse_errors++;
//      imu_rx_ring.overflow = 0U;
//    }
//    (void)HAL_UART_Receive_IT(&huart1, &imu_irq_byte, 1U);
//    return;
//  }
//#endif
//#endif
//}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  /* ─── CORRECTION : USART2 EN PREMIER ─── */
  if (huart->Instance == USART2) {
      __HAL_UART_CLEAR_OREFLAG(&huart2);
      __HAL_UART_CLEAR_FEFLAG(&huart2);
      __HAL_UART_CLEAR_NEFLAG(&huart2);
      HAL_UART_Receive_IT(&huart2, &s_cmd_rx_byte, 1U);
      return;
  }
  /* ──────────────────────────────────────── */

#if APP_ENABLE_GPS_UART4
  if (huart->Instance == UART4) {
    gps_parser.rtcm.parse_errors++;
    __HAL_UART_CLEAR_OREFLAG(&huart4);
    __HAL_UART_CLEAR_FEFLAG(&huart4);
    __HAL_UART_CLEAR_NEFLAG(&huart4);
    (void)HAL_UART_Receive_IT(&huart4, &gps_irq_byte, 1U);
    return;
  }
#endif

#if APP_MODE_IMU_ONLY
  #if APP_ENABLE_IMU_USART1
  if (huart->Instance == USART1) {
    imu_parser.data.parse_errors++;
    (void)HAL_UART_AbortReceive(&huart1);
    App_ImuDmaStart();
    return;
  }
  #endif
#else
  #if APP_ENABLE_IMU_USART1
  if (huart->Instance == USART1) {
    imu_parser.data.parse_errors++;
    (void)HAL_UART_Receive_IT(&huart1, &imu_irq_byte, 1U);
    return;
  }
  #endif
#endif
}

//void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
//{
//    /* ← AJOUTER EN PREMIER */
//    if (huart->Instance == USART2) {
//        __HAL_UART_CLEAR_OREFLAG(&huart2);
//        __HAL_UART_CLEAR_FEFLAG(&huart2);
//        __HAL_UART_CLEAR_NEFLAG(&huart2);
//        HAL_UART_Receive_IT(&huart2, &s_cmd_rx_byte, 1U);
//        return;
//    }
//
//#if APP_ENABLE_GPS_UART4
//  if (huart->Instance == UART4) {
//    gps_parser.rtcm.parse_errors++;
//    __HAL_UART_CLEAR_OREFLAG(&huart4);
//    __HAL_UART_CLEAR_FEFLAG(&huart4);
//    __HAL_UART_CLEAR_NEFLAG(&huart4);
//    (void)HAL_UART_Receive_IT(&huart4, &gps_irq_byte, 1U);
//    return;
//  }
//#endif
//
//#if APP_MODE_IMU_ONLY
//  #if APP_ENABLE_IMU_USART1
//  if (huart->Instance == USART1) {
//    imu_parser.data.parse_errors++;
//    (void)HAL_UART_AbortReceive(&huart1);
//    App_ImuDmaStart();
//    return;
//  }
//#endif
//#else
//#if APP_ENABLE_IMU_USART1
//  if (huart->Instance == USART1) {
//    imu_parser.data.parse_errors++;
//    (void)HAL_UART_Receive_IT(&huart1, &imu_irq_byte, 1U);
//    return;
//  }
//#endif
//#endif
//}

static void App_InitModules(void)
{
  AppSecureOutput_Init();
  CmdRx_Init();
//  HAL_UART_Receive_IT(&huart2, ...);
  HAL_UART_Receive_IT(&huart2, &s_cmd_rx_byte, 1U);

  GpsRtcm_Init(&gps_parser);
  ImuParser_Init(&imu_parser);
  Vector21_Init(&vector21_parser);
  Rs232Meteo_Init(&rs232_meteo_parser);

#if APP_ENABLE_MAX31855
  App_Max31855GpioInit();
  max31855_begin();
#endif
#if APP_ENABLE_WEATHER_STATION
  App_WeatherStationInit();
#endif


  strcpy(gps_data.mgrs, "0");
  strcpy(v21_data.mgrs_tgt, "0");
  strcpy(tir_data.mgrs_tgt, "0");
}

static void App_TaskPollInputs(void)
{
  uint8_t byte;

#if APP_ENABLE_GPS_UART4
  UART_HandleTypeDef *rtcm_out_a = NULL;
  UART_HandleTypeDef *rtcm_out_b = NULL;
#if APP_ENABLE_USART2_RTCM_OUT
  rtcm_out_a = &huart2;
#endif
#if APP_ENABLE_USART3_RTCM_OUT
  if (rtcm_out_a == NULL) {
    rtcm_out_a = &huart3;
  } else {
    rtcm_out_b = &huart3;
  }
#endif
  for (uint16_t i = 0U; i < APP_UART_POLL_BURST; i++) {
    if (!App_RingPop(&gps_rx_ring, &byte)) {
      break;
    }
    GpsRtcm_FeedByteDual(&gps_parser, byte, rtcm_out_a, rtcm_out_b);
  }
#endif

#if APP_ENABLE_IMU_USART1
  for (uint16_t i = 0U; i < APP_UART_POLL_BURST; i++) {
    if (!App_RingPop(&imu_rx_ring, &byte)) {
      break;
    }
    ImuParser_FeedByte(&imu_parser, byte);
  }
#endif

#if APP_ENABLE_UART5_VECTOR21
  Vector21_Poll(&vector21_parser, &huart5, APP_UART_POLL_BURST);
#endif

#if APP_ENABLE_UART5_RS232_METEO
  Rs232Meteo_Poll(&rs232_meteo_parser, &huart5, APP_UART_POLL_BURST);
#endif
}

static void App_TaskReadSensors(void)
{
#if APP_ENABLE_WEATHER_STATION
  weather_station_status = WeatherStation_ReadRealtime(&weather_station_data);
#endif

#if APP_ENABLE_T9602
  (void)T9602_Read(&hi2c1, &t9602_data);
#endif

#if APP_ENABLE_MAX31855
  max31855_readData(&max31855_data);
#endif
}

static void App_UpdateDisplayData(void)
{
  uint32_t now = HAL_GetTick();
  const GpsPosition_t *gps = GpsRtcm_Position(&gps_parser);
  const RtcmStats_t *rtcm = GpsRtcm_RtcmStats(&gps_parser);
#if APP_ENABLE_IMU_USART1
  int16_t cap_x10;
#endif

  memset(&gps_data, 0, sizeof(gps_data));
  strcpy(gps_data.mgrs, "0");
  if (gps->valid) {
    gps_data.valid = true;
    gps_data.fix = gps->fix;
    gps_data.sats = gps->sats;
    gps_data.lat_e7 = gps->lat_e7;
    gps_data.lon_e7 = gps->lon_e7;
    gps_data.alt_cm = gps->alt_cm;
    gps_data.hdop_x10 = gps->hdop_x10;
    gps_data.zone = gps->zone;
    gps_data.band = gps->band;
    gps_data.east_m = gps->east_m;
    gps_data.north_m = gps->north_m;
    strncpy(gps_data.mgrs, gps->mgrs, sizeof(gps_data.mgrs) - 1U);
    gps_data.mgrs[sizeof(gps_data.mgrs) - 1U] = '\0';
  }

  memset(&meteo_data, 0, sizeof(meteo_data));
#if APP_ENABLE_WEATHER_STATION
  if (weather_station_status == WEATHER_STATUS_OK) {
    meteo_data.temp_air_x10 =
        (int16_t)(weather_station_data.temperature_c_x100 / 10);
    meteo_data.humidity =
        (uint8_t)((weather_station_data.humidity_pct_x100 + 50U) / 100U);
    meteo_data.pressure_hpa =
        (uint16_t)((weather_station_data.pressure_hpa_x10 + 5U) / 10U);
    meteo_data.wind_spd_x10 =
        (uint16_t)((weather_station_data.wind_speed_m_s_x100 + 5U) / 10U);
    meteo_data.wind_dir =
        (uint16_t)((weather_station_data.wind_direction_deg_x10 + 5U) / 10U);
  }
#endif
#if APP_ENABLE_T9602
  if (t9602_data.valid) {
    meteo_data.temp_air_x10 = t9602_data.temp_air_x10;
    meteo_data.humidity = t9602_data.humidity;
    meteo_data.pressure_hpa = App_EstimatePressureHpa(gps, &t9602_data);
  }
#endif
#if APP_ENABLE_UART5_RS232_METEO
  if (rs232_meteo_parser.data.valid) {
    if ((weather_station_status != WEATHER_STATUS_OK) && !t9602_data.valid) {
      meteo_data.temp_air_x10 = rs232_meteo_parser.data.temp_air_x10;
      meteo_data.humidity = rs232_meteo_parser.data.humidity;
    }
    meteo_data.wind_spd_x10 = rs232_meteo_parser.data.wind_spd_x10;
    meteo_data.wind_dir = rs232_meteo_parser.data.wind_dir;
    meteo_data.pressure_hpa = rs232_meteo_parser.data.pressure_hpa;
  }
#endif
#if APP_ENABLE_MAX31855
  if (max31855_data.valid) {
    meteo_data.temp_pdr_x10 = App_FloatToX10(max31855_data.thermocouple_c);
  }
#endif

  memset(&ins_data, 0, sizeof(ins_data));
#if APP_ENABLE_IMU_USART1
  if (imu_parser.data.valid) {
    cap_x10 = imu_parser.data.yaw_x10;
    while (cap_x10 < 0) {
      cap_x10 = (int16_t)(cap_x10 + 3600);
    }
    while (cap_x10 >= 3600) {
      cap_x10 = (int16_t)(cap_x10 - 3600);
    }
    ins_data.azm_x10 = cap_x10;
    ins_data.elv_x10 = imu_parser.data.pitch_x10;
    ins_data.git_x10 = imu_parser.data.roll_x10;
    ins_data.cap_x10 = (uint16_t)cap_x10;
    ins_data.valid = true;
  }
#endif

  memset(&v21_data, 0, sizeof(v21_data));
  strcpy(v21_data.mgrs_tgt, "0");
#if APP_ENABLE_UART5_VECTOR21
  if (vector21_parser.data.valid) {
    v21_data.range_m = vector21_parser.data.range_m;
    v21_data.azm_x10 = vector21_parser.data.azm_x10;
    v21_data.elv_x10 = vector21_parser.data.elv_x10;
    v21_data.valid = true;
  }
#endif

  memset(&sys_data, 0, sizeof(sys_data));
  sys_data.rtcm_ok = rtcm->rtcm_seen && ((now - rtcm->last_rtcm_ms) < 5000U);
  sys_data.rtcm_kbps_x10 = 0U;
  sys_data.radio_ok = (APP_ENABLE_USART2_OUTPUT || APP_ENABLE_USART3_OUTPUT);
  sys_data.bat_mv = 0U;
  sys_data.uptime_s = now / 1000U;
}
static void App_SendOutputs(void)
{
  AppOutputSnapshot_t snapshot = {
      .gps = GpsRtcm_Position(&gps_parser),
      .rtcm = GpsRtcm_RtcmStats(&gps_parser),
      .ambient = &t9602_data,
      .powder = &max31855_data,
      .imu = &imu_parser.data,
      .vector = &vector21_parser.data,
      .meteo_rs232 = &rs232_meteo_parser.data,
      .weather_station = &weather_station_data,
      .weather_status = weather_station_status
  };

#if APP_ENABLE_USART2_OUTPUT
  AppOutput_SendTelemetry(&huart2, &snapshot);
#endif

#if APP_ENABLE_USART3_OUTPUT
  AppOutput_SendTelemetry(&huart3, &snapshot);
#endif
}
static int16_t App_FloatToX10(float value)
{
  long x10 = lroundf(value * 10.0f);

  if (x10 > 32767L) {
    x10 = 32767L;
  }
  if (x10 < -32768L) {
    x10 = -32768L;
  }
  return (int16_t)x10;
}

static uint16_t App_EstimatePressureHpa(const GpsPosition_t *gps,
                                        const T9602Data_t *ambient)
{
  const double p0_hpa = 1013.25;
  const double g = 9.80665;
  const double rd = 287.05;
  double altitude_m;
  double temp_c;
  double temp_k;
  double rh;
  double saturation_hpa;
  double vapor_hpa;
  double mixing_ratio;
  double virtual_temp_k;
  double pressure_hpa;

  if ((gps == NULL) || !gps->valid || (ambient == NULL)
      || !ambient->valid) {
    return 0U;
  }

  altitude_m = ((double)gps->alt_cm) / 100.0;
  temp_c = ((double)ambient->temp_air_x10) / 10.0;
  temp_k = temp_c + 273.15;
  rh = (double)ambient->humidity;

  if ((temp_k < 200.0) || (rh > 100.0)) {
    return 0U;
  }
  if (rh < 0.0) {
    rh = 0.0;
  }

  saturation_hpa = 6.112 * exp((17.67 * temp_c) / (temp_c + 243.5));
  vapor_hpa = saturation_hpa * (rh / 100.0);
  if (vapor_hpa >= (p0_hpa - 1.0)) {
    vapor_hpa = p0_hpa - 1.0;
  }

  mixing_ratio = 0.622 * vapor_hpa / (p0_hpa - vapor_hpa);
  virtual_temp_k = temp_k * (1.0 + (0.61 * mixing_ratio));
  pressure_hpa = p0_hpa * exp((-g * altitude_m) / (rd * virtual_temp_k));

  if (pressure_hpa < 0.0) {
    return 0U;
  }
  if (pressure_hpa > 1200.0) {
    pressure_hpa = 1200.0;
  }
  return (uint16_t)lround(pressure_hpa);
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
