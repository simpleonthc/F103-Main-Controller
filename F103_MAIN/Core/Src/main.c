/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  * @programmer     : lmaoPkk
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
#include "Debug.h"
#include "VL53L1X_api.h"
#include "MOTOR_Link.h"
#include "buzzer.h"
#include "buzzer_examples.h"


/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum{
	MAIN_INITIALIZATION = 0,
	MAIN_STANDBY        = 1,
	MAIN_CALIBRATE      = 2,
	MAIN_READY          = 3,
	MAIN_RUN            = 4,
	MAIN_OBJECT_SCAN    = 5,
	MAIN_TURN           = 6,
	MAIN_BRANCH_RUN     = 7,
	MAIN_STOP           = 8
} main_state;
typedef struct {
	uint16_t init_addr;      // Initial I2C bus address for the sensor
	uint16_t op_addr;        // Address after running intialization sequence
	GPIO_TypeDef* shutPort;
	uint16_t shutPin;
	GPIO_TypeDef* intPort;
	uint16_t intPin;
	VL53L1X_ERROR status;

	uint16_t distance;
	uint8_t rangeStatus;
	uint8_t rangeDataReady;
	uint8_t detectConfidence;
	bool objectDetected;
}ToF_sensor;

#define sensor_count 6
#define average_scans 8
struct CalibrationData {
    uint16_t maximum[sensor_count];
    uint16_t minimum[sensor_count];
};

typedef struct {
	GPIO_TypeDef* IRPort;
	uint16_t IRPin;
	uint16_t raw_value[sensor_count * average_scans * 2];
	uint16_t average_value[sensor_count];
	float normalized_value[sensor_count];
	int16_t weights [sensor_count];

	uint16_t maxValue[sensor_count];
	uint16_t minValue[sensor_count];
	volatile bool calibrated;
}IR_array;

typedef struct {
	float Kp;
	float Ki;
	float Kd;
	float integral;
	float prev_error;
	volatile float P;
	volatile float I;
	volatile float D;
	float delta_rpm;

}linePID_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define rx_buff_size 10
#define line_sensor_dt 20
//#define BASE_RPM        500.0f
#define MAX_RPM         620.0f
#define MIN_RPM         0.0f
#define DT              0.020f   // MUST match TIM2 interrupt period in seconds (e.g., 10ms = 0.010f)
#define MAX_CORRECTION  180.0f
#define MAX_INTEGRAL    100.0f
#define TRIM_RATIO      1.18f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#ifdef __GNUC__
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#else
#define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#endif

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
ADC_HandleTypeDef hadc2;
DMA_HandleTypeDef hdma_adc1;

I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart3_rx;
DMA_HandleTypeDef hdma_usart3_tx;

/* USER CODE BEGIN PV */
volatile main_state LF_state;
uint16_t BASE_RPM = 0;
int32_t lineTrackStartDistance;
int32_t objectDetectDistance;
int32_t turnStartDistance;
int32_t branchStartDistance;
const int16_t weight_straight[sensor_count] = {-300, -180, -60, 60, 180, 300};

volatile bool stop_requested = false;
// TICK COUNTER
uint32_t calibration_timing;

// BUZZER
Buzzer_HandleTypeDef hbuzzer;

// VL53L1X TOF SENSOR
ToF_sensor ToF_left = {
		.init_addr  = 0x52,
		.op_addr    = 0x52,
		.shutPort   = SHUT1_GPIO_Port,
		.shutPin    = SHUT1_Pin,
};
ToF_sensor ToF_right = {
		.init_addr   = 0x52,
		.op_addr     = 0x54,
		.shutPort    = SHUT2_GPIO_Port,
		.shutPin     = SHUT2_Pin,
};

VL53L1X_ERROR VL53L1X_status;

uint16_t tofsignal;
uint16_t ambient;
uint16_t spad_count;


// LINE SENSOR
IR_array line_sensor = {
		.IRPort       = IR_GPIO_Port,
		.IRPin        = IR_Pin,
		.raw_value = {0},
		.average_value = {0},
		.weights      = {0},
		.calibrated   = false
};
struct CalibrationData calibrationData;
double test_linePos;

// BATTERY MONITORING
float VBAT_divider = 102.67f / 4095.0f;// Conversion ratio, w/10x real voltage
uint8_t VBAT = 0;


ML_Limit DRV_Limit = {
		.ML_Left_Velocity_Max  = 640,
		.ML_Left_Velocity_Min  = 640,

		.ML_Right_Velocity_Max = 640,
		.ML_Right_Velocity_Min = 640,

		.ML_Left_Acceleration  = 1200,
		.ML_Right_Acceleration = 1200,
};

// COMMUNICATION
ML_Main ML_MasterInstance = {0};
ML_UARTInterface ML_MainUART = {
		.huart = &huart3,
		.tx_flag = 1};
ML_ProcessRX rxInstance = {0};

volatile uint8_t motion_update = 0;

// BLE DEBUGGING
uint8_t rx_byte;
char rx_buffer[64];
uint8_t rx_index = 0;
volatile HAL_StatusTypeDef rx_status;
volatile uint32_t rx_count = 0;

// LINE FOLLOWING CONTROLLER
linePID_t linePID = { .Kp = 9.0f,
					.Ki = 0.0f,
					.Kd = 0.3f,
					.integral = 0.0f,
					.prev_error = 0.0f };
int16_t target_rpm_L;
int16_t target_rpm_R;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_ADC2_Init(void);
static void MX_I2C2_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */
void debug_HB(uint16_t period);
void tofSensorRoutine(uint16_t dev, uint8_t newDev, GPIO_TypeDef* shutPort, uint16_t shutPin);
uint8_t getVBAT();
float getLinePosition(IR_array *self);
void startupSound();
void line_sensor_Init(IR_array *self);
void line_sensor_Start();
void line_sensor_Stop();
void line_sensor_average(IR_array *self);
void line_sensor_normalize(IR_array *self);
void line_sensor_calibrate(IR_array *self);
bool line_sensor_eol(IR_array *self) {
	for (uint8_t i = 0; i < sensor_count; i++) {
		if (self->normalized_value[i] > 400) {
			return false;
		}
	}

	return true;
}
static inline float clamp_f(float val, float min, float max);
void LineError_To_TargetRPM(float line_error, int16_t *target_rpm_L, int16_t *target_rpm_R);
void mainCalibrateSequence() {
	calibration_timing = HAL_GetTick();
	line_sensor_Start();
	  while ((HAL_GetTick() - calibration_timing) < 2100) {
		  line_sensor_calibrate(&line_sensor);
		  if ((HAL_GetTick() - calibration_timing) < 300){
			  ML_MasterInstance.command.ML_Left_Velocity = 150;
			  ML_MasterInstance.command.ML_Right_Velocity = -150;
			  ML_MasterInstance.command.ML_Left_Acceleration = 10000;
			  ML_MasterInstance.command.ML_Right_Acceleration = 10000;
			  ML_MainSetMotion(&ML_MasterInstance);
		  }
		  else if ((HAL_GetTick() - calibration_timing) < 600){
			  ML_MasterInstance.command.ML_Left_Velocity = 0;
			  ML_MasterInstance.command.ML_Right_Velocity = 0;

			  ML_MainSetMotion(&ML_MasterInstance);
		  }
		  else if ((HAL_GetTick() - calibration_timing) < 1200){
			  ML_MasterInstance.command.ML_Left_Velocity = -150;
			  ML_MasterInstance.command.ML_Right_Velocity = 150;
			  ML_MainSetMotion(&ML_MasterInstance);
		  }
		  else if ((HAL_GetTick() - calibration_timing) < 1800){
			  ML_MasterInstance.command.ML_Left_Velocity = 0;
			  ML_MasterInstance.command.ML_Right_Velocity = 0;
			  ML_MainSetMotion(&ML_MasterInstance);
			  }
		  else {
			  ML_MasterInstance.command.ML_Left_Velocity = 150;
			  ML_MasterInstance.command.ML_Right_Velocity = -150;
			  ML_MainSetMotion(&ML_MasterInstance);
		  }
	  }
	  ML_MasterInstance.command.ML_Left_Velocity = 0;
	  ML_MasterInstance.command.ML_Right_Velocity = 0;
	  while (ML_MainSetMotion(&ML_MasterInstance) != ML_OK){}

}

void object_detection(ToF_sensor *self) {
    if ((self->rangeStatus == 0 || self->rangeStatus == 1 )&& self->distance>= 700 && self->distance <= 900)
    {
        if (self->detectConfidence < 5)
            self->detectConfidence++;
    }
//    else
//    {
//        if (self->detectConfidence > 0)
//            self->detectConfidence--;
//    }

    if (self->detectConfidence >= 3)
        self->objectDetected = true;

}
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
Buzzer_InitTypeDef buzzerConfig;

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
  LF_state = MAIN_INITIALIZATION;
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_I2C2_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  //ToF sensors intialization
  // Start UART for BLE
  rx_status = HAL_UART_Receive_IT(&huart1, &rx_byte, 1);

  tofSensorRoutine(ToF_left.init_addr,
		  	  	   ToF_left.op_addr,
				   ToF_left.shutPort,
				   ToF_left.shutPin);

  HAL_Delay(10);
//  tofSensorRoutine(ToF_right.init_addr,
//  		  	  	   ToF_right.op_addr,
//  				   ToF_right.shutPort,
//  				   ToF_right.shutPin);
//  VL53L1X_StartRanging(ToF_right.op_addr);

  // ADC START
  dbg_printf("IR SENSOR INITIALIZATION\n\r");
  HAL_ADCEx_Calibration_Start(&hadc1);
  line_sensor_Init(&line_sensor);

  // Initializing command variables
  ML_MasterInstance.command.ML_Left_Velocity = 0;
  ML_MasterInstance.command.ML_Right_Velocity = 0;

  // Control loop timer setup and starting
  htim2.Init.Prescaler = 72-1;
  htim2.Init.Period = (uint32_t)(1000.0f * line_sensor_dt) - 1;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK) {Error_Handler();}
  HAL_TIM_Base_Start_IT(&htim2);
  dbg_printf("TIMER 2 STARTED\n\r");

  // Start receiving telemetry data
  ML_UARTStartReceive();

  // Set acceleration limit
  ML_MasterInstance.command.ML_Left_Acceleration = 8000;
  ML_MasterInstance.command.ML_Right_Acceleration = 8000;
  while (ML_MainSetMotion(&ML_MasterInstance) != ML_OK){
	  HAL_Delay(10);
  }
  LF_state = MAIN_STANDBY;

//  startupSound();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  int32_t current_distance;

	  if (stop_requested == true) {
		  stop_requested = false;
		  LF_state = MAIN_STOP;
	  }
	switch (LF_state)
	{
	  case MAIN_INITIALIZATION:
		  break;

	  case MAIN_STOP:
		  ML_MasterInstance.command.ML_Left_Velocity = 0;
		  ML_MasterInstance.command.ML_Right_Velocity = 0;
		  while (ML_MainSetMotion(&ML_MasterInstance) != ML_OK){}
		  line_sensor_Stop();
		  line_sensor_Init(&line_sensor);
		  for (uint8_t i = 0; i < sensor_count; i++) {
			  line_sensor.weights[i] = weight_straight[i];
		  }
		  lineTrackStartDistance = 0;
		  ToF_left.detectConfidence = 0;
		  ToF_left.objectDetected = false;
		  LF_state = MAIN_STANDBY;
		  break;

	  case MAIN_STANDBY:
		  if (HAL_GPIO_ReadPin(BTN1_GPIO_Port, BTN1_Pin) == GPIO_PIN_SET) {
			  LF_state = MAIN_CALIBRATE;
		  }
		  debug_HB(200);
		  break;

	  case MAIN_CALIBRATE:
		  mainCalibrateSequence();
		  LF_state = MAIN_READY;
		  break;

	  case MAIN_READY:
		  ML_MasterInstance.command.ML_Left_Velocity = 0;
		  ML_MasterInstance.command.ML_Right_Velocity = 0;
		  ML_MainSetMotion(&ML_MasterInstance);
		  for (uint8_t i = 0; i < sensor_count; i++) {
			  line_sensor.weights[i] = weight_straight[i];
		  }
		  debug_HB(50);
		  if (HAL_GPIO_ReadPin(BTN1_GPIO_Port, BTN1_Pin) == GPIO_PIN_SET) {
			  lineTrackStartDistance = ML_MasterInstance.telemetry.DISTANCE;
			  linePID.integral = 0;
			  linePID.prev_error = 0;

			  LF_state = MAIN_RUN;
		  }
		  break;

	  case MAIN_RUN:
		  current_distance = ML_MasterInstance.telemetry.DISTANCE;
		  if ((current_distance - lineTrackStartDistance) <= 2400) {
			  BASE_RPM = 450;
		  }
		  else if ((current_distance - lineTrackStartDistance) <= 4000) {
			  BASE_RPM = 400;

		  }
		  else {
			  BASE_RPM = 250;
			  ToF_left.rangeStatus = 0;
			  ToF_left.detectConfidence = 0;
			  ToF_left.objectDetected = false;
			  objectDetectDistance = ML_MasterInstance.telemetry.DISTANCE;
			  VL53L1X_StartRanging(ToF_left.op_addr);
			  LF_state = MAIN_OBJECT_SCAN;
		  }

		  if (motion_update) {
			  ML_MainSetMotion(&ML_MasterInstance);
			  motion_update = 0;
		  }
		  break;

	  case MAIN_OBJECT_SCAN:
		  current_distance = ML_MasterInstance.telemetry.DISTANCE;

//		  ML_MasterInstance.command.ML_Left_Velocity = 0;
//		  ML_MasterInstance.command.ML_Right_Velocity = 0;
//		  ML_MainSetMotion(&ML_MasterInstance);
		  VL53L1X_CheckForDataReady(ToF_left.op_addr, &ToF_left.rangeDataReady);
		  if (ToF_left.rangeDataReady) {
			  ToF_left.rangeDataReady = 0;
			  VL53L1X_GetRangeStatus(ToF_left.op_addr, &ToF_left.rangeStatus);
			  VL53L1X_GetDistance(ToF_left.op_addr, &ToF_left.distance);
//		  		  printf("R%dS%d\n", left_distance, rangeStatus);
			  object_detection(&ToF_left);
			  if (ToF_left.objectDetected == true) {
				  for (uint8_t i = 0; i < sensor_count / 2; i++) {
					  line_sensor.weights[i] = weight_straight[i] * TRIM_RATIO;
				  }
				  turnStartDistance = ML_MasterInstance.telemetry.DISTANCE;
				  LF_state = MAIN_TURN;

			  }
			  else if ((current_distance - objectDetectDistance) >= 300) {
				  for (uint8_t i = sensor_count / 2; i < sensor_count; i++) {
					  line_sensor.weights[i] = weight_straight[i] * TRIM_RATIO;
				  }
				  turnStartDistance = ML_MasterInstance.telemetry.DISTANCE;
				  LF_state = MAIN_TURN;
			  }
			  VL53L1X_GetSignalRate(ToF_left.op_addr, &tofsignal);
			  VL53L1X_GetAmbientRate(ToF_left.op_addr, &ambient);
	  //		  VL53L1X_GetSpadNb(ToF_left.op_addr, &spad_count);
			  printf("d %hu c %hu s %hu\n\r", ToF_left.distance,
					  ToF_left.detectConfidence, ToF_left.rangeStatus);
			  VL53L1X_ClearInterrupt(ToF_left.op_addr);

		  }


		  if (motion_update) {
			  ML_MainSetMotion(&ML_MasterInstance);
			  motion_update = 0;
		  }
		  break;

	  case MAIN_TURN:
		  current_distance = ML_MasterInstance.telemetry.DISTANCE;
		  if ((current_distance - turnStartDistance) >= 200) {
			  for (uint8_t i = 0; i < sensor_count; i++) {
				  line_sensor.weights[i] = weight_straight[i];
			  }
			  branchStartDistance = ML_MasterInstance.telemetry.DISTANCE;
			  LF_state = MAIN_BRANCH_RUN;
		  }

		  if (motion_update) {
			  ML_MainSetMotion(&ML_MasterInstance);
			  motion_update = 0;
		  }
		  break;

	  case MAIN_BRANCH_RUN:
		  current_distance = ML_MasterInstance.telemetry.DISTANCE;
		  if ( (current_distance - branchStartDistance) <= 400) {
			  BASE_RPM = 300;
		  }
		  else if ((current_distance - branchStartDistance) <= 700) {
			  BASE_RPM = 400;
		  }
		  else {
			  BASE_RPM = 450;
		  }

		  if( ((current_distance - lineTrackStartDistance) >= 6000) &&
				  line_sensor_eol(&line_sensor) )
		  {
			  stop_requested = true;
		  }

		  if ( ( (current_distance - lineTrackStartDistance) >= 6800 ) ) {
			  stop_requested = true;
		  }


		  if (motion_update) {
			  ML_MainSetMotion(&ML_MasterInstance);
			  motion_update = 0;
		  }
		  break;
	  }

	  VBAT = getVBAT();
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL6;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV8;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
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

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 6;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_2;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_3;
  sConfig.Rank = ADC_REGULAR_RANK_3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_5;
  sConfig.Rank = ADC_REGULAR_RANK_4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_6;
  sConfig.Rank = ADC_REGULAR_RANK_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_7;
  sConfig.Rank = ADC_REGULAR_RANK_6;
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
  hadc2.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc2.Init.ContinuousConvMode = DISABLE;
  hadc2.Init.DiscontinuousConvMode = DISABLE;
  hadc2.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc2.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc2) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC2_Init 2 */

  /* USER CODE END ADC2_Init 2 */

}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 100000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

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

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 8-1;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 50-1;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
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
  htim2.Init.Prescaler = 72-1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 99;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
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
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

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
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
  /* DMA1_Channel2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel2_IRQn);
  /* DMA1_Channel3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel3_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel3_IRQn);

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
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, HB_Pin|ACT2_Pin|ACT1_Pin|SHUT2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, IR_Pin|SHUT2B13_Pin|SHUT1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pins : HB_Pin ACT2_Pin ACT1_Pin SHUT2_Pin */
  GPIO_InitStruct.Pin = HB_Pin|ACT2_Pin|ACT1_Pin|SHUT2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : IR_Pin SHUT2B13_Pin SHUT1_Pin */
  GPIO_InitStruct.Pin = IR_Pin|SHUT2B13_Pin|SHUT1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : INT2_Pin */
  GPIO_InitStruct.Pin = INT2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(INT2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : INT1_Pin */
  GPIO_InitStruct.Pin = INT1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(INT1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : BTN1_Pin */
  GPIO_InitStruct.Pin = BTN1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BTN1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : BTN2_Pin */
  GPIO_InitStruct.Pin = BTN2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(BTN2_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/*
 *  ========= DEBUGGING ==========
 * */
PUTCHAR_PROTOTYPE {
	HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
	return ch;
}
void debug_HB(uint16_t period) {
	static uint32_t lastTick = 0;
	if (HAL_GetTick() - lastTick >= period) {
		lastTick = HAL_GetTick();
		HAL_GPIO_TogglePin(HB_GPIO_Port, HB_Pin);
	}
}
void startupSound() {
	buzzerConfig.channel = TIM_CHANNEL_2;
	buzzerConfig.timer = &htim1;
	buzzerConfig.timerClockFreqHz = HAL_RCC_GetPCLK2Freq(); // NOTE: this should be freq of timer, not frequency of peripheral clock
	Buzzer_Init(&hbuzzer, &buzzerConfig);
	Buzzer_Start(&hbuzzer);

	const size_t songSize = sizeof(buzzer_mario_theme) / sizeof(buzzer_mario_theme[0]);
	for (size_t i = 0; i < songSize; i++) {
		Buzzer_Note(&hbuzzer, buzzer_mario_theme[i].pitch);
		HAL_Delay(buzzer_mario_theme[i].duration * 12);
	}
	Buzzer_Note(&hbuzzer, 0);
}
void line_sensor_Init(IR_array *self) {
	for (int i = 0; i < sensor_count; i++) {
		self->average_value[i] = 2048;
	}
	for (int i  = 0; i < sensor_count; i++) {
		calibrationData.maximum[i] = 0;
		calibrationData.minimum[i] = 4095;
	}
	self->calibrated = false;
}
void line_sensor_Start() {
	HAL_GPIO_WritePin(line_sensor.IRPort, line_sensor.IRPin, GPIO_PIN_SET);
	HAL_ADC_Start_DMA(&hadc1, (uint32_t*)line_sensor.raw_value, sensor_count * average_scans * 2);
}
void line_sensor_Stop() {
	HAL_GPIO_WritePin(line_sensor.IRPort, line_sensor.IRPin, GPIO_PIN_RESET);
	HAL_ADC_Stop_DMA(&hadc1);
}
void line_sensor_average(IR_array *self) {
    for (int i = 0; i < sensor_count; i++) {
        uint32_t sum = 0;

        for (int j = 0; j < average_scans; j++) {
            sum += self->raw_value[j * sensor_count + i];
        }

        self->average_value[i] = sum / average_scans;
    }
}

void line_sensor_normalize(IR_array *self) {
	for (uint8_t i = 0; i < sensor_count; i++) {
		if (self->average_value[i] < calibrationData.minimum[i]) {
			self->normalized_value[i] = 0;
		}
		else if (self->average_value[i] > calibrationData.maximum[i]) {
			self->normalized_value[i] = 1000;
		}
		else {
			self->normalized_value[i] = (self->average_value[i] - calibrationData.minimum[i])*1000/
									(calibrationData.maximum[i]- calibrationData.minimum[i]);
		}
	}
}

void line_sensor_calibrate(IR_array *self) {
	uint16_t max_sensor_values[sensor_count] = {0};
	uint16_t min_sensor_values[sensor_count];
	uint16_t present_value = 0;;

	for (int i = 0; i < sensor_count; i++) {
		min_sensor_values[i] = 4095;
	}

	for(int i = 0; i < sensor_count; i++) {
		for (int j = 0; j < 10; j++) {
			present_value = line_sensor.average_value[i];
			if (present_value > max_sensor_values[i]) {
				max_sensor_values[i] = present_value;
			}
			if (present_value < min_sensor_values[i]) {
				min_sensor_values[i] = present_value;
			}
		}

	}

	for (int i = 0; i < sensor_count; i++) {
		if (max_sensor_values[i] < calibrationData.minimum[i]) {
			calibrationData.minimum[i] = max_sensor_values[i];
		}
		if (min_sensor_values[i] > calibrationData.maximum[i]) {
			calibrationData.maximum[i] = min_sensor_values[i];
		}
	}
}
static inline float clamp_f(float val, float min, float max) {
    if (val > max) return max;
    if (val < min) return min;
    return val;
}
void LineError_To_TargetRPM(float line_error, int16_t *target_rpm_L, int16_t *target_rpm_R) {
	      linePID.P = linePID.Kp * line_error;

	      linePID.integral += line_error * DT;

	      linePID.integral = clamp_f(linePID.integral, -MAX_INTEGRAL, MAX_INTEGRAL);
	      linePID.I = linePID.Ki * linePID.integral;

	      linePID.D = linePID.Kd * ((line_error - linePID.prev_error) / DT);
	      linePID.prev_error = line_error;

	      linePID.delta_rpm = clamp_f(linePID.P + linePID.I + linePID.D, -MAX_CORRECTION, MAX_CORRECTION);

	      *target_rpm_L = (int16_t)clamp_f(BASE_RPM + linePID.delta_rpm, MIN_RPM, MAX_RPM);
	      *target_rpm_R = (int16_t)clamp_f(BASE_RPM - linePID.delta_rpm, MIN_RPM, MAX_RPM);
}
float getLinePosition(IR_array *self) {
	float sum_value = 0;
	float sum_weighted = 0;
	float linePosition = 0;

	for (int i = 0; i < sensor_count; i++) {
		sum_weighted += self->normalized_value[i] * self->weights[i];
	}

	for(int i = 0; i < sensor_count; i++) {
		sum_value += self->normalized_value[i];
	}
	if (sum_value > 0.01) {
		linePosition = (float)(sum_weighted / (sum_value * 10.0f));
	}

	return linePosition;
}

uint8_t getVBAT() {
	uint16_t value_adc;
	HAL_ADC_Start(&hadc2);
	if (HAL_ADC_PollForConversion(&hadc2, 10) == HAL_OK) {
	    value_adc = HAL_ADC_GetValue(&hadc2);
	}

	return (uint8_t)(value_adc * VBAT_divider);
}
/*
 *  ========= ToF Sensor Routines ==========
 * */
void tofSensorRoutine(uint16_t dev, uint8_t newDev, GPIO_TypeDef* shutPort, uint16_t shutPin) {
	dbg_printf("TOF SENSOR ROUTINE\n");
	uint8_t tofBootState = 0;
	uint8_t Timeout = 0;

	HAL_GPIO_WritePin(shutPort, shutPin, GPIO_PIN_RESET); // Power cycling the sensor to reset address
	HAL_Delay(2);
	HAL_GPIO_WritePin(shutPort, shutPin, GPIO_PIN_SET);

	dbg_printf("Checking boot state\n");
	while(tofBootState == 0) {
		VL53L1X_status = VL53L1X_BootState(dev, &tofBootState);
		Timeout++;
		if (Timeout >= 200) {
			dbg_printf("Sensor not booting\n");
			Error_Handler();
			}
		HAL_Delay(2);
		}
	dbg_printf("Sensor booted\n");

	/* Initialize sensor */
	VL53L1X_status = VL53L1X_SensorInit(dev);
	dbg_printf("Sensor initialization status: 0x%x\n", VL53L1X_status);
	if (dev != newDev) {
		dbg_printf("Changing address to 0x%x\n", newDev);
		VL53L1X_status = VL53L1X_SetI2CAddress(dev, newDev);
		dbg_printf("Set I2C Address status: 0x%x\n", VL53L1X_status);
		}
	HAL_Delay(10);

	/* Modify default configurations */
	VL53L1X_status = VL53L1X_SetDistanceMode(newDev, 1);
	dbg_printf("Set Distance Mode status: 0x%x\n", VL53L1X_status);
	VL53L1X_status = VL53L1X_SetTimingBudgetInMs(newDev, 33);
	dbg_printf("Set timing budget status: 0x%x\n", VL53L1X_status);
	VL53L1X_status = VL53L1X_SetInterMeasurementInMs(newDev, 33);
	dbg_printf("Set InterMeasurement status: 0x%x\n", VL53L1X_status);

	VL53L1X_status = VL53L1X_SetROI(newDev, 4, 8);
	dbg_printf("Set ROI status: 0x%x\n", VL53L1X_status);
	VL53L1X_SetROICenter(newDev, 179);
	VL53L1X_SetSignalThreshold(newDev, 256);
	dbg_printf("Set SigThresh status: 0x%x\n", VL53L1X_status);

//	VL53L1X_status = VL53L1X_SetDistanceThreshold(dev, 700, 800, 3, 0);
//	dbg_printf("Set threshold status: 0x%x\n", VL53L1X_status);
	//status = VL53L1X_SetOffset(tof1, 0);
	dbg_printf("Sensor routine done\n");
	return;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *TIM) {
	if (TIM->Instance == TIM2) {
//	ML_MainConnectionUpdate(&ML_MasterInstance.connection, HAL_GetTick());
		switch (LF_state)
		{
			case MAIN_CALIBRATE:
				break;
			case MAIN_OBJECT_SCAN:
			case MAIN_RUN:
			case MAIN_TURN:
			case MAIN_BRANCH_RUN:
				motion_update = 1;
				line_sensor_normalize(&line_sensor);
				test_linePos = getLinePosition(&line_sensor);
				LineError_To_TargetRPM(test_linePos, &target_rpm_R, &target_rpm_L);
				ML_MasterInstance.command.ML_Left_Velocity = target_rpm_L;
				ML_MasterInstance.command.ML_Right_Velocity = target_rpm_R;
				break;
			default:
				break;
		}

	}

}
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc) {
	if (hadc->Instance == ADC1)
		line_sensor_average(&line_sensor);
}
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) {
	if (hadc->Instance == ADC1)
		line_sensor_average(&line_sensor);
}
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if(GPIO_Pin == BTN2_Pin) {
	  stop_requested = true;
  }

}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
	rx_count++;
    if (huart->Instance == USART1) {
        if (rx_byte == '\n') {
            rx_buffer[rx_index] = '\0';
            float kp, ki, kd;
            if (sscanf(rx_buffer, "%f,%f,%f",
                       &kp, &ki, &kd) == 3) {
                linePID.Kp = kp;
                linePID.Ki = ki;
                linePID.Kd = kd;
            }

            rx_index = 0;
        }
        else if (rx_index < sizeof(rx_buffer) - 1) {
            rx_buffer[rx_index++] = rx_byte;
        }
        rx_status = HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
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
	  HAL_GPIO_TogglePin(HB_GPIO_Port, HB_Pin);
	  HAL_Delay(200);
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
