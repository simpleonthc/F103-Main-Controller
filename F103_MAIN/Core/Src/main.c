/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  * @programmer     : lmaoPkk
  ******************************************************************************
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "adc.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdbool.h>
#include "Debug.h"
#include "VL53L1X_api.h"
#include "MOTOR_Link.h"
#include "LINE_FOLLOWER.h"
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
	GPIO_TypeDef *shutPort;
	uint16_t shutPin;
	GPIO_TypeDef *intPort;
	uint16_t intPin;
	VL53L1X_ERROR status;

	uint16_t distance;
	uint8_t rangeStatus;
	uint8_t rangeDataReady;
	uint8_t detectConfidence;
	bool objectDetected;

	uint8_t roicenter;
}ToF_sensor;

typedef struct {
	float Kp;
	float Ki;
	float Kd;
	float integral;
	float prev_error;
	volatile float P;
	volatile float I;
	volatile float D;
	float prev_D;
	volatile float alpha;
	float filtered_D;
	float delta_rpm;
}linePID_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define rx_buff_size    10
#define line_sensor_dt  20
#define MAX_RPM         620.0f
#define MIN_RPM         0.0f
#define PID_DT          0.020f   // MUST match TIM2 interrupt period in seconds (e.g., 10ms = 0.010f)
#define MAX_CORRECTION  180.0f
#define MAX_INTEGRAL    100.0f
#define TRIM_RATIO      2.0f

#define BASE_SPEED      350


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

/* USER CODE BEGIN PV */
volatile main_state LF_state;
volatile uint16_t BASE_RPM = 0;
volatile uint16_t LF_RPM, LF_ACCEL = 0;
uint32_t telemetry_timing = 0;
bool enableMotion = false;
uint8_t stop_reason = 0;
uint32_t calibration_timing = 0;
bool calibration_started = false;
int32_t lineTrackStartDistance;
int32_t objectDetectDistance;
int32_t turnStartDistance;
int32_t branchStartDistance;
volatile bool pidRst_requested = false;

volatile float STRAIGHT_KP = 6.5;
volatile float CURVE_KP    = 6.5;

const int16_t weight_straight[sensor_count] = {-300, -180, -60, 60, 180, 300};
volatile bool stop_requested = false;
// TICK COUNTER
//uint32_t calibration_timing;

// BUZZER
Buzzer_HandleTypeDef hbuzzer;

// VL53L1X TOF SENSOR
uint32_t tof_poll_tick = 0;
bool tof_poll_side = false;
ToF_sensor ToF_left = {
		.init_addr  = 0x52,
		.op_addr    = 0x52,
		.shutPort   = SHUT1_GPIO_Port,
		.shutPin    = SHUT1_Pin,
		.intPort    = INT1_GPIO_Port,
		.intPin     = INT1_Pin,
		.roicenter  = 179
};
ToF_sensor ToF_right = {
		.init_addr   = 0x52,
		.op_addr     = 0x54,
		.shutPort    = SHUT2_GPIO_Port,
		.shutPin     = SHUT2_Pin,
		.intPort     = INT2_GPIO_Port,
		.intPin      = INT2_Pin,
		.roicenter   = 211
};

VL53L1X_ERROR VL53L1X_status;

uint16_t tofsignal;
uint16_t ambient;
uint16_t spad_count;

// LINE SENSOR
IR_array line_sensor = {
		.hadc          = &hadc1,
		.IRPort        = IR_GPIO_Port,
		.IRPin         = IR_Pin,
		.raw_value     = {0},
		.average_value = {0},
		.weights       = {0},
		.calibrated    = false
};

float linePosition;

// BATTERY MONITORING
const float VBAT_divider = 102.67f / 4095.0f;// Conversion ratio, w/10x real voltage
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
ML_UARTInterface ML_MainUART = {.huart = &huart3, .tx_flag = 1};
ML_ProcessRX rxInstance = {0};

volatile uint8_t motion_update = 0;

// BLE DEBUGGING
uint8_t rx_byte;
char rx_buffer[64];
uint8_t rx_index = 0;
volatile HAL_StatusTypeDef rx_status;
volatile uint32_t rx_count = 0;

// LINE FOLLOWING CONTROLLER
linePID_t linePID = { .Kp       = 5.0f,
					.Ki         = 0.0f,
					.Kd         = 0.45f,
					.integral   = 0.0f,
					.prev_error = 0.0f,
					.prev_D     = 0.0f,
					.alpha      = 0.75f };
int16_t target_rpm_L;
int16_t target_rpm_R;

// Execution time validation
volatile uint32_t exec_cycles = 0;
volatile uint32_t exec_cycles_max = 0;

volatile float exec_time_us = 0;
volatile float exec_time_max_us = 0;

uint32_t prev_tick = 0;
uint8_t jitter_initialized = 0;

volatile uint32_t period_cycles = 0;
volatile float period_us = 0;
volatile float jitter_us = 0;

volatile float jitter_min_us = 0;
volatile float jitter_max_us = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void debug_HB(uint16_t period);
void tofSensorRoutine(uint16_t dev, uint8_t newDev, GPIO_TypeDef* shutPort, uint16_t shutPin, uint8_t roicenter);
uint8_t getVBAT();
void startupSound();
static inline float clamp_f(float val, float min, float max);
void LineError_To_TargetRPM(float line_error, int16_t *target_rpm_L, int16_t *target_rpm_R);
bool mainCalibrateSequence();
void object_detection(ToF_sensor *self);
void velocityRamp(volatile uint16_t *current_setpoint,
		uint16_t target, uint16_t rate, float dt_ms) {

	uint16_t step = (uint16_t)(rate * dt_ms / 1000.0f);
	if ((*current_setpoint + step) < target) {
		*current_setpoint += step;
	}
	else if ((*current_setpoint - step) > target){
		*current_setpoint -= step;
	}
	else {
		*current_setpoint = target;
	}

}
void DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void tof_update(ToF_sensor *self) {
//	VL53L1X_CheckForDataReady(self->op_addr, &self->rangeDataReady);
	GPIO_PinState intpin = HAL_GPIO_ReadPin(self->intPort, self->intPin);
	if (intpin == GPIO_PIN_RESET) {
		VL53L1X_GetRangeStatus(self->op_addr, &self->rangeStatus);
		VL53L1X_GetDistance(self->op_addr, &self->distance);
		object_detection(self);

		VL53L1X_ClearInterrupt(self->op_addr);
	}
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
  DWT_Init();
  //ToF sensors intialization
  // Start UART for BLE
  rx_status = HAL_UART_Receive_IT(&huart1, &rx_byte, 1);

  HAL_GPIO_WritePin(ToF_left.shutPort, ToF_left.shutPin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(ToF_right.shutPort, ToF_right.shutPin, GPIO_PIN_RESET);
  HAL_Delay(10);

  tofSensorRoutine(ToF_right.init_addr,
  		  	  	   ToF_right.op_addr,
  				   ToF_right.shutPort,
  				   ToF_right.shutPin,
				   ToF_right.roicenter);
  HAL_Delay(10);
  tofSensorRoutine(ToF_left.init_addr,
		  	  	   ToF_left.op_addr,
				   ToF_left.shutPort,
				   ToF_left.shutPin,
				   ToF_left.roicenter);

  // ADC START
  dbg_printf("IR SENSOR INITIALIZATION\n\r");
  HAL_ADCEx_Calibration_Start(line_sensor.hadc);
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

  LF_state = MAIN_STANDBY;

//  startupSound();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  int32_t current_distance;
	  exec_time_us = exec_cycles / 72.0f;
	  exec_time_max_us = exec_cycles_max / 72.0f;

	  if (period_cycles != 0)
	  {
	      period_us = period_cycles / 72.0f;

	      jitter_us = period_us - 20000.0f;

	      if (jitter_us > jitter_max_us)
	          jitter_max_us = jitter_us;

	      if (jitter_us < jitter_min_us)
	          jitter_min_us = jitter_us;
	  }
//	  printf("%lu\r\n", ML_MasterInstance.telemetry.DISTANCE);
	  if (stop_requested == true) {
		  stop_requested = false;
		  LF_state = MAIN_STOP;
	  }

	switch (LF_state)
	{
	  case MAIN_INITIALIZATION:
		  break;

	  case MAIN_STOP:
		  enableMotion = false;
		  BASE_RPM = 0;
		  LF_RPM = 0;
		  ML_MasterInstance.command.ML_Left_Velocity = 0;
		  ML_MasterInstance.command.ML_Right_Velocity = 0;
		  while (ML_MainSetMotion(&ML_MasterInstance) != ML_OK){}
		  line_sensor_Stop(&line_sensor);
		  line_sensor_Init(&line_sensor);
		  for (uint8_t i = 0; i < sensor_count; i++) {
			  line_sensor.weights[i] = weight_straight[i];
		  }

		  lineTrackStartDistance = 0;
		  ToF_left.detectConfidence = 0;
		  ToF_left.objectDetected = false;

		  ToF_right.detectConfidence = 0;
		  ToF_right.objectDetected = false;
		  VL53L1X_StopRanging(ToF_left.op_addr);
		  VL53L1X_StopRanging(ToF_right.op_addr);
		  LF_state = MAIN_STANDBY;
		  break;

	  case MAIN_STANDBY:
		  if (HAL_GPIO_ReadPin(BTN1_GPIO_Port, BTN1_Pin) == GPIO_PIN_SET) {
			  calibration_started = false;
			  calibration_timing = HAL_GetTick();
			  LF_state = MAIN_CALIBRATE;
		  }
		  debug_HB(200);
		  break;

	  case MAIN_CALIBRATE:
		  enableMotion = true;
		  if (mainCalibrateSequence() == true) {

			  LF_state = MAIN_READY;
		  }

		  break;

	  case MAIN_READY:
		  enableMotion = true;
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
			  ML_MasterInstance.command.ML_Left_Acceleration = 1000;
			  ML_MasterInstance.command.ML_Right_Acceleration = 1000;
			  HAL_Delay(500);
			  LF_state = MAIN_RUN;
		  }
		  break;

	  case MAIN_RUN:
		  enableMotion = true;

		  current_distance = ML_MasterInstance.telemetry.DISTANCE;
		  if ((current_distance - lineTrackStartDistance) <= 1900) {
			  LF_ACCEL = 800;
			  LF_RPM = 400;
			  linePID.Kp = STRAIGHT_KP;
		  }
		  else if ((current_distance - lineTrackStartDistance) <= 3900) {
			  LF_ACCEL = 800;
			  LF_RPM = 320;
			  linePID.Kp = CURVE_KP;
		  }
		  else {
			  linePID.Kp = STRAIGHT_KP;
			  LF_ACCEL = 1000;
			  LF_RPM = 250;

			  // Reset left sensor detection
			  ToF_left.rangeStatus = 0;
			  ToF_left.rangeDataReady = 0;
			  ToF_left.detectConfidence = 0;
			  ToF_left.objectDetected = false;

			  // Reset right sensor detection
			  ToF_right.rangeStatus = 0;
			  ToF_right.rangeDataReady = 0;
			  ToF_right.detectConfidence = 0;
			  ToF_right.objectDetected = false;

			  objectDetectDistance = ML_MasterInstance.telemetry.DISTANCE;

			  if (VL53L1X_StartRanging(ToF_left.op_addr) == 0 ) {
				  printf("L ok\n");
			  }
			  if (VL53L1X_StartRanging(ToF_right.op_addr) == 0 ) {
				  printf("R ok\n");
			  }
			  LF_state = MAIN_OBJECT_SCAN;
		  }

		  break;

	  case MAIN_OBJECT_SCAN:
		  enableMotion = true;
		  current_distance = ML_MasterInstance.telemetry.DISTANCE;

		  if (HAL_GetTick() - tof_poll_tick >= 2)
		  {
		      tof_poll_tick = HAL_GetTick();

		      if (tof_poll_side == false)
		          tof_update(&ToF_left);
		      else
		          tof_update(&ToF_right);

		      tof_poll_side = !tof_poll_side;
//		      tof_update(&ToF_left);
//		      tof_update(&ToF_right);
		  }

		  if ((current_distance - objectDetectDistance) >= 250) {
			  if (ToF_left.objectDetected == true && ToF_right.objectDetected == true) {
				  stop_requested = true;
				  printf("Blocked\n");
				  break;
			  }

			  if (ToF_left.objectDetected == true) {
				  for (uint8_t i = 0; i < sensor_count / 2; i++) {
					  line_sensor.weights[i] = weight_straight[i] * TRIM_RATIO;
				  }
				  pidRst_requested = true;
				  turnStartDistance = ML_MasterInstance.telemetry.DISTANCE;
				  LF_state = MAIN_TURN;

			  }
			  else {
				  for (uint8_t i = sensor_count / 2; i < sensor_count; i++) {
					  line_sensor.weights[i] = weight_straight[i] * TRIM_RATIO;
				  }
				  pidRst_requested = true;
				  turnStartDistance = ML_MasterInstance.telemetry.DISTANCE;
				  LF_state = MAIN_TURN;
			  }

//			  VL53L1X_GetSignalRate(ToF_left.op_addr, &tofsignal);
//			  VL53L1X_GetAmbientRate(ToF_left.op_addr, &ambient);
////	  		  VL53L1X_GetSpadNb(ToF_left.op_addr, &spad_count);
//			  printf("d %hu c %hu s %hu\n\r", ToF_left.distance,
//					  ToF_left.detectConfidence, ToF_left.rangeStatus);

		  }

		  break;

	  case MAIN_TURN:
		  enableMotion = true;
		  current_distance = ML_MasterInstance.telemetry.DISTANCE;
		  if ((current_distance - turnStartDistance) >= 200) {
			  for (uint8_t i = 0; i < sensor_count; i++) {
				  line_sensor.weights[i] = weight_straight[i];
			  }
			  pidRst_requested = true;
			  branchStartDistance = ML_MasterInstance.telemetry.DISTANCE;
			  LF_state = MAIN_BRANCH_RUN;
		  }

		  break;

	  case MAIN_BRANCH_RUN:
		  enableMotion = true;
		  current_distance = ML_MasterInstance.telemetry.DISTANCE;
		  if ( (current_distance - branchStartDistance) <= 700) {
			  LF_ACCEL = 800;
			  LF_RPM = 300;
		  }

		  else {
			  LF_ACCEL = 800;
			  LF_RPM = 350;
		  }
		  if((current_distance - branchStartDistance) >= 2000) {
			  LF_ACCEL = 600;
			  LF_RPM = 0;
		  }

		  if( ((current_distance - branchStartDistance) >= 1000) && line_sensor_eol(&line_sensor) ) {
			  stop_requested = true;
			  printf("EOL\r\n");
		  }

		  if ( ( (current_distance - branchStartDistance) >= 2200 ) ) {
			  stop_requested = true;
			  printf("LIMIT\r\n");
		  }

		  break;
	  }


	if (enableMotion && motion_update)
	{
	    ML_Main snapshot = {0};
	    uint32_t primask = __get_PRIMASK();
	    __disable_irq();
	    snapshot.command = ML_MasterInstance.command;
	    motion_update = 0;

	    __set_PRIMASK(primask);

	    if (ML_MainSetMotion(&snapshot) != ML_OK)
	    {
	        motion_update = 1;
	    }
	}

//	if ((HAL_GetTick() - telemetry_timing) >= 2000) {
//	  VBAT = getVBAT();
//	  printf("Bat: %uV %uV\n", VBAT, ML_MasterInstance.telemetry.VBAT);
//	  telemetry_timing = HAL_GetTick();
//	}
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

static inline float clamp_f(float val, float min, float max) {
    if (val > max) return max;
    if (val < min) return min;
    return val;
}
void LineError_To_TargetRPM(float line_error, int16_t *target_rpm_L, int16_t *target_rpm_R) {
	  linePID.P = linePID.Kp * line_error;

	  linePID.integral += line_error * PID_DT;

	  linePID.integral = clamp_f(linePID.integral, -MAX_INTEGRAL, MAX_INTEGRAL);
	  linePID.I = linePID.Ki * linePID.integral;

	  linePID.D = linePID.Kd * ((line_error - linePID.prev_error) / PID_DT);
	  linePID.prev_error = line_error;

	  linePID.filtered_D = linePID.D * (1-linePID.alpha) + linePID.prev_D * (linePID.alpha);
	  linePID.prev_D = linePID.filtered_D;

	  linePID.delta_rpm = clamp_f(linePID.P + linePID.I + linePID.filtered_D, -MAX_CORRECTION, MAX_CORRECTION);

	  *target_rpm_L = (int16_t)clamp_f(BASE_RPM + linePID.delta_rpm, MIN_RPM, MAX_RPM);
	  *target_rpm_R = (int16_t)clamp_f(BASE_RPM - linePID.delta_rpm, MIN_RPM, MAX_RPM);
}


uint8_t getVBAT() {
	uint16_t value_adc = 0;
	HAL_ADC_Start(&hadc2);
	if (HAL_ADC_PollForConversion(&hadc2, 10) == HAL_OK) {
	    value_adc = HAL_ADC_GetValue(&hadc2);
	}

	return (uint8_t)(value_adc * VBAT_divider);
}
/*
 *  ========= ToF Sensor Routines ==========
 * */
void tofSensorRoutine(uint16_t dev, uint8_t newDev, GPIO_TypeDef* shutPort, uint16_t shutPin, uint8_t roicenter) {
	dbg_printf("TOF SENSOR ROUTINE\n");
	uint8_t tofBootState = 0;
	uint8_t Timeout = 0;

	HAL_GPIO_WritePin(shutPort, shutPin, GPIO_PIN_RESET); // Power cycling the sensor to reset address
	HAL_Delay(10);
	HAL_GPIO_WritePin(shutPort, shutPin, GPIO_PIN_SET);
	HAL_Delay(10);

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
	VL53L1X_status = VL53L1X_SetInterMeasurementInMs(newDev, 40);
	dbg_printf("Set InterMeasurement status: 0x%x\n", VL53L1X_status);
	VL53L1X_status = VL53L1X_SetInterruptPolarity(newDev, 0);
	dbg_printf("Set interrupt status: 0x%x\n", VL53L1X_status);

	VL53L1X_status = VL53L1X_SetROI(newDev, 4, 8);
	dbg_printf("Set ROI status: 0x%x\n", VL53L1X_status);
	VL53L1X_status = VL53L1X_SetROICenter(newDev, roicenter);
	dbg_printf("Set ROI center: 0x%x\n", VL53L1X_status);
	VL53L1X_status = VL53L1X_SetSignalThreshold(newDev, 256);
	dbg_printf("Set SigThresh status: 0x%x\n", VL53L1X_status);

//	VL53L1X_status = VL53L1X_SetDistanceThreshold(dev, 700, 800, 3, 0);
//	dbg_printf("Set threshold status: 0x%x\n", VL53L1X_status);
	//status = VL53L1X_SetOffset(tof1, 0);
	dbg_printf("Sensor routine done\n");
	return;
}

bool mainCalibrateSequence() {
	uint32_t now = HAL_GetTick();
	if(calibration_started == false) {
		if ((now - calibration_timing) < 500) {
			return false;
		}
		line_sensor_Start(&line_sensor);
		calibration_timing = HAL_GetTick();
		now = calibration_timing;
		calibration_started = true;
	}

	  line_sensor_calibrate(&line_sensor);
	  if ((now - calibration_timing) < 300){
		  ML_MasterInstance.command.ML_Left_Velocity = 150;
		  ML_MasterInstance.command.ML_Right_Velocity = -150;
		  ML_MasterInstance.command.ML_Left_Acceleration = 10000;
		  ML_MasterInstance.command.ML_Right_Acceleration = 10000;

	  }
	  else if ((now - calibration_timing) < 600){
		  ML_MasterInstance.command.ML_Left_Velocity = 0;
		  ML_MasterInstance.command.ML_Right_Velocity = 0;

	  }
	  else if ((now - calibration_timing) < 1200){
		  ML_MasterInstance.command.ML_Left_Velocity = -150;
		  ML_MasterInstance.command.ML_Right_Velocity = 150;

	  }
	  else if ((now - calibration_timing) < 1800){
		  ML_MasterInstance.command.ML_Left_Velocity = 0;
		  ML_MasterInstance.command.ML_Right_Velocity = 0;

		  }
	  else if ((now - calibration_timing) < 2100) {
		  ML_MasterInstance.command.ML_Left_Velocity = 150;
		  ML_MasterInstance.command.ML_Right_Velocity = -150;

	  }
	  else {
		  ML_MasterInstance.command.ML_Left_Velocity = 0;
		  ML_MasterInstance.command.ML_Right_Velocity = 0;
		  if (ML_MainSetMotion(&ML_MasterInstance) == ML_OK) {
			  calibration_started = false;
			  return true;
		  }
	  }
	  return false;
}

void object_detection(ToF_sensor *self) {
    if ((self->rangeStatus == 0 || self->rangeStatus == 1 )&&
    		self->distance>= 700 && self->distance <= 1000)
    {
        if (self->detectConfidence < 5)
            self->detectConfidence++;
    }

    if (self->detectConfidence >= 3) {
    	self->objectDetected = true;
    }

}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *TIM) {

	if (TIM->Instance == TIM2) {
		uint32_t start = DWT->CYCCNT;
//	ML_MainConnectionUpdate(&ML_MasterInstance.connection, HAL_GetTick());
		if (jitter_initialized)
		    {
		        period_cycles = start - prev_tick;
		    }

		prev_tick = start;
		jitter_initialized = 1;

		switch (LF_state)
		{
		case MAIN_CALIBRATE:
			motion_update = 1;
			break;
		case MAIN_OBJECT_SCAN:
		case MAIN_RUN:
		case MAIN_TURN:
		case MAIN_BRANCH_RUN:
			motion_update = 1;
			line_sensor_normalize(&line_sensor);
			linePosition = getLinePosition(&line_sensor);
			  if (pidRst_requested == true) {
				  linePID.D = 0;
				  linePID.prev_D = 0;
				  linePID.I = 0;
				  linePID.integral = 0;
				  linePID.prev_error = linePosition;
				  pidRst_requested = false;
			  }
			velocityRamp(&BASE_RPM, LF_RPM, LF_ACCEL, line_sensor_dt);
			LineError_To_TargetRPM(linePosition, &target_rpm_R, &target_rpm_L);
//				printf("%lu,%.2f,%.0f\r\n",HAL_GetTick(), linePosition, linePID.delta_rpm);
			ML_MasterInstance.command.ML_Left_Velocity = target_rpm_L;
			ML_MasterInstance.command.ML_Right_Velocity = target_rpm_R;
			break;
		}

		exec_cycles = DWT->CYCCNT - start;

		if (exec_cycles > exec_cycles_max)
		{
			exec_cycles_max = exec_cycles;
		}

	}

}
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc) {
	if (hadc->Instance == line_sensor.hadc->Instance)
		line_sensor_average(&line_sensor, 0);
}
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) {
	if (hadc->Instance == line_sensor.hadc->Instance)
		line_sensor_average(&line_sensor, 48);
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
            float kp, ki, kd, alpha, ckp;
            if (sscanf(rx_buffer, "%f,%f,%f,%f,%f",
                       &kp, &ki, &kd, &alpha, &ckp) == 5) {
                STRAIGHT_KP = kp;
                linePID.Ki = ki;
                linePID.Kd = kd;
                linePID.alpha = alpha;
                CURVE_KP   = ckp;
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
