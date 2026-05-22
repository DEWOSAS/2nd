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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
	// --- Header ของ micro-ROS ---
	#include "FreeRTOS.h"
	#include "queue.h"

	#include <rcl/rcl.h>
	#include <rcl/error_handling.h>
	#include <rclc/rclc.h>
	#include <rclc/executor.h>

	#include <cust_msgs/msg/cust_cmd_vel.h>
	#include <cust_msgs/msg/cust_odom.h>

	#include <uxr/client/transport.h>
	#include <rmw_microxrcedds_c/config.h>
	#include <rmw_microros/rmw_microros.h>

	#include <stdlib.h>
	#include <math.h>
	#include <stdio.h>

	#include <trajectory_msgs/msg/joint_trajectory.h>
	#include <sensor_msgs/msg/joint_state.h>
	#include <sensor_msgs/msg/battery_state.h>
	#include <rosidl_runtime_c/string_functions.h>

	#include <std_msgs/msg/int32.h>

	#include <std_msgs/msg/float32.h>

	#include <nav_msgs/msg/odometry.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
	#include <sys/time.h>

	// ฟังก์ชันนี้จะถูกเรียกโดย Standard Library เมื่อต้องการทราบเวลา
	int _gettimeofday(struct timeval *tv, void *tzvp) {
		(void)tzvp; // ไม่ใช้งาน timezone

		if (tv) {
			// ดึงค่า Milliseconds จาก STM32 HAL
			uint32_t tick = HAL_GetTick();

			tv->tv_sec = tick / 1000;               // วินาที
			tv->tv_usec = (tick % 1000) * 1000;     // ไมโครวินาที
		}
		return 0;
	}
	typedef struct {
		float x;
		float y;
	} Pose_t;

	typedef struct {

		Pose_t pose;
		float theta;
		float linear_x;
		float angular_z;
	} Odometry_t;

	typedef struct {
		float linear_x;
		float angular_z;
	} CmdVel_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
	#define WHEEL_RADIUS    0.078f
	#define WHEEL_BASE      0.455
	#define TICKS_PER_REV   1440.0f
	#define ENC_MAX         65536

	#define GYRO_SCALE 1.0f

	// LSM6DSO16IS Registers & Constants
	#define LSM_REG_WHO_AM_I    0x0F
	#define LSM_REG_CTRL1_XL    0x10
	#define LSM_REG_CTRL2_G     0x11
	#define LSM_REG_CTRL3_C     0x12
	#define LSM_REG_OUTX_L_G    0x22
	#define LSM_REG_OUTX_L_A    0x6C
	#define LA_SENSITIVITY      0.000061f
	#define G_SENSITIVITY       0.0175f
	#define DEG_TO_RAD          0.0174532925f

	#define CS_PORT             GPIOE
	#define CS_PIN              GPIO_PIN_4

	/* ================== MOTOR PIN DEFINES ================== */
	#define DIR_PORT   GPIOE
	#define DIR_PIN_L  GPIO_PIN_10
	#define DIR_PIN_R  GPIO_PIN_11

	// --- Speed PID Variables ---
	#define MAX_SPEED_MS 3.3f//4.088f  // ความเร็วสูงสุดเชิงกล (ใช้เทียบลักษณะทางกายภาพ) 2 * pi * wheel_radius

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
	#define RCLSOFTCHECK(fn) if (fn!= RCL_RET_OK){};
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

DAC_HandleTypeDef hdac;

SPI_HandleTypeDef hspi4;

TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim6;

UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart3_rx;
DMA_HandleTypeDef hdma_usart3_tx;

PCD_HandleTypeDef hpcd_USB_OTG_FS;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 2048 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* USER CODE BEGIN PV */
	osThreadId_t imuTaskHandle;
	const osThreadAttr_t imuTask_attributes = {
	  .name = "imuTask", .stack_size = 512 * 4, .priority = (osPriority_t) osPriorityAboveNormal,
	};

	osThreadId_t encoderTaskHandle;
	const osThreadAttr_t encoderTask_attributes = {
	  .name = "encoderTask", .stack_size = 256 * 4, .priority = (osPriority_t) osPriorityNormal,
	};

	osThreadId_t motorTaskHandle;
	const osThreadAttr_t motorTask_attributes = {
	  .name = "motorTask", .stack_size = 256 * 4, .priority = (osPriority_t) osPriorityNormal,
	};
	rclc_support_t support;
	rcl_allocator_t allocator;
	rclc_executor_t executor;
	rcl_node_t node;
	rcl_init_options_t init_options;

	rcl_publisher_t odom_publisher;


	rcl_subscription_t cmd_vel_subscriber;

	cust_msgs__msg__CustOdom latest_odom;
	cust_msgs__msg__CustCmdVel cust_cmd_vel_msg;

	rcl_publisher_t imu_status_publisher;
	std_msgs__msg__Int32 imu_status_msg;
	int8_t imu_connection_status = 0;

	rcl_publisher_t left_vel_publisher;
	rcl_publisher_t right_vel_publisher;
	std_msgs__msg__Float32 left_vel_msg;
	std_msgs__msg__Float32 right_vel_msg;

	float RAMP_TIME_SEC = 0.05f;

	// ตัวแปรเป้าหมายที่รับมาจาก Custom Topic
	float target_linear_x = 0.0f;
	float target_angular_z = 0.0f;

	static float yaw_imu = 0.0f;

	// ความเร็วปัจจุบันที่ค่อยๆ ไต่ระดับ (ใช้ส่งไป DAC)
	float current_ramp_v = 0.0f;
	float current_ramp_w = 0.0f;
	const char * node_name = "Pika_car";
	const char * namespace = "uros";

	bool send_vel = 0;

	float delta_theta = 0;
	float delta_x = 0;
	float delta_y = 0;

	const float MAX_SPEED_LIMIT = 1.5f;
	const float MAX_ACCEL = 0.5f;
	const float Kp_v = 0.32825f; // 0.1
	const float Ki_v = 0.3f; // 0.3

	float gyro_z_bias = 0.0f;

	float base_vel = 0.0f, turn_vel = 0.0f;
	float actual_vel_L = 0.0f, actual_vel_R = 0.0f;
	float err_v_L = 0.0f, prev_err_v_L = 0.0f, int_v_L = 0.0f;
	float err_v_R = 0.0f, prev_err_v_R = 0.0f, int_v_R = 0.0f;

	static float P[3][3] = {
	    {0.1f, 0, 0},
	    {0, 0.1f, 0},
	    {0, 0, 0.1f}
	};

	float int_v_L_raw = 0.0f;
	float debug_out_L_raw = 0.0f;      // w/o anti-windup (สำหรับแกน Y)
	float debug_out_L_limited = 0.0f;  // w/ anti-windup (สำหรับแกน X)

	float int_v_R_raw = 0.0f;
	float debug_out_R_raw = 0.0f;      // w/o anti-windup (สำหรับ angular_z)
	float debug_out_R_limited = 0.0f;  // w/ anti-windup (สำหรับ linear_x)

	#define Q_POS 0.002f
	#define Q_TH  0.1f//0.005f
	#define R_YAW 0.01f//0.2f

	float debug_gyro_z = 0.0f;

	uint8_t rx_char;

	char MSG[300];
	float current_speed_L = 0.0, current_speed_R = 0.0;
	float target_speed_L = 0.0, target_speed_R = 0.0;
	float ramp_step = 20.0;

	float Kp_yaw = 5.0f;
	float Ki_yaw = 0.0f;
    float yaw_integral = 0.0f;
    float previous_yaw_error = 0.0f;
    float target_theta = 0.0f;
	uint8_t is_closed_loop_active = 0;
	uint32_t last_timer_tick = 0;
	uint32_t last_print_tick = 0;

	// --- IMU Variables ---
	uint8_t imu_raw[12];
	int16_t ax_raw, ay_raw, az_raw, gx_raw, gy_raw, gz_raw;
	float ax_g, ay_g, az_g, gx_rad, gy_rad, gz_rad;
	float roll, pitch, yaw;

	volatile Odometry_t odom = {0};
	static uint16_t TH1_old = 0, TH2_old = 0;
	volatile int32_t Encoder1 = 0, Encoder2 = 0;

	rcl_timer_t timer;
	const unsigned int timer_period = RCL_MS_TO_NS(50); // ตั้งเวลา 100ms (10Hz)
	const int timeout_ms = 1000;

	uint16_t global_pwm_L = 0;
	uint16_t global_pwm_R = 0;

	QueueHandle_t cmdVelQueue;
	QueueHandle_t odomQueue;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USB_OTG_FS_PCD_Init(void);
static void MX_SPI4_Init(void);
static void MX_DAC_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM6_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */
	// Motor Functions
	void Motor_SetAnalog(uint16_t value_L, uint16_t value_R);
	//void Motor_Control(char cmd);
	void Motor_Update_Ramping(void);
	void Motor_Dir_Init (void);

	void Speed_PID_Control(float sp_L, float sp_R, float dt, float *out_L, float *out_R);

	// IMU & Odom Functions
	void LSM_Init(void);
	void LSM_Write(uint8_t reg, uint8_t value);
	void LSM_Read(uint8_t reg, uint8_t* data, uint16_t len);
	void LSM_GetData(void);
	void LSM_Calculate(void);
	void LSM_Print(void);
	void Encoder_update(void);
	void IMUTask(void *argument);
	void EncoderTask(void *argument);
	void MotorControlTask(void *argument);
	void timer_callback(rcl_timer_t *timer, int64_t last_call_time);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
	void timer_callback(rcl_timer_t *timer, int64_t last_call_time) {
		if (timer != NULL) {
			latest_odom.x = roundf(odom.pose.x * 100.0f) / 100.0f;
			latest_odom.y = roundf(odom.pose.y * 100.0f) / 100.0f;


			latest_odom.theta = odom.theta;
			latest_odom.linear_x = roundf(odom.linear_x * 100.0f) / 100.0f;//odom.linear_x;
			latest_odom.angular_z = roundf(odom.angular_z * 100.0f) / 100.0f;//odom.angular_z;

			left_vel_msg.data = (float)actual_vel_L;
			rcl_publish(&left_vel_publisher, &left_vel_msg, NULL);
			rcl_publish(&odom_publisher, &latest_odom, NULL);

			right_vel_msg.data = (float)actual_vel_R;
			rcl_publish(&right_vel_publisher, &right_vel_msg, NULL);
			imu_status_msg.data = (int32_t)imu_connection_status;
			rcl_publish(&imu_status_publisher, &imu_status_msg, NULL);
		}

//				latest_odom.x = (float)Encoder1;//debug_out_L_limited;          // w/ anti-windup
//		        latest_odom.y = (float)Encoder2;//debug_out_L_raw;              // w/o anti-windup
//
//		        // ล้อขวา (R)
//		        latest_odom.linear_x = debug_out_R_limited;   // w/ anti-windup
//		        latest_odom.angular_z = debug_out_R_raw;      // w/o anti-windup
//
//		        // ค่า theta ส่งปกติ (ถ้าไม่ได้ใช้พล็อตก็ปล่อยไว้ได้ครับ)
//		        latest_odom.theta = odom.theta;
//
//		        rcl_publish(&odom_publisher, &latest_odom, NULL);
	}

	void cmd_vel_command_callback(const void *msgin) {
	    const cust_msgs__msg__CustCmdVel *msg = (const cust_msgs__msg__CustCmdVel *)msgin;


	    // (ทางเลือก) ถ้าต้องการส่งเข้า Queue เหมือนเดิม
	     CmdVel_t data;
	     data.linear_x = msg->linear_x;
	     data.angular_z = msg->angular_z;
	     xQueueSend(cmdVelQueue, &data, 0);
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

  /* Enable the CPU Cache */

  /* Enable I-Cache---------------------------------------------------------*/
  SCB_EnableICache();

  /* Enable D-Cache---------------------------------------------------------*/
  SCB_EnableDCache();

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
  MX_DMA_Init();
  MX_USART3_UART_Init();

  MX_USB_OTG_FS_PCD_Init();
  MX_SPI4_Init();
  MX_DAC_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM6_Init();
  /* USER CODE BEGIN 2 */
	  Motor_Dir_Init();
	  HAL_DAC_Start(&hdac, DAC_CHANNEL_1); //left
		  HAL_DAC_Start(&hdac, DAC_CHANNEL_2); //right
		  Motor_SetAnalog(0,0);
		  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL); //left
		  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL); //right
		  HAL_TIM_Base_Start_IT(&htim6); // Odom Timer (5ms)

		  LSM_Init();

		  cmdVelQueue = xQueueCreate(5, sizeof(CmdVel_t));
	//      HAL_UART_Transmit(&huart3, (uint8_t*)"System Ready!\r\n", 15, 100);
	//      HAL_UART_Receive_IT(&huart3, &rx_char, 1);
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

  /* USER CODE BEGIN RTOS_THREADS */
	  /* add threads, ... */
	  imuTaskHandle = osThreadNew(IMUTask, NULL, &imuTask_attributes);
	  encoderTaskHandle = osThreadNew(EncoderTask, NULL, &encoderTask_attributes);
	  motorTaskHandle = osThreadNew(MotorControlTask, NULL, &motorTask_attributes);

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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 432;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 9;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_7) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_RCC_MCOConfig(RCC_MCO2, RCC_MCO2SOURCE_SYSCLK, RCC_MCODIV_1);
}

/**
  * @brief DAC Initialization Function
  * @param None
  * @retval None
  */
static void MX_DAC_Init(void)
{

  /* USER CODE BEGIN DAC_Init 0 */

  /* USER CODE END DAC_Init 0 */

  DAC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN DAC_Init 1 */

  /* USER CODE END DAC_Init 1 */

  /** DAC Initialization
  */
  hdac.Instance = DAC;
  if (HAL_DAC_Init(&hdac) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT1 config
  */
  sConfig.DAC_Trigger = DAC_TRIGGER_NONE;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
  if (HAL_DAC_ConfigChannel(&hdac, &sConfig, DAC_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

  /** DAC channel OUT2 config
  */
  if (HAL_DAC_ConfigChannel(&hdac, &sConfig, DAC_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN DAC_Init 2 */

  /* USER CODE END DAC_Init 2 */

}

/**
  * @brief SPI4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI4_Init(void)
{

  /* USER CODE BEGIN SPI4_Init 0 */

  /* USER CODE END SPI4_Init 0 */

  /* USER CODE BEGIN SPI4_Init 1 */

  /* USER CODE END SPI4_Init 1 */
  /* SPI4 parameter configuration*/
  hspi4.Instance = SPI4;
  hspi4.Init.Mode = SPI_MODE_MASTER;
  hspi4.Init.Direction = SPI_DIRECTION_2LINES;
  hspi4.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi4.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi4.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi4.Init.NSS = SPI_NSS_SOFT;
  hspi4.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
  hspi4.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi4.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi4.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi4.Init.CRCPolynomial = 7;
  hspi4.Init.CRCLength = SPI_CRC_LENGTH_DATASIZE;
  hspi4.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  if (HAL_SPI_Init(&hspi4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI4_Init 2 */

  /* USER CODE END SPI4_Init 2 */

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

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 10;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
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
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 10;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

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
  htim6.Init.Prescaler = 10799;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 99;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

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
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
  /* DMA1_Stream3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);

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
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, LD1_Pin|LD3_Pin|LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(USB_PowerSwitchOn_GPIO_Port, USB_PowerSwitchOn_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : PE4 */
  GPIO_InitStruct.Pin = GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : USER_Btn_Pin */
  GPIO_InitStruct.Pin = USER_Btn_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USER_Btn_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : RMII_MDC_Pin RMII_RXD0_Pin RMII_RXD1_Pin */
  GPIO_InitStruct.Pin = RMII_MDC_Pin|RMII_RXD0_Pin|RMII_RXD1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF11_ETH;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : RMII_REF_CLK_Pin RMII_MDIO_Pin RMII_CRS_DV_Pin */
  GPIO_InitStruct.Pin = RMII_REF_CLK_Pin|RMII_MDIO_Pin|RMII_CRS_DV_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF11_ETH;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : LD1_Pin LD3_Pin LD2_Pin */
  GPIO_InitStruct.Pin = LD1_Pin|LD3_Pin|LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : RMII_TXD1_Pin */
  GPIO_InitStruct.Pin = RMII_TXD1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF11_ETH;
  HAL_GPIO_Init(RMII_TXD1_GPIO_Port, &GPIO_InitStruct);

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

  /*Configure GPIO pin : PC9 */
  GPIO_InitStruct.Pin = GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  GPIO_InitStruct.Alternate = GPIO_AF0_MCO;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : RMII_TX_EN_Pin RMII_TXD0_Pin */
  GPIO_InitStruct.Pin = RMII_TX_EN_Pin|RMII_TXD0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF11_ETH;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
	// --- 1. Task สำหรับ IMU (เน้นความเร็วสูง 100Hz) ---
	void IMUTask(void *argument) {
	    for(;;) {
	        LSM_GetData();      // อ่านข้อมูลดิบจาก SPI
	        LSM_Calculate();    // คำนวณ RPY (Yaw)
	        osDelay(10);        // 100Hz
	    }
	}

	// --- 2. Task สำหรับ Encoder (20Hz พอสำหรับ Odom) ---
	void EncoderTask(void *argument) {
	    for(;;) {
//	        Encoder_update();
	        Odom_update();      // คำนวณตำแหน่ง X, Y
	        osDelay(50);        // 20Hz
	    }
	}

	void MotorControlTask(void *argument) {
	    CmdVel_t cmd;
	    for(;;) {
//	    	static uint32_t last_tick = 0;
//	    	uint32_t current_tick = HAL_GetTick();
//	    	if(last_tick == 0) { last_tick = current_tick; continue; }
//	        float dt = (float)(current_tick - last_tick) / 1000.0f;
//	        last_tick = current_tick;
//	        if (dt <= 0.0f) dt = 0.01f;
	        // รับค่าเป้าหมายจาก Queue (ที่ส่งมาจาก cmd_vel_command_callback)
	        if (xQueueReceive(cmdVelQueue, &cmd, 0) == pdPASS) {
	            target_linear_x = cmd.linear_x;
	            target_angular_z = cmd.angular_z;
	        }
	        Motor_Update_Ramping();

	        osDelay(10); // 100Hz เพื่อให้ Ramping นิ่งและเนียนที่สุด
	    }
	}
	void LSM_Check_Status(void) {
	    uint8_t rx_buffer[2] = {0};
	    // ลองอ่านมา 2 ไบต์ (เผื่อว่าข้อมูลมัน shift ไป)
	    LSM_Read(LSM_REG_WHO_AM_I, rx_buffer, 2);

	    // ลองดูไบต์ที่ 0 และ 1
	    // ถ้า rx_buffer[0] หรือ rx_buffer[1] เป็น 0x6C แปลว่า SPI ทำงาน แต่ index คลาดเคลื่อน
	    debug_gyro_z = (float)rx_buffer[0]; // ลองดูไบต์แรกก่อน

	    if (rx_buffer[0] == 0x22 || rx_buffer[1] == 0x22) {
	        imu_connection_status = 1;
	    } else {
	        imu_connection_status = 2;
	    }
	}
	void EKF_Odometry_Update(float dt)
	{
	    if (dt <= 0.0f) dt = 0.001f;

	    // 1. INPUT (Encoder)
	    float v = (actual_vel_L + actual_vel_R) / 2.0f;
	    float w = (actual_vel_R - actual_vel_L) / WHEEL_BASE;

//	    if (fabs(v) < 0.02f && fabs(w) < 0.02f) {
//	        yaw_imu = odom.theta;   // lock yaw
//	    }
	    // 2. IMU Integration
//	    yaw_imu += odom.angular_z * dt;
//	    if (yaw_imu > M_PI) yaw_imu -= 2.0f * M_PI;
//	    else if (yaw_imu < -M_PI) yaw_imu += 2.0f * M_PI;
	    // 3. PREDICTION
	    float theta = odom.theta;
	    float theta_pred = theta + w * dt;
	    float x_pred = odom.pose.x + v * cosf(theta) * dt;
	    float y_pred = odom.pose.y + v * sinf(theta) * dt;

	    // 4. JACOBIAN F
	    float F[3][3] = {
	        {1, 0, -v * sinf(theta) * dt},
	        {0, 1,  v * cosf(theta) * dt},
	        {0, 0, 1}
	    };
	    // 5. P = FPF' + Q=
	    float FP[3][3] = {0};
	    float P_pred[3][3] = {0};
	    // FP = F * P
	    for(int i=0;i<3;i++){
	        for(int j=0;j<3;j++){
	            for(int k=0;k<3;k++){
	                FP[i][j] += F[i][k] * P[k][j];
	            }
	        }
	    }
	    // P_pred = FP * F'
	    for(int i=0;i<3;i++){
	        for(int j=0;j<3;j++){
	            for(int k=0;k<3;k++){
	                P_pred[i][j] += FP[i][k] * F[j][k];
	            }
	        }
	    }
	    // Add Q
	    P_pred[0][0] += Q_POS;
	    P_pred[1][1] += Q_POS;
	    P_pred[2][2] += Q_TH;
	    // 6. UPDATE (IMU yaw)
	    float innovation = yaw_imu - theta_pred;

	    if (innovation > M_PI) innovation -= 2.0f * M_PI;
	    else if (innovation < -M_PI) innovation += 2.0f * M_PI;

	    float S = P_pred[2][2] + R_YAW;
	    float K[3];
	    K[0] = P_pred[0][2] / S;
	    K[1] = P_pred[1][2] / S;
	    K[2] = P_pred[2][2] / S;
	    // 7. CORRECTION
	    odom.pose.x = x_pred + K[0] * innovation;
	    odom.pose.y = y_pred + K[1] * innovation;
	    odom.theta  = theta_pred + K[2] * innovation;
	    // 8. UPDATE P
	    for(int i=0;i<3;i++){
	        for(int j=0;j<3;j++){
	            P[i][j] = P_pred[i][j] - K[i] * P_pred[2][j];
	        }
	    }

	    // =========================
	    // 9. WRAP ANGLE
	    // =========================
	    if (odom.theta > M_PI) odom.theta -= 2.0f * M_PI;
	    else if (odom.theta < -M_PI) odom.theta += 2.0f * M_PI;

	    // =========================
	    // 10. OUTPUT
	    // =========================
	    odom.linear_x = v;
	    odom.angular_z = w;
	}
	void Motor_Update_Ramping(void) {
	    // 1. หาเวลาจริง dt
	    static uint32_t last_tick = 0;
	    uint32_t current_tick = HAL_GetTick();
	    if(last_tick == 0) { last_tick = current_tick; return; }
	    float dt = (float)(current_tick - last_tick) / 1000.0f;
	    last_tick = current_tick;

//	    if (dt <= 0.0f) dt = 0.001f; // เซฟตี้

	    // 2. คำนวณ Ramping (คงความสมูทไว้)
	    float accel_linear = MAX_SPEED_LIMIT / RAMP_TIME_SEC;
	    float step_linear = accel_linear * dt;

	    if (current_ramp_v < target_linear_x) {
	        current_ramp_v += step_linear;
	        if (current_ramp_v > target_linear_x) current_ramp_v = target_linear_x;
	    } else if (current_ramp_v > target_linear_x) {
	        current_ramp_v -= step_linear;
	        if (current_ramp_v < target_linear_x) current_ramp_v = target_linear_x;
	    }

	    float step_angular = (2.0f / RAMP_TIME_SEC) * dt;
	    if (current_ramp_w < target_angular_z) {
	        current_ramp_w += step_angular;
	        if (current_ramp_w > target_angular_z) current_ramp_w = target_angular_z;
	    } else if (current_ramp_w > target_angular_z) {
	        current_ramp_w -= step_angular;
	        if (current_ramp_w < target_angular_z) current_ramp_w = target_angular_z;
	    }

	    // 3. แปลงเป็นความเร็วเป้าหมาย (Setpoint) ของล้อซ้ายและขวา
	    float v_L = current_ramp_v - (current_ramp_w * WHEEL_BASE / 2.0f);
	    float v_R = current_ramp_v + (current_ramp_w * WHEEL_BASE / 2.0f);

	    // 4. *** นำ Setpoint โยนเข้า PID เพื่อทำ Closed-Loop ***
	    float pid_result_L = 0.0f;
	    float pid_result_R = 0.0f;

	    // ส่ง v_L, v_R เข้าไป แล้วรับผลลัพธ์กลับมาใส่ในตัวแปร pid_result
	    Speed_PID_Control(v_L, v_R, dt, &pid_result_L, &pid_result_R);

	    // 5. นำผลลัพธ์จาก PID แปลงเป็นสัญญาณ DAC (0-2048)
	    int32_t dac_L = (int32_t)(pid_result_L * 2048.0f);
	    int32_t dac_R = (int32_t)(pid_result_R * 2048.0f);
	    if (fabsf(v_L) < 0.001f) {
	    	            dac_L = 0;
	    	            int_v_L = 0.0f;
	    	            int_v_L_raw = 0.0f;
	    	        }
	    if (fabsf(v_R) < 0.001f) {
	    	            dac_R = 0;
	    	            int_v_R = 0.0f;
	    	            int_v_R_raw = 0.0f;
	    	        }
	    // 6. จำกัดขอบเขต DAC ก่อนส่งเข้ามอเตอร์
	    if (dac_L > 2048) dac_L = 2048;
	    if (dac_L < 0)    dac_L = 0;
	    if (dac_R > 2048) dac_R = 2048;
	    if (dac_R < 0)    dac_R = 0;

	    Motor_SetAnalog((uint16_t)dac_L, (uint16_t)dac_R);
	}

	void Motor_SetAnalog(uint16_t value_L, uint16_t value_R) {
		if (value_L > 4095) value_L = 4095;
		if (value_R > 4095) value_R = 4095;

		// --- เพิ่ม 2 บรรทัดนี้เพื่อจำค่าไว้ส่ง ROS 2 ---
		global_pwm_L = value_L;
		global_pwm_R = value_R;

		HAL_DAC_SetValue(&hdac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, value_L);
		HAL_DAC_SetValue(&hdac, DAC_CHANNEL_2, DAC_ALIGN_12B_R, value_R);
	}

	/* ================== IMU FUNCTIONS ================== */
	void LSM_Init(void) {

		// ดึง CS ขึ้น High (Idle State)
		HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_SET);
		HAL_Delay(100);

		// Config: Soft Reset & BDU
		LSM_Write(LSM_REG_CTRL3_C, 0x01); HAL_Delay(50);
		LSM_Write(LSM_REG_CTRL3_C, 0x44);

		LSM_Write(LSM_REG_CTRL1_XL, 0x30);
		LSM_Write(LSM_REG_CTRL2_G, 0x44);

	}

	void LSM_Write(uint8_t reg, uint8_t value) {
	    // เตรียมข้อมูล 2 ไบต์: Address (บิตที่ 7 เป็น 0) และ Data
	    uint8_t tx_data[2];
	    tx_data[0] = reg & 0x7F; // Command Write + Address
	    tx_data[1] = value;      // Data ที่ต้องการเขียน

	    HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_RESET);

	    // ส่งรวดเดียว 2 ไบต์ (Clock จะวิ่งต่อเนื่อง 16 บิตพอดี)
	    HAL_SPI_Transmit(&hspi4, tx_data, 2, 100);

	    HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_SET);
	}
	void LSM_Read(uint8_t reg, uint8_t* data, uint16_t len) {
	    // สร้าง Buffer สำหรับส่งและรับข้อมูล (ขนาด = 1 ไบต์ Address + จำนวนข้อมูลที่ต้องการอ่าน)
	    uint8_t tx_data[len + 1];
	    uint8_t rx_data[len + 1];

	    // ไบต์แรกคือ Address (บิตที่ 7 เป็น 1 สำหรับคำสั่ง Read)
	    tx_data[0] = reg | 0x80;

	    // ไบต์ที่เหลือในฝั่งส่ง ต้องใส่ค่า 0x00 (Dummy data) เพื่อเลี้ยงให้ Clock เดินต่อเนื่อง
	    for (uint16_t i = 1; i <= len; i++) {
	        tx_data[i] = 0x00;
	    }

	    HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_RESET);

	    // สั่ง Transmit และ Receive รวดเดียวจบ Clock จะวิ่งต่อเนื่องไม่มีสะดุด
	    HAL_SPI_TransmitReceive(&hspi4, tx_data, rx_data, len + 1, 100);

	    HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_SET);

	    // คัดลอกข้อมูลเฉพาะส่วนที่เป็น Data กลับไปให้ตัวแปร (ทิ้ง rx_data[0] เพราะเป็นขยะที่รับมาตอนส่ง Address)
	    for (uint16_t i = 0; i < len; i++) {
	        data[i] = rx_data[i + 1];
	    }
	}

	void LSM_GetData(void) {
		LSM_Read(LSM_REG_OUTX_L_G, imu_raw, 12);
		gx_raw = (int16_t)((imu_raw[1] << 8) | imu_raw[0]);
		gy_raw = (int16_t)((imu_raw[3] << 8) | imu_raw[2]);
		gz_raw = (int16_t)((imu_raw[5] << 8) | imu_raw[4]);
		ax_raw = (int16_t)((imu_raw[7] << 8) | imu_raw[6]);
		ay_raw = (int16_t)((imu_raw[9] << 8) | imu_raw[8]);
		az_raw = (int16_t)((imu_raw[11] << 8) | imu_raw[10]);
	}

//	void LSM_Calculate(void) {
//	    static uint32_t last_count = 0;
//	    uint32_t current_count = DWT->CYCCNT;
//	    float dt = (float)(current_count - last_count) / (float)SystemCoreClock;
//	    last_count = current_count;
//	    if (dt <= 0.0f || dt > 0.05f) dt = 0.01f;
//
//	    // 1. แปลงค่าดิบเป็น rad/s (ใช้ Sensitivity 0.0175 สำหรับ 500 dps)
//	    float gz_current = (float)gz_raw * G_SENSITIVITY * DEG_TO_RAD;
//
//	    // =======================================================
//	    // STAGE 1: Dynamic Bias Tracker (Auto-Zeroing / High-Pass)
//	    // =======================================================
//	    // ถ้าค่าที่อ่านได้แกว่งเบาๆ (น้อยกว่า 0.05 rad/s) แปลว่าหุ่นน่าจะจอดนิ่ง
//	    // เราจะใช้ช่วงเวลานี้ ค่อยๆ อัปเดตค่า gyro_z_bias แบบช้ามากๆ
//	    if (fabs(gz_current) < 0.05f) {
//	        // อัตราการเรียนรู้ 0.001 (0.1%) ยิ่งค่านี้น้อย ยิ่งปรับตัวช้าและปลอดภัย
//	        gyro_z_bias = (0.001f * gz_current) + (0.999f * gyro_z_bias);
//	    }
//
//	    // 2. หักลบ Bias ที่ระบบเรียนรู้มาแบบ Real-time
//	    float gz_corrected = gz_current - gyro_z_bias;
//
//
//	    // =======================================================
//	    // STAGE 2: EMA Low-Pass Filter (ลด Noise และการสั่นของมอเตอร์)
//	    // =======================================================
//	    static float gz_filtered = 0.0f;
//	    float alpha_lpf = 0.2f; // ค่าจูน: 0.2 หมายถึงเชื่อค่าใหม่ 20%, เชื่อค่าเดิม 80%
//
//	    gz_filtered = (alpha_lpf * gz_corrected) + ((1.0f - alpha_lpf) * gz_filtered);
//
//
//	    // =======================================================
//	    // STAGE 3: Micro Deadband
//	    // =======================================================
//	    // พอผ่าน Filter มา 2 ชั้น สัญญาณจะนิ่งมาก เราจึงตั้ง Deadband แคบๆ ได้
//	    // การใช้แค่ 0.02f จะทำให้หุ่นเลี้ยวได้เต็ม 90 องศา โดยข้อมูลช่วงเริ่ม/จบไม่หาย
//	    if (gz_filtered > -0.01f && gz_filtered < 0.01f) {
//	        gz_filtered = 0.0f;
//	    }
//
//
//	    // =======================================================
//	    // STAGE 4: Integration (สะสมมุม)
//	    // =======================================================
//	    yaw += gz_filtered * dt;
//
//	    // ห่อมุมให้อยู่ในช่วง -PI ถึง PI
//	    if (yaw > 3.14159f) yaw -= 6.28318f;
//	    if (yaw < -3.14159f) yaw += 6.28318f;
//
//	    // โยนค่าให้โครงสร้าง Odometry (ถ้าเรียกใช้จากที่นี่)
//	    odom.angular_z = gz_filtered;
//	    odom.theta = yaw;
//	}
//	void LSM_Calculate(void)
//	{
//	    float gz_current = (float)gz_raw * G_SENSITIVITY * DEG_TO_RAD;
//
//	    float alpha_bias = 0.01f;
//	    if (fabs(gz_current) < 0.05f &&
//	        fabs(actual_vel_L) < 0.05f &&
//	        fabs(actual_vel_R) < 0.05f)
//	    {
//	    	gyro_z_bias = alpha_bias * gz_current + (1.0f - alpha_bias) * gyro_z_bias;
//	    }
//	    float gz_corrected = gz_current - gyro_z_bias;
//	    static float gz_filtered = 0.0f;
//	    float alpha = 0.5f;
//	    gz_filtered = alpha * gz_corrected + (1.0f - alpha) * gz_filtered;
//	    if (fabs(gz_filtered) < 0.01f) {
//	        gz_filtered = 0.0f;
//	    }
//	    odom.angular_z = gz_filtered * GYRO_SCALE;
//	}
	void LSM_Calculate(void) {
	    if (imu_connection_status != 1) {
	        LSM_Check_Status();
	    }

	    if (imu_connection_status == 1) {
	        static uint32_t last_time = 0;
	        uint32_t current_time = HAL_GetTick();
	        float dt = (float)(current_time - last_time) / 1000.0f;
	        last_time = current_time;
	        if (dt <= 0.0f || dt > 0.1f) dt = 0.01f;

	        float gz_current = (float)gz_raw * G_SENSITIVITY * DEG_TO_RAD;

	        // ==========================================
	        // 1. กระบวนการ Auto-Calibration ตอนเปิดเครื่อง
	        // ==========================================
	        static uint8_t is_calibrated = 0;
	        static uint16_t calib_count = 0;
	        static float sum_gz = 0.0f;

	        if (is_calibrated == 0) {
	            sum_gz += gz_current;
	            calib_count++;

	            // อ่านค่า 100 ครั้งแรก (ประมาณ 1 วินาที) เพื่อหาค่า Bias ที่แท้จริง
	            if (calib_count >= 100) {
	                gyro_z_bias = sum_gz / 100.0f; // ตั้งค่า Bias เริ่มต้นทันที!
	                is_calibrated = 1;             // Calibrate เสร็จแล้ว
	            }
	            return; // ยังไม่ต้องทำอะไรกับมุม จนกว่าจะหา Bias เสร็จ
	        }
	        // ==========================================

	        // 2. โหมดการทำงานปกติ (หลังจาก 1 วินาทีแรก)
	        // อัปเดต Bias เล็กน้อยเฉพาะตอนที่หุ่นจอดนิ่งสนิท
	        if (fabs(gz_current) < 0.05f && fabs(actual_vel_L) < 0.02f && fabs(actual_vel_R) < 0.02f) {
	            gyro_z_bias = (0.001f * gz_current) + (0.999f * gyro_z_bias);
	        }

	        // หักลบ Bias ออกจากค่าจริง
	        float gz_corrected = (gz_current - gyro_z_bias) * GYRO_SCALE;

	        // กรอง Noise ยิบย่อยตอนจอดนิ่ง (Deadband)
	        if (fabs(gz_corrected) < 0.005f) {
	            gz_corrected = 0.0f;
	        }

	        // สะสมค่ามุม (Integration)
	        yaw_imu += gz_corrected * dt;

	        // ห่อมุมให้อยู่ในช่วง -PI ถึง PI
	        if (yaw_imu > M_PI) yaw_imu -= 2.0f * M_PI;
	        else if (yaw_imu < -M_PI) yaw_imu += 2.0f * M_PI;

	        odom.angular_z = gz_corrected;
	    } else {
	        odom.angular_z = 0;
	    }
	}
	void LSM_Print(void) {
		// Header
	//    HAL_UART_Transmit(&huart3, (uint8_t*)"------------------\r\n", 20, 100);
	//	HAL_UART_Transmit(&huart3, (uint8_t*)"===============\r\n", 17, 100);
	//    // Line 1: Accel (g)
	//    sprintf(MSG, "RAW (A): X:%d  Y:%d  Z:%d\r\nRAW (G): X:%d Y:%d Z:%d \r\n",
	//               (int)ax_raw, (int)ay_raw,(int)az_raw,
	//               (int)gx_raw, (int)gy_raw,(int)gz_raw);
	//        HAL_UART_Transmit(&huart3, (uint8_t*)MSG, strlen(MSG), 100);
	//
		sprintf(MSG, "Accel (g): X:%d.%02d  Y:%d.%02d  Z:%d.%02d\r\n",
			   (int)ax_g, (int)(fabs(ax_g)*100)%100,
			   (int)ay_g, (int)(fabs(ay_g)*100)%100,
			   (int)az_g, (int)(fabs(az_g)*100)%100);
	//    HAL_UART_Transmit(&huart3, (uint8_t*)MSG, strlen(MSG), 100);

	//    // Line 2: Gyro (rad/s)
	//    sprintf(MSG, "Gyro(rad): X:%d.%02d  Y:%d.%02d  Z:%d.%02d\r\n",
	//           (int)gx_rad, (int)(fabs(gx_rad)*100)%100,
	//           (int)gy_rad, (int)(fabs(gy_rad)*100)%100,
	//           (int)gz_rad, (int)(fabs(gz_rad)*100)%100);
	//    HAL_UART_Transmit(&huart3, (uint8_t*)MSG, strlen(MSG), 100);

		// Line 3: RPY (rad)
		sprintf(MSG, "RPY (rad): R:%d.%02d  P:%d.%02d  Y:%d.%02d\r\n",
			   (int)roll,  (int)(fabs(roll)*100)%100,
			   (int)pitch, (int)(fabs(pitch)*100)%100,
			   (int)yaw,   (int)(fabs(yaw)*100)%100);
	//    HAL_UART_Transmit(&huart3, (uint8_t*)MSG, strlen(MSG), 100);
	}

//	void Speed_PID_Control(float sp_L, float sp_R, float dt, float *out_L, float *out_R) {
//	    if (dt <= 0.0001f) dt = 0.001f;
//
//	    err_v_L = (sp_L - actual_vel_L) / MAX_SPEED_MS;
//
//	    int_v_L += err_v_L * dt;
//	    if(int_v_L > 1.0f) int_v_L = 1.0f;
//	    if(int_v_L < -1.0f) int_v_L = -1.0f;
//
//	    float pid_out_L = (Kp_v * err_v_L) + (Ki_v * int_v_L) ;
//
//	    err_v_R = (sp_R - actual_vel_R) / MAX_SPEED_MS;
//
//	    int_v_R += err_v_R * dt;
//	    if(int_v_R > 1.0f) int_v_R = 1.0f;
//	    if(int_v_R < -1.0f) int_v_R = -1.0f;
//
//
//	    float pid_out_R = (Kp_v * err_v_R) + (Ki_v * int_v_R);
//
//	    float ff_L = sp_L / MAX_SPEED_MS;
//	    float ff_R = sp_R / MAX_SPEED_MS;
//
//
////	        float ff_fric_L = 0.0f;
////	        float Kf_L = 0.082f;
////	        float speed_deadband = 0.001f;
////
////	        if (sp_L > speed_deadband) {
////	            ff_fric_L = Kf_L;
////	        } else if (sp_L < -speed_deadband) {
////	            ff_fric_L = -Kf_L;
////	        }
//
//	        *out_L = ff_L + pid_out_L;//ff_L + ff_fric_L + pid_out_L;
//	        *out_R = ff_R + pid_out_R;
//	}

	void Speed_PID_Control(float sp_L, float sp_R, float dt, float *out_L, float *out_R) {
	    if (dt <= 0.0001f) dt = 0.001f;

	    // ==========================================
	    // ล้อซ้าย (L)
	    // ==========================================
	    err_v_L = (sp_L - actual_vel_L) / MAX_SPEED_MS;
	    float ff_L = sp_L / MAX_SPEED_MS;

	    // 1. แบบไม่มี Anti-Windup (w/o anti-windup -> จะไปใส่ y)
	    int_v_L_raw += err_v_L * dt;
	    float pid_out_L_raw = (Kp_v * err_v_L) + (Ki_v * int_v_L_raw);
	    debug_out_L_raw = ff_L + pid_out_L_raw;

	    // 2. แบบมี Anti-Windup (w/ anti-windup -> จะไปใส่ x)
	    int_v_L += err_v_L * dt;
	    if(int_v_L > 1.0f) int_v_L = 1.0f;
	    if(int_v_L < -1.0f) int_v_L = -1.0f;
	    float pid_out_L_limited = (Kp_v * err_v_L) + (Ki_v * int_v_L);
	    debug_out_L_limited = ff_L + pid_out_L_limited;

	    *out_L = debug_out_L_limited; // ส่งค่าที่ปลอดภัยให้มอเตอร์จริง

	    // ==========================================
	    // ล้อขวา (R)
	    // ==========================================
	    err_v_R = (sp_R - actual_vel_R) / MAX_SPEED_MS;
	    float ff_R = sp_R / MAX_SPEED_MS;

	    // 1. แบบไม่มี Anti-Windup (w/o anti-windup -> จะไปใส่ angular_z)
	    int_v_R_raw += err_v_R * dt;
	    float pid_out_R_raw = (Kp_v * err_v_R) + (Ki_v * int_v_R_raw);
	    debug_out_R_raw = ff_R + pid_out_R_raw;

	    // 2. แบบมี Anti-Windup (w/ anti-windup -> จะไปใส่ linear_x)
	    int_v_R += err_v_R * dt;
	    if(int_v_R > 1.0f) int_v_R = 1.0f;
	    if(int_v_R < -1.0f) int_v_R = -1.0f;
	    float pid_out_R_limited = (Kp_v * err_v_R) + (Ki_v * int_v_R);
	    debug_out_R_limited = ff_R + pid_out_R_limited;

	    *out_R = debug_out_R_limited; // ส่งค่าที่ปลอดภัยให้มอเตอร์จริง
	}
	void Odom_update(void) {
	    static uint32_t last_tick = 0;
	    uint32_t current_tick = osKernelGetTickCount();

	    if (last_tick == 0) {
	        last_tick = current_tick;
	        return;
	    }

	    // คำนวณเวลาจริง 100% ไม่มีเวลาสมมติ
	    float dt = (float)(current_tick - last_tick) / (float)osKernelGetTickFreq();
	    last_tick = current_tick;

	    if (dt <= 0.0f) dt = 0.001f; // ป้องกันบักหารศูนย์
	    // เรียกฟังก์ชันตามลำดับ (ล้อ/IMU -> ฟิวส์เซนเซอร์ -> EKF กรองตำแหน่ง)
	    EKF_Odometry_Update(dt);

	}
	void Motor_Dir_Init(void) {
		__HAL_RCC_GPIOE_CLK_ENABLE();
		GPIO_InitTypeDef GPIO_InitStruct = {0};
		GPIO_InitStruct.Pin = DIR_PIN_L | DIR_PIN_R;
		GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
		GPIO_InitStruct.Pull = GPIO_NOPULL;
		GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
		HAL_GPIO_Init(DIR_PORT, &GPIO_InitStruct);
	}

	bool cubemx_transport_open(struct uxrCustomTransport * transport);
	bool cubemx_transport_close(struct uxrCustomTransport * transport);
	size_t cubemx_transport_write(struct uxrCustomTransport* transport, const uint8_t * buf, size_t len, uint8_t * err);
	size_t cubemx_transport_read(struct uxrCustomTransport* transport, uint8_t* buf, size_t len, int timeout, uint8_t* err);

	void * microros_allocate(size_t size, void * state);
	void microros_deallocate(void * pointer, void * state);
	void * microros_reallocate(void * pointer, size_t size, void * state);
	void * microros_zero_allocate(size_t number_of_elements, size_t size_of_element, void * state);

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
	  /* Infinite loop */
		  rmw_uros_set_custom_transport(
			true,
			(void *) &huart3,
			cubemx_transport_open,
			cubemx_transport_close,
			cubemx_transport_write,
			cubemx_transport_read);



			rcl_allocator_t freeRTOS_allocator = rcutils_get_zero_initialized_allocator();
			freeRTOS_allocator.allocate = microros_allocate;
			freeRTOS_allocator.deallocate = microros_deallocate;
			freeRTOS_allocator.reallocate = microros_reallocate;
			freeRTOS_allocator.zero_allocate =  microros_zero_allocate;

			if (!rcutils_set_default_allocator(&freeRTOS_allocator)) {
				 //printf("Error on default allocators (line %d)\n", __LINE__);
			 }

			allocator = rcl_get_default_allocator();

			init_options = rcl_get_zero_initialized_init_options();
			RCLSOFTCHECK(rcl_init_options_init(&init_options, allocator));
			RCLSOFTCHECK(rcl_init_options_set_domain_id(&init_options, 14));

			rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator);
			 // Init node with configured support object
			 rclc_node_init_default(&node, node_name, namespace, &support);
			 rclc_publisher_init_default(
			         &imu_status_publisher,
			         &node,
			         ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
			         "status_imu"
			     );
			 rclc_publisher_init_default(
			         &left_vel_publisher,
			         &node,
			         ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
			         "wheel_vel/left"
			     );
			 rclc_publisher_init_default(&odom_publisher, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(cust_msgs ,msg, CustOdom), "odom");

			 rclc_publisher_init_default(
			         &right_vel_publisher,
			         &node,
			         ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
			         "wheel_vel/right"
			     );

			 rclc_subscription_init_default(
			     &cmd_vel_subscriber,
			     &node,
			     ROSIDL_GET_MSG_TYPE_SUPPORT(cust_msgs, msg, CustCmdVel),
			     "cmd_vel"
			 );

			   rclc_timer_init_default2(&timer, &support, timer_period, timer_callback, true);

			   executor = rclc_executor_get_zero_initialized_executor();

			   rclc_executor_init(&executor, &support.context, 3, &allocator);/////

			   rclc_executor_add_timer(&executor, &timer);
			   rclc_executor_add_subscription(
			       &executor,
			       &cmd_vel_subscriber,
			       &cust_cmd_vel_msg,
			       cmd_vel_command_callback,
			       ON_NEW_DATA
			   );

					HAL_GPIO_TogglePin(LD1_GPIO_Port, LD1_Pin); // ตัวอย่าง toggle LED
					rmw_uros_sync_session(1000);

				  while (true) {
						  // Spin executor (process subscriptions/timers)
						  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(20));
						  osDelay(1); // yield to other tasks
					  }
  /* USER CODE END 5 */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM1 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM1)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */
	  if (htim->Instance == TIM6)
		{
		  	  	  static uint32_t last_tim6_tick = 0;
		          uint32_t current_tick = HAL_GetTick();
		          float dt_real = 0.001f; // กันหาร 0
		          if(last_tim6_tick != 0) {
		              dt_real = (float)(current_tick - last_tim6_tick) / 1000.0f;
		          }
		          last_tim6_tick = current_tick;
		          if (dt_real <= 0.0f) dt_real = 0.001f;
//		  	  	  float dt_real = 0.003333f;
		          uint16_t TH1_new = TIM3->CNT;
		          uint16_t TH2_new = TIM4->CNT;

		          int32_t delta1 = (int32_t)TH1_new - (int32_t)TH1_old;
		          int32_t delta2 = (int32_t)TH2_new - (int32_t)TH2_old;

//		          delta2 = -delta2;

		          if (delta1 > (ENC_MAX / 2)) delta1 -= ENC_MAX;
		          else if (delta1 < -(ENC_MAX / 2)) delta1 += ENC_MAX;
		          if (delta2 > (ENC_MAX / 2)) delta2 -= ENC_MAX;
		          else if (delta2 < -(ENC_MAX / 2)) delta2 += ENC_MAX;

		          Encoder1 += delta1;
		          Encoder2 += delta2;
		          TH1_old = TH1_new;
		          TH2_old = TH2_new;

		          float d_L = (float)delta1 / TICKS_PER_REV * (2.0f * 3.14159f * WHEEL_RADIUS);
		          float d_R = (float)delta2 / TICKS_PER_REV * (2.0f * 3.14159f * WHEEL_RADIUS);
		          float raw_vel_L = d_L / dt_real;
		          float raw_vel_R = d_R / dt_real;


		          actual_vel_L = (0.3f * raw_vel_L) + (0.7 * actual_vel_L);
		          actual_vel_R = (0.3f * raw_vel_R) + (0.7 * actual_vel_R);
		          if (fabsf(actual_vel_L) < 0.001f) {
		              actual_vel_L = 0.0f;
		          }
		          if (fabsf(actual_vel_R) < 0.001f) {
		              actual_vel_R = 0.0f;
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
