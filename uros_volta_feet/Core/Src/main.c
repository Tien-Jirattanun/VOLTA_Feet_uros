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
#include "dma.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include <hx711.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rcl/init_options.h>
#include <rcl/timer.h>
#include <rclc/executor.h>
#include <uxr/client/transport.h>
#include <rmw_microxrcedds_c/config.h>
#include <rmw_microros/rmw_microros.h>

#include <std_msgs/msg/float64_multi_array.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#define RCSOFTCHECK(fn) if (fn != RCL_RET_OK) {};
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
hx711_t fl;
hx711_t fr;
hx711_t bl;
hx711_t br;

double move_avg_fl = 0.0;
double move_avg_fr = 0.0;
double move_avg_bl = 0.0;
double move_avg_br = 0.0;

double final_fl = 0.0;
double final_fr = 0.0;
double final_bl = 0.0;
double final_br = 0.0;

double pre_y_fl = 0.0;
double pre_y_fr = 0.0;
double pre_y_bl = 0.0;
double pre_y_br = 0.0;

double x, y, sum;

double offset = 10;

double c[4] = { 8317167.63913725, 8279221.20097995, 8380689.6095208917,
		8508983.0898744464 };
double m[4] = { 222.750174895597, 224.684971991695, 224.535455756486,
		233.470341376626 };

double test_value = 0.0;

// micro ros
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_init_options_t init_options;
rclc_executor_t executor;

rcl_publisher_t publisher;
std_msgs__msg__Float64MultiArray pub_msg;

rcl_timer_t timer;
const unsigned int timer_period = RCL_MS_TO_NS(10);
const int timeout_ms = 1000;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */

// Micro-ros
bool cubemx_transport_open(struct uxrCustomTransport *transport);
bool cubemx_transport_close(struct uxrCustomTransport *transport);
size_t cubemx_transport_write(struct uxrCustomTransport *transport,
		const uint8_t *buf, size_t len, uint8_t *err);
size_t cubemx_transport_read(struct uxrCustomTransport *transport, uint8_t *buf,
		size_t len, int timeout, uint8_t *err);

void* microros_allocate(size_t size, void *state);
void microros_deallocate(void *pointer, void *state);
void* microros_reallocate(void *pointer, size_t size, void *state);
void* microros_zero_allocate(size_t number_of_elements, size_t size_of_element,
		void *state);

void timer_callback(rcl_timer_t *timer, int64_t last_call_time);

// Feet function
double LowPassFilter(double x, double alpha, double *pre_y);
double LinearMap(double y, double c, double m, double offset);
void CMCalculation(double fl, double fr, double bl, double br, double *x_out,
		double *y_out, double *sum_out);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void timer_callback(rcl_timer_t *timer, int64_t last_call_time) {
	if (timer != NULL) {

		move_avg_fl = LowPassFilter(hx711_value(&fl), 0.7, &pre_y_fl);
		move_avg_fr = LowPassFilter(hx711_value(&fr), 0.7, &pre_y_fr);
		move_avg_bl = LowPassFilter(hx711_value(&bl), 0.7, &pre_y_bl);
		move_avg_br = LowPassFilter(hx711_value(&br), 0.7, &pre_y_br);
		final_fl = LinearMap(move_avg_fl, c[0], m[0], offset);
		final_fr = LinearMap(move_avg_fr, c[1], m[1], offset);
		final_bl = LinearMap(move_avg_bl, c[2], m[2], offset);
		final_br = LinearMap(move_avg_br, c[3], m[3], offset);

		CMCalculation(final_fl, final_fr, final_bl, final_br, &x, &y, &sum);

		static uint8_t cnt = 0;

		if (timer != NULL) {
			// Sync micro-ROS session
			rmw_uros_sync_session(timeout_ms);

			// Toggle LED every 50 cycles (approximately every 0.5 seconds)
			if (cnt == 0)
				HAL_GPIO_TogglePin(LD3_GPIO_Port, LD3_Pin);
			cnt = (cnt + 1) % 50;

			// Prepare and publish multi-array message with motor data
			if (pub_msg.data.data != NULL) {
				pub_msg.data.data[0] = final_fl;
				pub_msg.data.data[1] = final_fr;
				pub_msg.data.data[2] = final_bl;
				pub_msg.data.data[3] = final_br;
				pub_msg.data.data[4] = x;
				pub_msg.data.data[5] = y;

				// Publish the multi-array message
				RCSOFTCHECK(rcl_publish(&publisher, &pub_msg, NULL));
			}
		}
	}
}

void StartDefaultTask(void *argument) {

	// micro-ROS configuration

	rmw_uros_set_custom_transport(
	true, (void*) &huart2, cubemx_transport_open, cubemx_transport_close,
			cubemx_transport_write, cubemx_transport_read);

	rcl_allocator_t freeRTOS_allocator =
			rcutils_get_zero_initialized_allocator();
	freeRTOS_allocator.allocate = microros_allocate;
	freeRTOS_allocator.deallocate = microros_deallocate;
	freeRTOS_allocator.reallocate = microros_reallocate;
	freeRTOS_allocator.zero_allocate = microros_zero_allocate;

	if (!rcutils_set_default_allocator(&freeRTOS_allocator)) {
		printf("Error on default allocators (line %d)\n", __LINE__);
	}

	// micro-ROS app
	allocator = rcl_get_default_allocator();

	//create init_options
	init_options = rcl_get_zero_initialized_init_options();
	RCSOFTCHECK(rcl_init_options_init(&init_options, allocator));
	RCSOFTCHECK(rcl_init_options_set_domain_id(&init_options, 21)); //Domain ID 21

	rclc_support_init_with_options(&support, 0, NULL, &init_options,
			&allocator);

	// create node
	rclc_node_init_default(&node, "Volta_Feet_R", "", &support);

	// create timer
	rclc_timer_init_default(&timer, &support, timer_period, timer_callback);

	pub_msg.layout.data_offset = 0;

	pub_msg.data.capacity = 6;
	pub_msg.data.size = 6;
	pub_msg.data.data = malloc(6 * sizeof(double));

	rclc_publisher_init_default(&publisher, &node,
			ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64MultiArray),
			"weight_r");

	// create executer
	executor = rclc_executor_get_zero_initialized_executor();
	rclc_executor_init(&executor, &support.context, 1, &allocator);
	rclc_executor_add_timer(&executor, &timer);
	rclc_executor_spin(&executor);

	for (;;) {
		osDelay(10);
	}

}
/* USER CODE END 0 */

/**
 * @brief  The application entry point.
 * @retval int
 */
int main(void) {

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
	MX_DMA_Init();
	MX_USART2_UART_Init();
	/* USER CODE BEGIN 2 */
	hx711_init(&fr, CLK_FL_GPIO_Port, CLK_FL_Pin, DT_FL_GPIO_Port,
	DT_FL_Pin);
	hx711_init(&fl, CLK_FR_GPIO_Port, CLK_FR_Pin, DT_FR_GPIO_Port,
	DT_FR_Pin);
	hx711_init(&br, CLK_BL_GPIO_Port, CLK_BL_Pin, DT_BL_GPIO_Port,
	DT_BL_Pin);
	hx711_init(&bl, CLK_BR_GPIO_Port, CLK_BR_Pin, DT_BR_GPIO_Port,
	DT_BR_Pin);
	/* USER CODE END 2 */

	/* Init scheduler */
	osKernelInitialize();

	/* Call init function for freertos objects (in cmsis_os2.c) */
	MX_FREERTOS_Init();

	/* Start scheduler */
	osKernelStart();

	/* We should never get here as control is now taken by the scheduler */

	/* Infinite loop */
	/* USER CODE BEGIN WHILE */
	while (1) {
		/* USER CODE END WHILE */

		/* USER CODE BEGIN 3 */
	}

	/* USER CODE END 3 */
}

/**
 * @brief System Clock Configuration
 * @retval None
 */
void SystemClock_Config(void) {
	RCC_OscInitTypeDef RCC_OscInitStruct = { 0 };
	RCC_ClkInitTypeDef RCC_ClkInitStruct = { 0 };

	/** Configure the main internal regulator output voltage
	 */
	if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1)
			!= HAL_OK) {
		Error_Handler();
	}

	/** Configure LSE Drive Capability
	 */
	HAL_PWR_EnableBkUpAccess();
	__HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

	/** Initializes the RCC Oscillators according to the specified parameters
	 * in the RCC_OscInitTypeDef structure.
	 */
	RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSE
			| RCC_OSCILLATORTYPE_MSI;
	RCC_OscInitStruct.LSEState = RCC_LSE_ON;
	RCC_OscInitStruct.MSIState = RCC_MSI_ON;
	RCC_OscInitStruct.MSICalibrationValue = 0;
	RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
	RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
	RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
	RCC_OscInitStruct.PLL.PLLM = 1;
	RCC_OscInitStruct.PLL.PLLN = 16;
	RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
	RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
	RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
	if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
		Error_Handler();
	}

	/** Initializes the CPU, AHB and APB buses clocks
	 */
	RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
			| RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
	RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
	RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
	RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
	RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

	if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK) {
		Error_Handler();
	}

	/** Enable MSI Auto calibration
	 */
	HAL_RCCEx_EnableMSIPLLMode();
}

/* USER CODE BEGIN 4 */

double LowPassFilter(double x, double alpha, double *pre_y) {
	double y = alpha * x + (1 - alpha) * (*pre_y);
	*pre_y = y;
	return y;
}

double LinearMap(double y, double c, double m, double offset) {
	double x = (y - c) / m;

	if (x < 0 || x < offset)
		x = 0;

	x = ((x / 1000) * 9.81);

	return x;
}

void CMCalculation(double fl, double fr, double bl, double br, double *x_out,
		double *y_out, double *sum_out) {

	double x = 0.0;
	double y = 0.0;

	double sum = fl + fr + bl + br;

	if ((fl == 0 && fr == 0 && bl == 0 && br == 0)) {
		*x_out = 0;
		*y_out = 0;
		return;
	}

	x = ((fl * -41) + (fr * 41) + (bl * -41) + (br * 41)) / sum;
	y = ((fl * 92) + (fr * 92) + (bl * -92) + (br * -92)) / sum;

	*x_out = x;
	*y_out = y;
	*sum_out = sum;

}

/* USER CODE END 4 */

/**
 * @brief  Period elapsed callback in non blocking mode
 * @note   This function is called  when TIM1 interrupt took place, inside
 * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
 * a global variable "uwTick" used as application time base.
 * @param  htim : TIM handle
 * @retval None
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
	/* USER CODE BEGIN Callback 0 */

	/* USER CODE END Callback 0 */
	if (htim->Instance == TIM1) {
		HAL_IncTick();
	}
	/* USER CODE BEGIN Callback 1 */

	/* USER CODE END Callback 1 */
}

/**
 * @brief  This function is executed in case of error occurrence.
 * @retval None
 */
void Error_Handler(void) {
	/* USER CODE BEGIN Error_Handler_Debug */
	/* User can add his own implementation to report the HAL error return state */
	__disable_irq();
	while (1) {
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
