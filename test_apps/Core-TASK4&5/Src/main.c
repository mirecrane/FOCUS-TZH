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
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct{
	float target;
	float actual;
	float Kp;
	float Ki;
	float Kd; 
	float error;
	float last_error; 
	float integral;
	float derivative;
	float output;
	float output_max;
	float output_min;
}PID_TypeDef;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define UART_BUF_SIZE 32
#define PWM_PERIOD 999
#define ENCODER_PPR 13
#define REDUCTION_RATIO 48.0f
#define SAMPLING_MS 100
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
uint8_t uart_buf[UART_BUF_SIZE];
uint8_t cmd_flag = 0;
uint16_t motor_speed = 500;

uint32_t last_tick = 0;
int16_t last_cnt = 0;
float motor_rpm = 0.0f;

PID_TypeDef pid = {
	.target = 0.0f,
	.actual = 0.0f,
	.Kp = 1.2f,
	.Ki = 0.1f,
	.Kd = 0.05f,
	.error = 0.0f,
	.last_error = 0.0f,
	.integral = 0.0f,
	.derivative = 0.0f,
	.output = 0.0f,
	.output_max = PWM_PERIOD,
	.output_min = 0.0f
};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void Motor_Forward(void)
{
	HAL_GPIO_WritePin(MOTOR_IN2_GPIO_Port, MOTOR_IN2_Pin, GPIO_PIN_RESET);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, motor_speed);
}

void Motor_Stop(void)
{
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
}

void Motor_SetSpeed(uint8_t speed)
{
	if(speed > 100)
		speed = 100;
	motor_speed = (uint32_t)speed*PWM_PERIOD/100;
}

void Encoder_UpdateSpeed(void)
{
	uint32_t now = HAL_GetTick();
	if(now - last_tick >= 100)
	{
		int16_t curr_cnt = (int16_t)__HAL_TIM_GET_COUNTER(&htim2);
		int16_t diff = curr_cnt - last_cnt;
		if(diff>32767) diff-=65536;
		if(diff<-32768) diff+=65536;
		motor_rpm = (float)diff*600.0f/(ENCODER_PPR*4.0f*REDUCTION_RATIO);
		last_cnt = curr_cnt;
		last_tick = now;
	}
}

void PID_Calc(PID_TypeDef*p)
{
	p->error = p->target - p->actual;
	p->integral+=p->error * (SAMPLING_MS/1000.0f);
	if(p->integral > 2000) p->integral = 2000;
	if(p->integral <-2000) p->integral = -2000;
	p->derivative = p->error -p->last_error;
	p->output = p->Kp * p->error + p->Ki * p->integral + p->Kd * p->derivative;
	if(p->output > p->output_max) p->output = p->output_max;
	if(p->output < p->output_min) p->output = p->output_min;
	p->last_error = p->error;
}

void UART_SendString(char*str)
{
	HAL_UART_Transmit(&huart1, (uint8_t*)str, strlen(str), 100);
	HAL_UART_Transmit(&huart1, (uint8_t*)"\r\n", 2, 10);
}

void Parse_CMD(void)
{
	if(strcmp((char*)uart_buf,"ON") == 0)
	{
		pid.target = 50.0f;
		UART_SendString("Motor ON,Target=50RPM");
	}
	else if(strcmp((char*)uart_buf,"OFF") == 0)
	{
		pid.target = 0.0f;
		pid.integral = 0.0f;
		Motor_Stop();
		UART_SendString("Motor OFF");
	}
	else if(strstr((char*)uart_buf,"SPEED") == (char*)uart_buf)
	{
		int val = atoi((char*)uart_buf+5);
		pid.target = val;
		char buf[32];
		sprintf(buf, "Target RPM:%d", val);
		UART_SendString(buf);
	}
	else if(strcmp((char*)uart_buf,"RPM") == 0)
	{
		char buf[64];
		sprintf(buf, "Actual:%.1f Target:%.1f", motor_rpm, pid.target);
		UART_SendString(buf);
	}
	else
	{
		UART_SendString("CMD: ON OFF SPEEDxx RPM");
	}
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef*huart)
{
	static uint8_t index = 0;
	uint8_t ch;
	if(huart->Instance == USART1)
	{
		ch = uart_buf[0];
		if(ch == '\r' || ch == '\n')
		{
			uart_buf[index] = '\0';
			cmd_flag = 1;
			index = 0;
		}
		else
		{
			if(index<UART_BUF_SIZE-1)
				uart_buf[index++] = ch;
		}
			HAL_UART_Receive_IT(&huart1, uart_buf, 1);
}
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

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
	HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
	Motor_Stop();
	UART_SendString("Task4 Ready");
	last_tick = HAL_GetTick();
	last_cnt = __HAL_TIM_GET_COUNTER(&htim2);
	HAL_UART_Receive_IT(&huart1, uart_buf, 1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
		if(cmd_flag == 1)
		{
			Parse_CMD();
			cmd_flag = 0;
			memset(uart_buf, 0, UART_BUF_SIZE);
		}
		
		Encoder_UpdateSpeed();
		
		if(pid.target > 0)
		{
			pid.actual = motor_rpm;
			PID_Calc(&pid);
			float pwm_out = pid.output;
			if(pwm_out > 999) pwm_out = 999;
			if(pwm_out < 0) pwm_out = 0;
			motor_speed = (uint16_t)pwm_out;
			Motor_Forward();
		}
		else
		{
			Motor_Stop();
		}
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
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
}

/* USER CODE BEGIN 4 */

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
