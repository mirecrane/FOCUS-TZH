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

//电机状态枚举类型
typedef enum{
	STATE_STOP = 0,     //停止状态
	STATE_GPIO_DRIVE,   //GPIO直接驱动模式
	STATE_PWM_DRIVE,    //PWM驱动模式
	STATE_FORWARD,      //电机正转
	STATE_REVERSE,      //电机反转
	STATE_ERROR         //电机故障
}Motor_State;

//状态机触发事件
typedef enum{
	EVT_NONE = 0,       //无事件
	EVT_ON,             //启动电机
	EVT_OFF,            //关闭电机
	EVT_MODE_GPIO,      //切换GPIO模式
	EVT_MODE_PWM,       //切换PWM模式
	EVT_DIR_FORWARD,    //切换为正转方向
	EVT_DIR_REVERSE,    //切换为反转方向
	EVT_SPEED,          //调节速度
	EVT_STATUS,         //查询状态
	EVT_ERROR_TRIGGER   //故障触发
}Motor_Event;

//PID结构体
typedef struct{
	float target;       //目标转速
	float actual;       //实际转速
	float Kp;           //比例系数
	float Ki;           //积分系数
	float Kd;           //微分系数
	float error;        //本次偏差
	float last_error;   //上次偏差
	float integral;     //积分项累加
	float derivative;   //微分项
	float output;       //PID输出值
	float output_max;   //PID输出上限
	float output_min;   //PID输出下限
}PID_TypeDef;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define UART_BUF_SIZE 32           //串口接收缓冲区大小:32字节
#define PWM_PERIOD 999             //ARR = 999
#define ENCODER_PPR 13             //编码器线数
#define REDUCTION_RATIO 48.0f      //电机减速比: 1:48
#define SAMPLING_MS 100            //测速采样周期
#define PULSE_PER_ROUND \
(ENCODER_PPR * 4 * REDUCTION_RATIO)//输出轴每转总脉冲:4倍频+减速比

#define SPEED_MIN 0                //最小速度百分比
#define SPEED_MAX 100              //最大速度百分比
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
uint8_t uart_buf[UART_BUF_SIZE];//串口接收缓冲区
uint8_t cmd_flag = 0;//串口解析指令 1-有待解析的指令 0-无带解析的指令
uint8_t uart_index = 0;//记录当前存储位置，解析指令的索引

uint16_t pwm_duty = 20;//默认占空比

uint32_t last_tick = 0;//上次采样时间戳
int16_t last_cnt = 0;//编码器上次计数值
float motor_rpm = 0.0f;//电机实际转速
uint8_t set_speed = 20;//设定速度百分比

Motor_State g_curr_state = STATE_STOP;//上电默认静止
Motor_Event g_curr_event = EVT_NONE;//上电默认无事件

//PID控制器初始化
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

//IN2置低为正转
void Motor_Forward(void)
{
	HAL_GPIO_WritePin(MOTOR_IN2_GPIO_Port, MOTOR_IN2_Pin, GPIO_PIN_RESET);
	//设置IN1的PWM占空比
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, set_speed);
}

//电机反转
void Motor_Backward(void)
{
	HAL_GPIO_WritePin(MOTOR_IN2_GPIO_Port, MOTOR_IN2_Pin, GPIO_PIN_SET);
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, set_speed);
}

//电机停止
void Motor_Stop(void)
{
	//PWM置0
	__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
	//PID目标转速设0
	pid.target = 0.0f;
	pid.integral = 0.0f;
}

//编码器测速
void Encoder_UpdateSpeed(void)
{
	//获取当前时间
	uint32_t now = HAL_GetTick();
	//如果时间差大于100ms，则采样
	if(now - last_tick >= SAMPLING_MS)
	{
		//获取编码器当前计数值
		int16_t curr_cnt = (int16_t)__HAL_TIM_GET_COUNTER(&htim2);
		//计算本次时间内的脉冲个数
		int16_t diff = curr_cnt - last_cnt;
		//处理16位计数器溢出
		if(diff>32767) diff-=65536;
		if(diff<-32768) diff+=65536;
		//计算实际转速
		motor_rpm = (float)diff*600.0f/PULSE_PER_ROUND;
		//反转取负
		if(motor_rpm < 0) motor_rpm = -motor_rpm;
		//更新次数和时间
		last_cnt = curr_cnt;
		last_tick = now;
	}
}

//位置式PID算法计算
void PID_Calc(PID_TypeDef*p)
{
	//计算本次误差：目标值-实际值
	p->error = p->target - p->actual;
	//计算积分项：偏差*采样时间
	p->integral+=p->error * (SAMPLING_MS/1000.0f);
	//积分限幅
	if(p->integral > 2000) p->integral = 2000;
	if(p->integral <-2000) p->integral = -2000;
	//计算微分项：本次偏差-上次误差
	p->derivative = p->error -p->last_error;
	//PID总输出：积分项+比例项+微分项
	p->output = p->Kp * p->error + p->Ki * p->integral + p->Kd * p->derivative;
	//输出限幅
	if(p->output > p->output_max) p->output = p->output_max;
	if(p->output < p->output_min) p->output = p->output_min;
	//更新误差
	p->last_error = p->error;
}

//串口发送字符串
void UART_SendString(char*str)
{
	//发送字符串主体
	HAL_UART_Transmit(&huart1, (uint8_t*)str, strlen(str), 100);
	//换行便于显示
	HAL_UART_Transmit(&huart1, (uint8_t*)"\r\n", 2, 10);
}

//串口指令解析
void Parse_CMD(void)
{
	//启动指令
	if(strcmp((char*)uart_buf,"ON") == 0)
	{
		g_curr_event = EVT_ON;
	}
	//停止指令
	else if(strcmp((char*)uart_buf,"OFF") == 0)
	{
		g_curr_event = EVT_OFF;
	}
	//切换GPIO模式
	else if(strcmp((char*)uart_buf,"MODE GPIO") == 0)
	{
		g_curr_event = EVT_MODE_GPIO;
	}
	//切换PWM模式
	else if(strcmp((char*)uart_buf,"MODE PWM") == 0)
	{
		g_curr_event = EVT_MODE_PWM;
	}
	//解析正转指令
	else if(strcmp((char*)uart_buf,"DIR F") == 0)
	{
		g_curr_event = EVT_DIR_FORWARD;
	}
	//解析反转指令
	else if(strcmp((char*)uart_buf,"DIR R") == 0)
	{
		g_curr_event = EVT_DIR_REVERSE;
	}
	//解析设置速度指令
	else if(strstr((char*)uart_buf,"SPEED") == (char*)uart_buf)
	{
		//跳过SPEED字符
		int val = atoi((char*)uart_buf+5);
		if(val >= 0 && val <=100)
		{
			//更新速度百分比
			set_speed = val;
			//更新目标转速
			pid.target = val * 3.0f;
			g_curr_event = EVT_SPEED;
		}
		else
		{
			//速度超限
			UART_SendString("ERROR:Speed 0~100");
		}
	}
	//解析查询状态指令
	else if(strcmp((char*)uart_buf,"STATUS") == 0)
	{
		g_curr_event = EVT_STATUS;
	}
	//解析故障指令
	else if(strcmp((char*)uart_buf,"FAULT") == 0)
	{
		g_curr_event = EVT_ERROR_TRIGGER;
	}
	//非法指令
	else
	{
		UART_SendString("CMD: ON/OFF/SPEEDxx/MODE GPIO/MODE PWM/DIR F/DIR R/STATUS/FAULT");
	}
	//清空串口缓冲区
	memset(uart_buf, 0, UART_BUF_SIZE);
	uart_index = 0;
	cmd_flag = 0;
}

//状态机处理
void Motor_FSM_Process(Motor_State *curr_state, Motor_Event event)
 {
	 //状态信息缓冲区
   char buf[64];
	 //按触发事件分支处理
   switch(event)
   {
		 //电机启动
     case EVT_ON:
			 //故障状态禁止启动
         if(*curr_state == STATE_ERROR)
         {
             UART_SendString("ERROR: Can't ON in ERROR state");
         }
         else if(*curr_state == STATE_STOP || *curr_state == STATE_GPIO_DRIVE || *curr_state == STATE_PWM_DRIVE)
         {
             *curr_state = STATE_FORWARD;
             Motor_Forward();
             UART_SendString("Motor ON");
         }
         break;
				 //电机停止
     case EVT_OFF:
         Motor_Stop();
         *curr_state = STATE_STOP;
         UART_SendString("Motor OFF");
         break;
		 //切换为GPIO驱动模式
     case EVT_MODE_GPIO:
         if(*curr_state == STATE_FORWARD || *curr_state == STATE_REVERSE || *curr_state == STATE_ERROR)
         {
             UART_SendString("ERROR: Can't switch mode in running/ERROR state");
         }
         else
         {
             *curr_state = STATE_GPIO_DRIVE;
             UART_SendString("Switch to GPIO Mode");
         }
         break;
				 //切换PWM驱动模式
     case EVT_MODE_PWM:
         if(*curr_state == STATE_FORWARD || *curr_state == STATE_REVERSE || *curr_state == STATE_ERROR)
         {
             UART_SendString("ERROR: Can't switch mode in running/ERROR state");
         }
         else
         {
             *curr_state = STATE_PWM_DRIVE;
             UART_SendString("Switch to PWM Mode (PID)");
         }
         break;
				 //切换正转方向
     case EVT_DIR_FORWARD:
         if(*curr_state == STATE_STOP || *curr_state == STATE_ERROR)
         {
             UART_SendString("ERROR: Can't change dir in STOP/ERROR state");
         }
         else
         {
             *curr_state = STATE_FORWARD;
             Motor_Forward();
             UART_SendString("Direction: FORWARD");
         }
         break;
				 //切换反转方向
     case EVT_DIR_REVERSE:
         if(*curr_state == STATE_STOP || *curr_state == STATE_ERROR)
         {
             UART_SendString("ERROR: Can't change dir in STOP/ERROR state");
         }
         else
         {
             *curr_state = STATE_REVERSE;
             Motor_Backward();
             UART_SendString("Direction: REVERSE");
         }
         break;
				 //设置速度
     case EVT_SPEED:
         if(*curr_state == STATE_GPIO_DRIVE || *curr_state == STATE_STOP || *curr_state == STATE_ERROR)
         {
             UART_SendString("ERROR: Can't set speed in GPIO/STOP/ERROR state");
         }
         else
         {
             sprintf(buf, "Target RPM: %.0f | Speed: %d%%", pid.target, set_speed);
             UART_SendString(buf);
         }
         break;
				 //查询状态
     case EVT_STATUS:
         {
             const char* state_names[] = {"STOP", "GPIO", "PWM", "FORWARD", "REVERSE", "ERROR"};
             sprintf(buf, "State: %s | RPM: %.1f | Target: %.1f",
                     state_names[*curr_state], motor_rpm, pid.target);
             UART_SendString(buf);
             break;
         }
				 //触发故障
     case EVT_ERROR_TRIGGER:
         Motor_Stop();
         *curr_state = STATE_ERROR;
         UART_SendString("FAULT: Enter ERROR state");
         break;
     default:
         break;
     }
 }

//串口中断回调函数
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
	
	//初始化
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
	HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
	HAL_UART_Receive_IT(&huart1, uart_buf, 1);
	Motor_Stop();
	UART_SendString("Task6 FSM Ready");
	last_tick = HAL_GetTick();
	last_cnt = __HAL_TIM_GET_COUNTER(&htim2);
	HAL_UART_Receive_IT(&huart1, uart_buf, 1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
		//串口指令解析
		if(cmd_flag == 1)
		{
			//指令解析，生成事件
			Parse_CMD();
			//事件驱动状态机处理
			Motor_FSM_Process(&g_curr_state, g_curr_event);
			//重置解析标志
			cmd_flag = 0;
			//清空缓冲区
			memset(uart_buf, 0, UART_BUF_SIZE);
		}
		//编码器实际测速
		Encoder_UpdateSpeed();
		//硬件故障检测
		Motor_Event fault_evt = EVT_NONE;
		//堵转判断条件
     if((g_curr_state == STATE_FORWARD || g_curr_state == STATE_REVERSE) && motor_rpm < 1.0f && pid.output > 50)
     {
         fault_evt = EVT_ERROR_TRIGGER;
     }
		 //故障事件处理
     if(fault_evt != EVT_NONE)
     {
         Motor_FSM_Process(&g_curr_state, fault_evt);
     }
		 //普通事件处理
     else if(g_curr_event != EVT_NONE)
     {
         Motor_FSM_Process(&g_curr_state, g_curr_event);
         g_curr_event = EVT_NONE;
     }
     // PID
     if(g_curr_state == STATE_PWM_DRIVE || g_curr_state == STATE_FORWARD || g_curr_state == STATE_REVERSE)
     {
			 //传入实际转速
         pid.actual = motor_rpm;
			 //执行PID计算
         PID_Calc(&pid);
         float pwm_out = pid.output;
         if(pwm_out > PWM_PERIOD) pwm_out = PWM_PERIOD;
         if(pwm_out < 0) pwm_out = 0;
			 //转换为PWM占空比
         set_speed = (uint16_t)pwm_out;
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
