/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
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
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "headfile.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
int distanceA;
int distanceB;
int Encoder_cntB;
int Encoder_cntA;
key_str key[2];
uint8_t i;
uint8_t Tcount,mode=1,state=0;
_Bool stopsend=0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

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
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
	
  OLED_Init();
	/*jy60陀螺仪*/
	jy60_init();
	/*PID初始化*/
	pid_init(&motorA,DELTA_PID,20,12,5);
	motorA.iout_max = 200;        /* 电机A积分限幅 */
	motorA.error_threshold = 100; /* 电机A积分分离阈值 */
	HAL_Delay(10);
	pid_init(&motorB,DELTA_PID,20,12,5);
	motorB.iout_max = 200;        /* 电机B积分限幅 */
	motorB.error_threshold = 100; /* 电机B积分分离阈值 */
	HAL_Delay(10);
	pid_init(&angle,DELTA_PID,0.51,0.0023,0.28);
	angle.iout_max = 100;         /* 角度环积分限幅 */
	angle.error_threshold = 30;   /* 角度环积分分离阈值 */
	HAL_Delay(10);	    
	
	//motor_target_set4(20,20);
	/*编码器初始化*/
  Encoder_init();
//	MPU6050_Init();
	/*开启PWM*/
  Motor_init();
	/*串口结合DMA收发不定长数据*/
	HAL_UARTEx_ReceiveToIdle_DMA(&huart1,receiveData,sizeof(receiveData));
	
	HAL_TIM_Base_Start_IT(&htim3);
	
//printf("%.2f,%.3f,%.2f\n",angle.p,angle.i,angle.d);	
//motor_target_set4(0,0);
	//防止按键上电触发
	HAL_Delay(20);
	key[0].key_flag=0;
	key[1].key_flag=0;
  /* USER CODE END 2 */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
		uint8_t dataRc;
/*读取角度*/
//	OLED_ShowSignedNum(1,1, Encoder_cntA, 2);
//  OLED_ShowSignedNum(2,1,Encoder_cntB,2);
//  OLED_ShowSignedNum(3,1, Encoder_cntA, 2);
//  OLED_ShowSignedNum(4,1,jy60_Yaw,2);	
//	motor_target_set4(20,20);
/*陀螺仪零飘*/
		if(cycle==2)
		{ 
		angle.now=jy60_Yaw+3.5;}
		else if(cycle==3)
		{ 
		angle.now=jy60_Yaw+4.5;}
		else if(cycle==4)
		{ 
		angle.now=jy60_Yaw+5.6;}
		
/*按键切换mode*/
		
		if(	key[0].key_flag==1) 
		{
			key[0].key_flag=0;
			OLED_Clear();
			mode++;
			can_init();
			if(mode>4)
			{
				mode=1;
				
			}
		}

  //OLED_ShowSignedNum(3, 4,jy60_Yaw,3);
	OLED_ShowSignedNum(3, 1,distanceA,4);	
  OLED_ShowSignedNum(4, 1,distanceB,4);	
/*按键启动停止*/
		if(	key[1].key_flag==1)
		{
			key[1].key_flag=0;
			OLED_Clear();
			can_init();
		  if(state==0)
			{
				state=1;
				motor_release();  /* 解除停止状态，允许PID控制 */
			}
			else{state=0;}
		}
		
//		OLED_ShowNum(1, 1, L3_state,1);
//		OLED_ShowNum(1, 2, L2_state,1);
//		OLED_ShowNum(1, 3, L1_state,1);
//		OLED_ShowNum(1, 4, M_state,1);
//		OLED_ShowNum(1, 5, R1_state,1);
//		OLED_ShowNum(1, 6, R2_state,1);
//		OLED_ShowNum(1, 7, R3_state,1);
/*mode切换*/
		
		if(mode==1||mode==2||mode==3)
		{
			/*Mode*/
			OLED_ShowString(1, 1, "Mode:");
			OLED_ShowNum(1, 6, mode,1);
			/*State*/
			OLED_ShowString(2, 1, "State:");
			/*显示里程*/
			// OLED_ShowString(3, 1, "DA:");
			// OLED_ShowNum(3, 4, distanceA,5);
			// OLED_ShowString(4, 1, "DB:");
			// OLED_ShowNum(4, 4, distanceB,5);
		// 	if(state==0)
		// 	{
		// 		OLED_ShowString(2, 7, "OFF");
		// 	}
		// 	else
    //   {
    //     OLED_ShowString(2, 7, "ON");
    //   }
		}else if(mode==4){
			/*Mode*/
			OLED_ShowString(1, 1, "Mode:");
			OLED_ShowNum(1, 6, mode,1);
			/*State*/
			OLED_ShowString(2, 1, "State:");
			// if(state==0)
			// {
			// 	OLED_ShowString(2, 7, "OFF");
			// }
			// else{
      //   OLED_ShowString(2, 7, "ON");
      // }
  			/*Cycleʾ*/
			// OLED_ShowString(3, 1, "Cycle:");
			// OLED_ShowNum(3, 7, cycle,1);
      /*Flag*/
			// OLED_ShowString(4, 1, "Flag:");
			// OLED_ShowNum(4, 6, state_flag,1);
		}
		if(state){
      OLED_ShowString(2, 7, "ON");
      if(mode==1)
		  {Carstart_M1();}
		  else if(mode==2)
		  {Carstart_M2();} 
		  else if(mode==3)
		  {Carstart_M3();} 
		  else if(mode==4)
		  {Carstart_M4();} 
		}else{
      stop2();
      OLED_ShowString(2, 7, "OFF");
    }//stop()->立即停止 |stop2()->平滑停止
/*vofa打印*/
//    printf("%.2f,%.2f\n",angle.now,angle.target);
/*oled显示参数*/
//		OLED_ShowNum(3, 1, angle.p*100,3);
//		OLED_ShowNum(3, 5, angle.i*100000,6);
//		OLED_ShowNum(3, 14, angle.d*100,3);
//		OLED_ShowSignedNum(4, 10, angle.now,3);
//		OLED_ShowSignedNum(4, 10, angle.target,3);
//    OLED_ShowNum(4, 1, state_flag,1);
//		OLED_ShowSignedNum(4, 3, Encoder_cntB,3);
//		OLED_ShowSignedNum(4, 7, Encoder_cntA,3);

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
