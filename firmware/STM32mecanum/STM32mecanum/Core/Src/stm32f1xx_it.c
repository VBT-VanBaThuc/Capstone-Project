/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f1xx_it.c
  * @brief   Interrupt Service Routines.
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
#include "stm32f1xx_it.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "smc_control.h"
#include "protocol.h"
#include "Motor.h"
#include "encoder.h"
#include "Kinematics.h"
#include "control.h"
#include <string.h>
#include "MPU6050_HCM5883L.h"
#include "Madgwick_filter.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern TIM_HandleTypeDef htim2;
extern DMA_HandleTypeDef hdma_usart2_rx;
extern DMA_HandleTypeDef hdma_usart2_tx;
extern UART_HandleTypeDef huart2;
/* USER CODE BEGIN EV */
extern volatile bool g_control_flag;
extern volatile float g_yaw_for_control;
extern volatile bool g_motor_control_enabled;

extern PIDStruct MotorPID[4];
/* USER CODE END EV */

/******************************************************************************/
/*           Cortex-M3 Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */

  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
   while (1)
  {
  }
  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
  * @brief This function handles Hard fault interrupt.
  */
void HardFault_Handler(void)
{
  /* USER CODE BEGIN HardFault_IRQn 0 */

  /* USER CODE END HardFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_HardFault_IRQn 0 */
    /* USER CODE END W1_HardFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Memory management fault.
  */
void MemManage_Handler(void)
{
  /* USER CODE BEGIN MemoryManagement_IRQn 0 */

  /* USER CODE END MemoryManagement_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_MemoryManagement_IRQn 0 */
    /* USER CODE END W1_MemoryManagement_IRQn 0 */
  }
}

/**
  * @brief This function handles Prefetch fault, memory access fault.
  */
void BusFault_Handler(void)
{
  /* USER CODE BEGIN BusFault_IRQn 0 */

  /* USER CODE END BusFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_BusFault_IRQn 0 */
    /* USER CODE END W1_BusFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Undefined instruction or illegal state.
  */
void UsageFault_Handler(void)
{
  /* USER CODE BEGIN UsageFault_IRQn 0 */

  /* USER CODE END UsageFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_UsageFault_IRQn 0 */
    /* USER CODE END W1_UsageFault_IRQn 0 */
  }
}

/**
  * @brief This function handles System service call via SWI instruction.
  */
void SVC_Handler(void)
{
  /* USER CODE BEGIN SVCall_IRQn 0 */

  /* USER CODE END SVCall_IRQn 0 */
  /* USER CODE BEGIN SVCall_IRQn 1 */

  /* USER CODE END SVCall_IRQn 1 */
}

/**
  * @brief This function handles Debug monitor.
  */
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}

/**
  * @brief This function handles Pendable request for system service.
  */
void PendSV_Handler(void)
{
  /* USER CODE BEGIN PendSV_IRQn 0 */

  /* USER CODE END PendSV_IRQn 0 */
  /* USER CODE BEGIN PendSV_IRQn 1 */

  /* USER CODE END PendSV_IRQn 1 */
}

/**
  * @brief This function handles System tick timer.
  */
void SysTick_Handler(void)
{
  /* USER CODE BEGIN SysTick_IRQn 0 */

  /* USER CODE END SysTick_IRQn 0 */
  HAL_IncTick();
  /* USER CODE BEGIN SysTick_IRQn 1 */

  /* USER CODE END SysTick_IRQn 1 */
}

/******************************************************************************/
/* STM32F1xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32f1xx.s).                    */
/******************************************************************************/

/**
  * @brief This function handles DMA1 channel6 global interrupt.
  */
void DMA1_Channel6_IRQHandler(void)
{
  /* USER CODE BEGIN DMA1_Channel6_IRQn 0 */

  /* USER CODE END DMA1_Channel6_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart2_rx);
  /* USER CODE BEGIN DMA1_Channel6_IRQn 1 */

  /* USER CODE END DMA1_Channel6_IRQn 1 */
}

/**
  * @brief This function handles DMA1 channel7 global interrupt.
  */
void DMA1_Channel7_IRQHandler(void)
{
  /* USER CODE BEGIN DMA1_Channel7_IRQn 0 */

  /* USER CODE END DMA1_Channel7_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart2_tx);
  /* USER CODE BEGIN DMA1_Channel7_IRQn 1 */

  /* USER CODE END DMA1_Channel7_IRQn 1 */
}

/**
  * @brief This function handles TIM2 global interrupt.
  */

void TIM2_IRQHandler(void)
{
  /* USER CODE BEGIN TIM2_IRQn 0 */

  /* USER CODE END TIM2_IRQn 0 */
  HAL_TIM_IRQHandler(&htim2);
  /* USER CODE BEGIN TIM2_IRQn 1 */
	static uint32_t isr_tick_counter = 0;
  isr_tick_counter++;
	// 1. C?p nh?t t?c d? bánh xe t? encoder
	updateMotorSpeed(5);  // 5 ms - dúng v?i chu k? Timer

  float motorFeedback[4];
  motorFeedback[0] = encoders[0].rpm; //rpm
  motorFeedback[1] = encoders[1].rpm;
  motorFeedback[2] = encoders[2].rpm;
  motorFeedback[3] = encoders[3].rpm;

  float carVel[3];
  solveFK(motorFeedback, carVel); // rad/s sai ->m/s

  robot_measured.vx = carVel[0];
  robot_measured.vy = carVel[1];
  robot_measured.omega = carVel[2]; //rad/s


		if (g_motor_control_enabled) 
    {
    /*    
				float dt = 0.005f;
        float cos_theta = cosf(robot_current.theta);
        float sin_theta = sinf(robot_current.theta);
        float vx_global = robot_measured.vx * cos_theta - robot_measured.vy * sin_theta;
        float vy_global = robot_measured.vx * sin_theta + robot_measured.vy * cos_theta;
        robot_current.x += vx_global * dt;
        robot_current.y += vy_global * dt;
		*/			  
				if ((isr_tick_counter % 2) == 0)
        {
            /*odomSender.x = robot_current.x;
            odomSender.y = robot_current.y;
            odomSender.theta = robot_current.theta;
            
            sendOdometryFeedback(&odomSender, &huart2);
						*/
						velFeedbackSender.vx = robot_measured.vx;
            velFeedbackSender.vy = robot_measured.vy;
            velFeedbackSender.omega_z = g_current_gyro_z; 
            
            sendVelocityFeedback(&velFeedbackSender, &huart2);
        }
				
				robot_command.vx = receiver.vx;
        robot_command.vy = receiver.vy;
        robot_command.omega = receiver.omega;

        float smc_cmd[3] = {robot_command.vx, robot_command.vy, robot_command.omega}; //m/s 

				float motorTargetRPM_ideal[4];
				solveIK(smc_cmd, motorTargetRPM_ideal);
				
				float motorTargetRPM_limited[4];
				Limit_Wheel_Speeds(motorTargetRPM_ideal, motorTargetRPM_limited);
				
        // 8. Ðieu khien PID bánh xe
        PIDControl(motorTargetRPM_limited, motorFeedback, MotorPID);
				
     }
				g_control_flag = true;     		
  /* USER CODE END TIM2_IRQn 1 */
}

/**
  * @brief This function handles USART2 global interrupt.
  */
void USART2_IRQHandler(void)
{
  /* USER CODE BEGIN USART2_IRQn 0 */
	/*	  uint32_t tmp_flag = 0;
		  uint32_t temp;*/
  /* USER CODE END USART2_IRQn 0 */
  HAL_UART_IRQHandler(&huart2);
  /* USER CODE BEGIN USART2_IRQn 1 */

  /* USER CODE END USART2_IRQn 1 */
}

// Khi DMA nhan du HX_CMD_LEN byte, HAL se goi callback này
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        // 1) X? lý gi?i mã
        receiver.len = HX_CMD_LEN;
        decodeCommand(&receiver);

        // 2) Restart DMA ngay d? dón gói ti?p theo
        HAL_UART_Receive_DMA(&huart2,
                             receiver.rxBuffer,
                             HX_CMD_LEN);
    }
}

/**
  * @brief This function handles EXTI line[15:10] interrupts.
  */
void EXTI15_10_IRQHandler(void)
{
  /* USER CODE BEGIN EXTI15_10_IRQn 0 */

  /* USER CODE END EXTI15_10_IRQn 0 */
  HAL_GPIO_EXTI_IRQHandler(HALL_D2_Pin);
  HAL_GPIO_EXTI_IRQHandler(HALL_C2_Pin);
  HAL_GPIO_EXTI_IRQHandler(HALL_B2_Pin);
  HAL_GPIO_EXTI_IRQHandler(HALL_A2_Pin);
  /* USER CODE BEGIN EXTI15_10_IRQn 1 */

  /* USER CODE END EXTI15_10_IRQn 1 */
}

/* USER CODE BEGIN 1 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	if (GPIO_Pin == HALL_A2_Pin)
	{  // Encoder A
		GPIO_PinState A_level = HAL_GPIO_ReadPin(HALL_A2_GPIO_Port, HALL_A2_Pin);
		GPIO_PinState B_level = HAL_GPIO_ReadPin(HALL_A1_GPIO_Port, HALL_A1_Pin);

	    if (ENCODER_A_DIR)
	    {
	      if (A_level)
	      {
	        if (B_level)
	        {
	        	encoders[ENCODER_A_INDEX].counter++;
	        }
	        else
	        {
	        	encoders[ENCODER_A_INDEX].counter--;
	        }
	      }
	      else
	      {
	        if (B_level)
	        {
	        	encoders[ENCODER_A_INDEX].counter--;
	        }
	        else
	        {
	        	encoders[ENCODER_A_INDEX].counter++;
	        }
	      }
	    }
	    else
	    {
	      if (A_level)
	      {
	        if (B_level)
	        {
	        	encoders[ENCODER_A_INDEX].counter--;
	        }
	        else
	        {
	        	encoders[ENCODER_A_INDEX].counter++;
	        }
	      }
	      else
	      {
	        if (B_level)
	        {
	        	encoders[ENCODER_A_INDEX].counter++;
	        }
	        else
	        {
	        	encoders[ENCODER_A_INDEX].counter--;
	        }
	      }
	    }
	}
	else if (GPIO_Pin == HALL_B2_Pin)
	{  // Encoder B
		GPIO_PinState A_level = HAL_GPIO_ReadPin(HALL_B2_GPIO_Port, HALL_B2_Pin);
		GPIO_PinState B_level = HAL_GPIO_ReadPin(HALL_B1_GPIO_Port, HALL_B1_Pin);
		if (ENCODER_B_DIR)
		    {
		      if (A_level)
		      {
		        if (B_level)
		        {
		        	encoders[ENCODER_B_INDEX].counter++;
		        }
		        else
		        {
		        	encoders[ENCODER_B_INDEX].counter--;
		        }
		      }
		      else
		      {
		        if (B_level)
		        {
		        	encoders[ENCODER_B_INDEX].counter--;
		        }
		        else
		        {
		        	encoders[ENCODER_B_INDEX].counter++;
		        }
		      }
		    }
		    else
		    {
		      if (A_level)
		      {
		        if (B_level)
		        {
		        	encoders[ENCODER_B_INDEX].counter--;
		        }
		        else
		        {
		        	encoders[ENCODER_B_INDEX].counter++;
		        }
		      }
		      else
		      {
		        if (B_level)
		        {
		        	encoders[ENCODER_B_INDEX].counter++;
		        }
		        else
		        {
		        	encoders[ENCODER_B_INDEX].counter--;
		        }
		      }
		    }
	}
	else if (GPIO_Pin == HALL_C2_Pin)
	{  // Encoder C
		GPIO_PinState A_level = HAL_GPIO_ReadPin(HALL_C2_GPIO_Port, HALL_C2_Pin);
		GPIO_PinState B_level = HAL_GPIO_ReadPin(HALL_C1_GPIO_Port, HALL_C1_Pin);
		if (ENCODER_C_DIR)
		    {
		      if (A_level)
		      {
		        if (B_level)
		        {
		        	encoders[ENCODER_C_INDEX].counter++;
		        }
		        else
		        {
		        	encoders[ENCODER_C_INDEX].counter--;
		        }
		      }
		      else
		      {
		        if (B_level)
		        {
		        	encoders[ENCODER_C_INDEX].counter--;
		        }
		        else
		        {
		        	encoders[ENCODER_C_INDEX].counter++;
		        }
		      }
		    }
		    else
		    {
		      if (A_level)
		      {
		        if (B_level)
		        {
		        	encoders[ENCODER_C_INDEX].counter--;
		        }
		        else
		        {
		        	encoders[ENCODER_C_INDEX].counter++;
		        }
		      }
		      else
		      {
		        if (B_level)
		        {
		        	encoders[ENCODER_C_INDEX].counter++;
		        }
		        else
		        {
		        	encoders[ENCODER_C_INDEX].counter--;
		        }
		      }
		    }
	}
	else if (GPIO_Pin == HALL_D2_Pin)
	{  // Encoder D
		GPIO_PinState A_level = HAL_GPIO_ReadPin(HALL_D2_GPIO_Port, HALL_D2_Pin);
		GPIO_PinState B_level = HAL_GPIO_ReadPin(HALL_D1_GPIO_Port, HALL_D1_Pin);
		if (ENCODER_D_DIR)
		    {
		      if (A_level)
		      {
		        if (B_level)
		        {
		        	encoders[ENCODER_D_INDEX].counter++;
		        }
		        else
		        {
		        	encoders[ENCODER_D_INDEX].counter--;
		        }
		      }
		      else
		      {
		        if (B_level)
		        {
		        	encoders[ENCODER_D_INDEX].counter--;
		        }
		        else
		        {
		        	encoders[ENCODER_D_INDEX].counter++;
		        }
		      }
		    }
		    else
		    {
		      if (A_level)
		      {
		        if (B_level)
		        {
		        	encoders[ENCODER_D_INDEX].counter--;
		        }
		        else
		        {
		        	encoders[ENCODER_D_INDEX].counter++;
		        }
		      }
		      else
		      {
		        if (B_level)
		        {
		        	encoders[ENCODER_D_INDEX].counter++;
		        }
		        else
		        {
		        	encoders[ENCODER_D_INDEX].counter--;
		        }
		      }
		    }
	}
	else
	{

	}

}
/* USER CODE END 1 */
