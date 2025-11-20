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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include "string.h"
#include "math.h"
#include "pid.h"
#include "kalman.h"
#include "angle_process.h"
#include "motor_control.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */



/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define TCA9548A_ADDR 0x70
#define AS5600_ADDR 0x36
#define RAW_ANGLE_REGISTER 0x0C

#define RX_SIZE 85

#define DIR_PORT GPIOA
#define DIR_PIN  GPIO_PIN_9
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */




/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart2_rx;

/* USER CODE BEGIN PV */
Kalman_filter motor1, motor2, motor3;
PIDStruct motor2_PID, motor3_PID;



// read angle
//uint8_t buffer[2] = {0}; 
//uint16_t prev_angle1 = 0, prev_angle2 = 0, prev_angle3 = 0;
uint16_t pulse_length_servo = 499; float angle_servo = 0;
//int16_t rotation_count1 = 0, rotation_count2 =0, rotation_count3 = 0;


// PID
float angle_val1, angle_val2, angle_val3;
float prev_angle1_PID = 0;//, prev_angle2_PID = 0, prev_angle_PID3 = 0;
float error1, error2, error3;
float integral1;//, integral2, integral3;
float derivative1;//, derivative2, derivative3;
float prev_error1 = 0;// prev_error2 = 0, prev_error3 = 0;


float setpoint1, setpoint2, setpoint3, setpoint4, angle_trajec_servo = 0.0;
float output1, output2, output3;

float Ts = 0.02;
float Kp1 = 50.0,  Ki1 = 0, Kd1 = 0.001;
//float Kp2 = 20.0,  Ki2 = 0, Kd2 = 0.01;
//float Kp3 = 20.0,  Ki3 = 0, Kd3 = 0.01;


float theta1_min = -366, theta1_max = 1145;
float theta2_min = -40, theta2_max = 600;
float theta3_min = 230, theta3_max = 870;

float step_resolution = 0.1125;

uint8_t rxBuffer[RX_SIZE] ={0};
uint8_t flag_change_PID2 = 1, flag_change_PID3 = 1;
uint8_t flag_cmd_send_data_uart = 0;

uint8_t flag_trajectory_stepper = 0;

volatile uint8_t g_is_trajectory_active = 0; 
volatile uint32_t g_data_starvation_counter = 0;
volatile uint32_t g_i2c_read_errors = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_I2C2_Init(void);
/* USER CODE BEGIN PFP */
//void send_floats(UART_HandleTypeDef *huart, float f1, float f2, float f3, float f4, uint8_t mode);
//PID
//void initPID(PIDStruct* stru);
//void resetPID(PIDStruct* stru);
//void updatePID(PIDStruct* stru);
//void Set_speed_motor(uint8_t channel, float base_duty_percent);


//void kalman_init(Kalman_filter *kf, float x0, float Q, float R);
//float kalman_update(Kalman_filter *kf, float z);
//float deadband_filter(Kalman_filter *kf, float new_angle);
//float kalman_deadband_filter(Kalman_filter *kf, float raw_angle) ;


/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */


//----UART-DMA----//
#define start_byte 0xAA
#define end_byte 0x55
uint8_t Addr, CMD, CMD2;




#define BUFFER_SIZE 5

// Bộ đệm A
float val_s1_A[BUFFER_SIZE], val_s2_A[BUFFER_SIZE], val_s3_A[BUFFER_SIZE], val_s4_A[BUFFER_SIZE];
// Bộ đệm B
float val_s1_B[BUFFER_SIZE], val_s2_B[BUFFER_SIZE], val_s3_B[BUFFER_SIZE], val_s4_B[BUFFER_SIZE];


volatile uint8_t CMD_A, CMD_B;
volatile float *p_val_s1, *p_val_s2, *p_val_s3, *p_val_s4;
volatile uint8_t* p_CMD;

volatile uint8_t is_processing_buffer_A = 0;
volatile uint8_t is_processing_buffer_B = 0;
volatile uint32_t data_index = 0;


union {									// bytes[4] và f dùng chung b? nh?
    uint8_t bytes[4];
    float f;
} float_union;


uint8_t flag_PID1 = 0, flag_PID2 = 0, flag_PID3 = 0;

uint16_t  size_data = 0;// ,test_uart = 0;

uint32_t counter_uart = 0;




uint16_t test_timer = 0;

//uint8_t flag_send_OK_uart = 0, flag_send_angle_uart = 0;
uint8_t counter_data1 = 0, counter_data2 = 0;





void PID_control()
{
	if (flag_PID1)
					{
						angle_val1 = Get_AS5600_Angle_Degree(&hi2c2, 7);
						//angle_val1 = kalman_deadband_filter(&motor1, angle_val1);
						
						if(setpoint1 < -410)	setpoint1 = -410;
						if(setpoint1 > 410) 	setpoint1 = 410;
						
						error1 = setpoint1 - angle_val1;
						integral1 += Ts*error1;
						//derivative1 = (error1 - prev_error1)/Ts;
						
						derivative1 = -(angle_val1 - prev_angle1_PID)/Ts;
						//prev_angle_val1 = angle_val1;
						output1 = -( Kp1 * error1 + Ki1 * integral1 + Kd1*derivative1);

						
//						if(flag_trajectory_stepper)
//						{
//							if ((output1 <0) && (output1 > -500))
//							{
//								output1 = -300;	
//							}
//							if ((output1 > 0) && (output1 <500))
//							{
//								output1 = 500;
//							}
//						}
						
						if(fabs(error1) < 1)
						{
							Set_speed_stepper_motor(0);
						}
						else if (fabs(error1) > 0.5)
						{
							Set_speed_stepper_motor(0);
						}
						
						prev_angle1_PID = angle_val1;
					}
					
					if (flag_PID2)
					{
						angle_val2 = Get_AS5600_Angle_Degree(&hi2c2, 6);
						
						if(setpoint2 < -40)	setpoint2 = -40;
						if(setpoint2 > 560) 	setpoint2 = 560;
						
						error2 = setpoint2 - angle_val2;
						
						motor2_PID.req = setpoint2;
						motor2_PID.feedback = angle_val2;
						updatePID(&motor2_PID);
						
						output2 = motor2_PID.u;
						Set_speed_DC_motor(2, output2);
					}
										
					
					if (flag_PID3)
					{
						angle_val3 = Get_AS5600_Angle_Degree(&hi2c2, 5);
						
						if(setpoint3 < 260)		setpoint3 = 260;
						if(setpoint3 > 850) 	setpoint3 = 850;
						
						error3 = setpoint3 - angle_val3;					
						
						motor3_PID.req = setpoint3;
						motor3_PID.feedback = angle_val3;
						updatePID(&motor3_PID);
						
						output3 = motor3_PID.u;
						Set_speed_DC_motor(3, output3);
					}
					test_timer +=1;
					if(test_timer%10 == 0)
					{
						HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
					}
}



void send_floats(UART_HandleTypeDef *huart, float f1, float f2, float f3, float f4, uint8_t mode) {
    uint8_t buffer[17];  // 1 byte header + 12 byte float
		//buffer[0] = 'R'; 
		buffer[0] = mode ? 0xAA : 0xA5;  // Byte đánh dấu bắt đầu
    memcpy(&buffer[1], &f1, 4);
    memcpy(&buffer[5], &f2, 4);
    memcpy(&buffer[9], &f3, 4);
		memcpy(&buffer[13], &f4, 4);
		

    HAL_UART_Transmit(huart, buffer, 17, HAL_MAX_DELAY);

}

void set_angle_servo_theta4(float angle)
{

		angle_trajec_servo = angle;
		pulse_length_servo = (500 + (( angle_trajec_servo )* 2000) / 180) -1 ;
		__HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, pulse_length_servo);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	if(huart->Instance == USART2)
	{	
			
			size_data = Size;
			if((Size == 85) && (rxBuffer[0] == start_byte) && (rxBuffer[84] == end_byte))
			{
				if ((rxBuffer[2] &0xF0) == 0xA0)
				{
					if (!is_processing_buffer_A)
					{
						memcpy(val_s1_A, rxBuffer + 3, 20);   // Copy 20 float (20 * 4 = 80 byte)
						memcpy(val_s2_A, rxBuffer + 23, 20);
						memcpy(val_s3_A, rxBuffer + 43, 20);
						memcpy(val_s4_A, rxBuffer + 63, 20);
							
						is_processing_buffer_A = 1;
						CMD_A = rxBuffer[2];
						g_is_trajectory_active = 1;
						flag_trajectory_stepper = 1;

					}
					else if (!is_processing_buffer_B)
					{
						memcpy(val_s1_B, rxBuffer + 3, 20);
						memcpy(val_s2_B, rxBuffer + 23, 20);
						memcpy(val_s3_B, rxBuffer + 43, 20);
						memcpy(val_s4_B, rxBuffer + 63, 20);
						is_processing_buffer_B = 1;
						CMD_B = rxBuffer[2];
					}

				}
				
				//change param  PID trajectory
				if (flag_change_PID2)
				{
					flag_change_PID2 = 0;
					
					motor2_PID.Kp = 3.0f;
					motor2_PID.Ki = 0.25f;
					motor2_PID.Kd =  4.5f;

				}
				
				if (flag_change_PID3)
				{
					flag_change_PID3 = 0;
					
					motor3_PID.Kp = 3.0f;
					motor3_PID.Ki = 0.25f;
					motor3_PID.Kd =  4.5f;
				}
				
				

		
				
				if ((rxBuffer[2] &0xF0) == 0xB0)
				{
					send_floats(&huart2,angle_val1, angle_val2, angle_val3, angle_trajec_servo -90,  1);
				}
				
				if ((rxBuffer[2] &0xF0) == 0xC0)
				{
					for (int i = 0; i < 4; i++) {
							float_union.bytes[i] = rxBuffer[i+3];
					}
					uint32_t channel_servo;
					
					angle_servo = float_union.f;
					
					if ((rxBuffer[2] & 0x0F) == (1<<0))	
					{
						channel_servo = TIM_CHANNEL_1;
					}						
					else if((rxBuffer[2] & 0x0F) == (1<<1))	
					{
						channel_servo = TIM_CHANNEL_3;
					}
					else if((rxBuffer[2] & 0x0F) == (1<<2))	
					{
						channel_servo = TIM_CHANNEL_4;
						angle_trajec_servo = angle_servo;
					}
					else
					{
						goto endtask;
					}
					
					angle_servo = float_union.f;
					pulse_length_servo = (500 + (angle_servo * 2000) / 180) -1 ;
					__HAL_TIM_SET_COMPARE(&htim4, channel_servo, pulse_length_servo);
					
					char text[] = "OK_servo\r\n";
					HAL_UART_Transmit(&huart2, (uint8_t*)text, sizeof(text) - 1, 100);
					
					endtask:{}
				}
				
			}
			HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rxBuffer, RX_SIZE);
					
			
	}
}

volatile uint8_t flag_send_uart = 0;
volatile uint8_t flag_run_PID_loop = 0;
float uart_data_to_send[4];
uint8_t uart_mode_to_send;

uint32_t idx_data = 0;

//float val_check[40] = {0};
//uint8_t val_flag_check_A[40] = {0};
//uint32_t idx_check = 0;


void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
 {
    if (htim->Instance == TIM4) {  // Kiểm tra đúng Timer 4
					
					if (is_processing_buffer_A)
					{
						p_val_s1 = val_s1_A;
						p_val_s2 = val_s2_A;
						p_val_s3 = val_s3_A;
						p_val_s4 = val_s4_A;
						p_CMD = &CMD_A;
						
						
					}
					else if (is_processing_buffer_B)
					{
						p_val_s1 = val_s1_B;
						p_val_s2 = val_s2_B;
						p_val_s3 = val_s3_B;
						p_val_s4 = val_s4_B;
						p_CMD = &CMD_B;
					}
					else
					{
						if (g_is_trajectory_active)
							{
									g_data_starvation_counter++;
							}
						goto end_task;
					}
					
//					if (data_index == 0)
//					{
//						char ready_signal[] = "OK\r\n"; 
//						HAL_UART_Transmit(&huart2, (uint8_t*)ready_signal, sizeof(ready_signal) - 1, 10);
//					}
			
					uint8_t current_CMD = *p_CMD;
					setpoint1 = (current_CMD & (1<<0)) ? (p_val_s1[data_index] * step_resolution) : (p_val_s1[0] * step_resolution);
					setpoint2 = (current_CMD & (1<<1)) ? (p_val_s2[data_index] ) : (p_val_s2[0]);
					setpoint3 = (current_CMD & (1<<2)) ? (p_val_s3[data_index] ) : (p_val_s3[0]);
					setpoint4 = 90 + ((current_CMD & (1<<3)) ? (p_val_s4[data_index]) : (p_val_s4[0]));
					
					data_index ++;
					
					if (data_index >= 5)
					{

						data_index = 0;
//						val_check[idx_check] = setpoint2;
//						val_flag_check_A[idx_check] = is_processing_buffer_B;
//						idx_check++;
						
//						char ready_signal[] = "OK\r\n"; 
//						HAL_UART_Transmit(&huart2, (uint8_t*)ready_signal, sizeof(ready_signal) - 1, 10);
						flag_cmd_send_data_uart = 1;
						
											
						
						if (is_processing_buffer_A && p_CMD == &CMD_A)
						{
							is_processing_buffer_A = 0;
						}
						else if (is_processing_buffer_B && p_CMD == &CMD_B)
						{
							is_processing_buffer_B = 0;
						}

					}
					if (current_CMD == 0xA0)
					{
						is_processing_buffer_A = 0;
						is_processing_buffer_B = 0;
						data_index = 0;
						g_is_trajectory_active = 0;
						flag_trajectory_stepper = 0;
						
						flag_cmd_send_data_uart = 1;
//						char ready_signal[] = "OK\r\n";
//							 
//						HAL_UART_Transmit(&huart2, (uint8_t*)ready_signal, sizeof(ready_signal) - 1, 10);
					}
			
						
					
					end_task:
					uart_data_to_send[0] = angle_val1;
					uart_data_to_send[1] = angle_val2;
					uart_data_to_send[2] = angle_val3;
					uart_data_to_send[3] = angle_trajec_servo -90 ;
					
					
					flag_run_PID_loop = 1;
					//PID_control();
					set_angle_servo_theta4(setpoint4);
//					
				
			}
		}
 
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
	
		if (GPIO_Pin == GPIO_PIN_0) {  // Kiểm tra xem có đúng chân PB0 không
			
			angle_val1 = Get_AS5600_Angle_Degree(&hi2c2, 7);
			Angle_Reset(0x07);
			//rotation_count1 = -2;
			
			setpoint1 = 0;
			flag_PID1 = 1;
			
			HAL_NVIC_DisableIRQ(EXTI0_IRQn); 

			
    }
		
    if (GPIO_Pin == GPIO_PIN_1) {  // Kiểm tra xem có đúng chân PB1 không
			//Set_speed_motor(2,-30);

			angle_val2 = Get_AS5600_Angle_Degree(&hi2c2, 6);
			Angle_Reset(0x06);
			//rotation_count2 =1;
			
			setpoint2 = 550;
			flag_PID2 = 1;
			motor2_PID.Kp = 3.0f;
			motor2_PID.Ki = 0.15f;
			motor2_PID.Kp = 3.0f;
			
			HAL_NVIC_DisableIRQ(EXTI1_IRQn); 
    }
		
		if (GPIO_Pin == GPIO_PIN_7) {  // Kiểm tra xem có đúng chân PA7 không
			
			angle_val3 = Get_AS5600_Angle_Degree(&hi2c2, 5);
			Angle_Reset(0x05);
			//rotation_count3 =2;
			setpoint3 = 820;
			flag_PID3 = 1;
			
			motor3_PID.Kp = 3.0f;
			motor3_PID.Ki = 0.15f;
			motor3_PID.Kp = 3.0f;
			
			HAL_NVIC_DisableIRQ(EXTI9_5_IRQn); 

			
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
  MX_DMA_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART2_UART_Init();
  MX_I2C2_Init();
  /* USER CODE BEGIN 2 */
	HAL_UARTEx_ReceiveToIdle_DMA(&huart2, rxBuffer, RX_SIZE);
	__HAL_DMA_DISABLE_IT(&hdma_usart2_rx, DMA_IT_HT); 

	
//	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);  // Đặt mức cao trước

	Set_speed_stepper_motor(800);
	//Set_Stepper_Speed(800);
//	Set_speed_motor(2, 30);  //duty_cycle
//	Set_speed_motor(3, 30);
	
	//Kalman_filter motor1, motor2, motor3;
	kalman_init(&motor1, 0, 0.05f, 0.05f);
	kalman_init(&motor2, 600, 0.05f, 0.05f);
	kalman_init(&motor3, 865, 0.05f, 0.05f);
	setpoint4 = 0;
	set_angle_servo_theta4(setpoint4);
	
	// setting PID init motor2
	initPID(&motor2_PID);
	
	motor2_PID.Kp = 3.0f;
	motor2_PID.Ki = 0.025f;
	motor2_PID.Kd =  8.5f;
	motor2_PID.u_max = 60.0f;
	motor2_PID.u_min = -60.0f;
	
	// setting PID init motor2
	initPID(&motor3_PID);
	
	motor3_PID.Kp = 3.0f;
	motor3_PID.Ki = 0.022f;
	motor3_PID.Kd =  13.0f;
	motor3_PID.u_max = 60.0f;
	motor3_PID.u_min = -60.0f;
	
	
//	angle_val1 = 0;
//	angle_val2 = 550;
//	angle_val3 = 840;
	
//	flag_PID3 = 1;
//	setpoint3 = 500;
	Set_speed_DC_motor(2, 30);
	
	
//	flag_PID2 = 1;
//	setpoint2 = 500;
	Set_speed_DC_motor(3, 30);

	
	
	
	
	
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
		if (flag_send_uart)
		{
			flag_send_uart = 0; 
			send_floats(&huart2, uart_data_to_send[0], uart_data_to_send[1], uart_data_to_send[2], uart_data_to_send[3], uart_mode_to_send);
		}
				
		if (flag_cmd_send_data_uart)
		{
			flag_cmd_send_data_uart = 0;
			char ready_signal[] = "OK\r\n"; 
			HAL_UART_Transmit(&huart2, (uint8_t*)ready_signal, sizeof(ready_signal) - 1, 10);
		}
		
		if (flag_run_PID_loop)
		{
			flag_run_PID_loop = 0;
			PID_control();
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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 71;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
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
  sConfigOC.Pulse = 499;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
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
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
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
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 3599;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1799;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */
HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 3599;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1799;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 71;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 19999;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_OC_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 832;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_TIMING;
  sConfigOC.Pulse = 14999;
  if (HAL_TIM_OC_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1499;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */
	HAL_TIM_Base_Start_IT(&htim4);
	
	HAL_TIM_OC_Start_IT(&htim4, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);
  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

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
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel6_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel6_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel6_IRQn);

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
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PA7 */
  GPIO_InitStruct.Pin = GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB0 PB1 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : PA9 PA10 PA11 */
  GPIO_InitStruct.Pin = GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);

  HAL_NVIC_SetPriority(EXTI1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI1_IRQn);

  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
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
