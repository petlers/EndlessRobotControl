/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f4xx_it.c
  * @brief   Interrupt Service Routines.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2021 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "stm32f4xx_it.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "tim.h"
#include "usart.h"

#include "remote_control.h"
#include "referee_system.h"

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
extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim6;
extern TIM_HandleTypeDef htim7;
extern TIM_HandleTypeDef htim8;
extern TIM_HandleTypeDef htim9;
extern TIM_HandleTypeDef htim11;
extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart3_rx;
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart3;
extern UART_HandleTypeDef huart6;
/* USER CODE BEGIN EV */

/* USER CODE END EV */

/******************************************************************************/
/*           Cortex-M4 Processor Interruption and Exception Handlers          */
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
  * @brief This function handles Pre-fetch fault, memory access fault.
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
/* STM32F4xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32f4xx.s).                    */
/******************************************************************************/

/**
  * @brief This function handles EXTI line0 interrupt.
  */
void EXTI0_IRQHandler(void)
{
  /* USER CODE BEGIN EXTI0_IRQn 0 */

  /* USER CODE END EXTI0_IRQn 0 */
  HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0);
  /* USER CODE BEGIN EXTI0_IRQn 1 */

  /* USER CODE END EXTI0_IRQn 1 */
}

/**
  * @brief This function handles EXTI line4 interrupt.
  */
void EXTI4_IRQHandler(void)
{
  /* USER CODE BEGIN EXTI4_IRQn 0 */

  /* USER CODE END EXTI4_IRQn 0 */
  HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_4);
  /* USER CODE BEGIN EXTI4_IRQn 1 */

  /* USER CODE END EXTI4_IRQn 1 */
}

/**
  * @brief This function handles DMA1 stream1 global interrupt.
  */
void DMA1_Stream1_IRQHandler(void)
{
  /* USER CODE BEGIN DMA1_Stream1_IRQn 0 */

  /* USER CODE END DMA1_Stream1_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart3_rx);
  /* USER CODE BEGIN DMA1_Stream1_IRQn 1 */

  /* USER CODE END DMA1_Stream1_IRQn 1 */
}

/**
  * @brief This function handles CAN1 RX0 interrupts.
  */
void CAN1_RX0_IRQHandler(void)
{
  /* USER CODE BEGIN CAN1_RX0_IRQn 0 */

  /* USER CODE END CAN1_RX0_IRQn 0 */
  HAL_CAN_IRQHandler(&hcan1);
  /* USER CODE BEGIN CAN1_RX0_IRQn 1 */

  /* USER CODE END CAN1_RX0_IRQn 1 */
}

/**
  * @brief This function handles CAN1 RX1 interrupt.
  */
void CAN1_RX1_IRQHandler(void)
{
  /* USER CODE BEGIN CAN1_RX1_IRQn 0 */

  /* USER CODE END CAN1_RX1_IRQn 0 */
  HAL_CAN_IRQHandler(&hcan1);
  /* USER CODE BEGIN CAN1_RX1_IRQn 1 */

  /* USER CODE END CAN1_RX1_IRQn 1 */
}

/**
  * @brief This function handles EXTI line[9:5] interrupts.
  */
void EXTI9_5_IRQHandler(void)
{
  /* USER CODE BEGIN EXTI9_5_IRQn 0 */

  /* USER CODE END EXTI9_5_IRQn 0 */
  HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_5);
  /* USER CODE BEGIN EXTI9_5_IRQn 1 */

  /* USER CODE END EXTI9_5_IRQn 1 */
}

/**
  * @brief This function handles TIM1 break interrupt and TIM9 global interrupt.
  */
void TIM1_BRK_TIM9_IRQHandler(void)
{
  /* USER CODE BEGIN TIM1_BRK_TIM9_IRQn 0 */

  /* USER CODE END TIM1_BRK_TIM9_IRQn 0 */
  HAL_TIM_IRQHandler(&htim1);
  HAL_TIM_IRQHandler(&htim9);
  /* USER CODE BEGIN TIM1_BRK_TIM9_IRQn 1 */

  /* USER CODE END TIM1_BRK_TIM9_IRQn 1 */
}

/**
  * @brief This function handles TIM1 trigger and commutation interrupts and TIM11 global interrupt.
  */
void TIM1_TRG_COM_TIM11_IRQHandler(void)
{
  /* USER CODE BEGIN TIM1_TRG_COM_TIM11_IRQn 0 */

  /* USER CODE END TIM1_TRG_COM_TIM11_IRQn 0 */
  HAL_TIM_IRQHandler(&htim1);
  HAL_TIM_IRQHandler(&htim11);
  /* USER CODE BEGIN TIM1_TRG_COM_TIM11_IRQn 1 */

  /* USER CODE END TIM1_TRG_COM_TIM11_IRQn 1 */
}

/**
  * @brief This function handles TIM3 global interrupt.
  */
void TIM3_IRQHandler(void)
{
  /* USER CODE BEGIN TIM3_IRQn 0 */

  /* USER CODE END TIM3_IRQn 0 */
  HAL_TIM_IRQHandler(&htim3);
  /* USER CODE BEGIN TIM3_IRQn 1 */

  /* USER CODE END TIM3_IRQn 1 */
}

/**
  * @brief This function handles USART1 global interrupt.
  */
void USART1_IRQHandler(void)
{
  /* USER CODE BEGIN USART1_IRQn 0 */
	
	static uint16_t start_pos = 0;
	static uint16_t end_pos = 0;
	
  /* USER CODE END USART1_IRQn 0 */
  /* USER CODE BEGIN USART1_IRQn 1 */
	
	if(huart1.Instance->SR & UART_FLAG_IDLE) //空闲中断
	{
		__HAL_UART_CLEAR_IDLEFLAG(&huart1);
		
		//
		start_pos = end_pos; //上一次的结束位置作为当前的起始位置
		end_pos = REFEREE_BUF_LEN - __HAL_DMA_GET_COUNTER(&hdma_usart1_rx); //传输计数值作为当前的结束位置
		
		//
		PushToRefereeFIFOBuf(referee_buf, REFEREE_BUF_LEN, start_pos, end_pos);
	}
		
  /* USER CODE END USART1_IRQn 1 */
}

/**
  * @brief This function handles USART3 global interrupt.
  */
void USART3_IRQHandler(void)
{
  /* USER CODE BEGIN USART3_IRQn 0 */

  /* USER CODE END USART3_IRQn 0 */
  /* USER CODE BEGIN USART3_IRQn 1 */
	
	if(huart3.Instance->SR & UART_FLAG_IDLE) //空闲中断
	{
		__HAL_UART_CLEAR_IDLEFLAG(&huart3);
		
		//关闭DMA
		__HAL_DMA_DISABLE(&hdma_usart3_rx);
		
		if((DBUS_BUF_LEN-__HAL_DMA_GET_COUNTER(&hdma_usart3_rx))==18) //判断串口DMA接收数据个数
		{
			dbus_to_rc(dbus_buf,&rc_ctrl);
			rc_update_flag = 1;
			
			rc_to_robot(&rc_ctrl,&robot_ctrl);
		}

		//启动新的DMA传输
		__HAL_DMA_SET_COUNTER(&hdma_usart3_rx,DBUS_BUF_LEN);
		__HAL_DMA_ENABLE(&hdma_usart3_rx);
	}
	
  /* USER CODE END USART3_IRQn 1 */
}

/**
  * @brief This function handles TIM8 break interrupt and TIM12 global interrupt.
  */
void TIM8_BRK_TIM12_IRQHandler(void)
{
  /* USER CODE BEGIN TIM8_BRK_TIM12_IRQn 0 */

  /* USER CODE END TIM8_BRK_TIM12_IRQn 0 */
  HAL_TIM_IRQHandler(&htim8);
  /* USER CODE BEGIN TIM8_BRK_TIM12_IRQn 1 */

  /* USER CODE END TIM8_BRK_TIM12_IRQn 1 */
}

/**
  * @brief This function handles TIM6 global interrupt, DAC1 and DAC2 underrun error interrupts.
  */
void TIM6_DAC_IRQHandler(void)
{
  /* USER CODE BEGIN TIM6_DAC_IRQn 0 */

  /* USER CODE END TIM6_DAC_IRQn 0 */
  HAL_TIM_IRQHandler(&htim6);
  /* USER CODE BEGIN TIM6_DAC_IRQn 1 */

  /* USER CODE END TIM6_DAC_IRQn 1 */
}

/**
  * @brief This function handles TIM7 global interrupt.
  */
void TIM7_IRQHandler(void)
{
  /* USER CODE BEGIN TIM7_IRQn 0 */

  /* USER CODE END TIM7_IRQn 0 */
  HAL_TIM_IRQHandler(&htim7);
  /* USER CODE BEGIN TIM7_IRQn 1 */

  /* USER CODE END TIM7_IRQn 1 */
}

/**
  * @brief This function handles DMA2 stream2 global interrupt.
  */
void DMA2_Stream2_IRQHandler(void)
{
  /* USER CODE BEGIN DMA2_Stream2_IRQn 0 */

  /* USER CODE END DMA2_Stream2_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart1_rx);
  /* USER CODE BEGIN DMA2_Stream2_IRQn 1 */

  /* USER CODE END DMA2_Stream2_IRQn 1 */
}

/**
  * @brief This function handles CAN2 RX0 interrupts.
  */
void CAN2_RX0_IRQHandler(void)
{
  /* USER CODE BEGIN CAN2_RX0_IRQn 0 */

  /* USER CODE END CAN2_RX0_IRQn 0 */
  HAL_CAN_IRQHandler(&hcan2);
  /* USER CODE BEGIN CAN2_RX0_IRQn 1 */

  /* USER CODE END CAN2_RX0_IRQn 1 */
}

/**
  * @brief This function handles CAN2 RX1 interrupt.
  */
void CAN2_RX1_IRQHandler(void)
{
  /* USER CODE BEGIN CAN2_RX1_IRQn 0 */

  /* USER CODE END CAN2_RX1_IRQn 0 */
  HAL_CAN_IRQHandler(&hcan2);
  /* USER CODE BEGIN CAN2_RX1_IRQn 1 */

  /* USER CODE END CAN2_RX1_IRQn 1 */
}

/**
  * @brief This function handles USART6 global interrupt.
  */
/**
  * @brief This function handles USART6 global interrupt.
  */
//void USART6_IRQHandler(void)
//{
//  /* USER CODE BEGIN USART6_IRQn 0 */
//	
//	static uint8_t recvbuf[9];
//	static uint8_t recvbuf_num = 0;
//	
//	static uint32_t recv_time_last = 0;
//	uint32_t recv_time_now;
//	
//	uint8_t check_sum = 0;
//	int16_t tmp_x, tmp_y;
//	
//	uint8_t tmp;
//	
//  /* USER CODE END USART6_IRQn 0 */
//  /* USER CODE BEGIN USART6_IRQn 1 */
//	
//	//Manifold通信协议格式
//	//STM32发送--（帧头0x55）(uint8类型功能码 0x01-切换红蓝方指令)（0x00-我红方/0x01我蓝方）（帧尾check_sum校验和）按b键发送
//	//STM32发送--（帧头0x55）(uint8类型功能码 0x02-切换击打目标指令)（0x00-打机器人/0x01-打能量机关）（帧尾check_sum校验和）按ctrl+c/f键发送
//	//STM32发送--（帧头0x55）(uint8类型功能码 0x03-能量机关中心点对准指令)（0x00-小能量机关/0x01-大能量机关）（帧尾check_sum校验和）打能量机关模式下按鼠标右键发送
//	//STM32发送--（帧头0x55）(uint8类型功能码 0x09-录像控制指令)（0x00-关闭录像/0x01-开启录像）（帧尾check_sum校验和）按ctrl+z/ctrl+x键发送
//	//STM32发送--（帧头0x55）(uint8类型功能码 0x11-角度数据)（int16类型pitch轴绝对角度 单位0.01°)（帧尾check_sum校验和）200Hz发送
//	//STM32发送--（帧头0x55）(uint8类型功能码 0x12-射速数据)（int16类型射速值 单位0.01m/s）（帧尾check_sum校验和）裁判系统触发发送
//	
//	//STM32接收--（帧头0xAA）（uint8类型检测模式 0000_0xxx 第2位:0-关录像/1-开录像 第1位:0-我红方/1-我蓝方 第0位:0-打机器人/1-打能量机关）（uint8类型检测状态 0000_00xx 0x00-无效/0x01-有效） (int16类型yaw轴相对角度 单位0.01°) (int16类型pitch轴绝对角度 单位0.01°) (uint8类型发弹控制0x00-不控制/0x01-单发/0x02-连发）（帧尾check_sum校验和）
//	
//	if(huart6.Instance->SR & UART_FLAG_TC) //发送中断
//	{
//		__HAL_UART_CLEAR_FLAG(&huart6, UART_FLAG_TC);
//		
//		//数据发送
//		if(PopSendDataBuffer(&tmp) == 1)
//		{
//			huart6.Instance->DR = tmp;
//		}
//		else
//		{
//			SendDataFlag = 0; //发送停止
//		}
//	}
//	else if(huart6.Instance->SR & UART_FLAG_RXNE) //接收中断
//	{
//		//
//		recvbuf[recvbuf_num] = huart6.Instance->DR;
//		
//		//判断帧头及接收计数
//		if((recvbuf_num==0)&&(recvbuf[0]!=0xAA)) {return;}
//		else {recvbuf_num++;}
//		
//		if(recvbuf_num==9)
//		{
//			//判断校验和
//			check_sum=(recvbuf[1]+recvbuf[2]+recvbuf[3]+recvbuf[4]+recvbuf[5]+recvbuf[6]+recvbuf[7]);
//			if(check_sum==recvbuf[8])
//			{
//				//
//				autoaiming_ctrl.recv_cnt++;
//				
//				//
//				recv_time_now = ReadTimer5();
//				autoaiming_ctrl.recv_interval = recv_time_now - recv_time_last;
//				recv_time_last = recv_time_now;
//				
//				//自瞄控制数据解析
//				autoaiming_ctrl.detect_mode = recvbuf[1];
//				autoaiming_ctrl.detect_state = recvbuf[2];
//				
//				if(autoaiming_ctrl.detect_state==0x00)
//				{
//					autoaiming_ctrl.invalid_count++; //无效计数加1
//					
//					HAL_GPIO_WritePin(LED_B_GPIO_Port,LED_B_Pin,GPIO_PIN_RESET);
//				}
//				else
//				{
//					autoaiming_ctrl.valid_count++; //有效计数加1
//					
//					tmp_x = (int16_t)((recvbuf[3]<<8)+recvbuf[4]);
//					tmp_y = (int16_t)((recvbuf[5]<<8)+recvbuf[6]);
//					
//					autoaiming_ctrl.yaw_delt_angle = tmp_x/100.0f;
//					autoaiming_ctrl.pitch_absolute_angle = tmp_y/100.0f;
//					
//					autoaiming_ctrl.shoot_control = recvbuf[7];
//					
//					autoaiming_update_flag = 1;
//					
//					HAL_GPIO_TogglePin(LED_B_GPIO_Port,LED_B_Pin);
//				}
//			}
//			recvbuf_num = 0;
//		}
//	}
//	else if(huart6.Instance->SR & UART_FLAG_IDLE) //空闲中断
//	{
//		__HAL_UART_CLEAR_IDLEFLAG(&huart6);
//		
//		recvbuf_num = 0; //清零接收计数
//	}
//		
//  /* USER CODE END USART6_IRQn 1 */
//}


extern uint8_t usart6_recv_buf[16];  // 改为16字节，避免越界
extern float target_yaw;       
extern float target_pitch;     

void USART6_IRQHandler(void)
{
  /* USER CODE BEGIN USART6_IRQn 0 */
	static uint8_t recvbuf[16];  // 仅用16字节缓冲区（缩小）
	static uint8_t recvbuf_num = 0;
	uint8_t tmp;
  /* USER CODE END USART6_IRQn 0 */
  /* USER CODE BEGIN USART6_IRQn 1 */
	
	// 1. 发送中断（保留，不影响）
	if(huart6.Instance->SR & UART_FLAG_TC) 
	{
		__HAL_UART_CLEAR_FLAG(&huart6, UART_FLAG_TC);
		if(PopSendDataBuffer(&tmp) == 1)
		{
			huart6.Instance->DR = tmp;
		}
		else
		{
			SendDataFlag = 0;
		}
	}
	// 2. 接收中断：极速解析（无循环/无memmove）
	else if(huart6.Instance->SR & UART_FLAG_RXNE) 
	{
		// 接收1字节，满16字节则重置计数（无循环）
		if(recvbuf_num < 16)
		{
			recvbuf[recvbuf_num] = huart6.Instance->DR;
			recvbuf_num++;
		}
		else
		{
			recvbuf_num = 0;  // 满了直接清零，不堆积
		}
		
		// 接收到16字节 → 仅检测第0字节（帧头）和第15字节（帧尾）
		if(recvbuf_num == 16)
		{
			// 极简帧检测：只看帧头0xFF、帧尾0x0D（无循环）
			if(recvbuf[0] == 0xFF && recvbuf[15] == 0x0D)
			{
				// 仅解析pitch和yaw（纯内存拷贝，耗时极短）
				memcpy(&target_pitch, &recvbuf[2], 4);
				memcpy(&target_yaw, &recvbuf[6], 4);
				
				// 可选：拷贝原始数据到全局缓冲区（供Debug）
				memcpy(usart6_recv_buf, recvbuf, 16);
			}
			
			// 直接清零计数（无memmove，覆盖式接收下一包）
			recvbuf_num = 0;
		}
	}
	// 3. 空闲中断：清空计数（极简）
	else if(huart6.Instance->SR & UART_FLAG_IDLE) 
	{
		__HAL_UART_CLEAR_IDLEFLAG(&huart6);
		recvbuf_num = 0;
	}
  /* USER CODE END USART6_IRQn 1 */
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
