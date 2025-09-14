/**
  ******************************************************************************
  * @file    Project/STM32F10x_StdPeriph_Template/stm32f10x_it.c 
  * @author  MCD Application Team
  * @version V3.5.0
  * @date    08-April-2011
  * @brief   Main Interrupt Service Routines.
  *          This file provides template for all exceptions handler and 
  *          peripherals interrupt service routine.
  ******************************************************************************
  * @attention
  *
  * THE PRESENT FIRMWARE WHICH IS FOR GUIDANCE ONLY AIMS AT PROVIDING CUSTOMERS
  * WITH CODING INFORMATION REGARDING THEIR PRODUCTS IN ORDER FOR THEM TO SAVE
  * TIME. AS A RESULT, STMICROELECTRONICS SHALL NOT BE HELD LIABLE FOR ANY
  * DIRECT, INDIRECT OR CONSEQUENTI
  
  AL DAMAGES WITH RESPECT TO ANY CLAIMS ARISING
  * FROM THE CONTENT OF SUCH FIRMWARE AND/OR THE USE MADE BY CUSTOMERS OF THE
  * CODING INFORMATION CONTAINED HEREIN IN CONNECTION WITH THEIR PRODUCTS.
  *
  * <h2><center>&copy; COPYRIGHT 2011 STMicroelectronics</center></h2>
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "stm32f10x_it.h"
#include "pid.h"
#include "motor.h"
#include "usart.h"
#include <stdio.h>
#include "pid_parameter_tune.h"
#include <math.h>

extern int16_t Motor1_Encoder_Value;//左前轮编码器值
extern int16_t Motor2_Encoder_Value;//右前轮编码器值
extern int16_t Motor3_Encoder_Value;//左后轮编码器值
extern int16_t Motor4_Encoder_Value;//右后轮编码器值
extern uint8_t led_flag;
//定时器10ms更新一次
extern float Motor1_Speed;//左前轮速度
extern float Motor2_Speed;//右前轮速度
extern float Motor3_Speed;//左后轮速度
extern float Motor4_Speed;//右后轮速度

extern float Motor1_Target_Speed;//左前轮速度
extern float Motor2_Target_Speed;//右前轮速度
extern float Motor3_Target_Speed;//左后轮速度
extern float Motor4_Target_Speed;//右后轮速度

extern tpid Motor1PID;
extern tpid Motor2PID;
extern tpid Motor3PID;
extern tpid Motor4PID;

extern float Linear_Velocity;
extern float Angular_Velocity;
extern float Odometry_X;
extern float Odometry_Y;
extern float Odometry_Theta;
extern float WHEEL_BASE; // mm, 两侧轮子之间的距离
extern float delta_t;     // s, 定时器周期

/** @addtogroup STM32F10x_StdPeriph_Template
  * @{
  */

/* Private typedef -----------------------------------------------------------*/
/* Private define ------------------------------------------------------------*/
/* Private macro -------------------------------------------------------------*/
/* Private variables ---------------------------------------------------------*/
/* Private function prototypes -----------------------------------------------*/
/* Private functions ---------------------------------------------------------*/

/******************************************************************************/
/*            Cortex-M3 Processor Exceptions Handlers                         */
/******************************************************************************/

/**
  * @brief  This function handles NMI exception.
  * @param  None
  * @retval None
  */
void NMI_Handler(void)
{
}

/**
  * @brief  This function handles Hard Fault exception.
  * @param  None
  * @retval None
  */
void HardFault_Handler(void)
{
  /* Go to infinite loop when Hard Fault exception occurs */
  while (1)
  {
  }
}

/**
  * @brief  This function handles Memory Manage exception.
  * @param  None
  * @retval None
  */
void MemManage_Handler(void)
{
  /* Go to infinite loop when Memory Manage exception occurs */
  while (1)
  {
  }
}

/**
  * @brief  This function handles Bus Fault exception.
  * @param  None
  * @retval None
  */
void BusFault_Handler(void)
{
  /* Go to infinite loop when Bus Fault exception occurs */
  while (1)
  {
  }
}

/**
  * @brief  This function handles Usage Fault exception.
  * @param  None
  * @retval None
  */
void UsageFault_Handler(void)
{
  /* Go to infinite loop when Usage Fault exception occurs */
  while (1)
  {
  }
}

/**
  * @brief  This function handles SVCall exception.
  * @param  None
  * @retval None
  */
void SVC_Handler(void)
{
}

/**
  * @brief  This function handles Debug Monitor exception.
  * @param  None
  * @retval None
  */
void DebugMon_Handler(void)
{
}

/**
  * @brief  This function handles PendSVC exception.
  * @param  None
  * @retval None
  */
void PendSV_Handler(void)
{
}

/**
  * @brief  This function handles SysTick Handler.
  * @param  None
  * @retval None
  */
void SysTick_Handler(void)
{
}

//10ms定时中断，计算速度
void TIM6_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM6, TIM_IT_Update) == SET)
	{	
		//读取编码器值
		Motor1_Encoder_Value = TIM_GetCounter(TIM2);
		Motor2_Encoder_Value = TIM_GetCounter(TIM3);
		Motor3_Encoder_Value = TIM_GetCounter(TIM4);
		Motor4_Encoder_Value = TIM_GetCounter(TIM8);
		
//		Serial_Printf("Motor1_Encoder_Value = %d\r\n",Motor1_Encoder_Value);
//		Serial_Printf("Motor2_Encoder_Value = %d\r\n",Motor2_Encoder_Value);
//		Serial_Printf("Motor3_Encoder_Value = %d\r\n",Motor3_Encoder_Value);
//		Serial_Printf("Motor4_Encoder_Value = %d\r\n",Motor4_Encoder_Value);
		
		//计数器清零
		TIM_SetCounter(TIM2,0);
		TIM_SetCounter(TIM3,0);
		TIM_SetCounter(TIM4,0);
		TIM_SetCounter(TIM8,0);
		
		/*
		4倍频，减速比1：30，线数13，所以主轴转一圈为 13 * 30 * 4, 除以1560得到圈数
		圈数乘以轮胎周长（PI * D） = 行进的距离，除以时间
		最后的单位就是 mm/s
		*/
		Motor1_Speed = (float)Motor1_Encoder_Value * 3.1415926 * 65 / 1560 / 0.01;
		Motor2_Speed = (float)Motor2_Encoder_Value * 3.1415926 * 65 / 1560 / 0.01;
		Motor3_Speed = (float)Motor3_Encoder_Value * 3.1415926 * 65 / 1560 / 0.01;
		Motor4_Speed = (float)Motor4_Encoder_Value * 3.1415926 * 65 / 1560 / 0.01;
		
//		Serial_Printf("Motor1_Speed = %.2f m/s\r\n",Motor1_Speed);
//		Serial_Printf("Motor2_Speed = %.2f m/s\r\n",Motor2_Speed);
//		Serial_Printf("Motor3_Speed = %.2f m/s\r\n",Motor3_Speed);
//		Serial_Printf("Motor4_Speed = %.2f m/s\r\n",Motor4_Speed);

		//Odometry
		float vL = (Motor1_Speed + Motor3_Speed) / 2.0f;
        float vR = (Motor2_Speed + Motor4_Speed) / 2.0f;

        float v = (vL + vR) / 2.0f;              // 小车线速度
        float w = (vR - vL) / WHEEL_BASE;        // 小车角速度

        // 积分更新姿态
        Odometry_Theta += w * delta_t;
        Odometry_X += v * cosf(Odometry_Theta) * delta_t;
        Odometry_Y += v * sinf(Odometry_Theta) * delta_t;
		
		//因为2、4轮是反转，所以加了负号
		int16_t Motor1_Write_PWM = (int)(PID_realize(&Motor1PID, Motor1_Target_Speed, Motor1_Speed));
		int16_t Motor2_Write_PWM = (int)(PID_realize(&Motor2PID, -Motor2_Target_Speed, Motor2_Speed));
		int16_t Motor3_Write_PWM = (int)(PID_realize(&Motor3PID, Motor3_Target_Speed, Motor3_Speed));
		int16_t Motor4_Write_PWM = (int)(PID_realize(&Motor4PID, -Motor4_Target_Speed, Motor4_Speed));
//		Serial_Printf("Motor1_Write_PWM = %d\r\n",Motor1_Write_PWM);
//		Serial_Printf("Motor2_Write_PWM = %d\r\n",Motor2_Write_PWM);
//		Serial_Printf("Motor3_Write_PWM = %d\r\n",Motor3_Write_PWM);
//		Serial_Printf("Motor4_Write_PWM = %d\r\n",Motor4_Write_PWM);
		Motor_Run(Motor1_Write_PWM,-Motor2_Write_PWM,Motor3_Write_PWM,-Motor4_Write_PWM);
		
		//输出四个轮的当前速度，以及目标速度，方便调试pid，调参完成后可注释掉
//		Serial_SendMotorData(Motor1_Speed, Motor2_Speed, Motor3_Speed, Motor4_Speed,
//                     Motor1_Target_Speed, Motor2_Target_Speed, Motor3_Target_Speed, Motor4_Target_Speed);

		TIM_ClearITPendingBit(TIM6, TIM_IT_Update);
	}
}

/******************************************************************************/
/*                 STM32F10x Peripherals Interrupt Handlers                   */
/*  Add here the Interrupt Handler for the used peripheral(s) (PPP), for the  */
/*  available peripheral interrupt handler's name please refer to the startup */
/*  file (startup_stm32f10x_xx.s).                                            */
/******************************************************************************/

/**
  * @brief  This function handles PPP interrupt request.
  * @param  None
  * @retval None
  */
/*void PPP_IRQHandler(void)
{
}*/

/**
  * @}
  */ 


/******************* (C) COPYRIGHT 2011 STMicroelectronics *****END OF FILE****/
