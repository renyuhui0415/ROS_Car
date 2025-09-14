#include "stm32f10x.h"                  // Device header
#include "usart.h"
#include "delay.h"
#include "motor.h"
#include "JY901S.h"

uint16_t Motor1_Encoder_Value;//左前轮编码器值
uint16_t Motor2_Encoder_Value;//右前轮编码器值
uint16_t Motor3_Encoder_Value;//左后轮编码器值
uint16_t Motor4_Encoder_Value;//右后轮编码器值

//定时器10ms更新一次
float Motor1_Speed;//左前轮速度
float Motor2_Speed;//右前轮速度
float Motor3_Speed;//左后轮速度
float Motor4_Speed;//右后轮速度

float Motor1_Target_Speed = 0;//左前轮速度
float Motor2_Target_Speed = 0;//右前轮速度
float Motor3_Target_Speed = 0;//左后轮速度
float Motor4_Target_Speed = 0;//右后轮速度

float Linear_Velocity;
float Angular_Velocity;
float Odometry_X;
float Odometry_Y;
float Odometry_Theta;
float WHEEL_BASE = 180.0f; // mm, 两侧轮子之间的距离
float delta_t = 0.01f;     // s, 定时器周期


float JY901S_Data[12];
float quaternion[4];

int main(void)
{
	USART1_Init();
	Motor_Init();
	JY901S_Init();
	
	while (1)
	{
//		JY901_test();
		loop_task_imu_tx();
		Delay_ms(150);
	}
}
