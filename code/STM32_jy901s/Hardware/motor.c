#include "stm32f10x.h"                  // Device header
#include "motor.h"
#include "timer.h"
#include "math.h"
#include "pid.h"

//电机初始化
//E2 AIN1,E3 AIN2; E4 BIN1, E5 BIN2; E6 CIN1, D8 CIN2; D9 DIN1, D10 DIN2; D11 STBY
void Motor_Init(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOD | RCC_APB2Periph_GPIOE, ENABLE);
	
	//电机正负线
	GPIO_InitTypeDef GPIO_InitStructure;
	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOE, &GPIO_InitStructure);	
	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8| GPIO_Pin_9 | GPIO_Pin_10 | GPIO_Pin_11;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOD, &GPIO_InitStructure);	
	
	GPIO_WriteBit(GPIOD,GPIO_Pin_11,Bit_SET);//STBY高电平正常工作
	//初始化定时器
	Timer_Init();
	PID_Init();
}

//设置电机pwm，参数为 左前轮pwm 右前轮pwm 左后轮pwm 右后轮pwm
void Motor_Run(int motor1_pwm, int motor2_pwm, int motor3_pwm, int motor4_pwm)
{
	if(motor1_pwm > 0)//前进,AIN1 1, AIN2 0
	{
		GPIO_WriteBit(GPIOE,GPIO_Pin_2,Bit_SET);
		GPIO_WriteBit(GPIOE,GPIO_Pin_3,Bit_RESET);
	}
	else//后退,AIN1 0, AIN2 1
	{
		GPIO_WriteBit(GPIOE,GPIO_Pin_2,Bit_RESET);
		GPIO_WriteBit(GPIOE,GPIO_Pin_3,Bit_SET);
		motor1_pwm = -motor1_pwm;
	}
	
	if(motor2_pwm > 0)//前进,BIN1 1, BIN2 0
	{
		GPIO_WriteBit(GPIOE,GPIO_Pin_4,Bit_SET);
		GPIO_WriteBit(GPIOE,GPIO_Pin_5,Bit_RESET);
	}
	else//后退,BIN1 0, BIN2 1
	{
		GPIO_WriteBit(GPIOE,GPIO_Pin_4,Bit_RESET);
		GPIO_WriteBit(GPIOE,GPIO_Pin_5,Bit_SET);
		motor2_pwm = -motor2_pwm;
	}
	
	if(motor3_pwm > 0)//前进,CIN1 1, CIN2 0
	{
		GPIO_WriteBit(GPIOE,GPIO_Pin_6,Bit_SET);
		GPIO_WriteBit(GPIOD,GPIO_Pin_8,Bit_RESET);
	}
	else//后退,CIN1 0, CIN2 1
	{
		GPIO_WriteBit(GPIOE,GPIO_Pin_6,Bit_RESET);
		GPIO_WriteBit(GPIOD,GPIO_Pin_8,Bit_SET);
		motor3_pwm = -motor3_pwm;
	}
	
	if(motor4_pwm > 0)//前进,DIN1 1, DIN2 0
	{
		GPIO_WriteBit(GPIOD,GPIO_Pin_9,Bit_SET);
		GPIO_WriteBit(GPIOD,GPIO_Pin_10,Bit_RESET);
	}
	else//后退,DIN1 0, DIN2 1
	{
		GPIO_WriteBit(GPIOD,GPIO_Pin_9,Bit_RESET);
		GPIO_WriteBit(GPIOD,GPIO_Pin_10,Bit_SET);
		motor4_pwm = -motor4_pwm;
	}
	
	//防止越界
	if(motor1_pwm > 7200)
		motor1_pwm = 7200;
	if(motor2_pwm > 7200)
		motor2_pwm = 7200;
	if(motor3_pwm > 7200)
		motor3_pwm = 7200;
	if(motor4_pwm > 7200)
		motor4_pwm = 7200;
	
	//pwm
	TIM_SetCompare1(TIM1,motor1_pwm);
	TIM_SetCompare2(TIM1,motor2_pwm);
	TIM_SetCompare3(TIM1,motor3_pwm);
	TIM_SetCompare4(TIM1,motor4_pwm);
}

