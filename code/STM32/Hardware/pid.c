#include "stm32f10x.h"                  // Device header
#include "pid.h"

//四个轮子pid
tpid Motor1PID;
tpid Motor2PID;
tpid Motor3PID;
tpid Motor4PID;

//初始化
void PID_Init(void)
{
	Motor1PID.target_value = 0;
	Motor1PID.actual_value = 0;
	Motor1PID.now_error = 0;
	Motor1PID.last_error = 0;
	Motor1PID.sum_error = 0;
	Motor1PID.Kp = 26.5;
	Motor1PID.Ki = 1;
	Motor1PID.Kd = 0;
	
	Motor2PID.target_value = 0;
	Motor2PID.actual_value = 0;
	Motor2PID.now_error = 0;
	Motor2PID.last_error = 0;
	Motor2PID.sum_error = 0;
	Motor2PID.Kp = 26.5;
	Motor2PID.Ki = 1;
	Motor2PID.Kd = 0;
	
	Motor3PID.target_value = 0;
	Motor3PID.actual_value = 0;
	Motor3PID.now_error = 0;
	Motor3PID.last_error = 0;
	Motor3PID.sum_error = 0;
	Motor3PID.Kp = 26.5;
	Motor3PID.Ki = 1;
	Motor3PID.Kd = 0;
	
	Motor4PID.target_value = 0;
	Motor4PID.actual_value = 0;
	Motor4PID.now_error = 0;
	Motor4PID.last_error = 0;
	Motor4PID.sum_error = 0;
	Motor4PID.Kp = 26.5;
	Motor4PID.Ki = 1;
	Motor4PID.Kd = 0;
}

//比例P调节
float P_realize(tpid* pid, float target_value, float actual_value)
{
	pid ->target_value = target_value;
	pid ->actual_value = actual_value;//存储真实值
	pid ->now_error = pid ->target_value - pid ->actual_value; //计算误差
	pid ->actual_value = pid ->now_error * pid ->Kp; //比例调节，当前误差 * Kp
	return pid ->actual_value ;
}

//PI调节
float PI_realize(tpid* pid, float target_value, float actual_value)
{
	pid ->target_value = target_value;
	pid ->actual_value = actual_value;//存储真实值
	pid ->now_error = pid ->target_value - pid ->actual_value; //计算误差
	pid ->sum_error += pid ->now_error;
	pid ->actual_value = pid ->now_error * pid ->Kp + pid ->sum_error * pid ->Ki; //比例、积分调节
	return pid ->actual_value ;
}

//PID
float PID_realize(tpid* pid, float target_value, float actual_value)
{
	pid ->target_value = target_value;
	pid ->actual_value = actual_value;//存储真实值
	pid ->now_error = pid ->target_value - pid ->actual_value; //计算误差
	pid ->sum_error += pid ->now_error;
	pid ->actual_value = pid ->now_error * pid ->Kp + pid ->sum_error * pid ->Ki + pid ->last_error * pid ->Kd; //比例、积分、微分调节
	pid ->last_error = pid ->now_error;
	return pid ->actual_value ;
}

