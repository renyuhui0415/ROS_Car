#ifndef __PID_H
#define __PID_H

typedef struct
{
	float target_value; //目标速度
	float actual_value; //当前速度
	float now_error; //当前误差
	float last_error; //上次误差
	float sum_error; //累计误差
	float Kp, Ki, Kd; //比例系数
}tpid;

void PID_Init(void);
float P_realize(tpid* pid, float target_value, float actual_value);
float PI_realize(tpid* pid, float target_value, float actual_value);
float PID_realize(tpid* pid, float target_value, float actual_value);

#endif
