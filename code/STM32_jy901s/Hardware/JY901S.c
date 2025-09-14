#include "stm32f10x.h"                  // Device header
#include "JY901s.h"
#include "IIC.h"
#include "REG.h"
#include "usart.h"
#include <string.h>

extern float JY901S_Data[12];
extern float quaternion[4];

void JY901S_Init(void)
{
	IIC_Init();
	Delay_ms(200);
}

void JY901_test(void)
{
	uint8_t t[2] = {0xFF, 0xFF};
	IICreadBytes(JY901S_ADDR, IICADDR,  2, t);
	Serial_Printf("IIC Addr = %d\r\n",t[1]);
}

//JY901S获取加速度、角速度、磁力计、roll、pitch、raw、四元数数据
void JY901S_Get_Data(void)
{
	uint8_t buffer[24];
	IICreadBytes(JY901S_ADDR, AX, 24, buffer); //12个数据，每个数据2个字节
	
	float fs;
	for(uint8_t i = 0;i < 12;i++)
	{
		if(i < 3)
			fs = 16.0f;
		else if(i < 6)
			fs = 2000.0f;
		else if(i < 9)
			fs = 180.0f;
		else
			fs = 180.0f;
		int16_t t = (int16_t)(buffer[i * 2 + 1] << 8 | buffer[i * 2]);
		JY901S_Data[i] = (float)(t) / 32768.0f * fs; //将数字码转为模拟量，fs为加速度计、角速度、磁力计的量程
	}
	
	uint8_t q_buffer[8];
	IICreadBytes(JY901S_ADDR, Q0, 8, q_buffer); //4个数据，每个数据2个字节
	
	for(uint8_t i = 0;i < 4;i++)
	{
		int16_t t = (int16_t)(q_buffer[i * 2 + 1] << 8 | q_buffer[i * 2]);
		quaternion[i] = (float)(t) / 32768.0f;
	}
	Serial_Printf("Accx: %.2f Accy: %.2f Accz: %.2f\r\n",JY901S_Data[0], JY901S_Data[1], JY901S_Data[2]);
	Serial_Printf("Gyro: %.2f Gyroy: %.2f Gyroz: %.2f\r\n",JY901S_Data[3], JY901S_Data[4], JY901S_Data[5]);
	Serial_Printf("Magx: %.2f Magy: %.2f Magz: %.2f\r\n",JY901S_Data[6], JY901S_Data[7], JY901S_Data[8]);
	Serial_Printf("roll: %.2f pitch: %.2f raw: %.2f\r\n",JY901S_Data[9], JY901S_Data[10], JY901S_Data[11]);
	Serial_Printf("q0: %.2f q1: %.2f q2: %.2f q3: %.2f\r\n",quaternion[0], quaternion[1], quaternion[2], quaternion[3]);
}

void send_frame_float(void)
{
    float r = JY901S_Data[9];   // roll
    float p = JY901S_Data[10];  // pitch
    float y = JY901S_Data[11];  // yaw
    float q0 = quaternion[0];
    float q1 = quaternion[1];
    float q2 = quaternion[2];
    float q3 = quaternion[3];

    uint8_t id = 0x20;   // 新ID，表示 float 格式
    uint8_t len = 28;    // 7*float

//    uint8_t *ptr = (uint8_t*)&r;
    uint8_t payload[28];
    memcpy(payload+0,  (uint8_t*)&r, 4);
    memcpy(payload+4,  (uint8_t*)&p, 4);
    memcpy(payload+8,  (uint8_t*)&y, 4);
    memcpy(payload+12, (uint8_t*)&q0,4);
    memcpy(payload+16, (uint8_t*)&q1,4);
    memcpy(payload+20, (uint8_t*)&q2,4);
    memcpy(payload+24, (uint8_t*)&q3,4);

    uint8_t sum = id + len;
    for(int i=0;i<len;i++) sum += payload[i];

    Serial_SendByte(0xFF);
    Serial_SendByte(id);
    Serial_SendByte(len);
    for(int i=0;i<len;i++) Serial_SendByte(payload[i]);
    Serial_SendByte(sum);
    Serial_SendByte(0x0D);
    Serial_SendByte(0x0A);
}

void send_frame_raw(void)
{
    uint8_t id = 0x21;    // 原始数据
    uint8_t len = 48;     // 12 float * 4 字节

    float raw[12];
    for(int i=0;i<12;i++)
        raw[i] = JY901S_Data[i];

    uint8_t payload[48];
    for(int i=0;i<12;i++)
        memcpy(payload + i*4, &raw[i], 4);  // 小端序

    uint8_t sum = id + len;
    for(int i=0;i<len;i++) sum += payload[i];

    Serial_SendByte(0xFF);
    Serial_SendByte(id);
    Serial_SendByte(len);
    for(int i=0;i<len;i++) Serial_SendByte(payload[i]);
    Serial_SendByte(sum);
    Serial_SendByte(0x0D);
    Serial_SendByte(0x0A);
}

void loop_task_imu_tx(void)
{
	JY901S_Get_Data();
	send_frame_float();
	send_frame_raw();
}

