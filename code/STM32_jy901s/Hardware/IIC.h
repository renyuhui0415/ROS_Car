#ifndef _IIC_H
#define _IIC_H

#include "stm32f10x.h"
#include "Delay.h"

#define SCLPort GPIOC		//SCL引脚端口
#define SCLPin GPIO_Pin_0			//SCL引脚
#define SCLPinCLK RCC_APB2Periph_GPIOC
#define SDAPort GPIOC   //SDA引脚端口
#define SDAPin GPIO_Pin_1			//SDA引脚
#define SDAPinCLK RCC_APB2Periph_GPIOC


void IIC_Init(void);	// IIC初始化
// 这里，因为SDA需要实现写和读的功能，因此写了两个，需要读的时候就调用in，需要写的时候调用out，默认out
void IIC_SDA_In(void);
void IIC_SDA_Out(void);

void IIC_Start(void);	// IIC起始
void IIC_Stop(void);	// IIC结束

uint8_t IIC_Wait_Ack(void);

void IIC_Ack(void);		//IICAck
void IIC_NAck(void);  //IICNAck

// 写一个字节
void IIC_Write_One_Byte(uint8_t byte);
// 读一个字节
uint8_t IIC_Read_One_Byte(uint8_t ack);
uint8_t IICreadBytes(uint8_t dev, uint8_t reg, uint8_t length, uint8_t *data);

#endif
