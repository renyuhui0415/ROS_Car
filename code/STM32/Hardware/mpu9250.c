#include "stm32f10x.h"                  // Device header
#include "mpu9250.h"
#include "MyI2C.h"
#include "usart.h"
#include "Delay.h"

extern int16_t MPU9250_Data[9];
extern float Temperature;

short gyro_offsetx=0,gyro_offsety=0,gyro_offsetz=0;
float tmp1,tmp2,tmp3;
float magoffsetx=1.31454428611172,magoffsety=-1.21753632395713,magoffsetz=1.6567777185719;
float B[6]={0.980358187761106,-0.0105514731414606,0.00754899338354401,0.950648704823113,-0.0354995317649016,1.07449478456729};
float accoffsetx=-0.0118443148713821,accoffsety=-0.00939616830387326,accoffsetz=-0.0507891438815726;
float accsensx=1.00851297697413,accsensy=0.991366909333871,accsensz=1.00019364448499;

#define filter_high 0.8
#define filter_low 	0.2
short accoldx,accoldy,accoldz;
short magoldx,magoldy,magoldz;
short gyrooldx,gyrooldy,gyrooldz;

/**
  * 函    数：MPU9250写寄存器
  * 参    数：RegAddress 寄存器地址，范围：参考MPU9250手册的寄存器描述
  * 参    数：Data 要写入寄存器的数据，范围：0x00~0xFF
  * 返 回 值：无
  */
uint8_t MPU9250_WriteReg(uint8_t Addr, uint8_t RegAddress, uint8_t Data)
{
	MyI2C_Start();						//I2C起始
	MyI2C_SendByte(Addr << 1);	//发送从机地址，读写位为0，表示即将写入
	if(MyI2C_ReceiveAck())
	{
		Serial_Printf("MPU9250_WriteReg function no ack 1\r\n");
		MyI2C_Stop();
		return 1;
	}
	MyI2C_SendByte(RegAddress);			//发送寄存器地址
	if(MyI2C_ReceiveAck())
	{
		Serial_Printf("MPU9250_WriteReg function no ack 2\r\n");
		MyI2C_Stop();
		return 1;
	}
	MyI2C_SendByte(Data);				//发送要写入寄存器的数据
	if(MyI2C_ReceiveAck())
	{
		Serial_Printf("MPU9250_WriteReg function no ack 3\r\n");
		MyI2C_Stop();
		return 1;
	}
	MyI2C_Stop();						//I2C终止
	return 0;
}

//连续写
uint8_t MPU9250_Writes_nReg(uint8_t Addr, uint8_t RegAddress, uint8_t len, uint8_t *buf)
{
	MyI2C_Start();						//I2C起始
	MyI2C_SendByte(Addr << 1);	//发送从机地址，读写位为0，表示即将写入
	if(MyI2C_ReceiveAck())
	{
		Serial_Printf("MPU9250_Writes_nReg function no ack 1\r\n");
		MyI2C_Stop();
		return 1;
	}
	MyI2C_SendByte(RegAddress);			//发送寄存器地址
	if(MyI2C_ReceiveAck())
	{
		Serial_Printf("MPU9250_Writes_nReg function no ack 2\r\n");
		MyI2C_Stop();
		return 1;
	}
	for(uint8_t i = 0;i < len;i++)
	{
		MyI2C_SendByte(buf[i]);
		if(MyI2C_ReceiveAck())
		{
			Serial_Printf("MPU9250_Writes_nReg function send data[%d] no ack \r\n",i);
			MyI2C_Stop();
			return 1;
		}
	}
	
	MyI2C_Stop();						//I2C终止
	return 0;
}


/**
  * 函    数：MPU9250读寄存器
  * 参    数：RegAddress 寄存器地址，范围：参考MPU9250手册的寄存器描述
  * 返 回 值：读取寄存器的数据，范围：0x00~0xFF
  */
uint8_t MPU9250_ReadReg(uint8_t Addr, uint8_t RegAddress)
{
	uint8_t Data;
	
	MyI2C_Start();						//I2C起始
	MyI2C_SendByte(Addr << 1);	//发送从机地址，读写位为0，表示即将写入
	if(MyI2C_ReceiveAck())
	{
		Serial_Printf("MPU9250_ReadReg function no ack 1\r\n");
		MyI2C_Stop();
		return 1;
	}
	MyI2C_SendByte(RegAddress);			//发送寄存器地址
	if(MyI2C_ReceiveAck())
	{
		Serial_Printf("MPU9250_ReadReg function no ack 2\r\n");
		MyI2C_Stop();
		return 1;
	}
	
	MyI2C_Start();						//I2C重复起始
	MyI2C_SendByte((Addr << 1) | 0x01);	//发送从机地址，读写位为1，表示即将读取
	if(MyI2C_ReceiveAck())
	{
		Serial_Printf("MPU9250_ReadReg function no ack 3\r\n");
		MyI2C_Stop();
		return 1;
	}
	Data = MyI2C_ReceiveByte();			//接收指定寄存器的数据
	MyI2C_SendAck(1);					
	MyI2C_Stop();						//I2C终止
	
	return Data;
}

//连续读
uint8_t MPU9250_Reads_nReg(uint8_t Addr, uint8_t RegAddress, uint8_t len, uint8_t *buf)
{	
	MyI2C_Start();						//I2C起始
	MyI2C_SendByte(Addr << 1);	//发送从机地址，读写位为0，表示即将写入
	if(MyI2C_ReceiveAck())
	{
		Serial_Printf("MPU9250_Reads_nReg function no ack 1\r\n");
		MyI2C_Stop();
		return 1;
	}
	MyI2C_SendByte(RegAddress);			//发送寄存器地址
	if(MyI2C_ReceiveAck())
	{
		Serial_Printf("MPU9250_Reads_nReg function no ack 2\r\n");
		MyI2C_Stop();
		return 1;
	}
	
	MyI2C_Start();	
	MyI2C_SendByte((Addr << 1) | 0x01);	//发送从机地址，读写位为1，表示即将读取
	if(MyI2C_ReceiveAck())
	{
		Serial_Printf("MPU9250_Reads_nReg function no ack 3\r\n");
		MyI2C_Stop();
		return 1;
	}
	
	for(uint8_t i = 0;i < len;i++)
	{
		buf[i] = MyI2C_ReceiveByte();	
		if(i == len - 1)//最后一个数据不用发送应答
			MyI2C_SendAck(1);
		else
			MyI2C_SendAck(0);
	}
	
	MyI2C_Stop();						//I2C终止
	return 0;
}

/**
  * 函    数：MPU9250获取ID号
  * 参    数：无
  * 返 回 值：MPU9250的ID号
  */
uint8_t MPU9250_GetID(void)
{
	return MPU9250_ReadReg(MPU9250_ADDR,MPU_DEVICE_ID_REG);		//返回WHO_AM_I寄存器的值
}

uint8_t AK8963_Get_ID(void)
{
	return MPU9250_ReadReg(AK8963_ADDR,MAG_WIA);
}

//获取MPU9250数据
void MPU9250_Get_Data(void)
{
    uint8_t buf[14];
    MPU9250_Reads_nReg(MPU9250_ADDR, MPU_ACCEL_XOUTH_REG, 14, buf);

    // 加速度
    MPU9250_Data[0] = (int16_t)(buf[0] << 8 | buf[1]); // ax
    MPU9250_Data[1] = (int16_t)(buf[2] << 8 | buf[3]); // ay
    MPU9250_Data[2] = (int16_t)(buf[4] << 8 | buf[5]); // az
    
    // 温度
    Temperature = 21.0 + ((int16_t)(buf[6] << 8 | buf[7])) / 333.87f;
    
    // 陀螺仪
    MPU9250_Data[3] = (int16_t)(buf[8]  << 8 | buf[9]);  // gx
    MPU9250_Data[4] = (int16_t)(buf[10] << 8 | buf[11]); // gy
    MPU9250_Data[5] = (int16_t)(buf[12] << 8 | buf[13]); // gz

    // 读取磁力计数据 (6 字节)
    uint8_t AK8963_buf[6];
    MPU9250_Reads_nReg(AK8963_ADDR, MAG_XOUT_L, 6, AK8963_buf);
    MPU9250_Data[6] = (int16_t)(AK8963_buf[1] << 8 | AK8963_buf[0]); // mx
    MPU9250_Data[7] = (int16_t)(AK8963_buf[3] << 8 | AK8963_buf[2]); // my
    MPU9250_Data[8] = (int16_t)(AK8963_buf[5] << 8 | AK8963_buf[4]); // mz

    // 设置单次测量模式
    MPU9250_WriteReg(AK8963_ADDR, MAG_CNTL1, 0x11);

    // 输出
//    Serial_Printf("ax: %d ay: %d az: %d\r\n", MPU9250_Data[0], MPU9250_Data[1], MPU9250_Data[2]);
//    Serial_Printf("gx: %d gy: %d gz: %d\r\n", MPU9250_Data[3], MPU9250_Data[4], MPU9250_Data[5]);
//    Serial_Printf("mx: %d my: %d mz: %d\r\n", MPU9250_Data[6], MPU9250_Data[7], MPU9250_Data[8]);
}

 //MPU9250初始化，自己获取原始数据用，使用dmp时可以不调用
void MPU9250_Init(void)
{
	MyI2C_Init();
	
	Delay_ms(100);  //延时100ms
	MPU9250_WriteReg(MPU9250_ADDR, MPU_PWR_MGMT1_REG, 0X80);//复位MPU9250
    MPU9250_WriteReg(MPU9250_ADDR, MPU_PWR_MGMT1_REG, 0X01);//唤醒MPU9250，使用PIL时钟源
    MPU9250_WriteReg(MPU9250_ADDR, MPU_GYRO_CFG_REG, 0x18);	//陀螺仪传感器,±2000dps
	MPU9250_WriteReg(MPU9250_ADDR, MPU_ACCEL_CFG_REG, 0x18);	//加速度传感器,±16g
	MPU9250_WriteReg(MPU9250_ADDR, MPU_SAMPLE_RATE_REG,0X00);//采样分频（采样频率=陀螺仪输出频率/(1+DIV),采样频率1000Hz）	
	MPU9250_WriteReg(MPU9250_ADDR, MPU_CFG_REG, 0x04); 		//设置加速度滤波为DLPF=20Hz
	MPU9250_WriteReg(MPU9250_ADDR, MPU_ACCEL_CFG_REG_2, 0x04);
    MPU9250_WriteReg(MPU9250_ADDR,MPU_INT_EN_REG,0X00);   //关闭所有中断
	MPU9250_WriteReg(MPU9250_ADDR,MPU_USER_CTRL_REG,0X00);//I2C主模式关闭
	MPU9250_WriteReg(MPU9250_ADDR,MPU_FIFO_EN_REG,0X00);	//关闭FIFO
	MPU9250_WriteReg(MPU9250_ADDR,MPU_INTBP_CFG_REG,0X82);//INT引脚低电平有效，开启bypass模式，可以直接读取磁力计
    MPU9250_WriteReg(MPU9250_ADDR,MPU_PWR_MGMT2_REG,0X00);  	//加速度与陀螺仪都工作
	Delay_ms(100);   
	
	uint8_t ID = MPU9250_GetID();
	if(ID == MPU9250_ID)
	{
		Serial_Printf("MPU9250 ID read success\r\n");
		uint8_t Receive_AK8963_ID = AK8963_Get_ID();
		if(Receive_AK8963_ID == AK8963_ID)
		{
			Serial_Printf("AK8963 ID read success\r\n");
			MPU9250_WriteReg(AK8963_ADDR,MAG_CNTL1,0X11);//AK8963单次测量模式
		}
		else
		{
			Serial_Printf("AK8963 ID read fall\r\n");
			Serial_Printf("AK8963 received ID = %d\r\n",ID);
		}
	}
	else
	{
		Serial_Printf("MPU9250 ID read fall\r\n");
		Serial_Printf("MPU9250 received ID = %d\r\n",ID);
	}
}	

 //得到陀螺仪值(原始值)，对源数据平均值滤波，并调整陀螺仪方位
//gx,gy,gz:陀螺仪x,y,z轴的原始读数(带符号)
//返回值:0,成功
//    其他,错误代码
u8 MPU_Get_Gyroscope(short *gy,short *gx,short *gz)
{
    u8 buf[6],res; 
	res=MPU9250_Reads_nReg(MPU9250_ADDR,MPU_GYRO_XOUTH_REG,6,buf);
	if(res==0)
	{
		*gy=(((u16)buf[0]<<8)|buf[1])+gyro_offsety;  
		*gx=(((u16)buf[2]<<8)|buf[3])+gyro_offsetx;  
		*gz=(((u16)buf[4]<<8)|buf[5])+gyro_offsetz;
		*gx=-*gx;
		*gx=(short)(gyrooldx*0.5+*gx*0.5);
		*gy=(short)(gyrooldy*0.5+*gy*0.5);
		*gz=(short)(gyrooldz*0.5+*gz*0.5);
		gyrooldx=*gx;
		gyrooldy=*gy;
		gyrooldz=*gz;
		
	} 	
    return res;
}

 /*
*@功能：补偿陀螺仪漂移
*
*
*/
void calibrate(void)
{
	u8 t;
	short gx,gy,gz,sumx=0,sumy=0,sumz=0;
	for (t=0;t<10;t++)
	{
		MPU_Get_Gyroscope(&gx,&gy,&gz);
		sumx=sumx+gx;
		sumy=sumy+gy;
		sumz=sumz+gz;
	}
	gyro_offsetx=-sumx/10;
	gyro_offsety=-sumy/10;
	gyro_offsetz=-sumz/10;
	

}



//得到温度值
//返回值:温度值(扩大了100倍)
short MPU_Get_Temperature(void)
{
    u8 buf[2]; 
    short raw;
	float temp;
	MPU9250_Reads_nReg(MPU9250_ADDR,MPU_TEMP_OUTH_REG,2,buf); 
    raw=((u16)buf[0]<<8)|buf[1];  
    temp=21+((double)raw)/333.87;  
    return temp*100;;
}


/*
*@功能：获得陀螺仪数据，单位弧度每秒
*
*
*/
u8 MPU_Get_Gyro(short *igx,short *igy,short *igz,float *gx,float *gy,float *gz)
{
	u8 res;
	res=MPU_Get_Gyroscope(igx,igy,igz);
	if (res==0)
	{
	*gx=(float)(*igx)*gryo_scale;
	*gy=(float)(*igy)*gryo_scale;
	*gz=(float)(*igz)*gryo_scale;
	}
	return res;
}

//得到加速度值(原始值)，低通滤波并调整加速度计方位
//gx,gy,gz:陀螺仪x,y,z轴的原始读数(带符号)
//返回值:0,成功
//    其他,错误代码
u8 MPU_Get_Accelerometer(short *ay,short *ax,short *az)
{
    u8 buf[6],res;  
	res=MPU9250_Reads_nReg(MPU9250_ADDR,MPU_ACCEL_XOUTH_REG,6,buf);
	if(res==0)
	{
		*ay=(((u16)buf[0]<<8)|buf[1]);  
		*ax=(((u16)buf[2]<<8)|buf[3]);  
		*az=(((u16)buf[4]<<8)|buf[5]);
		*ax=-*ax;
		*ax=(short)(accoldx*filter_high+*ax*filter_low);
		*ay=(short)(accoldy*filter_high+*ay*filter_low);
		*az=(short)(accoldz*filter_high+*az*filter_low);
		accoldx=*ax;
		accoldy=*ay;
		accoldz=*az;
		
	} 	
    return res;
}

/*
*@功能：获得加速度计数据，单位g，并对加速度计进行补偿
*
*
*/
u8 MPU_Get_Accel(short *iax,short *iay,short *iaz,float *ax,float *ay,float *az)
{
	u8 res;
	res=MPU_Get_Accelerometer(iax,iay,iaz);
	if (res==0)
	{
	tmp1=(float)(*iax)*accel_scale-accoffsetx;
	tmp2=(float)(*iay)*accel_scale-accoffsety;
	tmp3=(float)(*iaz)*accel_scale-accoffsetz;
	*ax=tmp1*accsensx;
	*ay=tmp2*accsensy;
	*az=tmp3*accsensz;
	}
	return res;
}
//得到磁力计值(原始值)，平均滤波并调整方位
//mx,my,mz:磁力计x,y,z轴的原始读数(带符号)
//返回值:0,成功
//    其他,错误代码
u8 MPU_Get_Magnetometer(short *mx,short *my,short *mz)
{
    u8 buf[6],res;  
 	res=MPU9250_Reads_nReg(AK8963_ADDR,MAG_XOUT_L,6,buf);
	if(res==0)
	{
		*mx=((u16)buf[1]<<8)|buf[0];  
		*my=((u16)buf[3]<<8)|buf[2];  
		*mz=((u16)buf[5]<<8)|buf[4];
		*my=-*my;
		*mz=-*mz;
		*mx=(short)(magoldx*0.5+*mx*0.5);
		*my=(short)(magoldy*0.5+*my*0.5);
		*mz=(short)(magoldz*0.5+*mz*0.5);
		magoldx=*mx;
		magoldy=*my;
		magoldz=*mz;
	} 	 
	MPU9250_WriteReg(AK8963_ADDR,MAG_CNTL1,0X11); //AK8963每次读完以后都需要重新设置为单次测量模式
    return res;
}

/*
*@功能：获得磁力计数据，单位高斯，并对磁力计进行补偿
*
*
*/
u8 MPU_Get_Mag(short *imx,short *imy,short *imz,float *mx,float *my,float *mz)
{
	u8 res;
	res=MPU_Get_Magnetometer(imx,imy,imz);
	if (res==0)
	{
	tmp1=(float)(*imx)*mag_scale-magoffsetx;
	tmp2=(float)(*imy)*mag_scale-magoffsety;
	tmp3=(float)(*imz)*mag_scale-magoffsetz;
	*mx=B[0]*tmp1+B[1]*tmp2+B[2]*tmp3;
	*my=B[1]*tmp1+B[3]*tmp2+B[4]*tmp3;
	*mz=B[2]*tmp1+B[4]*tmp2+B[5]*tmp3;
	}
	return res;
}
