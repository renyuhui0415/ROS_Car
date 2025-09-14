#include "stm32f10x.h"                  // Device header
#include "pid_parameter_tune.h"
#include <string.h>
#include <stdint.h>
#include "usart.h"

#define FRAME_HEAD1  0xAA
#define FRAME_HEAD2  0x55
#define FRAME_TAIL1  0x0D
#define FRAME_TAIL2  0x0A

// CRC16 (MODBUS) 算法
uint16_t CRC16_Modbus(uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (int pos = 0; pos < len; pos++) {
        crc ^= (uint16_t)data[pos];
        for (int i = 8; i != 0; i--) {
            if ((crc & 0x0001) != 0) {
                crc >>= 1;
                crc ^= 0xA001;
            } else
                crc >>= 1;
        }
    }
    return crc;
}

// 发送电机测速数据
void Serial_SendMotorData(float s1, float s2, float s3, float s4,
                          float t1, float t2, float t3, float t4)
{
    uint8_t buffer[64]; // 足够大
    uint8_t index = 0;

    // === 帧头 ===
    buffer[index++] = FRAME_HEAD1;
    buffer[index++] = FRAME_HEAD2;

    // === 数据长度（8*float=32字节） ===
    buffer[index++] = 32;

    // === 数据区：float 转字节 (小端) ===
    memcpy(&buffer[index], &s1, 4); index += 4;
    memcpy(&buffer[index], &s2, 4); index += 4;
    memcpy(&buffer[index], &s3, 4); index += 4;
    memcpy(&buffer[index], &s4, 4); index += 4;
    memcpy(&buffer[index], &t1, 4); index += 4;
    memcpy(&buffer[index], &t2, 4); index += 4;
    memcpy(&buffer[index], &t3, 4); index += 4;
    memcpy(&buffer[index], &t4, 4); index += 4;

    // === CRC16 ===
    uint16_t crc = CRC16_Modbus(buffer, index);
    buffer[index++] = crc & 0xFF;
    buffer[index++] = (crc >> 8) & 0xFF;

    // === 帧尾 ===
    buffer[index++] = FRAME_TAIL1;
    buffer[index++] = FRAME_TAIL2;

    // === 发送 ===
    Serial_SendArray(buffer, index);
}

