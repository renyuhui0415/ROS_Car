import serial
import struct
import matplotlib.pyplot as plt

# === 串口配置 ===
ser = serial.Serial("COM15", 115200, timeout=0.5)  # 改成你的端口

# === 协议常量 ===
FRAME_HEAD = b'\xAA\x55'
FRAME_TAIL = b'\x0D\x0A'
DATA_LEN   = 16   # 4个float = 16字节

# CRC16-MODBUS
def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for pos in data:
        crc ^= pos
        for _ in range(8):
            if crc & 0x0001:
                crc >>= 1
                crc ^= 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF

# === 数据存储 ===
motor1, motor2, motor3, motor4 = [], [], [], []

plt.ion()
fig, ax = plt.subplots()

def parse_packet(packet: bytes):
    """解析一帧完整数据"""
    # packet 格式: [HEAD(2) | LEN(1) | DATA(16) | CRC(2) | TAIL(2)]
    if len(packet) != 23:
        return None

    # 校验帧头和帧尾
    if not (packet.startswith(FRAME_HEAD) and packet.endswith(FRAME_TAIL)):
        return None

    length = packet[2]
    if length != DATA_LEN:
        return None

    data = packet[3:3+DATA_LEN]
    crc_recv = packet[3+DATA_LEN] | (packet[3+DATA_LEN+1] << 8)
    crc_calc = crc16_modbus(packet[:3+DATA_LEN])  # 从帧头到DATA结束

    if crc_recv != crc_calc:
        print("CRC 校验失败")
        return None

    # 解包 4 个 float (小端模式)
    speeds = struct.unpack('<ffff', data)
    return speeds


buffer = bytearray()

while True:
    bytes_waiting = ser.in_waiting
    if bytes_waiting:
        buffer.extend(ser.read(bytes_waiting))

        # 查找帧头帧尾
        while True:
            start = buffer.find(FRAME_HEAD)
            end = buffer.find(FRAME_TAIL, start+1)

            if start != -1 and end != -1 and (end - start + 2) == 23:
                packet = buffer[start:end+2]
                buffer = buffer[end+2:]  # 剩余数据留给下次

                result = parse_packet(packet)
                if result:
                    s1, s2, s3, s4 = result
                    motor1.append(s1)
                    motor2.append(s2)
                    motor3.append(s3)
                    motor4.append(s4)

                    ax.clear()
                    ax.plot(motor1, label="Motor1")
                    ax.plot(motor2, label="Motor2")
                    ax.plot(motor3, label="Motor3")
                    ax.plot(motor4, label="Motor4")
                    ax.legend()
                    plt.pause(0.01)
            else:
                break
