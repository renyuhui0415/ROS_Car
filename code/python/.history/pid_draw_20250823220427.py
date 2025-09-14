import serial
import struct
import matplotlib.pyplot as plt

# === 串口配置 ===
ser = serial.Serial("COM14", 115200, timeout=0.5)  # 改成你的端口号

# === 协议常量 ===
FRAME_HEAD = b'\xAA\x55'
FRAME_TAIL = b'\x0D\x0A'
DATA_LEN   = 32   # 8个float = 32字节
FRAME_LEN  = 39   # 总帧长 = 2+1+32+2+2

# === CRC16-MODBUS 算法 ===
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

# === 数据解析函数 ===
def parse_packet(packet: bytes):
    if len(packet) != FRAME_LEN:
        return None
    if not (packet.startswith(FRAME_HEAD) and packet.endswith(FRAME_TAIL)):
        return None

    length = packet[2]
    if length != DATA_LEN:
        return None

    data = packet[3:3+DATA_LEN]
    crc_recv = packet[3+DATA_LEN] | (packet[3+DATA_LEN+1] << 8)
    crc_calc = crc16_modbus(packet[:3+DATA_LEN])
    if crc_recv != crc_calc:
        print("⚠ CRC 校验失败")
        return None

    # 解包 8 个 float (小端序)
    values = struct.unpack('<ffffffff', data)
    speeds = values[0:4]   # Motor1..4 实际速度
    targets = values[4:8]  # Motor1..4 目标速度
    return speeds, targets

# === 数据缓存 ===
motor_speed = [[] for _ in range(4)]
motor_target = [[] for _ in range(4)]

plt.ion()
fig, ax = plt.subplots()

# === 接收循环 ===
buffer = bytearray()
while True:
    bytes_waiting = ser.in_waiting
    if bytes_waiting:
        buffer.extend(ser.read(bytes_waiting))

        while True:
            start = buffer.find(FRAME_HEAD)
            end = buffer.find(FRAME_TAIL, start+1)

            if start != -1 and end != -1 and (end - start + 2) == FRAME_LEN:
                packet = buffer[start:end+2]
                buffer = buffer[end+2:]  # 移除已处理数据

                result = parse_packet(packet)
                if result:
                    speeds, targets = result
                    for i in range(4):
                        motor_speed[i].append(speeds[i])
                        motor_target[i].append(targets[i])

                    # === 绘图 ===
                    ax.clear()
                    colors = ['r', 'g', 'b', 'm']
                    for i in range(4):
                        ax.plot(motor_speed[i], color=colors[i], label=f"M{i+1}_Speed")
                        ax.plot(motor_target[i], color=colors[i], linestyle="--", label=f"M{i+1}_Target")
                    ax.legend()
                    ax.set_xlabel("Sample")
                    ax.set_ylabel("Speed (cm/s)")
                    ax.set_title("Motor Speed vs Target")
                    plt.pause(0.01)
            else:
                break
