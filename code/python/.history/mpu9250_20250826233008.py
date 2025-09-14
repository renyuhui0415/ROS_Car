import serial
import numpy as np
from ahrs.filters import Madgwick
from ahrs.common.orientation import q2euler

# 串口配置
ser = serial.Serial("COM14", 115200, timeout=1)

# Madgwick 滤波器初始化
madgwick = Madgwick(sampleperiod=0.01, beta=0.1)  # sampleperiod 根据你的采样率调整

# 初始四元数
q = np.array([1.0, 0.0, 0.0, 0.0])

while True:
    line = ser.readline().decode(errors='ignore').strip()
    if not line:
        continue

    try:
        data = list(map(int, line.split(',')))
        if len(data) != 10:
            continue
        ax, ay, az, gx, gy, gz, mx, my, mz, checksum = data

        # 校验和验证
        if checksum != sum(data[:9]):
            print("Checksum error")
            continue

        # 单位转换
        accel = np.array([ax, ay, az], dtype=float) / 16384.0  # g
        gyro  = np.array([gx, gy, gz], dtype=float) * np.pi/180 # rad/s
        mag   = np.array([mx, my, mz], dtype=float)             # µT 或原始单位

        # Madgwick 更新四元数
        q = madgwick.updateIMU(q, gyr=gyro, acc=accel) if np.linalg.norm(mag)==0 else madgwick.updateMARG(q, gyr=gyro, acc=accel, mag=mag)

        # 四元数转欧拉角
        roll, pitch, yaw = np.degrees(q2euler(q))  # 输出角度制

        print(f"Roll: {roll:.2f}  Pitch: {pitch:.2f}  Yaw: {yaw:.2f}")

    except Exception as e:
        print("Error:", e)
        continue
