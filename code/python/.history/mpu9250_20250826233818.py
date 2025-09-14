# import serial
# import numpy as np
# import matplotlib.pyplot as plt
# from ahrs.filters import Madgwick
# from ahrs.common.orientation import q2euler
# from collections import deque

# # 串口配置
# ser = serial.Serial("COM14", 115200, timeout=1)

# # Madgwick 滤波器初始化
# madgwick = Madgwick(sampleperiod=0.01, beta=0.1)  # 采样周期 0.01s 对应 100Hz

# # 初始四元数
# q = np.array([1.0, 0.0, 0.0, 0.0])

# # 绘图初始化
# plt.ion()
# fig, ax = plt.subplots(6, 1, figsize=(12, 12), sharex=True)
# time_window = 5  # 秒
# buffer_size = int(time_window / 0.01)  # 100Hz 采样

# # 数据缓存
# time_buf = deque(np.linspace(-time_window, 0, buffer_size), maxlen=buffer_size)
# accel_buf = [deque([0]*buffer_size, maxlen=buffer_size) for _ in range(3)]  # ax, ay, az
# gyro_buf = [deque([0]*buffer_size, maxlen=buffer_size) for _ in range(3)]   # gx, gy, gz
# mag_buf = [deque([0]*buffer_size, maxlen=buffer_size) for _ in range(3)]    # mx, my, mz
# euler_buf = [deque([0]*buffer_size, maxlen=buffer_size) for _ in range(3)]  # roll, pitch, yaw

# # 绘图线条
# lines = []
# labels = ['X', 'Y', 'Z']
# colors = ['r', 'g', 'b']

# # 原始加速度
# for i in range(3):
#     line, = ax[0].plot(time_buf, accel_buf[i], label=f"Accel {labels[i]}", color=colors[i])
#     lines.append(line)
# ax[0].set_ylabel("g")
# ax[0].legend()

# # 原始陀螺仪
# for i in range(3):
#     line, = ax[1].plot(time_buf, gyro_buf[i], label=f"Gyro {labels[i]}", color=colors[i])
#     lines.append(line)
# ax[1].set_ylabel("deg/s")
# ax[1].legend()

# # 原始磁力计
# for i in range(3):
#     line, = ax[2].plot(time_buf, mag_buf[i], label=f"Mag {labels[i]}", color=colors[i])
#     lines.append(line)
# ax[2].set_ylabel("uT")
# ax[2].legend()

# # 滤波欧拉角
# euler_labels = ["Roll", "Pitch", "Yaw"]
# for i in range(3):
#     line, = ax[3+i].plot(time_buf, euler_buf[i], label=euler_labels[i], color=colors[i])
#     lines.append(line)
#     ax[3+i].set_ylabel("deg")
#     ax[3+i].legend()

# ax[5].set_xlabel("Time (s)")

# while True:
#     line_data = ser.readline().decode(errors='ignore').strip()
#     if not line_data:
#         continue

#     try:
#         data = list(map(int, line_data.split(',')))
#         if len(data) != 10:
#             continue
#         ax_raw, ay_raw, az_raw, gx_raw, gy_raw, gz_raw, mx_raw, my_raw, mz_raw, checksum = data

#         # 校验和验证
#         if checksum != sum(data[:9]):
#             print("Checksum error")
#             continue

#         # 单位转换
#         accel = np.array([ax_raw, ay_raw, az_raw], dtype=float) / 16384.0  # g
#         gyro  = np.array([gx_raw, gy_raw, gz_raw], dtype=float) * np.pi/180 # rad/s
#         mag   = np.array([mx_raw, my_raw, mz_raw], dtype=float)             # µT 或原始单位

#         # 更新缓存原始数据
#         for i, val in enumerate(accel): accel_buf[i].append(val)
#         for i, val in enumerate(gyro):  gyro_buf[i].append(val*180/np.pi)  # 绘图用 deg/s
#         for i, val in enumerate(mag):   mag_buf[i].append(val)

#         # Madgwick 更新四元数
#         q = madgwick.updateIMU(q, gyr=gyro, acc=accel) if np.linalg.norm(mag)==0 else madgwick.updateMARG(q, gyr=gyro, acc=accel, mag=mag)

#         # 四元数转欧拉角
#         roll, pitch, yaw = np.degrees(q2euler(q))
#         euler_buf[0].append(roll)
#         euler_buf[1].append(pitch)
#         euler_buf[2].append(yaw)

#         # 更新时间轴
#         time_buf.append(time_buf[-1] + 0.01)

#         # 更新绘图
#         for i, line in enumerate(lines):
#             if i < 3: line.set_ydata(accel_buf[i])
#             elif i < 6: line.set_ydata(gyro_buf[i-3])
#             elif i < 9: line.set_ydata(mag_buf[i-6])
#             else: line.set_ydata(euler_buf[i-9])
#             line.set_xdata(time_buf)

#         for a in ax:
#             a.relim()
#             a.autoscale_view()

#         plt.pause(0.001)

#     except Exception as e:
#         print("Error:", e)
#         continue

import serial
import numpy as np
import matplotlib.pyplot as plt
from ahrs.filters import Madgwick
from ahrs.common.orientation import q2euler
from collections import deque

# 串口配置
ser = serial.Serial("COM14", 115200, timeout=1)

# Madgwick 滤波器初始化
madgwick = Madgwick(sampleperiod=0.01, beta=0.1)  # 采样周期 0.01s 对应 100Hz

# 初始四元数
q = np.array([1.0, 0.0, 0.0, 0.0])

# 绘图初始化
plt.ion()
fig, ax = plt.subplots(5, 1, figsize=(12, 10), sharex=True)  # 4 行：加速度、陀螺仪、欧拉角
time_window = 5  # 秒
buffer_size = int(time_window / 0.01)  # 100Hz 采样

# 数据缓存
time_buf = deque(np.linspace(-time_window, 0, buffer_size), maxlen=buffer_size)
accel_buf = [deque([0]*buffer_size, maxlen=buffer_size) for _ in range(3)]  # ax, ay, az
gyro_buf = [deque([0]*buffer_size, maxlen=buffer_size) for _ in range(3)]   # gx, gy, gz
euler_buf = [deque([0]*buffer_size, maxlen=buffer_size) for _ in range(3)]  # roll, pitch, yaw

# 绘图线条
lines = []
labels = ['X', 'Y', 'Z']
colors = ['r', 'g', 'b']

# 原始加速度
for i in range(3):
    line, = ax[0].plot(time_buf, accel_buf[i], label=f"Accel {labels[i]}", color=colors[i])
    lines.append(line)
ax[0].set_ylabel("g")
ax[0].legend()

# 原始陀螺仪
for i in range(3):
    line, = ax[1].plot(time_buf, gyro_buf[i], label=f"Gyro {labels[i]}", color=colors[i])
    lines.append(line)
ax[1].set_ylabel("deg/s")
ax[1].legend()

# 滤波欧拉角
euler_labels = ["Roll", "Pitch", "Yaw"]
for i in range(3):
    line, = ax[2+i].plot(time_buf, euler_buf[i], label=euler_labels[i], color=colors[i])
    lines.append(line)
    ax[2+i].set_ylabel("deg")
    ax[2+i].legend()

ax[3].set_xlabel("Time (s)")

while True:
    line_data = ser.readline().decode(errors='ignore').strip()
    if not line_data:
        continue

    try:
        data = list(map(int, line_data.split(',')))
        if len(data) != 10:
            continue
        ax_raw, ay_raw, az_raw, gx_raw, gy_raw, gz_raw, mx_raw, my_raw, mz_raw, checksum = data

        # 校验和验证
        if checksum != sum(data[:9]):
            print("Checksum error")
            continue

        # 单位转换
        accel = np.array([ax_raw, ay_raw, az_raw], dtype=float) / 16384.0  # g
        gyro  = np.array([gx_raw, gy_raw, gz_raw], dtype=float) * np.pi/180 # rad/s

        # 更新缓存原始数据
        for i, val in enumerate(accel): accel_buf[i].append(val)
        for i, val in enumerate(gyro):  gyro_buf[i].append(val*180/np.pi)  # 绘图用 deg/s

        # 只用加速度计和陀螺仪更新四元数
        q = madgwick.updateIMU(q, gyr=gyro, acc=accel)

        # 四元数转欧拉角
        roll, pitch, yaw = np.degrees(q2euler(q))
        euler_buf[0].append(roll)
        euler_buf[1].append(pitch)
        euler_buf[2].append(yaw)

        # 更新时间轴
        time_buf.append(time_buf[-1] + 0.01)

        # 更新绘图
        for i, line in enumerate(lines):
            if i < 3: line.set_ydata(accel_buf[i])
            elif i < 6: line.set_ydata(gyro_buf[i-3])
            else: line.set_ydata(euler_buf[i-6])
            line.set_xdata(time_buf)

        for a in ax:
            a.relim()
            a.autoscale_view()

        plt.pause(0.001)

    except Exception as e:
        print("Error:", e)
