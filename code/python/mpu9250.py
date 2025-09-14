import serial
import numpy as np
import matplotlib.pyplot as plt
from collections import deque

# ================= 串口配置 =================
ser = serial.Serial("COM14", 115200, timeout=1)

# ================= EKF 类 ===================
Q = [0.01] * 4
R_acc = [1000000] * 3      # 加速度噪声
R_mag = [1000000] * 3      # 磁力计噪声
I = [1.0] * 4
P = [100000.0] * 4

class EKF():
    def __init__(self, period):
        self.Q_matrix  = np.diag(Q)
        self.R_acc     = np.diag(R_acc)
        self.R_mag     = np.diag(R_mag)
        self.I_matrix  = np.diag(I)
        self.halfT     = 0.5 * period
        self.P_matrix  = np.diag(P)
        self.A_matrix  = np.zeros([4,4])
        self.H_matrix  = np.zeros([6,4])  # 扩展到加速度+磁力计
        self.K_matrix  = np.zeros([4,6])
        self.HX_vector = np.zeros([6,])
        self.Z_vector  = np.zeros([6,])
        self.q         = np.array([1.0,0.0,0.0,0.0])
        self.roll_list, self.pitch_list, self.yaw_list = [], [], []
        self.a_roll_list, self.a_pitch_list = [], []

    def normalizeQuternion(self, q):
        return q / np.linalg.norm(q)

    def priori(self, gx, gy, gz):
        gx_ = gx * self.halfT
        gy_ = gy * self.halfT
        gz_ = gz * self.halfT
        self.A_matrix = np.array([
            [1, -gx_, -gy_, -gz_],
            [gx_, 1, gz_, -gy_],
            [gy_, -gz_, 1, gx_],
            [gz_, gy_, -gx_, 1]
        ])
        self.q = self.A_matrix @ self.q

    def cal_P_matrix(self):
        self.P_matrix = self.A_matrix @ self.P_matrix @ self.A_matrix.T + self.Q_matrix

    def cal_HX_vector(self, ax, ay, az, mx, my, mz):
        q = self.q
        # 加速度方向预测
        g = np.array([
            2*(q[1]*q[3] - q[0]*q[2]),
            2*(q[2]*q[3] + q[0]*q[1]),
            1 - 2*(q[1]**2 + q[2]**2)
        ])
        # 磁力计方向预测
        m = np.array([
            2*(q[1]*q[2] + q[0]*q[3]),
            q[0]**2 - q[1]**2 - q[2]**2 + q[3]**2,
            2*(q[2]*q[3] - q[0]*q[1])
        ])
        self.HX_vector = np.concatenate([g, m])
        self.Z_vector = np.array([ax, ay, az, mx, my, mz])

    def cal_K_matrix(self):
        R = np.diag(R_acc + R_mag)
        S = self.H_matrix @ self.P_matrix @ self.H_matrix.T + R
        self.K_matrix = self.P_matrix @ self.H_matrix.T @ np.linalg.inv(S)

    def posterior(self):
        self.q = self.q + self.K_matrix @ (self.Z_vector - self.HX_vector)

    def update_P_matrix(self):
        self.P_matrix = (self.I_matrix - self.K_matrix @ self.H_matrix) @ self.P_matrix

    def q2euler(self, q):
        # Roll, Pitch, Yaw
        roll = np.arctan2(2*(q[0]*q[1]+q[2]*q[3]), 1-2*(q[1]**2+q[2]**2)) * 57.3
        pitch = np.arcsin(2*(q[0]*q[2]-q[3]*q[1])) * 57.3
        yaw = np.arctan2(2*(q[0]*q[3]+q[1]*q[2]), 1-2*(q[2]**2+q[3]**2)) * 57.3
        return roll, pitch, yaw

    def cal_acc_angles(self, ax, ay, az):
        a_pitch = np.arctan2(ay, az) * 57.3
        a_roll  = np.arctan(ax/np.sqrt(ay**2+az**2)) * 57.3
        return a_roll, a_pitch

# ================= 实时串口读取与 EKF =================
ekf = EKF(period=0.01)  # 100Hz

plt.ion()
fig, ax_plot = plt.subplots(3,1, figsize=(10,8))
line_roll_ekf, line_roll_acc = ax_plot[0].plot([], [], 'g', [], [], 'k')[0:2]
line_pitch_ekf, line_pitch_acc = ax_plot[1].plot([], [], 'r', [], [], 'b')[0:2]
line_yaw_ekf = ax_plot[2].plot([], [], 'm')[0]

for a in ax_plot:
    a.set_xlim(0,500)
    a.set_ylim(-180,180)
ax_plot[0].set_ylabel("Roll(deg)")
ax_plot[1].set_ylabel("Pitch(deg)")
ax_plot[2].set_ylabel("Yaw(deg)")
ax_plot[2].set_xlabel("samples")

# 缓存
time_buf = deque(maxlen=500)
roll_ekf_buf, pitch_ekf_buf, yaw_ekf_buf = deque(maxlen=500), deque(maxlen=500), deque(maxlen=500)
roll_acc_buf, pitch_acc_buf = deque(maxlen=500), deque(maxlen=500)

while True:
    try:
        line_data = ser.readline().decode(errors='ignore').strip()
        if not line_data:
            continue
        data = list(map(int, line_data.split(',')))
        if len(data) != 10:
            continue
        ax_raw, ay_raw, az_raw, gx_raw, gy_raw, gz_raw, mx_raw, my_raw, mz_raw, checksum = data
        if checksum != sum(data[:9]):
            continue

        accel = np.array([ax_raw, ay_raw, az_raw], dtype=float)
        gyro  = np.array([gx_raw, gy_raw, gz_raw], dtype=float) * np.pi/180
        mag   = np.array([mx_raw, my_raw, mz_raw], dtype=float)

        # EKF 更新
        ekf.q = ekf.normalizeQuternion(ekf.q)
        ekf.priori(gyro[0], gyro[1], gyro[2])
        ekf.q = ekf.normalizeQuternion(ekf.q)
        ekf.cal_P_matrix()
        ekf.cal_HX_vector(accel[0]*9.8, accel[1]*9.8, accel[2]*9.8,
                          mag[0], mag[1], mag[2])
        ekf.cal_K_matrix()
        ekf.posterior()
        ekf.update_P_matrix()

        roll_ekf, pitch_ekf, yaw_ekf = ekf.q2euler(ekf.q)
        roll_acc, pitch_acc = ekf.cal_acc_angles(*accel)

        # 更新缓存
        time_buf.append(len(time_buf))
        roll_ekf_buf.append(roll_ekf); pitch_ekf_buf.append(pitch_ekf); yaw_ekf_buf.append(yaw_ekf)
        roll_acc_buf.append(roll_acc); pitch_acc_buf.append(pitch_acc)

        # 更新绘图
        line_roll_ekf.set_data(time_buf, roll_ekf_buf)
        line_roll_acc.set_data(time_buf, roll_acc_buf)
        line_pitch_ekf.set_data(time_buf, pitch_ekf_buf)
        line_pitch_acc.set_data(time_buf, pitch_acc_buf)
        line_yaw_ekf.set_data(time_buf, yaw_ekf_buf)

        for a in ax_plot:
            a.relim()
            a.autoscale_view()
        plt.pause(0.001)

    except Exception as e:
        print("Error:", e)
        continue
