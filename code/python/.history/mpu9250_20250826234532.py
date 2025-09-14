import serial
import numpy as np
import matplotlib.pyplot as plt
from collections import deque

# ================= 串口配置 =================
ser = serial.Serial("COM14", 115200, timeout=1)

# ================= EKF 类 ===================
Q = [0.01] * 4
R = [1000000] * 3
I = [1.0] * 4
P = [100000.0] * 4

class EKF():
    def __init__(self, period):
        self.Q_matrix  = np.diag(Q)
        self.R_matrix  = np.diag(R)
        self.I_matrix  = np.diag(I)
        self.halfT     = 1/2 * period
        self.P_matrix  = np.diag(P)
        self.A_matrix  = np.zeros([4,4])
        self.H_matrix  = np.zeros([3,4])
        self.K_matrix  = np.zeros([4,3])
        self.K_vector  = np.zeros([4,])
        self.T_vector  = np.zeros([3,])
        self.HX_vector = np.zeros([3,])
        self.Z_vector  = np.zeros([3,])
        self.pitch     = 0.0
        self.roll      = 0.0
        self.q         = np.array([1.0,0.0,0.0,0.0])
        self.pitch_list= []
        self.roll_list = []
        self.a_pitch   = 0.0
        self.a_roll    = 0.0
        self.a_pitch_list = []
        self.a_roll_list = []

    def normalizeQuternion(self, q):
        return q / np.linalg.norm(q)

    def priori(self, gx, gy, gz):
        gx_ = gx * self.halfT
        gy_ = gy * self.halfT
        gz_ = gz * self.halfT
        self.A_matrix = np.array([
            [1, -gx_, -gy_, -gz_],
            [gx_, 1,   gz_, -gy_],
            [gy_, -gz_, 1,   gx_],
            [gz_, gy_, -gx_,   1]
        ])
        self.q = np.dot(self.A_matrix, self.q)

    def cal_P_matrix(self):
        self.P_matrix = self.A_matrix @ self.P_matrix @ self.A_matrix.T + self.Q_matrix

    def cal_HX_vector(self, q, ax, ay, az):
        self.H_matrix = np.array([
            [-2*q[2], 2*q[3], -2*q[0], 2*q[1]],
            [2*q[1],  2*q[0],  2*q[3], 2*q[2]],
            [2*q[0], 2*q[1], 2*q[2], 2*q[3]]
        ])
        self.HX_vector = np.array([
            2*q[1]*q[3] - 2*q[0]*q[2],
            2*q[2]*q[3] + 2*q[0]*q[1],
            1 - 2*(q[1]**2) - 2*(q[2]**2)
        ])
        self.Z_vector = np.array([ax, ay, az])

    def cal_K_matrix(self):
        self.K_matrix = self.P_matrix @ self.H_matrix.T @ np.linalg.inv(self.H_matrix @ self.P_matrix @ self.H_matrix.T + self.R_matrix)

    def posterior(self):
        self.q = self.q + self.K_matrix @ (self.Z_vector - self.HX_vector)

    def update_P_matrix(self):
        self.P_matrix = (self.I_matrix - self.K_matrix @ self.H_matrix) @ self.P_matrix

    def Quternion2Angle(self, q):
        self.roll = -np.arcsin(2*(q[0]*q[2] - q[1]*q[3])) * 57.3
        self.pitch = np.arctan2(2*(q[0]*q[1] + q[2]*q[3]), 2*(q[0]**2 + q[3]**2) - 1.0) * 57.3
        self.pitch_list.append(self.pitch)
        self.roll_list.append(self.roll)

    def cal_a_angle(self, ax, ay, az):
        self.a_pitch = np.arctan2(ay, az) * 57.3
        self.a_roll = np.arctan(ax / np.sqrt(ay**2 + az**2)) * 57.3
        self.a_pitch_list.append(self.a_pitch)
        self.a_roll_list.append(self.a_roll)

# ================= 实时串口读取与EKF =================
ekf = EKF(period=0.01)  # 100Hz

plt.ion()
fig, ax_plot = plt.subplots(2,1, figsize=(10,6))
line1, = ax_plot[0].plot([], [], 'r', label='EKF_pitch')
line2, = ax_plot[0].plot([], [], 'b', label='Acc_pitch')
line3, = ax_plot[1].plot([], [], 'g', label='EKF_roll')
line4, = ax_plot[1].plot([], [], 'k', label='Acc_roll')
ax_plot[0].legend(); ax_plot[1].legend()
ax_plot[0].set_ylabel("deg"); ax_plot[1].set_ylabel("deg")
ax_plot[1].set_xlabel("samples")

time_buf = deque(maxlen=500)

while True:
    try:
        line_data = ser.readline().decode(errors='ignore').strip()
        if not line_data:
            continue

        data = list(map(int, line_data.split(',')))
        if len(data) != 10:
            continue

        ax_raw, ay_raw, az_raw, gx_raw, gy_raw, gz_raw, mx_raw, my_raw, mz_raw, checksum = data

        # 校验和
        if checksum != sum(data[:9]):
            continue

        # 单位转换
        accel = np.array([ax_raw, ay_raw, az_raw], dtype=float)
        gyro  = np.array([gx_raw, gy_raw, gz_raw], dtype=float) * np.pi/180  # rad/s

        # EKF 更新
        ekf.q = ekf.normalizeQuternion(ekf.q)
        ekf.priori(gyro[0], gyro[1], gyro[2])
        ekf.q = ekf.normalizeQuternion(ekf.q)
        ekf.cal_P_matrix()
        ekf.cal_HX_vector(ekf.q, accel[0]*9.8, accel[1]*9.8, accel[2]*9.8)
        ekf.cal_K_matrix()
        ekf.posterior()
        ekf.update_P_matrix()
        ekf.Quternion2Angle(ekf.q)
        ekf.cal_a_angle(accel[0], accel[1], accel[2])

        # 更新绘图
        time_buf.append(len(time_buf))
        line1.set_data(time_buf, ekf.pitch_list[-len(time_buf):])
        line2.set_data(time_buf, ekf.a_pitch_list[-len(time_buf):])
        line3.set_data(time_buf, ekf.roll_list[-len(time_buf):])
        line4.set_data(time_buf, ekf.a_roll_list[-len(time_buf):])
        for a in ax_plot:
            a.relim()
            a.autoscale_view()
        plt.pause(0.001)

    except Exception as e:
        print("Error:", e)
        continue
