# import struct
# import threading
# import time

# import numpy as np
# import serial
# from vpython import canvas, box, vector, color, rate, label, arrow

# # ------------------ 配置 ------------------
# PORT = 'COM12'   # 修改为你的串口
# BAUD = 115200

# START = 0xFF
# ID_ATT_QUAT = 0x20  # float 姿态角 + 四元数
# ID_RAW_DATA = 0x21   # float 原始数据
# LEN_ATT_QUAT = 28
# LEN_RAW_DATA = 48

# # ------------------ 串口解析 ------------------
# class Parser:
#     def __init__(self):
#         self.state = 0
#         self.id = 0
#         self.len = 0
#         self.payload = bytearray()
#         self.cksum = 0
#         self.buffer = bytearray()

#     def input_bytes(self, data):
#         frames = []
#         for b in data:
#             if self.state == 0:  # wait start
#                 if b == START:
#                     self.state = 1
#                     self.buffer = bytearray([b])
#             elif self.state == 1:  # ID
#                 self.id = b
#                 self.buffer.append(b)
#                 self.state = 2
#             elif self.state == 2:  # LEN
#                 self.len = b
#                 self.buffer.append(b)
#                 self.payload = bytearray()
#                 self.state = 3
#             elif self.state == 3:  # PAYLOAD
#                 self.payload.append(b)
#                 self.buffer.append(b)
#                 if len(self.payload) >= self.len:
#                     self.state = 4
#             elif self.state == 4:  # CHECKSUM
#                 self.cksum = b
#                 self.buffer.append(b)
#                 self.state = 5
#             elif self.state == 5:  # CR
#                 self.buffer.append(b)
#                 if b == 0x0D:
#                     self.state = 6
#                 else:
#                     self.state = 0
#             elif self.state == 6:  # LF
#                 self.buffer.append(b)
#                 if b == 0x0A:
#                     s = (self.id + self.len + sum(self.payload)) & 0xFF
#                     if s == self.cksum:
#                         frames.append((self.id, bytes(self.payload)))
#                 self.state = 0
#         return frames

# # ------------------ 数学处理 ------------------
# def quat_to_rotmat(q):
#     q0, q1, q2, q3 = q
#     n = np.linalg.norm(q)
#     if n == 0:
#         return np.eye(3)
#     q0, q1, q2, q3 = q / n
#     R = np.array([
#         [1-2*(q2*q2+q3*q3), 2*(q1*q2 - q0*q3),   2*(q1*q3 + q0*q2)],
#         [2*(q1*q2 + q0*q3),   1-2*(q1*q1+q3*q3), 2*(q2*q3 - q0*q1)],
#         [2*(q1*q3 - q0*q2),   2*(q2*q3 + q0*q1), 1-2*(q1*q1+q2*q2)]
#     ])
#     return R

# def euler_from_quat(q):
#     q0, q1, q2, q3 = q
#     n = np.linalg.norm(q)
#     if n == 0:
#         return 0.0, 0.0, 0.0
#     q0, q1, q2, q3 = q / n
#     yaw = np.arctan2(2*(q0*q3 + q1*q2), 1 - 2*(q2*q2 + q3*q3))
#     s = 2*(q0*q2 - q3*q1)
#     s = np.clip(s, -1.0, 1.0)
#     pitch = np.arcsin(s)
#     roll = np.arctan2(2*(q0*q1 + q2*q3), 1 - 2*(q1*q1 + q2*q2))
#     return np.degrees(roll), np.degrees(pitch), np.degrees(yaw)

# def unpack_att_quat_float(payload):
#     vals = struct.unpack('<7f', payload)
#     r, p, y = vals[:3]
#     q0, q1, q2, q3 = vals[3:]
#     return (r, p, y), (q0, q1, q2, q3)

# def unpack_raw_data_float(payload):
#     vals = struct.unpack('<12f', payload)
#     return vals  # [AccX,Y,Z, GyroX,Y,Z, MagX,Y,Z, Roll,Pitch,Yaw]

# # ------------------ 3D 可视化 ------------------
# class Viewer3D:
#     def __init__(self):
#         self.scene = canvas(title='JY901S 姿态可视化', width=900, height=600, background=color.white)
#         self.x_axis = arrow(axis=vector(1,0,0), color=color.red, shaftwidth=0.02, length=1.2)
#         self.y_axis = arrow(axis=vector(0,1,0), color=color.green, shaftwidth=0.02, length=1.2)
#         self.z_axis = arrow(axis=vector(0,0,1), color=color.blue, shaftwidth=0.02, length=1.2)
#         self.body = box(pos=vector(0,0,0), size=vector(1,0.2,0.6), color=color.cyan, opacity=0.7)
#         self.lbl_att = label(pos=vector(0,1.2,0), text='Roll: 0  Pitch: 0  Yaw: 0', box=False, height=16, color=color.black)
#         self.lbl_quat = label(pos=vector(0,1.05,0), text='q0:0 q1:0 q2:0 q3:0', box=False, height=14, color=color.gray(0.3))
#         self.lbl_raw = label(pos=vector(0,0.9,0), text='', box=False, height=12, color=color.gray(0.4))

#     def update(self, rpy, quat, raw=None):
#         r, p, y = rpy
#         q0, q1, q2, q3 = quat
#         R = quat_to_rotmat(np.array(quat))
#         ex = R @ np.array([1.0, 0.0, 0.0])
#         ey = R @ np.array([0.0, 1.0, 0.0])
#         self.body.axis = vector(ex[0], ex[1], ex[2])
#         self.body.up    = vector(ey[0], ey[1], ey[2])
#         self.lbl_att.text = f"Roll: {r:6.2f}°   Pitch: {p:6.2f}°   Yaw: {y:6.2f}°"
#         self.lbl_quat.text = f"q0:{q0:+.4f}  q1:{q1:+.4f}  q2:{q2:+.4f}  q3:{q3:+.4f}"
#         if raw is not None:
#             self.lbl_raw.text = (f"Acc: {raw[0]:.2f},{raw[1]:.2f},{raw[2]:.2f}  "
#                                  f"Gyro: {raw[3]:.2f},{raw[4]:.2f},{raw[5]:.2f}  "
#                                  f"Mag: {raw[6]:.2f},{raw[7]:.2f},{raw[8]:.2f}  "
#                                  f"Roll/Pitch/Yaw: {raw[9]:.2f},{raw[10]:.2f},{raw[11]:.2f}")

# # ------------------ 串口读取线程 ------------------
# def reader_thread(port, latest):
#     ser = serial.Serial(PORT, BAUD, timeout=0.02)
#     parser = Parser()
#     try:
#         while True:
#             data = ser.read(256)
#             if data:
#                 frames = parser.input_bytes(data)
#                 for fid, pl in frames:
#                     if fid == ID_ATT_QUAT and len(pl) == LEN_ATT_QUAT:
#                         rpy, quat = unpack_att_quat_float(pl)
#                         latest['rpy'] = rpy
#                         latest['quat'] = quat
#                     elif fid == ID_RAW_DATA and len(pl) == LEN_RAW_DATA:
#                         raw = unpack_raw_data_float(pl)
#                         latest['raw'] = raw
#             else:
#                 time.sleep(0.005)
#     except Exception as e:
#         print('Serial error:', e)
#     finally:
#         ser.close()

# # ------------------ 主循环 ------------------
# def main():
#     latest = {'rpy': (0.0,0.0,0.0), 'quat': (1.0,0.0,0.0,0.0), 'raw': None}

#     t = threading.Thread(target=reader_thread, args=(PORT, latest), daemon=True)
#     t.start()

#     view = Viewer3D()
#     while True:
#         rate(100)
#         view.update(latest['rpy'], latest['quat'], latest['raw'])

# if __name__ == '__main__':
#     main()

import sys
import struct
import threading
import time
import numpy as np
import serial

from PyQt5 import QtWidgets, QtCore
import pyqtgraph as pg
import pyqtgraph.opengl as gl
from pyqtgraph.Qt import QtGui

# ------------------ 配置 ------------------
PORT = 'COM12'  # 修改为你的串口
BAUD = 115200

START = 0xFF
ID_ATT_QUAT = 0x20  # float 姿态角 + 四元数
ID_RAW_DATA = 0x21   # float 原始数据
LEN_ATT_QUAT = 28
LEN_RAW_DATA = 48

# ------------------ 串口解析 ------------------
class Parser:
    def __init__(self):
        self.state = 0
        self.id = 0
        self.len = 0
        self.payload = bytearray()
        self.cksum = 0

    def input_bytes(self, data):
        frames = []
        for b in data:
            if self.state == 0:
                if b == START:
                    self.state = 1
            elif self.state == 1:
                self.id = b
                self.state = 2
            elif self.state == 2:
                self.len = b
                self.payload = bytearray()
                self.state = 3
            elif self.state == 3:
                self.payload.append(b)
                if len(self.payload) >= self.len:
                    self.state = 4
            elif self.state == 4:
                self.cksum = b
                self.state = 5
            elif self.state == 5:
                if b == 0x0D:
                    self.state = 6
                else:
                    self.state = 0
            elif self.state == 6:
                if b == 0x0A:
                    s = (self.id + self.len + sum(self.payload)) & 0xFF
                    if s == self.cksum:
                        frames.append((self.id, bytes(self.payload)))
                self.state = 0
        return frames

# ------------------ 数学处理 ------------------
def quat_to_rotmat(q):
    q0, q1, q2, q3 = q
    n = np.linalg.norm(q)
    if n == 0:
        return np.eye(3)
    q0, q1, q2, q3 = q / n
    R = np.array([
        [1-2*(q2*q2+q3*q3), 2*(q1*q2 - q0*q3),   2*(q1*q3 + q0*q2)],
        [2*(q1*q2 + q0*q3),   1-2*(q1*q1+q3*q3), 2*(q2*q3 - q0*q1)],
        [2*(q1*q3 - q0*q2),   2*(q2*q3 + q0*q1), 1-2*(q1*q1+q2*q2)]
    ])
    return R

def unpack_att_quat_float(payload):
    vals = struct.unpack('<7f', payload)
    r, p, y = vals[:3]
    q0, q1, q2, q3 = vals[3:]
    return (r, p, y), (q0, q1, q2, q3)

def unpack_raw_data_float(payload):
    vals = struct.unpack('<12f', payload)
    return vals

# ------------------ 串口读取线程 ------------------
def reader_thread(latest):
    ser = serial.Serial(PORT, BAUD, timeout=0.02)
    parser = Parser()
    try:
        while True:
            data = ser.read(256)
            if data:
                frames = parser.input_bytes(data)
                for fid, pl in frames:
                    if fid == ID_ATT_QUAT and len(pl) == LEN_ATT_QUAT:
                        rpy, quat = unpack_att_quat_float(pl)
                        latest['rpy'] = rpy
                        latest['quat'] = quat
                    elif fid == ID_RAW_DATA and len(pl) == LEN_RAW_DATA:
                        raw = unpack_raw_data_float(pl)
                        latest['raw'] = raw
            else:
                time.sleep(0.005)
    finally:
        ser.close()

# ------------------ PyQt GUI ------------------
class MainWindow(QtWidgets.QWidget):
    def __init__(self, latest):
        super().__init__()
        self.latest = latest
        self.setWindowTitle('JY901S 上位机')
        self.resize(1200, 600)
        self.layout = QtWidgets.QHBoxLayout(self)

        # 左侧 3D 显示
        self.gl_view = gl.GLViewWidget()
        self.gl_view.opts['distance'] = 5
        self.layout.addWidget(self.gl_view, 2)

        # 坐标轴
        self.axis = gl.GLAxisItem()
        self.axis.setSize(2,2,2)
        self.gl_view.addItem(self.axis)

        # 3D 立方体
        verts = np.array([
            [-0.5,-0.5,-0.5],[0.5,-0.5,-0.5],[0.5,0.5,-0.5],[-0.5,0.5,-0.5],
            [-0.5,-0.5,0.5],[0.5,-0.5,0.5],[0.5,0.5,0.5],[-0.5,0.5,0.5]
        ], dtype=np.float32)

        faces = np.array([
            [0,1,2],[0,2,3],[4,5,6],[4,6,7],
            [0,1,5],[0,5,4],[2,3,7],[2,7,6],
            [1,2,6],[1,6,5],[0,3,7],[0,7,4]
        ], dtype=np.int32)

        colors = np.array([[0,1,1,0.5]]*faces.shape[0], dtype=np.float32)

        self.cube = gl.GLMeshItem(vertexes=verts, faces=faces, faceColors=colors, smooth=False, drawEdges=True, edgeColor=(1,1,1,1))
        self.gl_view.addItem(self.cube)

        # 右侧数值显示
        self.text = QtWidgets.QTextEdit()
        self.text.setReadOnly(True)
        self.layout.addWidget(self.text, 1)

        # 定时刷新
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.update_view)
        self.timer.start(50)

    def update_view(self):
        rpy = self.latest.get('rpy', (0,0,0))
        quat = self.latest.get('quat', (1,0,0,0))
        raw = self.latest.get('raw', None)

        R = quat_to_rotmat(quat)
        # 更新立方体顶点
        verts = np.array([
            [-0.5,-0.5,-0.5],[0.5,-0.5,-0.5],[0.5,0.5,-0.5],[-0.5,0.5,-0.5],
            [-0.5,-0.5,0.5],[0.5,-0.5,0.5],[0.5,0.5,0.5],[-0.5,0.5,0.5]
        ])
        verts = verts @ R.T  # 旋转
        self.cube.setMeshData(vertexes=verts)

        # 更新文本
        text = f"Roll/Pitch/Yaw: {rpy[0]:.2f}, {rpy[1]:.2f}, {rpy[2]:.2f}\n"
        text += f"Quat: {quat[0]:.4f}, {quat[1]:.4f}, {quat[2]:.4f}, {quat[3]:.4f}\n"
        if raw:
            text += f"Acc: {raw[0]:.2f},{raw[1]:.2f},{raw[2]:.2f}\n"
            text += f"Gyro: {raw[3]:.2f},{raw[4]:.2f},{raw[5]:.2f}\n"
            text += f"Mag: {raw[6]:.2f},{raw[7]:.2f},{raw[8]:.2f}\n"
            text += f"Roll/Pitch/Yaw(raw): {raw[9]:.2f},{raw[10]:.2f},{raw[11]:.2f}"
        self.text.setText(text)

# ------------------ 主程序 ------------------
def main():
    latest = {'rpy': (0,0,0), 'quat': (1,0,0,0), 'raw': None}
    t = threading.Thread(target=reader_thread, args=(latest,), daemon=True)
    t.start()

    app = QtWidgets.QApplication(sys.argv)
    w = MainWindow(latest)
    w.show()
    sys.exit(app.exec_())

if __name__ == '__main__':
    main()
