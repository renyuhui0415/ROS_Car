
# import sys
# import struct
# import serial
# import numpy as np
# from PyQt5 import QtWidgets, QtCore
# import pyqtgraph as pg
# import pyqtgraph.opengl as gl

# class IMUViewer(QtWidgets.QWidget):
#     def __init__(self, port="COM12", baud=115200):
#         super().__init__()
#         self.ser = serial.Serial(port, baud, timeout=0.1)
#         self.initUI()
#         self.timer = QtCore.QTimer()
#         self.timer.timeout.connect(self.update_data)
#         self.timer.start(20)  # 50Hz 刷新

#     def initUI(self):
#         layout = QtWidgets.QHBoxLayout(self)

#         # ====== 3D 视图 ======
#         self.glview = gl.GLViewWidget()
#         self.glview.setCameraPosition(distance=3)
#         layout.addWidget(self.glview, 2)

#         g = gl.GLGridItem()
#         g.scale(1, 1, 1)
#         self.glview.addItem(g)

#         # 立方体顶点
#         self.verts = np.array([
#             [-0.5,-0.5,-0.5],[0.5,-0.5,-0.5],[0.5,0.5,-0.5],[-0.5,0.5,-0.5],
#             [-0.5,-0.5,0.5],[0.5,-0.5,0.5],[0.5,0.5,0.5],[-0.5,0.5,0.5]
#         ], dtype=np.float32)
#         self.faces = np.array([
#             [0,1,2],[0,2,3],[4,5,6],[4,6,7],
#             [0,1,5],[0,5,4],[2,3,7],[2,7,6],
#             [1,2,6],[1,6,5],[0,3,7],[0,7,4]
#         ], dtype=np.int32)
#         colors = np.array([[0,1,1,0.5]]*len(self.faces), dtype=np.float32)

#         self.cube = gl.GLMeshItem(vertexes=self.verts, faces=self.faces,
#                                   faceColors=colors, smooth=False,
#                                   drawEdges=True, edgeColor=(1,1,1,1))
#         self.glview.addItem(self.cube)

#         # ====== 数值显示 ======
#         self.textBox = QtWidgets.QTextEdit()
#         self.textBox.setReadOnly(True)
#         layout.addWidget(self.textBox, 1)

#     def read_frame(self):
#         """解析一帧数据"""
#         if self.ser.in_waiting < 4:
#             return None, None
#         data = self.ser.read(self.ser.in_waiting)
#         idx = data.find(b'\xFF')
#         if idx < 0 or idx+4 > len(data):
#             return None, None
#         if idx+3 > len(data): 
#             return None, None

#         frame = data[idx:]
#         if len(frame) < 4: 
#             return None, None
#         fid = frame[1]
#         length = frame[2]
#         if len(frame) < 3+length+3: 
#             return None, None

#         payload = frame[3:3+length]
#         # 校验
#         checksum = (fid + length + sum(payload)) & 0xFF
#         if frame[3+length] != checksum:
#             return None, None
#         if frame[3+length+1] != 0x0D or frame[3+length+2] != 0x0A:
#             return None, None

#         return fid, payload

#     def update_data(self):
#         fid, payload = self.read_frame()
#         if fid is None:
#             return

#         if fid == 0x20 and len(payload) == 28:
#             # 姿态角 + 四元数
#             vals = struct.unpack('<7f', payload)
#             roll, pitch, yaw, q0, q1, q2, q3 = vals

#             # 更新立方体姿态
#             self.update_view(q0, q1, q2, q3)

#             self.textBox.setPlainText(
#                 f"姿态角:\n"
#                 f" Roll: {roll:.2f}°\n Pitch: {pitch:.2f}°\n Yaw: {yaw:.2f}°\n\n"
#                 f"四元数:\n"
#                 f" q0: {q0:.3f}\n q1: {q1:.3f}\n q2: {q2:.3f}\n q3: {q3:.3f}"
#             )

#         elif fid == 0x21 and len(payload) == 48:
#             # 原始数据（12个float）
#             vals = struct.unpack('<12f', payload)
#             ax, ay, az, gx, gy, gz, mx, my, mz, roll, pitch, yaw = vals
#             self.textBox.append(
#                 f"\n原始数据:\n"
#                 f" Acc: ({ax:.2f}, {ay:.2f}, {az:.2f}) g\n"
#                 f" Gyro: ({gx:.2f}, {gy:.2f}, {gz:.2f}) °/s\n"
#                 f" Mag: ({mx:.2f}, {my:.2f}, {mz:.2f}) uT\n"
#                 f" Roll={roll:.2f}, Pitch={pitch:.2f}, Yaw={yaw:.2f}"
#             )

#     def update_view(self, q0, q1, q2, q3):
#         """用四元数更新立方体姿态"""
#         R = self.quat2rotmat([q0,q1,q2,q3])
#         verts_rot = self.verts @ R.T
#         self.cube.setMeshData(vertexes=verts_rot.astype(np.float32),
#                               faces=self.faces)

#     def quat2rotmat(self, q):
#         q0,q1,q2,q3 = q
#         return np.array([
#             [1-2*(q2*q2+q3*q3), 2*(q1*q2-q0*q3),   2*(q1*q3+q0*q2)],
#             [2*(q1*q2+q0*q3),   1-2*(q1*q1+q3*q3), 2*(q2*q3-q0*q1)],
#             [2*(q1*q3-q0*q2),   2*(q2*q3+q0*q1),   1-2*(q1*q1+q2*q2)]
#         ], dtype=np.float32)

# if __name__ == "__main__":
#     app = QtWidgets.QApplication(sys.argv)
#     w = IMUViewer(port="COM12", baud=115200)
#     w.resize(1000,600)
#     w.show()
#     sys.exit(app.exec_())

import sys
import struct
import threading
import time
import numpy as np
import serial
from PyQt5 import QtWidgets, QtCore
import pyqtgraph.opengl as gl

PORT = "COM12"  # 修改为你的串口
BAUD = 115200

START = 0xFF
ID_ATT_QUAT = 0x20
ID_RAW_DATA = 0x21
LEN_ATT_QUAT = 28
LEN_RAW_DATA = 48

class SerialParser:
    """串口缓冲区解析"""
    def __init__(self):
        self.buffer = bytearray()

    def input_bytes(self, data):
        self.buffer += data
        frames = []
        while True:
            if len(self.buffer) < 6:
                break
            try:
                idx = self.buffer.index(START)
            except ValueError:
                self.buffer.clear()
                break
            if len(self.buffer) < idx + 6:
                break
            fid = self.buffer[idx+1]
            length = self.buffer[idx+2]
            frame_len = 3 + length + 3
            if len(self.buffer) < idx + frame_len:
                break
            payload = self.buffer[idx+3:idx+3+length]
            cksum = self.buffer[idx+3+length]
            cr = self.buffer[idx+3+length+1]
            lf = self.buffer[idx+3+length+2]
            if cksum == (fid + length + sum(payload)) & 0xFF and cr==0x0D and lf==0x0A:
                frames.append((fid, payload))
                self.buffer = self.buffer[idx+frame_len:]
            else:
                self.buffer = self.buffer[idx+1:]
        return frames

def quat_to_rotmat(q):
    q0,q1,q2,q3 = q
    n = np.linalg.norm(q)
    if n==0:
        return np.eye(3,dtype=np.float32)
    q0,q1,q2,q3 = q/n
    R = np.array([
        [1-2*(q2*q2+q3*q3), 2*(q1*q2-q0*q3), 2*(q1*q3+q0*q2)],
        [2*(q1*q2+q0*q3), 1-2*(q1*q1+q3*q3), 2*(q2*q3-q0*q1)],
        [2*(q1*q3-q0*q2), 2*(q2*q3+q0*q1), 1-2*(q1*q1+q2*q2)]
    ],dtype=np.float32)
    return R

def unpack_att_quat(payload):
    vals = struct.unpack('<7f', payload)
    return vals[:3], vals[3:]

def unpack_raw_data(payload):
    return struct.unpack('<12f', payload)

class IMUViewer(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("JY901S 上位机优化版")
        self.resize(1200,600)

        self.latest = {'rpy':(0,0,0),'quat':(1,0,0,0),'raw':[0]*12}
        self.parser = SerialParser()

        # 串口线程
        self.ser = serial.Serial(PORT, BAUD, timeout=0.02)
        self.thread = threading.Thread(target=self.read_serial, daemon=True)
        self.thread.start()

        # UI
        self.initUI()
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.update_view)
        self.timer.start(20)  # 50Hz

    def initUI(self):
        layout = QtWidgets.QHBoxLayout(self)

        # 3D视图
        self.glview = gl.GLViewWidget()
        self.glview.setCameraPosition(distance=5)
        self.glview.setBackgroundColor('k')
        layout.addWidget(self.glview,2)

        # 坐标轴箭头（随cube旋转）
        self.axis_length = 1.0
        self.x_axis = gl.GLLinePlotItem(pos=np.array([[0,0,0],[self.axis_length,0,0]],dtype=np.float32), color=(1,0,0,1), width=3)
        self.y_axis = gl.GLLinePlotItem(pos=np.array([[0,0,0],[0,self.axis_length,0]],dtype=np.float32), color=(0,1,0,1), width=3)
        self.z_axis = gl.GLLinePlotItem(pos=np.array([[0,0,0],[0,0,self.axis_length]],dtype=np.float32), color=(0,0,1,1), width=3)
        self.glview.addItem(self.x_axis)
        self.glview.addItem(self.y_axis)
        self.glview.addItem(self.z_axis)

        # 半透明彩色cube
        # verts = np.array([
        #     [-0.5,-0.5,-0.5],[0.5,-0.5,-0.5],[0.5,0.5,-0.5],[-0.5,0.5,-0.5],
        #     [-0.5,-0.5,0.5],[0.5,-0.5,0.5],[0.5,0.5,0.5],[-0.5,0.5,0.5]
        # ],dtype=np.float32)
        # faces = np.array([
        #     [0,1,2],[0,2,3],[4,5,6],[4,6,7],
        #     [0,1,5],[0,5,4],[2,3,7],[2,7,6],
        #     [1,2,6],[1,6,5],[0,3,7],[0,7,4]
        # ],dtype=np.int32)
        # colors = np.array([
        #     [1,0,0,0.5],[0,1,0,0.5],[0,0,1,0.5],[1,1,0,0.5],
        #     [0,1,1,0.5],[1,0,1,0.5],[0.5,0.5,0.5,0.5],[0.8,0.3,0.3,0.5],
        #     [0.3,0.8,0.3,0.5],[0.3,0.3,0.8,0.5],[0.8,0.8,0.3,0.5],[0.3,0.8,0.8,0.5]
        # ],dtype=np.float32)
        # self.cube_verts = verts
        # self.faces = faces
        # self.colors = colors
        # self.cube = gl.GLMeshItem(vertexes=verts, faces=faces, faceColors=colors,
        #                           smooth=False, drawEdges=True, edgeColor=(1,1,1,1))
        # self.glview.addItem(self.cube)

        # 半透明浅蓝色 cube
        verts = np.array([
            [-0.5,-0.5,-0.5],[0.5,-0.5,-0.5],[0.5,0.5,-0.5],[-0.5,0.5,-0.5],
            [-0.5,-0.5,0.5],[0.5,-0.5,0.5],[0.5,0.5,0.5],[-0.5,0.5,0.5]
        ], dtype=np.float32)

        faces = np.array([
            [0,1,2],[0,2,3],[4,5,6],[4,6,7],
            [0,1,5],[0,5,4],[2,3,7],[2,7,6],
            [1,2,6],[1,6,5],[0,3,7],[0,7,4]
        ], dtype=np.int32)

        # 单一浅蓝色，透明度高点
        face_color = np.array([0.5, 0.7, 1.0, 0.3], dtype=np.float32)  # RGBA
        colors = np.tile(face_color, (faces.shape[0], 1))

        self.cube_verts = verts
        self.faces = faces
        self.colors = colors
        self.cube = gl.GLMeshItem(vertexes=verts, faces=faces, faceColors=colors,
                                smooth=False, drawEdges=True, edgeColor=(1,1,1,1))
        self.glview.addItem(self.cube)


        # 数值显示
        self.textBox = QtWidgets.QTextEdit()
        self.textBox.setReadOnly(True)
        layout.addWidget(self.textBox,1)

    def read_serial(self):
        while True:
            try:
                data = self.ser.read(256)
                if data:
                    frames = self.parser.input_bytes(data)
                    for fid,payload in frames:
                        if fid==ID_ATT_QUAT and len(payload)==28:
                            rpy, quat = unpack_att_quat(payload)
                            self.latest['rpy']=rpy
                            self.latest['quat']=quat
                        elif fid==ID_RAW_DATA and len(payload)==48:
                            self.latest['raw']=unpack_raw_data(payload)
            except:
                pass
            time.sleep(0.002)

    def update_view(self):
        # 更新cube旋转
        q = self.latest['quat']
        R = quat_to_rotmat(q)
        verts_rot = self.cube_verts @ R.T
        self.cube.setMeshData(vertexes=verts_rot.astype(np.float32),
                              faces=self.faces, faceColors=self.colors)

        # 更新箭头旋转
        origin = np.zeros((3,),dtype=np.float32)
        x_axis = R @ np.array([self.axis_length,0,0],dtype=np.float32)
        y_axis = R @ np.array([0,self.axis_length,0],dtype=np.float32)
        z_axis = R @ np.array([0,0,self.axis_length],dtype=np.float32)
        self.x_axis.setData(pos=np.array([origin, x_axis],dtype=np.float32))
        self.y_axis.setData(pos=np.array([origin, y_axis],dtype=np.float32))
        self.z_axis.setData(pos=np.array([origin, z_axis],dtype=np.float32))

        # 文本显示
        rpy = self.latest['rpy']
        q = self.latest['quat']
        raw = self.latest['raw']
        text = f"姿态角:\n Roll:{rpy[0]:.2f} Pitch:{rpy[1]:.2f} Yaw:{rpy[2]:.2f}\n"
        text += f"四元数:\n q0:{q[0]:.3f} q1:{q[1]:.3f} q2:{q[2]:.3f} q3:{q[3]:.3f}\n"
        if raw:
            text += f"原始数据:\n Acc: {raw[0]:.2f},{raw[1]:.2f},{raw[2]:.2f}\n"
            text += f" Gyro: {raw[3]:.2f},{raw[4]:.2f},{raw[5]:.2f}\n"
            text += f" Mag: {raw[6]:.2f},{raw[7]:.2f},{raw[8]:.2f}\n"
            text += f" Roll/Pitch/Yaw(raw): {raw[9]:.2f},{raw[10]:.2f},{raw[11]:.2f}"
        self.textBox.setPlainText(text)

if __name__=="__main__":
    app = QtWidgets.QApplication(sys.argv)
    w = IMUViewer()
    w.show()
    sys.exit(app.exec_())

