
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
