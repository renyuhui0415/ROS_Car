import sys
import struct
import threading
import time
import numpy as np
import serial
from PyQt5 import QtWidgets, QtCore, QtGui
import pyqtgraph.opengl as gl

PORT = "COM12"
BAUD = 115200

START = 0xFF
ID_ATT_QUAT = 0x20
ID_RAW_DATA = 0x21
LEN_ATT_QUAT = 28
LEN_RAW_DATA = 48

class SerialParser:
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
        self.setWindowTitle("IMU Viewer")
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
        self.timer.start(20)

    def initUI(self):
        layout = QtWidgets.QHBoxLayout(self)

        self.glview = gl.GLViewWidget()
        self.glview.opts['distance'] = 6
        self.glview.setBackgroundColor((220,220,220))  # 浅灰背景
        layout.addWidget(self.glview,2)

        # 坐标轴
        self.axis_length = 1.2
        self.x_axis = gl.GLLinePlotItem(pos=np.array([[0,0,0],[self.axis_length,0,0]]),
                                        color=(1,0,0,1), width=3)
        self.y_axis = gl.GLLinePlotItem(pos=np.array([[0,0,0],[0,self.axis_length,0]]),
                                        color=(0,1,0,1), width=3)
        self.z_axis = gl.GLLinePlotItem(pos=np.array([[0,0,0],[0,0,self.axis_length]]),
                                        color=(0,0,1,1), width=3)
        self.glview.addItem(self.x_axis)
        self.glview.addItem(self.y_axis)
        self.glview.addItem(self.z_axis)

        # 坐标轴箭头 (小三角形)
        def make_arrow(direction, color=(1,0,0,1)):
            # 在方向末端画一个小三角形
            l = 0.1
            if direction=='x':
                verts = np.array([[self.axis_length,0,0],
                                  [self.axis_length-l, l/2,0],
                                  [self.axis_length-l, -l/2,0],
                                  [self.axis_length-l,0,l/2],
                                  [self.axis_length-l,0,-l/2]],dtype=np.float32)
            elif direction=='y':
                verts = np.array([[0,self.axis_length,0],
                                  [l/2,self.axis_length-l,0],
                                  [-l/2,self.axis_length-l,0],
                                  [0,self.axis_length-l,l/2],
                                  [0,self.axis_length-l,-l/2]],dtype=np.float32)
            else:
                verts = np.array([[0,0,self.axis_length],
                                  [l/2,0,self.axis_length-l],
                                  [-l/2,0,self.axis_length-l],
                                  [0,l/2,self.axis_length-l],
                                  [0,-l/2,self.axis_length-l]],dtype=np.float32)
            faces = np.array([[0,1,2],[0,2,3],[0,1,3],[0,2,4],[0,3,4],[0,1,4],[1,2,3],[1,2,4]],dtype=np.int32)
            colors = np.tile(np.array(color,dtype=np.float32),(faces.shape[0],1))
            mesh = gl.GLMeshItem(vertexes=verts, faces=faces, faceColors=colors, smooth=True)
            self.glview.addItem(mesh)

        make_arrow('x',(1,0,0,1))
        make_arrow('y',(0,1,0,1))
        make_arrow('z',(0,0,1,1))

        # cube
        v = np.array([[-0.5,-0.5,-0.5],[0.5,-0.5,-0.5],[0.5,0.5,-0.5],[-0.5,0.5,-0.5],
                      [-0.5,-0.5,0.5],[0.5,-0.5,0.5],[0.5,0.5,0.5],[-0.5,0.5,0.5]],dtype=np.float32)
        f = np.array([[0,1,2],[0,2,3],[4,5,6],[4,6,7],
                      [0,1,5],[0,5,4],[2,3,7],[2,7,6],
                      [1,2,6],[1,6,5],[0,3,7],[0,7,4]],dtype=np.int32)
        c = np.tile(np.array([0.5,0.7,1.0,0.2],dtype=np.float32),(f.shape[0],1))
        self.cube_verts = v
        self.faces = f
        self.colors = c
        self.cube = gl.GLMeshItem(vertexes=v, faces=f, faceColors=c, smooth=False, drawEdges=True, edgeColor=(0,0,0,1))
        self.glview.addItem(self.cube)

        # 文本显示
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
        q = self.latest['quat']
        R = quat_to_rotmat(q)
        verts_rot = self.cube_verts @ R.T
        self.cube.setMeshData(vertexes=verts_rot.astype(np.float32),
                              faces=self.faces, faceColors=self.colors)

        # 更新箭头
        origin = np.zeros((3,),dtype=np.float32)
        self.x_axis.setData(pos=np.array([origin, R @ np.array([self.axis_length,0,0])]))
        self.y_axis.setData(pos=np.array([origin, R @ np.array([0,self.axis_length,0])]))
        self.z_axis.setData(pos=np.array([origin, R @ np.array([0,0,self.axis_length])]))

        rpy = self.latest['rpy']
        q = self.latest['quat']
        raw = self.latest['raw']
        text = f"Roll:{rpy[0]:.2f} Pitch:{rpy[1]:.2f} Yaw:{rpy[2]:.2f}\n"
        text += f"Quat: {q[0]:.3f},{q[1]:.3f},{q[2]:.3f},{q[3]:.3f}\n"
        if raw:
            text += f"Acc: {raw[0]:.2f},{raw[1]:.2f},{raw[2]:.2f}\n"
            text += f"Gyro:{raw[3]:.2f},{raw[4]:.2f},{raw[5]:.2f}\n"
            text += f"Mag: {raw[6]:.2f},{raw[7]:.2f},{raw[8]:.2f}\n"
        self.textBox.setPlainText(text)

if __name__=="__main__":
    app = QtWidgets.QApplication(sys.argv)
    w = IMUViewer()
    w.show()
    sys.exit(app.exec_())
