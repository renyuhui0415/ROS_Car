from PyQt5 import QtWidgets, QtCore, QtGui
import pyqtgraph.opengl as gl
import numpy as np

class IMUViewer(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("IMU Viewer")
        self.resize(1200,600)

        self.latest = {'quat':(1,0,0,0)}

        layout = QtWidgets.QHBoxLayout(self)
        self.glview = gl.GLViewWidget()
        self.glview.opts['distance'] = 6
        self.glview.setBackgroundColor((220,220,220))
        layout.addWidget(self.glview, 2)

        # 坐标轴
        self.axis_length = 1.2
        self.x_axis = gl.GLLinePlotItem(pos=np.array([[0,0,0],[self.axis_length,0,0]]), color=(1,0,0,1), width=3)
        self.y_axis = gl.GLLinePlotItem(pos=np.array([[0,0,0],[0,self.axis_length,0]]), color=(0,1,0,1), width=3)
        self.z_axis = gl.GLLinePlotItem(pos=np.array([[0,0,0],[0,0,self.axis_length]]), color=(0,0,1,1), width=3)
        self.glview.addItem(self.x_axis)
        self.glview.addItem(self.y_axis)
        self.glview.addItem(self.z_axis)

        # Cube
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

        # 用 QLabel 模拟轴末端文字
        self.label_x = QtWidgets.QLabel("X", self)
        self.label_x.setStyleSheet("color:red; font-weight:bold")
        self.label_x.setAttribute(QtCore.Qt.WA_TransparentForMouseEvents)

        self.label_y = QtWidgets.QLabel("Y", self)
        self.label_y.setStyleSheet("color:green; font-weight:bold")
        self.label_y.setAttribute(QtCore.Qt.WA_TransparentForMouseEvents)

        self.label_z = QtWidgets.QLabel("Z", self)
        self.label_z.setStyleSheet("color:blue; font-weight:bold")
        self.label_z.setAttribute(QtCore.Qt.WA_TransparentForMouseEvents)

        # Timer 更新 cube 和轴
        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.update_view)
        self.timer.start(20)

    def quat_to_rotmat(self, q):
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

    def update_view(self):
        q = self.latest['quat']
        R = self.quat_to_rotmat(q)
        verts_rot = self.cube_verts @ R.T
        self.cube.setMeshData(vertexes=verts_rot.astype(np.float32), faces=self.faces, faceColors=self.colors)

        # 更新轴线
        origin = np.zeros((3,),dtype=np.float32)
        self.x_axis.setData(pos=np.array([origin, R @ np.array([self.axis_length,0,0])]))
        self.y_axis.setData(pos=np.array([origin, R @ np.array([0,self.axis_length,0])]))
        self.z_axis.setData(pos=np.array([origin, R @ np.array([0,0,self.axis_length])]))

        # 将轴末端位置投影到窗口坐标显示 QLabel
        def world_to_screen(pos):
            # 简单近似：GLViewWidget的窗口比例映射
            w, h = self.glview.width(), self.glview.height()
            x = w/2 + pos[0]*100
            y = h/2 - pos[1]*100
            return int(x), int(y)

        x_pos, y_pos = world_to_screen(R @ np.array([self.axis_length,0,0]))
        self.label_x.move(x_pos, y_pos)

        x_pos, y_pos = world_to_screen(R @ np.array([0,self.axis_length,0]))
        self.label_y.move(x_pos, y_pos)

        x_pos, y_pos = world_to_screen(R @ np.array([0,0,self.axis_length]))
        self.label_z.move(x_pos, y_pos)
