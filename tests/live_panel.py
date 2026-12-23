"""Desktop view of the loopback ground station for automated simulation runs."""
import math

import numpy as np
from PyQt6.QtCore import Qt
from PyQt6.QtGui import QColor, QImage, QPainter, QPixmap
from PyQt6.QtWidgets import QApplication, QLabel, QPushButton, QVBoxLayout, QWidget


class Panel:
    def __init__(self, title, abort):
        self.app = QApplication([])
        self.window = QWidget()
        self.window.setWindowTitle('DRONA GCS  •  '+title)
        self.window.setStyleSheet('QWidget{background:#101c29;color:white;font-size:14px}'
                                  'QPushButton{background:#ac303c;padding:10px}')
        layout = QVBoxLayout(self.window)
        self.status = QLabel('Starting Gazebo and sensors…')
        self.camera = QLabel('Waiting for camera')
        self.map = QLabel('Waiting for live SLAM map')
        self.tags = QLabel('Automatic start when sensors are ready')
        self.button = QPushButton('Abort simulation flight')
        self.button.setEnabled(False)
        self.aborted = False
        self.abort = abort
        self.button.clicked.connect(self.stop)
        for widget in (self.status,self.camera,self.map,self.tags,self.button):
            layout.addWidget(widget)
        for view,h in ((self.camera,190),(self.map,300)):
            view.setFixedSize(400,h)
            view.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.window.show()
        self.events()

    def stop(self):
        if self.aborted:
            return
        self.aborted = True
        self.button.setEnabled(False)
        try:
            self.abort()
        except (OSError, RuntimeError):
            self.status.setText('Abort request failed. Stop in terminal.')

    def events(self):
        self.app.processEvents()
        if not self.window.isVisible():
            if self.button.isEnabled():
                self.stop()
            raise SystemExit('GCS closed')

    def update(self,data,jpeg):
        mission = data['mission'] or {}
        state = data['state'] or {}
        tags = (data['rescue'] or {}).get('tags',[])
        self.button.setEnabled(bool(mission) and not self.aborted)
        self.status.setText(f"{mission.get('phase','Initializing')}   •   Battery {mission.get('battery','–')}%   •   Auto start")
        self.tags.setText('Confirmed cells   '+str([t['grid_box'] for t in tags]))
        if jpeg:
            self.camera.setPixmap(QPixmap.fromImage(QImage.fromData(jpeg)).scaled(
                self.camera.size(),Qt.AspectRatioMode.KeepAspectRatio))
        grid = data['map']
        if grid:
            w,h=grid['width'],grid['height']
            values=np.array(grid['data'],dtype=np.int8).reshape(h,w)
            pixels=np.where(values<0,103,np.where(values>=50,18,235)).astype('uint8')
            img=QImage(pixels.tobytes(),w,h,w,QImage.Format.Format_Grayscale8).mirrored(False,True)
            pix=QPixmap.fromImage(img)
            if state.get('map_pose'):
                x,y=state['map_pose'][:2]
                ox,oy=grid['origin']['position'][:2]
                z,q=grid['origin']['quaternion_xyzw'][2:]
                a=math.atan2(2*z*q,1-2*z*z)
                dx,dy=(x-ox)/grid['resolution'],(y-oy)/grid['resolution']
                painter=QPainter(pix)
                painter.setBrush(QColor('#00adff'))
                painter.drawEllipse(round(dx*math.cos(a)+dy*math.sin(a))-5,
                                    round(h+dx*math.sin(a)-dy*math.cos(a))-5,10,10)
                painter.end()
            self.map.setPixmap(pix.scaled(self.map.size(),Qt.AspectRatioMode.KeepAspectRatio))
        self.events()
