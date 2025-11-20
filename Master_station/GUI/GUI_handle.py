import sys
import cv2
from PyQt5 import QtWidgets, uic, QtGui, QtCore

from vd1 import Ui_MainWindow

class GUI_handle(Ui_MainWindow):
    def __init__(self):
        self.setupUi(MainWindow)
        self.camera_thread = None
        self.camera_running = False  # Biến trạng thái


        # Kết nối nút camera
        self.btn_camera.setText("Đóng Camera")
        self.btn_camera.clicked.connect(self.toggle_camera)

    def toggle_camera(self):
        if not self.camera_running:
            # Bật camera
            # self.camera_thread = CameraThread()
            self.camera_thread.frame_ready.connect(self.update_frame)
            self.camera_thread.pose_ready.connect(self.update_pose)
            self.camera_thread.start()

            self.btn_camera.setText("Tắt Camera")
            self.camera_running = True

        else:
            # Tắt camera
            if self.camera_thread:
                self.camera_thread.stop()
                self.camera_thread = None

            self.btn_camera.setText("Mở Camera")
            self.camera_running = False


if __name__ == "__main__":
    import sys
    app = QtWidgets.QApplication(sys.argv)
    MainWindow = QtWidgets.QMainWindow()
    ui = GUI_handle()
    MainWindow.show()
    sys.exit(app.exec_())
