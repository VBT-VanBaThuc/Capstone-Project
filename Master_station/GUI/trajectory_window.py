from PyQt5.QtWidgets import QMainWindow, QVBoxLayout
from PyQt5.QtCore import pyqtSlot, pyqtSignal

# Import lớp giao diện từ file được sinh ra
from mecanum.GUI.display_trajectory import Ui_MainWindow 
# Import widget Matplotlib tùy chỉnh của bạn
from mecanum.GUI.plot_canvas import PlotCanvas

class TrajectoryWindow(QMainWindow):
    # Tín hiệu này sẽ được phát ra khi cửa sổ đóng lại
    # để báo cho cửa sổ chính biết.
    closing = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__(parent)

        # 1. Thiết lập giao diện từ file display_trajectory.py
        self.ui = Ui_MainWindow()
        self.ui.setupUi(self)
        self.setWindowTitle("Quỹ đạo Robot theo thời gian thực")

        # 2. Tạo và chèn PlotCanvas vào vị trí plotWidget
        self.plot_canvas = PlotCanvas(self)
        layout = QVBoxLayout(self.ui.plotWidget)
        layout.addWidget(self.plot_canvas)

    @pyqtSlot(list)
    def display_target_path(self, path):
        if self.plot_canvas:
            self.plot_canvas.plot_target_path(path)

    # Đổi tên slot cũ cho nhất quán
    @pyqtSlot(float, float, float)
    def update_real_time_plot(self, x, y, theta):
        if self.plot_canvas:
            self.plot_canvas.update_real_time_plot(x, y, theta)

    def closeEvent(self, event):
        """
        Ghi đè sự kiện đóng cửa sổ để phát ra tín hiệu.
        """
        self.closing.emit()
        event.accept()