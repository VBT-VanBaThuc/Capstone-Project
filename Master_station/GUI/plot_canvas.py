import matplotlib
matplotlib.use('Qt5Agg')
import numpy as np

from PyQt5.QtWidgets import QWidget, QVBoxLayout
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure

from mecanum.send_data import (
    RobotSerial, Position, Velocity,
    smc_advanced_controller, generate_circular_path, normalize_angle
)

class PlotCanvas(QWidget):
    def __init__(self, parent=None, width=5, height=4, dpi=100):
        super(PlotCanvas, self).__init__(parent)
        fig = Figure(figsize=(width, height), dpi=dpi)
        self.canvas = FigureCanvas(fig)
        self.ax = fig.add_subplot(111)
        self.ax.set_aspect('equal', adjustable='box') #duy trì tỷ lệ 1:1 giữa trục Y và trục X
        self.ax.set_xlabel("Tọa độ X (cm)")
        self.ax.set_ylabel("Tọa độ Y (cm)")
        self.ax.set_title("Quỹ đạo Robot")
        self.ax.set_xlim([-40, 200])
        self.ax.set_ylim([-40, 200])
        self.ax.grid(True)

        #quỹ đạo mong muốn (trajectory reference)
        self.target_path_line, = self.ax.plot([], [], 'b--', label='Quỹ đạo mong muốn')

        #quỹ đạo thực tế (trajectory reference)
        self.real_time_line, = self.ax.plot([], [], 'r-', label='Quỹ đạo thực tế')

        #vẽ hướng robot
        self.quiver_plot = None

        # self.ax.legend()
        self.ax.legend()
        layout = QVBoxLayout()
        layout.addWidget(self.canvas)
        self.setLayout(layout)
        self.x_data = []
        self.y_data = []

    def plot_target_path(self, path_list):
        # path_list là một danh sách các đối tượng Position
        if not path_list:
            return
        
        # Trích xuất tọa độ x và y từ danh sách
        x_coords = [p.x for p in path_list]
        y_coords = [p.y for p in path_list]
        # thetas = [p.theta for p in path_list]
        # Cập nhật dữ liệu cho đường quỹ đạo mong muốn
        self.target_path_line.set_data(x_coords, y_coords)

        

        # Cập nhật lại giới hạn của biểu đồ và vẽ lại
        self.ax.relim()
        self.ax.autoscale_view()
        self.canvas.draw()

    # Đổi tên hàm cũ để rõ ràng hơn
    def update_real_time_plot(self, x, y, theta):
        """Cập nhật quỹ đạo thực tế từng điểm một."""
        self.x_data.append(x)
        self.y_data.append(y)
        
        # Chỉ cập nhật dữ liệu cho đường quỹ đạo thực tế
        self.real_time_line.set_data(self.x_data, self.y_data)
        

        #vẽ mũi tên
        u_coords = np.cos(theta)
        v_coords = np.sin(theta)

        # 4. Xóa các mũi tên cũ đi nếu có
        if self.quiver_plot:
            self.quiver_plot.remove()

        self.quiver_plot = self.ax.quiver(x, y, u_coords, v_coords,
                                          color='g',          
                                          scale=10,           # Điều chỉnh để có độ dài mũi tên hợp lý
                                          width=0.01)        # Điều chỉnh độ rộng của mũi tên
        
        # Vẽ lại canvas (không cần autoscale ở đây để giữ view ổn định)
        self.canvas.draw()

    def clear_plot(self):
        """
        Xóa toàn bộ dữ liệu trên biểu đồ.
        """
        self.x_data = []
        self.y_data = []
        self.real_time_line.set_data([], [])
        self.canvas.draw()

