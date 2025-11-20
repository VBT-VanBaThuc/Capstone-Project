import serial
import time
import math
import struct # Thư viện để làm việc với dữ liệu nhị phân
from typing import Optional, List
import numpy as np
# import matplotlib.pyplot as plt
import cv2
import threading



from PyQt5.QtCore import QThread, pyqtSignal, pyqtSlot
# from mecanum.send_data import (
#     RobotSerial, Position, Velocity,
#     smc_advanced_controller, generate_circular_path, normalize_angle
# )


# ==============================================================================
# CÁC HẰNG SỐ VÀ THAM SỐ 
# ==============================================================================
PI = math.pi
DISTANCE_THRESHOLD = 0.01
ANGLE_THRESHOLD = 0.025
K_X = 0.4 #0.43
K_Y = 0.4
K_THETA = 0.5 #0.435
PHI_POS = 0.15
PHI_THETA = 0.03
MAX_ANGULAR_VEL = 0.75 

# ==============================================================================
# HÀM BỔ SUNG CHO BĐK
# ==============================================================================
class Position:
    def __init__(self, x: float = 0.0, y: float = 0.0, theta: float = 0.0):
        self.x = x
        self.y = y
        self.theta = theta

    def __str__(self):
        return f"Position(x={self.x:.3f}, y={self.y:.3f}, theta={self.theta:.3f})"

class Velocity:
    def __init__(self, vx: float = 0.0, vy: float = 0.0, omega: float = 0.0):
        self.vx = vx
        self.vy = vy
        self.omega = omega

def normalize_angle(angle: float) -> float:
    a = (angle + PI) % (2.0 * PI)
    if a < 0.0:
        a += 2.0 * PI
    return a - PI

def saturation(s: float, eps: float) -> float:
    if s > eps: return 1.0
    elif s < -eps: return -1.0
    else: return s / eps

def clamp(value: float, min_val: float, max_val: float) -> float:
    return max(min_val, min(value, max_val))


# ==============================================================================
# DỮ LIỆU GLOBAL CHO PHÉP ĐO TUYỆT ĐỐI THỰC TỪ CAMERA
# ==============================================================================
class AbsoluteMeasurementData:
    """
    Lớp để chứa dữ liệu từ cảm biến tuyệt đối (camera) và cờ một cách an toàn,
    sử dụng Lock để chống xung đột dữ liệu (data race).
    """
    def __init__(self):
        self.update_flag = False
        self.new_position = Position()
        self.lock = threading.Lock()
# Tạo một biến toàn cục duy nhất để chương trình sử dụng
ABSOLUTE_MEASUREMENT = AbsoluteMeasurementData()


# ==============================================================================
# BỘ ĐIỀU KHIỂN TRƯỢT(Feedforward + Decoupling)
# ==============================================================================
def smc_advanced_controller(current: Position,
                            position_target: Position,
                            velocity_target: Velocity, # Vận tốc mong muốn (xd_dot, yd_dot)
                            yaw_target: float,
                            omega_d: float = 0.0) -> Velocity:
    """
    Luật điều khiển:
    vx = kx*sat(eRx) + ωz*eRy + ẋd*cos(θ) + ẏd*sin(θ)
    vy = ky*sat(eRy) - ωz*eRx - ẋd*sin(θ) + ẏd*cos(θ)
    ωz = kθ*sat(eθ)
    """
    
    # --- PHẦN 1: TÍNH TOÁN SAI SỐ ---
    # Sai số vị trí trong hệ tọa độ toàn cục
    e_x_global = position_target.x - current.x
    e_y_global = position_target.y - current.y
    
    # Sai số góc so với hướng mong muốn
    angle_error = normalize_angle(yaw_target - current.theta)
    
    # Chuyển đổi sai số vị trí sang hệ quy chiếu của robot
    cos_theta = math.cos(current.theta)
    sin_theta = math.sin(current.theta)
    eRx = cos_theta * e_x_global + sin_theta * e_y_global
    eRy = -sin_theta * e_x_global + cos_theta * e_y_global

    # --- PHẦN 2: TÍNH TOÁN CÁC LỆNH VẬN TỐC THEO CÔNG THỨC ---
    
    # 2.1. Lệnh vận tốc góc ωz (điều khiển yaw)
    # Đây là thành phần: ωz 
    omega_feedback = K_THETA * saturation(angle_error, PHI_THETA)
    omega_cmd = omega_d + omega_feedback    
    # 2.2. Thành phần cấp tiến (Feedforward)
    # Chiếu vận tốc mong muốn (velocity_target) từ hệ toàn cục sang hệ robot
    vx_feedforward = velocity_target.vx * cos_theta + velocity_target.vy * sin_theta
    vy_feedforward = -velocity_target.vx * sin_theta + velocity_target.vy * cos_theta
    
    # 2.3. Thành phần phản hồi (Feedback)
    # Đây là thành phần: kx*sat(eRx) và ky*sat(eRy)
    vx_feedback = K_X * saturation(eRx, PHI_POS)
    vy_feedback = K_Y * saturation(eRy, PHI_POS)
    
    # 2.4. Thành phần bù phi tuyến (Decoupling)
    # Đây là thành phần: +ωz*eRy và -ωz*eRx
    vx_decoupling =  omega_cmd * eRy
    vy_decoupling = -omega_cmd * eRx
    
    # 2.5. Tổng hợp lại để có lệnh cuối cùng
    vx_cmd = vx_feedback + vx_decoupling + vx_feedforward
    vy_cmd = vy_feedback + vy_decoupling + vy_feedforward
    final_omega = clamp(omega_cmd, -MAX_ANGULAR_VEL, MAX_ANGULAR_VEL)

    return Velocity(vx=vx_cmd, vy=vy_cmd, omega=final_omega)


# ==============================================================================
# LỚP GIAO TIẾP SERIAL 
# ==============================================================================
class RobotSerial:
    def __init__(self, port, baudrate, timeout=0.1):
        self.ser = serial.Serial(port, baudrate, timeout=timeout)
        print(f"Đã kết nối tới {port}")

    def send_velocity_command(self, vx: float, vy: float, omega: float):
        """
        Đóng gói và gửi lệnh vận tốc theo đúng protocol nhị phân.
        """
        # NHÂN 1000.0f như trong code C `decodeCommand` yêu cầu
        vx_scaled = vx * 1000.0
        vy_scaled = vy * 1000.0
        omega_scaled = omega * 1000.0
        
        # Đóng gói 3 giá trị float vào 12 bytes, định dạng little-endian ('<')
        payload = struct.pack('<fff', vx_scaled, vy_scaled, omega_scaled)
        
        # Tạo gói tin hoàn chỉnh: Header (2 bytes) + Payload (12 bytes) + Footer (1 byte)
        packet = b'\xFF\xFE' + payload + b'\xFF'
        self.ser.write(packet)

    def read_odometry_packet(self) -> Optional[Position]:
        """
        Đọc và giải mã gói tin odometry từ STM32.
        CẢI TIẾN: Xử lý buffer để luôn lấy packet mới nhất.
        """
        last_packet_data = None
        # Vòng lặp để đọc hết tất cả các packet hoàn chỉnh đang có trong buffer
        while self.ser.in_waiting >= 15: # 15 là kích thước của 1 packet
            # Tìm header 0xFA 0xFB
            if self.ser.read(1) == b'\xFA' and self.ser.read(1) == b'\xFB':
                payload = self.ser.read(12)
                footer = self.ser.read(1)
                
                if footer == b'\xFA' and len(payload) == 12:
                    try:
                        # Lưu dữ liệu packet hợp lệ cuối cùng tìm thấy
                        last_packet_data = payload
                    except struct.error:
                        pass
            # Nếu không tìm thấy header, vòng lặp sẽ tự động đọc byte tiếp theo
            
        # Chỉ giải nén packet cuối cùng sau khi đã xả hết buffer
        if last_packet_data:
            x, y, theta = struct.unpack('<fff', last_packet_data)
            return Position(x, y, theta)
            
        return None
    
    def read_velocity_feedback(self) -> Optional[tuple]:
        """
        Phiên bản tối ưu hơn - đọc toàn bộ buffer một lần rồi xử lý
        """
        PACKET_SIZE = 15
        PACKET_HEADER = b'\xFC\xFD'
        PACKET_FOOTER = b'\xFC'
        
        # Đọc toàn bộ buffer hiện có
        if self.ser.in_waiting < PACKET_SIZE:
            return None
            
        buffer_data = self.ser.read(self.ser.in_waiting)
        last_valid_payload = None
        
        # Tìm tất cả các packet hợp lệ trong buffer
        i = 0
        while i <= len(buffer_data) - PACKET_SIZE:
            # Tìm header
            if buffer_data[i:i+2] == PACKET_HEADER:
                # Kiểm tra footer
                if buffer_data[i+PACKET_SIZE-1:i+PACKET_SIZE] == PACKET_FOOTER:
                    # Packet hợp lệ - lưu payload
                    last_valid_payload = buffer_data[i+2:i+14]  # 12 bytes payload
                    i += PACKET_SIZE  # Nhảy tới packet tiếp theo
                else:
                    i += 1  # Tìm tiếp
            else:
                i += 1
        
        # Giải nén payload cuối cùng
        if last_valid_payload:
            try:
                vx, vy, theta = struct.unpack('<fff', last_valid_payload)
                return (vx, vy, theta)
            except struct.error:
                print("Warning: Failed to unpack velocity data")
                return None
                
        return None
    
    def close(self):
        # Gửi lệnh dừng trước khi đóng
        print("Gửi lệnh dừng tới robot...")
        self.send_velocity_command(0.0, 0.0, 0.0)
        time.sleep(0.1)
        self.ser.close()
        print("Đã đóng cổng serial.")


# ==============================================================================
# TẠO QUỸ ĐẠO 
# ==============================================================================
def generate_circular_path(center_x: float, center_y: float, radius: float, num_points_per_lap: int, laps: int = 1) -> List[Position]:
    """
    Tạo ra một danh sách các điểm (waypoints) nằm trên một đường tròn.
    """
    waypoints = []
    total_points = num_points_per_lap * laps

    # Đi hết một vòng tròn (2*PI radian)
    for i in range(total_points):
        angle = (i / total_points) * (laps * 2 * math.pi)
        
        # Tính tọa độ (x, y) của điểm trên đường tròn
        x = center_x + radius * math.cos(angle)
        y = center_y + radius * math.sin(angle)
        
        # Góc tiếp tuyến tại điểm đó (dùng để robot hướng theo nếu cần)
        # Bỏ qua nếu dùng SMC độc lập
        tangent_angle = math.pi/2 #normalize_angle(angle + math.pi / 2)
        
        waypoints.append(Position(x, y, tangent_angle))
    if waypoints:
        waypoints.append(waypoints[0])
    return waypoints

def generate_line_path(start_pos: tuple, end_pos: tuple, num_points: int) -> List[Position]:
    """Tạo ra một quỹ đạo đường thẳng."""
    waypoints = []
    for i in range(num_points + 1):
        t = i / num_points
        x = start_pos[0] * (1 - t) + end_pos[0] * t
        y = start_pos[1] * (1 - t) + end_pos[1] * t
        waypoints.append(Position(x, y, 0.0))
    return waypoints

def generate_square_path(start_corner: tuple, side_length: float, num_points_per_side: int) -> List[Position]:
    """Tạo ra một quỹ đạo hình vuông."""
    x0, y0 = start_corner
    p1 = (x0, y0)
    p2 = (x0 + side_length, y0)
    p3 = (x0 + side_length, y0 + side_length)
    p4 = (x0, y0 + side_length)
    
    path = []
    path.extend(generate_line_path(p1, p2, num_points_per_side)[:-1]) # Bỏ điểm cuối để không trùng
    path.extend(generate_line_path(p2, p3, num_points_per_side)[:-1])
    path.extend(generate_line_path(p3, p4, num_points_per_side)[:-1])
    path.extend(generate_line_path(p4, p1, num_points_per_side)) # Giữ điểm cuối cùng
    return path


# ==============================================================================
# LỚP HIỂN THỊ DỮ LIỆU 
# ==============================================================================
# class LivePlotter:
#     def __init__(self, path_waypoints: List[Position]):
#         # --- Dữ liệu để vẽ ---
#         self.path_x = [p.x for p in path_waypoints]
#         self.path_y = [p.y for p in path_waypoints]
        
#         # Lịch sử cho quỹ đạo
#         self.robot_history_x = []
#         self.robot_history_y = []

#         # Lịch sử cho các đồ thị sai số
#         self.time_history = []
#         self.error_x_history = []
#         self.error_y_history = []
#         self.error_theta_history = []

#         # --- Cài đặt đồ thị ---
#         #plt.ion()
#         #self.fig = plt.figure(figsize=(14, 8)) # Cửa sổ lớn hơn
        
#         # Sử dụng GridSpec để có bố cục linh hoạt
#         gs_main = self.fig.add_gridspec(1, 2, width_ratios=[3, 2])
        
#         # Cột trái cho đồ thị quỹ đạo
#         self.ax_traj = self.fig.add_subplot(gs_main[0, 0])
        
#         # Cột phải chứa một lưới con 3 hàng, 1 cột cho các đồ thị sai số
#         gs_right = gs_main[0, 1].subgridspec(3, 1, hspace=0.4)
#         self.ax_err_x = self.fig.add_subplot(gs_right[0, 0])
#         self.ax_err_y = self.fig.add_subplot(gs_right[1, 0], sharex=self.ax_err_x)
#         self.ax_err_theta = self.fig.add_subplot(gs_right[2, 0], sharex=self.ax_err_x)

#         # --- Cấu hình subplot 1: Đồ thị quỹ đạo ---
#         self.ax_traj.plot(self.path_x, self.path_y, 'g--', label='Reference Path')
#         self.line_robot, = self.ax_traj.plot([], [], 'r-', linewidth=2, label='Robot Trajectory')
#         self.robot_body, = self.ax_traj.plot([], [], 'ro', markersize=10)
#         self.robot_direction, = self.ax_traj.plot([], [], 'r-', linewidth=2)
#         self.setpoint_marker, = self.ax_traj.plot([], [], 'cx', markersize=12, label='Current Setpoint') 

#         self.ax_traj.set_title("Robot Trajectory")
#         self.ax_traj.set_xlabel("X (m)"), self.ax_traj.set_ylabel("Y (m)")
#         self.ax_traj.legend(), self.ax_traj.grid(True), self.ax_traj.set_aspect('equal', adjustable='box')

#         # --- Cấu hình các đồ thị sai số ---
#         self.line_err_x, = self.ax_err_x.plot([], [], 'b-')
#         self.ax_err_x.set_title("Position Error X"), self.ax_err_x.set_ylabel("ex (m)"), self.ax_err_x.grid(True)
        
#         self.line_err_y, = self.ax_err_y.plot([], [], 'm-')
#         self.ax_err_y.set_title("Position Error Y"), self.ax_err_y.set_ylabel("ey (m)"), self.ax_err_y.grid(True)

#         self.line_err_theta, = self.ax_err_theta.plot([], [], 'c-')
#         self.ax_err_theta.set_title("Orientation Error"), self.ax_err_theta.set_ylabel("e_theta (rad)"), self.ax_err_theta.grid(True)
#         self.ax_err_theta.set_xlabel("Time (s)")

#         #self.fig.tight_layout(), plt.show()
    
    # def handle_position_jump(self, jump_pos: Position):
    #     """Thêm một điểm NaN để ngắt đường vẽ, tránh một đường thẳng dài trên đồ thị."""
    #     self.robot_history_x.append(float('nan'))
    #     self.robot_history_y.append(float('nan'))
    #     # Sau đó thêm điểm mới để bắt đầu vẽ lại từ đó
    #     self.robot_history_x.append(jump_pos.x)
    #     self.robot_history_y.append(jump_pos.y)

    # def add_data(self, robot_pos: Position, error_x: float, error_y: float, error_theta: float, elapsed_time: float):
    #     """Thêm dữ liệu mới cho tất cả các đồ thị."""
    #     # Dữ liệu cho quỹ đạo
    #     self.robot_history_x.append(robot_pos.x)
    #     self.robot_history_y.append(robot_pos.y)
        
    #     # Dữ liệu cho sai số
    #     self.time_history.append(elapsed_time)
    #     self.error_x_history.append(error_x)
    #     self.error_y_history.append(error_y)
    #     self.error_theta_history.append(error_theta)

    # def update_plot(self, robot_pos: Position, setpoint_pos: Position):
    #     """Cập nhật lại tất cả các đồ thị."""
    #     # Cập nhật đồ thị quỹ đạo
    #     self.line_robot.set_data(self.robot_history_x, self.robot_history_y)
    #     self.robot_body.set_data([robot_pos.x], [robot_pos.y])
    #     direction_len = 0.1
    #     dir_x = robot_pos.x + direction_len * math.cos(robot_pos.theta)
    #     dir_y = robot_pos.y + direction_len * math.sin(robot_pos.theta)
    #     self.robot_direction.set_data([robot_pos.x, dir_x], [robot_pos.y, dir_y])
    #     self.setpoint_marker.set_data([setpoint_pos.x], [setpoint_pos.y])

    #     # Cập nhật các đồ thị sai số
    #     self.line_err_x.set_data(self.time_history, self.error_x_history)
    #     self.line_err_y.set_data(self.time_history, self.error_y_history)
    #     self.line_err_theta.set_data(self.time_history, self.error_theta_history)

    #     # Autoscale tất cả các trục
    #     for ax in [self.ax_traj, self.ax_err_x, self.ax_err_y, self.ax_err_theta]:
    #         ax.relim()
    #         ax.autoscale_view()

    #     # Vẽ lại
    #     self.fig.canvas.flush_events()
    #     self.fig.canvas.draw_idle()


# ==============================================================================
# CUNG CẤP VỊ TRÍ
# ==============================================================================
import math
import time
from typing import Optional

# Giả định các lớp Position và ABSOLUTE_MEASUREMENT đã tồn tại ở đâu đó
# from your_other_file import Position, ABSOLUTE_MEASUREMENT, normalize_angle, RobotSerial, LivePlotter

class UartPositionSource:
    """
    Lớp trừu tượng hóa việc cung cấp vị trí.
    PHIÊN BẢN MỚI: Nhận phản hồi vận tốc từ UART, tự tính toán Odometry,
    và sử dụng offset để đồng bộ hóa góc Yaw với Camera.
    """
    def __init__(self, robot_communicator: RobotSerial, plotter = None):
        self.comm = robot_communicator
        self.current_pos = Position(0.0, 0.0, 0.0) # Trạng thái được quản lý nội bộ
        self.last_update_time = time.time()
        self._is_initialized = False # Cờ báo đã có vị trí ĐẦU TIÊN từ camera chưa
        # self.plotter = plotter
        
        # --- CÁC BIẾN MỚI ĐỂ QUẢN LÝ OFFSET CHO GÓC YAW ---
        self.yaw_offset = 0.0           # Lưu chênh lệch góc giữa hệ tọa độ robot và thế giới
        self.last_robot_yaw = 0.0       # Lưu góc yaw cuối cùng đọc từ robot (hệ tọa độ robot)
        self._offset_is_calculated = False # Cờ báo đã tính offset lần đầu tiên chưa
        self.flag_init_angle = False
        # ---------------------------------------------------

        print("Đã khởi tạo nguồn vị trí từ UART (Odometry trên PC với Yaw Offset).")

    def get_position(self) -> Optional[Position]:
        # --- PHẦN 1: TÍNH TOÁN ODOMETRY TỪ DỮ LIỆU ROBOT ---
        # Luôn đọc dữ liệu từ robot để có thông tin vận tốc và góc yaw cục bộ mới nhất.
        feedback_data = self.comm.read_velocity_feedback()
        if feedback_data:
            measured_vx, measured_vy, measured_theta = feedback_data
            
            # Luôn cập nhật góc yaw cục bộ mới nhất từ robot
            self.last_robot_yaw = measured_theta
            
            # Chỉ thực hiện tính toán odometry nếu hệ thống đã được khởi tạo bởi camera
            if self._is_initialized:
                dt = time.time() - self.last_update_time
                self.last_update_time = time.time()

                # 1a. Tính toán sự thay đổi vị trí X, Y (giữ nguyên logic cũ)
                # Phép tính này sử dụng góc toàn cục (self.current_pos.theta)
                cos_theta = math.cos(self.current_pos.theta)
                sin_theta = math.sin(self.current_pos.theta)
                vx_global = measured_vx * cos_theta - measured_vy * sin_theta
                vy_global = measured_vx * sin_theta + measured_vy * cos_theta
                self.current_pos.x += vx_global * dt
                self.current_pos.y += vy_global * dt

                # 1b. Cập nhật góc Yaw toàn cục bằng cách áp dụng offset
                # Thay vì `self.current_pos.theta = measured_theta`
                self.current_pos.theta = normalize_angle(measured_theta + self.yaw_offset)
            
        # --- PHẦN 2: KIỂM TRA VÀ ÁP DỤNG HIỆU CHỈNH TỪ CAMERA ---
        with ABSOLUTE_MEASUREMENT.lock:
            if ABSOLUTE_MEASUREMENT.update_flag:
                camera_pos = ABSOLUTE_MEASUREMENT.new_position # Đây là "sự thật" từ camera

                # 2a. Nếu offset chưa được tính, hãy tính nó ngay bây giờ
                if not self._offset_is_calculated:
                    # Offset = (góc toàn cục thật) - (góc cục bộ của robot)
                    self.yaw_offset = normalize_angle(camera_pos.theta - self.last_robot_yaw)
                    self._offset_is_calculated = True
                    print(f"--- [INFO] Yaw Offset được tính toán và khóa lại: {math.degrees(self.yaw_offset):.2f} độ ---")

                # 2b. Ghi đè lại TOÀN BỘ vị trí hiện tại bằng dữ liệu camera
                # Việc này reset mọi sai số tích lũy của odometry (cả x, y, và theta)
                old_pos_str = str(self.current_pos)
                self.current_pos = camera_pos
                
                # 2c. Đánh dấu hệ thống đã sẵn sàng và khởi động lại timer cho odometry
                if not self._is_initialized:
                    self._is_initialized = True
                    self.last_update_time = time.time()

                # In thông báo và cập nhật plotter
                print(f"\n!!! VỊ TRÍ ĐƯỢC HIỆU CHỈNH: Từ {old_pos_str} -> Tới {str(self.current_pos)} !!!")
                # if self.plotter:
                #     self.plotter.handle_position_jump(self.current_pos)
                
                # Hạ cờ để không sử dụng lại dữ liệu cũ này
                ABSOLUTE_MEASUREMENT.update_flag = False

        # --- PHẦN 3: TRẢ VỀ KẾT QUẢ ---
        # Chỉ trả về vị trí sau khi đã được camera khởi tạo lần đầu tiên
        if not self._is_initialized:
            return None 
        else:
            return self.current_pos


# ==============================================================================
# LỚP HIỂN THỊ DỮ LIỆU ĐƠN GIẢN HÓA CHO VIỆC ĐI ĐẾN ĐIỂM
# ==============================================================================
class GoToGoalPlotter:
    def __init__(self, goal_pos: Position):
        # --- Dữ liệu để vẽ ---
        self.robot_history_x = []
        self.robot_history_y = []

        # --- Cài đặt đồ thị ---
        #plt.ion()
        #self.fig, self.ax = plt.subplots(figsize=(8, 8))
        
        # Vẽ điểm đích là một ngôi sao màu xanh lá
        self.ax.plot(goal_pos.x, goal_pos.y, 'g*', markersize=20, label='Điểm Đích (Goal)')

        # Vẽ hướng đích là một mũi tên
        arrow_len = 0.2
        goal_dir_x = goal_pos.x + arrow_len * math.cos(goal_pos.theta)
        goal_dir_y = goal_pos.y + arrow_len * math.sin(goal_pos.theta)
        self.ax.arrow(goal_pos.x, goal_pos.y, goal_dir_x - goal_pos.x, goal_dir_y - goal_pos.y,
                      head_width=0.04, head_length=0.05, fc='g', ec='g')
        
        # Tạo đối tượng đường đi của robot sẽ được cập nhật
        self.line_robot, = self.ax.plot([], [], 'r-', linewidth=2, label='Quỹ đạo Robot')
        self.robot_body, = self.ax.plot([], [], 'ro', markersize=10)
        self.robot_direction, = self.ax.plot([], [], 'r-', linewidth=2)

        # Cấu hình đồ thị
        self.ax.set_title("Robot di chuyển đến điểm đích")
        self.ax.set_xlabel("X (m)"), self.ax.set_ylabel("Y (m)")
        self.ax.legend(), self.ax.grid(True), self.ax.set_aspect('equal', adjustable='box')
        #plt.show()

    def update_plot(self, robot_pos: Position):
        """Cập nhật lại đồ thị với vị trí mới của robot."""
        self.robot_history_x.append(robot_pos.x)
        self.robot_history_y.append(robot_pos.y)

        # Cập nhật đường đi của robot
        self.line_robot.set_data(self.robot_history_x, self.robot_history_y)
        
        # Cập nhật thân và hướng robot
        self.robot_body.set_data([robot_pos.x], [robot_pos.y])
        direction_len = 0.1
        dir_x = robot_pos.x + direction_len * math.cos(robot_pos.theta)
        dir_y = robot_pos.y + direction_len * math.sin(robot_pos.theta)
        self.robot_direction.set_data([robot_pos.x, dir_x], [robot_pos.y, dir_y])
        
        # Tự động điều chỉnh giới hạn trục để robot luôn trong tầm nhìn
        self.ax.relim()
        self.ax.autoscale_view()
        
        # Vẽ lại
        self.fig.canvas.flush_events()
        self.fig.canvas.draw_idle()


# ==============================================================================
# HÀM LOGIC ĐIỀU KHIỂN ĐI ĐẾN MỘT ĐIỂM
# ==============================================================================
def go_to_goal(robot_serial: RobotSerial, 
               position_provider: UartPositionSource, 
               goal_position: Position, 
               plotter: GoToGoalPlotter):
    """
    Hàm điều khiển robot từ vị trí hiện tại đến một điểm đích (goal_position).
    """
    CONTROL_FREQUENCY = 20 # 20Hz
    current_pos = None
    
    print(f"Bắt đầu di chuyển đến điểm ({goal_position.x:.2f}, {goal_position.y:.2f}, {goal_position.theta:.2f} rad)")

    # Chờ nhận vị trí ban đầu
    while current_pos is None:
        current_pos = position_provider.get_position()
        print("Đang chờ vị trí ban đầu của robot...", end='\r')
        time.sleep(0.1)

    # Vòng lặp điều khiển chính
    while True:
        loop_start_time = time.time()
        
        # Lấy vị trí mới nhất
        new_pos = position_provider.get_position()
        if new_pos:
            current_pos = new_pos
            
        if not current_pos:
            time.sleep(1.0 / CONTROL_FREQUENCY)
            continue

        # --- 1. TÍNH TOÁN SAI SỐ SO VỚI ĐÍCH ---
        error_x = goal_position.x - current_pos.x
        error_y = goal_position.y - current_pos.y
        dist_to_goal = math.sqrt(error_x**2 + error_y**2)
        angle_error_to_goal = normalize_angle(goal_position.theta - current_pos.theta)

        # In thông tin ra màn hình
        print(f"Đang di chuyển... Khoảng cách: {dist_to_goal:.3f} m, Lỗi góc: {angle_error_to_goal:.2f} rad", end='\r')

        # --- 2. KIỂM TRA ĐIỀU KIỆN DỪNG ---
        if dist_to_goal <= DISTANCE_THRESHOLD and abs(angle_error_to_goal) <= ANGLE_THRESHOLD:
            print("\nĐã đến đích và ổn định!")
            break # Thoát khỏi vòng lặp

        # --- 3. GỌI BỘ ĐIỀU KHIỂN ---
        # Đối với nhiệm vụ đi đến điểm, vận tốc mục tiêu tại đích là 0
        velocity_target = Velocity(vx=0, vy=0, omega=0)
        
        command_velocity = smc_advanced_controller(
            current=current_pos,
            position_target=goal_position,  # Mục tiêu vị trí luôn là điểm đích
            velocity_target=velocity_target,
            yaw_target=goal_position.theta  # Mục tiêu hướng luôn là hướng của đích
        )

        # --- 4. GỬI LỆNH VÀ CẬP NHẬT ---
        robot_serial.send_velocity_command(
            command_velocity.vx,
            command_velocity.vy,
            command_velocity.omega
        )
        
        # Cập nhật đồ thị
        plotter.update_plot(current_pos)

        # Duy trì tần số vòng lặp
        elapsed_time = time.time() - loop_start_time
        delay = (1.0 / CONTROL_FREQUENCY) - elapsed_time
        if delay > 0:
            time.sleep(delay)
            
    # Gửi lệnh dừng cuối cùng để đảm bảo an toàn
    robot_serial.send_velocity_command(0.0, 0.0, 0.0)



class SerialQThread(QThread):
    log = pyqtSignal(str)  # Dùng để gửi log ra ngoài (có thể dùng để hiển thị hoặc debug)
    finished = pyqtSignal()

    request_gui_data = pyqtSignal(str)

    new_pose_trajectory_for_plot = pyqtSignal(float, float, float)
    trajectory_ref_for_plot = pyqtSignal(list)
    
    def __init__(self, port = "COM6", baudrate=115200, parent=None):
        super().__init__(parent)
        self.port = port
        self.baudrate = baudrate
        self.running = False

        self.current_pose = None #biến lấy pose mới nhất từ class CameraQthread
        self.signal_variable = None #Tên biến trên GUI yêu cầu GUI gửi về
        self.is_sending_data = False # Cờ để điều khiển việc gửi dữ liệu
       
        # Biến lưu trạng thái quỹ đạo
        self.waypoint_index = 0
        self.path_history = []

    def update_current_pose(self, pose_tuple):
        x, y, yaw = pose_tuple
        self.current_pose = Position(x, y, yaw)
        self.flag_current_pose_available = True

    @pyqtSlot(str)
    def receive_gui_edt_thetad(self, value): #cập nhật thêm góc yaw setpoint trên GUI, sau đó mới gửi cho robot
        self.setpoint_theta = float(value)

        print(f"[Serial] robot đến setpint: x = {self.setpoint_x:.1f}, y =  {self.setpoint_y:.1f}, theta = {self.setpoint_theta}")

        



    @pyqtSlot(float, float)
    def update_setpoint_click(self, x, y):  #lấy giá trị x,y thực trên tọa độ world (sàn nhà), chưa có yaw setpoint
        self.setpoint_x = x
        self.setpoint_y = y
        self.signal_variable = "edt_thetad"
        self.request_gui_data.emit(self.signal_variable)


        # print(f"[Serial] robot đến setpint: x = {x:.1f}, y =  {y:.1f}, theta = {self.thetad}")

    # def start_sending_trajectory(self):
    #     self.trajectory_ref_for_plot.emit(self.path)
    #     self.running = True

    def start_sending_trajectory(self):
        """
        Hàm này được gọi bởi nút bấm trên GUI.
        Nó thực hiện các công việc chuẩn bị một lần.
        """
        print("[SerialThread] Nhận lệnh bắt đầu gửi quỹ đạo.")
        # # 1. Tạo quỹ đạo
        # CONTROL_FREQUENCY = 20
        # TIME_PER_LAP = 16.5
        # self.path = generate_circular_path(80.0, 80.0, 50, int(CONTROL_FREQUENCY * TIME_PER_LAP), 1)

        # 2. Gửi toàn bộ quỹ đạo đi để vẽ đường tham chiếu
        self.trajectory_ref_for_plot.emit(self.path)

        # 3. "Mở khóa" cho vòng lặp trong run() để bắt đầu làm việc
        self.is_sending_data = True

        

    def run(self):    
        #Tạo quỹ đạo
        CONTROL_FREQUENCY = 20
        dt = 1.0 / CONTROL_FREQUENCY
        TIME_PER_LAP = 16.5
        self.path = generate_circular_path(80.0, 80.0, 80, int(CONTROL_FREQUENCY * TIME_PER_LAP), 1)
        yaw_target = 1.57
        waypoint_index = 0
        current_pos = None
        # self.trajectory_ref_for_plot.emit(self.path)
        self.running = True


        while self.running:
            if self.is_sending_data and waypoint_index < len(self.path):
                loop_start = time.time()





                current_waypoint = self.path[waypoint_index]
                trajectory_x = current_waypoint.x
                trajectory_y = current_waypoint.y
                trajectory_theta =current_waypoint.theta
                waypoint_index +=1
                # print("curent_pose: ", trajectory_x)


                self.new_pose_trajectory_for_plot.emit(trajectory_x, trajectory_y, trajectory_theta) 


                time.sleep(0.05)
            else:
                time.sleep(1)
            

            
        # robot_serial.close()
        self.finished.emit()

        

# ==============================================================================
# VÒNG LẶP ĐIỀU KHIỂN CHÍNH - PHIÊN BẢN TÍCH HỢP
# ==============================================================================
def main1():
    # --- CÀI ĐẶT ---
    SERIAL_PORT = "COM10"
    BAUD_RATE = 115200
    CONTROL_FREQUENCY = 20
    CIRCLE_CENTER = (0.0, 0.0)
    CIRCLE_RADIUS = 0.9
    TIME_PER_LAP = 12.0
    NUMBER_OF_LAPS = 1
    ODOMETRY_TIMEOUT = 0.5
    PLOT_UPDATE_FREQUENCY = 10
    plot_update_counter = 0

    # Khai báo biến trước để dùng được trong các khối sau
    robot_serial = None
    plotter = None

    # Khối try...except đầu tiên chỉ để kết nối Serial
    try:
        robot_serial = RobotSerial(SERIAL_PORT, BAUD_RATE)
    except serial.SerialException as e:
        print(f"Lỗi khi mở cổng Serial: {e}")
        return

    # 1. TẠO QUỸ ĐẠO
    num_points_per_lap = int(TIME_PER_LAP * CONTROL_FREQUENCY)
    path = generate_circular_path(
        center_x=CIRCLE_CENTER[0],
        center_y=CIRCLE_CENTER[1],
        radius=CIRCLE_RADIUS,
        num_points_per_lap=num_points_per_lap,
        laps=NUMBER_OF_LAPS
    )

    num_waypoints = len(path)    
    
    # KHỞI TẠO PLOTTER SAU KHI CÓ QUỸ ĐẠO
    # plotter = LivePlotter(path)

    # BÂY GIỜ MỚI KHỞI TẠO POSITION_PROVIDER KHI ĐÃ CÓ ĐỦ THÔNG TIN
    position_provider = UartPositionSource(robot_serial, plotter)

    # Khối try...finally thứ hai cho vòng lặp chính và dọn dẹp
    try:
        waypoint_index = 0
        current_pos = None 
        last_packet_time = time.time()

        print(f"Bắt đầu bám quỹ đạo tròn ({num_waypoints} điểm). Nhấn Ctrl+C để dừng.")
        print("Lưu ý: Hệ thống sẽ tự động cập nhật vị trí khi nhận được dữ liệu từ camera.")

        while current_pos is None:
            current_pos = position_provider.get_position()            
            print("Đang chờ vị trí ban đầu của robot...", end='\r')
            time.sleep(0.1)
        
        start_time = time.time()

        # Vòng lặp chính
        while True:
            loop_start_time = time.time()
            dt = 1.0 / CONTROL_FREQUENCY

            # Lấy vị trí (đã tích hợp camera data thông qua ABSOLUTE_MEASUREMENT)
            new_pos_packet = position_provider.get_position()            
            if new_pos_packet:
                current_pos = new_pos_packet
                last_packet_time = time.time()
            
            # Kiểm tra an toàn
            if time.time() - last_packet_time > ODOMETRY_TIMEOUT:
                print(f"\nLỖI: Mất kết nối Odometry (không nhận được dữ liệu > {ODOMETRY_TIMEOUT}s). Dừng robot.")
                break 

            if current_pos:
                # Logic điều khiển bám quỹ đạo
                current_target_index = min(waypoint_index, num_waypoints - 1)                
                position_target_from_path = path[current_target_index]
                yaw_target = position_target_from_path.theta
                omega_desired = (2 * PI ) / TIME_PER_LAP
                elapsed_time = time.time() - start_time
                error_x_global = position_target_from_path.x - current_pos.x
                error_y_global = position_target_from_path.y - current_pos.y
                error_theta = normalize_angle(yaw_target - current_pos.theta)
                
                if waypoint_index > 0:
                    prev_target_index = min(waypoint_index - 1, num_waypoints - 1)
                    prev_target = path[prev_target_index]
                    vx_d = (position_target_from_path.x - prev_target.x) / dt
                    vy_d = (position_target_from_path.y - prev_target.y) / dt
                    velocity_target = Velocity(vx=vx_d, vy=vy_d)
                else:
                    velocity_target = Velocity(vx=0, vy=0)
                
                command_velocity = smc_advanced_controller(
                    current=current_pos,
                    position_target=position_target_from_path,
                    velocity_target=velocity_target,
                    yaw_target=yaw_target,
                    omega_d=omega_desired
                )

                robot_serial.send_velocity_command(command_velocity.vx, command_velocity.vy, command_velocity.omega)
                
                plotter.add_data(current_pos, error_x_global, error_y_global, error_theta, elapsed_time)
                plot_update_counter += 1
                if plot_update_counter >= (CONTROL_FREQUENCY / PLOT_UPDATE_FREQUENCY):
                    plotter.update_plot(current_pos, position_target_from_path) 
                    plot_update_counter = 0

                print(f"Target Pt {waypoint_index+1}/{num_waypoints} | Cur{str(current_pos)} | Cmd(w:{command_velocity.omega:.2f})", end='\r')
                
                if waypoint_index >= num_waypoints:
                    # Chờ robot đến gần điểm cuối trước khi kết thúc
                    final_destination = path[-1]
                    dist_to_final = math.sqrt((final_destination.x - current_pos.x)**2 + (final_destination.y - current_pos.y)**2)
                    if dist_to_final <= DISTANCE_THRESHOLD:
                         break
            else:
                robot_serial.send_velocity_command(0.0, 0.0, 0.0)
                print("Đang chờ dữ liệu odometry đầu tiên từ robot...", end='\r')

            waypoint_index += 1

            delay = (1.0 / CONTROL_FREQUENCY) - (time.time() - loop_start_time)
            if delay > 0:
                time.sleep(delay)

        if waypoint_index >= len(path):
            print(f"\nHoàn thành quỹ đạo.")
        
    except KeyboardInterrupt:
        print("\nĐã nhận tín hiệu dừng từ người dùng.")
    except Exception as e:
        print(f"\nMột lỗi không mong muốn đã xảy ra: {e}")
    finally:
        print("\nChương trình kết thúc. Gửi lệnh dừng cuối cùng...")
        if 'robot_serial' in locals() and robot_serial.ser.is_open:
            for _ in range(5):
                robot_serial.send_velocity_command(0.0, 0.0, 0.0)
                time.sleep(0.02)
            time.sleep(0.2) 
            robot_serial.close()

        if 'plotter' in locals():
            print("Đóng cửa sổ đồ thị để thoát hẳn.")
            #plt.ioff()
            #plt.show()

def main2():
    # --- CÀI ĐẶT ---
    SERIAL_PORT = "COM10"
    BAUD_RATE = 115200

    try:
        robot_serial = RobotSerial(SERIAL_PORT, BAUD_RATE)
        position_provider = UartPositionSource(robot_serial)
        
        # Điểm đích
        goal_position = Position(x=0, y=0, theta=0) 
        
        # Khởi tạo plotter
        plotter = GoToGoalPlotter(goal_position)
        
        # Gọi hàm thực thi
        go_to_goal(robot_serial, position_provider, goal_position, plotter)
        
    except KeyboardInterrupt:
        print("\nĐã nhận tín hiệu dừng từ người dùng.")
    except Exception as e:
        print(f"\nMột lỗi không mong muốn đã xảy ra: {e}")
    finally:
        print("\nChương trình kết thúc.")
        if 'robot_serial' in locals() and robot_serial.ser.is_open:
            # Gửi lệnh dừng nhiều lần
            for _ in range(5):
                robot_serial.send_velocity_command(0.0, 0.0, 0.0)
                time.sleep(0.02)
            robot_serial.close()

        # Giữ cửa sổ đồ thị mở
        print("Đóng cửa sổ đồ thị để thoát hẳn.")
        #if 'plotter' in locals():
            #plt.ioff()
            #plt.show()


if __name__ == "__main__":
    print("=== HỆ THỐNG ĐIỀU KHIỂN ROBOT TÍCH HỢP CAMERA ===")
    print("1. Chạy bám quỹ đạo tròn (main1)")
    print("2. Chạy đến điểm đích (main2)")
    print("3. Chạy với SerialQThread (tích hợp GUI)")
    
    choice = input("Chọn chế độ (1/2/3): ").strip()
    
    if choice == "1":
        main1()
    elif choice == "2":
        main2()
    elif choice == "3":
        print("SerialQThread mode - cần khởi tạo từ GUI application")
        print("Sử dụng SerialQThread class để tích hợp vào PyQt5 application")
    else:
        print("Lựa chọn không hợp lệ!")



        