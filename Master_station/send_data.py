import serial
import time
import math
import struct # Thư viện để làm việc với dữ liệu nhị phân
from typing import Optional, List
import numpy as np
import matplotlib.pyplot as plt

# ==============================================================================
# CÁC HẰNG SỐ VÀ THAM SỐ 
# ==============================================================================
PI = math.pi
DISTANCE_THRESHOLD = 0.01
ANGLE_THRESHOLD = 0.025
MAX_LINEAR_VEL = 0.2
MAX_ANGULAR_VEL = 0.5
K_X = 0.7 #0.43
K_Y = 0.85
K_THETA = 0.41 #0.435
PHI_POS = 0.05
PHI_THETA = 0.05

# ==============================================================================

class Position:
    def __init__(self, x: float = 0.0, y: float = 0.0, theta: float = 0.0):
        self.x = x
        self.y = y
        self.theta = theta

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
# BỘ ĐIỀU KHIỂN SMC 
# ==============================================================================
# def smc_controller(current: Position, target: Position) -> Velocity:
#     # Logic giống hệt như phiên bản mô phỏng trước, đã được xác minh
#     e_x_global = target.x - current.x
#     e_y_global = target.y - current.y
#     dist_error = math.sqrt(e_x_global**2 + e_y_global**2)

#     path_angle_to_target = 0.0 #math.atan2(e_y_global, e_x_global)
#     angle_error = normalize_angle(path_angle_to_target - current.theta)
#     omega_cmd: float
#     if abs(angle_error) < ANGLE_THRESHOLD:
#         omega_cmd = 0.0
#     else:
#         omega_cmd = K_THETA * saturation(angle_error, PHI_THETA)        

#     vx_cmd: float
#     vy_cmd: float
#     if dist_error >= DISTANCE_THRESHOLD:
#         cos_theta = math.cos(current.theta)
#         sin_theta = math.sin(current.theta)
#         eRx = cos_theta * e_x_global + sin_theta * e_y_global
#         eRy = -sin_theta * e_x_global + cos_theta * e_y_global
        
#         vx_cmd = K_X * saturation(eRx, PHI_POS)
#         vy_cmd = K_Y * saturation(eRy, PHI_POS)
#     else:
#         vx_cmd, vy_cmd = 0.0, 0.0
#         if abs(angle_error) < ANGLE_THRESHOLD:
#             omega_cmd = 0.0
#         else:
#             omega_cmd = K_THETA * saturation(angle_error, PHI_THETA)
    
#     return Velocity(vx=vx_cmd, vy=vy_cmd, omega=omega_cmd)

# ==============================================================================
# BỘ ĐIỀU KHIỂN SMC (PHIÊN BẢN CÓ ĐIỀU KHIỂN YAW ĐỘC LẬP)
# ==============================================================================
def smc_controller(current: Position, 
                                     position_target: Position, 
                                     yaw_target: float) -> Velocity:
    # --- PHẦN 1: ĐIỀU KHIỂN VỊ TRÍ (Position Control) ---
    # Phần này giữ nguyên, nó chỉ quan tâm đến việc đưa robot từ (current.x, current.y)
    # đến (position_target.x, position_target.y).
    e_x_global = position_target.x - current.x
    e_y_global = position_target.y - current.y
    dist_error = math.sqrt(e_x_global**2 + e_y_global**2)

    vx_cmd: float
    vy_cmd: float
    if dist_error >= DISTANCE_THRESHOLD:
        cos_theta = math.cos(current.theta)
        sin_theta = math.sin(current.theta)
        eRx = cos_theta * e_x_global + sin_theta * e_y_global
        eRy = -sin_theta * e_x_global + cos_theta * e_y_global
        
        vx_cmd = K_X * saturation(eRx, PHI_POS)
        vy_cmd = K_Y * saturation(eRy, PHI_POS)
    else:
        vx_cmd, vy_cmd = 0.0, 0.0

    # --- PHẦN 2: ĐIỀU KHIỂN HƯỚNG (Yaw/Orientation Control) ---
    # Phần này chỉ quan tâm đến việc đưa góc current.theta về yaw_target.
    # Nó hoàn toàn độc lập với việc điều khiển vị trí ở trên.
    
    # Tính sai số góc so với mục tiêu YAW mong muốn
    angle_error = normalize_angle(yaw_target - current.theta)
    
    omega_cmd: float
    # Nếu sai số góc đủ nhỏ, không cần xoay nữa
    if abs(angle_error) < ANGLE_THRESHOLD:
        omega_cmd = 0.0
    else:
        # Tạo lệnh omega để triệt tiêu sai số góc
        omega_cmd = K_THETA * saturation(angle_error, PHI_THETA)
    
    # Nếu robot đã đến đích, thì chỉ cần điều khiển góc nữa thôi
    if dist_error < DISTANCE_THRESHOLD:
        vx_cmd, vy_cmd = 0.0, 0.0
    
    return Velocity(vx=vx_cmd, vy=vy_cmd, omega=omega_cmd)

# ==============================================================================
# BỘ ĐIỀU KHIỂN TRƯỢT NÂNG CAO (Feedforward + Decoupling)
# ==============================================================================
def smc_advanced_controller(current: Position,
                            position_target: Position,
                            velocity_target: Velocity, # Vận tốc mong muốn (xd_dot, yd_dot)
                            yaw_target: float) -> Velocity:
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
    omega_cmd = K_THETA * saturation(angle_error, PHI_THETA)
    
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

    current_linear_speed = math.sqrt(vx_cmd**2 + vy_cmd**2)   
    speed_ratio = current_linear_speed / MAX_LINEAR_VEL
    damping_factor = max(0.0, 1.0 - speed_ratio**2) # Dùng max(0,...) để đảm bảo không âm
    
    # Bước E: Áp dụng giảm chấn để có omega_cmd cuối cùng
    omega_cmd_damped = omega_cmd * damping_factor
    return Velocity(vx=vx_cmd, vy=vy_cmd, omega=omega_cmd)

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

    # def read_odometry_packet(self) -> Optional[Position]:
    #     """
    #     Đọc và giải mã gói tin odometry từ STM32.
    #     Sử dụng protocol mới: 0xFA 0xFB (Header) + x,y,theta (floats) + 0xFA (Footer)
    #     """
    #     # Chờ cho đến khi có đủ 15 bytes trong buffer
    #     if self.ser.in_waiting >= 15:
    #         # Tìm header 0xFA 0xFB
    #         if self.ser.read(1) == b'\xFA' and self.ser.read(1) == b'\xFB':
    #             # Đọc payload (12 bytes) và footer (1 byte)
    #             payload = self.ser.read(12)
    #             footer = self.ser.read(1)
                
    #             if footer == b'\xFA' and len(payload) == 12:
    #                 # Giải nén 12 bytes thành 3 giá trị float
    #                 x, y, theta = struct.unpack('<fff', payload)
    #                 return Position(x, y, theta)
    #     return None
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
    
    def close(self):
        # Gửi lệnh dừng trước khi đóng
        print("Gửi lệnh dừng tới robot...")
        self.send_velocity_command(0.0, 0.0, 0.0)
        time.sleep(0.1)
        self.ser.close()
        print("Đã đóng cổng serial.")

# ==============================================================================
# TẠO QUỸ ĐẠO TRÒN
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
        # theta = normalize_angle(angle + math.pi / 2)
        
        waypoints.append(Position(x, y, 0.0))
    start_point = waypoints[0]
    waypoints.append(Position(start_point.x, start_point.y, 0.0))
   
    return waypoints

# ==============================================================================
# LỚP TRỰC QUAN HÓA DỮ LIỆU THỜI GIAN THỰC
# ==============================================================================
class LivePlotter:
    def __init__(self, path_waypoints: List[Position]):
        # --- Dữ liệu để vẽ ---
        # Lấy tọa độ (x, y) của toàn bộ quỹ đạo mong muốn
        self.path_x = [p.x for p in path_waypoints]
        self.path_y = [p.y for p in path_waypoints]
        
        # Lịch sử các điểm mục tiêu đã được gửi đi
        self.targets_history_x = []
        self.targets_history_y = []
        
        # Lịch sử vị trí thực tế của robot
        self.robot_history_x = []
        self.robot_history_y = []

        # --- Cài đặt đồ thị ---
        plt.ion()  # Bật chế độ tương tác (Interactive On)
        self.fig, self.ax = plt.subplots(figsize=(8, 8))
        
        # Vẽ quỹ đạo tham chiếu một lần duy nhất
        self.ax.plot(self.path_x, self.path_y, 'g--', label='Reference Path')
        
        # Tạo các đối tượng line để cập nhật sau này
        self.line_targets, = self.ax.plot([], [], 'bo', markersize=4, label='Sent Targets')
        self.line_robot, = self.ax.plot([], [], 'r-', linewidth=2, label='Robot Trajectory')
        
        # Thêm các đối tượng để hiển thị robot
        self.robot_body, = self.ax.plot([], [], 'ro', markersize=10) # Thân robot
        self.robot_direction, = self.ax.plot([], [], 'r-', linewidth=2) # Hướng robot

        # --- Thiết lập giao diện đồ thị ---
        self.ax.set_xlabel("X (m)")
        self.ax.set_ylabel("Y (m)")
        self.ax.set_title("Robot Trajectory Tracking")
        self.ax.legend()
        self.ax.grid(True)
        self.ax.set_aspect('equal', adjustable='box') # Giữ tỉ lệ x, y bằng nhau
        plt.show()

    def add_data(self, target: Position, robot_pos: Position):
        """Thêm dữ liệu mới vào lịch sử để vẽ."""
        self.targets_history_x.append(target.x)
        self.targets_history_y.append(target.y)
        
        self.robot_history_x.append(robot_pos.x)
        self.robot_history_y.append(robot_pos.y)

    def update_plot(self, robot_pos: Position):
        """Cập nhật lại đồ thị với dữ liệu mới."""
        # Cập nhật đường đi của các điểm target
        self.line_targets.set_data(self.targets_history_x, self.targets_history_y)
        
        # Cập nhật đường đi của robot
        self.line_robot.set_data(self.robot_history_x, self.robot_history_y)
        
        # Cập nhật hình ảnh của robot
        # Thân robot
        self.robot_body.set_data([robot_pos.x], [robot_pos.y])
        # Đường chỉ hướng
        direction_len = 0.1 # Chiều dài mũi tên chỉ hướng
        dir_x = robot_pos.x + direction_len * math.cos(robot_pos.theta)
        dir_y = robot_pos.y + direction_len * math.sin(robot_pos.theta)
        self.robot_direction.set_data([robot_pos.x, dir_x], [robot_pos.y, dir_y])

        # Tự động điều chỉnh lại giới hạn của đồ thị
        self.ax.relim()
        self.ax.autoscale_view()
        
        # Yêu cầu Matplotlib vẽ lại cửa sổ
        self.fig.canvas.flush_events()
        self.fig.canvas.draw_idle()

# ==============================================================================
# VÒNG LẶP ĐIỀU KHIỂN CHÍNH
# ==============================================================================
def main():
    # --- CÀI ĐẶT ---
    SERIAL_PORT = "COM10" # <-- THAY ĐỔI CỔNG COM CỦA BẠN
    BAUD_RATE = 115200
    
    # --- THAM SỐ QUỸ ĐẠO ---#
    CONTROL_FREQUENCY = 20 # 20Hz   
    CIRCLE_CENTER = (0.0, 0.0)
    CIRCLE_RADIUS = 0.5        # Bán kính 40cm
    TIME_PER_LAP = 16.5      # Giây, thời gian để robot chạy hết 1 vòng
    NUMBER_OF_LAPS = 1
    DESIRED_YAW_ANGLE = 1.57     
    ODOMETRY_TIMEOUT = 0.5 # Dừng robot nếu không nhận được odometry trong 0.5s

# #   --- MỤC TIÊU ---
#     robot_target = Position(x=2.0, y=-1.0, theta=0) 

#     try:
#         robot_serial = RobotSerial(SERIAL_PORT, BAUD_RATE)
#     except serial.SerialException as e:
#         print(f"Lỗi: {e}")
#         return

#     try:
#         print("Bắt đầu vòng lặp điều khiển. Nhấn Ctrl+C để dừng.")
#         while True:
#             # 1. Đọc dữ liệu odometry từ robot
#             current_pos = robot_serial.read_odometry_packet()

#             # 2. Nếu có dữ liệu mới, tính toán và gửi lệnh
#             if current_pos:
#                 # 2.1 Chạy bộ điều khiển SMC
#                 command_velocity = smc_controller(current_pos, robot_target)
                
#                 # 2.2 Gửi lệnh điều khiển xuống STM32
#                 robot_serial.send_velocity_command(
#                     command_velocity.vx,
#                     command_velocity.vy,
#                     command_velocity.omega
#                 )
                
#                 # In ra để theo dõi
#                 print(f"Target({robot_target.x:.2f}, {robot_target.y:.2f}) | "
#                       f"Current({current_pos.x:.2f}, {current_pos.y:.2f}, {current_pos.theta:.2f}) | "
#                       f"Cmd({command_velocity.vx:.2f}, {command_velocity.vy:.2f}, {command_velocity.omega:.2f})", end='\r')

#             # Chờ một chút để không làm quá tải CPU
#             time.sleep(0.005)
    try:
        robot_serial = RobotSerial(SERIAL_PORT, BAUD_RATE)
    except serial.SerialException as e:
        print(f"Lỗi khi mở cổng Serial: {e}")
        return

    # 1. TẠO QUỸ ĐẠO DỰA TRÊN THỜI GIAN VÀ TẦN SỐ
    num_points_per_lap = int(TIME_PER_LAP * CONTROL_FREQUENCY)
    path = generate_circular_path(
        center_x=CIRCLE_CENTER[0],
        center_y=CIRCLE_CENTER[1],
        radius=CIRCLE_RADIUS,
        num_points_per_lap=num_points_per_lap,
        laps=NUMBER_OF_LAPS # Truyền số vòng vào
    )

    num_waypoints = len(path)    
    # *** KHỞI TẠO PLOTTER SAU KHI CÓ QUỸ ĐẠO ***
    plotter = LivePlotter(path)

    waypoint_index = 0
    current_pos = None # Ban đầu chưa biết vị trí robot
    last_packet_time = time.time() # Theo dõi thời gian nhận packet cuối cùng

    try:
        print(f"Bắt đầu bám quỹ đạo tròn ({num_waypoints} điểm). Nhấn Ctrl+C để dừng.")

        while current_pos is None:
            current_pos = robot_serial.read_odometry_packet()
            print("Đang chờ vị trí ban đầu của robot...", end='\r')
            time.sleep(0.1)

        while waypoint_index < len(path):
            loop_start_time = time.time()
            dt = 1.0 / CONTROL_FREQUENCY

            # KIỂM TRA AN TOÀN: Mất kết nối odometry
            if time.time() - last_packet_time > ODOMETRY_TIMEOUT:
                print(f"\nLỖI: Mất kết nối Odometry (không nhận được dữ liệu > {ODOMETRY_TIMEOUT}s). Dừng robot.")
                break # Thoát khỏi vòng lặp điều khiển

            # ĐỌC PACKET MỚI NHẤT (nhờ hàm read đã được cải tiến)
            new_pos_packet = robot_serial.read_odometry_packet()
            if new_pos_packet:
                current_pos = new_pos_packet
                last_packet_time = time.time() # Reset đồng hồ đếm ngược an toàn

            # TÍNH TOÁN VÀ GỬI LỆNH
            if current_pos:
                # Lấy mục tiêu VỊ TRÍ từ quỹ đạo
                position_target_from_path = path[waypoint_index]
                
                # # *** GỌI HÀM ĐIỀU KHIỂN MỚI ***
                # command_velocity = smc_controller(
                #     current=current_pos,
                #     position_target=position_target_from_path,
                #     yaw_target=DESIRED_YAW_ANGLE  # Truyền góc yaw mong muốn vào
                # )
                
                # b. TÍNH TOÁN mục tiêu VẬN TỐC (feedforward term)
                if waypoint_index > 0:
                    # Lấy điểm trước đó để tính vận tốc bằng sai phân: v = (pos_new - pos_old) / dt
                    prev_target = path[waypoint_index - 1]
                    vx_d = (position_target_from_path.x - prev_target.x) / dt
                    vy_d = (position_target_from_path.y - prev_target.y) / dt
                    velocity_target = Velocity(vx=vx_d, vy=vy_d)
                else:
                    # Tại điểm đầu tiên, không có vận tốc đặt
                    velocity_target = Velocity(vx=0, vy=0)
                
                # c. Lấy mục tiêu HƯỚNG
                yaw_target = DESIRED_YAW_ANGLE

                # d. GỌI HÀM ĐIỀU KHIỂN NÂNG CAO với đủ 4 tham số
                command_velocity = smc_advanced_controller(
                    current=current_pos,
                    position_target=position_target_from_path,
                    velocity_target=velocity_target,
                    yaw_target=yaw_target
                )

                robot_serial.send_velocity_command(
                    command_velocity.vx,
                    command_velocity.vy,
                    command_velocity.omega
                )
                
                # *** THÊM DỮ LIỆU VÀ CẬP NHẬT ĐỒ THỊ ***
                plotter.add_data(position_target_from_path, current_pos)
                plotter.update_plot(current_pos)                
                # In ra để theo dõi cả sai số góc

                current_yaw_error = normalize_angle(DESIRED_YAW_ANGLE - current_pos.theta)
                print(f"Target Pt {waypoint_index+1}/{num_waypoints} | "
                      f"Pos({position_target_from_path.x:.2f},{position_target_from_path.y:.2f}) | "
                      f"Cur({current_pos.x:.2f},{current_pos.y:.2f}) | "
                      f"YawErr({current_yaw_error:.2f}) | " # In thêm sai số góc
                      f"Cmd(w:{command_velocity.omega:.2f})", end='\r')
            else:
                # Gửi lệnh đứng yên nếu chưa nhận được odometry
                robot_serial.send_velocity_command(0.0, 0.0, 0.0)
                print("Đang chờ dữ liệu odometry đầu tiên từ robot...", end='\r')

            # TIẾN TRÌNH QUỸ ĐẠO: Luôn chuyển sang điểm tiếp theo theo thời gian
            waypoint_index += 1

            # DUY TRÌ TẦN SỐ VÒNG LẶP
            elapsed_time = time.time() - loop_start_time
            delay = (1.0 / CONTROL_FREQUENCY) - elapsed_time
            if delay > 0:
                time.sleep(delay)

        # Thông báo khi kết thúc
        if waypoint_index >= len(path):
            print(f"\nHoàn thành quỹ đạo.")
        
    except KeyboardInterrupt:
        print("\nĐã nhận tín hiệu dừng từ người dùng.")
    except Exception as e:
        print(f"\nMột lỗi không mong muốn đã xảy ra: {e}")
    finally:
        print("\nChương trình kết thúc. Gửi lệnh dừng cuối cùng...")
        if 'robot_serial' in locals() and robot_serial.ser.is_open:
            # Gửi lệnh dừng nhiều lần để đảm bảo STM32 nhận được
            for _ in range(5):
                robot_serial.send_velocity_command(0.0, 0.0, 0.0)
                time.sleep(0.02) # Chờ 20ms giữa mỗi lần gửi

            # Chờ thêm một chút để STM32 có thời gian xử lý lệnh cuối cùng
            time.sleep(0.2) 
            
            # Bây giờ mới đóng cổng serial
            robot_serial.close()

        # Giữ cửa sổ đồ thị mở sau khi chương trình kết thúc
        print("\nChương trình kết thúc. Đóng cửa sổ đồ thị để thoát hẳn.")
        if 'plotter' in locals():
            plt.ioff()
            plt.show()



if __name__ == "__main__":
    main()