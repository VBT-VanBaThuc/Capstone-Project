import serial
import time
import math
import struct # Thư viện để làm việc với dữ liệu nhị phân
from typing import Optional, List
import numpy as np
# import matplotlib.pyplot as plt
from collections import deque
import serial.tools.list_ports



from PyQt5.QtCore import QThread, pyqtSignal, pyqtSlot, QMutex
# from mecanum.send_data import (
#     RobotSerial, Position, Velocity,
#     smc_advanced_controller, generate_circular_path, normalize_angle
# )


# ==============================================================================
# CÁC HẰNG SỐ VÀ THAM SỐ 
# ==============================================================================
PI = math.pi
DISTANCE_THRESHOLD = 0.01
ANGLE_THRESHOLD = np.radians(1.0)
K_X = 0.6               #0.4 
K_Y = 0.6               #0.4
K_THETA = 1.0           #0.5 
PHI_POS = 0.2
PHI_THETA = 0.1        #0.03
MAX_ANGULAR_VEL = 0.87 

# === THAM SỐ BỘ LỌC BÙ ===
ALPHA_POS = 0.7         # Trọng số cho camera trong fusion vị trí (0.9 = 90% camera, 10% odometry)
ALPHA_ANGLE = 0.8       # Trọng số cho camera trong fusion góc (0.9 = 90% camera, 10% gyro)
MAX_CAMERA_TIMEOUT = 0.5  # Thời gian tối đa không có camera thì chuyển sang pure odometry
ENCODER_TIMEOUT = 0.1   # Timeout để detect mất tín hiệu encoder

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

class ComplementaryFilter:
    """
    Bộ lọc bù kết hợp dữ liệu từ camera (vị trí tuyệt đối) và encoder/gyro (vận tốc tương đối)
    """
    def __init__(self, alpha_pos=0.7, alpha_angle=0.8):
        self.alpha_pos = alpha_pos      # Trọng số cho camera trong fusion vị trí
        self.alpha_angle = alpha_angle  # Trọng số cho camera trong fusion góc
        
        # Trạng thái ước lượng hiện tại
        self.estimated_pos = Position(0.0, 0.0, 0.0)
        self.last_update_time = time.time()
        
        # Dữ liệu odometry
        self.last_encoder_time = 0
        self.encoder_vx = 0.0
        self.encoder_vy = 0.0
        self.gyro_omega = 0.0
        
        # Lịch sử để làm mượt
        self.velocity_buffer = deque(maxlen=5)
        
    def update_encoder_data(self, vx, vy, omega_z):
        """Cập nhật dữ liệu từ encoder và gyro"""
        self.encoder_vx = vx
        self.encoder_vy = vy  
        self.gyro_omega = omega_z
        self.last_encoder_time = time.time()
        
        # Thêm vào buffer để làm mượt
        self.velocity_buffer.append((vx, vy, omega_z))
    
    def get_smoothed_velocity(self):
        """Lấy vận tốc đã được làm mượt từ buffer"""
        if not self.velocity_buffer:
            return 0.0, 0.0, 0.0
            
        # Tính trung bình trượt
        vx_sum = sum(v[0] for v in self.velocity_buffer)
        vy_sum = sum(v[1] for v in self.velocity_buffer)
        omega_sum = sum(v[2] for v in self.velocity_buffer)
        n = len(self.velocity_buffer)
        
        return vx_sum/n, vy_sum/n, omega_sum/n
    
    def predict_step(self, dt):
        """Bước dự đoán sử dụng odometry (encoder + gyro)"""
        if time.time() - self.last_encoder_time > ENCODER_TIMEOUT:
            # Không có dữ liệu encoder mới, giả sử robot đứng yên
            return
            
        # Lấy vận tốc đã làm mượt
        vx_smooth, vy_smooth, omega_smooth = self.get_smoothed_velocity()
        
        # Chuyển đổi vận tốc từ hệ robot sang hệ toàn cục
        cos_theta = math.cos(self.estimated_pos.theta)
        sin_theta = math.sin(self.estimated_pos.theta)
        
        # Vận tốc trong hệ toàn cục
        vx_global = vx_smooth * cos_theta - vy_smooth * sin_theta
        vy_global = vx_smooth * sin_theta + vy_smooth * cos_theta
        
        # Cập nhật vị trí dự đoán
        self.estimated_pos.x += vx_global * dt
        self.estimated_pos.y += vy_global * dt
        self.estimated_pos.theta += omega_smooth * dt
        self.estimated_pos.theta = normalize_angle(self.estimated_pos.theta)
    
    def update_with_camera(self, camera_pos):
        """Bước cập nhật khi có dữ liệu từ camera"""
        current_time = time.time()
        dt = current_time - self.last_update_time
        
        # Bước dự đoán trước
        self.predict_step(dt)
        
        # Fusion với dữ liệu camera
        self.estimated_pos.x = self.alpha_pos * camera_pos.x + (1 - self.alpha_pos) * self.estimated_pos.x
        self.estimated_pos.y = self.alpha_pos * camera_pos.y + (1 - self.alpha_pos) * self.estimated_pos.y
        self.estimated_pos.theta = self.alpha_angle * camera_pos.theta + (1 - self.alpha_angle) * self.estimated_pos.theta
        self.estimated_pos.theta = normalize_angle(self.estimated_pos.theta)
        
        self.last_update_time = current_time
    
    def update_without_camera(self):
        """Cập nhật khi không có camera (chỉ dùng odometry)"""
        current_time = time.time()
        dt = current_time - self.last_update_time
        
        # Chỉ dùng dự đoán từ odometry
        self.predict_step(dt)
        self.last_update_time = current_time
    
    def get_estimated_position(self):
        """Trả về vị trí ước lượng hiện tại"""
        return Position(self.estimated_pos.x, self.estimated_pos.y, self.estimated_pos.theta)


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

# (Feedforward)
def smc_advanced_controller2(current: Position,
                            position_target: Position,
                            velocity_target: Velocity, # Vận tốc mong muốn (xd_dot, yd_dot)
                            yaw_target: float,
                            omega_d: float = 0.0) -> Velocity:
    """
    Luật điều khiển:
    vx = kx*sat(eRx) + ẋd*cos(θ) + ẏd*sin(θ)
    vy = ky*sat(eRy) - ẋd*sin(θ) + ẏd*cos(θ)
    ωz = kθ*sat(eθ)
    """

    K_X2 = 0.69               #0.4 
    K_Y2 = 0.69               #0.4
    K_THETA2 = 0.39           #0.5 
    PHI_POS2 = 0.4
    PHI_THETA2 = 0.2        #0.03
    MAX_ANGULAR_VEL2 = 0.5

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
    omega_feedback = K_THETA2 * saturation(angle_error, PHI_THETA2)
    omega_cmd = omega_d + omega_feedback    
    # 2.2. Thành phần cấp tiến (Feedforward)
    # Chiếu vận tốc mong muốn (velocity_target) từ hệ toàn cục sang hệ robot
    vx_feedforward = velocity_target.vx * cos_theta + velocity_target.vy * sin_theta
    vy_feedforward = -velocity_target.vx * sin_theta + velocity_target.vy * cos_theta
    
    # 2.3. Thành phần phản hồi (Feedback)
    # Đây là thành phần: kx*sat(eRx) và ky*sat(eRy)
    vx_feedback = K_X2 * saturation(eRx, PHI_POS2)
    vy_feedback = K_Y2 * saturation(eRy, PHI_POS2)
    
    # 2.4. Thành phần bù phi tuyến (Decoupling)
    # Đây là thành phần: +ωz*eRy và -ωz*eRx
    #vx_decoupling =  omega_cmd * eRy
    #vy_decoupling = -omega_cmd * eRx
    
    # 2.5. Tổng hợp lại để có lệnh cuối cùng
    vx_cmd = vx_feedback + vx_feedforward
    vy_cmd = vy_feedback + vy_feedforward
    final_omega = clamp(omega_cmd, -MAX_ANGULAR_VEL2, MAX_ANGULAR_VEL2)

    return Velocity(vx=vx_cmd, vy=vy_cmd, omega=final_omega)

# ==============================================================================
# LỚP GIAO TIẾP SERIAL 
# ==============================================================================
class RobotSerial:
    def __init__(self, port, baudrate, timeout=0.1):
        self.ser = serial.Serial(port, baudrate, timeout=timeout)
        # print(f"Đã kết nối tới {port}")
        # pass
    def is_open(self):
        return self.ser.is_open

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
                vx, vy, omega_z = struct.unpack('<fff', last_valid_payload)
                return (vx, vy, omega_z)
            except struct.error:
                print("Warning: Failed to unpack velocity data")
                return None
                
        return None
    
    def close(self):
        if self.is_open():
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
        tangent_angle = normalize_angle(angle + math.pi / 2)
        
        waypoints.append(Position(x, y, tangent_angle))
    return waypoints


class SerialQThread(QThread):
    log = pyqtSignal(str)  # Dùng để gửi log ra ngoài (có thể dùng để hiển thị hoặc debug)
    finished = pyqtSignal()
    request_gui_data = pyqtSignal(str)

    new_pose_trajectory_for_plot = pyqtSignal(float, float, float, bool)
    trajectory_ref_for_plot = pyqtSignal(list)

    trajectory_finished = pyqtSignal()

    signal_list_COM_serial = pyqtSignal(list)
    signal_connect_com_success = pyqtSignal(bool)
    signal_send_current_pose_mecanum_to_workflow = pyqtSignal(list)

    
    def __init__(self, port = "COM10", baudrate=115200, parent=None):
        super().__init__(parent)
        self.port = port
        self.baudrate = baudrate

        # === HẰNG SỐ ĐIỀU KHIỂN QUỸ ĐẠO ===
        self.CONTROL_FREQUENCY = 20
        self.TIME_PER_LAP = 16.5
        self.POSE_TIMEOUT = 1.0

        # === QUẢN LÝ TRẠNG THÁI ===
        self.running = False
        self.connect_port_open = False
        self.flag_temp = False
        self.state = "IDLE"  # Các trạng thái: "IDLE", "TRACKING", "GOTO_GOAL"        
        self.robot_serial = None
        self.path = []
        
        # === QUẢN LÝ POSE AN TOÀN ===
        self.pose_mutex = QMutex()      # Mutex để bảo vệ `current_pos`
        self.current_pos = None         # Vị trí hiện tại của robot, nhận từ camera
        self.current_pos = [0,0,0]
        self.last_pose_update_time = 0  # Thời gian lần cuối nhận pose từ camera
        
        # === BIẾN CHO GO-TO-GOAL ===
        self.goal_position = None # Lưu trữ điểm đích cho chế độ GOTO_GOAL
        self.setpoint_x = 0.0
        self.setpoint_y = 0.0
        self.setpoint_theta = 0.0
        
        # === CÁC BIẾN CHO ĐIỀU KHIỂN HƯỚNG 
        self.orientation_mode = "TANGENT"  # Chế độ mặc định: 'TANGENT' hoặc 'FIXED'
        self.fixed_yaw_target = 0.0        # Góc hướng cố định (radian)
        self.waypoint_index = 0
        self.waypoint_index_velocity = 0
        # self.read_name_COM_serial()

        # === BỘ LỌC BÙ ===
        self.complementary_filter = ComplementaryFilter(ALPHA_POS, ALPHA_ANGLE)
        self.use_complementary_filter = True  # Có sử dụng bộ lọc bù hay không
        self.last_encoder_read_time = 0


        # === EKF ===
        self.T_cam_in_world = None



    def read_name_COM_serial(self):
        ports = serial.tools.list_ports.comports()
        # name_port_list = [p.devide for p in serial.tools.list_ports.comports()]
        if not ports:
            print("Không tìm thấy cổng COM nào.")
            return []
            
        com_port_list = []
        print("Các cổng COM tìm thấy:")
        for port in sorted(ports):
            # port.device là tên của cổng, ví dụ: 'COM3'
            # port.description là mô tả về thiết bị, ví dụ: 'USB-SERIAL CH340'
            # print(f"- {port.device}: {port.description}")
            # com_port_list.append(port.device)
            
            port_desc = port.description.lower()
            port_hwid = port.hwid.lower()

            is_usb_serial = 'usb' in port_desc or 'ch340' in port_desc or \
                            'cp210x' in port_desc or 'vcp' in port_desc or 'usb' in port_hwid

            is_bluetooth = 'bluetooth' in port_desc

            if is_usb_serial and not is_bluetooth:
                print(f"- [LỰA CHỌN] {port.device}: {port.description}")
                com_port_list.append(port.device)
            else:
                print(f"- [BỎ QUA] {port.device}: {port.description}")
        
        print("name_port_list: ", com_port_list)
        self.signal_list_COM_serial.emit(com_port_list)

        return com_port_list
    @pyqtSlot(list)
    def connect_port(self, list_cmd_port):
        name_port, cmd = list_cmd_port
        try:
            if cmd == "Mở COM":
                # Mở kết nối mới
                self.robot_serial = RobotSerial(name_port, self.baudrate)
                if self.robot_serial.is_open():
                    self.log.emit(f"[Serial] Đã kết nối tới {name_port}")
                    print(f"[Serial] Đã kết nối tới {name_port}")
                    self.connect_port_open = True
                else:
                    self.log.emit(f"[Serial] Kết nối với {name_port} thất bại")
                    print(f"[Serial] Kết nối với {name_port} thất bại")
                    self.connect_port_open = False
                
            elif cmd == "Đóng COM":
                try:
                    self.robot_serial.close()
                    self.log.emit("[Serial] Đã đóng kết nối cũ")
                    self.connect_port_open = False

                except Exception as e:
                    self.log.emit(f"[Serial Error] Lỗi khi đóng kết nối cũ: {e}")
                    self.connect_port_open = False
        except Exception as e:
            self.log.emit(f"[Serial Error] {e}")
            self.connect_port_open = False


        self.signal_connect_com_success.emit(self.connect_port_open)
        

    
    def update_current_pose(self, pose_tuple): # camera ngoài cố định
        x_cm, y_cm, yaw_deg = pose_tuple
        # if x_cm is not None and y_cm is not None and yaw_deg is not None:
        self.pose_mutex.lock() # Khóa để ghi dữ liệu an toàn
        try:
            # Chuyển đổi sang mét và radian, hệ tọa độ chuẩn
            self.current_pos = Position(x_cm / 100.0, y_cm / 100.0, math.radians(yaw_deg))
            self.last_pose_update_time = time.time()
        finally:
            self.pose_mutex.unlock() # Luôn mở khóa


    # === Mới ===
    #thêm cờ chuyển đổi bộ định vị
    @pyqtSlot(object)
    def update_current_T_aruco_slave_for_EKF(self, data_T_cam_in_world):
        self.T_cam_in_world = data_T_cam_in_world
        print("new_pose: ", data_T_cam_in_world)
        print(time.time())

        #thêm các cờ bật bộ lọc vào đây
        # pass

    @pyqtSlot()   
    def send_current_pose_mecanum_to_workflow(self):
        self.signal_send_current_pose_mecanum_to_workflow.emit(self.current_pos[:2])



    @pyqtSlot(list)
    def receive_path_trajectory_from_workflow(self, path_trajectory_list):
        self.path = path_trajectory_list
        # thêm cờ kích hoạt cho mecanum bám quỹ đạo

# ==================================================================================

    
    @pyqtSlot(float)
    def set_target_yaw(self, yaw_deg):   #hàm nhận góc yaw thay đổi từ GUI, dùng cho quỹ đạo góc cố định và di chuyển setpoint
        """
        Slot AN TOÀN để cập nhật góc đặt.
        Chỉ được gọi khi GUI phát tín hiệu.
        """
        # Chuyển đổi sang radian để bộ điều khiển sử dụng
        self.target_yaw_rad = np.radians(yaw_deg)
        self.fixed_yaw_target = np.radians(yaw_deg)
        self.log.emit(f"[Serial] Góc đặt quỹ đạo tròn đã được cập nhật: {yaw_deg:.2f} độ.")


    @pyqtSlot(list)
    def update_setpoint_click(self, list_px):  #lấy giá trị x,y thực trên tọa độ world (sàn nhà), chưa có yaw setpoint
        # x, y, yaw = list_px
        # self.setpoint_x = x
        # self.setpoint_y = y
        # self.setpoint_theta = np.radians(yaw)
        # # self.signal_variable = "edt_thetad"
        # # self.request_gui_data.emit(self.signal_variable)
        # print(f"[Serial] robot đến setpint: x = {self.setpoint_x:.1f}, y =  {self.setpoint_y:.1f}, theta = {self.setpoint_theta}")
        
        x, y, yaw = list_px
        self.state = "GOTO_GOAL"
        """Slot nhận lệnh đi đến điểm từ CameraQThread."""
        self.setpoint_x = x
        self.setpoint_y = y
        self.setpoint_theta = np.radians(yaw)
        self.goal_position = Position(x / 100.0, y / 100.0, math.radians(yaw))
        # if self.state == "IDLE":
        print(f"Nhận điểm click (cm): x={x:.1f}, y={y:.1f}. Đang chờ góc theta từ GUI...")

        
            

        self.log.emit(f"Nhận điểm click (cm): x={x:.1f}, y={y:.1f}. Đang chờ góc theta từ GUI...")
        # else:
        #     self.log.emit(f"[Warning] Robot đang bận ({self.state}). Không thể thực hiện GOTO_GOAL.")
    



    # @pyqtSlot(str)
    # def receive_gui_edt_thetad(self, value): #cập nhật thêm góc yaw setpoint trên GUI, sau đó mới gửi cho robot
    #     # self.setpoint_theta = float(value)
    #     # print(f"[Serial] robot đến setpoint: x = {self.setpoint_x:.1f}, y =  {self.setpoint_y:.1f}, theta = {self.setpoint_theta}")
    #     try:
    #         self.setpoint_theta = float(value)
            
    #         # Kiểm tra lại xem có đang ở IDLE không (đề phòng trường hợp trạng thái thay đổi)
    #         if self.state == "IDLE":
    #             # Tạo điểm đích từ các biến setpoint
    #             self.goal_position = Position(self.setpoint_x / 100.0, self.setpoint_y / 100.0, math.radians(self.setpoint_theta))
    #             self.state = "GOTO_GOAL"
    #             self.log.emit(f"Nhận lệnh GOTO_GOAL tới: {self.goal_position}")
    #         else:
    #              self.log.emit(f"[Warning] Robot đã bận ({self.state}) trước khi nhận được theta.")

    #     except ValueError:
    #         self.log.emit(f"[Error] Giá trị theta không hợp lệ: '{value}'")

    # @pyqtSlot(float, float)
    # def update_setpoint_click(self, x, y):  #lấy giá trị x,y thực trên tọa độ world (sàn nhà), chưa có yaw setpoint
    #     # self.setpoint_x = x
    #     # self.setpoint_y = y
    #     # self.signal_variable = "edt_thetad"
    #     # self.request_gui_data.emit(self.signal_variable)
    #     # print(f"[Serial] robot đến setpint: x = {x:.1f}, y =  {y:.1f}, theta = {self.thetad}")
    #     """Slot nhận lệnh đi đến điểm từ CameraQThread."""
    #     if self.state == "IDLE":
    #         self.setpoint_x = x
    #         self.setpoint_y = y
    #         self.request_gui_data.emit("edt_thetad")
    #         self.log.emit(f"Nhận điểm click (cm): x={x:.1f}, y={y:.1f}. Đang chờ góc theta từ GUI...")
    #     else:
    #         self.log.emit(f"[Warning] Robot đang bận ({self.state}). Không thể thực hiện GOTO_GOAL.")
    


  
    @pyqtSlot()
    def start_sending_trajectory(self):
        """Bắt đầu logic bám quỹ đạo."""
        self.log.emit("[SerialThread] Nhận lệnh bắt đầu gửi quỹ đạo.")
        # 1. Tạo quỹ đạo (đơn vị mét)
        CONTROL_FREQUENCY = 20
        self.TIME_PER_LAP = 16.5
        # Chuyển đổi sang mét cho bộ điều khiển
        self.path = generate_circular_path(0.8, 0.8, 0.8, int(CONTROL_FREQUENCY * self.TIME_PER_LAP), 1)

        # 2. Gửi quỹ đạo đi để vẽ (giữ nguyên đơn vị mét)
        self.trajectory_ref_for_plot.emit(self.path)

        # 3. "Mở khóa" cho vòng lặp trong run() để bắt đầu bám quỹ đạo
        self.is_sending_data = True
        self.log.emit("[SerialThread] Bắt đầu bám quỹ đạo...")

    # @pyqtSlot()
    # def start_trajectory_tracking(self):
    #     """Bắt đầu logic bám quỹ đạo."""
    #     self.log.emit("Nhận lệnh bắt đầu bám quỹ đạo.")
    #     if not self.path:
    #         self.path = generate_circular_path(0.8, 0.8, 0.8, int(self.CONTROL_FREQUENCY * self.TIME_PER_LAP), 1)
    #         if self.path: self.path.pop() # Bỏ điểm cuối trùng lặp
        
    #     if self.path:
    #         self.trajectory_ref_for_plot.emit(self.path)
    #         self.waypoint_index = 0
    #         self.state = "TRACKING"
    #         self.log.emit("Chuyển sang chế độ TRACKING...")

    @pyqtSlot(list)
    def update_angle_mode(self, list_cmd):
        cmd, thetad = list_cmd
        self.orientation_mode = cmd
        self.fixed_yaw_target = np.radians(thetad)


    

    @pyqtSlot(list)
    def start_sending_trajectory_v2(self, list_init_circle):
        """Bắt đầu logic bám quỹ đạo."""
        self.log.emit("[SerialThread] Nhận lệnh bắt đầu gửi quỹ đạo.")
        center_x, center_y, R_circle, T, angle_mode, current_mode = list_init_circle

        self.orientation_mode = angle_mode
        self.state = current_mode
        print("state: ", self.state)

        # 1. Tạo quỹ đạo (đơn vị mét)
        CONTROL_FREQUENCY = 20
        self.TIME_PER_LAP = T
        # Chuyển đổi sang mét cho bộ điều khiển

        self.path = generate_circular_path(center_x/100 , center_y/100, R_circle/100, int(CONTROL_FREQUENCY * self.TIME_PER_LAP), 1)
        self.path.pop()
        # 2. Gửi quỹ đạo đi để vẽ (giữ nguyên đơn vị mét)
        self.trajectory_ref_for_plot.emit(self.path)

        # 3. "Mở khóa" cho vòng lặp trong run() để bắt đầu bám quỹ đạo
        self.is_sending_data = True

        self.waypoint_index = 0

        self.waypoint_index_velocity = 0

        self.log.emit("[SerialThread] Bắt đầu bám quỹ đạo...")
        # print("[SerialThread] Bắt đầu bám quỹ đạo...")


    @pyqtSlot()
    def stop_all_tasks(self):
        """Dừng mọi hoạt động và chuyển về trạng thái IDLE."""
        self.log.emit("Nhận lệnh dừng. Chuyển về chế độ IDLE.")
        self.state = "IDLE"

    def run(self):
    # Kết nối Serial
        # try:
        #     self.robot_serial = RobotSerial(self.port, self.baudrate)
        #     self.log.emit(f"[Serial] Đã kết nối tới {self.port}")
        # except Exception as e:
        #     self.log.emit(f"[Serial Error] {e}")
        #     return
        
        self.running = True
        
        # --- THAY ĐỔI: Logic vòng lặp được đơn giản hóa ---
        dt = 1.0 / self.CONTROL_FREQUENCY

        flag_continue = True

        while self.running:
            loop_start_time = time.time()
            # # Lấy vị trí hiện tại một cách an toàn
            # self.pose_mutex.lock()
            # pos_to_use = self.current_pos
            
            # --- XỬ LÝ VỊ TRÍ VỚI BỘ LỌC BÙ ---
            self.pose_mutex.lock()
            camera_pos = self.current_pos
            time_since_camera_update = time.time() - self.last_pose_update_time
            self.pose_mutex.unlock()
            
            if self.use_complementary_filter:
                if camera_pos and time_since_camera_update <= MAX_CAMERA_TIMEOUT:
                    # Có dữ liệu camera mới và không quá cũ
                    self.complementary_filter.update_with_camera(camera_pos)
                else:
                    # Không có camera hoặc dữ liệu camera quá cũ - chỉ dùng odometry
                    self.complementary_filter.update_without_camera()
                
                # Sử dụng vị trí từ bộ lọc bù
                pos_to_use = self.complementary_filter.get_estimated_position()
            else:
                # Chế độ cũ - chỉ dùng camera
                pos_to_use = camera_pos
            ##################################################
                
            # time_since_last_update = time.time() - self.last_pose_update_time
            # self.pose_mutex.unlock()
            command_velocity = None # Khởi tạo lệnh vận tốc
            
            # === BỘ LỌC BÙ ===            
            if self.connect_port_open and self.robot_serial:
                encoder_data = self.robot_serial.read_velocity_feedback()
                if encoder_data:
                    vx_enc, vy_enc, omega_enc = encoder_data
                    self.complementary_filter.update_encoder_data(vx_enc, vy_enc, omega_enc)
                    self.last_encoder_read_time = time.time()
            ##################################################
            if not self.connect_port_open:
                time.sleep(0.5)
                continue

            # BỘ ĐIỀU PHỐI DỰA TRÊN TRẠNG THÁI #
            if self.state == "TRACKING":
                if pos_to_use and self.path:
                    #if time_since_last_update > self.POSE_TIMEOUT:
                    if not pos_to_use or (not self.use_complementary_filter and time_since_camera_update > self.POSE_TIMEOUT):
                        self.log.emit(f"LỖI (TRACKING): Mất tín hiệu camera > {self.POSE_TIMEOUT}s.")
                        self.state = "IDLE"
                    else:
                    # --- Logic điều khiển bám quỹ đạo ---
                    # position_target = self.path[waypoint_index]
                    # yaw_target = position_target.theta
                    # omega_desired = (2 * PI) / 16.5 # Giả sử 16.5s/vòng
                    
                        

                       
                        current_target_index = self.waypoint_index % len(self.path)
                        position_target = self.path[current_target_index]

                        distance = np.sqrt((pos_to_use.x - position_target.x)**2 + (pos_to_use.y - position_target.y)**2)
                        # Tính vận tốc feedforward
                        prev_target_index = (self.waypoint_index - 1 + len(self.path)) % len(self.path)
                        
                        prev_target = self.path[prev_target_index]
                        vx_d = (position_target.x - prev_target.x) / dt
                        vy_d = (position_target.y - prev_target.y) / dt
                        velocity_target = Velocity(vx=vx_d, vy=vy_d)  

                        if distance < 0.15:
                            self.waypoint_index +=1
                            # continue


                        

                        # Kiểm tra đã đến gần waypoint hiện tại chưa
                        # distance_to_target = math.sqrt(
                        #     (position_target.x - pos_to_use.x)**2 + 
                        #     (position_target.y - pos_to_use.y)**2
                        # )
                        
                        # # Chỉ chuyển sang waypoint tiếp theo khi đã đến gần đủ
                        # if distance_to_target < DISTANCE_THRESHOLD:
                        #     self.waypoint_index += 1                        
                        if self.orientation_mode == "TANGENT":
                            yaw_target = position_target.theta
                        else: # FIXED mode
                            yaw_target = self.fixed_yaw_target

                        # # Tính vận tốc feedforward
                        # prev_target_index = (self.waypoint_index - 1 + len(self.path)) % len(self.path)
                        # prev_target = self.path[prev_target_index]

                        # vx_d = (position_target.x - prev_target.x) / dt
                        # vy_d = (position_target.y - prev_target.y) / dt
                        # velocity_target = Velocity(vx=vx_d, vy=vy_d)
                                                
                        # Gọi bộ điều khiển
                        command_velocity = smc_advanced_controller(
                            current=pos_to_use,
                            position_target=position_target,
                            velocity_target=velocity_target,
                            yaw_target=yaw_target,
                            omega_d=(2 * PI) / self.TIME_PER_LAP
                        )

                        # Gửi tín hiệu điểm target hiện tại để vẽ (chuyển về cm)
                        self.new_pose_trajectory_for_plot.emit(position_target.x * 100, position_target.y * 100, yaw_target, True)
                        
                        # Chuyển sang điểm tiếp theo
                        self.waypoint_index += 1
            elif self.state == "GOTO_GOAL":
                if not self.flag_temp:
                    self.new_pose_trajectory_for_plot.emit(0, 0, 0, False)
                    self.flag_temp =True


                if pos_to_use and self.goal_position:
                    # if time_since_last_update > self.POSE_TIMEOUT:
                    if not pos_to_use or (not self.use_complementary_filter and time_since_camera_update > self.POSE_TIMEOUT):
                        self.log.emit(f"LỖI (GOTO_GOAL): Mất tín hiệu camera > {self.POSE_TIMEOUT}s.")
                        self.state = "IDLE"
                    else:
                        # --- Logic đi đến điểm ---
                        dist = math.sqrt((self.goal_position.x - pos_to_use.x)**2 + (self.goal_position.y - pos_to_use.y)**2)
                        angle_err = normalize_angle(self.goal_position.theta - pos_to_use.theta)
                        
                        if dist <= DISTANCE_THRESHOLD and abs(angle_err) <= ANGLE_THRESHOLD:
                            self.log.emit("Đã đến điểm đích! Chuyển về IDLE.")
                            self.state = "IDLE"
                        else:
                            command_velocity = smc_advanced_controller2(
                                current=pos_to_use, position_target=self.goal_position,
                                velocity_target=Velocity(vx=0, vy=0), yaw_target=self.goal_position.theta,
                                omega_d=0.0
                            )
            # (Trạng thái IDLE không cần xử lý đặc biệt ở đây)

            # --- GỬI LỆNH CUỐI CÙNG ---
            if command_velocity:
                    self.robot_serial.send_velocity_command(
                        command_velocity.vx, 
                        command_velocity.vy, 
                        command_velocity.omega)
            else: # Nếu là IDLE hoặc đang chờ vị trí
                self.robot_serial.send_velocity_command(0.0, 0.0, 0.0)

            # Duy trì tần số vòng lặp
            elapsed = time.time() - loop_start_time
            delay = dt - elapsed
            if delay > 0:
                time.sleep(delay)

        if not self.running and self.connect_port_open:
            self.robot_serial.close()
        self.finished.emit()
        self.log.emit("Thread đã kết thúc")