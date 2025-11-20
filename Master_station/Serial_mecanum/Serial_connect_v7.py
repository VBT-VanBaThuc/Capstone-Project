import serial
import time
import math
import struct # Thư viện để làm việc với dữ liệu nhị phân
from typing import Optional, List
import numpy as np
# import matplotlib.pyplot as plt
from collections import deque
import serial.tools.list_ports
from EKF.ekf import MecanumEKF_Production
import csv
from datetime import datetime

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

# # === THAM SỐ BỘ LỌC BÙ ===
# ALPHA_POS = 0.7         # Trọng số cho camera trong fusion vị trí (0.9 = 90% camera, 10% odometry)
# ALPHA_ANGLE = 0.8       # Trọng số cho camera trong fusion góc (0.9 = 90% camera, 10% gyro)
# MAX_CAMERA_TIMEOUT = 0.5  # Thời gian tối đa không có camera thì chuyển sang pure odometry
# ENCODER_TIMEOUT = 0.1   # Timeout để detect mất tín hiệu encoder

# === THAM SỐ CHO BỘ LỌC EKF 
PROCESS_NOISE_ACC = 0.47
PROCESS_NOISE_ACC_ANGULAR = 2.0
SENSOR_NOISE_ENCODER = 0.1
SENSOR_NOISE_IMU = np.deg2rad(3)
SENSOR_NOISE_ARUCO_POS = 0.05
SENSOR_NOISE_ARUCO_ANGLE = np.deg2rad(1.5)
# Timeout để xử lý mất tín hiệu
EKF_ARUCO_TIMEOUT_S = 10       # Thời gian tối đa mất tín hiệu camera trước khi dừng robot
EKF_MIN_LOST_TIME_FOR_RESET_S = 1.0 # Thời gian mất tín hiệu để kích hoạt reset EKF khi có tín hiệu lại

EKF_CONFIG = {
    'initial_state': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    'initial_P_diag': [1.0, 1.0, math.radians(20), 0.5, 0.5, math.radians(10)],
    'process_noise': {'acc': PROCESS_NOISE_ACC, 'acc_angular': PROCESS_NOISE_ACC_ANGULAR},
    'sensor_noise': {
        'imu': SENSOR_NOISE_IMU, 'encoder': SENSOR_NOISE_ENCODER,
        'aruco_pos': SENSOR_NOISE_ARUCO_POS, 'aruco_angle': SENSOR_NOISE_ARUCO_ANGLE
    }
}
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

# class ComplementaryFilter:
#     """
#     Bộ lọc bù kết hợp dữ liệu từ camera (vị trí tuyệt đối) và encoder/gyro (vận tốc tương đối)
#     """
#     def __init__(self, alpha_pos=0.7, alpha_angle=0.8):
#         self.alpha_pos = alpha_pos      # Trọng số cho camera trong fusion vị trí
#         self.alpha_angle = alpha_angle  # Trọng số cho camera trong fusion góc
        
#         # Trạng thái ước lượng hiện tại
#         self.estimated_pos = Position(0.0, 0.0, 0.0)
#         self.last_update_time = time.time()
        
#         # Dữ liệu odometry
#         self.last_encoder_time = 0
#         self.encoder_vx = 0.0
#         self.encoder_vy = 0.0
#         self.gyro_omega = 0.0
        
#         # Lịch sử để làm mượt
#         self.velocity_buffer = deque(maxlen=5)
        
#     def update_encoder_data(self, vx, vy, omega_z):
#         """Cập nhật dữ liệu từ encoder và gyro"""
#         self.encoder_vx = vx
#         self.encoder_vy = vy  
#         self.gyro_omega = omega_z
#         self.last_encoder_time = time.time()
        
#         # Thêm vào buffer để làm mượt
#         self.velocity_buffer.append((vx, vy, omega_z))
    
#     def get_smoothed_velocity(self):
#         """Lấy vận tốc đã được làm mượt từ buffer"""
#         if not self.velocity_buffer:
#             return 0.0, 0.0, 0.0
            
#         # Tính trung bình trượt
#         vx_sum = sum(v[0] for v in self.velocity_buffer)
#         vy_sum = sum(v[1] for v in self.velocity_buffer)
#         omega_sum = sum(v[2] for v in self.velocity_buffer)
#         n = len(self.velocity_buffer)
        
#         return vx_sum/n, vy_sum/n, omega_sum/n
    
#     def predict_step(self, dt):
#         """Bước dự đoán sử dụng odometry (encoder + gyro)"""
#         if time.time() - self.last_encoder_time > ENCODER_TIMEOUT:
#             # Không có dữ liệu encoder mới, giả sử robot đứng yên
#             return
            
#         # Lấy vận tốc đã làm mượt
#         vx_smooth, vy_smooth, omega_smooth = self.get_smoothed_velocity()
        
#         # Chuyển đổi vận tốc từ hệ robot sang hệ toàn cục
#         cos_theta = math.cos(self.estimated_pos.theta)
#         sin_theta = math.sin(self.estimated_pos.theta)
        
#         # Vận tốc trong hệ toàn cục
#         vx_global = vx_smooth * cos_theta - vy_smooth * sin_theta
#         vy_global = vx_smooth * sin_theta + vy_smooth * cos_theta
        
#         # Cập nhật vị trí dự đoán
#         self.estimated_pos.x += vx_global * dt
#         self.estimated_pos.y += vy_global * dt
#         self.estimated_pos.theta += omega_smooth * dt
#         self.estimated_pos.theta = normalize_angle(self.estimated_pos.theta)
    
#     def update_with_camera(self, camera_pos):
#         """Bước cập nhật khi có dữ liệu từ camera"""
#         current_time = time.time()
#         dt = current_time - self.last_update_time
        
#         # Bước dự đoán trước
#         self.predict_step(dt)
        
#         # Fusion với dữ liệu camera
#         self.estimated_pos.x = self.alpha_pos * camera_pos.x + (1 - self.alpha_pos) * self.estimated_pos.x
#         self.estimated_pos.y = self.alpha_pos * camera_pos.y + (1 - self.alpha_pos) * self.estimated_pos.y
#         self.estimated_pos.theta = self.alpha_angle * camera_pos.theta + (1 - self.alpha_angle) * self.estimated_pos.theta
#         self.estimated_pos.theta = normalize_angle(self.estimated_pos.theta)
        
#         self.last_update_time = current_time
    
#     def update_without_camera(self):
#         """Cập nhật khi không có camera (chỉ dùng odometry)"""
#         current_time = time.time()
#         dt = current_time - self.last_update_time
        
#         # Chỉ dùng dự đoán từ odometry
#         self.predict_step(dt)
#         self.last_update_time = current_time
    
#     def get_estimated_position(self):
#         """Trả về vị trí ước lượng hiện tại"""
#         return Position(self.estimated_pos.x, self.estimated_pos.y, self.estimated_pos.theta)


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

    K_X2 = 0.4               #0.4 
    K_Y2 = 0.4               #0.4
    K_THETA2 = 0.39           #0.5 
    PHI_POS2 = 0.4
    PHI_THETA2 = 0.3        #0.03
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
    
    def read_all_velocity_feedback(self) -> List[tuple]:
        """
        Phiên bản nâng cao từ code test: an toàn hơn, xử lý lỗi tốt hơn.
        Trả về một danh sách các gói tin hợp lệ.
        """
        PACKET_SIZE = 15
        PACKET_HEADER = b'\xFC\xFD'
        PACKET_FOOTER = b'\xFC'
        
        try:
            if self.ser.in_waiting < PACKET_SIZE: 
                return []
            
            # Đọc buffer với giới hạn để tránh treo
            available_bytes = min(self.ser.in_waiting, 1000)
            buffer_data = self.ser.read(available_bytes)
            
            if not buffer_data:
                return []
            
            valid_packets = []
            i = 0
            packets_found = 0
            # Giới hạn số gói tin xử lý mỗi lần để vòng lặp không bị quá tải
            while i <= len(buffer_data) - PACKET_SIZE and packets_found < 10:
                if buffer_data[i:i+2] == PACKET_HEADER and buffer_data[i+PACKET_SIZE-1:i+PACKET_SIZE] == PACKET_FOOTER:
                    payload = buffer_data[i+2:i+14]
                    try: 
                        vx, vy, omega_z = struct.unpack('<fff', payload)
                        # Validation: Loại bỏ các giá trị rác/vô lý
                        if all(abs(v) < 10.0 for v in [vx, vy, omega_z]):
                            valid_packets.append((vx, vy, omega_z))
                            packets_found += 1
                        else:
                            # Thay logging bằng print cho đơn giản nếu không dùng thư viện logging
                            print(f"Warning: Invalid velocity values ignored: vx={vx}, vy={vy}, omega={omega_z}")
                        i += PACKET_SIZE
                    except struct.error: 
                        print("Warning: Failed to unpack a velocity packet, skipping.")
                        i += 1
                else: 
                    i += 1
            return valid_packets
            
        except Exception as e:
            print(f"Error: Serial read error: {e}")
            # Cố gắng reset buffer khi có lỗi nghiêm trọng
            try:
                self.ser.reset_input_buffer()
                self.ser.reset_output_buffer()
            except: 
                pass
            return []
    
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

# ==============================================================================
# HẰNG SỐ BIẾN ĐỔI TỌA ĐỘ GIỮA ROBOT VÀ CAMERA TRÊN XE (SLAVE)
# Sao chép từ file main_controller_optimized.py
# ==============================================================================
# Hàm tiện ích để tạo ma trận biến đổi
def create_transformation_matrix_fast(x, y, z, r, p, yw, degrees=True): 
    T=np.eye(4,dtype=np.float32)
    T[:3,3]=[x,y,z]
    # Dùng thư viện scipy để tính toán, cần import: from scipy.spatial.transform import Rotation as R
    from scipy.spatial.transform import Rotation as R
    T[:3,:3]=R.from_euler('xyz',[r,p,yw],degrees=degrees).as_matrix()
    return T

# Hàm tiện ích để nghịch đảo ma trận SE(3)
def fast_matrix_inverse_SE3(T): 
    R=T[:3,:3];t=T[:3,3];R_inv=R.T;t_inv=-R_inv@t
    T_inv=np.eye(4,dtype=np.float32)
    T_inv[:3,:3]=R_inv
    T_inv[:3,3]=t_inv
    return T_inv

# Định nghĩa ma trận biến đổi từ camera trên xe sang robot
# Các giá trị này phải được đo đạc chính xác trên robot của bạn
translation_vector=np.array([26.5,0,0],dtype=np.float32) / 100.0 # Chuyển sang mét
tilt_angle_rad=math.radians(45.0)
s_angle,c_angle=math.sin(tilt_angle_rad),math.cos(tilt_angle_rad)
cam_z_axis_in_robot=np.array([c_angle,0,-s_angle],dtype=np.float32)
cam_x_axis_in_robot=np.array([0,-1,0],dtype=np.float32)
cam_y_axis_in_robot=np.cross(cam_z_axis_in_robot,cam_x_axis_in_robot)
rotation_matrix=np.array([cam_x_axis_in_robot,cam_y_axis_in_robot,cam_z_axis_in_robot]).T.astype(np.float32)
T_CAMERA_IN_ROBOT=np.eye(4,dtype=np.float32)
T_CAMERA_IN_ROBOT[:3,:3]=rotation_matrix
T_CAMERA_IN_ROBOT[:3,3]=translation_vector
# Ma trận quan trọng chúng ta sẽ sử dụng:
T_ROBOT_IN_CAMERA = fast_matrix_inverse_SE3(T_CAMERA_IN_ROBOT)
# ==============================================================================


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

    signal_send_complete_path_trajectory = pyqtSignal()


    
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
        self.state = "INITIALIZING"  # Các trạng thái:"INITIALIZING", "IDLE", "TRACKING", "GOTO_GOAL"        
        self.robot_serial = None
        self.path = []
        
        # === QUẢN LÝ POSE AN TOÀN ===
        self.pose_mutex = QMutex()      # Mutex để bảo vệ `current_pos`
        self.current_pos = None         # Vị trí hiện tại của robot, nhận từ camera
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

        # === THÊM THUỘC TÍNH MỚI ĐỂ LƯU GÓC YAW CỐ ĐỊNH ===
        self.path_following_fixed_yaw = 0.0 # (radian)

        # # === BỘ LỌC BÙ ===
        # self.complementary_filter = ComplementaryFilter(ALPHA_POS, ALPHA_ANGLE)
        # self.use_complementary_filter = True  # Có sử dụng bộ lọc bù hay không
        # self.last_encoder_read_time = 0
        
        # Khởi tạo EKF thay cho ComplementaryFilter
        
        # initial_P = np.diag([p**2 for p in EKF_CONFIG['initial_P_diag']])
        # self.ekf = MecanumEKF_Production(
        #     EKF_CONFIG['initial_state'], initial_P,
        #     EKF_CONFIG['process_noise'], EKF_CONFIG['sensor_noise']
        # )
        # # Biến mới để quản lý luồng dữ liệu EKF
        self.new_camera_pose_available = False # Flag báo có dữ liệu camera mới
        self.aruco_lost_time_s = 0.0           # Đếm thời gian mất tín hiệu camera

        # === EKF ===
        self.T_cam_in_world = None
        
        # === THAY ĐỔI: Thêm các tham số cho Path Following ===
        self.look_ahead_distance = 0.15  # (mét) Khoảng cách nhìn trước
        self.target_speed = 0.15         # (m/s) Tốc độ di chuyển mục tiêu
        self.goal_tolerance = 0.01      # (mét) Ngưỡng sai số để coi là đã đến đích
        self.path_following_index = 0   # Chỉ số của waypoint đang theo đuổi

        # MỚI: Định nghĩa 2 "bộ số" R cho từng camera
        # Một "hộp thư" duy nhất để lưu pose đã được tiền xử lý từ bất kỳ camera nào
        # self.processed_camera_pose = None
        # self.new_processed_camera_pose_available = False # Một cờ duy nhất

        # "Tem thư": Biến để lưu ma trận R nào đang được kích hoạt
        self.active_R_matrix = None

        R_fixed_cam_diag = [0.05**2, 0.05**2, np.radians(1.5)**2]  # Nhiễu thấp cho camera cố định
        self.R_fixed_cam = np.diag(R_fixed_cam_diag)

        R_onboard_cam_diag = [0.05**2, 0.05**2, np.radians(1.5)**2] # Nhiễu cao hơn cho camera trên tay robot
        self.R_onboard_cam = np.diag(R_onboard_cam_diag)
        
        # MỚI: Hằng số offset cho camera cố định
        self.FIXED_CAM_OFFSET_X = -0.1
        self.FIXED_CAM_OFFSET_Y = 0.0

        # Khởi tạo EKF
        initial_P = np.diag([p**2 for p in EKF_CONFIG['initial_P_diag']])
        self.ekf = MecanumEKF_Production(
            EKF_CONFIG['initial_state'], initial_P,
            EKF_CONFIG['process_noise'],
            EKF_CONFIG['sensor_noise']  # sensor_noise sẽ được truyền động
        )

        # Thiết lập logging
        log_filename = f"ekf_log_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
        self.log_file = open(log_filename, 'w', newline='')
        self.log_writer = csv.writer(self.log_file)
        # Ghi header cho file CSV
        self.log_writer.writerow([
            'timestamp',
            'ekf_x', 'ekf_y', 'ekf_theta',
            'ekf_vx', 'ekf_vy', 'ekf_omega',
            'cam_x', 'cam_y', 'cam_theta',      # Dữ liệu từ camera (nếu có)
            'odom_vx', 'odom_vy', 'odom_omega', # Dữ liệu từ odometry (nếu có)
            'P_00', 'P_11', 'P_22'             # Các phần tử đường chéo của P
        ])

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
        # x_cm, y_cm, yaw_deg = pose_tuple
        # # if x_cm is not None and y_cm is not None and yaw_deg is not None:
        # self.pose_mutex.lock() # Khóa để ghi dữ liệu an toàn
        # try:
        #     # Chuyển đổi sang mét và radian, hệ tọa độ chuẩn
        #     self.current_pos = Position(x_cm / 100.0, y_cm / 100.0, math.radians(yaw_deg))
        #     self.last_pose_update_time = time.time()
        #     self.new_camera_pose_available = True # Quan trọng: Báo hiệu cho vòng lặp run()

        # finally:
        #     self.pose_mutex.unlock() # Luôn mở khóa
        x_marker_cm, y_marker_cm, yaw_marker_deg = pose_tuple
        x_marker_cm, y_marker_cm, yaw_marker_deg = pose_tuple

        
        # 1. Chuyển đổi đơn vị
        x_marker_m = x_marker_cm / 100.0
        y_marker_m = y_marker_cm / 100.0
        yaw_marker_rad = math.radians(yaw_marker_deg)

        # print("x_marker_m: ", x_marker_m)
        # print("y_marker_m: ", y_marker_m)
        # print("yaw_marker_rad: ", yaw_marker_rad)
        # # 2. Thực hiện phép biến đổi ngược để tìm pose của robot
        # # Đây chính là bước tiền xử lý
        # OFFSET_X = -0.12  # dx
        # OFFSET_Y = 0.0 # dy
        # cos_yaw = math.cos(yaw_marker_rad)
        # sin_yaw = math.sin(yaw_marker_rad)
        
        # x_robot_m = x_marker_m - (OFFSET_X * cos_yaw - OFFSET_Y * sin_yaw)
        # y_robot_m = y_marker_m - (OFFSET_X * sin_yaw + OFFSET_Y * cos_yaw)
        # yaw_robot_rad = yaw_marker_rad
        
        self.pose_mutex.lock()
        try:
            # 3. Lưu trữ kết quả đã xử lý
            self.current_pos = Position(x_marker_m, y_marker_m, yaw_marker_rad)
            self.active_R_matrix = self.R_fixed_cam # <-- CHỌN BỘ SỐ 1
            self.last_pose_update_time = time.time()
            self.new_camera_pose_available = True
        finally:
            self.pose_mutex.unlock()


    # === Mới ===
    #thêm cờ chuyển đổi bộ định vị
    @pyqtSlot(object)
    def update_current_T_aruco_slave_for_EKF(self, data_T_cam_in_world):
        if data_T_cam_in_world is None:
            return

        # Tính toán ma trận của ROBOT trong hệ tọa độ WORLD
        # T_robot_in_world = T_cam_in_world * T_robot_in_cam
        # T_robot_in_cam được tính từ T_cam_in_robot
        T_robot_in_world = data_T_cam_in_world @ T_ROBOT_IN_CAMERA

        # Trích xuất (x, y, yaw) của robot từ ma trận T_robot_in_world
        x_robot_m = T_robot_in_world[0, 3]
        y_robot_m = T_robot_in_world[1, 3]
        # Yaw được tính từ ma trận quay
        yaw_robot_rad = math.atan2(T_robot_in_world[1, 0], T_robot_in_world[0, 0])
        
        # Cập nhật vào biến chung self.current_pos, bảo vệ bằng mutex
        self.pose_mutex.lock()
        try:
            self.current_pos = Position(x_robot_m, y_robot_m, yaw_robot_rad)
            self.active_R_matrix = self.R_onboard_cam # <-- CHỌN BỘ SỐ 2
            self.last_pose_update_time = time.time()
            self.new_camera_pose_available = True # Đặt cờ để vòng lặp run() xử lý
        finally:
            self.pose_mutex.unlock()

    @pyqtSlot()   
    def send_current_pose_mecanum_to_workflow(self):
        self.signal_send_current_pose_mecanum_to_workflow.emit([self.current_pos.x, self.current_pos.y])
        print("[Serial Thread] Đã gửi vị trí hiện tại của mecanum")

    
    def _densify_path(self, corner_points: list, sampling_distance: float) -> list:
        """
        Làm cho một đường đi thưa thớt (chỉ có các điểm góc) trở nên dày đặc hơn.
        Đây là bước Rời rạc hóa quỹ đạo.

        Args:
            corner_points (list of tuples/lists): Danh sách các điểm góc.
            sampling_distance (float): Khoảng cách mong muốn giữa các điểm trên quỹ đạo mới.

        Returns:
            list of tuples: Một danh sách dày đặc các điểm.
        """
        self.log.emit(f"Bắt đầu làm dày quỹ đạo từ {len(corner_points)} điểm góc.")
        if not corner_points or len(corner_points) < 2:
            return corner_points

        dense_path = []
        
        # Thêm điểm bắt đầu
        dense_path.append(tuple(corner_points[0]))

        for i in range(len(corner_points) - 1):
            p1 = np.array(corner_points[i])
            p2 = np.array(corner_points[i+1])
            
            segment_vector = p2 - p1
            segment_length = np.linalg.norm(segment_vector)
            
            if segment_length > 1e-6: # Bỏ qua các đoạn có độ dài bằng 0
                # Tính số lượng điểm trung gian cần chèn vào
                num_intermediate_points = int(segment_length / sampling_distance)
                
                # Vòng lặp để tạo các điểm trung gian
                for j in range(1, num_intermediate_points + 1):
                    # Tính toán vị trí của điểm mới bằng nội suy tuyến tính
                    new_point = p1 + segment_vector * (j / (num_intermediate_points + 1.0))
                    dense_path.append(tuple(new_point))
        
        # Luôn đảm bảo điểm cuối cùng được thêm vào một cách chính xác
        dense_path.append(tuple(corner_points[-1]))

        # Lọc các điểm trùng lặp có thể phát sinh do sai số tính toán
        final_path = []
        if dense_path:
            final_path.append(dense_path[0])
            for k in range(1, len(dense_path)):
                # Chỉ thêm điểm mới nếu nó cách điểm trước đó một khoảng đáng kể
                if np.linalg.norm(np.array(dense_path[k]) - np.array(dense_path[k-1])) > 1e-5:
                    final_path.append(dense_path[k])
        
        self.log.emit(f"Quỹ đạo đã được làm dày thành {len(final_path)} điểm.")
        return final_path



    @pyqtSlot(list)
    def receive_path_trajectory_from_workflow(self, list_data):
        """
        Nhận danh sách các điểm góc từ MasterWorkflow, làm dày nó thành một quỹ đạo chi tiết,
        sau đó xử lý và chuẩn bị cho việc bám theo.
        """

        path_trajectory_list, yaw_target = list_data  # góc yaw lấy từ GUI
        if not path_trajectory_list or len(path_trajectory_list) < 2:
            self.log.emit("[Lỗi] Nhận được đường đi không hợp lệ (ít hơn 2 điểm).")
            self.state = "IDLE"
            return
            
        # =================================================================
        # === BƯỚC MỚI: LÀM DÀY QUỸ ĐẠO ===
        # =================================================================
        sampling_resolution = 0.05  # Tạo một điểm mới mỗi 5cm
        dense_trajectory_points = self._densify_path(path_trajectory_list, sampling_resolution)

        # Chuyển đổi danh sách các tuple thành danh sách các đối tượng Position
        self.path = [Position(p[0], p[1]) for p in dense_trajectory_points]
        
        if not self.path:
            self.log.emit("[Lỗi] Không thể tạo quỹ đạo chi tiết.")
            self.state = "IDLE"
            return
            
        # =================================================================
        # === CÁC BƯỚC XỬ LÝ QUỸ ĐẠO NHƯ CŨ, NHƯNG TRÊN DỮ LIỆU ĐÃ LÀM DÀY ===
        # =================================================================
        self.log.emit("Đã nhận và xử lý quỹ đạo chi tiết. Bắt đầu tính toán các tham số...")

        # === BƯỚC 1: TÍNH TOÁN TỐC ĐỘ ĐỘNG CHO CÁC GÓC CUA ===
        # Gán tốc độ mặc định cho tất cả các điểm
        for p in self.path:
            p.speed = self.target_speed # Thêm thuộc tính speed vào Position

        # Giảm tốc tại các góc cua (sử dụng lại các điểm góc ban đầu để xác định góc)
        # Điều này hiệu quả hơn là tính toán trên từng điểm nhỏ
        for i in range(1, len(path_trajectory_list) - 1):
            # Tìm chỉ số trong self.path tương ứng với điểm góc
            try:
                # Tìm index của điểm góc trong quỹ đạo dày đặc
                corner_idx = [idx for idx, p in enumerate(self.path) 
                              if math.isclose(p.x, path_trajectory_list[i][0]) and math.isclose(p.y, path_trajectory_list[i][1])][0]

                # Tính toán góc cua dựa trên các điểm góc
                p_prev, p_curr, p_next = path_trajectory_list[i-1], path_trajectory_list[i], path_trajectory_list[i+1]
                v1 = np.array(p_curr) - np.array(p_prev)
                v2 = np.array(p_next) - np.array(p_curr)
                mag1, mag2 = np.linalg.norm(v1), np.linalg.norm(v2)
                
                if mag1 > 1e-6 and mag2 > 1e-6:
                    dot_product = np.dot(v1, v2) / (mag1 * mag2)
                    speed_factor = max(0.3, (dot_product + 1.0) / 2.0) # 0.3 là tốc độ tối thiểu ở góc cua
                    
                    # Áp dụng giảm tốc cho một vùng xung quanh điểm góc
                    slowdown_zone_points = int(self.look_ahead_distance / sampling_resolution)
                    start_idx = max(0, corner_idx - slowdown_zone_points)
                    end_idx = min(len(self.path), corner_idx + slowdown_zone_points)
                    
                    for k in range(start_idx, end_idx):
                        self.path[k].speed = min(self.path[k].speed, self.target_speed * speed_factor)
            except IndexError:
                # Không tìm thấy điểm góc, có thể do sai số, bỏ qua
                pass
                
        # Gán tốc độ rất thấp cho điểm cuối cùng để đảm bảo dừng lại mượt mà
        self.path[-1].speed = 0.05

        # === BƯỚC 2: TÍNH TOÁN GÓC HƯỚNG CHO TỪNG ĐOẠN ===
        # Tính toán hướng cho tất cả các điểm dựa trên điểm tiếp theo
        for i in range(len(self.path) - 1):
            p1, p2 = self.path[i], self.path[i+1]
            self.path[i].theta = math.atan2(p2.y - p1.y, p2.x - p1.x)
            
        # Hướng của điểm cuối cùng sẽ là hướng của đoạn cuối cùng
        # Hoặc là hướng mục tiêu nếu có
        self.path[-1].theta = self.path[-2].theta
        # fixed_yaw_degrees = 90.0
        fixed_yaw_degrees = yaw_target
        self.path_following_fixed_yaw = math.radians(fixed_yaw_degrees)
        self.log.emit(f"Chế độ giữ hướng cố định được kích hoạt. Góc mục tiêu: {math.degrees(self.path_following_fixed_yaw):.2f} độ.")

        # === BƯỚC 3: KHỞI TẠO VÀ CHUYỂN TRẠNG THÁI ===
        self.path_following_index = 0
        self.trajectory_ref_for_plot.emit(self.path) # Gửi đường đi chi tiết cho GUI để vẽ
        self.log.emit("Xử lý quỹ đạo thành công. Bắt đầu bám theo.")
        self.state = "PATH_FOLLOWING"

    # === HÀM MỚI: Tìm điểm nhìn trước có nội suy ===
    # Thay thế hàm cũ bằng hàm này

    def _find_interpolated_look_ahead_point(self, current_pos: Position) -> Position:
        # Bắt đầu tìm kiếm từ waypoint hiện tại
        for i in range(self.path_following_index, len(self.path) - 1):
            p1 = self.path[i]
            p2 = self.path[i + 1]
            
            # Vector của đoạn thẳng (p1 -> p2)
            d_x, d_y = p2.x - p1.x, p2.y - p1.y
            # Vector từ robot đến p1
            f_x, f_y = p1.x - current_pos.x, p1.y - current_pos.y
            
            a = d_x**2 + d_y**2
            b = 2 * (f_x*d_x + f_y*d_y)
            c = f_x**2 + f_y**2 - self.look_ahead_distance**2
            discriminant = b**2 - 4*a*c
            
            if discriminant >= 0:
                discriminant = math.sqrt(discriminant)
                # Hai nghiệm t
                t1 = (-b - discriminant) / (2*a)
                t2 = (-b + discriminant) / (2*a)
                
                # Chọn nghiệm hợp lệ (0 <= t <= 1) để đảm bảo điểm giao nằm trên đoạn thẳng
                if 0 <= t2 <= 1: # Ưu tiên điểm xa hơn trên đoạn thẳng
                    look_ahead_point = Position(p1.x + t2*d_x, p1.y + t2*d_y)
                    # Nội suy tốc độ tại điểm nhìn trước
                    look_ahead_point.speed = p1.speed + t2 * (p2.speed - p1.speed)
                    return look_ahead_point
                elif 0 <= t1 <= 1:
                    look_ahead_point = Position(p1.x + t1*d_x, p1.y + t1*d_y)
                    look_ahead_point.speed = p1.speed + t1 * (p2.speed - p1.speed)
                    return look_ahead_point

        # --- FIX DỰ PHÒNG ---
        # Nếu không tìm thấy điểm giao nào, có nghĩa là robot đã đi lệch hoặc gần đến cuối
        # Trả về điểm cuối cùng của quỹ đạo để hướng robot về đích
        return self.path[-1]
    
        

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
        # print
        # if self.state == "IDLE":
        print(f"Nhận điểm click (cm): x={x:.1f}, y={y:.1f}. Đang chờ góc theta từ GUI...")
        print("self.setpoint_x: ", self.setpoint_x)
        print("self.setpoint_y: ", self.setpoint_y)
        print("self.setpoint_theta: ", self.setpoint_theta)
        print("self.goal_position: ", self.goal_position )

        
            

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
            # Khởi tạo các biến log cho vòng lặp này
            cam_x_log, cam_y_log, cam_theta_log = None, None, None
            odom_vx_log, odom_vy_log, odom_omega_log = None, None, None
            #=== CẬP NHẬT EKF ===
            # # Lấy vị trí hiện tại từ Odometry
            if self.connect_port_open and self.robot_serial:
                odom_packets = self.robot_serial.read_all_velocity_feedback() 
                if odom_packets:
                    # Lấy gói tin cuối cùng (mới nhất) từ danh sách
                    latest_odom = odom_packets[-1] 
                    odom_vx_log, odom_vy_log, odom_omega_log = latest_odom
                    self.ekf.update_odometry(latest_odom[0], latest_odom[1], latest_odom[2], loop_start_time)

            # Lấy dữ liệu camera mới một cách an toàn
            self.pose_mutex.lock()
            is_new_pose = self.new_camera_pose_available
            if is_new_pose:
                camera_pos = self.current_pos
                cam_x_log, cam_y_log, cam_theta_log = camera_pos.x, camera_pos.y, camera_pos.theta
                R_to_use = self.active_R_matrix
                last_update_ts=self.last_pose_update_time
                self.new_camera_pose_available = False # Reset cờ
            self.pose_mutex.unlock()
            
            # Cập nhật EKF với dữ liệu camera (nếu có) và xử lý mất tín hiệu
            if is_new_pose:
                # Nếu tín hiệu đã mất một lúc và giờ có lại -> Reset EKF
                # if self.aruco_lost_time_s > EKF_MIN_LOST_TIME_FOR_RESET_S:
                #     self.log.emit(f"Tín hiệu camera có lại sau {self.aruco_lost_time_s:.1f}s. Resetting EKF.")
                #     reset_P = np.diag([0.05**2]*2 + [math.radians(1)**2] + [0.1**2]*2 + [math.radians(5)**2])
                #     self.ekf.reset([camera_pos.x, camera_pos.y, camera_pos.theta, 0, 0, 0], reset_P, loop_start_time)
                # else: # Nếu tín hiệu bình thường, cập nhật EKF
                # self.ekf.update_aruco(camera_pos.x, camera_pos.y, camera_pos.theta, loop_start_time)
                self.ekf.update_pose(camera_pos.x, camera_pos.y, camera_pos.theta, R_to_use, # <-- DÙNG BỘ SỐ ĐÚNG
                last_update_ts
                )
                self.aruco_lost_time_s = 0.0 # Reset bộ đếm thời gian mất tín hiệu
            else:
                self.aruco_lost_time_s += dt # Tích lũy thời gian mất tín hiệu

            # Luôn chạy bước dự đoán để tiến tới thời điểm hiện tại
            self.ekf.predict(loop_start_time)
            pos_to_use = self.ekf.get_position() # Vị trí cuối cùng để điều khiển
            ##################################################
                # === GHI LOG VÀO CUỐI VÒNG LẶP ===
            ekf_state = self.ekf.get_state()
            P_diag = np.diag(self.ekf.P)

            self.log_writer.writerow([
                loop_start_time,
                ekf_state[0], ekf_state[1], ekf_state[2], # ekf_x, y, theta
                ekf_state[3], ekf_state[4], ekf_state[5], # ekf_vx, vy, omega
                cam_x_log, cam_y_log, cam_theta_log,
                odom_vx_log, odom_vy_log, odom_omega_log,
                P_diag[0], P_diag[1], P_diag[2]
            ])    
            # time_since_last_update = time.time() - self.last_pose_update_time
            # self.pose_mutex.unlock()
            
            # # === BỘ LỌC BÙ ===            
            # if self.connect_port_open and self.robot_serial:
            #     encoder_data = self.robot_serial.read_velocity_feedback()
            #     if encoder_data:
            #         vx_enc, vy_enc, omega_enc = encoder_data
            #         self.complementary_filter.update_encoder_data(vx_enc, vy_enc, omega_enc)
            #         self.last_encoder_read_time = time.time()
            ##################################################
            # if not self.connect_port_open:
            #     time.sleep(0.5)
            #     continue
            command_velocity = None # Khởi tạo lệnh vận tốc
            if self.state == "INITIALIZING":
                if self.aruco_lost_time_s == 0.0: # Đã nhận tín hiệu camera đầu tiên
                    self.log.emit("EKF đã khởi tạo. Robot sẵn sàng.")
                    self.state = "IDLE"
                    
            # BỘ ĐIỀU PHỐI DỰA TRÊN TRẠNG THÁI #
            elif self.state == "TRACKING":
                if not self.path: self.state = "IDLE" # An toàn: nếu không có quỹ đạo thì dừng
                # elif self.aruco_lost_time_s > EKF_ARUCO_TIMEOUT_S:
                #     self.log.emit(f"LỖI (TRACKING): Mất tín hiệu camera > {EKF_ARUCO_TIMEOUT_S:.1f}s. Dừng robot.")
                #     self.state = "IDLE"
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
            # Trong hàm run(), thay thế toàn bộ khối `elif self.state == "PATH_FOLLOWING":`

            # ... trong hàm run(), thay thế TOÀN BỘ khối elif self.state == "PATH_FOLLOWING":

            elif self.state == "PATH_FOLLOWING":
                if not self.path: 
                    self.state = "IDLE"
                    continue

                # BƯỚC 1: Cập nhật tiến trình (tìm điểm gần nhất trên quỹ đạo để biết robot đang ở đâu)
                closest_dist = float('inf')
                closest_idx = self.path_following_index
                search_start = self.path_following_index
                search_end = min(len(self.path), self.path_following_index + 50) 
                
                for i in range(search_start, search_end):
                    dist = math.hypot(self.path[i].x - pos_to_use.x, self.path[i].y - pos_to_use.y)
                    if dist < closest_dist:
                        closest_dist = dist
                        closest_idx = i
                
                self.path_following_index = closest_idx

                # =================================================================
                # === ĐIỀU KIỆN DỪNG MỚI, MẠNH MẼ HƠN ===
                # =================================================================
                # CHỈ kiểm tra điều kiện dừng chi tiết KHI robot đã đi tới gần cuối đường đi
                if self.path_following_index >= len(self.path) - 2: # Đã ở 2 điểm cuối cùng
                    final_goal_position = self.path[-1]
                    final_goal_yaw = self.path_following_fixed_yaw
                    dist_error = math.hypot(final_goal_position.x - pos_to_use.x, final_goal_position.y - pos_to_use.y)
                    angle_error = normalize_angle(final_goal_yaw - pos_to_use.theta)

                    # Nếu thỏa mãn cả 2: gần cuối đường đi VÀ sai số nhỏ
                    if dist_error <= DISTANCE_THRESHOLD and abs(angle_error) <= ANGLE_THRESHOLD:
                        self.log.emit("Đã đến điểm đích cuối cùng! Chuyển về IDLE.")
                        self.state = "IDLE"
                        self.path = [] # Xóa đường đi cũ
                        self.signal_send_complete_path_trajectory.emit()
                        if self.connect_port_open and self.robot_serial:
                            self.robot_serial.send_velocity_command(0.0, 0.0, 0.0)
                        continue # Bắt đầu vòng lặp mới, sẽ gửi lệnh dừng

                # =================================================================
                # === LOGIC ĐIỀU KHIỂN (NẾU CHƯA DỪNG) ===
                # =================================================================

                # BƯỚC 2: Tìm điểm nhìn trước (look-ahead point)
                look_ahead_point = self._find_interpolated_look_ahead_point(pos_to_use)
                
                # BƯỚC 3: TÍNH TOÁN LỆNH ĐIỀU KHIỂN
                move_angle = math.atan2(look_ahead_point.y - pos_to_use.y, look_ahead_point.x - pos_to_use.x)
                
                yaw_target = self.path_following_fixed_yaw
                
                current_target_speed = look_ahead_point.speed
                
                # Tính lại dist_error để giảm tốc khi gần đích
                dist_to_final_goal = math.hypot(self.path[-1].x - pos_to_use.x, self.path[-1].y - pos_to_use.y)
                if dist_to_final_goal < self.look_ahead_distance * 3.5:
                    speed_factor = max(0.05, dist_to_final_goal / (self.look_ahead_distance * 3.5))
                    current_target_speed = min(current_target_speed, self.target_speed * speed_factor)
                    
                vx_d = current_target_speed * math.cos(move_angle)
                vy_d = current_target_speed * math.sin(move_angle)
                velocity_target = Velocity(vx=vx_d, vy=vy_d)
                
                command_velocity = smc_advanced_controller2(
                    current=pos_to_use,
                    position_target=look_ahead_point,
                    velocity_target=velocity_target,
                    yaw_target=yaw_target
                )
                self.new_pose_trajectory_for_plot.emit(look_ahead_point.x * 100, look_ahead_point.y * 100, yaw_target, True)

            # elif self.state == "PATH_FOLLOWING":
            #     if not self.path: 
            #         self.state = "IDLE"
            #         continue # Bắt đầu vòng lặp tiếp theo ngay lập tức
                
                
            #     # if self.aruco_lost_time_s > EKF_ARUCO_TIMEOUT_S:
            #     #     self.log.emit(f"LỖI (PATH_FOLLOWING): Mất tín hiệu > {EKF_ARUCO_TIMEOUT_S:.1f}s. Dừng robot.")
            #     #     self.state = "IDLE"
            #     #     continue

            #     # =================================================================
            #     # === ĐIỀU KIỆN DỪNG RÕ RÀNG (FIXED) ===
            #     # =================================================================
            #     final_goal_position = self.path[-1]
            #     final_goal_yaw = self.path_following_fixed_yaw
            #     dist_error = math.hypot(final_goal_position.x - pos_to_use.x, final_goal_position.y - pos_to_use.y)
            #     angle_error = normalize_angle(final_goal_yaw - pos_to_use.theta)

            #     # # KIỂM TRA XEM ĐÃ ĐẾN GẦN ĐIỂM CUỐI CÙNG CHƯA
            #     # is_near_final_goal = dist_error < (self.goal_tolerance * 2) # Cho phép sai số lớn hơn một chút

            #     # KIỂM TRA XEM ĐÃ ĐI HẾT QUỸ ĐẠO CHƯA (index đã gần cuối)
            #     is_near_end_of_waypoints = self.path_following_index >= len(self.path) - 2 # Đã đến 2 điểm cuối cùng

            #     if is_near_end_of_waypoints  and dist_error <= DISTANCE_THRESHOLD and abs(angle_error) <= ANGLE_THRESHOLD:
            #         self.log.emit("Đã đến điểm đích cuối cùng! Chuyển về IDLE.")
            #         self.state = "IDLE"
            #         self.path = [] # Xóa đường đi cũ
            #         self.signal_send_complete_path_trajectory.emit()
            #         # Gửi lệnh dừng cuối cùng trước khi chuyển sang vòng lặp tiếp theo
            #         if self.connect_port_open and self.robot_serial:
            #             self.robot_serial.send_velocity_command(0.0, 0.0, 0.0)
            #         continue # Kết thúc vòng lặp này và bắt đầu vòng lặp mới ở trạng thái IDLE
                
            #     # =================================================================
            #     # === LOGIC ĐIỀU KHIỂN (NẾU CHƯA DỪNG) ===
            #     # =================================================================

            #     # BƯỚC 1: Cập nhật tiến trình (tìm điểm gần nhất trên quỹ đạo)
            #     closest_dist = float('inf')
            #     closest_idx = self.path_following_index
            #     # Giới hạn tìm kiếm trong một cửa sổ xung quanh index hiện tại để tối ưu
            #     search_start = self.path_following_index
            #     search_end = min(len(self.path), self.path_following_index + 50) 
                
            #     for i in range(search_start, search_end):
            #         dist = math.hypot(self.path[i].x - pos_to_use.x, self.path[i].y - pos_to_use.y)
            #         if dist < closest_dist:
            #             closest_dist = dist
            #             closest_idx = i
                
            #     self.path_following_index = closest_idx
                
            #     # BƯỚC 2: Tìm điểm nhìn trước (look-ahead point)
            #     look_ahead_point = self._find_interpolated_look_ahead_point(pos_to_use)
                
            #     # BƯỚC 3: TÍNH TOÁN LỆNH ĐIỀU KHIỂN
            #     move_angle = math.atan2(look_ahead_point.y - pos_to_use.y, look_ahead_point.x - pos_to_use.x)
                
            #     # Hướng mục tiêu mặc định là hướng di chuyển
            #     # Ép robot luôn giữ hướng cố định đã được lưu khi bắt đầu
            #     yaw_target = self.path_following_fixed_yaw
                
            #     current_target_speed = look_ahead_point.speed
            #     # Giảm tốc mạnh hơn khi ở rất gần đích
            #     if dist_error < self.look_ahead_distance * 3.5:
            #         speed_factor = max(0.05, dist_error / (self.look_ahead_distance * 3.5)) # Tốc độ tối thiểu 5%
            #         current_target_speed = min(current_target_speed, self.target_speed * speed_factor)
                    
            #     vx_d = current_target_speed * math.cos(move_angle)
            #     vy_d = current_target_speed * math.sin(move_angle)
            #     velocity_target = Velocity(vx=vx_d, vy=vy_d)
                
            #     command_velocity = smc_advanced_controller2(
            #         current=pos_to_use,
            #         position_target=look_ahead_point,
            #         velocity_target=velocity_target,
            #         yaw_target=yaw_target
            #     )
            #     self.new_pose_trajectory_for_plot.emit(look_ahead_point.x * 100, look_ahead_point.y * 100, yaw_target, True)
                                    
            elif self.state == "GOTO_GOAL":
                if not self.goal_position: self.state = "IDLE" # An toàn: nếu không có đích thì dừng
                # elif self.aruco_lost_time_s > EKF_ARUCO_TIMEOUT_S:
                #     self.log.emit(f"LỖI (GOTO_GOAL): Mất tín hiệu camera > {EKF_ARUCO_TIMEOUT_S:.1f}s. Dừng robot.")
                #     self.state = "IDLE"
                else:
                    # Logic đi tới đích của bạn được giữ nguyên
                    if not self.flag_temp: self.new_pose_trajectory_for_plot.emit(0,0,0,False); self.flag_temp=True
                    
                    dist = math.sqrt((self.goal_position.x - pos_to_use.x)**2 + (self.goal_position.y - pos_to_use.y)**2)
                    angle_err = normalize_angle(self.goal_position.theta - pos_to_use.theta)
                    
                    if dist <= DISTANCE_THRESHOLD and abs(angle_err) <= ANGLE_THRESHOLD:
                        self.log.emit("Đã đến điểm đích! Chuyển về IDLE."); self.state = "IDLE"
                        self.signal_send_complete_path_trajectory.emit()
                        
                        self.robot_serial.send_velocity_command(0.0, 0.0, 0.0)

                    else:
                        command_velocity = smc_advanced_controller2(
                                                        pos_to_use, 
                                                        self.goal_position,
                                                        Velocity(vx=0,vy=0), 
                                                        self.goal_position.theta, 
                                                        omega_d=0.0)
            # (Trạng thái IDLE không cần xử lý đặc biệt ở đây)

            # --- GỬI LỆNH CUỐI CÙNG ---
            if self.connect_port_open and self.robot_serial:               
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
        if self.log_file:
            self.log_file.close()
        self.finished.emit()
        self.log.emit("Thread đã kết thúc")