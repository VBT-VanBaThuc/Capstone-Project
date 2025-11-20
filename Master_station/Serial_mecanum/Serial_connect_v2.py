import serial
import time
import math
import struct # Thư viện để làm việc với dữ liệu nhị phân
from typing import Optional, List
import numpy as np
# import matplotlib.pyplot as plt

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
                vx, vy, theta = struct.unpack('<fff', last_valid_payload)
                return (vx, vy, theta)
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



class SerialQThread(QThread):
    log = pyqtSignal(str)  # Dùng để gửi log ra ngoài (có thể dùng để hiển thị hoặc debug)
    finished = pyqtSignal()
    request_gui_data = pyqtSignal(str)

    new_pose_trajectory_for_plot = pyqtSignal(float, float, float, bool)
    trajectory_ref_for_plot = pyqtSignal(list)

    trajectory_finished = pyqtSignal()

    signal_list_COM_serial = pyqtSignal(list)
    signal_connect_com_success = pyqtSignal(bool)

    
    def __init__(self, port = "COM6", baudrate=115200, parent=None):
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
        self.flag_temp = True
        self.state = "IDLE"  # Các trạng thái: "IDLE", "TRACKING", "GOTO_GOAL"        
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
        

    
    def update_current_pose(self, pose_tuple):
        x_cm, y_cm, yaw_deg = pose_tuple
        self.pose_mutex.lock() # Khóa để ghi dữ liệu an toàn
        try:
            # Chuyển đổi sang mét và radian, hệ tọa độ chuẩn
            self.current_pos = Position(x_cm / 100.0, y_cm / 100.0, math.radians(yaw_deg))
            self.last_pose_update_time = time.time()
        finally:
            self.pose_mutex.unlock() # Luôn mở khóa

    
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
    


    # #=================== MỚI ==========================
    # @pyqtSlot(str)
    # def set_orientation_mode(self, mode: str):
    #     """Slot để thay đổi chế độ hướng từ GUI."""
    #     if mode in ["TANGENT", "FIXED"]:
    #         self.orientation_mode = mode
    #         self.log.emit(f"Chế độ hướng đã đổi thành: {mode}")

    # @pyqtSlot(float)
    # def set_fixed_yaw_target(self, angle_degrees: float):
    #     """Slot để thiết lập góc hướng cố định từ GUI (nhận vào độ)."""
    #     self.fixed_yaw_target = math.radians(angle_degrees)
    #     self.log.emit(f"Góc hướng cố định đã đặt: {angle_degrees:.1f} độ")
    #===================================================

    
    @pyqtSlot()
    def start_sending_trajectory(self):
        """Bắt đầu logic bám quỹ đạo."""
        self.log.emit("[SerialThread] Nhận lệnh bắt đầu gửi quỹ đạo.")
        # 1. Tạo quỹ đạo (đơn vị mét)
        CONTROL_FREQUENCY = 20
        TIME_PER_LAP = 16.5
        # Chuyển đổi sang mét cho bộ điều khiển
        self.path = generate_circular_path(0.8, 0.8, 0.8, int(CONTROL_FREQUENCY * TIME_PER_LAP), 1)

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

        # if angle_mode:
        #     self.orientation_mode = "TANGENT"
        # else:
        #     self.orientation_mode = "FIXED"
        self.orientation_mode = angle_mode
        self.state = current_mode
        print("state: ", self.state)

        # 1. Tạo quỹ đạo (đơn vị mét)
        CONTROL_FREQUENCY = 20
        TIME_PER_LAP = T
        # Chuyển đổi sang mét cho bộ điều khiển

        self.path = generate_circular_path(center_x/100 , center_y/100, R_circle/100, int(CONTROL_FREQUENCY * TIME_PER_LAP), 1)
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
            # Lấy vị trí hiện tại một cách an toàn
            self.pose_mutex.lock()
            pos_to_use = self.current_pos
            time_since_last_update = time.time() - self.last_pose_update_time
            self.pose_mutex.unlock()
            command_velocity = None # Khởi tạo lệnh vận tốc


            if not self.connect_port_open:
                time.sleep(0.5)
                continue

            # BỘ ĐIỀU PHỐI DỰA TRÊN TRẠNG THÁI #
            if self.state == "TRACKING":
                if pos_to_use and self.path:
                    if time_since_last_update > self.POSE_TIMEOUT:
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

                        if distance < 0.1:
                            self.waypoint_index +=1
                            continue


                        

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

                        # Tính vận tốc feedforward
                        prev_target_index = (self.waypoint_index - 1 + len(self.path)) % len(self.path)
                        prev_target = self.path[prev_target_index]

                        vx_d = (position_target.x - prev_target.x) / dt
                        vy_d = (position_target.y - prev_target.y) / dt
                        velocity_target = Velocity(vx=vx_d, vy=vy_d)
                                                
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
                if self.flag_temp:
                    self.flag_temp = False
                    self.new_pose_trajectory_for_plot.emit(0, 0, 0, False)

                if pos_to_use and self.goal_position:
                    if time_since_last_update > self.POSE_TIMEOUT:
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
                            command_velocity = smc_advanced_controller(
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