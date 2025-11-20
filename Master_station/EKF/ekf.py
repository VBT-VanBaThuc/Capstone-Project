import numpy as np
import time
from typing import Optional, Tuple, List
from dataclasses import dataclass

# Giữ lại các class tiện ích
@dataclass
class SensorData:
    timestamp: float
    data: np.ndarray

class Position: # <-- Thêm class này vào ekf.py để hàm get_position có thể trả về đúng kiểu
    def __init__(self, x: float = 0.0, y: float = 0.0, theta: float = 0.0):
        self.x, self.y, self.theta = x, y, theta
    def __str__(self):
        return f"Position(x={self.x:.3f}, y={self.y:.3f}, theta={self.theta:.3f})"
    
class MecanumEKF_Production:
    
    def __init__(self, 
                 initial_state: List[float],
                 initial_P: np.ndarray,
                 process_noise_params: dict,
                 sensor_noise_params: dict = None):
        self.x = np.array(initial_state).reshape(6, 1)
        self.P = np.array(initial_P)
        self.process_noise = process_noise_params
        if sensor_noise_params:
            self.sensor_noise = sensor_noise_params
        self.last_timestamp: Optional[float] = None
        
        # Ngưỡng validation
        self.VELOCITY_LIMIT = 5.0 # m/s
        self.OMEGA_LIMIT = 2 * np.pi # rad/s (~360 deg/s)

        assert self.x.shape == (6, 1)
        assert self.P.shape == (6, 6)
        
    def reset(self, new_state: List[float], new_P: np.ndarray, timestamp: Optional[float] = None):
        print("--- EKF RESET ---")
        self.x = np.array(new_state).reshape(6, 1)
        self.P = np.array(new_P)
        self.last_timestamp = timestamp # Reset timestamp để predict lại từ đầu
    
    def get_state(self) -> Tuple[float, float, float, float, float, float]:
        """Lấy ra trạng thái ước tính hiện tại dưới dạng một tuple."""
        return tuple(self.x.flatten())
    
    def get_position(self) -> 'Position':
        """
        Hàm tiện ích để trích xuất và trả về đối tượng Position từ vector trạng thái.
        """
        x, y, theta, _, _, _ = self.get_state()
        return Position(x, y, theta)
    
    def _normalize_angle(self, angle: float) -> float:
        return (angle + np.pi) % (2 * np.pi) - np.pi

    def _get_process_noise_matrix(self, dt: float) -> np.ndarray:
        dt2 = dt * dt
        dt3_over_2 = dt2 * dt / 2.0
        dt4_over_4 = dt2 * dt2 / 4.0
        sigma_a_xy = self.process_noise['acc']
        sigma_a_theta = self.process_noise['acc_angular']
        Q = np.zeros((6, 6))
        Q[0, 0] = Q[1, 1] = dt4_over_4 * sigma_a_xy**2
        Q[0, 3] = Q[1, 4] = Q[3, 0] = Q[4, 1] = dt3_over_2 * sigma_a_xy**2
        Q[3, 3] = Q[4, 4] = dt2 * sigma_a_xy**2
        Q[2, 2] = dt4_over_4 * sigma_a_theta**2
        Q[2, 5] = Q[5, 2] = dt3_over_2 * sigma_a_theta**2
        Q[5, 5] = dt2 * sigma_a_theta**2
        return Q
    
    def _motion_model(self, x: np.ndarray, dt: float) -> np.ndarray:
        _, _, theta, vx, vy, omega = x.flatten()
        x_new = np.zeros(6)
        if abs(omega) > 1e-6:
            sin_o_dt, cos_o_dt = np.sin(omega * dt), np.cos(omega * dt)
            dx_body = (vx * sin_o_dt - vy * (1 - cos_o_dt)) / omega
            dy_body = (vx * (1 - cos_o_dt) + vy * sin_o_dt) / omega
        else:
            dx_body, dy_body = vx * dt, vy * dt
        x_new[0] = x[0,0] + dx_body * np.cos(theta) - dy_body * np.sin(theta)
        x_new[1] = x[1,0] + dx_body * np.sin(theta) + dy_body * np.cos(theta)
        x_new[2] = self._normalize_angle(theta + omega * dt)
        x_new[3:6] = x[3:6].flatten()
        return x_new.reshape(6, 1)

    def _compute_jacobian_F(self, x: np.ndarray, dt: float) -> np.ndarray:
        _, _, theta, vx, vy, omega = x.flatten()
        F = np.eye(6)
        cos_theta, sin_theta = np.cos(theta), np.sin(theta)
        if abs(omega) < 1e-6:
            F[0, 2] = -vx * dt * sin_theta - vy * dt * cos_theta
            F[1, 2] =  vx * dt * cos_theta - vy * dt * sin_theta
            F[0, 3], F[0, 4] = dt * cos_theta, -dt * sin_theta
            F[1, 3], F[1, 4] = dt * sin_theta, dt * cos_theta
        else:
            o_dt, sin_o_dt, cos_o_dt = omega * dt, np.sin(omega*dt), np.cos(omega*dt)
            dx_body = (vx * sin_o_dt - vy * (1 - cos_o_dt)) / omega
            dy_body = (vx * (1 - cos_o_dt) + vy * sin_o_dt) / omega
            F[0, 2] = -dx_body * sin_theta - dy_body * cos_theta
            F[1, 2] =  dx_body * cos_theta - dy_body * sin_theta
            F[0, 3] = (sin_o_dt / omega) * cos_theta - ((1 - cos_o_dt) / omega) * sin_theta
            F[1, 3] = (sin_o_dt / omega) * sin_theta + ((1 - cos_o_dt) / omega) * cos_theta
            F[0, 4] = (-(1 - cos_o_dt) / omega) * cos_theta - (sin_o_dt / omega) * sin_theta
            F[1, 4] = (-(1 - cos_o_dt) / omega) * sin_theta + (sin_o_dt / omega) * cos_theta
            term1_dx = (vx*dt*cos_o_dt - vy*dt*sin_o_dt)/omega - (vx*sin_o_dt - vy*(1-cos_o_dt))/(omega**2)
            term1_dy = (vx*dt*sin_o_dt + vy*dt*cos_o_dt)/omega - (vx*(1-cos_o_dt) + vy*sin_o_dt)/(omega**2)
            F[0, 5] = term1_dx * cos_theta - term1_dy * sin_theta
            F[1, 5] = term1_dx * sin_theta + term1_dy * cos_theta
        F[2, 5] = dt
        return F
    
    def predict(self, timestamp: float):
        if self.last_timestamp is None: self.last_timestamp = timestamp; return
        dt = timestamp - self.last_timestamp
        if dt <= 0: 
            return
        self.last_timestamp = timestamp
        F = self._compute_jacobian_F(self.x, dt)
        Q = self._get_process_noise_matrix(dt)
        self.x = self._motion_model(self.x, dt)
        self.P = F @ self.P @ F.T + Q
    
    def update_imu(self, omega_measured: float, timestamp: float):
        # SUGGESTION 3: Input Validation
        if not np.isfinite(omega_measured) or abs(omega_measured) > self.OMEGA_LIMIT:
            print(f"Warning: Invalid IMU data skipped: omega={omega_measured:.2f}")
            return
        self.predict(timestamp)
        H = np.array([[0,0,0,0,0,1]]); z = np.array([[omega_measured]]); y = z - H @ self.x
        R = np.array([[self.sensor_noise['imu']**2]])
        S = H @ self.P @ H.T + R
        # SUGGESTION 2: Regularization
        K = self.P @ H.T @ np.linalg.inv(S + np.eye(S.shape[0]) * 1e-9)
        self.x += K @ y; 
        I = np.eye(6); 
        I_KH = I - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T
        self.P = 0.5 * (self.P + self.P.T)
    
    def update_encoder(self, vx_measured: float, vy_measured: float, timestamp: float):
        # SUGGESTION 3: Input Validation
        if not (np.isfinite(vx_measured) and np.isfinite(vy_measured)) or \
           abs(vx_measured) > self.VELOCITY_LIMIT or abs(vy_measured) > self.VELOCITY_LIMIT:
            print(f"Warning: Invalid Encoder data skipped: vx={vx_measured:.2f}, vy={vy_measured:.2f}")
            return
        self.predict(timestamp)
        H = np.array([[0,0,0,1,0,0],[0,0,0,0,1,0]]); z = np.array([[vx_measured],[vy_measured]]); y = z - H @ self.x
        R = np.eye(2) * self.sensor_noise['encoder']**2
        S = H @ self.P @ H.T + R
        # SUGGESTION 2: Regularization
        K = self.P @ H.T @ np.linalg.inv(S + np.eye(S.shape[0]) * 1e-9)
        self.x += K @ y; 
        I = np.eye(6); 
        I_KH = I - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T
        self.P = 0.5 * (self.P + self.P.T)
    
    def update_odometry(self, vx_measured: float, vy_measured: float, omega_measured: float, timestamp: float):
        """
        Cập nhật EKF bằng cả dữ liệu Encoder (vx, vy) và IMU (omega)
        đến cùng một lúc.
        """
        # --- Input Validation ---
        if not all(np.isfinite(v) for v in [vx_measured, vy_measured, omega_measured]):
            print(f"Warning: Invalid odometry data skipped (contains NaN/inf).")
            return
        if abs(vx_measured) > self.VELOCITY_LIMIT or abs(vy_measured) > self.VELOCITY_LIMIT:
            print(f"Warning: Invalid Encoder data skipped: vx={vx_measured:.2f}, vy={vy_measured:.2f}")
            return
        if abs(omega_measured) > self.OMEGA_LIMIT:
            print(f"Warning: Invalid IMU data skipped: omega={omega_measured:.2f}")
            return

        # --- EKF Update ---
        self.predict(timestamp) # Chỉ gọi predict MỘT LẦN

        H = np.array([
            [0, 0, 0, 1, 0, 0],
            [0, 0, 0, 0, 1, 0],
            [0, 0, 0, 0, 0, 1]
        ])
        
        z = np.array([[vx_measured], [vy_measured], [omega_measured]])
        y = z - H @ self.x
        
        R = np.diag([
            self.sensor_noise['encoder']**2, 
            self.sensor_noise['encoder']**2, 
            self.sensor_noise['imu']**2
        ])
        
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S + np.eye(S.shape[0]) * 1e-9)
        
        self.x += K @ y
        I = np.eye(6)
        # Sử dụng công thức Joseph Form ổn định hơn
        I_KH = I - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T
        self.P = 0.5 * (self.P + self.P.T)

    def update_aruco(self, x_measured: float, y_measured: float, theta_measured: float, timestamp: float):
        # SUGGESTION 3: Input Validation (bỏ qua check giới hạn vì ArUco là global pose)
        if not all(np.isfinite(v) for v in [x_measured, y_measured, theta_measured]):
            print(f"Warning: Invalid ArUco data skipped.")
            return
        self.predict(timestamp)
        H = np.array([[1,0,0,0,0,0],[0,1,0,0,0,0],[0,0,1,0,0,0]])
        z = np.array([[x_measured],[y_measured],[theta_measured]]); 
        y = z - H @ self.x
        y[2,0] = self._normalize_angle(y[2,0])
        R = np.diag([self.sensor_noise['aruco_pos']**2, self.sensor_noise['aruco_pos']**2, self.sensor_noise['aruco_angle']**2])
        S = H @ self.P @ H.T + R
        # SUGGESTION 2: Regularization
        K = self.P @ H.T @ np.linalg.inv(S + np.eye(S.shape[0]) * 1e-9)
        self.x += K @ y; 
        self.x[2,0] = self._normalize_angle(self.x[2,0]); 
        I = np.eye(6); 
        # self.P = (I-K@H)@self.P
        I_KH = I - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T
        self.P = 0.5 * (self.P + self.P.T)

    def update_pose(self, x_measured: float, y_measured: float, theta_measured: float, R: np.ndarray, timestamp: float):
        """
        Hàm update tổng quát cho một phép đo pose [x, y, theta] đầy đủ.
        Sử dụng mô hình tuyến tính h(x) = Hx.
        
        Args:
            x_measured, y_measured, theta_measured: Giá trị pose đã được tiền xử lý.
            R (np.ndarray): Ma trận hiệp phương sai nhiễu đo lường 3x3 cho phép đo này.
            timestamp (float): Thời gian của phép đo.
        """
        if not all(np.isfinite(v) for v in [x_measured, y_measured, theta_measured]):
            print(f"Warning: Invalid Pose data skipped.")
            return

        self.predict(timestamp)
        
        # Ma trận H cho phép đo pose [x, y, theta] luôn là thế này với vector trạng thái 6 chiều
        H = np.zeros((3, 6))
        H[0, 0] = 1
        H[1, 1] = 1
        H[2, 2] = 1

        z = np.array([[x_measured], [y_measured], [theta_measured]])
        
        y = z - H @ self.x
        y[2, 0] = self._normalize_angle(y[2, 0]) # Chuẩn hóa sai số góc

        # Phần còn lại giống hệt update_aruco, nhưng dùng R được truyền vào
        S = H @ self.P @ H.T + R # <-- Dùng R được truyền vào
        
        # ==================================================================
        # === BƯỚC LỌC NHIỄU MỚI: INNOVATION GATING ===
        # ==================================================================
        # Lấy phương sai của sai số góc yaw từ đường chéo của ma trận S
        # S[2, 2] là phương sai của y[2, 0] (sai số theta)
        yaw_innovation_variance = S[2, 2]
        
        # Tính độ lệch chuẩn
        yaw_std_dev = np.sqrt(yaw_innovation_variance)
        
        # Đặt ngưỡng. 3.0 là một giá trị phổ biến (tương ứng với 99.7% dữ liệu trong phân phối chuẩn)
        GATE_THRESHOLD_STD_DEV = 3.0 

        # Kiểm tra xem sai số góc có vượt ngưỡng không
        if abs(y[2, 0]) > GATE_THRESHOLD_STD_DEV * yaw_std_dev:
            # print(f"--- YAW OUTLIER DETECTED & REJECTED ---")
            # print(f"  Predicted Yaw: {np.degrees(self.x[2,0]):.2f} deg")
            # print(f"  Measured Yaw:  {np.degrees(theta_measured):.2f} deg")
            # print(f"  Innovation:    {np.degrees(y[2, 0]):.2f} deg")
            # print(f"  Gate Limit:    {np.degrees(GATE_THRESHOLD_STD_DEV * yaw_std_dev):.2f} deg")
            return # Bỏ qua hoàn toàn bước cập nhật này
        # ==================================================================

        K = self.P @ H.T @ np.linalg.inv(S + np.eye(S.shape[0]) * 1e-9)
        
        self.x += K @ y
        self.x[2, 0] = self._normalize_angle(self.x[2, 0])
        
        # Dùng công thức Joseph Form ổn định hơn
        I = np.eye(6)
        I_KH = I - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T
        self.P = 0.5 * (self.P + self.P.T)   
# # Ví dụ sử dụng với phiên bản Production và mô phỏng đã sửa lỗi
# if __name__ == "__main__":
#     initial_state = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
#     initial_P = np.diag([0.5, 0.5, np.deg2rad(10), 0.1, 0.1, np.deg2rad(5)])**2
#     process_noise = {'acc': 0.1, 'acc_angular': 0.1}
#     sensor_noise = {'imu': np.deg2rad(0.5), 'encoder': 0.02, 'aruco_pos': 0.05, 'aruco_angle': np.deg2rad(1.0)}
    
#     ekf = MecanumEKF_Production(initial_state, initial_P, process_noise, sensor_noise)
    
#     # SUGGESTION 1: Sửa lỗi mô phỏng bằng cách tách biệt true_state
#     true_state = np.array(initial_state).reshape(6, 1)
    
#     print("--- Chạy mô phỏng Production-Ready EKF ---")
#     sim_time = time.time()
#     ekf.last_timestamp = sim_time # Đồng bộ thời gian bắt đầu
    
#     # Giả lập robot chạy với vận tốc không đổi
#     true_vx, true_vy, true_omega = 0.5, 0.2, 0.3
#     dt = 0.02

#     for i in range(1, 251):
#         sim_time += dt
        
#         # 1. Cập nhật trạng thái thực tế
#         true_state[3:6] = np.array([[true_vx, true_vy, true_omega]]).T
#         true_state = ekf._motion_model(true_state, dt)

#         # 2. Tạo dữ liệu cảm biến từ trạng thái thực + nhiễu
#         # IMU (50Hz)
#         omega_meas = true_state[5, 0] + np.random.normal(0, sensor_noise['imu'])
#         ekf.update_imu(omega_meas, sim_time)
        
#         # Encoder (25Hz)
#         if i % 2 == 0:
#             vx_meas = true_state[3, 0] + np.random.normal(0, sensor_noise['encoder'])
#             vy_meas = true_state[4, 0] + np.random.normal(0, sensor_noise['encoder'])
#             ekf.update_encoder(vx_meas, vy_meas, sim_time)
#             # Giả lập lỗi cảm biến
#             if i == 100:
#                 print("\n--- INJECTING BAD ENCODER DATA ---")
#                 ekf.update_encoder(99.0, -99.0, sim_time + 0.001)

#         # ArUco (5Hz)
#         if i % 10 == 0:
#             x_meas = true_state[0, 0] + np.random.normal(0, sensor_noise['aruco_pos'])
#             y_meas = true_state[1, 0] + np.random.normal(0, sensor_noise['aruco_pos'])
#             theta_meas = true_state[2, 0] + np.random.normal(0, sensor_noise['aruco_angle'])
#             ekf.update_aruco(x_meas, y_meas, theta_meas, sim_time)

#         # Kidnapped Robot Test
#         if i == 150:
#             print(f"\n--- KIDNAPPING ROBOT at t={i*dt:.2f}s ---")
#             true_state[0:3] = np.array([[5.0], [5.0], [np.pi/2]]) # Teleport robot
#             # Bộ lọc vẫn chưa biết điều này
            
#         # Localization Recovery (Reset)
#         if i == 170:
#             # Giả sử hệ thống khác phát hiện robot đã bị lạc và cung cấp vị trí mới
#             print(f"--- GLOBAL LOCALIZATION RECOVERY at t={i*dt:.2f}s ---")
#             new_P = np.diag([0.1, 0.1, np.deg2rad(2), 0.5, 0.5, np.deg2rad(10)])**2
#             ekf.reset(true_state.flatten().tolist(), new_P, sim_time)

#         if i % 50 == 0:
#             x_est, y_est, th_est, _, _, _ = ekf.x.flatten()
#             x_true, y_true, th_true, _, _, _ = true_state.flatten()
#             error_pos = np.sqrt((x_est-x_true)**2 + (y_est-y_true)**2)
#             error_th = abs(ekf._normalize_angle(th_est - th_true))
#             print(f"t={i*dt:.2f}s | Est:({x_est:.2f},{y_est:.2f},{np.rad2deg(th_est):.1f}°) "
#                   f"| True:({x_true:.2f},{y_true:.2f},{np.rad2deg(th_true):.1f}°) "
#                   f"| Error: {error_pos*100:.1f}cm, {np.rad2deg(error_th):.1f}°")