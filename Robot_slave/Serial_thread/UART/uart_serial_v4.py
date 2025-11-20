import serial
import time
import numpy as np
import matplotlib.pyplot as plt
import struct
# import threading
# import queue
import cv2

# from Camera.camera_manager import CameraManager
# from Stereo_Rectification.detect_pose_box_v2 import cal_disparity
# from ArUco.detect_ArUno import Detect_pose_ArUco

from Camera_thread.Camera.camera_manager import CameraManager
from Camera_thread.detect_pose_box.detect_pose_box_v2 import cal_disparity
from Camera_thread.Aruco_detect.detect_ArUno import Detect_pose_ArUco
#protocol: [Start][địa chỉ][lenh v(t)][data v(t)]

# def trajecotry_arm(v_max, a_max, p0, pf):
#     v_array = np.array([])
#     s_array = np.array([])
#     if(p0 != pf):
#         if (p0 >pf):
#             v_max = -v_max
#             a_max = -a_max

#         t1 = float(v_max/a_max)
#         tf = float(t1 - ((p0 - pf))/v_max)
#         t2 = tf - t1
#         delta_t = 0.02

#         a3 = -(p0 - pf + v_max*(tf - t1/2))/((t2 - tf)*(t2 - tf))
#         b3 = v_max - 2*a3*t2
#         c3 = pf - b3*tf - a3*tf*tf

#         S1 = (a_max/2)*t1*t1 + p0
#         S2 = v_max*t2 + (p0 - (v_max/2)*t1)
#         S3 = a3*tf*tf + b3*tf + c3

#         V1 = a_max*t1
#         V2 = v_max
#         V3 = 0

#         t_real = np.sqrt((np.abs(p0 - pf))/(np.abs(a_max)/2))
#         if (t_real <= t1):           #kiểm tra trường hợp p0-pf  có đạt tới v_max hay không
#             t1 = t_real
#             tf = 2*t_real
#             t2 = 0

#             V1 = a_max*t1
#             V2 = V1
#             V3 = 0
#             v_max = a_max*t1

#             a3 = -(p0 - pf + v_max*(tf - t1/2))/((t2 - tf)*(t2 - tf))
#             b3 = v_max - 2*a3*t2
#             c3 = pf - b3*tf - a3*tf*tf

#         print(t1)
#         print(t2)
#         print(tf)

#         for t in np.arange(0, tf, delta_t):
#             if t <= t1:
#                 v_tmp = a_max*t
#                 s_tmp = (a_max/2)*t*t + p0

#             elif t>t1 and t<=t2:
#                 v_tmp = v_max
#                 s_tmp = v_max*t + (p0 - (v_max/2)*t1)

#             elif t> t2 and t<=tf :
#                 v_tmp = 2*a3*t + b3
#                 s_tmp = a3*t*t + b3*t + c3

#             v_array = np.append(v_array, v_tmp)
#             s_array = np.append(s_array, s_tmp)
            
#         v_array = np.append(v_array, V3)
#         s_array = np.append(s_array, S3)

#     else:
#         v_array = np.append(v_array, 0)
#         s_array = np.append(s_array, p0)
  
#     return s_array, v_array # t_s1, t_s2, t_s3

class Arm_Robot_Serial:
    def __init__(self, port, baudrate):
        self.ser = serial.Serial(port, baudrate, timeout=0.1)
        # time.sleep(2)
        self.theta5 = 0.0
        self.aruco_object = Detect_pose_ArUco()
        # self.ser = 0

    def close(self):
        self.ser.close()
    


    def trajectory_arm(self, v_max, a_max, p0, pf):
        s_array = []
        v_array = []
        delta = 0.02

        if p0 != pf:
            if p0 > pf:
                v_max = -v_max
                a_max = -a_max
            
            t1 = v_max/a_max
            t2 = (pf - p0)/v_max
            tf = t1 + t2
            a3 = v_max/(2*(t2 - tf))

            if t1 > t2:
                t1 = np.sqrt((pf - p0)/a_max)
                t2 = t1
                tf = 2*t1

                a3 = -a_max/2
            
            b3 = -2*a3*tf
            c3 = pf - a3*tf*tf - b3*tf

            for t in np.arange(0, tf, delta):
                if t <= t1:
                    s = (a_max/2)*t*t + p0
                    v = a_max*t

                elif t1< t <= t2:
                    s = v_max*t + (p0 - (v_max/2)*t1)
                    v = v_max
                elif t2 < t <= tf:
                    s = a3*t*t + b3*t + c3
                    v = 2*a3*t + b3

                s_array.append(s)
                v_array.append(v)

            S3 = a3*tf*tf + b3*tf + c3
            s_array.append(S3)
            v_array.append(0)

        else:
            v_array.append(0)
            s_array.append(p0)
        
        # print("tf = ", tf)
        return np.array(s_array), np.array(v_array)
    
    def plan_3d_linear_trajectory(self, p0_3d, pf_3d, v_max, a_max):
        """
        Quy hoạch quỹ đạo thẳng trong không gian 3D với vận tốc hình thang.

        Args:
            p0_3d (np.array): Điểm bắt đầu 3D [x, y, z].
            pf_3d (np.array): Điểm kết thúc 3D [x, y, z].
            v_max (float): Vận tốc tối đa trên đường đi.
            a_max (float): Gia tốc tối đa trên đường đi.

        Returns:
            np.array: Mảng các điểm 3D của quỹ đạo.
        """
        p0_3d = np.array(p0_3d)
        pf_3d = np.array(pf_3d)

        # Bước 1: Mô tả đường đi
        direction_vector = pf_3d - p0_3d
        total_distance = np.linalg.norm(direction_vector)

        # Nếu điểm đầu và cuối trùng nhau, trả về chính điểm đó
        if total_distance < 1e-6:
            return np.array([p0_3d]), None, None, False

        unit_vector = direction_vector / total_distance

        # Bước 2: Dùng hàm 1D để quy hoạch quãng đường s từ 0 đến L
        s_array, v_array = self.trajectory_arm(v_max, a_max, 0, total_distance)

        # Bước 3: Kết hợp để tạo quỹ đạo 3D
        # Dùng broadcasting của numpy để tính toán nhanh
        # s_array[:, np.newaxis] biến mảng (n,) thành (n, 1)
        # Khi nhân với vector (3,), kết quả sẽ là mảng (n, 3)
        trajectory_3d = p0_3d + s_array[:, np.newaxis] * unit_vector
        
        return trajectory_3d, s_array, v_array, True

        

            






    # print('abc')
    def cal_checksum(self, data):
        return sum(data)& 0xFF

    def send_data(self, addr, type_data, data): #frame truyền có dạng: Start_byte| Address_stm32 | CMD | data (60float)
        start_byte = 0xAA  
        end_byte = 0x55

        byte_array = struct.pack('20f', *data)

        data_frame = bytearray([start_byte, addr, type_data]) + byte_array
        checksum_byte = self.cal_checksum(data_frame)

        data_frame.append(checksum_byte) 
        data_frame.append(end_byte)
        # print("size data_group: ", len(data_frame))
        
        self.ser.write(data_frame)
        print("Sent:", data_frame.hex())

    def receive_data(self):
        start_time = time.time()
        while True:
            if self.ser.in_waiting > 0:  # Kiểm tra có dữ liệu trong buffer không
                response = self.ser.read(self.ser.in_waiting).decode(errors='ignore').strip()
                return response  # Nhận dữ liệu ngay khi có
            if time.time() - start_time > 0.01:  # Timeout 100ms
                return "TIMEOUT"



    def receive_fastv2(self):
        start_time = time.time()
        received_data = b""
        
        while time.time() - start_time < 5:  # Timeout 5s
            if self.ser.in_waiting > 0:
                received_data += self.ser.read(self.ser.in_waiting)  # Đọc hết buffer hiện có
                
                if b'\n' in received_data:  # Đợi đến khi nhận đủ dữ liệu
                    return received_data.decode().strip()
        
        return "TIMEOUT"



    def receive_fastv3(self):
        self.ser.timeout = 0.01  # Thiết lập timeout trực tiếp trên serial
        data = self.ser.read_until(b'\n')  # Đọc đến khi gặp '\n' hoặc timeout
        return data.decode().strip() if data else "TIMEOUT"




    def read_uart_text(self):
        while True:
            data = self.ser.readline()  # Đọc đến khi gặp '\n'
            if data:
                decoded_data = data.decode('utf-8')
                print(decoded_data)
                return decoded_data
            
    def forward_kinematic(self, theta1, theta2, theta3, theta4 = 0.0):
        """
        Return: 
        - T_ee (4x4)

        """
        a1 = 0
        a2 = 140
        a3 = 27.5
        d2 = 140
        d3 = 140
        d4 = 40
        d3y = 0
        theta1 = np.radians(theta1)
        theta2 = np.radians(theta2)
        theta3 = np.radians(theta3)
        theta4 = np.radians(theta4)

        # if(theta2 < -12) or (theta2 > 132.6):
        #     print("theta2  vuot pham vi")
        # if(theta3 < 56.72) or (theta3 > 195.86):
        #     print("theta3 vượt quá phạm vi")

        # if np.abs(theta3 - theta2) < 41:
        #     print("theta3- theta2 < 41")
        # elif np.abs(theta3 - theta2) > 141:
        #     print("theta3- theta2 < 41")
        

        # T0 = np.array([[1,    0,      0,     0],  
        #               [0,    1,     0,     0], 
        #               [0,    0,      1,     0],
        #               [0,    0,     0,      1]])

        # T1 = np.array([[np.cos(theta1),                     -np.sin(theta1),           0,   0],  
        #                [np.sin(theta1),                      np.cos(theta1),           0,   0], 
        #                [            0,                               0,                1,   0],            
        #                [            0,                               0,                0,   1]])
        # T2 = np.array([[1,    0,      0,     a1],  
        #               [0,    0,     -1,     0], 
        #               [0,    1,      0,     a2],
        #               [0,    0,     0,      1]])
        
        # T3 = np.array([[np.cos(theta2),                     -np.sin(theta2),           0,   d2*np.cos(theta2)],  
        #                [np.sin(theta2),                      np.cos(theta2),           0,   d2*np.sin(theta2)], 
        #                [            0,                               0,                1,       0],            
        #                [            0,                               0,                0,       1]])
    
        # T4 = np.array([[-np.cos(theta2-theta3),                     -np.sin(theta2-theta3),           0,   -d3*np.cos(theta2-theta3)],  
        #                [np.sin(theta2-theta3),                      -np.cos(theta2-theta3),           0,   d3*np.sin(theta2-theta3)], 
        #                [            0,                               0,                1,       0],            
        #                [            0,                               0,                0,       1]])
        
        # Rx = np.array([[np.cos(np.pi-theta3),    -np.sin(np.pi-theta3) ,      0,     0],  
        #               [np.sin(np.pi-theta3),    np.cos(np.pi-theta3),     0,     0], 
        #               [0,    0,      1,     0],
        #               [0,    0,     0,      1]])
        
        # Ry= np.array([[1,    0,      0,     0],  
        #               [0,    0,     -1,     0], 
        #               [0,    1,      0,     0],
        #               [0,    0,     0,      1]])

        # P = np.array([[1,    0,      0,     a3],  
        #               [0,    1,     0,     0], 
        #               [0,    0,      1,     d3y],
        #               [0,    0,     0,      1]])
        
        T0 = np.array([[1,    0,      0,     0],  
                    [0,    1,     0,     0], 
                    [0,    0,      1,     0],
                    [0,    0,     0,      1]])
        T1 = np.array([[np.cos(theta1),   0,    np.sin(theta1),   0],  
                        [np.sin(theta1),   0,    -np.cos(theta1),    0], 
                        [0,                1,           0,   140],
                        [0, 0, 0, 1]])
        
        T2 = np.array([[np.cos(theta2),   -np.sin(theta2),    0,   140*np.cos(theta2)],
                        [np.sin(theta2),   np.cos(theta2),     0,   140*np.sin(theta2)],
                        [0,            0,               1,   0],
                        [0, 0, 0, 1]])
        
        T3 = np.array([[-np.cos(theta2-theta3),  -np.sin(theta2-theta3),     0,     -140*np.cos(theta2-theta3)],
                    [np.sin(theta2-theta3),  -np.cos(theta2-theta3),     0,      140*np.sin(theta2-theta3)],
                            [0,                   0,               1,               0],
                            [0,                   0,               0,               1]])
        
        T4 = np.array([[np.cos(np.pi-theta3),     0,   np.sin(np.pi-theta3),  27.5*np.cos(np.pi-theta3)],
                [np.sin(np.pi-theta3),  0,   -np.cos(np.pi-theta3), 27.5*np.sin(np.pi-theta3)],
                [0,   1,   0,   0],
                [0,   0,   0,   1]])
        T5 = np.array([[np.cos(theta4), -np.sin(theta4), 0, -12.5],
                    [np.sin(theta4), np.cos(theta4), 0, 0],
                    [0, 0, 1, 0],
                    [0, 0, 0, 1]])
        T_base2ee = T0 @ T1 @ T2 @ T3 @ T4@ T5
        return T_base2ee

    def inverse_kinematic(self, x, y,z, yaw = 0.0):
        """
        Return: 
        - theta1, theta2, theta3, theta4
        """


        l1 = 140
        l2 = 0
        l3 = 40
        l4 = 140
        l5 = 140
        l6 = 40
        l7 = 140
        l8 = 15 # 27.5

        x_offset = -15
        y_offset = 0
        z_offset = 80
        yaw = np.radians(yaw)



        q1 = np.arctan2(y,x)
        q4 = q1 - yaw

        # print("q1: ", np.degrees(q1))
        # print("q4: ", np.degrees(q4))

        r = np.sqrt(x*x + y*y)

        # Q2:
        T1 = np.array([[1,     0,     -l2],
            [0,       1,     -l1],
            [0,       0,       1]])
        point_tmp = np.array([[r - l8], [z], [1]])

        T_tmp = T1@point_tmp

        u = T_tmp[0].item()
        v = T_tmp[1].item()

        s47 = np.sqrt(u*u + v*v)

        a1 = np.arccos((l4*l4 + s47*s47 - l7*l7)/(2*l4*s47))

        q2 =  a1 + np.arctan2(v,u)

        # rad2deg(q2)=

        a2 = np.arccos((l4*l4 + l7*l7 - s47*s47 )/(2*l4*l7))

    
        
        q3 = np.degrees(q2+ a2)
        q2 = np.degrees(q2)
        q1 = np.degrees(q1)
        q4 = np.degrees(q4)
        return q1, q2, q3, q4

    # def formard_kinematic_v2(theta1, theta2, theta3, theta4, theta5):
    #     T0 = np.array([[1,    0,      0,     0],  
    #                   [0,    1,     0,     0], 
    #                   [0,    0,      1,     0],
    #                   [0,    0,     0,      1]])
    #     T1 = np.array([[np.cos(theta1),   0,    np.sin(theta1),   0],  
    #                     [np.sin(theta1),   0,    -np.cos(theta1),    0], 
    #                     [0,                1,           0,   140],
    #                     [0, 0, 0, 1]])
        
    #     T2 = np.array([[np.cos(theta2),   -np.sin(theta2),    0,   140*np.cos(theta2)],
    #                     [np.sin(theta2),   np.cos(theta2),     0,   140*np.sin(theta2)],
    #                     [0,            0,               1,   0],
    #                     [0, 0, 0, 1]])
        
    #     T3 = np.array([[-np.cos(theta2-theta3),  -np.sin(theta2-theta3),     0,     -140*np.cos(theta2-theta3)],
    #                 [np.sin(theta2-theta3),  -np.cos(theta2-theta3),     0,      140*np.sin(theta2-theta3)],
    #                         [0,                   0,               1,               0],
    #                         [0,                   0,               0,               1]])
        
    #     T4 = np.array([[np.cos(np.pi-theta3),     0,   np.sin(np.pi-theta3),  27.5*np.cos(np.pi-theta3)],
    #             [np.sin(np.pi-theta3),  0,   -np.cos(np.pi-theta3), 27.5*np.sin(np.pi-theta3)],
    #             [0,   1,   0,   0],
    #             [0,   0,   0,   1]])

    def check_workspace(self, Px, Py, Pz): #XÉt đường kính so với khoảng cách của P  tới tâm mỗi mặt cầu
        centers = np.array([[0, 0],[-9.1681, 10.58], [13.795, 2.3873], [0,0], [13.8379, -2.1242], [-7.223, -11.9889]]);  #Tọa độ tâm (x, z)
        radii = np.array([9.66, 14, 14, 26.46, 14, 14]);   #Bán kính
        angles = np.array([[-51.2334,61.0907], [-8.7253, 9.8196], [48.0007, 130.9099], [-27.8181, 28.909], [-121.0621, -46.9091], [-8.7421, 18.5635]]); #Góc quét
        
        theta_P = np.arctan2(Py, Px)

        R_z = np.array([[np.cos(theta_P), -np.sin(theta_P), 0],
                        [np.sin(theta_P), np.cos(theta_P), 0],
                        [0               ,      0       ,1]])
        y0=0

        count = 0

        for i in range(centers[1].size):
            x0 = centers[i, 1]
            z0 = centers[i, 2]
            r = radii[i]

            I = np.array([x0], [y0], [z0])
            I_cir_theta = R_z@I

            d = np.sqrt((Px - I_cir_theta[0])^2 + (Py- I_cir_theta[1])^2 + (Pz - I_cir_theta[2])^2)

            if (i==1) or (i==2) or (i==6):
                if (d>r):
                    count+=1
                    continue

            else:
                if(d<r):
                    count+=1
                    continue

        if(count == 6):
            print(f'Điểm P({Px}, {Py}, {Pz}) nằm TRONG workspace')
            return True
        else:
            print(f'Điểm P({Px}, {Py}, {Pz}) nằm NGOÀI workspace')
            return False
        
    

    def convert_T_target_gripper(self, x, y, z, yaw):
        yaw = np.radians(yaw)
        # z_axis = np.array([0, 0, -1])
        # x_axis = np.array([np.cos(yaw), np.sin(yaw), 0])
        # y_axis = np.cross(z_axis, x_axis)  # tích có hướng



        # # Tạo ma trận xoay từ 3 trục
        # R_target =  np.array([x_axis, y_axis, z_axis])
        # # Tạo ma trận biến đổi đồng nhất hoàn chỉnh cho gripper
        # T_target_gripper = np.eye(4)
        # T_target_gripper[0:3, 0:3] = R_target.T
        # T_target_gripper[0:3, 3] = np.array([x, y, z])


        # Vector trục
        z_axis = np.array([0, 0, -1])
        x_axis = np.array([np.cos(yaw), np.sin(yaw), 0])
        y_axis = np.cross(z_axis, x_axis)  # y = z x x để đảm bảo hệ tọa độ thuận

        # Ma trận quay
        R_target = np.column_stack((x_axis, y_axis, z_axis))

        # Ma trận đồng nhất 4x4
        T_target_gripper = np.eye(4)
        T_target_gripper[:3, :3] = R_target
        T_target_gripper[:3, 3] = [x, y, z]
        return T_target_gripper
            
    def offset_gripper(self, point_target_gripper, theta5 =0, select_TCP = False): #góc yaw (radian)
        """
        Tính vị trí end-effector (EE) cần đạt để gripper chạm đúng điểm đích.

        Parameters:
        - x_target, y_target, z_target: Tọa độ mục tiêu của gripper (mm) trong hệ base
        - select_TCP = False : TCP ảo ở giữa gripper
        - select_TCP = True: TCP trên ngón tay gripper vật lý

        Returns:
        - x_ee, y_ee, z_ee: Vị trí EE tương ứng trong hệ base (mm)

        Ghi chú:
        Gripper gắn lệch so với EE: lùi 15mm theo trục X_EE, tiến 80mm theo Z_EE.
        Hàm này tính toán vị trí EE bằng cách đảo ngược offset đó.
        """
        print("theta5 = ", theta5)
        x_target_gripper, y_target_gripper, z_target_gripper, yaw = point_target_gripper
        # print(f"point_target_gripper: x = {x_target_gripper}, y = {y_target_gripper}, z = {z_target_gripper}" )
        
        if not select_TCP:
            # yaw_z = np.arctan2(y_target_gripper, x_target_gripper)

            # R_z = np.array([[np.cos(yaw_z), -np.sin(yaw_z), 0],
            #                 [np.sin(yaw_z), np.cos(yaw_z), 0],
            #                 [0,                 0,         1]])        #Z_ee ngược với Z_base
            


            # T_ee2gripper = np.array([[1, 0, 0, -15],
            #                         [0, 1, 0, 0],
            #                         [0, 0, 1, -80],
            #                         [0, 0, 0 ,1]])
            
            # T_target_gripper = np.array([[1, 0, 0, x_target_gripper],
            #                             [0, 1, 0, y_target_gripper],
            #                             [0, 0, 1, z_target_gripper],
            #                             [0, 0, 0 ,1]])
            # T_target_gripper[:3, :3] = R_z
            
            # T_target_ee = T_target_gripper @ np.linalg.inv(T_ee2gripper)
            # P_ee_target = T_target_ee[:3, 3].flatten()

            # yaw = np.arctan2(T_target_ee[1,0], T_target_ee[0,0])
            # return [P_ee_target[0], P_ee_target[1], P_ee_target[2], yaw]


            T_offset = np.eye(4)
            T_offset[2, 3] = 100.0
            # T_offset[0, 3] = 10.0


        else:


            Rx_offset = np.array([[1, 0, 0, 0],
                                    [0, np.cos(-np.pi/2), -np.sin(-np.pi/2), 0],
                                    [0, np.sin(-np.pi/2), np.cos(-np.pi/2), 0],
                                    [0, 0, 0, 1]], dtype= float)
            Rz_offset = np.array([[np.cos(theta5 - np.pi/2), -np.sin(theta5 - np.pi/2), 0, 0],
                        [np.sin(theta5 - np.pi/2), np.cos(theta5- np.pi/2), 0 ,0],
                        [0, 0, 1, 0],
                        [0, 0, 0, 1]], dtype= float)
            
            P_offset = np.array([[1, 0, 0, 17.5],
                                [0, 1, 0, 0],
                                [0, 0, 1, 40],
                                [0, 0, 0, 1]], dtype= float)
            
            Rx_local = np.array([[1, 0, 0],
                                [0, np.cos(np.pi/2), -np.sin(np.pi/2)],
                                [0, np.sin(np.pi/2), np.cos(np.pi/2)]], dtype= float)
            
            angle = -theta5 + np.pi/2
            Rz_local = np.array([[np.cos(angle), -np.sin(angle), 0],
                                [np.sin(angle), np.cos(angle), 0],
                                [0, 0, 1]],dtype= float)
            
            T7 = np.array([[1, 0, 0, 80],
                        [0, 1, 0, 0],
                        [0, 0, 1, 0],
                        [0, 0, 0, 1]], dtype= float
                        )
            T7[:3, :3] = (Rz_local @ Rx_local)
            T_offset = (P_offset @ Rx_offset @ Rz_offset) @ T7

            # print("T_offset = ", T_offset)
            # print("R: ", Rz_local @ Rx_local)
            # print("T7 = ", T7)

            # T_target_gripper = self.convert_T_target_gripper(x_target_gripper, y_target_gripper, z_target_gripper, yaw )
            # print("T_target_gripper = ", T_target_gripper)

            # Tee = T_target_gripper @ np.linalg.inv(T_offset)
            # yaw = np.arctan2(Tee[1,0], Tee[0,0])

        T_target_gripper = self.convert_T_target_gripper(x_target_gripper, y_target_gripper, z_target_gripper, yaw)
        Tee = T_target_gripper @ np.linalg.inv(T_offset)
        yaw = np.arctan2(Tee[1,0], Tee[0,0])

        # print("Tee = ",Tee)
        # print("yaw: ", np.degrees(yaw))

        return [Tee[0,3], Tee[1,3], Tee[2,3], np.degrees(yaw)]




        

    def group_data(self, data1, data2, data3):
        t_path = data1.copy()
        t_path = np.append(t_path, data2)
        t_path = np.append(t_path, data3)

    def recive_angle(self):
        # ser = serial.Serial('COMx', 115200)  # Chỉnh cổng COM đúng
        while True:
            if self.ser.read(1) == b'\xAA':  # Đợi byte bắt đầu (0xAA)
                data = self.ser.read(12)  # Đọc tiếp 12 byte dữ liệu
                if len(data) == 12:
                    f1, f2, f3 = struct.unpack('fff', data)
                    print(f"Received: {f1}, {f2}, {f3}")
                    break
        return f1, f2, f3



    def receive_packet(self, mode):
        if mode:
            header = b'\xAA' # góc cuối của bộ 20 giá trị
        else:
            header = b'\xA5' # góc theo thời gian (chưa đến giá trị cuối)

        # print("header: ", header)
        while True:
            byte = self.ser.read(1)  # Đọc từng byte
            if byte == header:  # Tìm thấy header 0xAA hoặc 0xA5
                data = self.ser.read(16)  # Đọc tiếp 12 byte còn lại
                if len(data) == 16:
                    f1, f2, f3, f4 = struct.unpack('<ffff', data)  # Giải mã 3 số float
                    # print(f"Received: f1={f1:.3f}, f2={f2:.3f}, f3={f3:.3f}, f4 = {f4:.3f}")
                    f1 *= (12/55)
                    f2 *= (12/55)
                    f3 *= (12/55)
                    

                    return f1, f2, f3, f4
                else:
                    print(f"Received incomplete data: {len(data)} bytes")
            # else:
            #     print("Waiting for header...")  # Nếu chưa có header, tiếp tục chờ

        # return f1, f2, f3

    def convert_frame_data(self, s_array, size_data_max, size_packet ):
        data_S_group = np.zeros((int(size_data_max/size_packet) + 2, size_packet))
        # print(data_S_group)
        

        for i in range(int(s_array.size/size_packet)):
            data_S = np.array([])
        
            data_S = s_array[(i*size_packet):(i+1)*size_packet]
            # print("asdasd", i)
            # print(data_S1)
            data_S_group[i] = data_S

        data_S = np.zeros(size_packet)
        for i in range(int(s_array.size %size_packet )):
            data_S[i] = s_array[((s_array.size//size_packet)*size_packet)+i]
        
        for i in range((size_packet - int(s_array.size %size_packet ))):
            data_S[int(s_array.size %size_packet )+i] = s_array[s_array.size - 1]

        data_S_group[int(s_array.size/size_packet)] = data_S
        
        print((int(size_data_max/size_packet) + 2) - (int(s_array.size/size_packet ) +1) )

        for i in range ((int(size_data_max/size_packet) + 2) - (int(s_array.size/size_packet )+1) ):
            data_S = np.zeros(size_packet)
            data_S[0] = s_array[s_array.size - 1]
            data_S_group[int(s_array.size/size_packet)+1+i] = data_S
        # print(data_S_group)
        return data_S_group

    def read_angle_robot(self):  #start_byte| addr| CMD| check_sum| end_byte
        size_packet = 5


        addr_stm32 = 0x01
        start_byte = 0xAA

        CMD_read_angle = 0xB0
        end_byte = 0x55

        data = np.zeros(size_packet*4)

        byte_array = struct.pack('20f', *data)

        data_frame = bytearray([start_byte, addr_stm32, CMD_read_angle]) + byte_array
        checksum_byte = self.cal_checksum(data_frame)

        data_frame.append(checksum_byte) 
        data_frame.append(end_byte)
        # print(data_frame.hex())
        self.ser.write(data_frame)

        theta1, theta2, theta3, theta4 = self.receive_packet(True)
        # theta1 *= (12/55)
        # theta2 *= (12/55)
        # theta3 *= (12/55)

        return theta1, theta2, theta3, theta4

    def Control_Servo(self, select_servo, angle_servo):
        """
        Điều khiển các chế độ của servo.

        select_servo = 0:  Servo đóng/mở gripper.
        select_servo = 1:  Servo chuyển mode camera.
        select_servo = 2:  Servo điều khiển hướng của gripper. 
        """
        size_packet = 5

        addr_stm32 = 0x01
        start_byte = 0xAA

        CMD_read_angle = 0xC0 | (1<<select_servo)
        end_byte = 0x55
        

        data = np.zeros(20)
        data[0] = angle_servo

        byte_array = struct.pack('20f', *data)

        data_frame = bytearray([start_byte, addr_stm32, CMD_read_angle]) + byte_array
        checksum_byte = self.cal_checksum(data_frame)

        data_frame.append(checksum_byte) 
        data_frame.append(end_byte)
        # print(data_frame.hex())
        self.ser.write(data_frame)

        while(True):
            response = self.receive_fastv2() # Đợi phản hồi 100ms
            # print(response)
            if response == "OK_servo":
                # print("STM32: Xong bước, gửi tiếp!")
                return True
                # break  # Gửi bước tiếp theo ngay lập tức
    def pad_arrays(self, *arrays):
        # Tìm chiều dài lớn nhất
        max_len = max(len(arr) for arr in arrays)
        
        result = []
        for arr in arrays:
            arr = np.array(arr)
            pad_size = max_len - len(arr)
            if pad_size > 0:
                # Lặp lại giá trị cuối cùng pad_size lần
                arr = np.concatenate([arr, np.full(pad_size, arr[-1])])
            result.append(arr)
        return result

    def move_line_trajectory(self, point0, pointf, theta5 = 0.0):
        self.size_packet = 5
        x0, y0, z0, yaw0 = point0
        xf, yf, zf, yawf = pointf
        v_max = 200
        a_max = 200


        # sx_array, vx_array = self.trajectory_arm(500, 500, x0, xf)   #mm/s
        # sy_array, vy_array = self.trajectory_arm(500, 500, y0, yf)
        # sz_array, vz_array = self.trajectory_arm(500, 500, z0, zf)
        # syaw_array, vyaw_array = self.trajectory_arm(50, 50, yaw0, yawf)
        path_3d, path_1d, velocity_1d, success = self.plan_3d_linear_trajectory(point0[:3], pointf[:3], v_max, a_max)
        

        if success:
            total_distance = np.linalg.norm(np.array(pointf[:3]) - np.array(point0[:3]))
            syaw_array = np.zeros_like(path_1d) 
            syaw_array = yaw0 + (path_1d/total_distance)*(yawf - yaw0)
            size_data_max = len(path_3d)
        else:
            theta1, theta2, theta3, theta4 = self.move_joint_trajectory(point0, pointf)
            return theta1, theta2, theta3, theta4, True
       
        # print("syaw_array", syaw_array)
        


        # size_data_max = max(sx_array.size, sy_array.size, sz_array.size, syaw_array.size)
        # _, syaw_array = self.pad_arrays(path_1d, syaw_array)
        # print("sx_array: ", sx_array)
        # print("sy_array: ", sy_array)
        # print("sz_array: ", sz_array)
        # print("syaw_array: ", syaw_array)


        theta1 = np.zeros(size_data_max)
        theta2 = np.zeros(size_data_max)
        theta3 = np.zeros(size_data_max)
        theta4 = np.zeros(size_data_max)

        for i in range(size_data_max):
            theta1[i], theta2[i], theta3[i], theta4[i] = self.inverse_kinematic(path_3d[i,0], path_3d[i,1], path_3d[i,2], syaw_array[i])

        step_resolution = 16
        step_resolution = float(1.8/step_resolution)
        theta1 = ((np.asarray(theta1))*(55.0/12.0))/(step_resolution)
        # theta2 = ((np.asarray(theta2))*(55.0/12.0))/(step_resolution)
        # theta3 = ((np.asarray(theta3))*(55.0/12.0))/(step_resolution)
        # theta4 = np.asarray(theta4, dtype= float)

        # theta1 = ((np.asarray(theta1))*(55.0/12.0))/(step_resolution)
        theta2 = ((np.asarray(theta2))*(55.0/12.0))
        theta3 = ((np.asarray(theta3))*(55.0/12.0))
        theta4 = np.asarray(theta4, dtype= float)
        print("theta1: ", theta1)
        print("theta2: ", theta2)
        print("theta3: ", theta3)
        print("theta4: ", theta4)

        print(f"len(theta1) = {len(theta1)}, len(theta4) = {len(theta4)}")


        return theta1, theta2, theta3, theta4, False


    def move_joint_trajectory(self, point0, pointf, theta5 = 0.0):

        self.size_packet = 5

        x0, y0, z0, yaw0 = point0
        x1, y1, z1, yaw1 = pointf

        # if flag_gripper:
        #     x1, y1, z1, yaw1 = self.offset_griper(pointf,theta5= theta5, select_TCP=False)
        # else:
        #     x1, y1, z1, yaw1 = pointf

        theta01, theta02, theta03, theta04 = self.inverse_kinematic(x0, y0, z0, yaw0)     
        thetaf1, thetaf2, thetaf3, thetaf4 = self.inverse_kinematic(x1, y1, z1, yaw1)

        T5 = self.forward_kinematic(thetaf1, thetaf2, thetaf3, thetaf4)

        x_robot = T5[0,3]
        y_robot = T5[1,3]
        z_robot = T5[2,3]
        yaw_robot = np.arctan2(T5[1,0], T5[0,0])
        yaw_robot = np.degrees(yaw_robot)

        step_resolution = 16
        step_resolution = float(1.8/step_resolution)
        
        # theta01 = int((theta01*(55/12))/(step_resolution))
        # theta02 = int((theta02*(55/12))/(step_resolution))
        # theta03 = int((theta03*(55/12))/(step_resolution))


        # thetaf1 = int((thetaf1*(55/12))/(step_resolution))
        # thetaf2 = int((thetaf2*(55/12))/(step_resolution))
        # thetaf3 = int((thetaf3*(55/12))/(step_resolution))

                
        theta01 = int((theta01*(55/12))/(step_resolution))
        theta02 = theta02*(55.0/12.0)
        theta03 = theta03*(55.0/12.0)


        thetaf1 = int((thetaf1*(55/12))/(step_resolution))
        thetaf2 = thetaf2*(55.0/12.0)
        thetaf3 = thetaf3*(55.0/12.0)
        

        print(f'p01 = {theta01};  p02 = {theta02};  p03 = {theta03};  p04 = {theta04}')
        print(f'pf1 = {thetaf1};  pf2 = {thetaf2};  p03 = {thetaf3};  pf4 = {thetaf4}')


        v_max = (50.0*(55.0/12.0))/step_resolution
        a_max = (50.0*(55.0/12.0))/step_resolution
        # p01 = 0
        # pf1 = 6400
        s1_array, v1_array = self.trajectory_arm(v_max, a_max, theta01, thetaf1)
        print("s1_array:", s1_array)

        v_max = 50.0*(55.0/12.0)
        a_max = 50.0*(55.0/12.0)
        # p02 = 5333
        # pf2 = 1210
        s2_array, v2_array = self.trajectory_arm(v_max, a_max, theta02, thetaf2)
        print("s2_array:", s2_array)


        v_max = 50.0*(55.0/12.0)
        a_max = 50.0*(55.0/12.0)
        # p03 = 7733
        # pf3 = 3890
        s3_array, v3_array = self.trajectory_arm(v_max, a_max, theta03, thetaf3)

        print("s3_array:", s3_array)

        v_max = 50.0
        a_max = 50.0
        # p03 = 7733
        # pf3 = 3890
        s4_array, v4_array = self.trajectory_arm(v_max, a_max, theta04, thetaf4)
        print

        print("s4_array:", s4_array)
        return s1_array, s2_array, s3_array, s4_array


    # def implement_move_point(self,point0, pointf, theta5= 0.0, flag_move_joint = True, flag_TCP_gripper = False):
    #     self.size_packet = 5
    #     addr_stm32 = 0x01
    #     # print(theta5)
    #     theta5 = np.radians(theta5)
    #     # print(theta5)


    #     # point0 = self.offset_gripper(point0, theta5, flag_TCP_gripper)

    #     pointf = self.offset_gripper(pointf, theta5, flag_TCP_gripper)

    #     if flag_move_joint:
    #         theta1_array, theta2_array, theta3_array, theta4_array = self.move_joint_trajectory(point0, pointf, theta5= theta5)
    #         size_data_max = max(theta1_array.size, theta2_array.size, theta3_array.size, theta4_array.size)

    #     else: 
    #         theta1_array, theta2_array, theta3_array, theta4_array, flag = self.move_line_trajectory(point0, pointf, theta5 = theta5)
    #         size_data_max = len(theta4_array)
            
    #         flag_move_joint = flag
        




    #     # size_data_max = max(s1_array.size, s2_array.size, s3_array.size, s4_array.size)


    #     #convert data with format frame data
    #     data_S1_group = self.convert_frame_data(theta1_array, size_data_max, self.size_packet)
    #     data_S2_group = self.convert_frame_data(theta2_array, size_data_max, self.size_packet)
    #     data_S3_group = self.convert_frame_data(theta3_array, size_data_max, self.size_packet)
    #     data_S4_group = self.convert_frame_data(theta4_array, size_data_max, self.size_packet)

    #     # print("int(size_data_max/size_packet) +2 = ", int(size_data_max/size_packet) +1)

    #     #data_group (60 phần tử) 1 lần truyền
    #     data_group = np.zeros((int(size_data_max/self.size_packet) +2, self.size_packet*4))
    #     for i in range((int(size_data_max/self.size_packet) +2)):
    #         data_group[i] = np.concatenate((data_S1_group[i], data_S2_group[i], data_S3_group[i], data_S4_group[i]))
    #         # print(i)
    #         print(data_group[i])
    #     # return data_group


    #     log_data_theta1 = []
    #     log_data_theta2 = []
    #     log_data_theta3 = []
    #     state = 0b00000000
    #     for i in range((int(size_data_max/self.size_packet) +2)):
    #         print(i)
    #         if flag_move_joint:
    #             if(i <= int(theta1_array.size/self.size_packet)):    #Truyền trạng thái khi chuyển động của mỗi khớp
    #                 state |=  (1<<0)
    #             else:
    #                 state &= ~(1<<0)
        
    #             if(i <= int(theta2_array.size/self.size_packet)):
    #                 state |=  (1<<1)
    #             else:
    #                 state &= ~(1<<1)

    #             if(i <= int(theta3_array.size/self.size_packet)):
    #                 state |=  (1<<2)
    #             else:
    #                 state &= ~(1<<2)

    #             if(i <= int(theta4_array.size/self.size_packet)):
    #                 state |=  (1<<3)
    #             else:
    #                 state &= ~(1<<3)
    #         else:
    #             if(i <= int(theta4_array.size/self.size_packet)):    #Truyền trạng thái khi chuyển động của mỗi khớp
    #                 state |=  (1<<0)|(1<<1)|(1<<2)|(1<<3)
    #             else:
    #                 state &= ~((1<<0)|(1<<1)|(1<<2)|(1<<3))

    #         state |= 0xA0
            
    #         # return

    #         self.send_data(addr_stm32, state, data_group[i])
    #         # print(data_group[i])
            

    #         count_data_frame_uart = 0
    #         if(i != (int(size_data_max/self.size_packet) +1) ): #đọc góc trả về khi các khớp chuyển động xong

    #             while True:
    #                 if 0<= count_data_frame_uart < 4:
    #                     theta1, theta2, theta3, theta4 = self.receive_packet( False)
    #                     log_data_theta1.append(theta1)
    #                     log_data_theta2.append(theta2)
    #                     log_data_theta3.append(theta3)

    #                 else:
    #                     theta1, theta2, theta3, theta4 = self.receive_packet(True)
    #                     # print(f"theta1 = {theta1}, theta2 = {theta2}, theta3 = {theta3}")
    #                     log_data_theta1.append(theta1)
    #                     log_data_theta2.append(theta2)
    #                     log_data_theta3.append(theta3)
    #                     break

    #                 count_data_frame_uart +=1
    #             # time.sleep(0.2)
                
    #         else:                                          
    #             theta1, theta2, theta3, theta4 = self.receive_packet( True)
    #             # print("log_data_theta2: ",log_data_theta2)
    #             # print("size_data_max", size_data_max)
    #             # print("len(log_data_theta2)", len(log_data_theta2))
    #             # self.steam_joints_robot(log_data_theta1, log_data_theta2, log_data_theta3, theta1_array, theta2_array, theta3_array)
    #             return theta1, theta2, theta3, theta4
            
    #         # time.sleep(3)                                                                                                                                                                )
    #     # print(f"pose_current: [{x_robot:.2f}, {y_robot:.2f}, {z_robot:.2f}, {yaw_robot:.4f}]")
    #     # ser.close()


    def implement_move_point(self,point0, pointf, theta5= 0.0, flag_move_joint = True, flag_TCP_gripper = False):
        self.size_packet = 5
        addr_stm32 = 0x01
        # print(theta5)
        theta5 = np.radians(theta5)
        # print(theta5)


        # point0 = self.offset_gripper(point0, theta5, flag_TCP_gripper)

        pointf = self.offset_gripper(pointf, theta5, flag_TCP_gripper)

        if flag_move_joint:
            theta1_array, theta2_array, theta3_array, theta4_array = self.move_joint_trajectory(point0, pointf, theta5= theta5)
            size_data_max = max(theta1_array.size, theta2_array.size, theta3_array.size, theta4_array.size)

        else: 
            theta1_array, theta2_array, theta3_array, theta4_array, flag = self.move_line_trajectory(point0, pointf, theta5 = theta5)
            size_data_max = len(theta4_array)
            
            flag_move_joint = flag
        




        # size_data_max = max(s1_array.size, s2_array.size, s3_array.size, s4_array.size)


        #convert data with format frame data
        data_S1_group = self.convert_frame_data(theta1_array, size_data_max, self.size_packet)
        data_S2_group = self.convert_frame_data(theta2_array, size_data_max, self.size_packet)
        data_S3_group = self.convert_frame_data(theta3_array, size_data_max, self.size_packet)
        data_S4_group = self.convert_frame_data(theta4_array, size_data_max, self.size_packet)

        # print("int(size_data_max/size_packet) +2 = ", int(size_data_max/size_packet) +1)

        #data_group (60 phần tử) 1 lần truyền
        data_group = np.zeros((int(size_data_max/self.size_packet) +2, self.size_packet*4))
        for i in range((int(size_data_max/self.size_packet) +2)):
            data_group[i] = np.concatenate((data_S1_group[i], data_S2_group[i], data_S3_group[i], data_S4_group[i]))
            # print(i)
            # print(data_group[i])
        # return data_group


        log_data_theta1 = []
        log_data_theta2 = []
        log_data_theta3 = []
        state = 0b00000000

        # for i in range(0,2,1):
        #     state = self.calculate_state(i, theta1_array.size, theta2_array.size, theta3_array.size, theta4_array.size, flag_move_joint)
        #     self.send_data(addr_stm32, state, data_group[i])
        #     print(data_group[i])
        #     time.sleep(0.01)

        for i in range(0, len(data_group)):
            # print(i)
            state = self.calculate_state(i, theta1_array.size, theta2_array.size, theta3_array.size, theta4_array.size, flag_move_joint)
            self.send_data(addr_stm32, state, data_group[i])
            # print(data_group[i])


            response = self.receive_fastv2()

            if "OK" in response:
                # print("Đã nhận được phản hồi từ stm32, gửi gói data tiếp theo")
                # state = self.calculate_state(i, theta1_array.size, theta2_array.size, theta3_array.size, theta4_array.size, flag_move_joint)
                # self.send_data(addr_stm32, state, data_group[i])
                # print(data_group[i])
                continue


            else:
                print("Không nhận được tín hiệu xác nhận từ stm32")
                break



            
        #     count_data_frame_uart = 0
        #     if(i != (int(size_data_max/self.size_packet) +1) ): #đọc góc trả về khi các khớp chuyển động xong

        #         while True:
        #             if 0<= count_data_frame_uart < 4:
        #                 theta1, theta2, theta3, theta4 = self.receive_packet( False)
        #                 log_data_theta1.append(theta1)
        #                 log_data_theta2.append(theta2)
        #                 log_data_theta3.append(theta3)

        #             else:
        #                 theta1, theta2, theta3, theta4 = self.receive_packet(True)
        #                 # print(f"theta1 = {theta1}, theta2 = {theta2}, theta3 = {theta3}")
        #                 log_data_theta1.append(theta1)
        #                 log_data_theta2.append(theta2)
        #                 log_data_theta3.append(theta3)
        #                 break

        #             count_data_frame_uart +=1
        #         # time.sleep(0.2)
                
        #     else:                                          
        #         theta1, theta2, theta3, theta4 = self.receive_packet( True)
        #         # print("log_data_theta2: ",log_data_theta2)
        #         # print("size_data_max", size_data_max)
        #         # print("len(log_data_theta2)", len(log_data_theta2))
        #         # self.steam_joints_robot(log_data_theta1, log_data_theta2, log_data_theta3, theta1_array, theta2_array, theta3_array)
        #         return theta1, theta2, theta3, theta4
            
        #     # time.sleep(3)                                                                                                                                                                )
        # # print(f"pose_current: [{x_robot:.2f}, {y_robot:.2f}, {z_robot:.2f}, {yaw_robot:.4f}]")
        # # ser.close()


    def calculate_state(self, pakect_index,  theta1_array_size, theta2_array_size, theta3_array_size, theta4_array_size, flag_move_joint_input):
        state = 0b00000000
        if flag_move_joint_input:
            if(pakect_index <= int(theta1_array_size/self.size_packet)):    #Truyền trạng thái khi chuyển động của mỗi khớp
                state |=  (1<<0)
            else:
                state &= ~(1<<0)
    
            if(pakect_index <= int(theta2_array_size/self.size_packet)):
                state |=  (1<<1)
            else:
                state &= ~(1<<1)

            if(pakect_index <= int(theta3_array_size/self.size_packet)):
                state |=  (1<<2)
            else:
                state &= ~(1<<2)

            if(pakect_index <= int(theta4_array_size/self.size_packet)):
                state |=  (1<<3)
            else:
                state &= ~(1<<3)
        else:
            if(pakect_index<= int(theta4_array_size/self.size_packet)):    #Truyền trạng thái khi chuyển động của mỗi khớp
                state |=  (1<<0)|(1<<1)|(1<<2)|(1<<3)
            else:
                state &= ~((1<<0)|(1<<1)|(1<<2)|(1<<3))

        state |= 0xA0

        return state



    def pad_array_to_length(self, s_array, target_len): # thêm hoặc cắt sX_array để cho bằng kích thước log_data_thetaX

        if len(s_array) < target_len:

            last_val = s_array[-1] if len(s_array) > 0 else 0.0
            pad = np.full(target_len - len(s_array), last_val)
            return np.concatenate([s_array, pad])
        else:
            return s_array[:target_len]

    def matrix_rotation_x(self, theta):
        theta = np.radians(theta)
        return np.array([[1, 0, 0, 0],
                        [0, np.cos(theta), -np.sin(theta), 0],
                        [0, np.sin(theta), np.cos(theta), 0],
                        [0, 0, 0, 1]])
    def matrix_rotation_y(self, theta):
        theta = np.radians(theta)
        return np.array([[np.cos(theta), 0, np.sin(theta), 0],
                         [0, 1, 0, 0],
                         [-np.sin(theta), 0, np.cos(theta), 0],
                         [0, 0, 0, 1]])
    
    def matrix_rotatoin_z(self, theta):
        theta = np.radians(theta)
        return np.array([[np.cos(theta), -np.sin(theta), 0, 0],
                         [np.sin(theta), np.cos(theta), 0, 0],
                         [0, 0, 1, 0],
                         [0, 0, 0, 1]])

    def estimate_aruco_in_base_robot(self, T_ee, theta_cam, frame, id):
        yaw = np.arctan2(T_ee[1,0], T_ee[0,0])
        theta4 = - (np.arctan2(T_ee[1,3], T_ee[0,3]) - yaw)
        theta4 = np.degrees(theta4)

        Rz1 = self.matrix_rotatoin_z(theta4)

        P1 = np.eye(4)
        P1[0,3] = 37.5-17.5
        P1[2,3] = -5

        Ry1 = self.matrix_rotation_y(theta_cam)

        # P2 = np.eye(4)
        # P2[0,3] = 17.5 + 15
        # P2[1,3] = -30
        # P2[2,3] = -22.5

        P2 = np.eye(4)
        P2[0,3] = 17.5
        P2[1,3] = -30
        P2[2,3] = 37.5

        # Rx1 = self.matrix_rotation_x(-180)
        # Ry2 = self.matrix_rotation_y(90)
        Rz2 = self.matrix_rotatoin_z(90)

        T_ee2cam = Rz1 @ P1 @ Ry1 @ P2 @ Rz2


        T_aruco_in_cam, frame, success = self.aruco_object.estimate_pose_cargo_box(frame, id)
        print("T_aruco_in_cam: ", T_aruco_in_cam)
        print("T_ee: ", T_ee)
        print("T_ee2cam: ", T_ee2cam)
        print("T_ee @ T_ee2cam = ", T_ee @ T_ee2cam)

        if success: 
            T_aruco_in_base = T_ee @ T_ee2cam @ T_aruco_in_cam
            return T_aruco_in_base, frame, True
        
        print("[Error]  T_aruco_in_cam = None")
        return None, frame, False
    
    def cal_T_ee2cam(self, T_ee, theta_cam):

        yaw = np.arctan2(T_ee[1,0], T_ee[0,0])
        theta4 = - (np.arctan2(T_ee[1,3], T_ee[0,3]) - yaw)
        theta4 = np.degrees(theta4)

        Rz1 = self.matrix_rotatoin_z(theta4)

        P1 = np.eye(4)
        P1[0,3] = 37.5-17.5
        P1[2,3] = -5

        Ry1 = self.matrix_rotation_y(theta_cam)

        P2 = np.eye(4)
        P2[0,3] = 17.5
        P2[1,3] = -30
        P2[2,3] = 37.5

        # Rx1 = self.matrix_rotation_x(-180)
        # Ry2 = self.matrix_rotation_y(90)
        Rz2 = self.matrix_rotatoin_z(90)

        T_ee2cam = Rz1 @ P1 @ Ry1 @ P2 @ Rz2
        
        return T_ee2cam




    def steam_joints_robot(self, log_data_theta1, log_data_theta2, log_data_theta3, s1_array, s2_array, s3_array):
        """
        Hiển thị đồ thị: quỹ đạo góc, sai số, quỹ đạo end effector
        """
        # Tính độ dài chuẩn theo theta
        target_len = len(log_data_theta1)
        t = np.arange(target_len)*0.02

        s1_array = self.pad_array_to_length(s1_array, target_len)*(12.0/55.0)*0.45
        s2_array = self.pad_array_to_length(s2_array, target_len)*(12.0/55.0)*0.45
        s3_array = self.pad_array_to_length(s3_array, target_len)*(12.0/55.0)*0.45

        plt.figure(figsize= (15, 8))

        #Đồ thị theta1
        plt.subplot(3,1,1)
        plt.plot(t, log_data_theta1, label = "Theta1", color = 'b')
        plt.plot(t, s1_array, label = "Setpoint", color = 'r')
        plt.title("Joint theta1")
        plt.xlabel('Time (s)')
        plt.ylabel('(degree)')
        plt.legend()
        plt.grid(True)

        #Đồ thị theta1
        plt.subplot(3,1,2)
        plt.plot(t, log_data_theta2, label = "Theta2", color = 'b')
        plt.plot(t, s2_array, label = "Setpoint", color = 'r')
        plt.title("Joint theta2")
        plt.xlabel('Time (s)')
        plt.ylabel('(degree)')
        plt.legend()
        plt.grid(True)

        #Đồ thị theta1
        plt.subplot(3,1,3)
        plt.plot(t, log_data_theta3, label = "Theta3", color = 'b')
        plt.plot(t, s3_array, label = "Setpoint", color = 'r')
        plt.title("Joint theta3")
        plt.xlabel('Time (s)')
        plt.ylabel('(degree)')
        plt.legend()
        plt.grid(True)

        plt.tight_layout()


        ##--ĐỒ THỊ SAI SỐ--##
        setpoint1 = np.array(s1_array)   # Quỹ đạo chuẩn motor 1
        theta1 = np.array(log_data_theta1)         # Góc thực tế motor 1
        error1 = theta1 - setpoint1
        MAE_motor1 = np.mean(np.abs(error1))  
        RMSE_motor1 = np.sqrt(np.mean(error1**2))    # Sai số bình phương trung bình
        MAX_error_motor1 = np.max(np.abs(error1))    # Sai số cực đại


        setpoint2 = np.array(s2_array)   # Quỹ đạo chuẩn motor 2
        theta2 = np.array(log_data_theta2)         # Góc thực tế motor 2
        error2 = theta2 - setpoint2
        MAE_motor2 = np.mean(np.abs(error2))  
        RMSE_motor2 = np.sqrt(np.mean(error2**2))    # Sai số bình phương trung bình
        MAX_error_motor2 = np.max(np.abs(error2))    # Sai số cực đại

        setpoint3 = np.array(s3_array)   # Quỹ đạo chuẩn motor 2
        theta3 = np.array(log_data_theta3)         # Góc thực tế motor 3
        error3 = theta3 - setpoint3
        MAE_motor3 = np.mean(np.abs(error3)) 
        RMSE_motor3 = np.sqrt(np.mean(error3**2))    # Sai số bình phương trung bình
        MAX_error_motor3 = np.max(np.abs(error3))    # Sai số cực đại 


        print("MAE_motor1: ", MAE_motor1)
        print("RMSE_motor1:", RMSE_motor1)
        print("Max Error motor1:", MAX_error_motor1)
        print("Steady-state error1 (SSE): ", error1[target_len-1])
        print()

        print("MAE_motor2: ", MAE_motor2)
        print("RMSE_motor2:", RMSE_motor2)
        print("Max Error motor2:", MAX_error_motor2)
        print("Steady-state error2 (SSE): ", error2[target_len-1])

        print()

        print("MAE_motor3: ", MAE_motor3)
        print("RMSE_motor3:", RMSE_motor3)
        print("Max Error motor3:", MAX_error_motor3)
        print("Steady-state error3 (SSE): ", error2[target_len-1])

        print()


        # Vẽ đồ thị sai số
        plt.figure(figsize=(15, 10))

        # Đồ thị sai số theta1
        plt.subplot(3, 1, 1)
        plt.plot(t, error1, label='Error (Theta - Setpoint)', color='b')
        # plt.axhline(y=0, color='b', linestyle='--')
        plt.title('Tracking Error of Motor 1')
        plt.xlabel('Time (s)')
        plt.ylabel('Error (degrees)')
        plt.grid(True)
        plt.legend()

        # Đồ thị sai số theta2
        plt.subplot(3, 1, 2)
        plt.plot(t, error2, label='Error (Theta - Setpoint)', color='b')
        # plt.axhline(y=0, color='b', linestyle='--')
        plt.title('Tracking Error of Motor 2')
        plt.xlabel('Time (s)')
        plt.ylabel('Error (degrees)')
        plt.grid(True)
        plt.legend()

        # Đồ thị sai số theta3
        plt.subplot(3, 1, 3)
        plt.plot(t, error3, label='Error (Theta - Setpoint)', color='b')
        # plt.axhline(y=0, color='b', linestyle='--')
        plt.title('Tracking Error of Motor 3')
        plt.xlabel('Time (s)')
        plt.ylabel('Error (degrees)')
        plt.grid(True)
        plt.legend()

        plt.tight_layout()



        ##--ĐỒ THỊ VỊ TRÍ END EFFECTOR--##
        pos_x = []
        pos_y = []
        pos_z = []

        for i in range(target_len):
            T = self.forward_kinematic(log_data_theta1[i], log_data_theta2[i], log_data_theta3[i])
            T_setpoint = self.forward_kinematic(s1_array[i], s2_array[i], s3_array[i])
            s1_array[i] = T_setpoint[0,3]
            s2_array[i] = T_setpoint[1,3]
            s3_array[i] = T_setpoint[2,3]

            pos_x.append(T[0,3])
            pos_y.append(T[1,3])
            pos_z.append(T[2,3])


        plt.figure(figsize=(15,8))
        plt.subplot(3,1,1)
        plt.plot(t, pos_x, label='Position X', color='b')
        plt.plot(t, s1_array, label ="Setpoint ", color = 'r')
        plt.title('Position x')
        plt.xlabel('Time (s)')
        plt.ylabel('(mm)')
        plt.grid(True)
        plt.legend()

        plt.subplot(3,1,2)
        plt.plot(t, pos_y, label='Position Y', color='b')
        plt.plot(t, s2_array, label ="Setpoint ", color = 'r')
        plt.title('Position y')
        plt.xlabel('Time (s)')
        plt.ylabel('(mm)')
        plt.grid(True)
        plt.legend()

        plt.subplot(3,1,3)
        plt.plot(t, pos_z, label='Position Z', color='b')
        plt.plot(t, s3_array, label ="Setpoint ", color = 'r')
        plt.title('Position z')
        plt.xlabel('Time (s)')
        plt.ylabel('(mm)')
        plt.grid(True)
        plt.legend()

        plt.tight_layout()


        plt.show()

    

    def main_uart(self):
        # ser = serial.Serial('COM6', 115200, timeout=0.1)  # Thay COM3 bằng cổng thực tế của bạn
        # time.sleep(2)

        
        start_point = np.array([84.1985, 0, 247.0473-100, 90])  # Giá trị đầu cho trước
        # pointf = np.array([205, 50, 100])
        # print(f"Start value: {start_point}")
        theta5_input = 0.0
        angle = 45.0


        while True:
            theta1, theta2, theta3, theta4 = self.read_angle_robot()
            T = self.forward_kinematic(theta1, theta2, theta3, theta4)
            # T = np.array(T)
            start_point = T[:3,3].flatten()
            yaw = np.degrees(np.arctan2(T[1,0], T[0,0]))
            start_point = np.append(start_point, yaw)

            T_ee2cam = self.cal_T_ee2cam(T,angle)
            # theta1, theta2, theta3 = read_angle_robot(ser)
            # Point_target = formard_kinematic(theta1, theta2, theta3)
            # start_point = Point_target[:3, 3].flatten()
            print(f"theta1 = {theta1}, theta2 = {theta2}, theta3 = {theta3}, theta3 = {theta4}")
            print(f"start point: {start_point}")
            print("T_ee: ", T)
            print("T_ee2cam: ", T_ee2cam)
            user_input = input("Nhập point cuối x, y, z (cách nhau bởi dấu cách, hoặc 'q' để thoát): ").strip()

            if user_input.lower() == 'q':
                print("Thoát chương trình.")
                break

            elif user_input.lower() == 'c':
                user_input = input("Nhập góc mở gripper: ")
                theta5_input = float(user_input)

                self.Control_Servo(0, 90 - theta5_input)
                continue
            elif user_input.lower() == "a":
                user_input = input("Nhập góc servo:")
                angle = float(user_input)

                self.Control_Servo(1, angle)
                continue

            elif user_input.lower() == 'o':
                self.Control_Servo(0, 60)
                continue
            elif user_input.lower() ==  'a':
                self.Control_Servo( 2, 95 )
                continue

            elif user_input.lower() ==  'b':
                self.Control_Servo(2, 80 )
                continue



            try:
                end_point = [float(x) for x in user_input.split()]
                if len(end_point) != len(start_point):
                    print(f"❌ Vui lòng nhập đúng {len(start_point)} giá trị.")
                    continue

                print(f"Thực hiện move: {start_point} → {end_point}")
                # Thêm xử lý thực tế ở đây (ví dụ: gửi UART, log file, v.v.)

                self.implement_move_point(start_point, end_point, theta5= theta5_input - 15, flag_move_joint= True, flag_TCP_gripper=False)
                
                # time.sleep(0.1)
                # read_angle(ser)
                # start_point = end_point

            except ValueError:
                print("❌ Lỗi: Vui lòng nhập các số float hợp lệ, hoặc 'q' để thoát.")

            # start_point = end_point


        self.ser.close()


    # def open_uart_robot():
    #     ser = serial.Serial('COM6', 115200, timeout=0.1)  # Thay COM3 bằng cổng thực tế của bạn
    #     time.sleep(2)
    #     return ser, True  #flag_uart

    def main_test_arm_robot_camera(self):

        cam = CameraManager(cam_id=0, select=True)
        time.sleep(1)

        # start_point = np.array([ 74.1985, 0, 267.0473])  # Giá trị đầu cho trước
        # theta1, theta2, theta3, theta4 = self.read_angle_robot()
        # T = self.forward_kinematic(theta1, theta2, theta3, theta4)
        # start_point = T[:3,3].flatten()
        # yaw = np.degrees(np.arctan2(T[1,0], T[0,0]))
        # start_point = np.append(start_point, yaw)

        _, start_point = self.read_current_pose_ee()


        end_point = np.array([200, 0, 180, 0]) 
        theta5_input = 0.0
        self.Control_Servo(0, 90-theta5_input)
        self.Control_Servo(1, 5)

        # pointf = np.array([205, 50, 100])

        self.implement_move_point(start_point, end_point, theta5 = theta5_input, flag_move_joint=True, flag_TCP_gripper=False)
        # self.Control_Servo(1, 90)
        # theta1, theta2, theta3 = self.read_angle_robot()
        # print(f'theta1 = {theta1}, theta2 = {theta2}, theta3 = {theta3}')

        user = input("conchimsonca: ")

        # return


        # start_point = end_point
        # self.Control_Servo(2, 80)
        # self.Control_Servo( 0, 20 )



        # T_base2ee = self.forward_kinematic(theta1, theta2, theta3)


        # T_ee2cam = np.array([[0, -1, 0, 60],
        #                     [1, 0, 0, -30],
        #                     [0, 0, 1, 10],
        #                     [0, 0, 0, 1]])
        
        while True:
            # self.Control_Servo( 2, 80)
            # self.Control_Servo( 0, 20 )
            user_input = input("Nhập 'a' để bắt đầu (cách nhau bởi dấu cách, hoặc 'q' để thoát): ").strip()

            if user_input.lower() == 'q':
                print("Thoát chương trình!")
                break

            if user_input.lower() == 'a':
                i=0
                
                while i <2:
                    _, _, _, frameL, frameR = cam.capture_frame()
                    i+=1
                center_box_cam, yaw_box, real_world_lenght, real_world_width, flag_box = cal_disparity(frameL, frameR)
                print("center_box_cam: ", center_box_cam)
                print("yaw_box: ", yaw_box)
                if yaw_box >90:
                    yaw_box = yaw_box - 180
                # yaw_box -= 90
                # return
                # continue

                if flag_box:
                    # Control_Servo(ser, 1, yaw_box)
                    # center_box_cam = np.asarray(center_box_cam)

                    center_box_cam = np.array([center_box_cam], dtype=float)
                    center_box_cam_reshape = center_box_cam.copy()

                    center_box_cam_reshape = np.hstack([center_box_cam_reshape, [[1.0]]])  # thêm phần tử 1.0 vào cuối
                    center_box_cam_reshape[:, :3] *= 10 
                    center_box_cam_reshape[:, 2] -= 15    #bù offset tâm quang học theo trục z
                    # center_box_cam = np.asarray(center_box_cam)
                    T_ee, _ = self.read_current_pose_ee()
                    T_ee2cam = self.cal_T_ee2cam(T_ee, 0)

                    print("center_box_cam_reshape: ", center_box_cam_reshape)
                    print("T_ee: ", T_ee)
                    print("T_ee2cam: ", T_ee2cam)
                    print("T_cam_in_base: ", T_ee@T_ee2cam)
                    center_box_base = T_ee @ T_ee2cam @ center_box_cam_reshape.reshape(4,1)
                    print("center_box_in_base: ", center_box_base)
                    continue


                    end_point = center_box_base.flatten()
                    end_point[2] -= 20
                    # end_point = np.array([186.88, 25.883, 66.871, 1])
                    end_point = np.array([*end_point[:3], yaw_box])

                    print("end_point: ", end_point)

                    theta5_input = np.degrees(np.arcsin(((real_world_width-3)/2)/6)) + 5 + 20
                    print("theta5_input: ", theta5_input)
                    theta5_input = 60.0
                    self.Control_Servo(0, 90 - theta5_input)

                    user = input("tiếp tục: ")

                    _, start_point = self.read_current_pose_ee()
                    self.implement_move_point(start_point, end_point, theta5= theta5_input, flag_move_joint=True, flag_TCP_gripper=False)
                    

                    # break
                    # === Point1 ===
                    theta5_input = 25
                    self.Control_Servo(0, 90 -theta5_input)
                    time.sleep(1)

                    _, start_point = self.read_current_pose_ee()
                    end_point[2] +=100
                    self.implement_move_point(start_point, end_point, theta5= theta5_input, flag_move_joint=True, flag_TCP_gripper=False)
                    time.sleep(1)

                    # === Point2 ===
                    _, start_point = self.read_current_pose_ee()
                    end_point = np.array([150, 150, 150, 90])
                    self.implement_move_point(start_point, end_point, theta5= theta5_input, flag_move_joint=True, flag_TCP_gripper=False)
                    time.sleep(1)


                    # === Point3 ====
                    self.Control_Servo(0, 90 - 60)
                    time.sleep(1)
                    _, start_point = self.read_current_pose_ee()
                    end_point = np.array([150, 0, 180, 90]) 
                    self.implement_move_point(start_point, end_point, theta5= theta5_input, flag_move_joint=True, flag_TCP_gripper=False)


                    self.Control_Servo(0, 90 -20)


                    
                    break





                    center_box_cam = np.asarray(center_box_cam)

                    center_box_cam = np.array([center_box_cam], dtype=float)
                    center_box_cam_reshape = center_box_cam.copy()

                    center_box_cam_reshape = np.hstack([center_box_cam_reshape, [[1.0]]])  # thêm phần tử 1.0 vào cuối
                    center_box_cam_reshape[:, :3] *= 10             #đổi từ cm sang mm
                    center_box_base = T_base2ee @ T_ee2cam @ center_box_cam_reshape.reshape(4,1)

                    center_box_base[0,0] -= 20   #bù sai số tọa độ X của box

                    center_box_base_print = center_box_base.copy()
                    center_box_base_print = center_box_base_print[:3].flatten()
                    center_box_base_print =self.offset_griper(center_box_base_print)        #tính toán lại vị trí end effector khi target ở gripper


                    yaw_box_ee = np.degrees(np.arctan2(center_box_base[0], - center_box_base[1]))  #do hệ tọa độ oxy base xoay 90 độ _|

                    self.Control_Servo(2, 180 -((yaw_box - yaw_box_ee) + 90 +10))
                    self.Control_Servo(0, 70 )

    

                    print(f"Start value: {start_point}")
                    print("T_base2ee: ", T_base2ee)

                    print('center_box_cam_reshape: ', center_box_cam_reshape)
                    print('center_box_base: ', center_box_base)
                    print('center_box_base_offset: ', center_box_base_print)

                    print("yaw_box = ", yaw_box)
                    print("yaw_box_ee = ", yaw_box_ee)
                    print("(yaw_box - yaw_box_ee) + 90 = ", 180 - ((yaw_box - yaw_box_ee) + 90 +10))
                    

                    cmd_input = input('Nhập a để bắt đầu di chuyển robot: ').strip()

                    if cmd_input.lower() == 'a':
                        start_point = np.array([167.5, 0, 280])  
                        end_point = (center_box_base[:3].flatten())
                        theta1, theta2, theta3 = self.implement_move_point( start_point, end_point, flag_gripper= True)

                        P_ee = self.forward_kinematic(theta1, theta2, theta3)
                        P_ee = P_ee[:3,3].flatten()
                        
                        print ("P_ee: ", P_ee)
                        cmd_input = input('Nhập a để tiếp tục: ').strip()

                        if cmd_input.lower() == 'a':
                            start_point = P_ee.copy()
                            P_ee[2] = 250 
                            end_point = P_ee
                            print(f"start_point1: {start_point}")
                            print(f"end_point1: {end_point}\n")

                            time.sleep(1)
                            self.Control_Servo( 0, 27 )
                            time.sleep(1)

                            theta1, theta2, theta3 = self.implement_move_point( start_point, end_point)
                            P_ee = self.forward_kinematic(theta1, theta2, theta3)
                            P_ee = P_ee[:3,3].flatten()
                            time.sleep(1)

                            start_point = P_ee
                            end_point = np.array([0, 170, 250])

                            print(f"start_point2: {start_point}")
                            print(f"end_point2: {end_point}\n")
                            theta1, theta2, theta3 = self.implement_move_point( start_point, end_point)
                            P_ee = self.forward_kinematic(theta1, theta2, theta3)
                            P_ee = P_ee[:3,3].flatten()
                            time.sleep(1)


                            self.Control_Servo( 0, 70 )
                            time.sleep(1)
                            self.Control_Servo( 0, 20 )
                            time.sleep(1)


                            start_point = P_ee
                            end_point = np.array([167.5, 0, 280]) 
                            print(f"start_point3: {start_point}")
                            print(f"end_point3: {end_point}\n")
                            theta1, theta2, theta3 = self.implement_move_point( start_point, end_point)
                            self.Control_Servo( 2, 80)

                            # cmd_input = input("Nhấn 'a' robot về vị trí camera detect: ").strip()

                            # if cmd_input.lower() == 'a':
                            #     end_point = np.array([167.5, 0, 280]) 
                            #     print(f"start_point3: {start_point}")
                            #     print(f"end_point3: {end_point}\n")
                            #     theta1, theta2, theta3 = implement_move_point(ser, start_point, end_point)
                            #     Control_Servo(ser, 2, 80)


                else:
                    print("Không có box trong tầm nhìn camera")
                
            start_point = end_point

        self.ser.close()
        cam.release()

    def cal_width_length_gripper(self, theta5):
        width = 80*np.sin(np.radians(theta5))
        length = 80*np.cos(np.radians(theta5))
        return width, length


    def test_trajectory(self):
        s_array, v_array = self.trajectory_arm(30, 20, 0, 50)
        s_array = [
        1333, 1332.9, 1332.6, 1332.1, 1331.4, 1330.5, 1329.4, 1328.1, 1326.6, 1324.9,
        1323, 1320.9, 1318.6, 1316.1, 1313.4, 1310.5, 1307.4, 1304.1, 1300.6, 1296.9,
        1293, 1288.9, 1284.6, 1280.1, 1275.4, 1270.5, 1265.4, 1260.1, 1254.6, 1248.9,
        1243, 1236.9, 1230.6, 1224.1, 1217.4, 1210.5, 1203.4, 1196.1, 1188.6, 1180.9,
        1173, 1164.9, 1156.7, 1148.6, 1140.7, 1133, 1125.5, 1118.2, 1111.1, 1104.2,
        1097.5, 1091.1, 1084.8, 1078.7, 1072.8, 1067.1, 1061.6, 1056.3, 1051.2, 1046.3,
        1041.7, 1037.2, 1032.9, 1028.8, 1024.9, 1021.2, 1017.7, 1014.4, 1011.3, 1008.4,
        1005.8, 1003.3, 1001, 998.89, 997, 995.31, 993.82, 992.54, 991.45, 990.56,
        989.87, 989.38, 989.09, 989
    ]
        delta_t = 0.02
        t_array = np.arange(0, len(s_array) * delta_t, delta_t)

        # Trường hợp độ dài t_array > s_array do np.arange (hiếm gặp nhưng kiểm tra cho chắc)
        t_array = t_array[:len(s_array)]

        # Vẽ đồ thị vị trí
        plt.figure(figsize=(10, 4))
        plt.subplot(2, 1, 1)
        plt.plot(t_array, s_array, 'b', linewidth=2)
        plt.ylabel('Position')
        plt.title('Trajectory Position and Velocity')
        plt.grid(True)

        # # Vẽ đồ thị vận tốc
        # plt.subplot(2, 1, 2)
        # plt.plot(t_array, v_array, 'r', linewidth=2)
        # plt.xlabel('Time (s)')
        # plt.ylabel('Velocity')
        # plt.grid(True)

        plt.tight_layout()
        plt.show()

    def read_current_pose_ee(self):
        """
        Return: 
        - T_ee (4x4)
        - [x, y, z , yaw] end effector
        """
        theta1, theta2, theta3, theta4 = self.read_angle_robot()
        T_ee = self.forward_kinematic(theta1, theta2, theta3, theta4)
        # print("T_ee: ", T_ee)
        start_point = T_ee[:3,3].flatten()
        yaw = np.degrees(np.arctan2(T_ee[1,0], T_ee[0,0]))
        start_point = np.append(start_point, yaw)
        return T_ee, start_point

    def test(self):


        # start_point = np.array([74.1985, 0, 267.0473 - 100, 90])  # Giá trị đầu cho trước
        # end_point = np.array([167.5, 0, 150, 90]) 
        # self.implement_move_point(start_point, end_point)
        # # self.move_joint_trajectory(start_point, end_point)
        # # self.move_line_trajectory(start_point, end_point)


        # time.sleep(1)
        # start_point = np.array([167.5, 0, 150, 90])   # Giá trị đầu cho trước
        # end_point =   np.array([167.5, 0, 150, 0]) 
        # # self.implement_move_point(start_point, end_point)
        # # self.move_joint_trajectory(start_point, end_point)
        # self.move_line_trajectory(start_point, end_point)
        # time.sleep(1)


        # start_point = np.array([167.5, 0, 150, 0])   # Giá trị đầu cho trước
        # end_point = np.array([150, 150, 50, 0])
        # # self.implement_move_point(start_point, end_point)
        # self.move_line_trajectory(start_point, end_point)
        # # self.move_joint_trajectory(start_point, end_point)
        # self.ser.close()




        cam = CameraManager(cam_id=0, select=True)

        user = input("nhập 'a' để bắt đầu: ")

        # start_point = np.array([74.1985, 0, 267.0473 - 100, 90])  # Giá trị đầu cho trước
        # end_point = np.array([167.5, 0, 150, 90]) 
        # self.move_joint_trajectory(start_point, end_point)


        while True:
            # for i in range(2):
            #     ret, frame, _ , _, _= cam.capture_frame()

            user = input("nhập 'a' để tiếp tục: ")
            
            if user == "a":

                # == Point0 ===
                # theta1, theta2, theta3, theta4 = self.read_angle_robot()
                # T_ee = self.forward_kinematic(theta1, theta2, theta3, theta4)
                # print("T_ee: ", T_ee)
                # T = T_ee
                # start_point = T[:3,3].flatten()
                # yaw = np.degrees(np.arctan2(T[1,0], T[0,0]))
                # start_point = np.append(start_point, yaw)

                _, start_point = self.read_current_pose_ee()

                end_point = np.array([120, 0, 50, 90])
                theta5_input = 20
                # self.Control_Servo(0,theta5_input)
                self.Control_Servo(0, 90 - theta5_input)
                print(f"[Arm Robot] Bắt đầu di chuyển từ {start_point} đến {end_point}")
                self.implement_move_point(start_point, end_point, theta5= theta5_input - 15, flag_move_joint= False, flag_TCP_gripper=False)
                time.sleep(1)


                ret, frame, _ , _, _= cam.capture_frame()

                # === Point1 ===
                # theta1, theta2, theta3, theta4 = self.read_angle_robot()
                # T = self.forward_kinematic(theta1, theta2, theta3, theta4)

                T_ee, start_point = self.read_current_pose_ee()

                T_aruco_in_base, frame, success = self.estimate_aruco_in_base_robot(T_ee, 45,  frame, 0)
                print("T_aruco_in_base: ", T_aruco_in_base)

                if not success:
                    continue
                cv2.imshow("frame", frame)
                cv2.waitKey(0)
                point_aruco_target = [T_aruco_in_base[0,3], T_aruco_in_base[1,3], T_aruco_in_base[2,3]]


                if 230 <= T_aruco_in_base[0,3] < 320:
                    print("Khoảng cách từ aruco đến base robot thỏa ")
                    T_aruco_in_base1 = T_aruco_in_base.copy()
                    # vec_p_aruco = np.array([T_aruco_in_base1[0,2], T_aruco_in_base1[1,2], 0])
                    yaw_aruco = np.degrees(np.arctan2(-T_aruco_in_base1[1,2], -T_aruco_in_base1[0,2]))
                    x_aruco = T_aruco_in_base1[0,3]
                    y_aruco = T_aruco_in_base1[1,3]
                    z_aruco = T_aruco_in_base1[2,3]

                    #trong mp Oxy base, tính điểm cuối ngăn kéo cách base 130mm
                    vec_p_aruco = np.array([T_aruco_in_base1[0,2], T_aruco_in_base1[1,2]])
                    point_xy_aruco = np.array([x_aruco, y_aruco])

                    print("vec_p_aruco: ", vec_p_aruco)
                    print("point_xy_aruco: ", point_xy_aruco)

                    end_point_pull_drawer = vec_p_aruco*(x_aruco - 120) + point_xy_aruco
                    end_half_point_pull_drawer = (end_point_pull_drawer + point_xy_aruco)/2


                    end_point_pull_drawer = np.append(end_point_pull_drawer, z_aruco)
                    end_half_point_pull_drawer = np.append(end_half_point_pull_drawer, z_aruco)

                    start_point_push_drawer = end_point_pull_drawer.copy()
                    start_half_point_push_drawer = end_half_point_pull_drawer.copy()

                    print("end_point_pull_drawer: ", end_point_pull_drawer)
                    print("end_half_point_pull_drawer: ", end_half_point_pull_drawer)

                    print('yaw_aruco = ', yaw_aruco)
                    point_aruco_target.append(yaw_aruco)


                else:
                    print("Khoảng cách từ aruco đến base robot không thỏa ")


                user = input("Nhập 'a' để tiếp tục: ")

                if user != "a":
                    continue
                # time.sleep(0.5)



                # break

                # === Point1 ===
                # start_point = T[:3,3].flatten()
                # yaw = np.degrees(np.arctan2(T_ee[1,0], T_ee[0,0]))
                # start_point = np.append(start_point, yaw)
                end_point = np.array([140, 0, 80, yaw_aruco])
                theta5_input = 0
                print(f"[Arm Robot] Bắt đầu di chuyển từ {start_point} đến {end_point}")

                self.implement_move_point(start_point, end_point, theta5 = theta5_input - 15, flag_move_joint= False, flag_TCP_gripper=False)
                # time.sleep(0.5)


                # === Point2 ===
                theta1, theta2, theta3, theta4 = self.read_angle_robot()
                T = self.forward_kinematic(theta1, theta2, theta3, theta4)
                start_point = T[:3,3].flatten()
                yaw = np.degrees(np.arctan2(T[1,0], T[0,0]))
                start_point = np.append(start_point, yaw)
                theta5_input = 60.0
                # self.Control_Servo(0, theta5_input)
                self.Control_Servo(0, 90.0 - theta5_input)

                end_point = np.array([T_aruco_in_base[0,3] + 20, T_aruco_in_base[1,3], T_aruco_in_base[2,3] + 60, yaw_aruco])
                # end_point = np.array([T_aruco_in_base[0,3] , T_aruco_in_base[1,3], T_aruco_in_base[2,3], yaw_aruco])

                print(f"[Arm Robot] Bắt đầu di chuyển từ {start_point} đến {end_point}")
                self.implement_move_point(start_point, end_point, theta5= theta5_input - 15, flag_move_joint= False, flag_TCP_gripper=True)
                # time.sleep(0.5)
                # return

                # break

                # === Point3 ===
                _, start_point = self.read_current_pose_ee()
                # theta5_input = 60.0
                # self.Control_Servo(0, theta5_input)
                end_point = np.array([T_aruco_in_base[0,3] + 20, T_aruco_in_base[1,3], T_aruco_in_base[2,3]+30, yaw_aruco])
                print(f"[Arm Robot] Bắt đầu di chuyển từ {start_point} đến {end_point}")

                self.implement_move_point(start_point, end_point, theta5= theta5_input - 15, flag_move_joint= False, flag_TCP_gripper=True)
                # time.sleep(0.5)
                # break


                # === Point4 ====
                _, start_point = self.read_current_pose_ee()
                # end_point = np.append(end_half_point_pull_drawer, yaw_aruco)
                end_point = np.array([end_half_point_pull_drawer[0], end_half_point_pull_drawer[1], end_half_point_pull_drawer[2]+30, yaw_aruco])


                self.implement_move_point(start_point, end_point, theta5= theta5_input - 15, flag_move_joint= False, flag_TCP_gripper=True)
                # time.sleep(0.5)



                



                # === Point5 ====
                _, start_point = self.read_current_pose_ee()
                end_point = np.array([end_half_point_pull_drawer[0], end_half_point_pull_drawer[1], end_half_point_pull_drawer[2] + 30, yaw_aruco])

                self.implement_move_point(start_point, end_point, theta5= theta5_input - 15, flag_move_joint= False, flag_TCP_gripper=False)
                # time.sleep(0.5)
                
                # === Point 6 ====
                _, start_point = self.read_current_pose_ee()

                for angle in np.arange(60, 10, (10.0-60.0)/50.0):
                    self.Control_Servo(0, 90.0 - angle)
                    time.sleep(0.02)


                theta5_input = 10.0
                self.Control_Servo(0, 90.0 - theta5_input)

                # break

                end_point = np.append(end_point_pull_drawer, yaw_aruco)
                end_point = np.array([end_point_pull_drawer[0], end_point_pull_drawer[1], end_point_pull_drawer[2]+30, yaw_aruco])

                
                print("end_point: ", end_point)

                self.implement_move_point(start_point, end_point, theta5= theta5_input - 15, flag_move_joint= False, flag_TCP_gripper=False)
                time.sleep(1)



                _, start_point = self.read_current_pose_ee()
                # theta5_input = 15.0
                # self.Control_Servo(0, 90.0 - theta5_input)
                end_point_pull_drawer[2] += 70
                # end_point_pull_drawer[0] += 10 
                end_point = np.append(end_point_pull_drawer, yaw_aruco)
                print("end_point: ", end_point)


                self.implement_move_point(start_point, end_point, theta5= theta5_input - 15, flag_move_joint= False, flag_TCP_gripper=False)
                time.sleep(2)

                # break

                # === Push drawer ===

                # === Point0 ===
                _, start_point = self.read_current_pose_ee()
                theta5_input = 0.0
                self.Control_Servo(0, 90-theta5_input)
                time.sleep(1)
                end_point_pull_drawer[2] -= 70
                end_point_pull_drawer[0] -= 15
                end_point = np.append(end_point_pull_drawer, yaw_aruco)
                print("end_point: ", end_point)


                self.implement_move_point(start_point, end_point, theta5= theta5_input - 15, flag_move_joint= False, flag_TCP_gripper=False)
                time.sleep(0.5)
                
                # === Point1 ===
                _, start_point = self.read_current_pose_ee()
                print("start_point1: ", start_point)

                end_point = np.append(start_half_point_push_drawer, yaw_aruco)
                print("end_point1: ", end_point)

                self.implement_move_point(start_point, end_point, theta5= theta5_input - 15, flag_move_joint= False, flag_TCP_gripper=False)
                time.sleep(1)

                # break

                # # === Point2 ===
                # _, start_point = self.read_current_pose_ee()

                # end_point = np.append(start_half_point_push_drawer, yaw_aruco)
                # print("end_point2: ", end_point)

                # self.implement_move_point(start_point, end_point, theta5= theta5_input - 15, flag_move_joint= False, flag_TCP_gripper=True)
                # time.sleep(1)


                # === Point3 ====
                _, start_point = self.read_current_pose_ee()
                
                for angle in np.arange(0, 60, (60.0)/50.0):
                    self.Control_Servo(0, 90.0 - angle)
                    time.sleep(0.01)

                theta5_input = 60.0
                end_point = point_aruco_target
                print("end_point2: ", end_point)

                self.implement_move_point(start_point, end_point, theta5= theta5_input - 15, flag_move_joint= False, flag_TCP_gripper=True)
                time.sleep(1)


                # ===Point4 ===
                _, start_point = self.read_current_pose_ee()
                

                end_point = np.array([point_aruco_target[0]-20, point_aruco_target[1], point_aruco_target[2]+50, yaw_aruco])
                print("end_point2: ", end_point)

                self.implement_move_point(start_point, end_point, theta5= theta5_input - 15, flag_move_joint= False, flag_TCP_gripper=True)
                time.sleep(1)


                # ===Point5 ===
                _, start_point = self.read_current_pose_ee()
                theta5_input = 20
                self.Control_Servo(0, 90-theta5_input)
                # end_point = np.array([point_aruco_target[0]-20, point_aruco_target[1], point_aruco_target[2]+50, yaw_aruco])
                # theta5_input = 20
                # self.Control_Servo(1, 90-theta5_input)
                end_point = np.array([150, 0, 50, 90])
                print("end_point2: ", end_point)

                self.implement_move_point(start_point, end_point, theta5= theta5_input - 15, flag_move_joint= False, flag_TCP_gripper=False)
                time.sleep(1)






                

                user = input("nhập 'a' để tiếp tục: ")
                if user == "a":
                    # self.Control_Servo(0, 20)
                    self.Control_Servo(1, 70)

                else:
                    
                    break

        self.ser.close()
        cv2.destroyAllWindows()



                
                



        






if __name__ == "__main__":  
    
    arm_robot = Arm_Robot_Serial(port= "COM6", baudrate= 115200)
    # arm_robot.main_test_arm_robot_camera()
    # T = arm_robot.formard_kinematic(10, 45, 150, 30)
    # print("T = ",  T)
    # arm_robot.test()
    arm_robot.main_uart()
    # v_max = 60.0*(55.0/12.0)
    # a_max = 60.0*(55.0/12.0)
    # s_array, v_array = arm_robot.trajectory_arm(v_max, a_max, 0, 30)

    # print("s_array: ", s_array.tolist())
    # print("len(s_array): ", len(s_array))




    # arm_robot.main_test_arm_robot_camera()

    # point0  = np.array([150, 0, 50, 90, 60])
    # pointf  = np.array([150, 0, 50, 90, 30])

    # arm_robot.offset_gripper([150, 0, 50, 90], np.radians(60), select_TCP= True)
    # arm_robot.implement_move_point(point0)

    # main_uart()
    # main_test_arm_robot_camera()

    # test()





    





