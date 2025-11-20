from PyQt5.QtCore import QThread, pyqtSignal, pyqtSlot, QMutex
from Serial_thread.UART.uart_serial_v4 import Arm_Robot_Serial
import numpy as np
import time


class RobotControlThread(QThread):

    log_message = pyqtSignal(str)
    process_move_finished = pyqtSignal(bool)

    # send data to workflow_manager_thread
    signal_send_data_pose_ee_arm_robot = pyqtSignal(list)
    singal_send_T_ee2cam_arm_robot = pyqtSignal(list)
    signal_set_angle_camera_complete = pyqtSignal()
    signal_slow_motion_gripper_complete = pyqtSignal()
    signal_set_angle_open_gripper_complete = pyqtSignal()
    signal_send_data_pose_ee_arm_robot_for_localization = pyqtSignal(list, float)

    def __init__(self):
        super().__init__()
        self.arm_robot = None
        self._running = True
        self.flag_move_joint = True
        self.flag_TCP_gripper = False
        self.flag_mode_camera = True
        self.theta5_input = 0.0
        self.theta5_target_temp = 0.0   # dành cho mode slow motion gripper
        self.angle_camera = 90.0

        self.target_point_data = None
        self.end_point_data = None
        self.is_new_move_request = False

        self.is_request_slow_motion_gripper = False

        self.mutex = QMutex()

    def run(self):
         
        self.log_message.emit("[Arm Robot] bắt đầu luồng điều khiển")

        try:
            self.arm_robot = Arm_Robot_Serial(port = "COM6", baudrate= 115200)
        except Exception as e:
            self.log_message.emit(f"[Arm Robot Error] Không thể mở cổng COM: {e}")
            return # Dừng luồng nếu không kết nối được robot

        self.log_message.emit(f"[Arm Robot] Đã mở cổng COM")

        # self.exec_()

        # # Code phía dưới self.exec_() sẽ chỉ chạy sau khi vòng lặp sự kiện kết thúc
        # # (ví dụ khi gọi self.quit() từ một luồng khác).
        # self.arm_robot.close()
        # self.log_message.emit("[Arm Robot] Đã đóng cổng COM và dừng luồng.")
        

        while self._running:

            self.mutex.lock()
            new_request = self.is_new_move_request
            new_request_slow_motion_gripper = self.is_request_slow_motion_gripper
            self.mutex.unlock()

            if new_request:
                self.mutex.lock()
                end_point_data = self.target_point_data 
                self.is_new_move_request = False
                self.mutex.unlock()


                flag_move_joint_input = end_point_data[5]
                flag_TCP_gripper_input = end_point_data[6]
                target_point = end_point_data[:5]


                T_ee, start_point = self.arm_robot.read_current_pose_ee()

                end_point = target_point[:4]
                end_point = np.array(end_point, dtype= float)
                self.theta5_input = float(target_point[4])

                if flag_TCP_gripper_input:
                    self.arm_robot.Control_Servo(0, 90.0 - self.theta5_input)

                self.log_message.emit(f"[Arm Robot] Bắt đầu di chuyển từ {start_point, self.theta5_input} đến {target_point}")

                self.arm_robot.implement_move_point(start_point, end_point, theta5= self.theta5_input-15.0, flag_move_joint= flag_move_joint_input, flag_TCP_gripper= flag_TCP_gripper_input)
                
                self.log_message.emit("[Arm Robot] Di chuyển hoàn tất")
                self.process_move_finished.emit(True)
            
            elif new_request_slow_motion_gripper:
                self.mutex.lock()
                self.is_request_slow_motion_gripper = False
                start_angle_griper =  self.theta5_input
                end_angle_gripper = self.theta5_target_temp
                self.theta5_input = self.theta5_target_temp
                self.mutex.unlock()
                step = (end_angle_gripper - start_angle_griper)/30.0

                for angle in np.arange(start_angle_griper, end_angle_gripper, step):
                    self.arm_robot.Control_Servo(0, 90 - angle)
                    time.sleep(0.01)
                
                self.arm_robot.Control_Servo(0, 90 - end_angle_gripper)
                self.signal_slow_motion_gripper_complete.emit()

            
            self.msleep(50)
        
        self.arm_robot.close()
        self.log_message.emit("[Arm Robot] Đã đóng cổng COM và dừng luồng.")


    
            # if self.target_point is not None:
            #     # theta1, theta2 , theta3, theta4 = self.arm_robot.read_angle_robot()
            #     # T = self.arm_robot.forward_kinematic(theta1, theta2, theta3, theta4)
            #     # yaw = np.degrees(np.arctan2(T[1,0], T[0,0]))

            #     # start_point = T[:3,3].flatten()
            #     # start_point = np.append(start_point, yaw)
            #     T_ee, start_point = self.arm_robot.read_current_pose_ee()

            #     end_point = self.target_point[:4]
            #     end_point = np.array(end_point, dtype= float)

            #     if self.flag_TCP_gripper:
            #         self.theta5_input = float(self.target_point[4])
            #         self.arm_robot.Control_Servo(0, self.theta5_input)

            #     self.log_message.emit(f"[Arm Robot] Bắt đầu di chuyển từ {start_point, self.theta5_input} đến {self.target_point}")

            #     self.arm_robot.implement_move_point(start_point, end_point, theta5= self.theta5_input, flag_move_joint= self.flag_move_joint, flag_TCP_gripper= self.flag_TCP_gripper)
                
            #     self.log_message.emit("[Arm Robot] Di chuyển hoàn tất")
            #     self.process_finished.emit("Move OK")

            #     self.target_point = None

            # self.msleep(100)

    
    @pyqtSlot(list)   # [x_end, y_end, z_end, yaw_end, theta5_end, flag_move_joint, flag_TCP_gripper]
    def start_move_process(self, end_point):
        # self.flag_move_joint = end_point[5]
        # self.flag_TCP_gripper = end_point[6]
        # self.target_point = end_point[:5]


        # T_ee, start_point = self.arm_robot.read_current_pose_ee()

        # end_point = self.target_point[:4]
        # end_point = np.array(end_point, dtype= float)
        # self.theta5_input = float(self.target_point[4])

        # if self.flag_TCP_gripper:
        #     self.arm_robot.Control_Servo(0, self.theta5_input)

        # self.log_message.emit(f"[Arm Robot] Bắt đầu di chuyển từ {start_point, self.theta5_input} đến {self.target_point}")

        # self.arm_robot.implement_move_point(start_point, end_point, theta5= self.theta5_input, flag_move_joint= self.flag_move_joint, flag_TCP_gripper= self.flag_TCP_gripper)
        
        # self.log_message.emit("[Arm Robot] Di chuyển hoàn tất")
        # self.process_move_finished.emit(True)

        self.mutex.lock()
        self.target_point_data = end_point
        self.is_new_move_request = True
        self.mutex.unlock()
        self.log_message.emit("[Arm Robot] Đã nhận lệnh di chuyển mới")

    @pyqtSlot(float)   # set góc quay của camera
    def set_angle_camera(self, angle):
        # self.mutex.lock()
        # self.angle_camera = angle
        # self.mutex.unlock()

        if self.arm_robot:
            self.angle_camera = angle

            # output_angle = (7.0/9.0)*self.angle_camera + 3.0
            output_angle = (37.0/45.0)*self.angle_camera +3


            print("self.angle_camera in set_angle_camera: ", self.angle_camera)

            self.arm_robot.Control_Servo(1, output_angle)
            self.log_message.emit("[Arm Robot] Đã nhận góc thiết lập camera")
            self.signal_set_angle_camera_complete.emit()

    @pyqtSlot(float)
    def set_angle_open_gripper(self, theta5):
        if self.arm_robot:
            self.arm_robot.Control_Servo(0, 90.0 - theta5)
            self.theta5_input = theta5
            self.log_message.emit("[Arm Robot] Đã nhận được góc mở gripper")
            self.signal_set_angle_open_gripper_complete.emit()

            

    @pyqtSlot(float)
    def implement_slow_motion_gripper(self, end_angle):
        self.mutex.lock()
        self.theta5_target_temp = end_angle
        self.is_request_slow_motion_gripper = True
        self.mutex.unlock()
        self.log_message.emit("[Arm Robot] Đã nhận lệnh thực hiện mode slow motion gripper")


    
    @pyqtSlot()
    def send_pose_ee_arm_robot(self):
        print("[Arm Robot] self.arm_robot: ", self.arm_robot)
        if self.arm_robot:
            T_ee, current_point_ee = self.arm_robot.read_current_pose_ee()
            self.signal_send_data_pose_ee_arm_robot.emit([T_ee.tolist(), current_point_ee.tolist()])
            self.log_message.emit("[Arm Robot] Đã gửi pose end effector")

    @pyqtSlot()
    def send_T_ee2cam_robot(self):
        if self.arm_robot:
            T_ee, current_point_ee = self.arm_robot.read_current_pose_ee()
            print("self.angle_camera: ", self.angle_camera)
            T_ee2cam = self.arm_robot.cal_T_ee2cam(T_ee, self.angle_camera)
            self.singal_send_T_ee2cam_arm_robot.emit(T_ee2cam.tolist())

            self.log_message.emit("[Arm Robot] Đã gửi T_ee2cam")
            



    @pyqtSlot(float)
    def handle_get_pose_request(self, timestamp_from_workflow): # for localization
        if self.arm_robot:
            T_ee, _ = self.arm_robot.read_current_pose_ee()
            # Gửi kết quả VÀ gửi KÈM LẠI timestamp đã nhận
            self.signal_send_data_pose_ee_arm_robot_for_localization.emit(T_ee.tolist(), timestamp_from_workflow)

    
    
    def stop(self):
        self._running = False
        # self.arm_robot.close()
        self.log_message.emit("[Arm Robot] Luồng điều khiển đã dừng")
        self.wait()  # Chờ cho đến khi luồng thực sự kết thúc


        