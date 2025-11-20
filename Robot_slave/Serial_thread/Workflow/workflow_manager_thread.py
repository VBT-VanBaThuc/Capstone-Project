import numpy as np
import time

from PyQt5.QtCore import QThread, pyqtSignal, pyqtSlot, QTimer
from enum import Enum, auto
# from Stereo_Rectification.detect_pose_box import cal_disparity
# from Camera_thread.detect_pose_box.detect_pose_box_v3 import Detect_pose_box
from Camera_thread.detect_pose_box.detect_pose_box_v4 import Detect_pose_box




class SystemMode(Enum):
    IDLE = auto()

    DRAWER_PICK_AND_PLACE = auto()
    BOX_PICK_AND_PLACE = auto()
    PUSH_DRAWER = auto()
    UNLOADING_BOX = auto()

    PERFORMANCE_LOCALIZATION = auto()
    GET_LOCAL_POSE = auto()
    # EXECUTING_MANIPULATION_TASK = auto()

class FullPickupProcessStep(Enum):
    IDLE = auto()
    PULLING_DRAWER = auto()
    PICKING_BOX = auto()
    PUSHING_DRAWER = auto()
    FINISHED = auto()
    ERROR = auto()

# CẤP 2: Các bước/trạng thái con của từng nhiệm vụ
class PullingDrawerTask(Enum):
    IDLE = auto()
    START = auto()
    MOVING_TO_SCAN_POS = auto()
    # ...
    PERFORMING_ARUCO_CALCULATION = auto() # << Trạng thái chứa quy trình con
    # ...
    MOVING_TO_POINT1 = auto()
    MOVING_TO_POINT2 = auto()
    MOVING_TO_POINT3 = auto()
    MOVING_TO_POINT4 = auto()
    MOVING_TO_POINT4_1 = auto()
    MOVING_TO_POINT4_2 = auto()
    MOVING_TO_POINT5 = auto()
    CLOSE_GRIPPER_SLOW = auto()
    MOVING_TO_POINT6 = auto()
    MOVING_TO_POINT7 = auto()
    MOVING_TO_POINT8 = auto()

    FINISHED = auto()
    ERROR = auto()

class PickBoxTask(Enum):
    IDLE = auto()
    START = auto()
    MOVING_TO_SCAN_BOX_POSITION = auto()
    CLOSE_GRIPPER_1 = auto()
    SET_ANGLE_CAMERA = auto()
    PERFORMING_BOX_CALCULATION = auto()
    MOVING_TO_PRE_POSITION_BOX = auto()
    MOVING_TO_POSITION_BOX = auto()

    MOVING_TO_POINT1 = auto()
    MOVING_TO_POINT2 = auto()
    MOVING_TO_POINT2_1 = auto()
    MOVING_TO_POINT3 = auto()
    MOVING_TO_POINT4 = auto()

    FINISHED =auto()
    ERROR = auto()

class PushDrawerTask(Enum):
    IDLE = auto()
    START = auto()

    CLOSE_GRIPPER1 = auto()
    MOVING_TO_POINT1 = auto()
    MOVING_TO_POINT2 = auto()
    MOVING_TO_POINT3 = auto()
    OPEN_GRIPPER_SLOW = auto()
    MOVING_TO_POINT4 = auto()
    MOVING_TO_POINT5 = auto()
    CLOSE_GRIPPER2 = auto()
    MOVING_TO_POINT6 = auto()
    MOVING_TO_POINT7 = auto()

    FINISHED = auto()
    ERROR = auto()

class UnloadingBoxTask(Enum):
    START = auto()
    IDLE = auto()
    MOVING_TO_SCAN_POS = auto()
    PERFORMING_CALCULATION = auto()
    
    START_BOX_STATE = auto()
    START_ARUCO_STATE = auto()

    MOVING_TO_SCAN_BOX_POS_ON_MECANUM = auto()
    PERFORMING_POSE_BOX = auto()
    MOVING_TO_PRE_POS_BOX = auto()
    MOVING_TO_POS_BOX = auto()

    MOVING_TO_POINT1 = auto()

    MOVING_TO_POINT1_BOX = auto()
    MOVING_TO_POINT2_BOX = auto()
    MOVING_TO_POINT3_BOX = auto()

    MOVING_TO_POINT1_ARUCO = auto()
    MOVING_TO_POINT2_ARUCO = auto() 

    MOVING_TO_POINT2 = auto()

    MOVING_TO_PRE_FINISHED = auto()



    FINISHED = auto()
    ERROR = auto()

class CalPoseArUco_BoxState(Enum):
    IDLE = auto()
    GET_POSE_EE_ARM_ROBOT = auto() # Lấy pose end effector robot
    SET_ANGLE_CAMERA = auto()
    GET_T_ee2cam_ROBOT = auto()
    GET_FRAME_CAMERA_STEREO1 = auto()
    DETECT_AND_CAL_POSE_BOX1 = auto()

    GET_POSE_ARUCO_CAMERA = auto()
    DETECT_AND_CAL_POSE_ARUCO = auto()

    GET_FRAME_CAMERA_STEREO2 = auto()
    GET_T_EE_ROBOT2 = auto()
    DETECT_AND_CAL_POSE_BOX2 = auto()



    


    



class CalPoseBoxSubState(Enum):
    IDLE = auto()
    GET_POSE_EE_ARM_ROBOT = auto()
    GET_T_ee2cam_ROBOT = auto()
    GET_FRAME_CAMERA_STEREO = auto()
    DETECT_AND_CAL_POSE_BOX = auto()
    PERFORMING_FINAL_CALCULATION = auto()  





class CalcSubState(Enum):
    IDLE = auto()
    GET_POSE_EE_ARM_ROBOT = auto() # Lấy pose end effector robot
    SET_ANGLE_CAMERA = auto()
    GET_POSE_ARUCO_CAMERA = auto()
    GET_T_ee2cam_ROBOT = auto()
    PERFORMING_FINAL_CALCULATION = auto()  


class Setup_init(Enum):
    IDLE = auto()
    START = auto()
    MOVING_ARM_ROBOT_DEFAULT_POSITION = auto()
    SET_ANGLE_CAMERA = auto()
    GET_T_ee2cam_ROBOT = auto()
    COMPLETE = auto()
    FINISH = auto()









class WorkflowManagerQThread(QThread):
    #camera
    cmd_detect_aruco = pyqtSignal(int) # id,  corner


    #robot 
    cmd_move_arm_robot = pyqtSignal(list)
    cmd_control_gripper = pyqtSignal(float) 
    cmd_get_pose_arm_robot = pyqtSignal()
    cmd_control_angle_camera = pyqtSignal(float)
    cmd_get_T_ee2cam_arm_robot = pyqtSignal()
    cmd_get_frameLR_camera_stereo = pyqtSignal()

    cmd_get_frame_camera_from_signal_timer = pyqtSignal()
    cmd_implement_slow_motion_gripper = pyqtSignal(float)
    cmd_set_angle_open_gripper = pyqtSignal(float)

    cmd_set_localization_active = pyqtSignal(bool)
    cmd_get_pose_arm_robot_for_localization = pyqtSignal(float) 



    # send data to network
    send_localization_data = pyqtSignal(dict)
    log_message = pyqtSignal(str)
    send_data_to_network = pyqtSignal(dict) 

    def __init__(self):
        super().__init__()

        self.detect_box = Detect_pose_box()

        self.current_task = SystemMode.IDLE

        
        self.drawer_task_step = PullingDrawerTask.IDLE
        self.calc_substate = CalcSubState.IDLE
        self.pick_box_task = PickBoxTask.IDLE
        self.calc_box_substate = CalPoseBoxSubState.IDLE
        self.push_drawer_task = PushDrawerTask.IDLE
        self.unloading_task = UnloadingBoxTask.IDLE
        self.cal_pose_aruco_box_substate = CalPoseArUco_BoxState.IDLE

        self.setup_init_task = Setup_init.IDLE



        self.Tee_arm_robot = None
        self.T_aruco_in_cam = None
        self.T_ee2cam = None
        self.T_ee2cam_inv = None
        self.T_aruco_in_base = None
        self.frameL = None
        self.frameR = None

        # các biến lưu trữ
        self.theta5_input = 20.0
        self.yaw_aruco = 0.0
        self.end_point_pull_drawer = None # [150, 0, 100, 0]
        self.end_half_point_pull_drawer = None
        self.start_point_push_drawer = None
        self.start_half_point_push_drawer = None
        self.point_target_aruco_drawer = None
        self.onboard_pose = None
        self.onboard_pose_cam_in_world = None 
        self.pending_results = {}

        #cal_pose_box
        self.center_box_in_cam = None
        self.yaw_box = None
        self.center_box_in_base = None
        self.real_world_width = None
        self.real_world_length = None

        #unloading
        self.left_most_box = []
        self.id_box = None
        self.T_box0_in_cam = None
        self.T_box0_in_base = None
        self.yaw_box_in_base = None
        self.T_box0_to_boxf = None
        self.T_boxf_in_base = None
        self.T_boxf_in_base_temp = None
        self.id_table = None
        self.aruco_standard = None
        self.yaw_standard = None

        self.T_box_in_mecanum_in_base = None
        self.yaw_box_in_mecanum_in_base = None

        # Timer
        # self.pose_stream_timer = QTimer(self)
        # self.pose_stream_timer.setInterval(33)
        # self.pose_stream_timer.timeout.connect(self._on_timer_tick_request_pose)
        

        self.id_aruco = 9
        self.id_drawer = None
        # self.id_drawer =0

        # dictionary chuyển đổi trạng thái pull drawer
        self.pull_drawer_transitions = {
            PullingDrawerTask.MOVING_TO_SCAN_POS: PullingDrawerTask.PERFORMING_ARUCO_CALCULATION,
            PullingDrawerTask.MOVING_TO_POINT1: PullingDrawerTask.MOVING_TO_POINT2,
            PullingDrawerTask.MOVING_TO_POINT2: PullingDrawerTask.MOVING_TO_POINT3,
            PullingDrawerTask.MOVING_TO_POINT3: PullingDrawerTask.MOVING_TO_POINT4,
            PullingDrawerTask.MOVING_TO_POINT4: PullingDrawerTask.MOVING_TO_POINT4_1,
            PullingDrawerTask.MOVING_TO_POINT4_1: PullingDrawerTask.MOVING_TO_POINT4_2,
            PullingDrawerTask.MOVING_TO_POINT4_2: PullingDrawerTask.MOVING_TO_POINT5,
            PullingDrawerTask.MOVING_TO_POINT5: PullingDrawerTask.CLOSE_GRIPPER_SLOW,
            PullingDrawerTask.MOVING_TO_POINT6: PullingDrawerTask.MOVING_TO_POINT7,
            PullingDrawerTask.MOVING_TO_POINT7: PullingDrawerTask.FINISHED,
        }

        # dictionary chuyển đổi trạng thái pick box
        self.pick_box_transitions = {
            PickBoxTask.MOVING_TO_SCAN_BOX_POSITION: PickBoxTask.PERFORMING_BOX_CALCULATION,
            PickBoxTask.MOVING_TO_PRE_POSITION_BOX: PickBoxTask.MOVING_TO_POSITION_BOX,
            PickBoxTask.MOVING_TO_POSITION_BOX: PickBoxTask.MOVING_TO_POINT1,
            PickBoxTask.MOVING_TO_POINT1: PickBoxTask.MOVING_TO_POINT2,
            PickBoxTask.MOVING_TO_POINT2: PickBoxTask.MOVING_TO_POINT2_1,
            PickBoxTask.MOVING_TO_POINT2_1: PickBoxTask.MOVING_TO_POINT3,
            PickBoxTask.MOVING_TO_POINT3: PickBoxTask.MOVING_TO_POINT4,
            PickBoxTask.MOVING_TO_POINT4: PickBoxTask.FINISHED
        }

        # dictionary  chuyển đổi trạng thái push box
        self.push_drawer_transitions = {
            PushDrawerTask.MOVING_TO_POINT1: PushDrawerTask.MOVING_TO_POINT2,
            PushDrawerTask.MOVING_TO_POINT2: PushDrawerTask.MOVING_TO_POINT3,
            PushDrawerTask.MOVING_TO_POINT3: PushDrawerTask.OPEN_GRIPPER_SLOW, # Chuyển sang bước không phải di chuyển
            # Lưu ý: OPEN_GRIPPER_SLOW không phải là bước di chuyển
            PushDrawerTask.MOVING_TO_POINT4: PushDrawerTask.MOVING_TO_POINT5,
            PushDrawerTask.MOVING_TO_POINT5: PushDrawerTask.CLOSE_GRIPPER2, # Chuyển sang bước không phải di chuyển
            PushDrawerTask.MOVING_TO_POINT6: PushDrawerTask.FINISHED,
        }

        self.unloading_box_transitions = {
            UnloadingBoxTask.MOVING_TO_SCAN_POS: UnloadingBoxTask.PERFORMING_CALCULATION,
            UnloadingBoxTask.MOVING_TO_SCAN_BOX_POS_ON_MECANUM: UnloadingBoxTask.PERFORMING_POSE_BOX,
            UnloadingBoxTask.MOVING_TO_PRE_POS_BOX : UnloadingBoxTask.MOVING_TO_POS_BOX,
            UnloadingBoxTask.MOVING_TO_POS_BOX: UnloadingBoxTask.MOVING_TO_POINT1,
            UnloadingBoxTask.MOVING_TO_POINT1 : UnloadingBoxTask.MOVING_TO_POINT1_BOX,
            
            #có box
            UnloadingBoxTask.MOVING_TO_POINT1_BOX: UnloadingBoxTask.MOVING_TO_POINT2_BOX,
            UnloadingBoxTask.MOVING_TO_POINT2_BOX: UnloadingBoxTask.MOVING_TO_POINT3_BOX,
            UnloadingBoxTask.MOVING_TO_POINT3_BOX: UnloadingBoxTask.MOVING_TO_POINT2,
            
            #không có box
            UnloadingBoxTask.MOVING_TO_POINT1_ARUCO: UnloadingBoxTask.MOVING_TO_POINT2_ARUCO,
            UnloadingBoxTask.MOVING_TO_POINT2_ARUCO: UnloadingBoxTask.MOVING_TO_POINT2,

            UnloadingBoxTask.MOVING_TO_POINT2: UnloadingBoxTask.MOVING_TO_PRE_FINISHED,
            UnloadingBoxTask.MOVING_TO_PRE_FINISHED : UnloadingBoxTask.FINISHED

        }

    def run(self):
        self.exec_()

    # @pyqtSlot(dict)
    # def on_network_command(self, command):
    #     print('command: ', command)
    #     cmd_name = command.get("command_name")
    #     print("cmd_name: ", cmd_name)
    #     print("self.current_task: ", self.current_task)

    #     if self.current_task != SystemMode.IDLE:
    #         self.log_message.emit(f"Lỗi: Hệ thống đang bận với nhiệm vụ {self.current_task.name}, không thể bắt đầu lệnh '{cmd_name}'.")
    #         response = {"type": "COMMAND_REJECTED", "reason": "Client is busy", "current_task": self.current_task.name}
    #         self.send_data_to_network.emit(response)
            
    #         return
        
    #     # các task chính:
    #     if cmd_name == "START_FULL_PICK":
    #         self.current_task = SystemMode.DRAWER_PICK_AND_PLACE
    #         self.drawer_task_step = PullingDrawerTask.START

    #         # Báo cho Server biết mình đã bắt đầu nhiệm vụ mới
    #         status_update = {"type": "STATUS_UPDATE", "status": "BUSY", "task": self.current_task.name}
    #         self.send_data_to_network.emit(status_update)
    #         self._execute_drawer_task_step()


    #     elif cmd_name == "START_LOCALIZATION":
    #         self.current_task = SystemMode.PERFORMANCE_LOCALIZATION
    #         self.cmd_control_angle_camera.emit(90)

    #     elif cmd_name == "START_POSE_STREAM":
    #         self.log_message.emit("Server yêu cầu vị trí. Bắt đầu tính toán...")

    #         if self.current_task != SystemMode.PERFORMANCE_LOCALIZATION or self.T_ee2cam is None:
    #             self.log_message.emit("Lỗi: Phải chạy START_LOCALIZATION trước để hiệu chỉnh.")
    #             return
            
    #         self.log_message.emit("Server yêu cầu vị trí. Bắt đầu streaming...")
    #         self.cmd_set_localization_active.emit(True)
        
    #     elif cmd_name == "STOP_POSE_STREAM":
    #         # self.pose_stream_timer.stop()
    #         self.cmd_set_localization_active.emit(False)
    #         self.current_task = SystemMode.IDLE
            

    #     elif cmd_name == "CANCEL_TASK":
    #         self.current_task = SystemMode.IDLE
    #         self.drawer_task_step = PullingDrawerTask.IDLE
    #         self.calc_substate =CalcSubState.IDLE

    # def set_pose_arm_robot_init(self):
    #     flag_move_joint = True
    #     flag_TCP_gripper = False
    #     target_point = [150, 0, 80, 90, self.theta5_input, flag_move_joint, flag_TCP_gripper]

    #     # self.cmd_control_gripper.emit(self.theta5_input)
    #     # self.cmd_control_angle_camera.emit(0.0)
    #     self.cmd_move_arm_robot.emit(target_point)

    @pyqtSlot(dict)
    def on_network_command(self, command):
        print('command: ', command)
        cmd_name = command.get("command_name")
        print("cmd_name: ", cmd_name)
        print("self.current_task: ", self.current_task)

        if self.setup_init_task == Setup_init.COMPLETE:
            if cmd_name == "START_POSE_STREAM":
                # if self.T_ee2cam_inv is None:
                #     self.log_message.emit("Lỗi logic: chưa có T_ee2cam_inv.")

                #     self.current_task = SystemMode.IDLE
                #     return
                
                self.log_message.emit("[Workflow] Sever yêu cầu gửi vị trí....")
                self.cmd_set_localization_active.emit(True)
                
            
            elif cmd_name == "STOP_POSE_STREAM":
                self.log_message.emit("Dừng streaming pose")
                self.cmd_set_localization_active.emit(False)
                
            
            elif cmd_name == "CANCEL_TASK":
                self.log_message.emit("Hủy mode định vị local, về mode IDLE")
                self.cmd_set_localization_active.emit(False)
                self.current_task = SystemMode.IDLE

                response = {"type": "STATUS_UPDATE", "status": "COMPLETE_CANCEL_LOCALIZATION_TASK_IN_CLIENT", "current_mode": self.current_task.name} 
                self.send_data_to_network.emit(response)
                
            
            # else:
            #     self.log_message.emit(f"Lệnh {cmd_name} không hợp lệ khi đang ở mode định vị.")
                
            #     response = {"type": "COMMAND_REJECTED", "reason": "Invalid command for current mode", "current_mode": self.current_task.name} 
            #     self.send_data_to_network.emit(response)

            # return

        if cmd_name == "START_LOCALIZATION" and self.setup_init_task == Setup_init.IDLE :
            self.log_message.emit("Bắt đầu quy trình thiết lập để cho phần định vị...")
            self.setup_init_task = Setup_init.START
            self._execute_setup_init_step()

        
        if self.current_task != SystemMode.IDLE:
            self.log_message.emit(f"Lỗi: Hệ thống đang bận với nhiệm vụ {self.current_task.name}, không thể bắt đầu lệnh '{cmd_name}'.")
            response = {"type": "COMMAND_REJECTED", "reason": "Client is busy", "current_task": self.current_task.name}
            self.send_data_to_network.emit(response)
            return
        
        if cmd_name == "START_FULL_PICKUP":
            self.current_task = SystemMode.DRAWER_PICK_AND_PLACE
            self.drawer_task_step = PullingDrawerTask.START
            self.setup_init_task = Setup_init.IDLE
            
            self.T_ee2cam_inv = None

            self.id_drawer = command.get("id_drawer")

            self._execute_drawer_task_step()


            # self.current_task = SystemMode.BOX_PICK_AND_PLACE
            # self.pick_box_task = PickBoxTask.START
            # self._execute_pick_box_task_step()

        # elif cmd_name == "START_LOCALIZATION" and self.setup_init_task == :
        #     self.log_message.emit("Bắt đầu quy trình thiết lập để cho phần định vị...")
        #     flag_move_joint = True
        #     flag_TCP_gripper = False
        #     target_point = [150, 0, 80, 90, self.theta5_input, flag_move_joint, flag_TCP_gripper]
        #     self.cmd_move_arm_robot.emit(target_point)
        elif cmd_name == "START_UNLOADING":
            self.current_task = SystemMode.UNLOADING_BOX
            self.unloading_task = UnloadingBoxTask.START
            self.setup_init_task = Setup_init.IDLE
            
            self.T_ee2cam_inv = None

            self.id_table = command.get("id_table")

            self._execute_unloading_step()


        else:
            self.log_message.emit(f"Lệnh '{cmd_name}' không xác định hoặc không hợp lệ khi đang ở trạng thái IDLE.")


    @pyqtSlot(object)
    def receive_poses_aruco_local_from_camera(self, T_cam_in_world_raw):
        response = {
            "type": "ONBOARD_ARUCO_POSES",
            "T_cam_in_world": T_cam_in_world_raw.tolist(),
            "timestamp": time.time() # Gửi kèm timestamp
        }
        print("response: ", response)
        self.send_data_to_network.emit(response)
        # pass

    
    @pyqtSlot(float)
    def on_new_frame_trigger(self, timestamp): 
        # Khởi tạo một entry mới cho lần tính toán này
        self.pending_results[timestamp] = {'cam_pose': None, 'arm_pose': None}
        # Yêu cầu pose của tay máy, gửi kèm timestamp
        self.cmd_get_pose_arm_robot_for_localization.emit(timestamp)

    @pyqtSlot(object, float)
    def receive_cam_pose_for_localization(self, T_cam_in_world, timestamp):
        if timestamp in self.pending_results:
            self.pending_results[timestamp]['cam_pose'] = T_cam_in_world
            self.check_and_calculate_final_pose(timestamp)

    @pyqtSlot(list, float)
    def receive_pose_ee_arm_robot_for_localization(self, list_pose, timestamp):
        if timestamp in self.pending_results:
            self.pending_results[timestamp]['arm_pose'] = list_pose
            self.check_and_calculate_final_pose(timestamp)

    def check_and_calculate_final_pose(self, timestamp):
        result = self.pending_results[timestamp]
        if result['cam_pose'] is not None and result['arm_pose'] is not None:
            T_cam_in_world = np.asarray(result['cam_pose'])
            T_ee_in_base = np.asarray(result['arm_pose'])

            T_cam_in_ee_inv = self.T_ee2cam_inv  #T_ee2cam là T_cam_in_ee

            # Nghịch đảo T_ee_in_base
            T_ee_in_base_inv = self._fast_inverse_SE3(T_ee_in_base)

            # T_base_in_world = T_cam_in_world * inverse(T_cam_in_ee) * inverse(T_ee_in_base)
            T_base_in_world = T_cam_in_world @ T_cam_in_ee_inv @ T_ee_in_base_inv
            print(f"Tính toán hoàn tất cho timestamp {timestamp}")
            response = {
                "type": "BASE_POSE_IN_WORLD",
                "T_base_in_world": T_base_in_world.tolist(),
                "timestamp": time.time()
            }
            self.send_data_to_network.emit(response)
            print("Đã gửi Base Pose:", response)

            # Xóa entry đã xử lý xong
            del self.pending_results[timestamp]

    def _fast_inverse_SE3(self, T): #nhanh hơn so với np.linalg.inv()
        R_inv = T[:3, :3].T
        t_inv = -R_inv @ T[:3, 3]
        T_inv = np.eye(4, dtype=np.float32)
        T_inv[:3, :3] = R_inv
        T_inv[:3, 3] = t_inv
        return T_inv
    

    
    def _execute_setup_init_step(self):
        step = self.setup_init_task
        print("[Workflow] setup_init_task: ", self.setup_init_task.name)

        if step == Setup_init.START:
            print("[Workflow] setup_init_task: ", self.setup_init_task.name)
            self.setup_init_task = Setup_init.MOVING_ARM_ROBOT_DEFAULT_POSITION
            self._execute_setup_init_step()

        elif step == Setup_init.MOVING_ARM_ROBOT_DEFAULT_POSITION:
            print("[Workflow] setup_init_task: ", self.setup_init_task.name)
            flag_move_joint = True
            flag_TCP_gripper = False
            target_point = [150, 0, 80, 90, self.theta5_input, flag_move_joint, flag_TCP_gripper]
            self.cmd_move_arm_robot.emit(target_point)

        elif step == Setup_init.SET_ANGLE_CAMERA:
            print("[Workflow] setup_init_task: ", self.setup_init_task.name)
            self.cmd_control_angle_camera.emit(90.0)

        elif step == Setup_init.GET_T_ee2cam_ROBOT:
            print("[Workflow] setup_init_task: ", self.setup_init_task.name)
            self.cmd_get_T_ee2cam_arm_robot.emit()


        
            



    
    # STATE MACHINE LEVEL1
    def _execute_drawer_task_step(self):   #máy trạng thái nhiệm vụ kéo ngăn kéo
        step = self.drawer_task_step
        print("[Workflow] current_task: ", self.current_task.name)


        if step == PullingDrawerTask.START:
            print("[Workflow] PullingDrawerTask: ", self.drawer_task_step.name)
            self.drawer_task_step = PullingDrawerTask.MOVING_TO_SCAN_POS
            self._execute_drawer_task_step()

        elif step == PullingDrawerTask.MOVING_TO_SCAN_POS:
            print("[Workflow] PullingDrawerTask: ", self.drawer_task_step.name)

            self.theta5_input = 20.0 
            flag_move_joint = False
            flag_TCP_gripper = False
            target_point = [120, 0, 10, 90, self.theta5_input , flag_move_joint, flag_TCP_gripper]

            self.cmd_control_gripper.emit(self.theta5_input)
            self.cmd_move_arm_robot.emit(target_point)

        elif step == PullingDrawerTask.PERFORMING_ARUCO_CALCULATION:
            print("[Workflow] PullingDrawerTask: ", self.drawer_task_step.name)
            print("[Workflow] current_task: ", self.current_task.name)

            self.log_message.emit("[Drawer Task] Bắt đầu tính pose ArUco trong hệ tọa độ base...")
            self.calc_substate = CalcSubState.GET_POSE_EE_ARM_ROBOT
            # time.sleep(2)
            self._execute_calc_sub_step()

        elif step == PullingDrawerTask.MOVING_TO_POINT1:
            print("[Workflow] PullingDrawerTask: ", self.drawer_task_step.name)
            flag_move_joint = False
            flag_TCP_gripper = False
            target_point = [140, 0, 80, self.yaw_aruco, self.theta5_input, flag_move_joint, flag_TCP_gripper]
            self.cmd_move_arm_robot.emit(target_point)
        
        elif step == PullingDrawerTask.MOVING_TO_POINT2:
            print("[Workflow] PullingDrawerTask: ", self.drawer_task_step.name)
            self.theta5_input = 60.0
            flag_move_joint = False
            flag_TCP_gripper = True
            target_point = [self.T_aruco_in_base[0,3] + 20, self.T_aruco_in_base[1,3], self. T_aruco_in_base[2,3] + 70, self.yaw_aruco, self.theta5_input, flag_move_joint, flag_TCP_gripper]

            self.cmd_control_gripper.emit(self.theta5_input)
            self.cmd_move_arm_robot.emit(target_point)

        elif step == PullingDrawerTask.MOVING_TO_POINT3:
            print("[Workflow] PullingDrawerTask: ", self.drawer_task_step.name)

            # self.theta5_input = 60.0
            flag_move_joint = False
            flag_TCP_gripper = True
            target_point = [self.T_aruco_in_base[0,3] + 20, self.T_aruco_in_base[1,3], self. T_aruco_in_base[2,3]+30, self.yaw_aruco, self.theta5_input, flag_move_joint, flag_TCP_gripper]

            # self.cmd_control_gripper.emit(self.theta5_input)
            # time.sleep(5)
            self.cmd_move_arm_robot.emit(target_point)
        
        elif step == PullingDrawerTask.MOVING_TO_POINT4:
            print("[Workflow] PullingDrawerTask: ", self.drawer_task_step.name)

            flag_move_joint = False
            flag_TCP_gripper = True
            end_point = self.end_half_point_pull_drawer.tolist()
            end_point[2] +=30
            # target_point = end_point + [self.yaw_aruco, flag_move_joint, flag_TCP_gripper]
            target_point = end_point + [self.yaw_aruco, self.theta5_input, flag_move_joint, flag_TCP_gripper]

            # end_point = np.append(end_point, )
            # time.sleep(10)
            self.cmd_move_arm_robot.emit(target_point)

        elif step == PullingDrawerTask.MOVING_TO_POINT4_1:
            print("[Workflow] PullingDrawerTask: ", self.drawer_task_step.name)

            flag_move_joint = False
            flag_TCP_gripper = True
            end_point = self.end_half_point_pull_drawer.tolist()
            end_point[2] += 130
            # target_point = end_point + [self.yaw_aruco, flag_move_joint, flag_TCP_gripper]
            target_point = end_point + [self.yaw_aruco, self.theta5_input, flag_move_joint, flag_TCP_gripper]

            # end_point = np.append(end_point, )
            self.cmd_move_arm_robot.emit(target_point)
        
        elif step == PullingDrawerTask.MOVING_TO_POINT4_2:
            print("[Workflow] PullingDrawerTask: ", self.drawer_task_step.name)
            self.theta5_input = 18
            flag_move_joint = False
            flag_TCP_gripper = False
            end_point = self.end_half_point_pull_drawer.tolist()
            end_point[2] += 75
            end_point[0] -=10
            # target_point = end_point + [self.yaw_aruco, flag_move_joint, flag_TCP_gripper]
            target_point = end_point + [self.yaw_aruco, self.theta5_input, flag_move_joint, flag_TCP_gripper]

            self.cmd_control_gripper.emit(self.theta5_input)
            self.cmd_move_arm_robot.emit(target_point)
        
        elif step == PullingDrawerTask.MOVING_TO_POINT5:
            print("[Workflow] PullingDrawerTask: ", self.drawer_task_step.name)

            flag_move_joint = False
            flag_TCP_gripper = False
            end_point = self.end_half_point_pull_drawer.tolist()
            end_point[2] += 30.0
            end_point[0] -=10
            # end_point[]
            # target_point = end_point + [self.yaw_aruco, flag_move_joint, flag_TCP_gripper]
            target_point = end_point + [self.yaw_aruco, self.theta5_input, flag_move_joint, flag_TCP_gripper]
            self.cmd_move_arm_robot.emit(target_point)

        elif step == PullingDrawerTask.CLOSE_GRIPPER_SLOW:
            print("[Workflow] PullingDrawerTask: ", self.drawer_task_step.name)
            self.theta5_input = 10.0
            self.cmd_implement_slow_motion_gripper.emit(self.theta5_input)

        elif step == PullingDrawerTask.MOVING_TO_POINT6:
            print("[Workflow] PullingDrawerTask: ", self.drawer_task_step.name)

            flag_move_joint = False
            flag_TCP_gripper = False
            # self.theta5_input = 30
            end_point = self.end_point_pull_drawer.tolist()
            end_point[2] +=30
            target_point = end_point + [self.yaw_aruco, self.theta5_input, flag_move_joint, flag_TCP_gripper]
            # self.cmd_control_gripper.emit(self.theta5_input)
            self.cmd_move_arm_robot.emit(target_point)

        elif step == PullingDrawerTask.MOVING_TO_POINT7:
            print("[Workflow] PullingDrawerTask: ", self.drawer_task_step.name)

            flag_move_joint = False
            flag_TCP_gripper = False
            # self.theta5_input = 30
            end_point = self.end_point_pull_drawer.tolist()
            end_point[2] += 70
            target_point = end_point + [self.yaw_aruco, self.theta5_input, flag_move_joint, flag_TCP_gripper]
            # self.cmd_control_gripper.emit(self.theta5_input)
            # time.sleep(10)
            self.cmd_move_arm_robot.emit(target_point)

        
        elif step == PullingDrawerTask.FINISHED:
            print("[Workflow] PullingDrawerTask: ", self.drawer_task_step.name)

            self.drawer_task_step = PullingDrawerTask.IDLE
            # self.current_task = SystemMode.IDLE

            self.current_task = SystemMode.BOX_PICK_AND_PLACE
            self.pick_box_task = PickBoxTask.START
            self._execute_pick_box_task_step()

            # self.current_task = SystemMode.PUSH_DRAWER
            # self.push_drawer_task = PushDrawerTask.START
            # self._execute_push_drawer_step()
          

            # status_update = {"type": "PULLING_DRAWER", "status": "complete"}
            # self.send_data_to_network.emit(status_update)
            # self.log_message.emit("[Workflow] Nhiệm vụ kéo ngăn kéo hoàn thành. Hệ thống chuyển sang gắp box.")

        #STATE MACHINE LEVEL2
    def _execute_calc_sub_step(self):  #Calculate pose aruco in base
        sub_step = self.calc_substate 

        if sub_step == CalcSubState.GET_POSE_EE_ARM_ROBOT:
            print("[Workflow] sub_step:", self.calc_substate.name)
            self.cmd_get_pose_arm_robot.emit()

        elif sub_step == CalcSubState.SET_ANGLE_CAMERA:
            print("[Workflow] sub_step:", self.calc_substate.name)
            self.cmd_control_angle_camera.emit(45.0)

        elif sub_step == CalcSubState.GET_T_ee2cam_ROBOT:
            print("[Workflow] sub_step:", self.calc_substate.name)
            time.sleep(1)
            self.cmd_get_T_ee2cam_arm_robot.emit()

        elif sub_step == CalcSubState.GET_POSE_ARUCO_CAMERA:
            print("[Workflow] sub_step:", self.calc_substate.name)


            # self.cmd_detect_aruco.emit(self.id_drawer)
            print("self.id_drawer: ", self.id_drawer)
            # self.id_drawer = 9
            self.cmd_detect_aruco.emit(self.id_drawer)


        
        elif sub_step == CalcSubState.PERFORMING_FINAL_CALCULATION:
            print("[Workflow] sub_step:", self.calc_substate.name)


            self.T_aruco_in_base = np.asarray(self.Tee_arm_robot) @ np.asarray(self.T_ee2cam) @ np.asarray(self.T_aruco_in_cam)
            print("self.Tee_arm_robot: ", np.array(self.Tee_arm_robot))
            print("self.T_ee2cam: ", np.array(self.T_ee2cam))
            print("self.T_aruco_in_cam: ", np.array(self.T_aruco_in_cam))
            print("self.T_aruco_in_base: ", self.T_aruco_in_base)
            # self.calc_substate = CalcSubState.IDLE
            # self.drawer_task_step = DrawerTaskStep.IDLE

            if 230 <= self.T_aruco_in_base[0,3] < 320: # mm
                print(f"Khoảng cách từ aruco đến base robot = {self.T_aruco_in_base[0,3]:.2f} mm  =>  thỏa ")
                # T_aruco_in_base1 = T_aruco_in_base.copy()
                # vec_p_aruco = np.array([T_aruco_in_base1[0,2], T_aruco_in_base1[1,2], 0])
                self.yaw_aruco = np.degrees(np.arctan2(-self.T_aruco_in_base[1,2], -self.T_aruco_in_base[0,2]))
                x_aruco = self.T_aruco_in_base[0,3]
                y_aruco = self.T_aruco_in_base[1,3]
                z_aruco = self.T_aruco_in_base[2,3]

                self.point_target_aruco_drawer = [x_aruco, y_aruco, z_aruco]


                #trong mp Oxy base, tính điểm cuối ngăn kéo cách base 130mm
                vec_p_aruco = np.array([self.T_aruco_in_base[0,2], self.T_aruco_in_base[1,2]])
                point_xy_aruco = np.array([x_aruco, y_aruco])

                print("vec_p_aruco: ", vec_p_aruco)
                print("point_xy_aruco: ", point_xy_aruco)

                end_point_pull_drawer = vec_p_aruco*(x_aruco - 150) + point_xy_aruco
                end_half_point_pull_drawer = (end_point_pull_drawer + point_xy_aruco)/2


                self.end_point_pull_drawer = np.append(end_point_pull_drawer, z_aruco)
                self.end_half_point_pull_drawer = np.append(end_half_point_pull_drawer, z_aruco)

                self.start_point_push_drawer = self.end_point_pull_drawer.copy()
                self.start_half_point_push_drawer = self.end_half_point_pull_drawer.copy()


                print("end_point_pull_drawer: ", self.end_point_pull_drawer)
                print("end_half_point_pull_drawer: ", self.end_half_point_pull_drawer)

                print('yaw_aruco = ', self.yaw_aruco)

                self.log_message.emit("[Drawer Task] Đã xong việc tính pose ArUco trong hệ tọa độ base")

                # time.sleep(5)
                time.sleep(1)
                self.drawer_task_step = PullingDrawerTask.MOVING_TO_POINT1
                self._execute_drawer_task_step()

            else:
                print(f"Khoảng cách từ aruco đến base robot = {self.T_aruco_in_base[0,3]:.2f} mm  =>  Không thỏa ")
                self.drawer_task_step = PullingDrawerTask.ERROR




        
    def _execute_pick_box_task_step(self):
        step = self.pick_box_task

        if step == PickBoxTask.START:
            print("[Workflow] PickBoxTask: ", self.pick_box_task.name)

            self.pick_box_task = PickBoxTask.SET_ANGLE_CAMERA
            self._execute_pick_box_task_step()

        elif step == PickBoxTask.SET_ANGLE_CAMERA:
            self.theta5_input = 5.0 
            self.cmd_control_gripper.emit(self.theta5_input)
            self.cmd_control_angle_camera.emit(0.0)
            

        elif step == PickBoxTask.MOVING_TO_SCAN_BOX_POSITION:
            print("[Workflow] PickBoxTask: ", self.pick_box_task.name)

            # self.theta5_input = 20.0 
            flag_move_joint = True
            flag_TCP_gripper = False
            y = self.end_point_pull_drawer[1]
            target_point = [150, y, 180, 0, self.theta5_input, flag_move_joint, flag_TCP_gripper]  # hướng camera về giữa ngăn kéo

            # self.cmd_control_gripper.emit(self.theta5_input)
            # self.cmd_control_angle_camera.emit(0.0)
            self.cmd_move_arm_robot.emit(target_point)

        elif step == PickBoxTask.PERFORMING_BOX_CALCULATION:
            print("[Workflow] PickBoxTask: ", self.pick_box_task.name)

            self.calc_box_substate = CalPoseBoxSubState.GET_POSE_EE_ARM_ROBOT
            self._execute_calc_box_sub_step()

        elif step == PickBoxTask.MOVING_TO_PRE_POSITION_BOX:
            print("[Workflow] PickBoxTask: ", self.pick_box_task.name)

            self.theta5_input = np.degrees(np.arcsin(((self.real_world_width-3)/2)/6)) + 25
            print("self.theta5_input calculator:", self.theta5_input)
            # time.sleep(10)
            time.sleep(1)
            # self.theta5_input = 50.0
            self.cmd_control_gripper.emit(self.theta5_input)

            # self.center_box_in_base = self.center_box_in_base.flatten()
            # self.center_box_in_base[2] += 80.0
            end_point = self.center_box_in_base.copy()
            end_point[2] += 80.0
            end_point[0] += 7.0

            # self.center_box_in_base = np.array([self.center_box_in_base[:3]])
            # self.center_box_in_base = self.center_box_in_base.tolist()

            flag_move_joint = True
            flag_TCP_gripper = False
            target_point = end_point + [self.yaw_box, self.theta5_input, flag_move_joint, flag_TCP_gripper]
            self.cmd_move_arm_robot.emit(target_point)

        elif step == PickBoxTask.MOVING_TO_POSITION_BOX:
            print("[Workflow] PickBoxTask: ", self.pick_box_task.name)

            # self.theta5_input = np.degrees(np.arcsin(((self.real_world_width-3)/2)/6)) + 5 + 20
            # time.sleep(5)
            # self.theta5_input = 50.0
            # self.cmd_control_gripper.emit(self.theta5_input)

            # self.center_box_in_base = self.center_box_in_base.flatten()
            # self.center_box_in_base[2] -= 20.0
            end_point = self.center_box_in_base.copy()
            end_point[2] -=20.0
            end_point[0] += 7.0

            # self.center_box_in_base = np.array([self.center_box_in_base[:3]])
            # self.center_box_in_base = self.center_box_in_base.tolist()

            flag_move_joint = False
            flag_TCP_gripper = False
            target_point = end_point + [self.yaw_box, self.theta5_input, flag_move_joint, flag_TCP_gripper]
            self.cmd_move_arm_robot.emit(target_point)

        elif step == PickBoxTask.MOVING_TO_POINT1:
            print("[Workflow] PickBoxTask: ", self.pick_box_task.name)

            self.theta5_input = 27.0
            flag_move_joint = False
            flag_TCP_gripper = False
            # self.center_box_in_base[2] +=100.0
            end_point = [self.center_box_in_base[0], self.center_box_in_base[1], 150.0]
            target_point = end_point + [self.yaw_box, self.theta5_input, flag_move_joint, flag_TCP_gripper]

            self.cmd_control_gripper.emit(self.theta5_input)
            time.sleep(1)
            self.cmd_move_arm_robot.emit(target_point)

        elif step == PickBoxTask.MOVING_TO_POINT2:
            print("[Workflow] PickBoxTask: ", self.pick_box_task.name)

            # self.theta5_input
            flag_move_joint = True
            flag_TCP_gripper = False
            target_point = [0, -170, 150, -90, self.theta5_input, flag_move_joint, flag_TCP_gripper]
            self.cmd_move_arm_robot.emit(target_point)

        elif step == PickBoxTask.MOVING_TO_POINT2_1:
            print("[Workflow] PickBoxTask: ", self.pick_box_task.name)

            # self.theta5_input
            flag_move_joint = True
            flag_TCP_gripper = False
            target_point = [0, -170, 45, -90, self.theta5_input, flag_move_joint, flag_TCP_gripper]
            self.cmd_move_arm_robot.emit(target_point)

        elif step == PickBoxTask.MOVING_TO_POINT3:
            print("[Workflow] PickBoxTask: ", self.pick_box_task.name)
            
            time.sleep(1)
            self.theta5_input = 60.0
            self.cmd_control_gripper.emit(self.theta5_input)
            # time.sleep(10)
            time.sleep(1)

            

            flag_move_joint = True
            flag_TCP_gripper = False
            target_point = [0, -170, 180, -90, self.theta5_input, flag_move_joint, flag_TCP_gripper]
            self.cmd_move_arm_robot.emit(target_point)


        elif step == PickBoxTask.MOVING_TO_POINT4:
            self.theta5_input = 20.0
            self.cmd_control_gripper.emit(self.theta5_input)
            # time.sleep(1)

            flag_move_joint = True
            flag_TCP_gripper = False
            target_point = [150, 0, 180, 90, self.theta5_input, flag_move_joint, flag_TCP_gripper]
            self.cmd_move_arm_robot.emit(target_point)

        elif step == PickBoxTask.FINISHED:
            print("[Workflow] PickBoxTask: ", self.pick_box_task.name)

            # self.current_task = SystemMode.IDLE
            self.pick_box_task = PickBoxTask.IDLE


            self.push_drawer_task = PushDrawerTask.START
            self.current_task = SystemMode.PUSH_DRAWER
            self._execute_push_drawer_step()

            # status_update = {"type": "STATUS_UPDATE", "status": "IDLE"}
            # self.send_data_to_network.emit(status_update)
            # self.log_message.emit("[Workflow] Nhiệm vụ hoàn thành. Hệ thống trở về trạng thái IDLE.")












    

    def _execute_calc_box_sub_step(self):
        substep = self.calc_box_substate

        if substep == CalPoseBoxSubState.GET_POSE_EE_ARM_ROBOT:
            self.cmd_get_pose_arm_robot.emit()

        elif substep == CalPoseBoxSubState.GET_T_ee2cam_ROBOT:
            self.cmd_get_T_ee2cam_arm_robot.emit()

        elif substep == CalPoseBoxSubState.GET_FRAME_CAMERA_STEREO:
            self.cmd_get_frameLR_camera_stereo.emit()

        elif substep == CalPoseBoxSubState.DETECT_AND_CAL_POSE_BOX:
            data_box_list = self.detect_box.cal_pose_box_v2(self.frameL, self.frameR, side_to_measure="long")

            if len(data_box_list):
                leftmost_box = min(data_box_list, key = lambda item:item[1][0])
                # min(data_box_list, key = lambda item:item[1][0])
                id_box, self.center_box_in_cam, self.yaw_box, self.real_world_length, self.real_world_width = leftmost_box

                if self.yaw_box > 90:
                    self.yaw_box = self.yaw_box - 180   
                
                yaw_ee = np.degrees(np.arctan2(self.end_point_pull_drawer[1], 150.0))
                self.yaw_box += yaw_ee

                if self.yaw_box > 90:
                    self.yaw_box = 90
                if self.yaw_box < -90:
                    self.yaw_box = -90

                print("self.yaw_box: ", self.yaw_box)


                
            

                self.center_box_in_cam = np.array([self.center_box_in_cam], dtype= float)
                self.center_box_in_cam = np.hstack([self.center_box_in_cam, [[1.0]]])  # thêm phần tử 1.0 vào cuối
                self.center_box_in_cam[:, :3] *= 10 
                self.center_box_in_cam[:, 2] -= 15 

                self.Tee_arm_robot = np.asarray(self.Tee_arm_robot)
                self.T_ee2cam = np.asarray(self.T_ee2cam)
                self.center_box_in_base = self.Tee_arm_robot @ self.T_ee2cam @ self.center_box_in_cam.reshape(4,1)

                self.center_box_in_base = self.center_box_in_base.flatten()[:3].tolist()
                print(" self.Tee_arm_robot: ",  self.Tee_arm_robot)
                print(" self.T_ee2cam: ",  self.T_ee2cam)
            


                print("self.center_box_in_base: ",self.center_box_in_base)
                # time.sleep(1)
                time.sleep(15)
                self.pick_box_task = PickBoxTask.MOVING_TO_PRE_POSITION_BOX
                self._execute_pick_box_task_step()   

            else:
                self.log_message.emit(f"[Error Cal Pose box]")
            
            



    def _execute_push_drawer_step(self):
        step = self.push_drawer_task

        if step == PushDrawerTask.START:
            print("[Workflow] PushDrawerTask: ", self.push_drawer_task.name)

            # self.push_drawer_task = PushDrawerTask.MOVING_TO_POINT1
            self.push_drawer_task = PushDrawerTask.CLOSE_GRIPPER1
            self._execute_push_drawer_step()

        elif step == PushDrawerTask.CLOSE_GRIPPER1:
            print("[Workflow] PushDrawerTask: ", self.push_drawer_task.name)
            self.theta5_input = 0.0
            self.cmd_set_angle_open_gripper.emit(self.theta5_input)

        
        
        elif step == PushDrawerTask.MOVING_TO_POINT1:
            print("[Workflow] PushDrawerTask: ", self.push_drawer_task.name)
            # self.theta5_input = 0.0
            # self.cmd_control_gripper.emit(self.theta5_input)
            flag_move_joint = True
            flag_TCP_gripper = False

            x = self.start_point_push_drawer[0] - 35.0
            y = self.start_point_push_drawer[1]
            z = self.start_point_push_drawer[2] + 80.0
            target_point = [x, y, z, 0, self.theta5_input, flag_move_joint, flag_TCP_gripper]
            self.cmd_move_arm_robot.emit(target_point)
        
        elif step == PushDrawerTask.MOVING_TO_POINT2:
            print("[Workflow] PushDrawerTask: ", self.push_drawer_task.name)

            # self.theta5_input = 0.0
            # self.cmd_control_gripper.emit(self.theta5_input)
            flag_move_joint = False
            flag_TCP_gripper = False
            x = self.start_point_push_drawer[0] - 35.0
            y = self.start_point_push_drawer[1]
            z = self.start_point_push_drawer[2]
            target_point = [x, y, z, self.yaw_aruco, self.theta5_input, flag_move_joint, flag_TCP_gripper]
            # target_point = self.start_point_push_drawer + [ self.yaw_aruco, self.theta5_input, flag_move_joint, flag_TCP_gripper]
            self.cmd_move_arm_robot.emit(target_point)

        elif step == PushDrawerTask.MOVING_TO_POINT3:
            print("[Workflow] PushDrawerTask: ", self.push_drawer_task.name)

            flag_move_joint = False
            flag_TCP_gripper = False

            target_point = self.start_half_point_push_drawer.tolist() + [self.yaw_aruco, self.theta5_input, flag_move_joint, flag_TCP_gripper]
            self.cmd_move_arm_robot.emit(target_point)

        elif step == PushDrawerTask.OPEN_GRIPPER_SLOW:
            print("[Workflow] PushDrawerTask: ", self.push_drawer_task.name)
            self.theta5_input = 60.0
            self.cmd_implement_slow_motion_gripper.emit(self.theta5_input)


        elif step == PushDrawerTask.MOVING_TO_POINT4:
            print("[Workflow] PushDrawerTask: ", self.push_drawer_task.name)

            # for angle in np.arange(0.0, 60.0, 60.0/50):
            #     self.cmd_control_gripper.emit(angle)
            #     time.sleep(0.01)
            
            # self.theta5_input = 60.0
            # self.cmd_control_gripper.emit(self.theta5_input)
            flag_move_joint = False
            flag_TCP_gripper = True
            target_point = self.point_target_aruco_drawer + [self.yaw_aruco, self.theta5_input, flag_move_joint, flag_TCP_gripper]
            self.cmd_move_arm_robot.emit(target_point)
        
        elif step == PushDrawerTask.MOVING_TO_POINT5:
            print("[Workflow] PushDrawerTask: ", self.push_drawer_task.name)

            flag_move_joint = False
            flag_TCP_gripper = True
            x = self.point_target_aruco_drawer[0] - 20
            y = self.point_target_aruco_drawer[1]
            z = self.point_target_aruco_drawer[2] + 50
            target_point = [x, y, z, self.yaw_aruco, self.theta5_input, flag_move_joint, flag_TCP_gripper]
            self.cmd_move_arm_robot.emit(target_point)
        
        elif step == PushDrawerTask.CLOSE_GRIPPER2:
            print("[Workflow] PushDrawerTask: ", self.push_drawer_task.name)
            self.theta5_input = 20.0
            self.cmd_set_angle_open_gripper.emit(self.theta5_input)


        elif step == PushDrawerTask.MOVING_TO_POINT6:
            print("[Workflow] PushDrawerTask: ", self.push_drawer_task.name)

            # self.theta5_input = 20.0
            # self.cmd_control_gripper.emit(self.theta5_input)

            flag_move_joint = False
            flag_TCP_gripper = False
            target_point = [120, 0, 50, 90, self.theta5_input , flag_move_joint, flag_TCP_gripper]
            self.cmd_move_arm_robot.emit(target_point)
        
        elif step == PushDrawerTask.FINISHED:
            print("[Workflow] PushDrawerTask: ", self.push_drawer_task.name)

            self.push_drawer_task = PushDrawerTask.IDLE
            self.current_task = SystemMode.IDLE

            status_update = {"type": "FULL_PICKUP", "status": "complete"}
            self.send_data_to_network.emit(status_update)
            self.log_message.emit("[Workflow] Quy trình lấy box hoàn thành..")


    
    def _execute_unloading_step(self):
        step = self.unloading_task

        if step == UnloadingBoxTask.START:
            self.log_message.emit("[Workflow] Bắt đầu quy trình xếp hàng")
            self.unloading_task = UnloadingBoxTask.MOVING_TO_SCAN_POS
            self._execute_unloading_step()

        elif step == UnloadingBoxTask.MOVING_TO_SCAN_POS:
            print("[Workflow] UnloadingBoxTask: ", self.unloading_task.name)

            self.theta5_input = 10.0 
            flag_move_joint = True
            flag_TCP_gripper = False
            target_point = [150, 0, 180, 0, self.theta5_input , flag_move_joint, flag_TCP_gripper]

            self.cmd_control_gripper.emit(self.theta5_input)
            self.cmd_move_arm_robot.emit(target_point)

        elif step == UnloadingBoxTask.PERFORMING_CALCULATION:
            print("[Workflow] UnloadingBoxTask: ", self.unloading_task.name)
            self.log_message.emit("[Unloading Task] Bắt đầu tính pose ArUco trong hệ tọa độ base...")
            self.cal_pose_aruco_box_substate = CalPoseArUco_BoxState.GET_POSE_EE_ARM_ROBOT
            # time.sleep(2)
            self._execute_cal_aruco_box_substate()
        
        elif step == UnloadingBoxTask.MOVING_TO_SCAN_BOX_POS_ON_MECANUM:
            print("[Workflow] UnloadingBoxTask: ", self.unloading_task.name)
            # self.theta5_input = 5.0 
            flag_move_joint = True
            flag_TCP_gripper = False
            target_point = [0, -130, 180, -90, self.theta5_input , flag_move_joint, flag_TCP_gripper]

            # self.cmd_control_gripper.emit(self.theta5_input)
            self.cmd_move_arm_robot.emit(target_point)

        elif step == UnloadingBoxTask.PERFORMING_POSE_BOX:
            print("[Workflow] UnloadingBoxTask: ", self.unloading_task.name)
            self.cal_pose_aruco_box_substate = CalPoseArUco_BoxState.GET_T_EE_ROBOT2
            time.sleep(1)
            self._execute_cal_aruco_box_substate()


        elif step == UnloadingBoxTask.MOVING_TO_PRE_POS_BOX:
            print("[Workflow] UnloadingBoxTask: ", self.unloading_task.name)
            self.theta5_input = 70.0 
            flag_move_joint = True
            flag_TCP_gripper = False
            x = self.T_box_in_mecanum_in_base[0,3]
            y = self.T_box_in_mecanum_in_base[1,3]
            z = self.T_box_in_mecanum_in_base[2,3]+60

            target_point = [x, y, z, self.yaw_box_in_mecanum_in_base, self.theta5_input , flag_move_joint, flag_TCP_gripper]
            print("target_point: ", target_point)
            self.cmd_control_gripper.emit(self.theta5_input)
            self.cmd_move_arm_robot.emit(target_point)

        elif step == UnloadingBoxTask.MOVING_TO_POS_BOX:
            print("[Workflow] UnloadingBoxTask: ", self.unloading_task.name)
            # self.theta5_input = 70.0 
            flag_move_joint = False
            flag_TCP_gripper = False
            x = self.T_box_in_mecanum_in_base[0,3]
            y = self.T_box_in_mecanum_in_base[1,3]
            z = self.T_box_in_mecanum_in_base[2,3]-15

            target_point = [x, y, z, self.yaw_box_in_mecanum_in_base, self.theta5_input , flag_move_joint, flag_TCP_gripper]
            time.sleep(5)
            # self.cmd_control_gripper.emit(self.theta5_input)
            self.cmd_move_arm_robot.emit(target_point)
        
        elif step == UnloadingBoxTask.MOVING_TO_POINT1:
            print("[Workflow] UnloadingBoxTask: ", self.unloading_task.name)
            self.theta5_input = 53.0 
            flag_move_joint = False
            flag_TCP_gripper = False
            x = self.T_box_in_mecanum_in_base[0,3]
            y = self.T_box_in_mecanum_in_base[1,3]
            z = 150

            target_point = [x, y, z, self.yaw_box_in_mecanum_in_base, self.theta5_input , flag_move_joint, flag_TCP_gripper]
            print("target_point: ", target_point)
            time.sleep(5)
            self.cmd_control_gripper.emit(self.theta5_input)
            time.sleep(1)
            self.cmd_move_arm_robot.emit(target_point)


        # === Trường hợp có box trên bàn ===
        elif step == UnloadingBoxTask.MOVING_TO_POINT1_BOX:
            print("[Workflow] UnloadingBoxTask: ", self.unloading_task.name)
            # self.theta5_input = 40.0 
            flag_move_joint = True
            flag_TCP_gripper = False
            x = self.T_boxf_in_base_temp[0,3]
            y = self.T_boxf_in_base_temp[1,3]
            z = 150

            # target_point = [x, y, z, self.yaw_box_in_base, self.theta5_input , flag_move_joint, flag_TCP_gripper]
            target_point = [x, y, z, 0, self.theta5_input , flag_move_joint, flag_TCP_gripper]

            self.cmd_move_arm_robot.emit(target_point)

        elif step == UnloadingBoxTask.MOVING_TO_POINT2_BOX:
            print("[Workflow] UnloadingBoxTask: ", self.unloading_task.name)

            # self.T_aruco_in_base = np.eye(4)
            # self.T_aruco_in_base[2,3] = -55
            flag_move_joint = False
            flag_TCP_gripper = False
            x = self.T_boxf_in_base_temp[0,3]
            y = self.T_boxf_in_base_temp[1,3]
            # z = self.T_aruco_in_base[2,3]+40
            z = self.T_boxf_in_base_temp[2,3]-10


            # target_point = [x, y, z, self.yaw_box_in_base, self.theta5_input , flag_move_joint, flag_TCP_gripper]
            target_point = [x, y, z, 0, self.theta5_input , flag_move_joint, flag_TCP_gripper]

            self.cmd_move_arm_robot.emit(target_point)

        elif step == UnloadingBoxTask.MOVING_TO_POINT3_BOX:
            print("[Workflow] UnloadingBoxTask: ", self.unloading_task.name)

            # self.T_aruco_in_base[2,3] = 0
            flag_move_joint = False
            flag_TCP_gripper = False
            x = self.T_boxf_in_base[0,3]
            y = self.T_boxf_in_base[1,3]
            # z = self.T_aruco_in_base[2,3]+40
            z = self.T_boxf_in_base[2,3]-10

            # target_point = [x, y, z, self.yaw_box_in_base, self.theta5_input , flag_move_joint, flag_TCP_gripper]
            target_point = [x, y, z, 0, self.theta5_input , flag_move_joint, flag_TCP_gripper]
            # print("target_point")

            self.cmd_move_arm_robot.emit(target_point)

        # === Trường hợp không có box trên bàn ===
        elif step == UnloadingBoxTask.MOVING_TO_POINT1_ARUCO:
            print("[Workflow] UnloadingBoxTask: ", self.unloading_task.name)
            # self.theta5_input = 40.0 
            # self.T_aruco_in_base[2,3] = 0
            flag_move_joint = True
            flag_TCP_gripper = False
            x = self.T_aruco_in_base[0,3]
            y = self.T_aruco_in_base[1,3] + 60
            z = self.T_aruco_in_base[2,3] + 150

            target_point = [x, y, z, self.yaw_aruco + 90, self.theta5_input , flag_move_joint, flag_TCP_gripper]
            self.cmd_move_arm_robot.emit(target_point)

        elif step == UnloadingBoxTask.MOVING_TO_POINT2_ARUCO:
            print("[Workflow] UnloadingBoxTask: ", self.unloading_task.name)
            # self.theta5_input = 40.0 
            flag_move_joint = False
            flag_TCP_gripper = False
            x = self.T_aruco_in_base[0,3] + 60
            y = self.T_aruco_in_base[1,3] + 60
            z = self.T_aruco_in_base[2,3] + 40

            target_point = [x, y, z, self.yaw_aruco + 90, self.theta5_input , flag_move_joint, flag_TCP_gripper]
            self.cmd_move_arm_robot.emit(target_point)

        
        # === Trở về trạng thái mặc định
        elif step == UnloadingBoxTask.MOVING_TO_POINT2:
            print("[Workflow] UnloadingBoxTask: ", self.unloading_task.name)
            self.theta5_input = 70.0 
            flag_move_joint = False
            flag_TCP_gripper = False
            x = self.T_boxf_in_base[0,3]
            y = self.T_boxf_in_base[1,3]
            z = 150

            target_point = [x, y, z, self.yaw_aruco + 90, self.theta5_input , flag_move_joint, flag_TCP_gripper]
            time.sleep(1)
            self.cmd_control_gripper.emit(self.theta5_input)
            time.sleep(1)
            self.cmd_move_arm_robot.emit(target_point)
        
        elif step == UnloadingBoxTask.MOVING_TO_PRE_FINISHED:
            print("[Workflow] UnloadingBoxTask: ", self.unloading_task.name)
            self.theta5_input = 10.0 
            flag_move_joint = True
            flag_TCP_gripper = False
            x = 150
            y = 0
            z = 150

            target_point = [x, y, z, self.yaw_aruco + 90, self.theta5_input , flag_move_joint, flag_TCP_gripper]
            # time.sleep(1)
            self.cmd_control_gripper.emit(self.theta5_input)
            self.cmd_control_angle_camera.emit(90.0)
            # time.sleep(1)
            self.cmd_move_arm_robot.emit(target_point)

        elif step == UnloadingBoxTask.FINISHED:
            print("[Workflow] UnloadingBoxTask: ", self.unloading_task.name)
            self.unloading_task = UnloadingBoxTask.IDLE
            self.cal_pose_aruco_box_substate = CalPoseArUco_BoxState.IDLE
            self.current_task = SystemMode.IDLE


            status_update = {"type": "UNLOADING", "status": "complete"}
            self.send_data_to_network.emit(status_update)
            self.log_message.emit("[Workflow] Quy trình xếp hàng hoàn thành..")

        # elif step == UnloadingBoxTask.FINISHED:
        #     print("[Workflow] UnloadingBoxTask: ", self.unloading_task.name)
        #     self.unloading_task = UnloadingBoxTask.START
        #     self.cal_pose_aruco_box_substate = CalPoseArUco_BoxState.IDLE
        #     self.current_task = SystemMode.UNLOADING_BOX
        #     time.sleep(5)
        #     self._execute_unloading_step()

            





    def _execute_cal_aruco_box_substate(self):
        substep = self.cal_pose_aruco_box_substate

        if substep == CalPoseArUco_BoxState.GET_POSE_EE_ARM_ROBOT:
            print("[Workflow] sub_step:", self.cal_pose_aruco_box_substate.name)
            self.cmd_get_pose_arm_robot.emit()

        elif substep == CalPoseArUco_BoxState.SET_ANGLE_CAMERA:
            print("[Workflow] sub_step:", self.cal_pose_aruco_box_substate.name)
            self.cmd_control_angle_camera.emit(0.0)

        elif substep == CalPoseArUco_BoxState.GET_T_ee2cam_ROBOT:
            print("[Workflow] sub_step:", self.cal_pose_aruco_box_substate.name)
            time.sleep(2)
            self.cmd_get_T_ee2cam_arm_robot.emit()
        
        #kiểm tra có box trên bàn hay không
        elif substep == CalPoseArUco_BoxState.GET_FRAME_CAMERA_STEREO1:
            print("[Workflow] sub_step:", self.cal_pose_aruco_box_substate.name)
            self.cmd_get_frameLR_camera_stereo.emit()

        elif substep == CalPoseArUco_BoxState.DETECT_AND_CAL_POSE_BOX1:
            print("[Workflow] sub_step:", self.cal_pose_aruco_box_substate.name)
            data_box_list = self.detect_box.cal_pose_box_v2(self.frameL, self.frameR, side_to_measure='long')
            self.flag_aruco = False
            
            # nếu có box trên bàn
            if len(data_box_list):
                self.unloading_box_transitions[UnloadingBoxTask.MOVING_TO_POINT1] = UnloadingBoxTask.MOVING_TO_POINT1_BOX
                self.left_most_box = min(data_box_list, key = lambda item:item[1][0])
                print("self.left_most_box: ", self.left_most_box)

                self.id_box, self.center_box_in_cam, self.yaw_box, self.real_world_length, self.real_world_width = self.left_most_box

                
                self.yaw_box = 180 - self.yaw_box
                
                print("self.yaw_box: ", self.yaw_box)
                
                yaw_box_rad = np.radians(self.yaw_box)

                
                # yaw_box_rad = np.radians(180 - self.yaw_box)

                tx = self.center_box_in_cam[0]*10
                ty = self.center_box_in_cam[1]*10
                tz = self.center_box_in_cam[2]*10

                cos_yaw = np.cos(yaw_box_rad)
                sin_yaw = np.sin(yaw_box_rad)

                self.T_box0_in_cam = np.array([[cos_yaw, -sin_yaw, 0, tx],
                                               [sin_yaw, cos_yaw,  0, ty],
                                               [0,         0,      1, tz],
                                               [0,         0,      0,  1]])
                print("self.T_box0_in_cam: ", self.T_box0_in_cam)
                self.Tee_arm_robot = np.asarray(self.Tee_arm_robot)
                self.T_ee2cam = np.asarray(self.T_ee2cam)

                self.T_box0_in_base = self.Tee_arm_robot @ self.T_ee2cam @ self.T_box0_in_cam
                self.yaw_box_in_base = np.degrees(np.arctan2(self.T_box0_in_base[1,0], self.T_box0_in_base[0,0]))
                if self.yaw_box_in_base > 90:
                    self.yaw_box_in_base = 90 - self.yaw_box_in_base
                print("self.T_box0_in_base: ", self.T_box0_in_base)
                print("self.yaw_box_in_base: ", self.yaw_box_in_base)


                #tính toán vị trí chuẩn bị đặt box và đặt box
                self.T_box0_to_boxf = np.eye(4)
                self.T_box0_to_boxf[1,3] =  60
                self.T_boxf_in_base = self.T_box0_in_base @ self.T_box0_to_boxf
                # self.T_boxf_in_base[2,3] -= 15

                self.T_box0_to_boxf[1,3] = 100
                self.T_boxf_in_base_temp = self.T_box0_in_base @ self.T_box0_to_boxf
                print("self.T_boxf_in_base: ",self.T_boxf_in_base)
                print("self.T_boxf_in_base_temp: ",self.T_boxf_in_base_temp)

                time.sleep(5)

                self.unloading_task = UnloadingBoxTask.MOVING_TO_SCAN_BOX_POS_ON_MECANUM
                self._execute_unloading_step()

            else:
                self.cal_pose_aruco_box_substate = CalPoseArUco_BoxState.GET_POSE_ARUCO_CAMERA
                self.cmd_detect_aruco.emit(self.id_table)
        

        elif substep == CalPoseArUco_BoxState.DETECT_AND_CAL_POSE_ARUCO:
            
            self.unloading_box_transitions[UnloadingBoxTask.MOVING_TO_POINT1] = UnloadingBoxTask.MOVING_TO_POINT1_ARUCO


            print("[Workflow] sub_step:", self.cal_pose_aruco_box_substate.name)
            self.Tee_arm_robot = np.asarray(self.Tee_arm_robot)
            self.T_ee2cam = np.asarray(self.T_ee2cam)
            self.T_aruco_in_cam = np.asarray(self.T_aruco_in_cam)

            self.T_aruco_in_base = self.Tee_arm_robot @ self.T_ee2cam @ self.T_aruco_in_cam
            self.aruco_standard = self.T_aruco_in_base.copy()
            self.yaw_standard = np.degrees(np.arctan2(self.aruco_standard[1,0], self.aruco_standard[0,0]))
            self.yaw_aruco = np.degrees(np.arctan2(self.T_aruco_in_base[1,0], self.T_aruco_in_base[0,0]))
            print("self.yaw_aruco: ", self.yaw_aruco)
            print("self.yaw_standard: ", self.yaw_standard )

            self.T_boxf_in_base = np.eye(4)
            self.T_boxf_in_base[0,3] = self.T_aruco_in_base[0,3] + 60
            self.T_boxf_in_base[1,3] = self.T_aruco_in_base[1,3] + 60
            self.T_boxf_in_base[2,3] = self.T_aruco_in_base[2,3] + 40
            self.flag_aruco = True

            print("T_aruco_in_base: ", self.T_aruco_in_base)
            time.sleep(5)

            self.unloading_task = UnloadingBoxTask.MOVING_TO_SCAN_BOX_POS_ON_MECANUM
            self._execute_unloading_step()

        elif substep == CalPoseArUco_BoxState.GET_T_EE_ROBOT2:
            print("[Workflow] sub_step:", self.cal_pose_aruco_box_substate.name)
            self.cmd_get_pose_arm_robot.emit()
        
        elif substep == CalPoseArUco_BoxState.GET_FRAME_CAMERA_STEREO2:
            print("[Workflow] sub_step:", self.cal_pose_aruco_box_substate.name)
            self.cmd_get_frameLR_camera_stereo.emit()
        
        


        elif substep == CalPoseArUco_BoxState.DETECT_AND_CAL_POSE_BOX2:
            print("[Workflow] sub_step:", self.cal_pose_aruco_box_substate.name)
            data_box_list = self.detect_box.cal_pose_box_v2(self.frameL, self.frameR, side_to_measure='long')
            self.flag_aruco = False
            
            # nếu có box trên bàn
            if len(data_box_list):
                self.left_most_box = min(data_box_list, key = lambda item:item[1][0])
                print("self.left_most_box: ", self.left_most_box)

                self.id_box, self.center_box_in_cam, self.yaw_box, self.real_world_length, self.real_world_width = self.left_most_box
                
                # yaw_box_rad = np.radians(-self.yaw_box) #tính toán bị ngược với quy ước
                self.yaw_box = 180 - self.yaw_box
                
                print("self.yaw_box: ", self.yaw_box)
                
                yaw_box_rad = np.radians(self.yaw_box)

                tx = self.center_box_in_cam[0]*10
                ty = self.center_box_in_cam[1]*10
                tz = self.center_box_in_cam[2]*10

                cos_yaw = np.cos(yaw_box_rad)
                sin_yaw = np.sin(yaw_box_rad)

                self.T_box_in_cam = np.array([[cos_yaw, -sin_yaw, 0, tx],
                                               [sin_yaw, cos_yaw,  0, ty],
                                               [0,         0,      1, tz],
                                               [0,         0,      0,  1]])
                print("self.T_box0_in_cam: ", self.T_box_in_cam)
                self.Tee_arm_robot = np.asarray(self.Tee_arm_robot)
                self.T_ee2cam = np.asarray(self.T_ee2cam) 

                self.T_box_in_mecanum_in_base = self.Tee_arm_robot @ self.T_ee2cam @ self.T_box_in_cam
                self.yaw_box_in_mecanum_in_base = np.degrees(np.arctan2(self.T_box_in_mecanum_in_base[1,0], self.T_box_in_mecanum_in_base[0,0]))
                print("self.yaw_box_in_mecanum_in_base: ", self.yaw_box_in_mecanum_in_base)
                
                if self.yaw_box_in_mecanum_in_base > 90:
                    self.yaw_box_in_mecanum_in_base =  self.yaw_box_in_mecanum_in_base - 180

                self.T_box_in_mecanum_in_base[1,3] -=5
                print("self.T_box_in_mecanum_in_base: ", self.T_box_in_mecanum_in_base)
                print("self.yaw_box_in_mecanum_in_base: ", self.yaw_box_in_mecanum_in_base)
                time.sleep(5)


                self.unloading_task = UnloadingBoxTask.MOVING_TO_PRE_POS_BOX
                self._execute_unloading_step()

            else:
                print("Không có Box trên mecanum")


















        # elif substep == CalPoseArUco_BoxState.GET_POSE_ARUCO_CAMERA:
        #     print("[Workflow] sub_step:", self.cal_pose_aruco_box_substate.name)

        #     # self.cmd_detect_aruco.emit(self.id_drawer)
        #     print("self.id_table: ", self.id_table)
        #     # self.id_drawer = 9
        #     self.cmd_detect_aruco.emit(self.id_table)


        # elif substep == CalPoseArUco_BoxState.PERFORMING_FINAL_CALCULATION:
        #     print("[Workflow] sub_step:", self.calc_substate.name)


        #     self.T_aruco_in_base = np.asarray(self.Tee_arm_robot) @ np.asarray(self.T_ee2cam) @ np.asarray(self.T_aruco_in_cam)
        #     print("self.Tee_arm_robot: ", np.array(self.Tee_arm_robot))
        #     print("self.T_ee2cam: ", np.array(self.T_ee2cam))
        #     print("self.T_aruco_in_cam: ", np.array(self.T_aruco_in_cam))
        #     print("self.T_aruco_in_base: ", self.T_aruco_in_base)
        #     # self.calc_substate = CalcSubState.IDLE
        #     # self.drawer_task_step = DrawerTaskStep.IDLE


 




    @pyqtSlot(list)
    def receive_pose_ee_arm_robot(self, list_pose):
        if self.drawer_task_step != PullingDrawerTask.IDLE:
            self.Tee_arm_robot = list_pose[0]
            print("[Workflow] self.Tee_arm_robot in receive_pose_ee_arm_robot: ", self.Tee_arm_robot)
            self.calc_substate = CalcSubState.SET_ANGLE_CAMERA
            self._execute_calc_sub_step()
        
        elif self.pick_box_task == PickBoxTask.PERFORMING_BOX_CALCULATION:
            if self.calc_box_substate == CalPoseBoxSubState.GET_POSE_EE_ARM_ROBOT:
                self.Tee_arm_robot = list_pose[0]
                self.calc_box_substate = CalPoseBoxSubState.GET_T_ee2cam_ROBOT
                self._execute_calc_box_sub_step()
        elif self.unloading_task == UnloadingBoxTask.PERFORMING_CALCULATION:
            if self.cal_pose_aruco_box_substate == CalPoseArUco_BoxState.GET_POSE_EE_ARM_ROBOT:
                self.Tee_arm_robot = list_pose[0]
                print("[Workflow] self.Tee_arm_robot in receive_pose_ee_arm_robot: ", self.Tee_arm_robot)
                self.cal_pose_aruco_box_substate = CalPoseArUco_BoxState.SET_ANGLE_CAMERA
                self._execute_cal_aruco_box_substate()

        elif self.unloading_task == UnloadingBoxTask.PERFORMING_POSE_BOX:
            if self.cal_pose_aruco_box_substate == CalPoseArUco_BoxState.GET_T_EE_ROBOT2:
                self.Tee_arm_robot = list_pose[0]

                self.cal_pose_aruco_box_substate = CalPoseArUco_BoxState.GET_FRAME_CAMERA_STEREO2
                self._execute_cal_aruco_box_substate()



    @pyqtSlot(list)
    def receive_T_ee2cam_robot(self, list_pose):
        # elif self.current_task == SystemMode.PERFORMANCE_LOCALIZATION:
        #     self.T_ee2cam = np.array(list_pose)


        if self.drawer_task_step != PullingDrawerTask.IDLE:
            print("[Workflow] list_pose in receive_T_ee2cam_robot: ", list_pose)
            self.T_ee2cam = list_pose
            self.calc_substate = CalcSubState.GET_POSE_ARUCO_CAMERA
            self._execute_calc_sub_step()

        elif self.pick_box_task == PickBoxTask.PERFORMING_BOX_CALCULATION:
            if self.calc_box_substate == CalPoseBoxSubState.GET_T_ee2cam_ROBOT:
                self.T_ee2cam = list_pose
                self.calc_box_substate = CalPoseBoxSubState.GET_FRAME_CAMERA_STEREO
                self._execute_calc_box_sub_step()

        elif self.unloading_task == UnloadingBoxTask.PERFORMING_CALCULATION:
            if self.cal_pose_aruco_box_substate == CalPoseArUco_BoxState.GET_T_ee2cam_ROBOT:
                self.T_ee2cam = list_pose
                self.cal_pose_aruco_box_substate = CalPoseArUco_BoxState.GET_FRAME_CAMERA_STEREO1
                self._execute_cal_aruco_box_substate()


        # if self.current_task == SystemMode.IDLE and self.T_ee2cam_inv is None:
        #     self.T_ee2cam = list_pose
        #     self.T_ee2cam_inv = self._fast_inverse_SE3(np.asarray(list_pose))
            
        #     self.current_task = SystemMode.PERFORMANCE_LOCALIZATION
        #     self.log_message.emit("Thiết lập hoàn tất. Vào mode định vị (PERFORMANCE_LOCALIZATION).")
        #     response = {"type": "STATUS_UPDATE", "status": "READY_FOR_STREAMING"}
        #     self.send_data_to_network.emit(response)
        #     return
        
        if self.setup_init_task == Setup_init.GET_T_ee2cam_ROBOT:
            self.T_ee2cam = list_pose
            self.T_ee2cam_inv = self._fast_inverse_SE3(np.asarray(list_pose))
            self.setup_init_task = Setup_init.COMPLETE
            self.log_message.emit("Thiết lập trạng thái mặc định hoàn tất.")
            response = {"type": "STATUS_UPDATE", "status": "READY_FOR_STREAMING"}
            self.send_data_to_network.emit(response)


    @pyqtSlot(list)
    def receive_pose_aruco_in_camera(self, list_pose):
        self.T_aruco_in_cam, success = list_pose

        if success:
            print("[Camera] đã phát hiện aruco")

            if self.drawer_task_step == PullingDrawerTask.PERFORMING_ARUCO_CALCULATION:
                if self.calc_substate == CalcSubState.GET_POSE_ARUCO_CAMERA:
                    self.calc_substate = CalcSubState.PERFORMING_FINAL_CALCULATION
                    self._execute_calc_sub_step()

            elif self.unloading_task == UnloadingBoxTask.PERFORMING_CALCULATION:
                if self.cal_pose_aruco_box_substate == CalPoseArUco_BoxState.GET_POSE_ARUCO_CAMERA:
                    self.cal_pose_aruco_box_substate = CalPoseArUco_BoxState.DETECT_AND_CAL_POSE_ARUCO
                    self._execute_cal_aruco_box_substate()

        else:
            print("[Camera] Không có Aruco trong tầm nhìn  (thêm phần xử lý lỗi trường hợp này)")
            self.log_message.emit("[Workflow Error] Không có ArUco trong tầm nhìn. Hủy tác vụ.")
            self.drawer_task_step = PullingDrawerTask.ERROR # Đặt trạng thái lỗi
            self.current_task = SystemMode.IDLE
            

    @pyqtSlot(np.ndarray, np.ndarray)
    def receive_frameLR_camera_stereo(self, frameL, frameR):
        self.frameL = frameL
        self.frameR = frameR
        if self.pick_box_task == PickBoxTask.PERFORMING_BOX_CALCULATION:
            if self.calc_box_substate == CalPoseBoxSubState.GET_FRAME_CAMERA_STEREO:
                self.calc_box_substate = CalPoseBoxSubState.DETECT_AND_CAL_POSE_BOX
                self._execute_calc_box_sub_step()

        elif self.unloading_task == UnloadingBoxTask.PERFORMING_CALCULATION:
            if self.cal_pose_aruco_box_substate == CalPoseArUco_BoxState.GET_FRAME_CAMERA_STEREO1:
                self.cal_pose_aruco_box_substate = CalPoseArUco_BoxState.DETECT_AND_CAL_POSE_BOX1
                self._execute_cal_aruco_box_substate()

        elif self.unloading_task == UnloadingBoxTask.PERFORMING_POSE_BOX:
            if self.cal_pose_aruco_box_substate == CalPoseArUco_BoxState.GET_FRAME_CAMERA_STEREO2:
                self.cal_pose_aruco_box_substate = CalPoseArUco_BoxState.DETECT_AND_CAL_POSE_BOX2
                self._execute_cal_aruco_box_substate()

    
    @pyqtSlot()
    def receive_signal_set_angle_complete(self):
        if self.current_task == SystemMode.DRAWER_PICK_AND_PLACE:
            if self.calc_substate == CalcSubState.SET_ANGLE_CAMERA:
                self.calc_substate = CalcSubState.GET_T_ee2cam_ROBOT
                self._execute_calc_sub_step()

        
        elif self.current_task == SystemMode.BOX_PICK_AND_PLACE:
            if self.pick_box_task == PickBoxTask.SET_ANGLE_CAMERA:
                self.pick_box_task = PickBoxTask.MOVING_TO_SCAN_BOX_POSITION
                self._execute_pick_box_task_step()

        elif self.unloading_task == UnloadingBoxTask.PERFORMING_CALCULATION:
            if self.cal_pose_aruco_box_substate == CalPoseArUco_BoxState.SET_ANGLE_CAMERA:
                self.cal_pose_aruco_box_substate = CalPoseArUco_BoxState.GET_T_ee2cam_ROBOT
                self._execute_cal_aruco_box_substate()

        # if self.setup == SystemMode.IDLE and self.T_ee2cam_inv is None:
        #     self.log_message.emit("Đã set góc camera, đang đọc T_ee2cam...")
        #     self.cmd_get_T_ee2cam_arm_robot.emit()

        if self.setup_init_task == Setup_init.SET_ANGLE_CAMERA:
            print("[Workflow] setup_init_task: ", self.setup_init_task.name)
            self.setup_init_task = Setup_init.GET_T_ee2cam_ROBOT
            self._execute_setup_init_step()


            
    @pyqtSlot()
    def receive_signal_slow_motion_gripper_complete(self):
        if self.current_task == SystemMode.DRAWER_PICK_AND_PLACE:
            if self.drawer_task_step == PullingDrawerTask.CLOSE_GRIPPER_SLOW:
                self.drawer_task_step = PullingDrawerTask.MOVING_TO_POINT6
                self._execute_drawer_task_step()

        elif self.current_task == SystemMode.PUSH_DRAWER:
            if self.push_drawer_task == PushDrawerTask.OPEN_GRIPPER_SLOW:
                self.push_drawer_task = PushDrawerTask.MOVING_TO_POINT4
                self._execute_push_drawer_step()

    @pyqtSlot()
    def receive_signal_set_angle_open_gripper_complete(self):
        if self.current_task == SystemMode.PUSH_DRAWER:
            if self.push_drawer_task == PushDrawerTask.CLOSE_GRIPPER1:
                self.push_drawer_task = PushDrawerTask.MOVING_TO_POINT1
                self._execute_push_drawer_step()

            elif self.push_drawer_task == PushDrawerTask.CLOSE_GRIPPER2:
                self.push_drawer_task = PushDrawerTask.MOVING_TO_POINT6
                self._execute_push_drawer_step()



    @pyqtSlot(bool)
    def on_arm_robot_move_complete(self, success):
        print("[Workflow] current_task in on_arm_robot_move_complete: ", self.current_task.name)

        if not success:
            self.current_task = SystemMode.IDLE
            # self.drawer_task_step = PullingDrawerTask.ERROR # Chuyển sang trạng thái lỗi
            # self.current_task = SystemMode.IDLE
            self.drawer_task_step = PullingDrawerTask.IDLE
            self.pick_box_task = PickBoxTask.IDLE
            self.push_drawer_task = PushDrawerTask.IDLE
            status_update = {"type": "STATUS_UPDATE", "status": "IDLE", "error": "Arm move failed"}
            self.send_data_to_network.emit(status_update)
            return
        # print("[Workflow] current_task in on_arm_robot_move_complete: ", self.current_task.name)
        # if self.current_task == SystemMode.DRAWER_PICK_AND_PLACE:
        #     if self.drawer_task_step == PullingDrawerTask.MOVING_TO_SCAN_POS:
        #         self.drawer_task_step = PullingDrawerTask.PERFORMING_ARUCO_CALCULATION
        #         self._execute_drawer_task_step()

        #     elif self.drawer_task_step == PullingDrawerTask.MOVING_TO_POINT1:
        #         self.drawer_task_step = PullingDrawerTask.MOVING_TO_POINT2
        #         self._execute_drawer_task_step()

        #     elif self.drawer_task_step == PullingDrawerTask.MOVING_TO_POINT2:
        #         self.drawer_task_step = PullingDrawerTask.MOVING_TO_POINT3
        #         self._execute_drawer_task_step()

        #     elif self.drawer_task_step == PullingDrawerTask.MOVING_TO_POINT3:
        #         self.drawer_task_step = PullingDrawerTask.MOVING_TO_POINT4
        #         self._execute_drawer_task_step()

        #     elif self.drawer_task_step == PullingDrawerTask.MOVING_TO_POINT4:
        #         self.drawer_task_step = PullingDrawerTask.MOVING_TO_POINT5
        #         self._execute_drawer_task_step()
            
        #     elif self.drawer_task_step == PullingDrawerTask.MOVING_TO_POINT5:
        #         self.drawer_task_step = PullingDrawerTask.CLOSE_GRIPPER_SLOW
        #         self._execute_drawer_task_step()

        #     elif self.drawer_task_step == PullingDrawerTask.MOVING_TO_POINT6:
        #         self.drawer_task_step = PullingDrawerTask.MOVING_TO_POINT7
        #         self._execute_drawer_task_step()

        #     elif self.drawer_task_step == PullingDrawerTask.MOVING_TO_POINT7:
        #         self.drawer_task_step = PullingDrawerTask.FINISHED
        #         self._execute_drawer_task_step()
        
        # elif self.current_task == SystemMode.BOX_PICK_AND_PLACE:
        #     if self.pick_box_task == PickBoxTask.MOVING_TO_SCAN_BOX_POSITION:
        #         self.pick_box_task = PickBoxTask.PERFORMING_BOX_CALCULATION
        #         self._execute_pick_box_task_step()
            
        #     elif self.pick_box_task == PickBoxTask.MOVING_TO_POSITION_BOX:
        #         self.pick_box_task = PickBoxTask.MOVING_TO_POINT1
        #         self._execute_pick_box_task_step()

        #     elif self.pick_box_task == PickBoxTask.MOVING_TO_POINT1:
        #         self.pick_box_task = PickBoxTask.MOVING_TO_POINT2
        #         self._execute_pick_box_task_step()

        #     elif self.pick_box_task == PickBoxTask.MOVING_TO_POINT2:
        #         self.pick_box_task = PickBoxTask.MOVING_TO_POINT3
        #         self._execute_pick_box_task_step()
        #     elif self.pick_box_task == PickBoxTask.MOVING_TO_POINT3:
        #         self.pick_box_task = PickBoxTask.FINISHED
        #         self._execute_pick_box_task_step()

        # elif self.current_task == SystemMode.PUSH_DRAWER:
        #     if self.push_drawer_task == PushDrawerTask.MOVING_TO_POINT1:
        #         self.push_drawer_task = PushDrawerTask.MOVING_TO_POINT2
        #         self._execute_push_drawer_step()
            
        #     elif self.push_drawer_task == PushDrawerTask.MOVING_TO_POINT2:
        #         self.push_drawer_task = PushDrawerTask.MOVING_TO_POINT3
        #         self._execute_push_drawer_step()

        #     elif self.push_drawer_task == PushDrawerTask.MOVING_TO_POINT3:
        #         self.push_drawer_task = PushDrawerTask.MOVING_TO_POINT4
        #         self._execute_push_drawer_step()
            
        #     elif self.push_drawer_task == PushDrawerTask.MOVING_TO_POINT4:
        #         self.push_drawer_task = PushDrawerTask.MOVING_TO_POINT5
        #         self._execute_push_drawer_step()
            
        #     elif self.push_drawer_task == PushDrawerTask.MOVING_TO_POINT6:
        #         self.push_drawer_task = PushDrawerTask.FINISHED
        #         self._execute_push_drawer_step()
        
        next_step = None
        if self.current_task == SystemMode.DRAWER_PICK_AND_PLACE:
            current_step = self.drawer_task_step
            next_step = self.pull_drawer_transitions.get(current_step)
            if next_step:
                self.drawer_task_step = next_step
                self._execute_drawer_task_step()

        elif self.current_task == SystemMode.BOX_PICK_AND_PLACE:
            current_step = self.pick_box_task
            next_step = self.pick_box_transitions.get(current_step)
            if next_step:
                self.pick_box_task = next_step
                self._execute_pick_box_task_step()

        elif self.current_task == SystemMode.PUSH_DRAWER:
            current_step = self.push_drawer_task
            next_step = self.push_drawer_transitions.get(current_step)
            if next_step:
                self.push_drawer_task = next_step
                self._execute_push_drawer_step()

        elif self.current_task == SystemMode.UNLOADING_BOX:
            current_step = self.unloading_task
            next_step = self.unloading_box_transitions.get(current_step)
            if next_step:
                self.unloading_task = next_step
                self._execute_unloading_step()

        if next_step is None:
            print(f"[Workflow] No transition defined for current state in task {self.current_task.name}.")

        
        # if self.current_task == SystemMode.IDLE and self.T_ee2cam_inv is None:
        #     self.cmd_control_angle_camera.emit(90.0)

        if self.setup_init_task == Setup_init.MOVING_ARM_ROBOT_DEFAULT_POSITION:
            self.setup_init_task = Setup_init.SET_ANGLE_CAMERA
            self._execute_setup_init_step()


    @pyqtSlot(str)
    def print_log_message(self, infor):
        print(infor)
            
            
        

        






    