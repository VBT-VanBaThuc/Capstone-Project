from PyQt5.QtCore import QThread, pyqtSignal, pyqtSlot, QTimer
from enum import Enum, auto
import time

from path_planning.global_planner import GlobalPlanner

class MasterTaskState(Enum):
    IDLE = auto()

    PICK_BOX_TASK = auto()
    MOVING_MECANUM_TO_POSITION_PICK_BOX = auto()
    GO_TO_POSITION_BOX_SAMPLE = auto()
    # CAPTURE_POSE_BOX_SAMPLE = auto()
    # GO_TO_POSITION_UNLOADING_BOX = auto()
    GO_HOME_MECANUM = auto()
    UNLOADING_BOX = auto()
    

    # LOCALIZATE_WITH_CAMERA_STATIC = auto()
    # LOCALIZATE_WITH_CAMERA_IN_MECANUM = auto()

class LocalizationState(Enum):
    IDLE = auto()
    GLOBAL_TRACKING = auto()
    LOCAL_REQUESTED = auto()
    LOCAL_TRACKING = auto()
    LOST = auto()

class MoveMecanumTask(Enum):
    IDLE = auto()
    START = auto()
    RECEIVE_POSITION_DRAWER_TARGET = auto()
    GET_POSE_MECANUM_CURRENT = auto()
    CALCULATE_TRAJECTORY_MECANUM = auto()
    PERFORMANCE_MOVE_MECANUM_WITH_TRAJECTORY = auto()

    SEND_TARGET_POSE_AND_MOVE_MECANUM = auto()
    FINISHED = auto()
    ERROR = auto()

class GoHomeMecanumTask(Enum):
    IDLE = auto()
    START = auto()
    GET_POSE_MECANUM_CURRENT = auto()
    CALCULATE_TRAJECTORY_MECANUM = auto()
    PERFORMANCE_MOVE_MECANUM_WITH_TRAJECTORY = auto()

    SEND_TARGET_POSE_AND_MOVE_MECANUM = auto()
    FINISHED = auto()
    ERROR = auto()

class UnloadingBoxTask(Enum):
    IDLE = auto()
    START = auto()
    SEND_CMD_UNLOADING_BOX = auto()
    SETUP_LOCALIZATION = auto()
    FINISHED = auto()
    ERROR = auto()



class PickBoxTask(Enum):
    IDLE = auto()
    START = auto()
    SEND_CMD_CANCEL_LOCALIZATION =auto()
    SEND_CMD_PICK_BOX = auto()
    FINISHED = auto()
    ERROR = auto()

class Setup_arm_robot_init(Enum):
    BUSY = auto()
    IDLE = auto()

class RobotDisplayState(Enum):
    # Mỗi tuple chứa: (Văn bản hiển thị, Màu nền, Màu chữ)
    CONNECTED = ("ROBOT ĐÃ KẾT NỐI THÀNH CÔNG", "white", "black")
    MOVING_TO_DRAWER = ("ROBOT ĐANG DI CHUYỂN ĐẾN NGĂN KÉO", "lightblue", "black")
    PICKING_BOX = ("ROBOT ĐANG GẮP BOX", "lightblue", "black")
    PICK_BOX_SUCCESS = ("ROBOT GẮP BOX THÀNH CÔNG", "lightgreen", "black")
    GOING_HOME = ("ROBOT ĐANG VỀ VỊ TRÍ HOME", "lightblue", "black")
    UNLOADING_BOX = ('ROBOT ĐANG XẾP HÀNG',"lightblue", "black")
    TASK_COMPLETE = ("NHIỆM VỤ HOÀN THÀNH. ROBOT SẴN SÀNG.", "lightgreen", "black")
    ERROR_NO_PATH = ("LỖI: KHÔNG TÌM THẤY ĐƯỜNG ĐI", "red", "white")
    NOT_CONNECTED = ("ROBOT CHƯA KẾT NỐI", "yellow", "black")

# ... trong class MasterWorkflowThread
# Thay vì gọi emit với chuỗi, hãy tạo một hàm helper



class MasterWorkflowThread(QThread):
    final_pose_for_controller = pyqtSignal(object)
    cmd_request_local_pose = pyqtSignal()
    cmd_stop_local_pose_stream = pyqtSignal()

    cmd_get_current_pose_mecanum_from_Serial = pyqtSignal()
    # cmd_get_target_pose_mecanum_from_GUI = pyqtSignal()

    cmd_slave_pick_box = pyqtSignal(dict)
    cmd_cancel_localization = pyqtSignal()
    cmd_setup_camera_in_localization_for_client = pyqtSignal()


    signal_send_T_base_in_world_slave_to_Serialthread = pyqtSignal(object)
    signal_send_path_trajectory_to_Serialthread = pyqtSignal(list)
    signal_workflow_complete_process = pyqtSignal()
    robot_state_changed = pyqtSignal(str, str, str)

    log_message = pyqtSignal(str)

    def __init__(self):
        super().__init__()
        self.localization_state = LocalizationState.IDLE
        # self.localization_state = LocalizationState.GLOBAL_TRACKING
        self.current_task = MasterTaskState.IDLE
        self.move_mecanum_task = MoveMecanumTask.IDLE
        self.pick_box_task = PickBoxTask.IDLE
        self.go_home_mecanum_task = GoHomeMecanumTask.IDLE
        self.unloading_box_task = UnloadingBoxTask.IDLE
        self.setup_init_task = Setup_arm_robot_init.BUSY
        self.last_global_pose_time = 0
        self.global_pose_timout = 0.5
        self.active_send_cmd_localization_for_client = False

        # === TIMER ===
        self.pose_timeout_timer = QTimer(self)
        self.pose_timeout_timer.setInterval(300)
        self.pose_timeout_timer.timeout.connect(self._check_pose_timeout)

        # === mecanum ===
        self.current_pose_mecanum = None
        self.target_pose_mecanum =None
        self.yaw_target_mecanum = None

        self.target_mecanum_gohome = [2.88, 0.33]
        self.yaw_target_mecanum_gohome = 0.0

        # === path planning ===
        self.path_trajectory = None
        self.planner = GlobalPlanner("./maps/warehouse/map1.yaml")       #chưa có tên file

        # === biến lưu trữ
        self.id_drawer = 9
        self.flag_connected = True
        self.id_table = 5
        

    def run(self):
        self.pose_timeout_timer.start()
        # self.robot_state_changed.emit("ROBOT CHƯA KẾT NỐI", "yelow", "black")

        # self.cmd_setup_camera_in_localization_for_client.emit()
        self.exec_()
        self.pose_timeout_timer.stop()
        self.log_message.emit("[MasterWorkflow] Đã dừng")
    
    def _update_display_state(self, state: RobotDisplayState):
        text, bg_color, text_color = state.value
        self.robot_state_changed.emit(text, bg_color, text_color)


    @pyqtSlot(list)
    def on_global_pose_received(self, pose_list):
        x, y, yaw = pose_list 
        # print("pose_list: ", pose_list)  
        # print("a")
        # print("self.localization_state: ", self.localization_state)
        # if self.current_task == MasterTaskState.MOVING_MECANUM_TO_POSITION_PICK_BOX:
        if self.active_send_cmd_localization_for_client:
            if x is not None:
                self.last_global_pose_time = time.time()

                if self.localization_state != LocalizationState.GLOBAL_TRACKING: 
                    self.log_message.emit("[MasterWorkflow] Đã tìm lại được robot bằng camera toàn cục. Chuyển sang GLOBAL_TRACKING.")
                    self.localization_state = LocalizationState.GLOBAL_TRACKING
                    # self.cmd_stop_local_pose_stream.emit()

                self.final_pose_for_controller.emit(pose_list)
            
            else:
                if self.localization_state == LocalizationState.GLOBAL_TRACKING:
                    self.log_message.emit("[MasterWorkflow] Camera cố định mất dấu aruco mecanum. Chuyển sang mode định vị cục bộ...")
                    self.localization_state = LocalizationState.LOCAL_REQUESTED
                    # self.cmd_request_local_pose.emit()
                    # print(" Camera cố định mất dấu aruco mecanum. Chuyển sang mode định vị cục bộ...")



    @pyqtSlot()
    def _check_pose_timeout(self):
            

        if self.localization_state == LocalizationState.GLOBAL_TRACKING:
            current_time = time.time()
            delta_time = current_time - self.last_global_pose_time

            if delta_time > self.global_pose_timout:
                self.log_message.emit(f"[MasterWorkflow]: [Timeout] Không nhận được pose global trong {self.global_pose_timout}s. Yêu cầu vị trí từ Slave...")
                self.localization_state = LocalizationState.LOCAL_REQUESTED
                # self.cmd_request_local_pose.emit()
    

    @pyqtSlot(object)
    def on_slave_data_received(self, data_T_base_in_world):
        # if data.get('type') == "LOCAL_POSE_UPDATE":
        if self.localization_state in [LocalizationState.LOCAL_REQUESTED, LocalizationState.LOCAL_TRACKING]:
            self.localization_state = LocalizationState.LOCAL_TRACKING
            # # pose = data.get('pose')
            # # self.log_message.emit(f"Đã nhận pose aruco từ slave")
            # # pose = data_T_aruco
            # self.signal_send_T_base_in_world_slave_to_Serialthread.emit(data_T_base_in_world)
            
                # === gửi đến bộ lọc kalman ===


    # Ở phần giao diện chọn địa điểm (nhập ID hoặc tọa độ 3D) box cần lấy => nhấn nút gửi để robot bắt đầu quy trình lấy hàng

    @pyqtSlot(dict)
    def _on_command_GUI(self,command_GUI):   
        cmd_name = command_GUI.get("command_name")
        print("[MasterWorkflow] cmd_name: ", cmd_name)
        # self.robot_state_changed.emit("conchimsonca", "red", "white")
        if self.current_task != MasterTaskState.IDLE:
            self.log_message.emit(f"[MasterWorkflow] Lỗi: Hệ thống đang bận với nhiệm vụ {self.current_task.name}, không thể bắt đầu lệnh hiện tại.")
            # response = {"type": "COMMAND_REJECTED", "reason": "Client is busy", "current_task": self.current_task.name}
            # self.send_data_to_network.emit(response)
            return  

        if self.setup_init_task != Setup_arm_robot_init.IDLE:
            self.log_message.emit(f"[MasterWorkflow] Lỗi: Hệ thống đang bận với nhiệm vụ setup trạng thái init. Chưa thể bắt đầu quy trình")
            return
        
        if cmd_name == "START_PROCESS":
            print("[MasterWorkflow] Bắt đầu quy trình lấy hàng...")
            print("[MasterWorkflow] self.current_task ", self.current_task.name)

            # self.active_send_cmd_localization_for_client = True

            full_target_pose = command_GUI.get("target_pose")
            self.target_pose_mecanum = full_target_pose[:2]
            self.yaw_target_mecanum = full_target_pose[2]
            self.id_drawer = command_GUI.get("aruco_id")

            print("self.target_pose_mecanum: ",self.target_pose_mecanum )
            print("self.yaw_target_mecanum: ", self.yaw_target_mecanum)
            print("self.id_drawer: ", self.id_drawer)
            
            self.current_task = MasterTaskState.MOVING_MECANUM_TO_POSITION_PICK_BOX
            self.localization_state = LocalizationState.GLOBAL_TRACKING
            self.move_mecanum_task = MoveMecanumTask.START
            self._execute_move_mecanum_step()
        
        elif cmd_name == "STOP_PROCESS":
            self.current_task = MasterTaskState.IDLE
            self.localization_state = LocalizationState.IDLE
            self.move_mecanum_task = MoveMecanumTask.IDLE
            self.pick_box_task = PickBoxTask.IDLE


            # pass


    
    def _execute_move_mecanum_step(self):
        # pass
        # lấy vị trí hiện tại và vị trí đích của mecanum
        # tính quỹ đạo đường đi => gửi quỹ đạo cho robot
        # đợi robot phản hồi tới vị trí đích => chuyển sang task arm rotbo gắp
        # arm robot lấy box xong => lấy điểm đầu, điểm đích => tính quỹ đạo tiếp theo
        # gửi quỹ đạo đó cho robot => chờ tín hiệu hoàn thành của mecanum

        step = self.move_mecanum_task

        if step == MoveMecanumTask.START:
            # self.active_send_cmd_localization_for_client = False

            self.move_mecanum_task = MoveMecanumTask.GET_POSE_MECANUM_CURRENT
            self.log_message.emit(f"[MasterWorkflow] MoveMecanumTask: {self.move_mecanum_task.name}")
            print("[MasterWorkflow] self.move_mecanum_task: ", self.move_mecanum_task.name)
            # self.robot_state_changed.emit("ROBOT ĐANG DI CHUYỂN ĐẾN NGĂN KÉO", "white", "black")
            self._update_display_state(RobotDisplayState.MOVING_TO_DRAWER)

            self._execute_move_mecanum_step()
        
        # elif step == MoveMecanumTask.RECEIVE_POSITION_DRAWER_TARGET:
        #     print("[MasterWorkflow] self.move_mecanum_task: ", self.move_mecanum_task.name)

        #     # lấy vị trí đích từ tín hiệu GUI
        #     # nếu thực hiện qua hàm con và chờ tín hiệu => cho phần chuyển đổi trạng thái vào hàm chờ đó
        #     self.cmd_get_target_pose_mecanum_from_GUI.emit()
        #     # self.move_mecanum_task = MoveMecanumTask.GET_POSE_MECANUM_CURRENT
        #     # self._execute_move_mecanum_task()
        
        elif step == MoveMecanumTask.GET_POSE_MECANUM_CURRENT:
            print("[MasterWorkflow] self.move_mecanum_task: ", self.move_mecanum_task.name)

            self.cmd_get_current_pose_mecanum_from_Serial.emit()

        elif step == MoveMecanumTask.CALCULATE_TRAJECTORY_MECANUM:
            print("[MasterWorkflow] self.move_mecanum_task: ", self.move_mecanum_task.name)

            # hàm tính toán quỹ đạo ở đây
            # Điểm bắt đầu: self.current_pose_mecanum
            # Điểm đích: self.target_pose_mecanum
            self.path_trajectory = self.planner.plan(self.current_pose_mecanum, self.target_pose_mecanum)

            if self.path_trajectory is None:
                self.log_message.emit("[MasterWorkflow] LỖI: Không thể tìm thấy đường đi. Hủy bỏ nhiệm vụ.")
                # self.robot_state_changed.emit("LỖI: KHÔNG TÌM THẤY ĐƯỜNG ĐI", "red", "white")
                self._update_display_state(RobotDisplayState.ERROR_NO_PATH)
                self.move_mecanum_task = MoveMecanumTask.IDLE
                self.current_task = MasterTaskState.IDLE
                return

            print("[MasterWorkflow] self.path_trajectory: ", self.path_trajectory)
            print("[MasterWorkflow] self.current_pose_mecanum: ", self.current_pose_mecanum)
            print("[MasterWorkflow] self.target_pose_mecanum: ", self.target_pose_mecanum)

            self.move_mecanum_task = MoveMecanumTask.PERFORMANCE_MOVE_MECANUM_WITH_TRAJECTORY
            # self.log_message.emit(f"[MasterWorkflow] MoveMecanumTask: {self.move_mecanum_task.name}")
            self._execute_move_mecanum_step()
        
        elif step == MoveMecanumTask.PERFORMANCE_MOVE_MECANUM_WITH_TRAJECTORY:
            print("[MasterWorkflow] self.move_mecanum_task: ", self.move_mecanum_task.name)

            # gửi quỹ đạo và lệnh cho robot mecanum bám quỹ đạo
            self.signal_send_path_trajectory_to_Serialthread.emit([self.path_trajectory, self.yaw_target_mecanum])

            # pass

        elif step == MoveMecanumTask.FINISHED:
            print("[MasterWorkflow] self.move_mecanum_task: ", self.move_mecanum_task.name)

            self.move_mecanum_task = MoveMecanumTask.IDLE
            self.current_task = MasterTaskState.IDLE            
            self.pick_box_task = PickBoxTask.START
            self.current_task = MasterTaskState.PICK_BOX_TASK
            self.active_send_cmd_localization_for_client = False
            self._execute_pick_box_step()


            # self.pick_box_task = PickBoxTask.IDLE
            # self.current_task = MasterTaskState.IDLE
            # self.move_mecanum_task = MoveMecanumTask.IDLE
            # self.go_home_mecanum_task = GoHomeMecanumTask.START
            # self.log_message.emit("[MasterWorkflow] Đã hoàn thành quy trình gắp box.")
            # self.active_send_cmd_localization_for_client = True
            # # self.cmd_setup_camera_in_localization_for_client.emit()
            # time.sleep(2)
            # self._execute_go_home_mecanum_step()

    def _execute_pick_box_step(self):
        step = self.pick_box_task

        if step == PickBoxTask.START:
            print("[MasterWorkflow] self.pick_box_task: ", self.pick_box_task.name)
            self.pick_box_task = PickBoxTask.SEND_CMD_PICK_BOX
            # self.robot_state_changed.emit("ROBOT ĐANG GẮP BOX", "white", "black")
            self._update_display_state(RobotDisplayState.PICKING_BOX)
            self._execute_pick_box_step()
        # elif step == PickBoxTask.SEND_CMD_CANCEL_LOCALIZATION:
        #     print("[MasterWorkflow] self.pick_box_task: ", self.pick_box_task.name)

        #     self.pick_box_task = PickBoxTask.SEND_CMD_PICK_BOX
        #     self.cmd_cancel_localization.emit()
        #     # time.sleep(5)
        #     # self._execute_pick_box_step()

        elif step == PickBoxTask.SEND_CMD_PICK_BOX:
            print("[MasterWorkflow] self.pick_box_task: ", self.pick_box_task.name)
            cmd_client = {"command_name" : "START_FULL_PICKUP", "id_drawer" : self.id_drawer}
            time.sleep(1)
            self.cmd_slave_pick_box.emit(cmd_client)

        elif step == PickBoxTask.FINISHED:
            print("[MasterWorkflow] self.pick_box_task: ", self.pick_box_task.name)

            self.pick_box_task = PickBoxTask.IDLE
            self.current_task = MasterTaskState.GO_HOME_MECANUM
            self.move_mecanum_task = MoveMecanumTask.IDLE
            self.go_home_mecanum_task = GoHomeMecanumTask.START
            self.log_message.emit("[MasterWorkflow] Đã hoàn thành quy trình gắp box.")
            self.active_send_cmd_localization_for_client = True
            self.cmd_setup_camera_in_localization_for_client.emit()
            
            # self._execute_go_home_mecanum_step()
            

    def _execute_go_home_mecanum_step(self):
 
        step = self.go_home_mecanum_task

        if step == GoHomeMecanumTask.START:
            # self.robot_state_changed.emit("ROBOT GẮP BOX THÀNH CÔNG", "white", "black")
            self._update_display_state(RobotDisplayState.PICK_BOX_SUCCESS)
            time.sleep(1)
            self.go_home_mecanum_task = GoHomeMecanumTask.GET_POSE_MECANUM_CURRENT
            self.log_message.emit(f"[MasterWorkflow] GoHomeMecanumTask: {self.go_home_mecanum_task.name}")
            print("[MasterWorkflow] self.move_mecanum_task: ", self.go_home_mecanum_task.name)
            # self.robot_state_changed.emit("ROBOT ĐANG VỀ VỊ TRÍ HOME", "white", "black")
            self._update_display_state(RobotDisplayState.GOING_HOME)
            # self.target_pose_mecanum = []

            self._execute_go_home_mecanum_step()
        

        elif step == GoHomeMecanumTask.GET_POSE_MECANUM_CURRENT:
            self.log_message.emit(f"[MasterWorkflow] GoHomeMecanumTask: {self.go_home_mecanum_task.name}")

            self.cmd_get_current_pose_mecanum_from_Serial.emit()

        elif step == GoHomeMecanumTask.CALCULATE_TRAJECTORY_MECANUM:
            print("[MasterWorkflow] self.go_home_mecanum_task: ", self.go_home_mecanum_task.name)

    
            self.path_trajectory = self.planner.plan(self.current_pose_mecanum, self.target_mecanum_gohome)

            if self.path_trajectory is None:
                self.log_message.emit("[MasterWorkflow] LỖI: Không thể tìm thấy đường đi. Hủy bỏ nhiệm vụ.")
                self.go_home_mecanum_task = GoHomeMecanumTask.IDLE
                self.current_task = MasterTaskState.IDLE

                return

            print("[MasterWorkflow] self.path_trajectory: ", self.path_trajectory)
            print("[MasterWorkflow] self.current_pose_mecanum: ", self.current_pose_mecanum)
            print("[MasterWorkflow] self.target_mecanum_gohome: ", self.target_mecanum_gohome)

            self.go_home_mecanum_task = GoHomeMecanumTask.PERFORMANCE_MOVE_MECANUM_WITH_TRAJECTORY

            self._execute_go_home_mecanum_step()
        
        elif step == GoHomeMecanumTask.PERFORMANCE_MOVE_MECANUM_WITH_TRAJECTORY:
            print("[MasterWorkflow] self.go_home_mecanum_task: ", self.go_home_mecanum_task.name)
            # gửi quỹ đạo và lệnh cho robot mecanum bám quỹ đạo
            self.signal_send_path_trajectory_to_Serialthread.emit([self.path_trajectory, self.yaw_target_mecanum_gohome])

            # pass

        elif step == GoHomeMecanumTask.FINISHED:
            print("[MasterWorkflow] self.go_home_mecanum_task: ", self.go_home_mecanum_task.name)
            # self.robot_state_changed.emit("NHIỆM VỤ HOÀN THÀNH. ROBOT SẴN SÀNG.", "lightgreen", "black")
            # self._update_display_state(RobotDisplayState.TASK_COMPLETE)
            self.go_home_mecanum_task = GoHomeMecanumTask.IDLE
            # self.current_task = MasterTaskState.IDLE
            self.current_task = MasterTaskState.UNLOADING_BOX
            self.unloading_box_task = UnloadingBoxTask.START

            self._execute_unloading_box_step()


    def _execute_unloading_box_step(self):
        step = self.unloading_box_task 
        if step == UnloadingBoxTask.START:
            self._update_display_state(RobotDisplayState.UNLOADING_BOX)

            print("[MasterWorkflow] self.unloading_box_task: ", self.unloading_box_task.name)
            self.unloading_box_task = UnloadingBoxTask.SEND_CMD_UNLOADING_BOX
            self._execute_unloading_box_step()

        elif step == UnloadingBoxTask.SEND_CMD_UNLOADING_BOX:
            print("[MasterWorkflow] self.unloading_box_task: ", self.unloading_box_task.name)
            cmd_client = {"command_name" : "START_UNLOADING", "id_table" : self.id_table}
            # time.sleep(1)
            self.cmd_slave_pick_box.emit(cmd_client)

        elif step == UnloadingBoxTask.SETUP_LOCALIZATION:
            print("[MasterWorkflow] self.unloading_box_task: ", self.unloading_box_task.name)
            self.cmd_setup_camera_in_localization_for_client.emit()

        elif step == UnloadingBoxTask.FINISHED:
            print("[MasterWorkflow] self.unloading_box_task: ", self.unloading_box_task.name)
            self._update_display_state(RobotDisplayState.TASK_COMPLETE)
            self.current_task = MasterTaskState.IDLE
            self.unloading_box_task = UnloadingBoxTask.IDLE
            # self.cmd_setup_camera_in_localization_for_client.emit()
            self.signal_workflow_complete_process.emit()



            
            


            



    # @pyqtSlot(list) 
    # def received_target_pose_mecanum(self, pose_list):
    #     self.target_pose_mecanum = pose_list[:2]
    #     self.yaw_target_mecanum = pose_list[2]
    #     self.move_mecanum_task = MoveMecanumTask.GET_POSE_MECANUM_CURRENT
    #     self.log_message.emit(f"[MasterWorkflow] MoveMecanumTask: {self.move_mecanum_task.name}")
    #     self._execute_move_mecanum_step()

    @pyqtSlot(list)  # [x, y]
    def receive_current_pose_mecanum(self, pose_list):
        if self.move_mecanum_task == MoveMecanumTask.GET_POSE_MECANUM_CURRENT:
            self.current_pose_mecanum = pose_list  # [x, y]
            self.move_mecanum_task = MoveMecanumTask.CALCULATE_TRAJECTORY_MECANUM
            self.log_message.emit(f"[MasterWorkflow] MoveMecanumTask: {self.move_mecanum_task.name}")
            self._execute_move_mecanum_step()
        
        elif self.go_home_mecanum_task == GoHomeMecanumTask.GET_POSE_MECANUM_CURRENT:
            self.current_pose_mecanum = pose_list
            self.go_home_mecanum_task = GoHomeMecanumTask.CALCULATE_TRAJECTORY_MECANUM
            self.log_message.emit(f"[MasterWorkflow] GoHomeMecanumTask: {self.go_home_mecanum_task.name}")
            self._execute_go_home_mecanum_step()

    #nhận tín hiệu mecanum đã đi đến đích  
    @pyqtSlot()
    def on_complete_move_trajectory(self):
        if self.move_mecanum_task == MoveMecanumTask.PERFORMANCE_MOVE_MECANUM_WITH_TRAJECTORY:
            self.move_mecanum_task = MoveMecanumTask.FINISHED  # chưa có phần trả tín hiệu complete ở Serial
            self._execute_move_mecanum_step()

        elif self.go_home_mecanum_task == GoHomeMecanumTask.PERFORMANCE_MOVE_MECANUM_WITH_TRAJECTORY:
            self.go_home_mecanum_task = GoHomeMecanumTask.FINISHED
            self._execute_go_home_mecanum_step()


    #Khi arm_robot gửi tín hiệu hoàn thành từ network
    @pyqtSlot()
    def on_complete_pick_box_task(self):
        self.pick_box_task = PickBoxTask.FINISHED
        self._execute_pick_box_step()

    @pyqtSlot()
    def on_complete_unloading_box_task(self):
        self.unloading_box_task = UnloadingBoxTask.SETUP_LOCALIZATION
        self._execute_unloading_box_step()

    @pyqtSlot()
    def on_ready_for_streaming_from_client(self):
        self.log_message.emit(f"[Workflow] Client sẵn sàng gửi định vị tương đối.")
        self.active_send_cmd_localization_for_client = True
        self.setup_init_task = Setup_arm_robot_init.IDLE
        self.log_message.emit(f"[Workflow] Client sẵn sàng bắt đầu quy trình.")
        if self.current_task == MasterTaskState.GO_HOME_MECANUM:
            self._execute_go_home_mecanum_step()

        elif self.current_task == MasterTaskState.UNLOADING_BOX:
            if self.unloading_box_task == UnloadingBoxTask.SETUP_LOCALIZATION:
                self.unloading_box_task = UnloadingBoxTask.FINISHED
                self._execute_unloading_box_step()


    
    @pyqtSlot()
    def on_client_has_connected(self):
        if self.flag_connected:
            self.log_message.emit("[MasterWorkflow] Client đã kết nối. Gửi lệnh yêu cầu thiết lập camera...")
            self.cmd_setup_camera_in_localization_for_client.emit()
            # self.active_send_cmd_localization_for_client = True
            self.flag_connected = False
            # self.robot_state_changed.emit("ROBOT ĐÃ KẾT NỐI THÀNH CÔNG", "white", "black")
            self._update_display_state(RobotDisplayState.CONNECTED)
            


    @pyqtSlot()
    def on_client_complete_cancel_localization(self): #nhận tín hiệu hoàn thành lệnh hủy định vị, chuyển sang mode pickup
        # if self.pick_box_task == PickBoxTask.SEND_CMD_CANCEL_LOCALIZATION:
            
        self.log_message.emit("[MasterWorkflow] Client đã hoàn thành mode định vị")
        self.pick_box_task = PickBoxTask.SEND_CMD_PICK_BOX
        self._execute_pick_box_step()
    


    # def cal_trajectory_mecanum(self):
    #     self.path_trajectory = self.planner.plan(self.current_pose_mecanum, self.target_pose_mecanum)
    #     self._execute_move_mecanum_step()
    #     pass

