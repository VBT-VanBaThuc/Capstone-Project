import sys
import signal
from PyQt5.QtCore import QCoreApplication, QTimer

from network_client.network_client import NetworkClientThread
from Serial_thread.Workflow.workflow_manager_thread import WorkflowManagerQThread
from Camera_thread.CameraThread_v2 import CameraSlaveThread
# from Camera.camera_manager import CameraManager
# from UART.RobotControlThread import RobotControlThread
from Serial_thread.RobotControlThread import RobotControlThread


def graceful_shutdown(signum, frame):
    """Hàm này sẽ được gọi khi nhấn Ctrl+C."""
    print("\n[MAIN] Nhận được tín hiệu dừng (Ctrl+C). Bắt đầu tắt hệ thống...")
    # Yêu cầu vòng lặp sự kiện của PyQt kết thúc
    QCoreApplication.instance().quit()

def check_for_interrupt():
    pass

if __name__ == "__main__":

    signal.signal(signal.SIGINT, graceful_shutdown)
    app = QCoreApplication(sys.argv)

    
    # === Khởi tạo luồng ===
    network_thread = NetworkClientThread(server_ip="192.168.0.2")
    camera_thread = CameraSlaveThread(id_cam = 0, select_stereo= True)
    workflow_thread = WorkflowManagerQThread()
    arm_robot_thread = RobotControlThread()

    timer = QTimer()
    timer.timeout.connect(check_for_interrupt)
    timer.start(200) # 100 milliseconds

    def start_system_components(success, message):
        print(f"[MAIN] Tín hiệu từ camera: {message}")
        if success:
            # Nếu camera OK, khởi động các luồng còn lại
            print("[MAIN] Camera sẵn sàng. Đang khởi động các thành phần còn lại của hệ thống...")
            network_thread.start()
            workflow_thread.start()
            arm_robot_thread.start()

            print("\n--- HỆ THỐNG SLAVE ĐÃ SẴN SÀNG ---")
            print("(Nhấn Ctrl+C để thoát chương trình một cách an toàn)\n")
        else:
            print("[MAIN] Lỗi nghiêm trọng, không thể khởi động hệ thống. Đang tắt...")
            QCoreApplication.instance().quit()

    camera_thread.camera_ready.connect(start_system_components)

    # === Kết nối tín hiệu ===

    # sever - slave
    network_thread.command_received.connect(workflow_thread.on_network_command)


    # workflow_thread gửi yêu cầu
    workflow_thread.cmd_control_gripper.connect(arm_robot_thread.set_angle_open_gripper)
    workflow_thread.cmd_control_angle_camera.connect(arm_robot_thread.set_angle_camera)
    workflow_thread.cmd_get_pose_arm_robot.connect(arm_robot_thread.send_pose_ee_arm_robot)
    workflow_thread.cmd_detect_aruco.connect(camera_thread.send_pose_aruco_in_camera)
    workflow_thread.cmd_get_T_ee2cam_arm_robot.connect(arm_robot_thread.send_T_ee2cam_robot)
    workflow_thread.cmd_move_arm_robot.connect(arm_robot_thread.start_move_process)
    workflow_thread.send_data_to_network.connect(network_thread.send_data)
    workflow_thread.cmd_get_frameLR_camera_stereo.connect(camera_thread.send_frameLR_stereo)
    # workflow_thread.cmd_get_frame_camera_from_signal_timer.connect(camera_thread.send_pose_aruco_in_world_to_workflow)
    workflow_thread.cmd_implement_slow_motion_gripper.connect(arm_robot_thread.implement_slow_motion_gripper)
    workflow_thread.cmd_set_localization_active.connect(camera_thread.set_localization_active)
    workflow_thread.cmd_set_angle_open_gripper.connect(arm_robot_thread.set_angle_open_gripper)
    workflow_thread.cmd_get_pose_arm_robot_for_localization.connect(arm_robot_thread.handle_get_pose_request)

    


    # arm_robot trả data về
    arm_robot_thread.signal_send_data_pose_ee_arm_robot.connect(workflow_thread.receive_pose_ee_arm_robot)
    arm_robot_thread.singal_send_T_ee2cam_arm_robot.connect(workflow_thread.receive_T_ee2cam_robot)
    arm_robot_thread.process_move_finished.connect(workflow_thread.on_arm_robot_move_complete)
    arm_robot_thread.log_message.connect(workflow_thread.print_log_message)
    arm_robot_thread.signal_set_angle_camera_complete.connect(workflow_thread.receive_signal_set_angle_complete)
    arm_robot_thread.signal_slow_motion_gripper_complete.connect(workflow_thread.receive_signal_slow_motion_gripper_complete)
    arm_robot_thread.signal_set_angle_open_gripper_complete.connect(workflow_thread.receive_signal_set_angle_open_gripper_complete)
    arm_robot_thread.signal_send_data_pose_ee_arm_robot_for_localization.connect(workflow_thread.receive_pose_ee_arm_robot_for_localization)

    #camera trả data về
    camera_thread.send_data_pose_aruco.connect(workflow_thread.receive_pose_aruco_in_camera)
    camera_thread.singal_send_frameLR_camera_stereo.connect(workflow_thread.receive_frameLR_camera_stereo)
    camera_thread.new_frame_trigger.connect(workflow_thread.on_new_frame_trigger)
    camera_thread.signal_send_pose_aruco_to_workflow.connect(workflow_thread.receive_cam_pose_for_localization)
    # camera_thread.signal_send_pose_aruco_to_workflow.connect(workflow_thread.receive_poses_aruco_local_from_camera)


    # network_thread.start()
    camera_thread.start()
    # workflow_thread.start()
    # arm_robot_thread.start()

    # print("--- HỆ THỐNG SLAVE ĐÃ SẴN SÀNG ---")
    print("(Nhấn Ctrl+C để thoát chương trình một cách an toàn)\n")
    
    # === Bắt đầu vòng lặp sự kiện ===
    # Lệnh này sẽ bị block cho đến khi app.quit() được gọi
    app.exec_()

    # === Bước 3: Dọn dẹp sau khi vòng lặp kết thúc ===
    print("[MAIN] Vòng lặp sự kiện đã kết thúc. Đang dọn dẹp các luồng...")

    # Gửi tín hiệu dừng cho từng luồng
    network_thread.stop()
    camera_thread.stop()
    # workflow_thread không cần stop() vì nó sẽ tự thoát khi app.exec_() kết thúc
    arm_robot_thread.stop()

    # Đợi cho các luồng thực sự kết thúc
    network_thread.wait()
    camera_thread.wait()
    arm_robot_thread.wait()

    print("[MAIN] Tất cả các luồng đã dừng. Thoát chương trình.")
    sys.exit(0) # Thoát với mã thành công






