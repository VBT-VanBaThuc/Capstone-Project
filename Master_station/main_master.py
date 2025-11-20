import sys
import cv2
import numpy as np
from PyQt5.QtWidgets import QApplication, QMainWindow, QVBoxLayout, QLabel, QButtonGroup
from PyQt5.QtCore import QTimer, pyqtSignal, pyqtSlot, Qt
from PyQt5.QtGui import QImage, QPixmap



import sys
import os
import yaml


from GUI.GUI_v4 import Ui_MainWindow
from Camera_thread.navigate_camera import CameraQthread
from Serial_mecanum.Serial_connect_v7 import SerialQThread
from GUI.trajectory_window import TrajectoryWindow
from network_sever.network_Qthread import NetworkServerThread
from network_sever.MasterWorkflowThread import MasterWorkflowThread

from PyQt5.QtWidgets import QGraphicsRectItem, QGraphicsTextItem, QGraphicsScene
from PyQt5.QtCore import pyqtSignal, Qt
from PyQt5.QtGui import QBrush, QColor, QPen, QTransform, QFont

class DrawerGraphicsItem(QGraphicsRectItem):
    """
    Một đối tượng đồ họa đại diện cho một ngăn hàng.
    Nó CHỈ chứa dữ liệu và xử lý hiệu ứng hình ảnh (hover).
    Nó KHÔNG xử lý click hoặc phát tín hiệu.
    """
    def __init__(self, x, y, w, h, drawer_info):
        super().__init__(x, y, w, h)
        self.drawer_info = drawer_info  # Vẫn lưu thông tin như cũ
        self.setAcceptHoverEvents(True) # Vẫn giữ hiệu ứng hover

    # Khi chuột di vào phạm vi của item
    def hoverEnterEvent(self, event):
        # Tô viền xanh để người dùng biết họ đang chọn nó
        self.setPen(QPen(QColor(0, 150, 255), 2))
        super().hoverEnterEvent(event)

    # Khi chuột rời khỏi phạm vi của item
    def hoverLeaveEvent(self, event):
        # Trở về viền đen mặc định
        self.setPen(QPen(Qt.black, 1))
        super().hoverLeaveEvent(event)


class WarehouseScene(QGraphicsScene):
    """
    Một Scene tùy chỉnh có khả năng phát hiện click trên các DrawerGraphicsItem
    và phát ra tín hiệu.
    """
    # Vì QGraphicsScene kế thừa từ QObject, nó có thể có signal
    drawer_clicked = pyqtSignal(dict)

    def __init__(self, parent=None):
        super().__init__(parent)

    # Trong class WarehouseScene

    def mousePressEvent(self, event):
        # Lấy vị trí click và tìm xem có item nào ở đó không
        item = self.itemAt(event.scenePos(), QTransform())
        

        
        # Trường hợp 1: Click trúng hình chữ nhật nền (DrawerGraphicsItem)
        if isinstance(item, DrawerGraphicsItem):
            # Phát tín hiệu ngay lập tức
            self.drawer_clicked.emit(item.drawer_info)
            
        # Trường hợp 2: Click trúng chữ (QGraphicsTextItem)
        elif isinstance(item, QGraphicsTextItem) and isinstance(item.parentItem(), DrawerGraphicsItem):
            # Lấy item cha của nó, chính là hình chữ nhật chúng ta cần
            parent_drawer_item = item.parentItem()
            # Phát tín hiệu với thông tin từ item cha
            self.drawer_clicked.emit(parent_drawer_item.drawer_info)
            
        # Gọi hàm gốc để đảm bảo các chức năng khác của scene vẫn hoạt động
        super().mousePressEvent(event)

class ClickableLabel(QLabel):  #
    clicked = pyqtSignal(int, int)

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            x = event.pos().x()
            y = event.pos().y()
            self.clicked.emit(x, y)

    


class MainApp(QMainWindow):
    marker_init_updated = pyqtSignal(list)
    singal_btn_send_trajectory = pyqtSignal(list)
    target_yaw_changed = pyqtSignal(float)

    signal_click_in_frame = pyqtSignal(list)
    signal_change_mode_angle = pyqtSignal(list)

    signal_send_inf_select_port = pyqtSignal(list)

    sign_Off_trajectory_in_frame = pyqtSignal()

    # signal_send_target_pose_mecanum_to_workflow = pyqtSignal(list)

    signal_send_cmd_GUI_to_workflow = pyqtSignal(dict)
    

    def __init__(self):
        super().__init__()

        self.ui = Ui_MainWindow()
        self.ui.setupUi(self)
        self.latest_frame = None
        self.plot_window = None
        


        # === Ghi đè QLabel mặc định bằng ClickableLabel ===  setting sự kiện lấy tọa độ click chuột 
        self.video_label = ClickableLabel(self)     # Tạo label mới có khả năng bắt sự kiện click
        self.ui.video_label.deleteLater()           # Xóa QLabel mặc định do Qt tạo
        self.video_label.setGeometry(205, 175, 1024, 576)  # Cùng vị trí và kích thước như giao diện cũ
        self.video_label.setStyleSheet("background-color: black")
        self.video_label.setObjectName("video_label")
        self.video_label.clicked.connect(self.handle_video_click) #dùng để test

        # === Display drawer warehouse ===
        self.scene = WarehouseScene(self)
        self.ui.warehouse_view.setScene(self.scene)
        self.scene.drawer_clicked.connect(self.on_drawer_selected_from_map)

        # === Data warehouse
        # self.warehouse_data = None
        # self.load_config_and_populate_comboboxes("./maps/warehouse/warehouse_config.yaml")
        # self.ui.comboBox_row.currentIndexChanged.connect(self.on_row_selection_changed)
        self.warehouse_data = None
        self.current_target_drawer = None # Lưu thông tin ngăn đang được chọn
        self.selected_drawer_item = None 
        self.load_warehouse_config_and_draw_map("./maps/warehouse/warehouse_config.yaml")


        

        # === Setting GUI ====
        self.ui.edt_xd.setText(f"{0.0}")
        self.ui.edt_yd.setText(f"{0.0}")
        self.ui.edt_thetad.setText(f"{0.0}")
        
        #marker
        self.ui.edt_marker_x0.setText(f"{80.0}")
        self.ui.edt_marker_y0.setText(f"{40.0}")
        self.ui.edt_marker_x1.setText(f"{240.0}")
        self.ui.edt_marker_y1.setText(f"{40.0}")
        self.ui.edt_marker_x2.setText(f"{240.0}")
        self.ui.edt_marker_y2.setText(f"{160.0}")
        self.ui.edt_marker_x3.setText(f"{80.0}")
        self.ui.edt_marker_y3.setText(f"{160.0}")
        
        #mode angle trajecroty
        self.group = QButtonGroup(self)
        self.group.addButton(self.ui.radioButton)           #Góc cố định
        self.group.addButton(self.ui.radioButton_2)         #Góc thay đổi

        self.ui.radioButton.setChecked(True)
        
        #trajectory circle
        self.ui.edt_x_center.setText(f"{80.0}")
        self.ui.edt_y_center.setText(f"{80.0}")
        self.ui.edt_R_circle.setText(f"{80.0}")
        self.ui.edt_cycle_circle.setText(f"{20.0}")

        self.ui.btn_send_trajectory.setText("Bắt đầu")
        self.flag_state_btn_send_trajectory = False 
        self.fixed_angle_mode = True

        # self.ui.btn_send_trajectory.setDisabled(True)
        # self.ui.btn_send_setpoint.setDisabled(True)

        # === Setting GUI display_trajectory ===
        # self.ui.btn_camera.clicked.connect(self.open_plot_window)  #mở cửa số trajectory_window bằng button


        self.camera_thread = CameraQthread()
        self.master_workflow_thread = MasterWorkflowThread()
        self.network_thread = NetworkServerThread()
        self.serial_thread = SerialQThread(port="COM6")




        # === Khởi tạo thread camera ===
        self.camera_thread.frame_ready.connect(self.handle_frame)
        self.camera_thread.pose_ready.connect(self.update_pose_real_GUI)
        # self.camera_thread.pose_ready.connect(self.handle_pose)
        self.camera_thread.clicked_pose_setpoint_GUI.connect(self.update_setpoint_GUI)

        # === Khởi tạo thread serial ===
        # self.camera_thread.pose_ready.connect(self.serial_thread.update_current_pose)

        self.camera_thread.clicked_pose_setpoint_serial.connect(self.serial_thread.update_setpoint_click)
        self.camera_thread.pose_ready.connect(self.master_workflow_thread.on_global_pose_received)
        # self.ui.btn_camera.clicked.connect(self.serial_thread.start_sending_trajectory)  #mở cửa số trajectory_window bằng button

        self.serial_thread.trajectory_ref_for_plot.connect(self.camera_thread.set_target_path)
        self.serial_thread.new_pose_trajectory_for_plot.connect(self.camera_thread.target_tracking)
        self.serial_thread.new_pose_trajectory_for_plot.connect(self.GUI_current_setpoint_in_trajectory)
        self.serial_thread.signal_list_COM_serial.connect(self.display_COM_serial_in_ComboBox)
        self.serial_thread.signal_send_current_pose_mecanum_to_workflow.connect(self.master_workflow_thread.receive_current_pose_mecanum)
        self.serial_thread.signal_send_complete_path_trajectory.connect(self.master_workflow_thread.on_complete_move_trajectory)

        # === Khởi tạo luồng network ===
        self.network_thread.log_message.connect(self.print_log)
        self.network_thread.client_connected.connect(self.on_client_connected)
        

        # self.network_thread.local_T_cam_in_world_received.connect(self.master_workflow_thread.on_slave_data_received)
        self.network_thread.base_pose_in_world_received.connect(self.master_workflow_thread.on_slave_data_received)

        self.network_thread.client_complete_pick_box_task.connect(self.master_workflow_thread.on_complete_pick_box_task)
        self.network_thread.signal_ready_for_streaming_from_client.connect(self.master_workflow_thread.on_ready_for_streaming_from_client)
        self.network_thread.client_connected.connect(self.master_workflow_thread.on_client_has_connected)
        self.network_thread.signal_complete_cancel_localization_in_client.connect(self.master_workflow_thread.on_client_complete_cancel_localization)
        self.network_thread.client_complete_unloading_box_task.connect(self.master_workflow_thread.on_complete_unloading_box_task)
    

        # === Khởi tạo luồng masterworkflow ===
        self.master_workflow_thread.cmd_request_local_pose.connect(lambda: self.network_thread.send_command({"command_name" : "START_POSE_STREAM"}))
        self.master_workflow_thread.cmd_stop_local_pose_stream.connect(lambda: self.network_thread.send_command({"command_name" : "STOP_POSE_STREAM"}))
        self.master_workflow_thread.log_message.connect(self.on_log_msg_master_workflow_thread)
        self.master_workflow_thread.cmd_get_current_pose_mecanum_from_Serial.connect(self.serial_thread.send_current_pose_mecanum_to_workflow)
        # self.master_workflow_thread.cmd_get_target_pose_mecanum_from_GUI.connect(self.send_taeget_pose_to_workflow)
        self.master_workflow_thread.signal_send_path_trajectory_to_Serialthread.connect(self.serial_thread.receive_path_trajectory_from_workflow)
        self.master_workflow_thread.cmd_slave_pick_box.connect(self.network_thread.send_command)
        self.master_workflow_thread.cmd_setup_camera_in_localization_for_client.connect(lambda: self.network_thread.send_command({"command_name" : "START_LOCALIZATION"}))
        self.master_workflow_thread.cmd_cancel_localization.connect(lambda : self.network_thread.send_command({"command_name" : "CANCEL_TASK"}))
        # 4. Master Workflow gửi pose CUỐI CÙNG cho Serial Thread để điều khiển
        self.master_workflow_thread.final_pose_for_controller.connect(self.serial_thread.update_current_pose)    
        self.master_workflow_thread.signal_send_T_base_in_world_slave_to_Serialthread.connect(self.serial_thread.update_current_T_aruco_slave_for_EKF)
        self.master_workflow_thread.signal_workflow_complete_process.connect(self.on_complete_process)
        self.master_workflow_thread.robot_state_changed.connect(self.update_robot_status)
        # self.signal_send_target_pose_mecanum_to_workflow.connect(self.master_workflow_thread.received_target_pose_mecanum)


        #event clicked
        self.ui.btn_set_marker.clicked.connect(self.on_btn_set_marker)
        self.marker_init_updated.connect(self.camera_thread.updated_init_marker)

        self.ui.btn_send_trajectory.clicked.connect(self.on_btn_send_trajectory)
        self.singal_btn_send_trajectory.connect(self.serial_thread.start_sending_trajectory_v2)

        # self.ui.btn_close

        # editingFinished: Tín hiệu được phát khi người dùng nhấn Enter hoặc click ra ngoài
        self.ui.edt_thetad.editingFinished.connect(self.on_target_yaw_changed)
        self.target_yaw_changed.connect(self.serial_thread.set_target_yaw)

        self.video_label.clicked.connect(self.on_clicked_frame_GUI)
        self.signal_click_in_frame.connect(self.camera_thread.get_pose_aruco_clicked)

        self.group.buttonClicked.connect(self.on_radio_click)
        self.signal_change_mode_angle.connect(self.serial_thread.update_angle_mode)
        self.serial_thread.read_name_COM_serial()

        self.ui.btn_serial_com.clicked.connect(self.on_btn_serial_com)
        self.signal_send_inf_select_port.connect(self.serial_thread.connect_port)
        self.serial_thread.signal_connect_com_success.connect(self.update_state_btn_serial_com)
        
        self.sign_Off_trajectory_in_frame.connect(self.camera_thread.Off_trajectory_in_frame)

        # self.ui.btn_start.clicked.connect(self.on_btn_start)
        self.signal_send_cmd_GUI_to_workflow.connect(self.master_workflow_thread._on_command_GUI)

        self.ui.btn_start_process.clicked.connect(self.on_btn_start_process)

        self.ui.edt_status_robot.setReadOnly(True) # Không cho người dùng sửa
        self.update_robot_status("ROBOT CHƯA KẾT NỐI", "yellow", "black")
        self.ui.btn_start_process.setDisabled(True)






        # === Timer để hiển thị frame + kiểm tra phím nhấn ===
        self.display_timer = QTimer()
        self.display_timer.timeout.connect(self.update_video_label)
        self.display_timer.start(30)

        # === Bắt đầu các thread ===
        self.camera_thread.start()
        self.serial_thread.start()
        self.network_thread.start()
        self.master_workflow_thread.start()


    # === network_thread ===
    @pyqtSlot(str)
    def print_log(self, message):
        print(message) # Hoặc hiển thị lên một status bar trên GUI

    @pyqtSlot(str)
    def on_client_connected(self, client_info):
        self.print_log(f"Đã có kết nối từ: {client_info}")
        # Cập nhật trạng thái trên GUI nếu cần


    # =======================================================================

    # ==== MasterWorkflow ====
    @pyqtSlot(str)
    def on_log_msg_master_workflow_thread(self, log_msg):
        print(log_msg)

    # @pyqtSlot()
    # def send_taeget_pose_to_workflow(self):
    #     x_target = self.ui.edt_x_target.text()
    #     y_target = self.ui.edt_y_target.text()
    #     yaw_target = self.ui.edt_yaw_target.text()

    #     if x_target.isdigit() and y_target.isdigit() and yaw_target.isdigit():
    #         self.signal_send_target_pose_mecanum_to_workflow.emit([float(x_target)/100.0, float(y_target)/100.0, float(yaw_target)])
    #     else:
    #         print("[GUI] Nhập số không hợp lệ. Vui lòng nhập lại.")
    @pyqtSlot()
    def on_complete_process(self):
        self.ui.btn_start_process.setDisabled(False)
        self.signal_click_in_frame.connect(self.camera_thread.get_pose_aruco_clicked)
        

    @pyqtSlot(float, float)
    def update_setpoint_GUI(self, setpoint_x, setpoint_y):
        self.ui.edt_xd.setText(f"{setpoint_x:.1f}")
        self.ui.edt_yd.setText(f"{setpoint_y:.1f}")


    def update_pose_real_GUI(self, pose_list):
        x, y, yaw = pose_list
        x = x
        y = y
        if (x is not None) and (y is not None) and (yaw is not None):
            self.ui.edt_x_real.setText(f"{x:.1f}")
            self.ui.edt_y_real.setText(f"{y:.1f}")
            self.ui.edt_theta_real.setText(f"{yaw:.1f}")


    # === Display position drawer GUI =====

    def load_warehouse_config_and_draw_map(self, config_path):
        try:
            with open(config_path, 'r', encoding='utf-8') as file:
                self.warehouse_data = yaml.safe_load(file)
            print("[GUI] Tải cấu hình kho hàng thành công.")
            
            # Gọi hàm vẽ sau khi đã có dữ liệu
            self.draw_warehouse_map()

        except FileNotFoundError:
            print(f"[GUI] Lỗi: Không tìm thấy file cấu hình tại '{config_path}'.")
        except Exception as e:
            print(f"[GUI] Lỗi khi đọc file cấu hình: {e}")

    def draw_warehouse_map(self):
        if not self.warehouse_data or 'rows' not in self.warehouse_data:
            print("[GUI] Dữ liệu kho không hợp lệ, không thể vẽ.")
            return

        self.scene.clear() # Xóa mọi thứ trên bản đồ cũ trước khi vẽ lại

        # --- Các hằng số để tùy chỉnh giao diện bản đồ (bạn có thể thay đổi) ---
        SHELF_WIDTH = 100       # Chiều rộng của một dãy kệ (pixel)
        DRAWER_HEIGHT = 50      # Chiều cao của một ngăn (pixel)
        SHELF_SPACING = 50      # Khoảng cách giữa các dãy kệ
        DRAWER_SPACING = 10     # Khoảng cách giữa các ngăn trong 1 kệ
        PADDING = 15            # Đệm xung quanh

        # === BẮT ĐẦU VÒNG LẶP TỰ ĐỘNG VẼ ===
        shelf_label_font = QFont()
        shelf_label_font.setPointSize(16)  # Cỡ chữ 16, bạn có thể thay đổi
        shelf_label_font.setBold(True)     # In đậm cho dễ nhìn
        # Dùng enumerate để có cả chỉ số (shelf_index) và dữ liệu (row)
        for shelf_index, row in enumerate(self.warehouse_data['rows']):
            # Tính toán vị trí X cho cả dãy kệ hiện tại
            shelf_x = PADDING + shelf_index * (SHELF_WIDTH + SHELF_SPACING)

            # Vẽ tên dãy kệ (ví dụ: "Dãy A")
            shelf_label = QGraphicsTextItem(row['display_name'])
            shelf_label.setFont(shelf_label_font)
            shelf_label.setPos(shelf_x, 0)
            self.scene.addItem(shelf_label)

            # Duyệt qua từng ngăn (drawer) trong dãy kệ
            for drawer_index, drawer in enumerate(row['drawers']):
                # Tính toán vị trí Y cho ngăn hiện tại
                drawer_y = PADDING + 30 + drawer_index * (DRAWER_HEIGHT + DRAWER_SPACING)

                # TẠO MỘT VIÊN GẠCH - một hình chữ nhật có thể click
                # Ta truyền toàn bộ dictionary 'drawer' vào trong nó
                drawer_item = DrawerGraphicsItem(shelf_x, drawer_y, SHELF_WIDTH, DRAWER_HEIGHT, drawer)
                drawer_item.setBrush(QBrush(QColor(230, 230, 230)))
                drawer_item.setPen(QPen(Qt.black, 1)) 

                
                # **KẾT NỐI MẤU CHỐT**: Khi item này được click, nó sẽ gọi hàm on_drawer_selected_from_map
                # drawer_item.clicked.connect(self.on_drawer_selected_from_map) 
                self.scene.addItem(drawer_item)     

                # Thêm tên ngăn vào giữa hình chữ nhật              
                text_item = QGraphicsTextItem(drawer['display_name'], drawer_item)
                text_rect = text_item.boundingRect()
                text_item.setPos(shelf_x + (SHELF_WIDTH - text_rect.width()) / 2,
                                drawer_y + (DRAWER_HEIGHT - text_rect.height()) / 2)
    


    @pyqtSlot(dict)
    def on_drawer_selected_from_map(self, drawer_info):
        """
        Slot này được kích hoạt khi một ClickableDrawerItem phát ra tín hiệu 'clicked'.
        'drawer_info' chính là dictionary của ngăn đã được click.
        """
        print(f"[Map] Đã chọn: {drawer_info['display_name']} (Aruco ID: {drawer_info['aruco_id']})")

        # Lưu lại thông tin ngăn đã chọn để dùng cho nút "START PROCESS"
        self.current_target_drawer = drawer_info
        self.ui.btn_start_process.setDisabled(False)

        for item in self.scene.items():
            if isinstance(item, DrawerGraphicsItem):
                item.setBrush(QBrush(QColor(230, 230, 230))) # Trả về màu xám

        # 2. Tìm và tô đậm item mới được chọn
        for item in self.scene.items():
            if isinstance(item, DrawerGraphicsItem) and item.drawer_info['aruco_id'] == drawer_info['aruco_id']:
                item.setBrush(QBrush(QColor(173, 216, 230))) # Tô màu xanh nhạt
                break
                    
        # (Tùy chọn) Cập nhật các ComboBox cho đồng bộ
        self.ui.comboBox_row.setCurrentText(self.find_row_name_for_drawer(drawer_info['aruco_id']))
        self.ui.comboBox_drawer.setCurrentText(drawer_info['display_name'])

    # (Hàm phụ trợ cho bước tùy chọn ở trên)
    def find_row_name_for_drawer(self, aruco_id):
        for row in self.warehouse_data['rows']:
            for drawer in row['drawers']:
                if drawer['aruco_id'] == aruco_id:
                    return row['display_name']
        return ""
    # =============================================================================================
           
    # === Update Status Robot ===
    # Đặt hàm này bên trong class MainApp
    @pyqtSlot(str, str, str)
    def update_robot_status(self, text, color_name, color):
        """Cập nhật văn bản và màu nền cho QLineEdit trạng thái robot."""
        self.ui.edt_status_robot.setText(text)
        
        # Thiết lập màu sắc dựa trên tên màu
        style_sheet = f"QLineEdit {{ background-color: {color_name}; color: {color}; }}"
        self.ui.edt_status_robot.setStyleSheet(style_sheet)
        
    def load_config_and_populate_comboboxes(self,path_config):
        try:
            with open(path_config, 'r', encoding='utf-8') as file:
                self.warehouse_data = yaml.safe_load(file)
            
            if self.warehouse_data and 'rows' in self.warehouse_data:
                self.ui.comboBox_row.clear()
                # Thêm tên các dãy vào ComboBox Dãy
                for row in self.warehouse_data['rows']:
                    self.ui.comboBox_row.addItem(row['display_name'])
                
                # Tự động cập nhật ComboBox Ngăn cho dãy đầu tiên
                self.on_row_selection_changed() 
                print("[GUI] Tải cấu hình kho hàng thành công.")
            else:
                print("[GUI] Lỗi: File cấu hình không hợp lệ.")
        except FileNotFoundError:
            print("[GUI] Lỗi: Không tìm thấy file 'warehouse_config.yaml'.")
        except Exception as e:
            print(f"[GUI] Lỗi khi đọc file cấu hình: {e}")

    
    def on_row_selection_changed(self):
        if not self.warehouse_data:
            return
        
        select_row_name = self.ui.comboBox_row.currentText()
        self.ui.comboBox_drawer.clear()

        for row in self.warehouse_data["rows"]:
            if row["display_name"] == select_row_name:
                for drawer in row["drawers"]:
                    self.ui.comboBox_drawer.addItem(drawer["display_name"])
                break
        
    def on_btn_start_process(self):
        target_drawer = self.current_target_drawer 
        if target_drawer:
            # Lấy tọa độ và ID từ config
            pose_cm = target_drawer['approach_pose']
            aruco_id = target_drawer['aruco_id']
            target_pose_m = [pose_cm[0] / 100.0, pose_cm[1] / 100.0, pose_cm[2]]

            command = {
                "command_name": "START_PROCESS",
                "target_pose": target_pose_m,
                "aruco_id": aruco_id
            }

            print(f"[GUI] Đã gửi lệnh START_PROCESS: {command}")
            self.signal_send_cmd_GUI_to_workflow.emit(command)
            # self.ui.btn_start_process.setDisabled(True)
            # self.signal_click_in_frame.disconnect(self.camera_thread.get_pose_aruco_clicked)
        else:
            print("[GUI] Lỗi: Không tìm thấy thông tin cho ngăn kéo được chọn.")


    def on_btn_start(self):
        pass
        # x_target = self.ui.edt_x_target.text()
        # y_target = self.ui.edt_y_target.text()
        # yaw_target = self.ui.edt_yaw_target.text()

        # if x_target.isdigit() and y_target.isdigit() and yaw_target.isdigit():
        #     print("[GUI] Đã gửi lệnh  'command_name' : 'START_PROCESS'")
        #     self.signal_send_cmd_GUI_to_workflow.emit({"command_name" : "START_PROCESS"})
        # else:
        #     print("[GUI] Nhập số không hợp lệ. Vui lòng nhập lại.")

    def on_btn_set_marker(self):
        try:
            x0 = float(self.ui.edt_marker_x0.text())*10.0
            y0 = float(self.ui.edt_marker_y0.text())*10.0
            x1 = float(self.ui.edt_marker_x1.text())*10.0
            y1 = float(self.ui.edt_marker_y1.text())*10.0
            x2 = float(self.ui.edt_marker_x2.text())*10.0
            y2 = float(self.ui.edt_marker_y2.text())*10.0
            x3 = float(self.ui.edt_marker_x3.text())*10.0
            y3 = float(self.ui.edt_marker_y3.text())*10.0

            self.marker_init_updated.emit([[x0,y0], [x1,y1], [x2,y2], [x3,y3]])
            print("Đã gửi thông số cài đặt marker.")
        except ValueError:
            print("[GUI]: Tọa độ marker không hợp lệ")

    def on_btn_send_trajectory(self):
        try:
            center_x = float(self.ui.edt_x_center.text())
            center_y = float(self.ui.edt_y_center.text())
            R_circle = float(self.ui.edt_R_circle.text())
            T = float(self.ui.edt_cycle_circle.text())

            selected_button = self.group.checkedButton()
            if  selected_button == self.ui.radioButton: #Góc cố định
                orientation_mode = "FIXED"
                self.fixed_angle_mode = True
                print("orientation_mode: ", orientation_mode)
            elif selected_button == self.ui.radioButton_2:  #Góc thay đổi
                orientation_mode = "TANGENT"
                self.fixed_angle_mode = False
                print("orientation_mode: ", orientation_mode)

            if self.ui.btn_serial_com.text() == "Đóng COM":

                if self.ui.btn_send_trajectory.text() == "Bắt đầu":
                    self.ui.btn_send_trajectory.setText("Dừng")
                    current_mode = "TRACKING"
                elif self.ui.btn_send_trajectory.text() == "Dừng":
                    self.ui.btn_send_trajectory.setText("Bắt đầu")
                    current_mode = "IDLE"
                    self.sign_Off_trajectory_in_frame.emit()


                self.singal_btn_send_trajectory.emit([center_x, center_y, R_circle, T, orientation_mode, current_mode])
            
            new_yaw_deg = float(self.ui.edt_thetad.text())
            self.target_yaw_changed.emit(new_yaw_deg)

            self.flag_state_btn_send_trajectory = not self.flag_state_btn_send_trajectory
        except ValueError:
            print("[GUI]: Thông số quỹ đạo tròn không hợp lệ")

    def on_target_yaw_changed(self):
        try:
            # Đọc giá trị MỘT LẦN
            new_yaw_deg = float(self.ui.edt_thetad.text())
            
            # Phát tín hiệu đi
            self.target_yaw_changed.emit(new_yaw_deg)
            print(f"GUI: Đã gửi góc đặt yaw mới: {new_yaw_deg} độ.")
            
        except ValueError:
            print("GUI: Giá trị góc yaw không hợp lệ.")

    def on_clicked_frame_GUI(self, x, y):
        yaw = float(self.ui.edt_thetad.text())
        self.signal_click_in_frame.emit([x, y, yaw])

    def on_btn_serial_com(self):
        select_com = self.ui.comboBox_serial.currentText()

        text_btn = self.ui.btn_serial_com.text()

        # if text_btn == "Mở COM":
        #     self.ui.btn_serial_com.setText("Đóng COM")
        #     self.ui.comboBox_serial.setDisabled(True)
        #     cmd = "Mở COM"
        # elif text_btn == "Đóng COM":
        #     self.ui.btn_serial_com.setText("Mở COM")
        #     self.ui.comboBox_serial.setDisabled(False)
        #     cmd = "Đóng COM"
        print("cmd: ", text_btn)


        self.signal_send_inf_select_port.emit([select_com, text_btn])
    
    @pyqtSlot(bool)
    def update_state_btn_serial_com(self, flag):
        if  flag:
            self.ui.btn_serial_com.setText("Đóng COM")
            self.ui.comboBox_serial.setDisabled(True)
        else:
            self.ui.btn_serial_com.setText("Mở COM")
            self.ui.comboBox_serial.setDisabled(False)


            

    @pyqtSlot(float, float, float)
    def GUI_current_setpoint_in_trajectory(self, xd, yd, thetad):
        self.ui.edt_xd.setText(f"{xd:.1f}")
        self.ui.edt_yd.setText(f"{yd:.1f}")
        if not self.fixed_angle_mode:
            self.ui.edt_thetad.setText(f"{np.degrees(thetad):.1f}")

    @pyqtSlot(list)
    def display_COM_serial_in_ComboBox(self, list_com):
        self.ui.comboBox_serial.clear()
        for port in list_com:
            # Hiển thị tên + mô tả
            self.ui.comboBox_serial.addItem(f"{port}")
        print("[Serial] list_comports: ", list_com)

    def on_radio_click(self, button):
        #lấy biến
        if button == self.ui.radioButton:   #góc cố định
            cmd = "FIXED"
            self.fixed_angle_mode = True
        elif button == self.ui.radioButton_2:
            cmd = "TANGENT"
            self.fixed_angle_mode = False
        thetad = self.ui.edt_thetad.text()
        self.signal_change_mode_angle.emit([cmd, float(thetad)] )


    def open_plot_window(self):
        if self.plot_window is None:
            self.plot_window = TrajectoryWindow()

            #tạo kết nối cho serial đến cửa sổ hiển thị quỹ đạo
            # self.serial_thread.trajectory_ref_for_plot.connect(self.plot_window.display_target_path) #kết nối tín hiệu gửi toàn bộ quỹ đạo
            # self.serial_thread.new_pose_trajectory_for_plot.connect(self.plot_window.update_real_time_plot) #kết nối tín hiệu gửi pose thực tế
            
            # self.plot_window.closing.connect(self.on_plot_window_closed)
        
        # 4. LUÔN LUÔN hiển thị cửa sổ. 
        # Nếu nó chưa được hiển thị, nó sẽ xuất hiện.
        # Nếu nó đã hiển thị nhưng bị che bởi cửa sổ khác, nó sẽ được đưa lên trên.
        self.plot_window.show()
        
        # (Tùy chọn nhưng nên có) Kích hoạt cửa sổ để nó nhận focus
        self.plot_window.activateWindow()
    # === Slot để xử lý khi cửa sổ vẽ đồ thị bị đóng ===
    @pyqtSlot()
    def on_plot_window_closed(self):
        print("Cửa sổ vẽ đồ thị đã đóng. Dọn dẹp tham chiếu.")
        # Ngắt kết nối để tránh lỗi khi mở lại cửa sổ
        if self.plot_window:
            try:
                # self.serial_thread.trajectory_ref_for_plot.disconnect(self.plot_window.display_target_path)
                # self.serial_thread.new_pose_trajectory_for_plot.disconnect(self.plot_window.update_real_time_plot)
                self.camera_thread.Off_trajectory_in_frame()
                
            except TypeError:
                # Lỗi này xảy ra nếu một kết nối đã bị ngắt trước đó, có thể bỏ qua
                pass
            self.plot_window = None

    def handle_frame(self, frame):
        self.latest_frame = frame.copy()  # Lưu frame mới nhất

        aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        parameters = cv2.aruco.DetectorParameters()
        detector = cv2.aruco.ArucoDetector(aruco_dict, parameters)
        corners, ids, _ = detector.detectMarkers(self.latest_frame)

        if ids is not None:
            cv2.aruco.drawDetectedMarkers(self.latest_frame, corners, ids)

    def update_video_label(self):
        if self.latest_frame is not None:
            # Convert BGR (OpenCV) → RGB (QImage)
            self.frame_display = cv2.resize(self.latest_frame, (1024, 576), cv2.INTER_AREA)
            rgb_image = cv2.cvtColor(self.frame_display, cv2.COLOR_BGR2RGB)
            h, w, ch = rgb_image.shape
            bytes_per_line = ch * w
            qt_image = QImage(rgb_image.data, w, h, bytes_per_line, QImage.Format_RGB888)
            pixmap = QPixmap.fromImage(qt_image)
            self.video_label.setPixmap(pixmap)  # Dùng video_label mới

    def handle_video_click(self, x, y):
        print(f"[Click] Pixel tại: x = {x}, y = {y}")
        # self.video_label.connect(self.camera_thread.get_pose_aruco_clicked)

        # Nếu có homography để tính ra tọa độ thực
        if hasattr(self, 'H') and self.H is not None:
            pixel = np.array([[x], [y], [1]], dtype=np.float32)
            real = np.dot(self.H, pixel)
            real = real / real[2][0]
            print(f"[Convert] Vị trí thực: x = {real[0][0]:.1f} cm, y = {real[1][0]:.1f} cm")

            


    def closeEvent(self, event):
        if self.plot_window:
            self.plot_window.close()
            
        # Dừng luồng khi tắt ứng dụng
        self.camera_thread.running = False
        self.camera_thread.quit()
        self.camera_thread.wait()


        self.serial_thread.running = False
        self.serial_thread.quit()
        self.serial_thread.wait()

        self.network_thread.running = False
        self.network_thread.quit()
        self.network_thread.wait()
        event.accept()

if __name__ == "__main__":
    app = QApplication(sys.argv)
    main_window = MainApp()
    main_window.show()
    sys.exit(app.exec_())
