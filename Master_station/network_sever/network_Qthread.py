import socket
import json
import time
from PyQt5.QtCore import QThread, pyqtSignal, QMutex

class NetworkServerThread(QThread):
    log_message = pyqtSignal(str)
    local_pose_received = pyqtSignal(dict) # (anchor_id, rel_x, rel_y, rel_theta)
    local_T_cam_in_world_received = pyqtSignal(object) # T_aruco (4x4)
    base_pose_in_world_received = pyqtSignal(object)
    client_connected = pyqtSignal(str)
    client_disconnected = pyqtSignal(str)
    client_status_updated = pyqtSignal(str, str) # client_address, status

    client_complete_pick_box_task = pyqtSignal()
    client_complete_unloading_box_task = pyqtSignal()
    signal_ready_for_streaming_from_client = pyqtSignal()
    signal_complete_cancel_localization_in_client = pyqtSignal()

    def __init__(self, host='0.0.0.0', port=65432, parent=None):
        super().__init__(parent)
        self.host = host
        # self.host = '127.0.0.1' 
        self.host = '0.0.0.0'
        self.port = port
        self.running = False
        self.client_socket = None
        self.client_address = None

        self.client_address = None
        self.client_status = "DISCONNECTED" # Thêm biến trạng thái
        self.command_queue = []
        self.queue_mutex = QMutex()

    def run(self):
        self.running = True
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as server_socket:
                server_socket.bind((self.host, self.port))
                server_socket.listen()
                self.log_message.emit(f"[Network] Server đang lắng nghe trên {self.host}:{self.port}")

                while self.running:
                    # Chấp nhận kết nối (đây là hàm blocking, nên cần timeout)
                    server_socket.settimeout(1.0) # Timeout 1 giây để kiểm tra self.running
                    try:
                        self.client_socket, self.client_address = server_socket.accept()
                        self.log_message.emit(f"[Network] Đã kết nối từ: {self.client_address}")
                        self.client_connected.emit(str(self.client_address))
                        self.client_status = "IDLE" # Khi mới kết nối, client là IDLE
                        self.client_status_updated.emit(str(self.client_address), self.client_status)
                        self.handle_client()
                    except socket.timeout:
                        continue # Quay lại kiểm tra self.running
        except Exception as e:
            self.log_message.emit(f"[Network Error] {e}")
        finally:
            self.log_message.emit("[Network] Server thread đã dừng.")
            self.running = False

    def handle_client(self):
        try:
            with self.client_socket:
                self.client_socket.setblocking(False) # Chế độ không chặn
                buffer = ""
                while self.running:
                    # Gửi lệnh đi (nếu có)
                    self.queue_mutex.lock()
                    if self.command_queue:
                        command = self.command_queue.pop(0)
                        self.client_socket.sendall(command.encode('utf-8'))
                        self.log_message.emit(f"[Network] Đã gửi: {command}")
                    self.queue_mutex.unlock()

                    # Nhận dữ liệu về
                    try:
                        data = self.client_socket.recv(1024).decode('utf-8')
                        if not data:
                            break # Client đã ngắt kết nối
                        
                        buffer += data
                        # Xử lý các gói tin JSON hoàn chỉnh trong buffer
                        while '\n' in buffer:
                            message, buffer = buffer.split('\n', 1)
                            self.process_message(message)

                    except BlockingIOError:
                        # Không có dữ liệu để đọc, hoàn toàn bình thường
                        pass
                    
                    time.sleep(0.01) # Ngủ một chút để tránh chiếm dụng CPU

        except Exception as e:
            self.log_message.emit(f"[Network Error] Lỗi client: {e}")
        finally:
            self.log_message.emit(f"[Network] Client {self.client_address} đã ngắt kết nối.")
            self.client_disconnected.emit(str(self.client_address))
            self.client_socket = None

    def process_message(self, message_str):
        try:
            message_dict = json.loads(message_str)
            print("[Sever] message_dict: ", message_dict)

            # Phát đi toàn bộ dictionary đã giải mã
            # PHÂN LOẠI TIN NHẮN TỪ CLIENT
            msg_type = message_dict.get("type")

            # if msg_type == "STATUS_UPDATE":
            #     new_status = message_dict.get("status", "UNKNOWN")
            #     self.client_status = new_status
            #     self.log_message.emit(f"[Network] Cập nhật trạng thái client: {self.client_status}")
            #     self.client_status_updated.emit(str(self.client_address), self.client_status)
            #     print(f"[Network] Cập nhật trạng thái client: {self.client_status}")

            if msg_type == "STATUS_UPDATE":
                status = message_dict.get("status")
                if status == "READY_FOR_STREAMING":
                    self.signal_ready_for_streaming_from_client.emit()

                elif status == "COMPLETE_CANCEL_LOCALIZATION_TASK_IN_CLIENT":
                    self.signal_complete_cancel_localization_in_client.emit()
                    print("[Sever] gửi tín hiệu complete_cancel_localization_in_client")

            elif msg_type == "COMMAND_REJECTED":
                reason = message_dict.get("reason", "No reason given")
                self.log_message.emit(f"[Network] Lệnh bị client từ chối. Lý do: {reason}")
                print(f"[Network] Lệnh bị client từ chối. Lý do: {reason}")

            elif msg_type == "BASE_POSE_IN_WORLD":
                self.log_message.emit(f"[Network] Nhận được pose aruco từ client")
                new_pose = message_dict.get("T_base_in_world")
                # print("new_pose: ", new_pose)
                self.local_T_cam_in_world_received.emit(new_pose)
                self.base_pose_in_world_received.emit(new_pose)

            
            elif msg_type == "FULL_PICKUP":
                status = message_dict.get("status")
                if status == "complete":
                    self.log_message.emit("[Network] Nhận trạng thái hoàn thành quy trình gắp box từ client")
                    self.client_complete_pick_box_task.emit()

            elif msg_type == "UNLOADING":
                status = message_dict.get("status")
                if status == "complete":
                    self.log_message.emit("[Network] Nhận trạng thái hoàn thành quy trình xếp box từ client")
                    self.client_complete_unloading_box_task.emit()
                    

            else:
                # Đây là các tin nhắn dữ liệu cũ như local_pose
                self.local_pose_received.emit(message_dict)
                
            # self.local_pose_received.emit(message_dict)
        except json.JSONDecodeError:
            self.log_message.emit(f"[Warning] Dữ liệu không hợp lệ: {message_str}")

      
    def send_command(self, command_dict):
        # Thêm một ký tự xuống dòng để phân tách các gói tin
        message = json.dumps(command_dict) + '\n'
        self.queue_mutex.lock()
        self.command_queue.append(message)
        self.queue_mutex.unlock()

    def stop(self):
        self.running = False

if __name__ == '__main__':
    network_sever_thread = NetworkServerThread()
    # In ra trạng thái của client khi có cập nhật
    network_sever_thread.client_status_updated.connect(lambda addr, status: print(f"--- SERVER STATUS --- Client {addr} is now {status}"))
    network_sever_thread.start()

    while True:
        user_command = input("Nhập command_name (ví dụ: START_DRAWER_TASK, q để thoát): ")
        if user_command == 'q':
            break

        # KIỂM TRA TRẠNG THÁI CLIENT TRƯỚC KHI GỬI
        if network_sever_thread.client_status != "IDLE" and user_command !=  "CANCEL_TASK":
            print(f"!!! Lệnh không được gửi. Client đang bận (Trạng thái: {network_sever_thread.client_status})")
            continue

        cmd = {
            "type": "TASK_CONTROL",
            "command_name": user_command
        }
        
        print(f"Đang gửi lệnh: {cmd}")
        network_sever_thread.send_command(cmd) 
    
    network_sever_thread.stop()