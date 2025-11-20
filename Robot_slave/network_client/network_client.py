# Trong file network_thread.py hoặc network_client.py

import socket
import json
import time
from PyQt5.QtCore import QThread, pyqtSignal, QMutex

class NetworkClientThread(QThread):
    # === TÍN HIỆU (SIGNALS) ===
    log_message = pyqtSignal(str)
    connection_status_changed = pyqtSignal(bool) # True khi kết nối, False khi mất
    command_received = pyqtSignal(dict)           # Gửi lệnh nhận được từ Server ra ngoài

    def __init__(self, server_ip, server_port=65432):
        super().__init__()
        self.server_ip = server_ip
        self.server_port = server_port
        self.running = False
        self.client_socket = None
        self.is_connected = False 
        
        # Hàng đợi để gửi dữ liệu đi (như pose, status...)
        self.data_queue = []
        self.queue_mutex = QMutex()

    def run(self):
        self.running = True
        self.log_message.emit(f"[Client] Bắt đầu luồng, đang kết nối tới {self.server_ip}...")
        # self.command_received.emit({"command_name" : "START_POSE_STREAM"}) #  để test trước khi dùng với sever
        # time.sleep(3)
        # self.command_received.emit({"command_name" : "START_FULL_PICKUP", "id_drawer" : 9}) 
        # print("send_test_command: ",{"command_name" : "START_FULL_PICKUP", "id_drawer" : 9})

        # time.sleep(3)
        # self.command_received.emit({"command_name" : "START_UNLOADING", "id_table" : 5}) 
        # print("send_test_command: ",{"command_name" : "START_UNLOADING", "id_table" :5})
        
        
        while self.running:
            try:
                # 1. Tạo socket và kết nối
                self.client_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                self.client_socket.settimeout(5.0)

                self.client_socket.connect((self.server_ip, self.server_port))
                self.client_socket.setblocking(False) 
                self.is_connected = True
                self.connection_status_changed.emit(True)
                self.log_message.emit("[Client] Kết nối thành công!")

                # 2. Bắt đầu vòng lặp Gửi/Nhận
                self.handle_communication()

            except (socket.error, ConnectionRefusedError, TimeoutError) as e:
                self.log_message.emit(f"[Client Error] Không thể kết nối: {e}. Thử lại sau 5 giây...")
                
            finally:
                if self.client_socket:
                    self.client_socket.close()
                self.is_connected = False 
                self.connection_status_changed.emit(False)
                if self.running:
                    time.sleep(5) # Đợi 5 giây trước khi thử kết nối lại
        # self.exec_()
        
    def handle_communication(self):
        """Xử lý việc Gửi và Nhận dữ liệu với Server."""
        buffer = ""
        try:
            self.client_socket.setblocking(False)

            while self.running:
                # --- NHẬN LỆNH TỪ SERVER ---
                try:
                    data = self.client_socket.recv(1024).decode('utf-8')
                    if not data:
                        self.log_message.emit("[Client] Server đã ngắt kết nối.")
                        break # Thoát vòng lặp để thử kết nối lại
                    
                    buffer += data
                    while '\n' in buffer:
                        message_str, buffer = buffer.split('\n', 1)
                        if message_str:
                            try:
                                command_dict = json.loads(message_str)
                                self.command_received.emit(command_dict)
                            except json.JSONDecodeError:
                                self.log_message.emit(f"[Warning] Dữ liệu từ Server không hợp lệ: {message_str}")
                except BlockingIOError:
                    pass # Không có dữ liệu để đọc, bình thường

                # --- GỬI DỮ LIỆU ĐI (POSE, STATUS...) ---
                self.queue_mutex.lock()
                if self.data_queue:
                    data_to_send = self.data_queue.pop(0)
                    self.client_socket.sendall(data_to_send.encode('utf-8'))
                self.queue_mutex.unlock()

                time.sleep(0.01)

        except (socket.error, ConnectionResetError, BrokenPipeError):
            self.log_message.emit("[Client] Mất kết nối tới Server.")
            self.is_connected = False 
            
    def send_data(self, data_dict):
        """
        Hàm PUBLIC mà các luồng khác (định vị, điều khiển tay gắp) sẽ gọi.
        """
        if not self.is_connected:
            return
        
        message = json.dumps(data_dict) + '\n'
        self.queue_mutex.lock()
        self.data_queue.append(message)
        self.queue_mutex.unlock()
    
    def stop(self):
        self.running = False
        # self.quit()