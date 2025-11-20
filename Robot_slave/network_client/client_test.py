import socket
import json
import time

from network_client.network_client import NetworkClientThread

client = NetworkClientThread(server_ip= '127.0.0.1')
client.start()
fake_pose = {
            "type": "LOCAL_POSE_UPDATE",
            "anchor_id": 15,
            "relative_pose": {"x": 50.3, "y": -20.1, "theta": 15.0}
        }
for i in range(5):
    client.send_data(fake_pose)
    time.sleep(3)

client.stop()

# SERVER_IP = '127.0.0.1' # Bắt đầu test với localhost
# SERVER_PORT = 65432

# with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
#     print("Đang kết nối tới server...")
#     s.connect((SERVER_IP, SERVER_PORT))
#     print("Đã kết nối!")
    
#     while True:
#         # Giả lập gửi dữ liệu LOCAL_POSE_UPDATE mỗi giây
#         fake_pose = {
#             "type": "LOCAL_POSE_UPDATE",
#             "anchor_id": 15,
#             "relative_pose": {"x": 50.3, "y": -20.1, "theta": 15.0}
#         }
#         message = json.dumps(fake_pose) + '\n'
#         s.sendall(message.encode('utf-8'))
#         print(f"Đã gửi: {fake_pose}")
#         time.sleep(3)