# import yaml  # Import thư viện sau khi đã cài đặt

# # Đường dẫn đến file YAML của bạn
# file_path = 'my_warehouse.yaml'

# # Mở và đọc file YAML
# try:
#     with open(file_path, 'r') as file:
#         # Dùng yaml.safe_load() để chuyển đổi nội dung file thành một dictionary
#         map_config = yaml.safe_load(file)

#         # Bây giờ bạn có thể truy cập các giá trị một cách dễ dàng
#         image_name = map_config['image']
#         resolution = map_config['resolution']
#         origin_x = map_config['origin'][0]
#         origin_y = map_config['origin'][1]
#         origin_yaw = map_config['origin'][2]

#         print(f"Tên file ảnh: {image_name}")
#         print(f"Độ phân giải: {resolution} mét/pixel")
#         print(f"Tọa độ gốc X: {origin_x},{origin_y},{origin_yaw}")

# except FileNotFoundError:
#     print(f"Lỗi: Không tìm thấy file tại '{file_path}'")
# except yaml.YAMLError as e:
#     print(f"Lỗi khi đọc file YAML: {e}")

import serial
import time


ser = serial.Serial('COM11', 115200, timeout=0.1)
time.sleep(2)
user = input("sdafadfa")
ser.close()

# ser = serial.Serial('COM12', 9600, timeout=0.1)  # Thay COM3 bằng cổng thực tế của bạn
# time.sleep(2)
# user = input("Nhập 'q' để thoát")
# ser.close()