# File: global_planner.py

# Trưởng phòng Kế hoạch sẽ import các chuyên viên của mình
from mecanum.path_planning.map_loader import MapLoader
from mecanum.path_planning.a_star import find_path
from typing import List, Tuple, Optional

# class GlobalPlanner:
#     """
#     Lớp đóng gói toàn bộ logic lập kế hoạch đường đi.
#     Nó quản lý việc nạp bản đồ và gọi thuật toán A*.
#     Đây là giao diện duy nhất mà file điều khiển robot (SerialQThread) cần tương tác.
#     """
#     def __init__(self, map_yaml_path: str, inflation_radius: int = 10):
#         """
#         Khởi tạo bộ lập kế hoạch bằng cách nạp bản đồ và tạo costmap.
#         Hành động này chỉ nên được thực hiện một lần khi hệ thống khởi động.
#         """
#         print("Đang khởi tạo Global Planner...")
#         try:
#             # Giao việc cho chuyên viên MapLoader để xử lý bản đồ
#             self.map_loader = MapLoader(map_yaml_path, inflation_radius)
#             print("Nạp bản đồ và tạo costmap thành công.")
#             print(f"Kích thước lưới: {self.map_loader.width}x{self.map_loader.height}")
#         except FileNotFoundError as e:
#             print(f"Lỗi nghiêm trọng khi khởi tạo planner: {e}")
#             self.map_loader = None

#     def plan(self, start_world: Tuple[float, float], end_world: Tuple[float, float]) -> Optional[List[Tuple[float, float]]]:
#         """
#         Lập kế hoạch đường đi từ điểm bắt đầu đến điểm kết thúc.
#         Đây là hàm chính sẽ được gọi mỗi khi có yêu cầu di chuyển mới.

#         Args:
#             start_world (tuple): Tọa độ (x, y) thế giới của điểm bắt đầu (mét).
#             end_world (tuple): Tọa độ (x, y) thế giới của điểm kết thúc (mét).

#         Returns:
#             Một danh sách các tuple (x, y) của đường đi đã làm mượt,
#             hoặc None nếu không tìm thấy đường đi.
#         """
#         if not self.map_loader:
#             print("Lỗi: MapLoader chưa được khởi tạo.")
#             return None

#         print(f"Bắt đầu lập kế hoạch từ {start_world} đến {end_world}...")
        
#         # Giao việc cho chuyên viên A* để tìm đường,
#         # cung cấp cho nó bản đồ đã được xử lý.
#         smoothed_path, raw_path = find_path(
#             self.map_loader, 
#             start_world, 
#             end_world
#         )

#         if smoothed_path:
#             print(f"Tìm thấy đường đi với {len(smoothed_path)} điểm tham chiếu.")
#             return smoothed_path
#         else:
#             print("Không thể tìm thấy đường đi đến mục tiêu.")
#             return None

class GlobalPlanner:
    """
    Lớp đóng gói toàn bộ logic lập kế hoạch đường đi.
    Nó quản lý việc nạp bản đồ và gọi thuật toán A*.
    Đây là giao diện duy nhất mà file điều khiển robot (SerialQThread) cần tương tác.
    """
    def __init__(self, map_yaml_path: str, inflation_radius_m: float = 0.55, robot_radius_m: float = 0.35):
        """
        Khởi tạo bộ lập kế hoạch bằng cách nạp bản đồ và tạo costmap.
        Hành động này chỉ nên được thực hiện một lần khi hệ thống khởi động.
        """
        print("Đang khởi tạo Global Planner...")
        try:
            # Giao việc cho chuyên viên MapLoader để xử lý bản đồ
            self.map_loader = MapLoader(map_yaml_path,
                                        inflation_radius_m, # Bán kính thổi phồng tổng cộng
                                        robot_radius_m      # Bán kính vật lý của robot
    )
            print("Nạp bản đồ và tạo costmap thành công.")
            print(f"Kích thước lưới: {self.map_loader.width}x{self.map_loader.height}")
        except FileNotFoundError as e:
            print(f"Lỗi nghiêm trọng khi khởi tạo planner: {e}")
            self.map_loader = None

    def plan(self, start_world: Tuple[float, float], end_world: Tuple[float, float]) -> Optional[List[Tuple[float, float]]]:
        """
        Lập kế hoạch đường đi từ điểm bắt đầu đến điểm kết thúc.
        Đây là hàm chính sẽ được gọi mỗi khi có yêu cầu di chuyển mới.

        Args:
            start_world (tuple): Tọa độ (x, y) thế giới của điểm bắt đầu (mét).
            end_world (tuple): Tọa độ (x, y) thế giới của điểm kết thúc (mét).

        Returns:
            Một danh sách các tuple (x, y) của đường đi đã làm mượt,
            hoặc None nếu không tìm thấy đường đi.
        """
        if not self.map_loader:
            print("Lỗi: MapLoader chưa được khởi tạo.")
            return None

        print(f"Bắt đầu lập kế hoạch từ {start_world} đến {end_world}...")
        
        # Giao việc cho chuyên viên A* để tìm đường,
        # cung cấp cho nó bản đồ đã được xử lý.
        smoothed_path, raw_path = find_path(
            self.map_loader, 
            start_world, 
            end_world
        )

        if smoothed_path:
            print(f"Tìm thấy đường đi với {len(smoothed_path)} điểm tham chiếu.")
            return smoothed_path
        else:
            print("Không thể tìm thấy đường đi đến mục tiêu.")
            return None