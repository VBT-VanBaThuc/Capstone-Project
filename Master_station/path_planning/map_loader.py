# # File: map_loader.py

# import yaml
# from PIL import Image
# import numpy as np
# from collections import deque # Sử dụng deque cho hàng đợi BFS hiệu quả

# class MapLoader:
#     def __init__(self, yaml_path, inflation_radius=10):
#         """
#         Khởi tạo và nạp bản đồ từ file YAML và PGM.
#         """
#         self.config = self._load_map_config(yaml_path)
#         if not self.config:
#             raise FileNotFoundError("Không thể nạp file cấu hình bản đồ.")

#         # Lấy đường dẫn thư mục từ yaml_path để tìm file PGM
#         import os
#         map_dir = os.path.dirname(yaml_path)
#         pgm_path = os.path.join(map_dir, self.config['image'])
        
#          # 1. Nạp bản đồ nhị phân gốc
#         self.binary_grid_map = self._load_pgm_as_binary_grid(pgm_path)
        
#         # 2. Tạo costmap từ bản đồ nhị phân
#         self.costmap = self._create_costmap(self.binary_grid_map, inflation_radius)

#         # self.grid_map = self._load_pgm_as_grid(pgm_path)
#         self.resolution = self.config['resolution']
#         self.origin = self.config['origin']
#         self.height, self.width = self.costmap.shape

#     def _load_map_config(self, yaml_path):
#         """Đọc file YAML và trả về một dictionary cấu hình."""
#         try:
#             with open(yaml_path, 'r') as file:
#                 return yaml.safe_load(file)
#         except (FileNotFoundError, yaml.YAMLError) as e:
#             print(f"Lỗi khi đọc file YAML: {e}")
#             return None

#     def _load_pgm_as_binary_grid(self, pgm_path):
#         """
#         Đọc file PGM và chuyển thành một ma trận nhị phân (grid).
#         0: Có vật cản (Occupied)
#         1: Trống (Free)
#         """
#         try:
#             # Dùng Pillow để mở ảnh
#             img = Image.open(pgm_path).convert('L') # Chuyển sang thang độ xám
            
#             # Chuyển ảnh thành mảng NumPy
#             map_array = np.array(img)
            
#             # Nhị phân hóa bản đồ
#             # Giả sử: giá trị pixel < 250 được coi là vật cản
#             # Bạn có thể điều chỉnh ngưỡng này cho phù hợp
#             grid_map = np.where(map_array < 250, 0, 1)
            
#             # ROS maps thường có gốc ở dưới trái, NumPy array có gốc ở trên trái
#             # Lật ngược mảng theo chiều dọc để khớp
#             return np.flipud(grid_map).copy() 

#         except FileNotFoundError as e:
#             raise FileNotFoundError(f"Lỗi: Không tìm thấy file ảnh PGM tại '{pgm_path}'")
    
#     def _create_costmap(self, binary_grid, radius):
#         """
#         Tạo bản đồ chi phí từ bản đồ nhị phân bằng cách thổi phồng vật cản.
#         Sử dụng thuật toán Breadth-First Search (BFS).
#         """
#         if radius <= 0:
#             return binary_grid # Nếu không có bán kính, trả về bản đồ gốc

#         print(f"Đang tạo costmap với bán kính thổi phồng là {radius} pixels...")
#         height, width = binary_grid.shape
        
#         # Chi phí: 0=trống, 254=vật cản chết người, 1-253=vùng đệm
#         LETHAL_OBSTACLE = 254
        
#         costmap = np.zeros_like(binary_grid, dtype=np.uint8)
#         costmap[binary_grid == 0] = LETHAL_OBSTACLE

#         # Hàng đợi cho BFS: ((row, col), khoảng cách từ vật cản gốc)
#         queue = deque()
#         # Set để kiểm tra các ô đã được thêm vào hàng đợi
#         enqueued = set()

#         # Bước 1: Thêm tất cả các ô vật cản gốc vào hàng đợi
#         for r in range(height):
#             for c in range(width):
#                 if binary_grid[r, c] == 0:
#                     queue.append(((r, c), 0))
#                     enqueued.add((r, c))
        
#         # Bước 2: Bắt đầu lan truyền chi phí
#         while queue:
#             (r, c), dist = queue.popleft()

#             if dist >= radius:
#                 continue

#             # Lan truyền ra 8 hàng xóm
#             for dr in [-1, 0, 1]:
#                 for dc in [-1, 0, 1]:
#                     if dr == 0 and dc == 0:
#                         continue
                    
#                     nr, nc = r + dr, c + dc

#                     if 0 <= nr < height and 0 <= nc < width and (nr, nc) not in enqueued:
#                         # Công thức tính chi phí giảm dần theo hàm tuyến tính
#                         # Chi phí tối đa trong vùng đệm là 253
#                         cost = 253 - int(253.0 * (dist + 1) / radius)
#                         costmap[nr, nc] = cost
                        
#                         queue.append(((nr, nc), dist + 1))
#                         enqueued.add((nr, nc))
        
#         print("Tạo costmap thành công!")
#         return costmap
    
#     def world_to_grid(self, world_x, world_y):
#         """Chuyển đổi tọa độ thế giới (mét) sang tọa độ lưới (pixel)."""
#         grid_x = int((world_x - self.origin[0]) / self.resolution)
#         grid_y = int((world_y - self.origin[1]) / self.resolution)
#         return grid_x, grid_y

#     def grid_to_world(self, grid_x, grid_y):
#         """Chuyển đổi tọa độ lưới (pixel) sang tọa độ thế giới (mét)."""
#         world_x = (grid_x * self.resolution) + self.origin[0]
#         world_y = (grid_y * self.resolution) + self.origin[1]
#         return world_x, world_y
        
#     def is_obstacle(self, grid_x, grid_y):
#         """Kiểm tra một ô trên lưới có phải là vật cản không."""
#         if 0 <= grid_x < self.width and 0 <= grid_y < self.height:
#             return self.costmap[grid_y, grid_x] == 254
#         return True # Coi các ô ngoài bản đồ là vật cản

# File: map_loader.py

import yaml
from PIL import Image
import numpy as np
from collections import deque # Sử dụng deque cho hàng đợi BFS hiệu quả

class MapLoader:
    def __init__(self, yaml_path, inflation_radius_m=0.3, robot_radius_m=0.15):
        """
        Khởi tạo và nạp bản đồ từ file YAML và PGM.
        """
        self.config = self._load_map_config(yaml_path)
        if not self.config:
            raise FileNotFoundError("Không thể nạp file cấu hình bản đồ.")

        self.resolution = self.config['resolution']
        self.origin = self.config['origin']

        # Chuyển đổi các giá trị từ mét sang pixel
        # Dùng max(1, ...) để đảm bảo bán kính ít nhất là 1 pixel
        self.robot_radius_px = max(1, int(robot_radius_m / self.resolution))
        self.inflation_radius_px = max(self.robot_radius_px, int(inflation_radius_m / self.resolution))

        print(f"Độ phân giải bản đồ: {self.resolution} m/pixel")
        print(f"Bán kính robot: {robot_radius_m}m -> {self.robot_radius_px} pixels")
        print(f"Bán kính thổi phồng tổng cộng: {inflation_radius_m}m -> {self.inflation_radius_px} pixels")
        
        import os
        map_dir = os.path.dirname(yaml_path)
        pgm_path = os.path.join(map_dir, self.config['image'])
        
        self.binary_grid_map = self._load_pgm_as_binary_grid(pgm_path)
        
        # Gọi hàm tạo costmap với các giá trị pixel đã tính toán
        self.costmap = self._create_costmap_layered(
            self.binary_grid_map, 
            self.inflation_radius_px, 
            self.robot_radius_px
        )

        self.height, self.width = self.costmap.shape

    def _load_map_config(self, yaml_path):
        """Đọc file YAML và trả về một dictionary cấu hình."""
        try:
            with open(yaml_path, 'r') as file:
                return yaml.safe_load(file)
        except (FileNotFoundError, yaml.YAMLError) as e:
            print(f"Lỗi khi đọc file YAML: {e}")
            return None

    def _load_pgm_as_binary_grid(self, pgm_path):
        """
        Đọc file PGM và chuyển thành một ma trận nhị phân (grid).
        0: Có vật cản (Occupied)
        1: Trống (Free)
        """
        try:
            # Dùng Pillow để mở ảnh
            img = Image.open(pgm_path).convert('L') # Chuyển sang thang độ xám
            
            # Chuyển ảnh thành mảng NumPy
            map_array = np.array(img)
            
            # Nhị phân hóa bản đồ
            # Giả sử: giá trị pixel < 250 được coi là vật cản
            # Bạn có thể điều chỉnh ngưỡng này cho phù hợp
            occupied_thresh = self.config.get('occupied_thresh', 0.65) * 255
            grid_map = np.where(map_array < occupied_thresh, 0, 1)
            
            # ROS maps thường có gốc ở dưới trái, NumPy array có gốc ở trên trái
            # Lật ngược mảng theo chiều dọc để khớp
            return np.flipud(grid_map).copy() 

        except FileNotFoundError as e:
            raise FileNotFoundError(f"Lỗi: Không tìm thấy file ảnh PGM tại '{pgm_path}'")
    
    def _create_costmap_layered(self, binary_grid, inflation_radius_px, robot_radius_px):
        """
        Tạo bản đồ chi phí với 2 lớp: vùng cấm (dựa trên robot_radius) và
        vùng chi phí giảm dần (vùng đệm an toàn).
        """
        if inflation_radius_px <= 0:
            return binary_grid

        print(f"Đang tạo costmap phân lớp...")
        height, width = binary_grid.shape
        
        LETHAL_OBSTACLE = 254
        
        costmap = np.zeros_like(binary_grid, dtype=np.uint8)
        
        # Đánh dấu các vật cản gốc là chết người
        costmap[binary_grid == 0] = LETHAL_OBSTACLE

        queue = deque()
        enqueued = set()

        # Bước 1: Thêm tất cả các ô vật cản gốc vào hàng đợi
        for r in range(height):
            for c in range(width):
                if binary_grid[r, c] == 0:
                    queue.append(((r, c), 0))
                    enqueued.add((r, c))
        
        # Bước 2: Bắt đầu lan truyền chi phí
        while queue:
            (r, c), dist = queue.popleft()

            # Nếu khoảng cách đã vượt quá bán kính thổi phồng tổng, dừng lan truyền
            if dist >= inflation_radius_px:
                continue

            # Lan truyền ra 8 hàng xóm
            for dr in [-1, 0, 1]:
                for dc in [-1, 0, 1]:
                    if dr == 0 and dc == 0:
                        continue
                    
                    nr, nc = r + dr, c + dc

                    if 0 <= nr < height and 0 <= nc < width and (nr, nc) not in enqueued:
                        new_dist = dist + 1
                        
                        # --- LOGIC PHÂN LỚP CHI PHÍ ---
                        # Lớp 1: Vùng cấm tuyệt đối
                        if new_dist <= robot_radius_px:
                            costmap[nr, nc] = LETHAL_OBSTACLE
                        
                        # Lớp 2: Vùng chi phí giảm dần
                        else:
                            # Khoảng cách tương đối trong vùng đệm an toàn
                            # Bắt đầu từ 0 tại rìa của vùng cấm
                            margin_dist = new_dist - robot_radius_px
                            safety_margin_width = inflation_radius_px - robot_radius_px
                            
                            if safety_margin_width > 0:
                                # Công thức tính chi phí giảm dần được điều chỉnh
                                # Chi phí tối đa là 253
                                cost = 253 * (1.0 - margin_dist / safety_margin_width)
                                costmap[nr, nc] = max(0, int(cost)) # Đảm bảo chi phí không âm
                        
                        queue.append(((nr, nc), new_dist))
                        enqueued.add((nr, nc))
        
        print("Tạo costmap phân lớp thành công!")
        return costmap
    
    def world_to_grid(self, world_x, world_y):
        """Chuyển đổi tọa độ thế giới (mét) sang tọa độ lưới (pixel)."""
        grid_x = int((world_x - self.origin[0]) / self.resolution)
        grid_y = int((world_y - self.origin[1]) / self.resolution)
        return grid_x, grid_y

    def grid_to_world(self, grid_x, grid_y):
        """Chuyển đổi tọa độ lưới (pixel) sang tọa độ thế giới (mét)."""
        world_x = (grid_x * self.resolution) + self.origin[0]
        world_y = (grid_y * self.resolution) + self.origin[1]
        return world_x, world_y
        
    def is_obstacle(self, grid_x, grid_y):
        """Kiểm tra một ô trên lưới có phải là vật cản không."""
        if 0 <= grid_x < self.width and 0 <= grid_y < self.height:
            return self.costmap[grid_y, grid_x] == 254
        return True # Coi các ô ngoài bản đồ là vật cản