# File: a_star.py

import heapq

# --- ĐỊNH NGHĨA HẰNG SỐ ĐỂ DỄ ĐỌC VÀ BẢO TRÌ ---
LETHAL_OBSTACLE = 254
MOVE_COST_STRAIGHT = 100
MOVE_COST_DIAGONAL = 141

class Node:
    """Đại diện cho một nút trên lưới tìm kiếm."""
    def __init__(self, position, parent=None):
        self.position = position
        self.parent = parent
        self.g = 0; self.h = 0; self.f = 0
    def __eq__(self, other): return self.position == other.position
    def __lt__(self, other):
        if self.f == other.f: return self.h < other.h
        return self.f < other.f
    def __hash__(self): return hash(self.position)

def find_path(map_loader, start_world, end_world, max_iterations=20000):        
    start_grid = map_loader.world_to_grid(start_world[0], start_world[1])
    end_grid = map_loader.world_to_grid(end_world[0], end_world[1])
    
    # SỬA LỖI 1A: Chỉ kiểm tra với LETHAL_OBSTACLE
    if map_loader.costmap[start_grid[1], start_grid[0]] >= LETHAL_OBSTACLE:
        print("Lỗi: Điểm bắt đầu nằm trong vật cản chết người!")
        return None, None
    if map_loader.costmap[end_grid[1], end_grid[0]] >= LETHAL_OBSTACLE:
        print("Lỗi: Điểm kết thúc nằm trong vật cản chết người!")
        return None, None

    start_node = Node(start_grid, None)
    end_node = Node(end_grid, None)
    open_list = []
    closed_set = set()
    best_g = {start_node.position: 0}
    heapq.heappush(open_list, start_node)
    iterations = 0

    while open_list and iterations < max_iterations:
        iterations += 1
        current_node = heapq.heappop(open_list)
        
        if current_node.g > best_g.get(current_node.position, float('inf')):
            continue # Bỏ qua nút đã có đường đi tốt hơn được tìm thấy
            
        closed_set.add(current_node.position)

        if current_node == end_node:
            print(f"Tìm thấy đường đi sau {iterations} iterations")
            raw_path_world = []
            current = current_node
            while current is not None:
                raw_path_world.append(map_loader.grid_to_world(current.position[0], current.position[1]))
                current = current.parent
            raw_path_world.reverse()
            smoothed_path = smooth_path_optimized(map_loader, raw_path_world)
            return smoothed_path, raw_path_world

        # Duyệt qua 8 hướng di chuyển
        for move_dx, move_dy in [(0, -1), (0, 1), (-1, 0), (1, 0), (-1, -1), (-1, 1), (1, -1), (1, 1)]:
            node_position = (current_node.position[0] + move_dx, current_node.position[1] + move_dy)
            
            if not (0 <= node_position[0] < map_loader.width and 0 <= node_position[1] < map_loader.height):
                continue
            if node_position in closed_set:
                continue

            # SỬA LỖI 1B: Chỉ coi LETHAL_OBSTACLE là vật cản không thể đi qua
            cell_cost = map_loader.costmap[node_position[1], node_position[0]]
            if cell_cost >= LETHAL_OBSTACLE:
                continue

            # SỬA LỖI 1C: Ngăn chặn cắt góc với LETHAL_OBSTACLE
            is_diagonal = (move_dx != 0 and move_dy != 0)
            if is_diagonal:
                adj1_pos = (current_node.position[0] + move_dx, current_node.position[1])
                adj2_pos = (current_node.position[0], current_node.position[1] + move_dy)
                if map_loader.costmap[adj1_pos[1], adj1_pos[0]] >= LETHAL_OBSTACLE or \
                   map_loader.costmap[adj2_pos[1], adj2_pos[0]] >= LETHAL_OBSTACLE:
                    continue

            # SỬA LỖI 2: KÍCH HOẠT HÌNH PHẠT CHI PHÍ
            move_cost = MOVE_COST_DIAGONAL if is_diagonal else MOVE_COST_STRAIGHT
            cost_penalty_weight = 0.5 # Trọng số này có thể cần tinh chỉnh
            new_g = current_node.g + move_cost + int(cell_cost * cost_penalty_weight)

            if new_g >= best_g.get(node_position, float('inf')):
                continue
                
            best_g[node_position] = new_g
            neighbor = Node(node_position, current_node)
            neighbor.g = new_g

            # Tính toán Heuristic (h) và f
            h_dx = abs(neighbor.position[0] - end_node.position[0])
            h_dy = abs(neighbor.position[1] - end_node.position[1])
            neighbor.h = MOVE_COST_STRAIGHT * (h_dx + h_dy) + (MOVE_COST_DIAGONAL - 2 * MOVE_COST_STRAIGHT) * min(h_dx, h_dy)
            
            cross = abs((neighbor.position[0] - start_grid[0]) * (end_grid[1] - start_grid[1]) - 
                        (neighbor.position[1] - start_grid[1]) * (end_grid[0] - start_grid[0]))
            neighbor.h += cross * 0.001 # Tie-breaker

            neighbor.f = neighbor.g + neighbor.h
            heapq.heappush(open_list, neighbor)

    print(f"Không tìm thấy đường đi sau {iterations} iterations")
    return None, None

def smooth_path_optimized(map_loader, path):
    if len(path) <= 2: return path
    smoothed = [path[0]]
    current_index = 0
    while current_index < len(path) - 1:
        farthest_index = -1
        for i in range(len(path) - 1, current_index, -1):
            if has_line_of_sight(map_loader, path[current_index], path[i]):
                farthest_index = i
                break
        if farthest_index != -1:
            smoothed.append(path[farthest_index])
            current_index = farthest_index
        else: # Không thể đi thẳng đến bất kỳ điểm nào, chỉ đi bước tiếp theo
            smoothed.append(path[current_index + 1])
            current_index += 1
    return smoothed

def has_line_of_sight(map_loader, point1, point2):
    x1, y1 = map_loader.world_to_grid(point1[0], point1[1])
    x2, y2 = map_loader.world_to_grid(point2[0], point2[1])
    dx, dy = abs(x2 - x1), -abs(y2 - y1)
    sx = 1 if x1 < x2 else -1
    sy = 1 if y1 < y2 else -1
    err = dx + dy
    while True:
        # SỬA LỖI 1D: Chỉ kiểm tra với LETHAL_OBSTACLE
        if map_loader.costmap[y1, x1] > 0:
            return False
        if x1 == x2 and y1 == y2:
            break
        e2 = 2 * err
        if e2 >= dy:
            err += dy
            x1 += sx
        if e2 <= dx:
            err += dx
            y1 += sy
    return True