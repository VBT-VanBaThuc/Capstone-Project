import cv2
import open3d as o3d
import numpy as np
import os
import glob
from tqdm import tqdm
import time
import matplotlib.pyplot as plt
from cv2.ximgproc import guidedFilter
import queue
from yolo.yolo_detector import YOLOv5Detector
from itertools import combinations
from shapely.geometry import Polygon

import matplotlib.pyplot as plt
import copy
from scipy.signal import find_peaks
from sklearn.cluster import DBSCAN



from Camera_thread.Camera.camera_manager import CameraManager

coeffs_plane_model = None
matrix_new = None

class Detect_pose_box:
    def __init__(self):
        self.disparity = None
        self.disparity_filter = None
        self.coeffs_plane_model = None
        self.matrix_new = None


        self.window_size = 7
        self.min_disp = 0
        self.num_disp = 16*6
        self.stereo = cv2.StereoSGBM_create(minDisparity = self.min_disp,
                                        numDisparities = self.num_disp,
                                        blockSize = self.window_size,
                                        uniquenessRatio = 0,
                                        speckleWindowSize = 100,
                                        speckleRange = 32,
                                        disp12MaxDiff = 100,
                                        P1 = 8*self.window_size**2,
                                        P2 = 40*self.window_size**2)



        # WLS FILTER
        self.stereoR=cv2.ximgproc.createRightMatcher(self.stereo) # Create another stereo for right this time

         
        lmbda = 80000
        sigma = 0.5
        
        self.wls_filter = cv2.ximgproc.createDisparityWLSFilter(matcher_left=self.stereo)
        self.wls_filter.setLambda(lmbda)
        self.wls_filter.setSigmaColor(sigma)

        self.kernel= np.ones((5,5),np.uint8)

        #YOLO
        # detector = YOLOv5Detector(weights_path="./yolo/weights/best3.pt",
        #                       conf_thres= 0.3)
        
        custom_weights_path = './yolo/weights/best5.pt' 

    
        yolo_repo_folder = './yolo/yolov5' 
        self.detector = YOLOv5Detector(model_path=custom_weights_path, yolov5_repo_path=yolo_repo_folder, conf_thres=0.5)

    def cal_disparity(self, img_L, img_R):
        self.new_size = (360, 640)
        self.origional_size = (768, 432)


        img_L_color = img_L.copy()
        # img_L_color = cv2.cvtColor(img_L_color, cv2.COLOR_RGB2BGR)
        # cv2.imshow("adfasdfasdf", img_L)
        # cv2.imshow("Right ", img_R)
        img_L = cv2.resize(img_L, self.new_size, interpolation=cv2.INTER_AREA)
        img_R = cv2.resize(img_R, self.new_size, interpolation=cv2.INTER_AREA)
        self.img_L_color = cv2.resize(img_L_color, self.origional_size, interpolation= cv2.INTER_AREA)
        img_Left = img_L.copy()
        
        img_L = cv2.cvtColor(img_L, cv2.COLOR_BGR2GRAY)
        img_R = cv2.cvtColor(img_R, cv2.COLOR_BGR2GRAY)

        # cv2.imshow("imagL", img_L)
        # cv2.imshow("imagR", img_R)


        self.disparity = self.stereo.compute(img_L,img_R)

        # Compute the 2 images for the Depth_image
        self.disp= self.stereo.compute(img_L,img_R)#.astype(np.float32)/ 16
        dispL= self.disp
        dispR= self.stereoR.compute(img_R,img_L)
        dispL= np.int16(dispL)
        dispR= np.int16(dispR)

        dispL= cv2.morphologyEx(dispL,cv2.MORPH_CLOSE, self.kernel)
        dispR= cv2.morphologyEx(dispR,cv2.MORPH_CLOSE, self.kernel)
    
        # Using the WLS filter
        self.filteredImg= self.wls_filter.filter(dispL,img_L,None,dispR)
            
        self.filteredImg[self.filteredImg <0] = 0
        self.disparity_filter = self.filteredImg.copy()
        self.disparity_filter = cv2.resize(self.disparity_filter, (768, 432), interpolation= cv2.INTER_LINEAR)

        # print("filteredImg", filteredImg)
        self.filteredImg = cv2.normalize(src=self.filteredImg, dst=self.filteredImg, beta=0, alpha=255, norm_type=cv2.NORM_MINMAX)
        self.filteredImg = np.uint8(self.filteredImg)

        # Converting to float32 
        self.disparity = self.disparity.astype(np.float32)
            
        # Scaling down the disparity values and normalizing them 
        self.disparity = (self.disparity/16.0 - self.min_disp)/self.num_disp

        # Filtering the Results with a closing filter
        self.disparity= cv2.morphologyEx(self.disparity,cv2.MORPH_CLOSE, self.kernel)
        self.disparity = cv2.resize(self.disparity, (768, 432), interpolation= cv2.INTER_LINEAR)


    def cal_pose_box(self, image_L, image_R):
        self.cal_disparity(image_L, image_R)
        results = self.detector.detect(self.img_L_color)
        print("results: ", results)

        detections = self.detector.get_bounding_boxes(results)
        result_img = self.detector.get_rendered_image(results)
        # cv2.imshow("Frame_Left_color", result_img)

        self.filteredImg = cv2.resize(self.filteredImg, (768, 432), interpolation= cv2.INTER_LINEAR)
        self.disp = cv2.resize(self.disp, (768, 432), interpolation= cv2.INTER_LINEAR)


        # cv2.imshow("WLS_filter",filteredImg)

        height_disp, width_disp = self.filteredImg.shape[:2]
        print(f"height_disp = {height_disp}, width_disp = {width_disp} ")
        print("detections: ", detections)

        if len(detections) > 0:
            disparity_normalize = self.disparity_filter.astype(np.float32) / 16.0 / self.num_disp
            flag_box = True
            


            # Lấy thông tin của box đầu tiên từ DataFrame
            first_box = detections.iloc[0]
            # Lấy tọa độ xmin, ymin, xmax, ymax và chuyển thành list số nguyên
            bbox = [int(first_box['xmin']), int(first_box['ymin']), int(first_box['xmax']), int(first_box['ymax'])]
            

            points, image_coords, center_xyz = self.disparity_to_pointcloud(disparity_normalize, bbox)
            # self.filter_points_in_inscribed_circle(points, )
            # self.show_pointcloud(points)
            filtered_points = self.filter_points_by_dominant_z(points, visualize=False)

            # self.show_pointcloud(filtered_points)


            points_xyz = points
            if points_xyz is not None:
                inliers, outliers, self.coeffs_plane_model = self.fit_plane_ransac_clean(filtered_points)
                # self.coeffs_plane_model = coeffs
                center_xyz, angle_box, real_world_length, real_world_width = self.project_and_find_boundary(inliers, self.img_L_color)
                print("phương trình mặt phẳng: ", self.coeffs_plane_model)
                # self.visualize_plane_and_points(inliers, outliers, self.coeffs_plane_model)
            else:
                print("Không đủ điểm.")

            points,_ ,_ = self.disparity_to_pointcloud(disparity_normalize)

            # self.show_pointcloud(points)
        else:
            center_xyz = np.array([0., 0., 0.])
            angle_box = 0
            real_world_length = 0
            real_world_width = 0
            flag_box = False
            print("Không có box")

        return center_xyz, angle_box, real_world_length, real_world_width, flag_box
    
    
    
    def display_pose_box_2d(self, imag, canvas, pts_rect_detect):
        # x1, y1, x2, y2 = detections

        # imag = imag[y1:y2, x1:x2]

        height, width = canvas.shape[:2]
        print("Result_estimate_box_face_contour.shape[:2]:  ", canvas.shape[:2])
        height -= 100
        width  -= 100
        imag = cv2.resize(imag, (width, height), interpolation= cv2.INTER_LINEAR)
        
        cv2.polylines(imag, [np.array(pts_rect_detect).reshape(-1, 1, 2)], True, (0, 0, 255), 2)


        cv2.imshow("Result_estimate_box_face_contour", imag)

    def visualize_z_histogram(self, points, num_bins=50, dominant_bin_index_to_show=None):
        """
        Tạo biểu đồ histogram cho Z, chuyển thành ảnh và hiển thị bằng OpenCV.
        PHIÊN BẢN SỬA LỖI: Hàm này chỉ vẽ, không tự quyết định đỉnh.
        """
        if points.shape[0] < 50:
            print("Không đủ điểm để vẽ biểu đồ.")
            return

        Zs = points[:, 2]
        hist, bin_edges = np.histogram(Zs, bins=num_bins)

        # Nếu không có index nào được cung cấp, quay về argmax để gỡ lỗi
        if dominant_bin_index_to_show is None:
            dominant_bin_index_to_show = np.argmax(hist)

        z_dominant_center = (bin_edges[dominant_bin_index_to_show] + bin_edges[dominant_bin_index_to_show + 1]) / 2
        z_tolerance = 1.5
        min_z_bound = z_dominant_center - z_tolerance
        max_z_bound = z_dominant_center + z_tolerance

        fig = plt.figure(figsize=(12, 6))
        bin_centers = (bin_edges[:-1] + bin_edges[1:]) / 2
        plt.bar(bin_centers, hist, width=(bin_edges[1]-bin_edges[0]), color='skyblue', edgecolor='black', label='Số lượng điểm mỗi khoảng Z')
        
        # Vẽ đường thẳng tại vị trí ĐÃ ĐƯỢC QUYẾT ĐỊNH từ bên ngoài
        plt.axvline(z_dominant_center, color='red', linestyle='--', linewidth=2, label=f'Z Dominant ĐÃ CHỌN = {z_dominant_center:.2f} cm')
        
        plt.axvspan(min_z_bound, max_z_bound, color='green', alpha=0.3, label=f'Vùng Chấp Nhận (Tolerance = {z_tolerance} cm)')
        plt.title('Phân Bố Độ Sâu (Z) của các Điểm (ĐÃ SỬA)', fontsize=16)
        plt.xlabel('Giá Trị Z (cm)', fontsize=12)
        plt.ylabel('Số Lượng Điểm', fontsize=12)
        plt.legend()
        plt.grid(True, linestyle=':')
        
        fig.canvas.draw()
        img_buf = fig.canvas.buffer_rgba()
        (width, height) = fig.canvas.get_width_height()
        img_rgba = np.frombuffer(img_buf, dtype=np.uint8).reshape((height, width, 4))
        img_bgr = cv2.cvtColor(img_rgba, cv2.COLOR_RGBA2BGR)
        plt.close(fig)

        print("\nĐang hiển thị biểu đồ Histogram (Logic đã sửa)...")
        print(">>> NHẤN PHÍM BẤT KỲ TRÊN CỬA SỔ BIỂU ĐỒ ĐỂ TIẾP TỤC <<<")
        cv2.imshow("Z-Depth Histogram (Corrected Logic)", img_bgr)
        cv2.waitKey(0)
        cv2.destroyWindow("Z-Depth Histogram (Corrected Logic)")

    def filter_points_by_dominant_z(self, points, z_tolerance=1.5, num_bins=50, visualize=False):
        """
        Lọc đám mây điểm bằng cách tìm đỉnh Z dominant gần nhất.
        PHIÊN BẢN CUỐI CÙNG: Xử lý các đỉnh ở rìa và tăng cường độ tin cậy.
        """
        if points.shape[0] < 50:
            return points

        Zs = points[:, 2]
        hist, bin_edges = np.histogram(Zs, bins=num_bins)
        
        # === PHẦN LOGIC CẢI TIẾN HOÀN CHỈNH ===
        
        # 1. Tìm các đỉnh "bên trong" bằng find_peaks.
        #    Ngưỡng height có thể cần điều chỉnh linh hoạt hơn.
        min_peak_height = np.max(hist) * 0.1 
        internal_peak_indices, _ = find_peaks(hist, height=min_peak_height, distance=5)

        # 2. Tạo một danh sách các ứng cử viên.
        candidate_indices = list(internal_peak_indices)

        # 3. Kiểm tra đặc biệt cho bin đầu tiên (đỉnh ở rìa trái).
        #    Nó là một ứng cử viên nếu nó đủ cao VÀ cao hơn hàng xóm bên phải.
        if hist[0] > min_peak_height and hist[0] > hist[1]:
            # Thêm chỉ số 0 vào danh sách ứng cử viên
            candidate_indices.append(0)
            print("Phát hiện một đỉnh tiềm năng ở rìa trái (bin 0).")

        # 4. Ra quyết định dựa trên danh sách ứng cử viên cuối cùng.
        dominant_bin_index = -1
        if not candidate_indices: # Nếu danh sách rỗng
            print("Cảnh báo: Không tìm thấy đỉnh Z nào. Sử dụng bin cao nhất tuyệt đối.")
            dominant_bin_index = np.argmax(hist)
        else:
            # Chọn ứng cử viên có chỉ số nhỏ nhất (gần camera nhất)
            dominant_bin_index = np.min(candidate_indices)
            print(f"Tổng số ứng cử viên: {len(candidate_indices)}. Đã chọn đỉnh gần nhất (chỉ số: {dominant_bin_index}).")

        # === KẾT THÚC CẢI TIẾN ===

        if visualize:
            self.visualize_z_histogram(points, num_bins, dominant_bin_index_to_show=dominant_bin_index)
        
        z_dominant_center = (bin_edges[dominant_bin_index] + bin_edges[dominant_bin_index + 1]) / 2
        min_z = z_dominant_center - z_tolerance
        max_z = z_dominant_center + z_tolerance
        z_mask = (Zs >= min_z) & (Zs <= max_z)
        filtered_points = points[z_mask]
        
        print(f"Lọc Z: Giữ lại {len(filtered_points)} / {len(points)} điểm quanh Z={z_dominant_center:.2f} cm.")
        
        return filtered_points

    def disparity_to_pointcloud(self, disparity_map, detections=[0,0,767,431]):
        x1, y1, x2, y2 = detections
        
        a = -104.83298497
        b = 275.28870931
        c = -264.48574045
        d0 = 111.53062417 - 1
    
        disparity_map_roi = disparity_map.copy()
        disparity_map_roi = disparity_map_roi[y1:y2, x1:x2]
        valid = disparity_map_roi > 0
        depth_map = np.zeros_like(disparity_map_roi, dtype=np.float32)
        depth_map[valid] = (a * disparity_map_roi[valid]**3 +
                            b * disparity_map_roi[valid]**2 +
                            c * disparity_map_roi[valid] +
                            d0)
        
        # depth_map = cv2.medianBlur(depth_map, 5)  # kernel size 5x5
        depth_map = cv2.bilateralFilter(depth_map.astype(np.float32), 9, 20, 20)



        K = np.array([[903.34153406,   0.,         671.48747201],
                                [  0.,         904.47403069, 361.2652312 ],
                                [  0.,           0.,           1.        ]])
        # Kích thước ảnh gốc và mới
        w_old, h_old = 1280, 720
        w_new, h_new = 768, 432
        # w_new, h_new = 640, 360


        # Tính tỉ lệ thu nhỏ
        sx = w_new / w_old  # 768 / 1280
        sy = h_new / h_old  # 432 / 720

        # Cập nhật ma trận nội tại
        K_new = K.copy()
        K_new[0, 0] *= sx  # f_x mới
        K_new[1, 1] *= sy  # f_y mới
        K_new[0, 2] *= sx  # c_x mới
        K_new[1, 2] *= sy  # c_y mới

        fx, fy = K_new[0, 0], K_new[1, 1]
        cx, cy = K_new[0, 2], K_new[1, 2]
        h, w = depth_map.shape
        self.matrix_new = K_new

        # # Tạo lưới toạ độ ảnh
        # u, v = np.meshgrid(np.arange(w), np.arange(h))

        # u, v trong hệ tọa độ gốc
        u, v = np.meshgrid(np.arange(x1, x2), np.arange(y1, y2))

        # Chuyển sang toạ độ 3D
        Z = depth_map
        X = (u - cx) * Z / fx
        Y = (v - cy) * Z / fy

        # Gộp lại thành Nx3
        points = np.stack((X, Y, Z), axis=2).reshape(-1, 3)

        image_coords = np.stack((u, v), axis=2).reshape(-1, 2)

        # Lọc bỏ điểm không hợp lệ (Z <= 0)&(Z <= 40)
        valid = ((Z > 16)&(Z <= 40)).reshape(-1)


        #-------- Tính depth của center bbox-----------------------------------------------------------------
        cx_bbox_pixel = int((x2 + x1)/2)
        cy_bbox_pixel = int((y2 + y1)/2)
        disparity_value = disparity_map[cy_bbox_pixel, cx_bbox_pixel]

        # Kiểm tra nếu disparity hợp lệ (> 0)
        if disparity_value > 0:
            depth_center = (a * disparity_value**3 +
                            b * disparity_value**2 +
                            c * disparity_value +
                            d0)
        else:
            depth_center = np.nan 
        # Chuyển thành toạ độ 3D
        X_center = (cx_bbox_pixel - cx) * depth_center / fx
        Y_center = (cy_bbox_pixel - cy) * depth_center / fy
        Z_center = depth_center
        #------------------------------------------------------------------

        return points[valid], image_coords[valid], np.array([X_center,Y_center, Z_center])

    def create_plane_mesh(self, plane_model, center, size=0.1, color=[0.0, 1.0, 0.0]):

        a, b, c, d = plane_model
        normal = np.array([a, b, c], dtype=np.float64)
        normal /= np.linalg.norm(normal)

        # Tạo hai vector vuông góc với normal
        if np.allclose(normal, [0, 0, 1]):
            tangent1 = np.array([1, 0, 0])
        else:
            tangent1 = np.cross(normal, [0, 0, 1])
            tangent1 /= np.linalg.norm(tangent1)

        tangent2 = np.cross(normal, tangent1)

        # Tạo 4 đỉnh hình chữ nhật từ center
        p1 = center + size * ( tangent1 + tangent2)
        p2 = center + size * ( tangent1 - tangent2)
        p3 = center + size * (-tangent1 - tangent2)
        p4 = center + size * (-tangent1 + tangent2)

        # Tạo mesh mặt phẳng
        mesh = o3d.geometry.TriangleMesh()
        mesh.vertices = o3d.utility.Vector3dVector([p1, p2, p3, p4])
        mesh.triangles = o3d.utility.Vector3iVector([[0, 1, 2], [2, 3, 0]])
        mesh.paint_uniform_color(color)
        mesh.compute_vertex_normals()
        return mesh




    # def angle_between_vectors(self, v1, v2): 
    #     costheta = np.dot(v1,v2)/(np.linalg.norm(v1)*np.linalg.norm(v2))
    #     return np.degrees(np.arccos(costheta, -1.0, 1.0))


    # def angle_with_horizontal(self, vec):  #so với phương ngang của ảnh, hệ tục tọa độ ảnh: y hướng xuống
    #     theta_rad = np.arctan2(-vec[1], vec[0])
    #     theta_deg = np.degrees(theta_rad)
    #     if theta_deg < 0:
    #         theta_deg += 180
        
    #     return theta_deg

    # def cal_angle_box(self, best_rect):

    #     vec11 = np.asarray(best_rect[1]) - np.asarray(best_rect[0])
    #     vec12 = np.asarray(best_rect[2]) - np.asarray(best_rect[3])
    #     vec21 = np.asarray(best_rect[1]) - np.asarray(best_rect[2])
    #     vec22 = np.asarray(best_rect[3]) - np.asarray(best_rect[0])

    #     avg_vec1 = float((np.linalg.norm(vec11) + np.linalg.norm(vec12))/2)
    #     avg_vec2 = float((np.linalg.norm(vec21) + np.linalg.norm(vec22))/2)

    #     if avg_vec1 > avg_vec2:
    #         return (self.angle_with_horizontal(vec11) + self.angle_with_horizontal(vec12))/2
    #     else:
    #         return (self.angle_with_horizontal(vec21) + self.angle_with_horizontal(vec22))/2

    def calculate_angle_of_long_side(self, box_corners):
        """
        Tính góc của cạnh dài của một hình chữ nhật so với phương ngang.

        Args:
            box_corners (np.array): Mảng NumPy (4, 2) chứa tọa độ 4 góc 
                                    của hình chữ nhật (kết quả từ cv2.boxPoints).

        Returns:
            float: Góc của cạnh dài so với phương ngang, trong khoảng [0, 180) độ.
        """
        # Bước 1 & 2: Xác định 2 vector của hai cạnh kề nhau
        # cv2.boxPoints trả về các điểm theo thứ tự, ví dụ: dưới-trái, trên-trái, trên-phải, dưới-phải
        pt0, pt1, pt2 = box_corners[0], box_corners[1], box_corners[2]

        # Vector cạnh 1 (ví dụ: từ pt0 đến pt1)
        vec1 = pt1 - pt0
        # Vector cạnh 2 (ví dụ: từ pt1 đến pt2)
        vec2 = pt2 - pt1

        # Bước 3: Tìm ra cạnh nào dài hơn
        length_vec1 = np.linalg.norm(vec1)
        length_vec2 = np.linalg.norm(vec2)

        if length_vec1 > length_vec2:
            long_side_vec = vec1
        else:
            long_side_vec = vec2

        # Bước 4: Tính góc của vector cạnh dài đó
        # Lấy thành phần dx, dy của vector
        dx, dy = long_side_vec[0], long_side_vec[1]

        # Sử dụng np.arctan2(y, x) để tính góc.
        # QUAN TRỌNG: Trong hệ tọa độ ảnh, trục y hướng xuống.
        # Để góc phù hợp với hệ tọa độ toán học chuẩn (y hướng lên),
        # chúng ta đảo dấu thành phần y.
        angle_rad = np.arctan2(-dy, dx)

        # Bước 5: Chuyển đổi sang độ và chuẩn hóa
        angle_deg = np.degrees(angle_rad)

        # Chuẩn hóa góc về khoảng [0, 180) vì góc của một đường thẳng
        # không phân biệt hướng (ví dụ: 30 độ và 210 độ là cùng một đường).
        if angle_deg < 0:
            angle_deg += 180

        return angle_deg

    #=============================================================================================

    def draw_projected_box_on_image(self, original_image, box_uv, scale, min_xy, margin, plane_model, camera_matrix):
        """
        Chiếu các góc của hình chữ nhật từ canvas 2D lên ảnh gốc 2D.

        Quy trình:
        1. Chuyển đổi tọa độ pixel (u,v) trên canvas về tọa độ 2D thực (X,Y).
        2. Tái tạo tọa độ 3D (X,Y,Z) bằng cách sử dụng phương trình mặt phẳng.
        3. Chiếu các điểm 3D (X,Y,Z) lên mặt phẳng ảnh của camera gốc.
        4. Vẽ hình chữ nhật đã được chiếu lên ảnh gốc.

        Args:
            original_image (np.array): Ảnh màu gốc (ví dụ: img_L_color).
            box_uv (np.array): Mảng (4, 2) chứa tọa độ (u,v) của 4 góc trên canvas.
            scale (float): Tỷ lệ scale đã dùng để tạo canvas.
            min_xy (np.array): Mảng (1, 2) chứa tọa độ (x,y) nhỏ nhất của point cloud.
            margin (int): Khoảng lề đã dùng khi tạo canvas.
            plane_model (list or np.array): Các hệ số [a, b, c, d] của phương trình mặt phẳng.
            camera_matrix (np.array): Ma trận nội tại (3x3) của camera.

        Returns:
            np.array: Ảnh gốc đã được vẽ hình chữ nhật lên.
        """
        # --- Bước 1: Chuyển đổi từ Canvas (u,v) về Tọa độ 2D thực (x,y) ---
        box_corners_xy = ((box_uv.astype(np.float32) - margin) / scale) + min_xy

        # --- Bước 2: Tái tạo Tọa độ 3D (x,y,z) từ phương trình mặt phẳng ---
        a, b, c, d = plane_model
        if c == 0:
            print("Lỗi: Phương trình mặt phẳng có c=0 (mặt phẳng thẳng đứng), không thể tính Z.")
            return original_image # Trả về ảnh gốc nếu không tính được

        box_corners_3d = np.zeros((4, 3), dtype=np.float32)
        for i in range(4):
            x = box_corners_xy[i, 0]
            y = box_corners_xy[i, 1]
            z = (-a * x - b * y - d) / c
            box_corners_3d[i] = [x, y, z]

        # --- Bước 3: Chiếu các điểm 3D lên mặt phẳng ảnh 2D của camera ---
        # Vì các điểm 3D đã ở trong hệ tọa độ của camera, rvec và tvec đều bằng 0.
        rvec = np.zeros((3, 1), dtype=np.float32)
        tvec = np.zeros((3, 1), dtype=np.float32)
        dist_coeffs = np.zeros((5, 1), dtype=np.float32) # Giả sử không có méo ảnh

        image_points, _ = cv2.projectPoints(box_corners_3d, rvec, tvec, camera_matrix, dist_coeffs)

        # --- Bước 4: Vẽ kết quả lên ảnh gốc ---
        output_image = original_image.copy()
        
        # Reshape lại image_points để phù hợp với hàm cv2.polylines
        image_points_reshaped = image_points.reshape(-1, 1, 2).astype(np.int32)

        # Vẽ đa giác (hình chữ nhật đã được chiếu)
        cv2.polylines(output_image, [image_points_reshaped], isClosed=True, color=(0, 0, 255), thickness=2)

        return output_image

    #---------------------------------------------------------------------------------------------
    def project_and_find_boundary(self, inlier_cloud, img_color_L, scale=50):
        """
        Chiếu các điểm inlier xuống mặt phẳng XY, tạo ảnh nhị phân,
        và tìm hình chữ nhật bao quanh để tính toán góc và kích thước.
        """
        points_np = np.asarray(inlier_cloud.points)
        
        # --- Bước 2.1: Chiếu xuống mặt phẳng 2D bằng cách lấy tọa độ (X, Y) ---
        points_xy = points_np[:, :2]

        # --- Bước 2.2: Tạo ảnh nhị phân từ các điểm đã chiếu ---
        # Dịch chuyển tất cả các điểm để tọa độ nhỏ nhất là (0,0)
        min_xy = np.min(points_xy, axis=0)
        points_xy_shifted = points_xy - min_xy
        
        margin = 100 # Thêm lề để đường bao không bị cắt
        points_xy_scaled = (points_xy_shifted * scale + margin).astype(np.int32)
        
        canvas_size = np.max(points_xy_scaled, axis=0) + margin
        # Canvas có 2 kênh: Y, X nên cần đảo ngược
        canvas = np.zeros((canvas_size[1], canvas_size[0]), dtype=np.uint8)

        # Vẽ các điểm lên canvas để tạo hình dạng
        for pt in points_xy_scaled:
            cv2.circle(canvas, tuple(pt), radius=int(scale/10), color=255, thickness=-1)

        # --- Bước 2.3: Xử lý hình thái học để làm liền mạch hình dạng ---
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
        canvas_smooth = cv2.morphologyEx(canvas, cv2.MORPH_CLOSE, kernel, iterations=3)
        canvas_smooth = cv2.morphologyEx(canvas_smooth, cv2.MORPH_OPEN, kernel, iterations=2)
        
        # --- Bước 2.4: Tìm đường bao và hình chữ nhật nhỏ nhất ---
        contours, _ = cv2.findContours(canvas_smooth, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            print("Lỗi: Không tìm thấy contour trên ảnh nhị phân.")
            return None, None, None, None

        largest_contour = max(contours, key=cv2.contourArea)
        rect = cv2.minAreaRect(largest_contour)
        box_uv = cv2.boxPoints(rect).astype(int)

        # --- Bước 2.5: Tính toán các thông số cuối cùng ---
        angle_box = self.calculate_angle_of_long_side(cv2.boxPoints(rect))
        
        # Chuyển tọa độ của các góc về lại không gian 3D thực
        box_corners_xy = ((cv2.boxPoints(rect) - margin) / scale) + min_xy
        
        side1 = np.linalg.norm(box_corners_xy[0] - box_corners_xy[1])
        side2 = np.linalg.norm(box_corners_xy[1] - box_corners_xy[2])
        real_world_length = max(side1, side2)
        real_world_width = min(side1, side2)

        # Tính toán tâm cuối cùng
        center_xy = np.array(rect[0], dtype=np.float32)
        final_center_xy = ((center_xy - margin) / scale) + min_xy
        avg_z = np.mean(points_np[:, 2])
        final_center_xyz = np.array([final_center_xy[0], final_center_xy[1], avg_z])

        # --- Bước 2.6: Hiển thị kết quả để kiểm chứng ---
        canvas_to_show = cv2.cvtColor(canvas_smooth, cv2.COLOR_GRAY2BGR)
        cv2.drawContours(canvas_to_show, [box_uv], 0, (0, 0, 255), 2)
        # cv2.imshow("Binary Projection and Bounding Box", canvas_to_show)
        
        # Chiếu ngược lại ảnh gốc
        final_image = self.draw_projected_box_on_image(
            original_image=img_color_L,
            box_uv=cv2.boxPoints(rect),
            scale=scale, min_xy=min_xy, margin=margin,
            plane_model=self.coeffs_plane_model, camera_matrix=self.matrix_new
        )
        # cv2.imshow("Final Projected Box on Original Image", final_image)
        # cv2.waitKey(1)

        return final_center_xyz, angle_box, real_world_length, real_world_width

    def draw_top_surface_boundary(self, top_surface_points, center_xyz, img_color_L,scale=50):

        """
        Hiển thị point cloud `top_surface_points` và vẽ polygon boundary ước lượng từ mặt phẳng,
        nối center_xyz đến các góc polygon, đồng thời vẽ rõ center_xyz trong không gian 3D.
        """

        points_np = np.asarray(top_surface_points.points)
        points_xy = points_np[:, :2]
        center_xy = center_xyz[:2]

        print("points_xy: ", points_xy)
        print("center_xy: ", center_xy)

        # === Shift về dương để tạo ảnh nhị phân ===
        min_xy = np.min(points_xy, axis=0)
        points_xy_shifted = points_xy - min_xy 
        center_xy_shifted = center_xy - min_xy 

        points_xy_scaled = (points_xy_shifted * scale + 100).astype(np.int32)
        center_uv = (center_xy_shifted * scale + 100).astype(np.int32)

        print("center_xy = ", center_xy)
        print("center_uv = ", center_uv)

        # === Tạo canvas ảnh nhị phân ===
        canvas_size = np.max(points_xy_scaled, axis=0) + 2*100
        canvas = np.zeros((canvas_size[1], canvas_size[0]), dtype=np.uint8)
        for pt in points_xy_scaled:
            x, y = pt
            if 2 <= x < canvas.shape[1]-2 and 2 <= y < canvas.shape[0]-2:
                canvas[y-2:y+3, x-2:x+3] = 255

        # === Morphology để làm mượt biên và contour ===
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
        canvas_smooth = cv2.morphologyEx(canvas, cv2.MORPH_CLOSE, kernel, iterations=2)
        canvas_smooth = cv2.morphologyEx(canvas_smooth, cv2.MORPH_OPEN, kernel, iterations=5)



        # cv2.imshow("Face_box_2D_raw", canvas_smooth)



        # === Tìm và đơn giản hóa contour ===
        contours, _ = cv2.findContours(canvas_smooth, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if len(contours) == 0:
            print("Không tìm thấy contour.")
            return
        largest_contour = max(contours, key=cv2.contourArea)
        epsilon = 0.015 * cv2.arcLength(largest_contour, True)
        approx = cv2.approxPolyDP(largest_contour, epsilon, True)
        approx = cv2.convexHull(approx)

        print("approx: ", approx)


        canvas_smooth = cv2.cvtColor(canvas_smooth, cv2.COLOR_GRAY2BGR)

        canvas_final = np.zeros_like(canvas_smooth)

        cv2.drawContours(canvas_final, [approx], -1, 255, thickness=-1)  # fill

        # Tìm hình chữ nhật xoay có diện tích nhỏ nhất
        rect = cv2.minAreaRect(approx)
        box = cv2.boxPoints(rect)
        box = box.astype(int) # Chuyển đổi tọa độ thành số nguyên

        # angle_box = cal_angle_box(box) 
        angle_box = self.calculate_angle_of_long_side(box)
        print("angle_box: ", angle_box)
        
        # chuyển sang tọa độ thực
        box_corners_uv = box.astype(np.float32) 
        box_corners_xy = ((box_corners_uv - 100)/scale) + min_xy

        pt0 = box_corners_xy[0]
        pt1 = box_corners_xy[1]
        pt2 = box_corners_xy[2]

        length_pt01 = np.linalg.norm(pt0 - pt1)
        length_pt12 = np.linalg.norm(pt1 - pt2)

        real_world_length = max(length_pt01, length_pt12)
        real_world_width = min(length_pt01, length_pt12)

        print(f"\nKích thước thực của mặt hộp là:")
        print(f"Chiều dài: {real_world_length:.2f} (cm)")
        print(f"Chiều rộng: {real_world_width:.2f} (cm)")

        cv2.drawContours(canvas_final, [box], 0, (0, 0, 255), 2)
        # cv2.imshow("canvas_final", canvas_final)

        final_image = self.draw_projected_box_on_image(
        original_image=img_color_L,
        box_uv=box,
        scale=scale,
        min_xy=min_xy, 
        margin=100,
        plane_model= self.coeffs_plane_model,
        camera_matrix=self.matrix_new)


        # cv2.imshow("Projected Bounding Box", final_image)
        # cv2.waitKey(1)

        refined_center_uv = np.array(rect[0], dtype=np.float32)
        refined_center_xy = ((refined_center_uv - 100) / scale) + min_xy
        avg_z = np.mean(points_np[:, 2])

        final_center_xyz = np.array([refined_center_xy[0], refined_center_xy[1], avg_z])



        polygon_pts_pixel = approx[:, 0, :]  # (N, 2)
        polygon_pts_shifted = (polygon_pts_pixel - 100) / scale
        polygon_pts_2d = polygon_pts_shifted + min_xy

        # center_2d_shifted = (center_xy - 100) / scale + min_xy

        # Giả sử mặt phẳng của polygon nằm ở Z = avg_z

        # === Dựng polygon 3D ===
        avg_z = np.mean(points_np[:, 2])
        polygon_pts_3d = np.hstack([polygon_pts_2d, avg_z * np.ones((len(polygon_pts_2d), 1))])
        lines = [[i, (i + 1) % len(polygon_pts_3d)] for i in range(len(polygon_pts_3d))]

        # center_xyz = np.array([center_2d_shifted[0], center_2d_shifted[1], avg_z])
        # print("center_xyz: ", center_xyz)

        center_xyz = final_center_xyz

        

        line_set = o3d.geometry.LineSet(
            points=o3d.utility.Vector3dVector(polygon_pts_3d),
            lines=o3d.utility.Vector2iVector(lines),
        )
        line_set.paint_uniform_color([0, 0, 1])  # Xanh

        # === Nối center đến các góc polygon ===
        extra_points = [center_xyz] + list(polygon_pts_3d)
        extra_lines = [[0, i+1] for i in range(len(polygon_pts_3d))]
        line_center_to_corners = o3d.geometry.LineSet(
            points=o3d.utility.Vector3dVector(extra_points),
            lines=o3d.utility.Vector2iVector(extra_lines),
        )
        line_center_to_corners.paint_uniform_color([1, 0, 0])  # Đỏ

        # === Hiển thị sphere ở trung điểm để giả lập nhãn text ===
        text_spheres = []
        for i, pt in enumerate(polygon_pts_3d):
            dist = np.linalg.norm(pt[:2] - center_xy)
            midpoint = (pt + center_xyz) / 2
            sphere = o3d.geometry.TriangleMesh.create_sphere(radius=0.3)
            sphere.translate(midpoint)
            sphere.paint_uniform_color([1, 0, 0])
            text_spheres.append(sphere)
            # print(f"Corner {i}: ({pt[0]:.2f}, {pt[1]:.2f}) --> Distance: {dist:.2f} cm")

        # === Tạo sphere làm nổi bật center_xyz ===
        center_marker = o3d.geometry.TriangleMesh.create_sphere(radius=0.8)
        center_marker.translate(center_xyz)
        center_marker.paint_uniform_color([1, 1, 0])  # Vàng

        # === Hiển thị top_surface_points gốc ===
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points_np)
        pcd.paint_uniform_color([0.6, 0.6, 0.6])  # Xám nhạt

        # # === Gộp và hiển thị tất cả ===
        # o3d.visualization.draw_geometries([
        #     pcd,
        #     line_set,
        #     line_center_to_corners,
        #     center_marker
        # ])
        return final_center_xyz, angle_box, real_world_length, real_world_width


    # def filter_by_roi(self, points_xyz, center_xyz, radius=15):
    #     dx = points_xyz[:, 0] - center_xyz[0]
    #     dy = points_xyz[:, 1] - center_xyz[1]
    #     dist = np.sqrt(dx**2 + dy**2)
    #     return points_xyz[dist < radius]

    # def extract_top_surface(self, points_xyz, percentile=10):
    #     """
    #     Trích xuất phần 'mặt trên' gần camera nhất theo trục Z.

    #     Parameters:
    #         points_xyz (ndarray): Mảng numpy Nx3 (X, Y, Z).
    #         percentile (float): Phần trăm điểm gần nhất theo Z (mặc định 10%).

    #     Returns:
    #         ndarray: Tập điểm được lọc giữ lại.
    #     """
    #     Zs = points_xyz[:, 2]  # Lấy toàn bộ tọa độ Z
    #     k = int((percentile / 100.0) * len(Zs))  # số lượng điểm cần giữ
    #     if k < 1:  # đảm bảo không bị rỗng
    #         return points_xyz.copy()
        
    #     # Dùng argpartition để nhanh hơn so với np.percentile()
    #     idx = np.argpartition(Zs, k)[:k]
    #     top_points = points_xyz[idx]
    #     return top_points 

    def filter_points_in_inscribed_circle(self, points_xyz, image_coords_xy, bbox):
        x1, y1, x2, y2 = bbox
        center_x = (x1 + x2)/2
        center_y = (y1 + y2)/2

        width = x2 - x1
        height = y2 - y1
        radius = (np.min(width, height))/2

        x_coords = image_coords_xy[:,0]
        y_coords = image_coords_xy[:,1]

        dist_squared = (center_x - x_coords)**2 + (center_y - y_coords)**2
        radius_squared = radius**2

        inside_circle_mask = dist_squared < radius_squared
        filtered_points_xyz = points_xyz[inside_circle_mask]
        filtered_image_coords_xy = image_coords_xy[inside_circle_mask]

        return filtered_points_xyz, filtered_image_coords_xy
    









    def fit_plane_ransac_clean(self, points_xyz, dist_thresh=0.6, max_iter=1000):
        """
        Chạy RANSAC trên một đám mây điểm đã được lọc trước.
        Vai trò của nó là "tinh chỉnh" - tìm ra tập inliers hoàn hảo và mô hình toán học.
        """
        if points_xyz.shape[0] < 30:
            print("Không đủ điểm để chạy RANSAC.")
            return None, None, None

        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points_xyz)

        try:
            plane_model, inlier_indices = pcd.segment_plane(
                distance_threshold=dist_thresh,
                ransac_n=3,
                num_iterations=max_iter
            )
        except Exception as e:
            print(f"Lỗi khi chạy RANSAC: {e}")
            return None, None, None

        if plane_model is None or len(inlier_indices) < 30:
            print("RANSAC không tìm thấy mặt phẳng đủ tốt.")
            return None, None, None

        # Lấy ra các đám mây điểm inlier và outlier
        inlier_cloud = pcd.select_by_index(inlier_indices)
        outlier_cloud = pcd.select_by_index(inlier_indices, invert=True)
        
        # Gán thuộc tính coeffs_plane_model của class
        self.coeffs_plane_model = plane_model

        return inlier_cloud, outlier_cloud, plane_model
    

    # def fit_plane_ransac_visual(self, points_xyz, center_xyz, dist_thresh=0.6, max_iter=1000):
    #     # # Lọc lấy mặt trên trước khi RANSAC
    #     # Zs = points_xyz[:, 2]


    #     # Z_center = center_xyz[2]
    #     # z_eps = 3  # cho phép ±3 cm quanh mặt top
    #     # filtered_points = points_xyz[np.abs(Zs - Z_center) < z_eps]


    #     # Tạo point cloud từ toàn bộ điểm

    #     pcd_all = o3d.geometry.PointCloud()
    #     pcd_all.points = o3d.utility.Vector3dVector(points_xyz)
    #     pcd_all.paint_uniform_color([0.8, 0.8, 0.8])  # xám nhạt

    #     # RANSAC
    #     plane_model, inliers = pcd_all.segment_plane(distance_threshold=dist_thresh, # đơn vị cm
    #                                                 ransac_n=3,
    #                                                 num_iterations=max_iter)
    #     [a, b, c, d] = plane_model

    #     # Tạo point cloud chỉ gồm mặt phẳng
    #     inlier_cloud = pcd_all.select_by_index(inliers)
    #     inlier_cloud.paint_uniform_color([1.0, 0.0, 0.0])  # đỏ

    #     # Tạo point cloud outlier (phần còn lại)
    #     outlier_cloud = pcd_all.select_by_index(inliers, invert=True)
    #     outlier_cloud.paint_uniform_color([0.8, 0.8, 0.8])  # xám

    #     return inlier_cloud, outlier_cloud, plane_model

    def visualize_plane_and_points(self, inlier_cloud, outlier_cloud, plane_model): #Hàm hiển thị:
        # Tạo mặt phẳng chứa inliers
        center = np.mean(np.asarray(inlier_cloud.points), axis=0)
        plane_mesh = self.create_plane_mesh(plane_model, center, size=10)  # size theo cm 
        o3d.visualization.draw_geometries([inlier_cloud, outlier_cloud])




    def show_pointcloud(self, points):
        # Tạo đối tượng PointCloud từ mảng điểm
        pcd = o3d.geometry.PointCloud()
        pcd.points = o3d.utility.Vector3dVector(points)

        # Hiển thị
        o3d.visualization.draw_geometries([pcd])




if __name__ == "__main__":
    # path_imagL = "./imag/calib_cam2robot/test_detect_pose_box/image40L.jpg"
    # path_imagR = "./imag/calib_cam2robot/test_detect_pose_box/image40R.jpg"
    path_imagL = "./mecanum/image17L.jpg"
    path_imagR = "./mecanum/image17R.jpg"


    imagL = cv2.imread(path_imagL)
    imagR = cv2.imread(path_imagR)

    detect_box = Detect_pose_box()
    detect_box.cal_pose_box(imagL, imagR)
    # center_xyz, angle_box, real_world_length, real_world_width, flag_box = detect_box.cal_pose_box(imagL, imagR)
    # print("center_xyz: ", center_xyz)
    # print("angle_box: ", angle_box)
    # print("real_world_length: ", real_world_length)
    # print("real_world_width: ", real_world_width)
    # print("flag_box: ", flag_box)

    # cal_disparity(imagL, imagR)