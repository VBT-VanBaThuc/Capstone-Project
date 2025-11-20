import cv2
import open3d as o3d
import numpy as np
# import os
# import glob
from tqdm import tqdm
import time
import matplotlib.pyplot as plt
from cv2.ximgproc import guidedFilter
# import queue
from yolo.yolo_detector import YOLOv5Detector
from shapely.geometry import Polygon

# import copy
from scipy.signal import find_peaks
# from sklearn.cluster import DBSCAN

from itertools import combinations
# from shapely.geometry import LineString



# from Camera_thread.Camera.camera_manager import CameraManager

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
        
        custom_weights_path = './yolo/weights/best6.pt' 

    
        yolo_repo_folder = './yolo/yolov5' 
        self.detector = YOLOv5Detector(model_path=custom_weights_path, yolov5_repo_path=yolo_repo_folder, conf_thres=0.6)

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


    def cal_pose_box(self, image_L, image_R, side_to_measure="long"):
        self.cal_disparity(image_L, image_R)
        results = self.detector.detect(self.img_L_color)
        print("results: ", results)

        detections = self.detector.get_bounding_boxes(results)
        result_img = self.detector.get_rendered_image(results)
        cv2.imshow("Frame_Left_color", result_img)

        self.filteredImg = cv2.resize(self.filteredImg, (768, 432), interpolation= cv2.INTER_LINEAR)
        self.disp = cv2.resize(self.disp, (768, 432), interpolation= cv2.INTER_LINEAR)


        cv2.imshow("WLS_filter", self.filteredImg)

        height_disp, width_disp = self.filteredImg.shape[:2]
        print(f"height_disp = {height_disp}, width_disp = {width_disp} ")
        print("detections: ", detections)
        for index, box_info in detections.iterrows():
            print("index: ", index)
            print("box_info: ", box_info)
            print()

            

        if len(detections) > 0:
            disparity_normalize = self.disparity_filter.astype(np.float32) / 16.0 / self.num_disp
            flag_box = True
            


            # Lấy thông tin của box đầu tiên từ DataFrame
            first_box = detections.iloc[0]
            # Lấy tọa độ xmin, ymin, xmax, ymax 
            bbox = [int(first_box['xmin']), int(first_box['ymin']), int(first_box['xmax']), int(first_box['ymax'])]
            xmin, ymin, xmax, ymax = bbox
            x_center_bbox = (xmax + xmin)/2
            if x_center_bbox < (self.num_disp + 16):
                print("Bounding box nằm ngoài vùng disparity map")
                center_xyz = np.array([0., 0., 0.])
                angle_box = 0
                real_world_length = 0
                real_world_width = 0
                flag_box = False
                # print("Không có box")

                return center_xyz, angle_box, real_world_length, real_world_width, flag_box

            points, image_coords, center_xyz = self.disparity_to_pointcloud(disparity_normalize, bbox)
            # cv2.imshow("image_coords_uv", image_coords)
            # self.filter_points_in_inscribed_circle(points, )
            self.show_pointcloud(points)
            filtered_points = self.filter_points_by_dominant_z(points, visualize=True)

            self.show_pointcloud(filtered_points)


            points_xyz = points
            if points_xyz is not None:
                inliers, outliers, self.coeffs_plane_model = self.fit_plane_ransac_clean(filtered_points)
                # self.coeffs_plane_model = coeffs
                final_inlier_points_np = self.refine_inliers_with_plane_model(
                        plane_model=self.coeffs_plane_model,
                        original_point_cloud_np=points,
                        distance_threshold=0.6 # Có thể điều chỉnh ngưỡng này
                    )
                # final_inlier_pcd = o3d.geometry.PointCloud()
                # final_inlier_pcd.points = o3d.utility.Vector3dVector(final_inlier_points_np)
                center_xyz, angle_box, real_world_length, real_world_width = self.project_and_find_boundary(final_inlier_points_np, self.img_L_color, side_to_measure)
                print("center_xyz: ", center_xyz)
                print("angle_box: ", angle_box)
                print("real_world_length: ", real_world_length)
                print("real_world_width: ", real_world_width)
                print("phương trình mặt phẳng: ", self.coeffs_plane_model)
                self.visualize_plane_and_points(inliers, outliers, self.coeffs_plane_model)
            else:
                print("Không đủ điểm.")

            points,_ ,_ = self.disparity_to_pointcloud(disparity_normalize)

            self.show_pointcloud(points)
        else:
            center_xyz = np.array([0., 0., 0.])
            angle_box = 0
            real_world_length = 0
            real_world_width = 0
            flag_box = False
            print("Không có box")

        return center_xyz, angle_box, real_world_length, real_world_width, flag_box
    

    def cal_pose_box_v2(self, image_L, image_R,  side_to_measure="long"):
        data_estimate_box = []
        self.cal_disparity(image_L, image_R)
        results = self.detector.detect(self.img_L_color)
        print("results: ", results)

        detections = self.detector.get_bounding_boxes(results)
        result_img = self.detector.get_rendered_image(results)
        cv2.imshow("Frame_Left_color", result_img)
        
        if len(detections) == 0:
            return data_estimate_box

        self.filteredImg = cv2.resize(self.filteredImg, (768, 432), interpolation= cv2.INTER_LINEAR)
        self.disp = cv2.resize(self.disp, (768, 432), interpolation= cv2.INTER_LINEAR)


        # cv2.imshow("WLS_filter",filteredImg)

        height_disp, width_disp = self.filteredImg.shape[:2]
        print(f"height_disp = {height_disp}, width_disp = {width_disp} ")
        print("detections: ", detections)
        print("len(detections): ", len(detections))

        box_data_list = []
        disparity_normalize = self.disparity_filter.astype(np.float32) / 16.0 / self.num_disp
        
        min_xy = 10000
        

        for index, box_info in detections.iterrows():
            print("index: ", index)
            print("box_info: ", box_info)

            bbox = [int(box_info["xmin"]), int(box_info["ymin"]), int(box_info["xmax"]), int(box_info["ymax"])]
            xmin, ymin, xmax, ymax = bbox
            x_center_bbox = (xmax + xmin)/2
            if x_center_bbox < (self.num_disp + 16):
                print("Bounding box nằm ngoài vùng disparity map")
                continue


            # chuyển point cloud cho từng box trong bbox yolo
            points, imag_coords, center_3d = self.disparity_to_pointcloud(disparity_normalize, bbox)
            
            # points_xy = points[:,:2]
            # min_xy = np.min(points_xy, axis=0)

            if points.shape[0] < 50:
                print("Không đủ điểm trong Point Cloud")
                continue
                
            # lọc điểm trước khi dùng RANSAC
            filtered_points = self.filter_points_by_dominant_z(points, visualize=False)
            filtered_points_1, _ = self.filter_points_in_inscribed_circle(points, imag_coords, bbox)
            # filtered_points_1 = filtered_points.copy()
            if filtered_points.shape[0] <50:
                print("Không đủ điểm sau khi lọc theo Z")
                continue
            
            _, _, plane_model = self.fit_plane_ransac_clean(filtered_points)

            final_inlier_points_np = self.refine_inliers_with_plane_model(
                        plane_model=plane_model,
                        original_point_cloud_np=points,
                        distance_threshold=0.6  # đơn vị: cm
                    )
            
            box_data = { 
                    "original_bbox" : bbox,
                    "inlier_points"  : final_inlier_points_np,
                    "filtered_points" : filtered_points_1,
                    "plane_model"   : plane_model,
                    "center_3d" : center_3d,
                    "id" : index
            }
            box_data_list.append(box_data)
        
        if len(box_data_list) ==0:
            return data_estimate_box

        if len(box_data_list) ==1:
            box_data = box_data_list[0]
            center_xyz, angle_box, real_world_length, real_world_width = self.project_and_find_boundary(box_data["inlier_points"], self.img_L_color, side_to_measure)
            data_estimate_box.append((0, center_xyz, angle_box, real_world_length, real_world_width))
            return data_estimate_box
        
        all_inlier_points = np.vstack([data["inlier_points"] for data in box_data_list])
        canvas_smooth, min_xy, scale, margin = self.create_binary_canvas(all_inlier_points)


        markers = np.zeros(canvas_smooth.shape, dtype=np.int32)
        
        for i, data in enumerate(box_data_list):

            
            center_3d = (data["center_3d"])
            center_xy = center_3d[:2].astype(np.int32)

            points_xy_shifted = center_xy - min_xy
            print("min_xy: ", min_xy)
            print("center_xy: ", center_xy)
            points_xy_scaled = (points_xy_shifted * scale + margin).astype(np.int32)
            
            # BƯỚC B: VẼ HẠT GIỐNG TẠI TÂM NÀY
            # Gán ID duy nhất cho mỗi hạt giống
            # Vẽ một hình tròn nhỏ tại tâm bbox
            # cv2.circle(markers, (points_xy_scaled[0], points_xy_scaled[1]), radius=7, color=(i + 2), thickness=-1)

        for i, data in enumerate(box_data_list):
            inlier_points = data['filtered_points']

            center_3d = np.mean(inlier_points, axis = 0)
            print('center_3d: ', center_3d)
            center_xy = center_3d[:2]

            center_on_canvas = ((center_xy - min_xy)*scale + margin).astype(np.int32)
            cv2.circle(markers, (int(center_on_canvas[0]), int(center_on_canvas[1])), radius= 5, color= (i+2), thickness=-1)

        cv2.imshow("canvas_smooth", canvas_smooth)
        markers_displayable = np.uint8(markers * 50) 
        markers_color = cv2.applyColorMap(markers_displayable, cv2.COLORMAP_JET)
        cv2.imshow("markers", markers_color)
        cv2.waitKey(0)

        markers[canvas_smooth == 0] = 1 # Nền
        canvas_color = cv2.cvtColor(canvas_smooth, cv2.COLOR_GRAY2BGR)
        cv2.watershed(canvas_color, markers)

        result_markers = np.copy(markers)

        # Chuyển đổi các giá trị để có thể hiển thị
        # Gán giá trị 0 cho đường biên (-1) để nó có màu đen
        result_markers[result_markers == -1] = 0 
        result_markers_displayable = np.uint8(result_markers * 50) # Nhân lên để dễ nhìn
        result_markers_color = cv2.applyColorMap(result_markers_displayable, cv2.COLORMAP_JET)

        cv2.imshow("Watershed Segmentation Result", result_markers_color)
        cv2.waitKey(0)

        # --- BẮT ĐẦU QUY TRÌNH LƯỢT 2 ---

        # Bước 1: Chuẩn bị một bản đồ markers mới cho Lượt 2
        # Nó phải cùng kích thước với canvas và có kiểu int32
        markers_pass2 = np.zeros(result_markers.shape, dtype=np.int32)

        # Bước 2: Lặp qua từng vùng (label) đã được phân tách ở Lượt 1
        # np.unique sẽ trả về tất cả các giá trị label có trong ảnh (0, 1, 2, 3...)
        unique_labels = np.unique(result_markers)

        for label in unique_labels:
            # Lọc bỏ nền (label=1) và đường biên (label=0 hoặc -1)
            if label < 2:
                continue

            # Tạo một mask nhị phân chỉ cho vùng đang xét
            mask = np.zeros(result_markers.shape, dtype=np.uint8)
            mask[result_markers == label] = 255
            
            # Tìm contours trong mask này
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            if not contours:
                continue

            # Lấy contour lớn nhất (thường chỉ có một)
            largest_contour = max(contours, key=cv2.contourArea)

            # Kiểm tra xem contour có đủ lớn để xử lý không (tránh nhiễu)
            if cv2.contourArea(largest_contour) < 100: # Ngưỡng có thể thay đổi
                continue

            # Bước 3: Tìm minAreaRect và tạo hạt giống mới
            # Đây là hình chữ nhật bao quanh vùng đã phân tách thô
            rect = cv2.minAreaRect(largest_contour)
            
            # Lấy thông tin của rect: (center, (width, height), angle)
            center, (width, height), angle = rect
            
            # TẠO HẠT GIỐNG MỚI: Thu nhỏ kích thước của rect đi một chút (ví dụ 85%)
            # để đảm bảo nó nằm gọn bên trong đối tượng
            shrunken_width = width * 0.50
            shrunken_height = height * 0.50
            
            # Tạo lại đối tượng rect đã thu nhỏ
            shrunken_rect = (center, (shrunken_width, shrunken_height), angle)

            # Lấy 4 điểm góc của hình chữ nhật đã thu nhỏ
            box_points = cv2.boxPoints(shrunken_rect)
            box_points = np.intp(box_points) # Chuyển thành số nguyên

            # Vẽ hình chữ nhật thu nhỏ này lên bản đồ markers mới với label tương ứng
            # Đây chính là hạt giống chất lượng cao của bạn
            cv2.fillPoly(markers_pass2, [box_points], color=int(label))


        # Bước 4: Chạy lại Watershed với hạt giống mới
        # Hiển thị các hạt giống hình chữ nhật để kiểm tra
        markers_pass2_displayable = np.uint8(markers_pass2 * 50)
        markers_pass2_color = cv2.applyColorMap(markers_pass2_displayable, cv2.COLORMAP_JET)
        cv2.imshow("New Rectangle Markers (Pass 2)", markers_pass2_color)
        cv2.waitKey(0)

        markers_pass2[canvas_smooth == 0] = 1

        # Chuẩn bị lại ảnh màu và chạy watershed
        canvas_color_pass2 = cv2.cvtColor(canvas_smooth, cv2.COLOR_GRAY2BGR)
        cv2.watershed(canvas_color_pass2, markers_pass2)

        # --- Hiển thị kết quả cuối cùng ---
        final_result_markers = np.copy(markers_pass2)
        final_result_markers[final_result_markers == -1] = 0 
        final_result_displayable = np.uint8(final_result_markers * 50)
        final_result_color = cv2.applyColorMap(final_result_displayable, cv2.COLORMAP_JET)

        cv2.imshow("Final Refined Watershed Result", final_result_color)
        cv2.waitKey(0)


        markers_result = np.zeros(result_markers.shape, dtype=np.int32)

        # Bước 2: Lặp qua từng vùng (label) đã được phân tách ở Lượt 1
        # np.unique sẽ trả về tất cả các giá trị label có trong ảnh (0, 1, 2, 3...)
        unique_labels = np.unique(result_markers)

        for label in unique_labels:
            if label < 2:
                continue

            # Tạo một mask nhị phân chỉ cho vùng đang xét
            mask = np.zeros(result_markers.shape, dtype=np.uint8)
            mask[result_markers == label] = 255
            
            # Tìm contours trong mask này
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

            if not contours:
                continue

            # Lấy contour lớn nhất (thường chỉ có một)
            largest_contour = max(contours, key=cv2.contourArea)

            # Kiểm tra xem contour có đủ lớn để xử lý không (tránh nhiễu)
            if cv2.contourArea(largest_contour) < 100: # Ngưỡng có thể thay đổi
                continue

            # Bước 3: Tìm minAreaRect và tạo hạt giống mới
            # Đây là hình chữ nhật bao quanh vùng đã phân tách thô
            rect = cv2.minAreaRect(largest_contour)
            
            # Lấy thông tin của rect: (center, (width, height), angle)
            center, (width, height), angle = rect

            print("label: ", label)
            print("center: ", center)
            print("(width, height) = ", (width, height))
            print("angle: ", angle)
            box_points = cv2.boxPoints(rect)
            box_points = np.intp(box_points) 
            cv2.fillPoly(markers_result, [box_points], color=int(label))

            box_data_list[label-2]["rect_2D"] = rect


        # ======================================================================
        # === BƯỚC TÍCH HỢP: GỌI HÀM TÁCH BOX VÀ CẬP NHẬT KẾT QUẢ ===
        # ======================================================================
        print("\n--- Bắt đầu quy trình tách các box chồng chéo ---")
        
        # Gọi hàm mới để thực hiện việc tách
        updated_rects = self.separate_overlapping_boxes(box_data_list, canvas_smooth)
        
        # Cập nhật lại rect_2D trong box_data_list với kết quả đã được tách
        if updated_rects:
            print("Đã cập nhật lại rect_2D cho các box sau khi tách.")
            for data in box_data_list:
                box_id = data.get('id')
                if box_id in updated_rects:
                    data["rect_2D"] = updated_rects[box_id]

                center_xyz, angle_box, real_world_length, real_world_width = self.project_bbox_from_canvas_to_pointcloud(data, scale, margin, min_xy, canvas_smooth, self.img_L_color, side_to_measure)
                data_estimate_box.append((box_id, center_xyz, angle_box, real_world_length, real_world_width))
        
        final_result_canvas = np.zeros((canvas_smooth.shape[0], canvas_smooth.shape[1], 3), np.uint8)
        colors = plt.cm.get_cmap('gist_rainbow', len(box_data_list))

        print("\n--- Hiển thị kết quả cuối cùng sau khi đã xử lý tách ---")
        for i, data in enumerate(box_data_list):
            rect = data.get("rect_2D")
            if rect:
                box_points = np.intp(cv2.boxPoints(rect))
                color_bgr = tuple(int(c * 255) for c in reversed(colors(i)[:3]))
                cv2.drawContours(final_result_canvas, [box_points], 0, color_bgr, 2)
        
        cv2.imshow("Final Estimated Pose Boxes (Separated)", final_result_canvas)
        cv2.waitKey(0)

        return data_estimate_box




        # separated_labels = self.separate_overlapping_boxes_on_canvas( box_data_list, canvas_smooth)
        # print("separated_labels: ", separated_labels )
        # cv2.waitKey(0)

        # final_separated_polygons = self.separate_overlapping_polygons(box_data_list)
        # final_result_color = cv2.applyColorMap(np.uint8(final_result_markers * 50), cv2.COLORMAP_JET)
        # # Vẽ các đa giác đã được tinh chỉnh
        # for label_id, polygon in final_separated_polygons.items():
        #     # Chuyển đổi các điểm của polygon thành định dạng mà OpenCV có thể vẽ
        #     points = np.array(polygon.exterior.coords, dtype=np.int32)
            
        #     # Lấy màu tương ứng với label
        #     # (label-2) vì id của bạn là 0, 1, ... còn label watershed là 2, 3, ...
        #     original_box_data = next((data for data in box_data_list if data['id'] == label_id), None)
        #     if original_box_data:
        #          # Bạn có thể dùng một màu cố định hoặc tạo màu ngẫu nhiên
        #          cv2.polylines(final_result_color, [points], isClosed=True, color=(255, 255, 255), thickness=2)

        # cv2.imshow("Final Separated Pose Box", final_result_color)
        # cv2.waitKey(0)



        # final_result_markers = np.copy(markers_result)
        # final_result_markers[final_result_markers == -1] = 0 
        # final_result_displayable = np.uint8(final_result_markers * 50)
        # final_result_color = cv2.applyColorMap(final_result_displayable, cv2.COLORMAP_JET)
        # cv2.imshow("Final estiamte pose box", final_result_color)
        # cv2.waitKey(0)
        

        
    
    def create_binary_canvas(self, all_inlier_cloud):
        points_xy = all_inlier_cloud[:, :2]
        # Dịch chuyển tất cả các điểm để tọa độ nhỏ nhất là (0,0)
        min_xy = np.min(points_xy, axis=0)
        points_xy_shifted = points_xy - min_xy

        scale = 50
        margin = 50 # thêm lề để đường bao 
        points_xy_scaled = (points_xy_shifted * scale + margin).astype(np.int32)
        
        canvas_size = np.max(points_xy_scaled, axis=0) + margin
        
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
        return canvas_smooth, min_xy, scale, margin
    

    def find_separation_line(self, rect1, rect2):
        """
        Tìm các điểm đầu cuối của một đường thẳng phân cách giữa hai hình chữ nhật.
        Đường thẳng này đi qua tâm vùng giao và song song với cạnh dài nhất của vùng giao.
        """
        box1_points = cv2.boxPoints(rect1)
        box2_points = cv2.boxPoints(rect2)

        poly1 = Polygon(box1_points)
        poly2 = Polygon(box2_points)

        if not poly1.intersects(poly2) or not poly1.is_valid or not poly2.is_valid:
            return None

        intersection_poly = poly1.intersection(poly2)
        if intersection_poly.is_empty:
            return None

        # Lấy các điểm của vùng giao nhau
        # Đôi khi vùng giao là một tập hợp các đa giác, ta lấy cái lớn nhất
        if intersection_poly.geom_type == 'MultiPolygon':
            intersection_poly = max(intersection_poly.geoms, key=lambda p: p.area)
        
        # Kiểm tra lại sau khi chọn đa giác lớn nhất
        if intersection_poly.is_empty or intersection_poly.geom_type != 'Polygon':
            return None

        intersection_points = list(intersection_poly.exterior.coords)

        # Tìm cạnh dài nhất của vùng giao
        longest_edge_points = None
        max_length_sq = 0
        for i in range(len(intersection_points) - 1):
            p1 = np.array(intersection_points[i])
            p2 = np.array(intersection_points[i + 1])
            length_sq = np.sum((p1 - p2)**2)
            if length_sq > max_length_sq:
                max_length_sq = length_sq
                longest_edge_points = (p1, p2)

        if longest_edge_points is None:
            return None

        # Vector hướng của cạnh dài nhất
        edge_vector = longest_edge_points[1] - longest_edge_points[0]
        
        # Tâm của vùng giao nhau
        intersection_centroid = np.array(intersection_poly.centroid.coords[0])

        # Tạo một đường thẳng rất dài đi qua tâm và song song với cạnh dài nhất
        p_start = intersection_centroid - edge_vector * 50
        p_end = intersection_centroid + edge_vector * 50

        return (tuple(p_start.astype(int)), tuple(p_end.astype(int)))

    def separate_overlapping_boxes(self, box_data_list, canvas_smooth):
        """
        Tách các box bị chồng chéo trên canvas và ước lượng lại minAreaRect cho từng box.

        Args:
            box_data_list (list): List chứa thông tin của các box, bao gồm cả 'rect_2D'.
            canvas_smooth (np.array): Ảnh nhị phân (0 và 255) chứa hình dạng của các box.

        Returns:
            dict: Một dictionary với key là ID của box và value là minAreaRect mới đã được tách.
        """
        if len(box_data_list) < 2:
            return {}

        canvas_cut = canvas_smooth.copy()
        found_overlap = False

        # Bước 1: Tìm các cặp box chồng chéo và vẽ đường phân cách
        for box1_data, box2_data in combinations(box_data_list, 2):
            rect1 = box1_data.get("rect_2D")
            rect2 = box2_data.get("rect_2D")

            if rect1 and rect2:
                line_points = self.find_separation_line(rect1, rect2)
                if line_points:
                    found_overlap = True
                    pt1, pt2 = line_points
                    # Vẽ một đường màu đen dày để "cắt" canvas
                    cv2.line(canvas_cut, pt1, pt2, color=0, thickness=5)
                    print(f"Đã tìm thấy vùng chồng chéo và tạo đường cắt giữa box ID {box1_data['id']} và {box2_data['id']}.")

        if not found_overlap:
            print("Không tìm thấy vùng chồng chéo nào.")
            return {}

        # Hiển thị canvas đã bị cắt để gỡ lỗi
        cv2.imshow("Canvas After Cutting", canvas_cut)
        cv2.waitKey(1)

        # Bước 2: Tìm các contour mới trên canvas đã bị cắt
        contours, _ = cv2.findContours(canvas_cut, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        # Lọc bỏ các contour quá nhỏ (nhiễu)
        min_contour_area = 100 
        valid_contours = [c for c in contours if cv2.contourArea(c) > min_contour_area]

        if len(valid_contours) < len(box_data_list):
            print("Cảnh báo: Số contour tìm thấy sau khi cắt ít hơn số box ban đầu.")
            return {}

        # Bước 3: Khớp contour mới với ID box cũ và tính toán rect mới
        original_centers = {data['id']: data['rect_2D'][0] for data in box_data_list}
        updated_rects = {}
        
        for contour in valid_contours:
            # Tính tâm của contour mới
            M = cv2.moments(contour)
            if M["m00"] == 0: continue
            cx = int(M["m10"] / M["m00"])
            cy = int(M["m01"] / M["m00"])
            new_center = (cx, cy)

            # Tìm xem tâm này gần với tâm của box gốc nào nhất
            min_dist = float('inf')
            matched_id = -1
            for box_id, orig_center in original_centers.items():
                dist = np.linalg.norm(np.array(new_center) - np.array(orig_center))
                if dist < min_dist:
                    min_dist = dist
                    matched_id = box_id
            
            if matched_id != -1:
                # Tính minAreaRect cho contour đã được tách
                new_rect = cv2.minAreaRect(contour)
                updated_rects[matched_id] = new_rect
                # Xóa center đã được khớp để tránh khớp lại
                del original_centers[matched_id]

        # Bước 4: Hiển thị kết quả
        vis_result = np.zeros((canvas_smooth.shape[0], canvas_smooth.shape[1], 3), dtype=np.uint8)
        
        # Tạo màu sắc khác nhau cho mỗi box
        colors = plt.cm.get_cmap('gist_rainbow', len(updated_rects))

        for i, (box_id, rect) in enumerate(updated_rects.items()):
            box_points = np.intp(cv2.boxPoints(rect))
            # Chuyển màu từ RGBA (0-1) sang BGR (0-255)
            color_bgr = tuple(int(c * 255) for c in reversed(colors(i)[:3]))
            cv2.drawContours(vis_result, [box_points], 0, color_bgr, -1) # Vẽ đầy màu

        cv2.imshow("Separated Boxes Result", vis_result)
        cv2.waitKey(0) # Chờ phím bấm để tiếp tục

        return updated_rects
    
    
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
        plt.title('Phân Bố Độ Sâu (Z) của các Điểm', fontsize=16)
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
        depth_map = cv2.bilateralFilter(depth_map.astype(np.float32), 11, 20, 20)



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

        # Lọc bỏ điểm không hợp lệ (Z <= 16)&(Z <= 40)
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

    def calculate_angle_of_side(self, box_corners, side_to_measure='long'):
        """
        Tính góc của một cạnh (dài hoặc ngắn) của hình chữ nhật so với phương ngang.

        Args:
            box_corners (np.array): Mảng NumPy (4, 2) chứa tọa độ 4 góc 
                                    của hình chữ nhật (kết quả từ cv2.boxPoints).
            side_to_measure (str): Lựa chọn cạnh để đo góc. 
                                Chấp nhận giá trị 'long' (mặc định) hoặc 'short'.

        Returns:
            float: Góc của cạnh được chọn so với phương ngang, trong khoảng [0, 180) độ.
        
        Raises:
            ValueError: Nếu side_to_measure không phải là 'long' hoặc 'short'.
        """
        # ---- THÊM MỚI: Kiểm tra giá trị đầu vào ----
        if side_to_measure not in ['long', 'short']:
            raise ValueError("Giá trị của 'side_to_measure' phải là 'long' hoặc 'short'.")

        # Bước 1: Xác định 2 vector của hai cạnh kề nhau
        pt0, pt1, pt2 = box_corners[0], box_corners[1], box_corners[2]

        vec1 = pt1 - pt0
        vec2 = pt2 - pt1

        # Bước 2: Tìm ra cạnh dài và cạnh ngắn
        length_vec1 = np.linalg.norm(vec1)
        length_vec2 = np.linalg.norm(vec2)

        if length_vec1 > length_vec2:
            long_side_vec = vec1
            short_side_vec = vec2
        else:
            long_side_vec = vec2
            short_side_vec = vec1

        # ---- THAY ĐỔI: Chọn vector mục tiêu dựa trên tham số ----
        if side_to_measure == 'long':
            target_vec = long_side_vec
        else:  # side_to_measure == 'short'
            target_vec = short_side_vec

        # Bước 4: Tính góc của vector đã chọn
        dx, dy = target_vec[0], target_vec[1]
        
        # Sử dụng np.arctan2(-dy, dx) để đảo ngược trục y của hệ tọa độ ảnh
        angle_rad = np.arctan2(-dy, dx)

        # Bước 5: Chuyển đổi sang độ và chuẩn hóa
        angle_deg = np.degrees(angle_rad)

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
        #Chuyển đổi từ Canvas (u,v) về Tọa độ 2D thực (x,y) ---
        box_corners_xy = ((box_uv.astype(np.float32) - margin) / scale) + min_xy

        #Tái tạo Tọa độ 3D (x,y,z) từ phương trình mặt phẳng ---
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

        # Chiếu các điểm 3D lên mặt phẳng ảnh 2D của camera ---
        # Vì các điểm 3D đã ở trong hệ tọa độ của camera, rvec và tvec đều bằng 0.
        rvec = np.zeros((3, 1), dtype=np.float32)
        tvec = np.zeros((3, 1), dtype=np.float32)
        dist_coeffs = np.zeros((5, 1), dtype=np.float32) # Giả sử không có méo ảnh

        image_points, _ = cv2.projectPoints(box_corners_3d, rvec, tvec, camera_matrix, dist_coeffs)

        # Vẽ kết quả lên ảnh gốc ---
        output_image = original_image.copy()
        
        # Reshape lại image_points để phù hợp với hàm cv2.polylines
        image_points_reshaped = image_points.reshape(-1, 1, 2).astype(np.int32)

        # Vẽ đa giác (hình chữ nhật đã được chiếu)
        cv2.polylines(output_image, [image_points_reshaped], isClosed=True, color=(0, 0, 255), thickness=2)

        return output_image

    #---------------------------------------------------------------------------------------------
    def project_bbox_from_canvas_to_pointcloud(self, box_data, scale, margin, min_xy, canvas_smooth, img_color_L, side_to_measure = 'long'):
        rect = box_data["rect_2D"]
        inlier_cloud = box_data["filtered_points"]
        box_uv = cv2.boxPoints(rect).astype(int)


        angle_box = self.calculate_angle_of_side(cv2.boxPoints(rect), side_to_measure)
        
        # Chuyển tọa độ của các góc về lại không gian 3D thực
        box_corners_xy = ((cv2.boxPoints(rect) - margin) / scale) + min_xy
        
        side1 = np.linalg.norm(box_corners_xy[0] - box_corners_xy[1])
        side2 = np.linalg.norm(box_corners_xy[1] - box_corners_xy[2])
        real_world_length = max(side1, side2)
        real_world_width = min(side1, side2)

        # Tính toán tâm cuối cùng
        center_xy = np.array(rect[0], dtype=np.float32)
        final_center_xy = ((center_xy - margin) / scale) + min_xy
        avg_z = np.mean(inlier_cloud[:, 2])
        final_center_xyz = np.array([final_center_xy[0], final_center_xy[1], avg_z])


        canvas_to_show = cv2.cvtColor(canvas_smooth, cv2.COLOR_GRAY2BGR)
        cv2.drawContours(canvas_to_show, [box_uv], 0, (0, 0, 255), 2)
        cv2.imshow("Binary Projection and Bounding Box", canvas_to_show)
        
        # Chiếu ngược lại ảnh gốc
        final_image = self.draw_projected_box_on_image(
            original_image=img_color_L,
            box_uv=cv2.boxPoints(rect),
            scale=scale, min_xy=min_xy, margin=margin,
            plane_model=self.coeffs_plane_model, camera_matrix=self.matrix_new
        )
        cv2.imshow("Final Projected Box on Original Image", final_image)
        cv2.waitKey(0)

        return final_center_xyz, angle_box, real_world_length, real_world_width

    def project_and_find_boundary(self, inlier_cloud, img_color_L, side_to_measur = "long",scale=50):
        """
        Chiếu các điểm inlier xuống mặt phẳng XY, tạo ảnh nhị phân,
        và tìm hình chữ nhật bao quanh để tính toán góc và kích thước.
        """
        # points_np = np.asarray(inlier_cloud.points)
        
        # Chiếu xuống mặt phẳng 2D bằng cách lấy tọa độ (X, Y) ---
        points_xy = inlier_cloud[:, :2]

        #Tạo ảnh nhị phân từ các điểm đã chiếu ---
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

        #  Xử lý hình thái học
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
        canvas_smooth = cv2.morphologyEx(canvas, cv2.MORPH_CLOSE, kernel, iterations=3)
        canvas_smooth = cv2.morphologyEx(canvas_smooth, cv2.MORPH_OPEN, kernel, iterations=2)
        
        # Tìm đường bao và hình chữ nhật nhỏ nhất ---
        contours, _ = cv2.findContours(canvas_smooth, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            print("Lỗi: Không tìm thấy contour trên ảnh nhị phân.")
            return None, None, None, None

        largest_contour = max(contours, key=cv2.contourArea)
        rect = cv2.minAreaRect(largest_contour)
        box_uv = cv2.boxPoints(rect).astype(int)


        angle_box = self.calculate_angle_of_side(cv2.boxPoints(rect), side_to_measur)
        
        # Chuyển tọa độ của các góc về lại không gian 3D thực
        box_corners_xy = ((cv2.boxPoints(rect) - margin) / scale) + min_xy
        
        side1 = np.linalg.norm(box_corners_xy[0] - box_corners_xy[1])
        side2 = np.linalg.norm(box_corners_xy[1] - box_corners_xy[2])
        real_world_length = max(side1, side2)
        real_world_width = min(side1, side2)

        # Tính toán tâm cuối cùng
        center_xy = np.array(rect[0], dtype=np.float32)
        final_center_xy = ((center_xy - margin) / scale) + min_xy
        avg_z = np.mean(inlier_cloud[:, 2])
        final_center_xyz = np.array([final_center_xy[0], final_center_xy[1], avg_z])


        canvas_to_show = cv2.cvtColor(canvas_smooth, cv2.COLOR_GRAY2BGR)
        cv2.drawContours(canvas_to_show, [box_uv], 0, (0, 0, 255), 2)
        cv2.imshow("Binary Projection and Bounding Box", canvas_to_show)
        
        # Chiếu ngược lại ảnh gốc
        final_image = self.draw_projected_box_on_image(
            original_image=img_color_L,
            box_uv=cv2.boxPoints(rect),
            scale=scale, min_xy=min_xy, margin=margin,
            plane_model=self.coeffs_plane_model, camera_matrix=self.matrix_new
        )
        cv2.imshow("Final Projected Box on Original Image", final_image)
        cv2.waitKey(0)

        return final_center_xyz, angle_box, real_world_length, real_world_width

    def draw_top_surface_boundary(self, top_surface_points, center_xyz, img_color_L,scale=50):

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


        cv2.imshow("Projected Bounding Box", final_image)
        cv2.waitKey(1)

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

        # === Gộp và hiển thị tất cả ===
        o3d.visualization.draw_geometries([
            pcd,
            line_set,
            line_center_to_corners,
            center_marker
        ])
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
        radius = ((min(width, height))/4)

        x_coords = image_coords_xy[:,0]
        y_coords = image_coords_xy[:,1]

        dist_squared = (center_x - x_coords)**2 + (center_y - y_coords)**2
        radius_squared = radius**2

        inside_circle_mask = dist_squared < radius_squared
        filtered_points_xyz = points_xyz[inside_circle_mask]
        filtered_image_coords_xy = image_coords_xy[inside_circle_mask]

        return filtered_points_xyz, filtered_image_coords_xy
    









    def fit_plane_ransac_clean(self, points_xyz, dist_thresh=0.6, max_iter=1000):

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
    
    def refine_inliers_with_plane_model(self, plane_model, original_point_cloud_np, distance_threshold=0.6):
        """
        Lọc lại một đám mây điểm gốc dựa trên phương trình mặt phẳng đã biết.

        Hàm này tính khoảng cách từ mỗi điểm trong đám mây điểm đến mặt phẳng
        và chỉ giữ lại những điểm nằm trong một ngưỡng khoảng cách cho phép.

        Args:
            plane_model (list or np.array): Các hệ số [a, b, c, d] của phương trình mặt phẳng
                                            ax + by + cz + d = 0.
            original_point_cloud_np (np.array): Đám mây điểm gốc (dạng mảng NumPy Nx3)
                                                cần được lọc.
            distance_threshold (float): Ngưỡng khoảng cách tối đa để một điểm được
                                        coi là thuộc mặt phẳng (inlier). Đơn vị
                                        phụ thuộc vào đơn vị của point cloud.

        Returns:
            np.array: Một mảng NumPy chứa các điểm inlier đã được tinh chỉnh.
                    Trả về một mảng rỗng nếu không có điểm nào thỏa mãn.
        """
        if original_point_cloud_np.shape[0] == 0:
            print("Cảnh báo:Point Cloud đầu vào rỗng.")
            return np.array([])

        if len(plane_model) != 4:
            raise ValueError("Phương trình mặt phẳng phải có 4 hệ số [a, b, c, d].")

        # Tách các hệ số của mặt phẳng
        a, b, c, d = plane_model
        
        # Tính tử số của công thức khoảng cách: |ax + by + cz + d|
        # original_point_cloud_np[:, 0] là tất cả các tọa độ x
        # original_point_cloud_np[:, 1] là tất cả các tọa độ y
        # original_point_cloud_np[:, 2] là tất cả các tọa độ z
        distances = np.abs(a * original_point_cloud_np[:, 0] + \
                        b * original_point_cloud_np[:, 1] + \
                        c * original_point_cloud_np[:, 2] + d)
        
        # Tính mẫu số: sqrt(a^2 + b^2 + c^2)
        norm = np.sqrt(a**2 + b**2 + c**2)
        if norm == 0:
            print("Lỗi: Vector pháp tuyến của mặt phẳng không hợp lệ (độ dài bằng 0).")
            return np.array([])
            
        # Khoảng cách vuông góc từ mỗi điểm đến mặt phẳng
        perpendicular_distances = distances / norm
        
        # Tạo một mặt nạ boolean để lọc các điểm
        inlier_mask = perpendicular_distances < distance_threshold
        
        # Lấy ra các điểm thỏa mãn điều kiện
        refined_inliers = original_point_cloud_np[inlier_mask]
        
        print(f"Đã lọc lại từ {len(original_point_cloud_np)} điểm gốc, "
            f"giữ lại {len(refined_inliers)} điểm inlier cuối cùng.")
            
        return refined_inliers
    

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
    # path_imagL = "./mecanum/image13L.jpg"
    # path_imagR = "./mecanum/image13R.jpg"

    # path_imagL = "./test_detect_pose_box/image5L.jpg"
    # path_imagR = "./test_detect_pose_box/image5R.jpg"
    path_imagL = "./test_detect_pose_box/box_1/image2L.jpg"
    path_imagR = "./test_detect_pose_box/box_1/image2R.jpg"




    imagL = cv2.imread(path_imagL)
    imagR = cv2.imread(path_imagR)

    detect_box = Detect_pose_box()
    # detect_box.cal_pose_box(imagL, imagR)
    data_box_list = detect_box.cal_pose_box_v2(imagL, imagR)
    print(data_box_list)
    leftmost_object = min(data_box_list, key = lambda item: item[1][0])
    print("leftmost_object: ", leftmost_object)

    # center_xyz, angle_box, real_world_length, real_world_width, flag_box = detect_box.cal_pose_box(imagL, imagR)
    # print("center_xyz: ", center_xyz)
    # print("angle_box: ", angle_box)
    # print("real_world_length: ", real_world_length)
    # print("real_world_width: ", real_world_width)
    # print("flag_box: ", flag_box)

    # cal_disparity(imagL, imagR)