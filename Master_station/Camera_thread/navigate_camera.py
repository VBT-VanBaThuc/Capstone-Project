import cv2
import numpy as np
import cv2.aruco as aruco
from PyQt5.QtCore import QThread, pyqtSignal, pyqtSlot

from Camera_thread.Camera.camera_manager import CameraManager
#======================================================================================================#
##=== Class định vị robot ===##
#======================================================================================================#
class CameraQthread(QThread):
    frame_ready = pyqtSignal(object)         # Gửi ảnh để hiển thị
    pose_ready = pyqtSignal(list)           # Gửi (x, y, yaw)

    clicked_pose_setpoint_GUI = pyqtSignal(float, float)
    clicked_pose_setpoint_serial = pyqtSignal(list)

    log_message = pyqtSignal(str)


    def __init__(self):
        super().__init__()
        self.camera_id = 0
        self.running = False
        self.flag_target_path = False
        self.flag_target_tracking = False
        self.flag_display_goal_pixel = False
        self.H = None
        self.H_inv = None
        self.orientation_arrows_px  = None
        self.flag_find_homography_H = True


        self.target_path = []
        self.pixel_points = []
        self.point_target_tracking = []

        #khởi tạo detect aruco
        self.aruco_dict = aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.parameters = aruco.DetectorParameters()

        self.detector = aruco.ArucoDetector(self.aruco_dict, self.parameters)

        #khởi tạo điểm 4 góc trên sàn
        self.dst_pts = np.array([
            [800, 400],
            [2400, 400],
            [2400, 1600],
            [800, 1600]
        ], dtype=np.float32)
        # self.dst_pts *= 1600 #mm

        self.marker_length = 140 #mm
        # self.marker_length = 154.5
        self.h_mecanum = 180 #mm



        # self.camera_matrix = np.array([[592.8761315,    0.,         583.34336615],
        #         [  0.,         593.92899524, 348.04085308],
        #         [  0.,           0.,           1.        ]])
        # self.dist_coeffs = np.array([[-0.02710249, 0.02818191, -0.00215043, 0.00020469, -0.02247376]])

        # self.camera_matrix = np.array([[1283.59539,    0.,         612.389226],
        #         [  0.,         1284.73832, 367.521702],
        #         [  0.,           0.,           1.        ]])
        # self.dist_coeffs = np.array([[-0.00583075881, -1.31026391, -0.00263584257, -0.000613443938, 2.40509129]])

        self.camera_matrix = np.array([[667.9213832,    0.,         611.62214588],
                                        [  0.,         669.27680977, 376.89469199],
                                        [  0.,           0.,           1.        ]])
        self.dist_coeffs = np.array([[-0.05355005,  0.12185261, -0.00041338,  0.00121209, -0.09974632]])



        self.id_mecanum = 10
        self.cam = CameraManager(cam_id=self.camera_id, select= False)
        self.H_robot_inv = None   # world to camera
        self.H_robot = None
        self.H_floor = None
        self.H_floor_inv = None

        #offset aruco_mecanum
        self.OFFSET_X = -15.5  # dx   cm
        self.OFFSET_Y = 0.0 # dy    cm
    
    @pyqtSlot(list)
    def updated_init_marker(self, list_marker):
        self.dst_pts = np.asarray(list_marker)
        print("self.dst_pts updated: ", self.dst_pts)
        self.flag_find_homography_H = True

        

    
    @pyqtSlot()
    def Off_trajectory_in_frame(self):
        self.flag_target_path = False
        self.flag_target_tracking = False
        self.flag_display_goal_pixel = True


        print("[CameraQthread] self.flag_target_path = False")
        
    def _transform_world_to_pixel(self, x_w, y_w, H_inv):
        """Chuyển một điểm từ tọa độ World sang Pixel bằng H_inv."""
        if H_inv is None:
            return None
        
        world_pt = np.array([[x_w], [y_w], [1]], dtype=np.float32)
        pixel_pt_h = np.dot(H_inv, world_pt)
        
        # Tránh chia cho 0
        if abs(pixel_pt_h[2][0]) < 1e-6:
            return None
            
        pixel_pt = (pixel_pt_h / pixel_pt_h[2])[:2]
        return tuple(pixel_pt.ravel().astype(int))
    
    def transform_arrow_world_to_pixel(self, x_w, y_w, theta, H_inv, arrow_length = 20):
        x_start_w, y_start_w, theta_w = x_w, y_w, theta
        x_end_w = x_start_w + arrow_length*np.cos(theta_w)
        y_end_w = y_start_w + arrow_length*np.sin(theta_w)

        arrow_start_px = self._transform_world_to_pixel(x_start_w, y_start_w, H_inv)
        arrow_end_px = self._transform_world_to_pixel(x_end_w, y_end_w, H_inv)

        if arrow_end_px and arrow_start_px:
            return np.asarray([arrow_start_px, arrow_end_px])
        
        return None

    @pyqtSlot(float, float, float, bool)
    def target_tracking(self, x_world, y_world, theta, flag):
        if not flag:
            self.flag_target_tracking = False
            pass

        if self.H_inv is not None:
            # try:
            #     H_inv = np.linalg.inv(self.H)
            # except np.linalg.LinAlgError:
            #     print("[Error] Không thể tính ma trận nghịch đảo H_inv.")
            #     return
            
            world_pt = np.array([[x_world], [y_world], [1]], dtype=np.float32)
            pixel_pt_homogeneous = np.dot(self.H_inv, world_pt)

            if abs(pixel_pt_homogeneous[2][0]) < 1e-6:
                self.flag_target_tracking = False 
                return
            
            pixel_pt = (pixel_pt_homogeneous / pixel_pt_homogeneous[2])[:2]
            # Tính tọa độ mũi tên
            arrow_points = self.transform_arrow_world_to_pixel(x_world, y_world, theta, self.H_inv)
            
            # Chỉ bật cờ và cập nhật dữ liệu nếu MỌI THỨ thành công
            if arrow_points is not None:
                self.point_target_tracking = pixel_pt.astype(int).flatten()
                self.orientation_arrows_px = arrow_points
                self.flag_target_tracking = True
                self.flag_display_goal_pixel = False

            else:
                # Nếu không tính được mũi tên (do ngoài khung hình), tắt cờ
                self.flag_target_tracking = False
            
        
    

    # @pyqtSlot(list)
    # def set_target_path(self, path_list):
    #     self.pixel_points = []
    #     print(f"[CameraThread] Đã nhận quỹ đạo tham chiếu với {len(path_list)} điểm.")

    #     self.target_path = path_list
    #     temp_pixel_points = []
    #     self.orientation_arrows_px = []

    #     if self.H is not None:
    #         # try:
    #         #     H_inv = np.linalg.inv(self.H)
    #         # except np.linalg.LinAlgError:
    #         #     print("[Error] Không thể tính ma trận nghịch đảo H_inv.")
    #         #     return

    #         for pos in path_list:
                
    #             #tính tọa đầu cuối mũi tên
    #             x_start_w, y_start_w, theta_w = (pos.x)*100, (pos.y)*100, pos.theta  #điểm trên quỹ đạo

    #             start_px = self._transform_world_to_pixel(x_start_w, y_start_w, self.H_inv)
    #             if start_px:
    #                 temp_pixel_points.append(start_px)
                

    #         self.pixel_points = np.array(temp_pixel_points, dtype=np.int32).reshape((-1, 1, 2))
            
    #         self.flag_target_path = True


    @pyqtSlot(list)
    def set_target_path(self, path_list):
        self.pixel_points = []
        # Reset cờ trước khi tính toán
        self.flag_target_path = False 
        print(f"[CameraThread] Đã nhận quỹ đạo tham chiếu với {len(path_list)} điểm.")

        temp_pixel_points = []
        
        # Chỉ xử lý nếu có H_inv
        if self.H_inv is not None:
            for pos in path_list:
                # Đảm bảo pos là đối tượng Position
                if hasattr(pos, 'x') and hasattr(pos, 'y') and hasattr(pos, 'theta'):
                    x_start_w, y_start_w = (pos.x) * 100, (pos.y) * 100
                    start_px = self._transform_world_to_pixel(x_start_w, y_start_w, self.H_inv)
                    if start_px:
                        temp_pixel_points.append(start_px)

        # KIỂM TRA QUAN TRỌNG: Chỉ cập nhật và bật cờ nếu có ít nhất một điểm hợp lệ
        if len(temp_pixel_points) > 0:
            self.pixel_points = np.array(temp_pixel_points, dtype=np.int32).reshape((-1, 1, 2))
            self.flag_target_path = True
            self.flag_display_goal_pixel = False
            print(f"[CameraThread] Đã chuyển đổi thành công {len(self.pixel_points)} điểm để vẽ.")
        else:
            print("[CameraThread] Cảnh báo: Không có điểm nào trong quỹ đạo nằm trong tầm nhìn của camera.")



    def run(self):
        self.running = True
        self.flag_find_homography_H = True
        while self.running:
 
            ret, self.frame_org, self.frame_undistord = self.cam.capture_frame()
            if ret:
                self.frame_estimate_yaw = self.frame_org.copy()
                self.frame_find_H = self.frame_undistord.copy()
                self.frame_display = self.frame_undistord.copy()
            if self.flag_target_path:
                    
                if self.flag_target_tracking:
                    if self.point_target_tracking is not None:
                        cv2.circle(self.frame_display, (self.point_target_tracking[0], self.point_target_tracking[1]), 8, (0, 0, 255), -1 )

                    if hasattr(self, 'pixel_points') and len(self.pixel_points) > 0:
                        cv2.polylines(self.frame_display, [self.pixel_points], isClosed=False, color=(255, 255, 0), thickness=4, lineType=cv2.LINE_AA)
                    if self.orientation_arrows_px is not None:
                        cv2.arrowedLine(self.frame_display, self.orientation_arrows_px[0], self.orientation_arrows_px[1], (255, 0, 0), 4)

            if self.flag_display_goal_pixel:
                size = 30
                cv2.line(self.frame_display, (self.x_pixel_goal - size, self.y_pixel_goal), (self.x_pixel_goal + size, self.y_pixel_goal), (0, 0, 255), 2)
                cv2.line(self.frame_display, (self.x_pixel_goal, self.y_pixel_goal - size), (self.x_pixel_goal, self.y_pixel_goal + size), (0, 0, 255), 2)
            self.frame_ready.emit(self.frame_display)


            if not ret:
                continue
            # print("a")
            if self.flag_find_homography_H:
                H_floor, H_robot, T_cam_in_world_val, success = self.find_homography_H()

                if success:    
                    # self.flag_find_homography_H = False
                    self.H = H_floor
                    self.H_robot = H_robot
                    self.T_cam_in_world = T_cam_in_world_val

                    try:
                        self.H_inv = np.linalg.inv(self.H)
                        self.H_robot_inv = np.linalg.inv(self.H_robot)
                        self.flag_find_homography_H = False
                        self.log_message.emit("[CameraQthread] Đã tính toán thành công H và H_inv.")
                        print("[CameraQthread] Đã tính toán thành công H và H_inv.")
                    except np.linalg.LinAlgError:
                        print("[Error] Không thể tính ma trận nghịch đảo H_inv. Thử lại...")
                        self.H_floor = None # Reset để thử lại ở frame sau
                        self.H_robot = None
                else:
                    # print("[Error] Không thấy đủ 4 mã aruco trên sàn")
                    # continue
                    pass
            if not self.flag_find_homography_H:
                x_mecanum, y_mecanum, yaw_mecanum, success = self.estimate_pose_mecanum()
                # print(f"x_mecanum = {x_mecanum}, y_mecanum = {y_mecanum}, yaw_mecanum = {yaw_mecanum}")
                # if success:
                #     self.pose_ready.emit((x_mecanum, y_mecanum, yaw_mecanum))
                self.pose_ready.emit([x_mecanum, y_mecanum, yaw_mecanum])
                
        if self.cam:
            print("[Camera Thread] Giải phóng tài nguyên camera.")
            self.cam.release()
        print("[Camera Thread] Luồng đã thực sự kết thúc.")
              

    # def find_homography_H(self):

    #     corners ,ids, _ = self.detector.detectMarkers(self.frameL)

    #     if ids is not None and len(ids) >= 4:    
    #         src_pts = []
    #         src_center_pts = []
    #         id_order = [0,1,2,3]        #id các aruco
    #         # id_mecanum = 10

    #         for idx_target in id_order:
    #             idx = np.where(ids.flatten() == idx_target)[0]
    #             if len(idx) >0:
    #                 corner = corners[idx[0]][0]
    #                 center_x = np.mean(corner[:, 0])
    #                 center_y = np.mean(corner[:, 1])

    #                 # print("corners[idx[0]][0] = ", corners[idx[0]][0])
    #                 src_pts.append(corner[0])
    #                 src_center_pts.append([center_x, center_y])

    #             if ids[idx][0] == 0: #Tìm pose camera từ aruco ở gốc tọa độ word (sàn)
    #                 # print("ids[idx][0]: ", ids[idx][0])
    #                 corner_aruco_floor = corners[idx[0]]
    #                 rvec, tvec, _ = cv2.aruco.estimatePoseSingleMarkers(corner_aruco_floor, self.marker_length, self.camera_matrix, self.dist_coeffs)
    #                 R_marker_in_cam, _ = cv2.Rodrigues(rvec)

    #                 T_marker_in_cam = np.eye(4)
    #                 T_marker_in_cam[:3,:3] = R_marker_in_cam
    #                 T_marker_in_cam[:3, 3] = tvec.flatten()

    #                 T_cam_in_marker= np.linalg.inv(T_marker_in_cam)
    #                 T_cam_in_world = T_cam_in_marker
                    
    #                 # print("T_cam_in_marker: ", T_cam_in_world)
    #                 # cv2.circle(imag, (int(center_x), int(center_y)), 5, (0, 0, 255), -1)
                
    #         if len(src_pts) == 4:
    #             H, _ = cv2.findHomography(np.array(src_center_pts, dtype= np.float32), self.dst_pts )
    #             return H, T_cam_in_world, True
    #         else:
    #             # print("[Error] Không đủ điều kiện tính homography.")
    #             return None, None, False

    #     # print("[Error] Không phát hiện đủ ArUco.")
    #     return None, None, False
    
    






    def find_homography_H(self):
        corners, ids, _ = self.detector.detectMarkers(self.frame_find_H)

        if ids is not None and len(ids) >= 4:
            src_center_pts = []
            id_order = [0, 1, 2, 3]
            
            # Tạo một dictionary để lưu các góc đã tìm thấy
            found_corners = {id[0]: corners[i] for i, id in enumerate(ids)}

            # Kiểm tra xem tất cả các marker cần thiết có tồn tại không
            if all(target_id in found_corners for target_id in id_order):

                for target_id in id_order:
                    corner = found_corners[target_id][0]
                    center_x = np.mean(corner[:, 0])
                    center_y = np.mean(corner[:, 1])
                    src_center_pts.append([center_x, center_y])

                # Tính Homography H
                H, _ = cv2.findHomography(np.array(src_center_pts, dtype=np.float32), self.dst_pts)
                H = np.linalg.inv(H)
                
                # H_robot = self.find_robot_homography(H, T_cam_in_world)

                # # Tính ma trận biến đổi T_cam_in_world từ marker gốc (ID 0)
                # corner_aruco_floor = found_corners[0]
                # rvec, tvec, _ = aruco.estimatePoseSingleMarkers(corner_aruco_floor, self.marker_length, self.camera_matrix, self.dist_coeffs)
                # R_marker_in_cam, _ = cv2.Rodrigues(rvec)

                # T_marker_in_cam = np.eye(4)
                # T_marker_in_cam[:3, :3] = R_marker_in_cam
                # T_marker_in_cam[:3, 3] = tvec.flatten()

                # T_cam_in_world = np.linalg.inv(T_marker_in_cam)
                T_world_in_cam = self.cal_T_world_in_cam()
                

                if T_world_in_cam is None:
                    return None, None, None, False
                
                T_cam_in_world = np.linalg.inv(T_world_in_cam)

                print("T_cam_in_world: ", T_cam_in_world)

                try:
                    # T_world_in_cam = np.linalg.inv(T_cam_in_world)
                    R = T_world_in_cam[:3, :3]
                    t = T_world_in_cam[:3, 3]


                    r1 = R[:, 0]
                    r2 = R[:, 1]
                    r3 = R[:, 2]

                    # Tính H cho mặt sàn (z=0)
                    M_floor = np.zeros((3, 3))
                    M_floor[:, 0] = r1
                    M_floor[:, 1] = r2
                    M_floor[:, 2] = t
                    H_floor = self.camera_matrix @ M_floor


                    #Tính H cho robot (z=h)
                    h = self.h_mecanum
                    M_robot = np.zeros((3, 3))
                    M_robot[:, 0] = r1
                    M_robot[:, 1] = r2
                    M_robot[:, 2] = t + h * r3
                    H_robot = self.camera_matrix @ M_robot

                    return H, H_robot, T_cam_in_world, True

                except np.linalg.LinAlgError:
                    print("[Error] Lỗi nghịch đảo ma trận khi tính T_world_in_cam.")
                    return None, None, None, False


                # return H, T_cam_in_world, True

        # Nếu không đủ marker hoặc không tìm thấy các ID cần thiết
        return None, None, None, False




    # def cal_T_world_in_cam(self):
    #     corners ,ids, _ = self.detector.detectMarkers(self.frame_estimate_yaw)
    #     if ids is None:
    #         # print("Không có ArUco trong ảnh.")
    #         return None, None
        
        
    #     # print("ids: ", ids)
    #     indices = np.where(ids.flatten() == 0)[0]
    #     if len(indices) == 0:
    #         print(f"[Warning] Không tìm thấy ArUco id_mecanum = {self.id_mecanum}")
    #         return None, None, None, False

    #     idx = indices[0]
    #     # idx = np.where(ids.flatten() == id_mecanum)[0][0]
    #     corner_aruco_mecanum = corners[idx]
    #     rvec, tvec, _ = cv2.aruco.estimatePoseSingleMarkers(corner_aruco_mecanum, self.marker_length, self.camera_matrix, self.dist_coeffs)
    #     R, _ = cv2.Rodrigues(rvec)
    #     t = tvec.flatten()

    #     T_marker_in_camera = np. eye(4)
    #     T_marker_in_camera[:3, :3] = R
    #     T_marker_in_camera[:3, 3] = t

    #     # print("T_marker_in_camera: ", T_marker_in_camera)
    #     # T_cam_in_world = np.linalg.inv(T_marker_in_camera)
    #     # print("T_pose_camera: ", T_cam_in_world)


    #     return T_marker_in_camera

    def cal_T_world_in_cam(self):
        """
        Tính toán pose của camera trong hệ tọa độ thế giới (T_world_in_cam)
        bằng cách sử dụng nhiều ArUco marker trên sàn (thuật toán PnP).
        Phương pháp này ổn định và chính xác hơn nhiều so với việc chỉ dùng 1 marker.
        """
        corners, ids, _ = self.detector.detectMarkers(self.frame_estimate_yaw)
        if ids is None:
            return None

        # --- Chuẩn bị dữ liệu cho solvePnP ---
        
        # 1. Định nghĩa tọa độ 3D của các marker trong hệ tọa độ thế giới (World)
        world_coords = {
            0: [800, 400, 0],
            1: [2400, 400, 0],
            2: [2400, 1600, 0],
            3: [800, 1600, 0]
        }
        
        # 2. Xây dựng danh sách các điểm 3D (Object Points) và 2D (Image Points) tương ứng
        object_points = []
        image_points = []
        
        # Chuyển đổi ids và corners để dễ dàng truy cập
        found_corners = {id[0]: corner for id, corner in zip(ids, corners)}

        for marker_id, coords_3d in world_coords.items():
            if marker_id in found_corners:
                # Thêm tọa độ 3D vào danh sách
                object_points.append(coords_3d)
                
                # Tính toán và thêm tọa độ tâm 2D của marker vào danh sách
                center_2d = np.mean(found_corners[marker_id][0], axis=0)
                image_points.append(center_2d)

        # --- Giải bài toán PnP ---

        # 3. Yêu cầu ít nhất 4 điểm để có kết quả ổn định
        if len(object_points) < 4:
            # print(f"[Warning] Chỉ tìm thấy {len(object_points)}/4 marker sàn. Bỏ qua tính toán pose.")
            return None

        # Chuyển danh sách sang numpy array
        object_points_np = np.array(object_points, dtype=np.float32)
        image_points_np = np.array(image_points, dtype=np.float32)

        # 4. Gọi hàm cv2.solvePnP
        # Hàm này sẽ tìm ra ma trận xoay (rvec) và vector tịnh tiến (tvec)
        # của hệ tọa độ thế giới so với camera.
        success, rvec, tvec = cv2.solvePnP(
            object_points_np,
            image_points_np,
            self.camera_matrix,
            self.dist_coeffs
        )

        if not success:
            return None

        # --- Chuyển đổi kết quả sang định dạng ma trận 4x4 ---
        
        # 5. Chuyển đổi rvec (dạng Rodrigues) sang ma trận xoay 3x3
        R, _ = cv2.Rodrigues(rvec)
        t = tvec.flatten()

        # 6. Xây dựng ma trận biến đổi 4x4 T_world_in_cam
        T_world_in_cam = np.eye(4)
        T_world_in_cam[:3, :3] = R
        T_world_in_cam[:3, 3] = t

        return T_world_in_cam

   
    def estimate_pose_mecanum(self):
        corners ,ids, _ = self.detector.detectMarkers(self.frame_estimate_yaw)
        if ids is None:
            # print("Không có ArUco trong ảnh.")
            return None, None, None, False
        
        
        # print("ids: ", ids)
        indices = np.where(ids.flatten() == self.id_mecanum)[0]
        if len(indices) == 0:
            print(f"[Warning] Không tìm thấy ArUco id_mecanum = {self.id_mecanum}")
            return None, None, None, False

        idx = indices[0]
        # idx = np.where(ids.flatten() == id_mecanum)[0][0]
        corner_aruco_mecanum = corners[idx]
        rvec, tvec, _ = cv2.aruco.estimatePoseSingleMarkers(corner_aruco_mecanum, self.marker_length, self.camera_matrix, self.dist_coeffs)
        R, _ = cv2.Rodrigues(rvec)
        t = tvec.flatten()

        T_marker_in_camera = np. eye(4)
        T_marker_in_camera[:3, :3] = R
        T_marker_in_camera[:3, 3] = t

        # print("T_marker_in_camera: ", T_marker_in_camera)
        # print("T_pose_camera: ", np.linalg.inv(T_marker_in_camera))

        T_marker_in_world = self.T_cam_in_world @ T_marker_in_camera

        x_mecanum = T_marker_in_world[0, 3]
        y_mecanum = T_marker_in_world[1, 3]

        # Góc yaw (xoay quanh trục Z)
        R_world = T_marker_in_world[:3, :3]
        yaw_rad = np.arctan2(R_world[1, 0], R_world[0, 0])
        # yaw_deg = np.degrees(yaw_rad)
        yaw_deg = (np.degrees(yaw_rad))

        yaw_mecanum = yaw_deg

        if True and self.H_robot_inv is not None:
            # corners ,ids, _ = self.detector.detectMarkers(self.frame_org) 
            # if ids is None:
            #     # print("Không có ArUco trong ảnh.")
            #     return None, None, None, False
            
            
            # # print("ids: ", ids)
            # indices = np.where(ids.flatten() == self.id_mecanum)[0]
            # if len(indices) == 0:
            #     print(f"[Warning] Không tìm thấy ArUco id_mecanum = {self.id_mecanum}")
            #     return None, None, None, False

            # idx = indices[0]
            # # idx = np.where(ids.flatten() == id_mecanum)[0][0]
            # corner_aruco_mecanum = corners[idx]
            corner = corner_aruco_mecanum[0]
            center = np.mean(corner, axis=0)

            pixel_hom = np.array([[center[0]], [center[1]], [1]], dtype= np.float32)
            # real_hom = np.dot(self.H, pixel_hom)
            real_hom = np.dot(self.H_robot_inv, pixel_hom)

            # H_robot_inv = np.linalg.inv(self.H) # self.H hiện tại đang là H_robot
            # real_hom = np.dot(H_robot_inv, pixel_hom)

            #tọa độ thực
            x_mecanum = real_hom[0][0]/real_hom[2][0]
            y_mecanum = real_hom[1][0]/real_hom[2][0]
            
            x_mecanum = x_mecanum/10.0
            y_mecanum = y_mecanum/10.0

            # bù offset vị trí đặt aruco mecanum

            yaw_marker_rad = np.radians(yaw_mecanum)
            
            cos_yaw = np.cos(yaw_marker_rad)
            sin_yaw = np.sin(yaw_marker_rad)
            
            x_mecanum = (x_mecanum) - (self.OFFSET_X * cos_yaw - self.OFFSET_Y * sin_yaw)
            y_mecanum = (y_mecanum) - (self.OFFSET_X * sin_yaw + self.OFFSET_Y * cos_yaw)

            # yaw = np.radians(yaw)
            # print(f"x_robot_m = {x_mecanum}, y_robot_m = {y_mecanum}")



        return x_mecanum, y_mecanum, yaw_mecanum, True
    
    def pixel_to_floor(self, x, y):
        if self.H_inv is not None:
            pixel_hom = np.array([[x], [y], [1]], dtype= np.float32)

            # self.H = np.eye(3)
            real_hom = np.dot(self.H_inv, pixel_hom)

            #tọa độ thực
            x_mecanum = real_hom[0][0]/real_hom[2][0]
            y_mecanum = real_hom[1][0]/real_hom[2][0]

            # yaw_marker_rad = np.radians(yaw)
            
            # cos_yaw = np.cos(yaw_marker_rad)
            # sin_yaw = np.sin(yaw_marker_rad)
            
            # x_robot_m = (x_real) - (self.OFFSET_X * cos_yaw - self.OFFSET_Y * sin_yaw)
            # y_robot_m = (y_real) - (self.OFFSET_X * sin_yaw + self.OFFSET_Y * cos_yaw)
            # yaw_robot_rad = yaw_marker_rad

            # # yaw = np.radians(yaw)
            # print(f"x_robot_m = {x_robot_m}, y_robot_m = {y_robot_m}")

            return x_mecanum, y_mecanum, True
        else:
            return 0, 0, False

    
    @pyqtSlot(list)
    def get_pose_aruco_clicked(self, list_pos_w):
        x, y, yaw = list_pos_w

        self.x_pixel_goal = x
        self.y_pixel_goal = y
        self.flag_display_goal_pixel = True
        print(f"[CLick] x = {x}, y= {y} in CameraQthread")
        scale_x = float(1280/1024)
        scale_y = float(720/576)

        x =int(x*scale_x)
        y =int(y*scale_y)
        self.x_pixel_goal = x
        self.y_pixel_goal = y

        print(f"x = {x}, y = {y} scale")

        x_target_real, y_target_real, success = self.pixel_to_floor(x, y)
        
        if success:
            x_target_real = x_target_real/10.0
            y_target_real = y_target_real/10.0
            print(f"x = {x}, y = {y} scale")
            print(f"x_real = {x_target_real}, y_real = {y_target_real}")

            # yaw_marker_rad = np.radians(yaw)
            
            # cos_yaw = np.cos(yaw_marker_rad)
            # sin_yaw = np.sin(yaw_marker_rad)
            
            # x_robot_m = (x_real) - (self.OFFSET_X * cos_yaw - self.OFFSET_Y * sin_yaw)
            # y_robot_m = (y_real) - (self.OFFSET_X * sin_yaw + self.OFFSET_Y * cos_yaw)
            # yaw_robot_rad = yaw_marker_rad

            # # yaw = np.radians(yaw)
            # print(f"x_robot_m = {x_robot_m}, y_robot_m = {y_robot_m}")

            self.clicked_pose_setpoint_GUI.emit(x_target_real, y_target_real)            
            self.clicked_pose_setpoint_serial.emit([x_target_real, y_target_real, yaw])
        else:
            print("chưa tìm thấy ma trận self.H")

    

    

#=================================================================================================#
#=================================================================================================#





    

            

            














