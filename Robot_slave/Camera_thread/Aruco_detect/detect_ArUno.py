# import cv2
# import numpy as np
# import os
# import matplotlib.pyplot as plt
# from mpl_toolkits.mplot3d import Axes3D

# def main():
#     # Chọn dictionary ArUco (có thể thay đổi tùy theo loại mã sử dụng)
#     aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
#     aruco_params = cv2.aruco.DetectorParameters()
#     detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)
    
#     cap = cv2.VideoCapture(0)
    
#     if not cap.isOpened():
#         print("Không thể mở camera")
#         return
    
#     cap.set(cv2.CAP_PROP_FRAME_WIDTH, 2560)
#     cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
#     width = cap.get(cv2.CAP_PROP_FRAME_WIDTH)
#     height = cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
#     print(f"Resolution: {int(width)}x{int(height)}")

#     #Read parameter calib
#     file_path = "improved_params2.xml"
#     if not os.path.exists(file_path):
#         print("Không tìm thấy file {file_path}")
#         exit()

#     fs = cv2.FileStorage(file_path, cv2.FILE_STORAGE_READ)
#     if not fs.isOpened():
#         print("Không đọc được file {file_path}")
#         exit()
    
#     left_parameter_x = fs.getNode("Left_Stereo_Map_x").mat()
#     left_parameter_y = fs.getNode("Left_Stereo_Map_y").mat()

#     right_parameter_x = fs.getNode("Right_Stereo_Map_x").mat()
#     right_parameter_y = fs.getNode("Right_Stereo_Map_y").mat()
#     fs.release()

#     ret, frame = cap.read()
#     height, width = frame.shape[:2]
#     print(frame.shape[:2])

#     roiL = (0, 3, 1280, 717)
#     roiR = (0, 0, 1280, 720)
#     x_L, y_L, w_L, h_L = roiL
#     x_R, y_R, w_R, h_R = roiR
    
#     while True:
#         ret, frame = cap.read()
#         if not ret:
#             print("Không thể lấy khung hình từ camera")
#             break
#         frame = frame[:, :width//2]
#         undistorted_rectified_L = cv2.remap(frame, left_parameter_x, left_parameter_y, cv2.INTER_LINEAR)
#         undistorted_rectified_L = undistorted_rectified_L[y_L:y_L+h_L, x_L:x_L+w_L]

#         frame = undistorted_rectified_L

#         # frame = cv2.resize(frame, (640, 360), interpolation=cv2.INTER_AREA)

        
 
#         gray_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
      
#         # === Thông số calib camera ===
#         camera_matrix = np.array([[881.91899363,   0.,         696.08797455       ],
#                                     [  0.,         881.91899363, 373.04964066        ],
#                                     [  0.,           0.,           1.        ]])
#         dist_coeffs = np.array([-3.69427728e-01,  9.99569254e-02, -4.69052532e-04,  1.26063285e-04, 4.65302306e-03])
#         marker_length = 0.152    # Kích thước marker (mét, ví dụ 5cm = 0.05)

#         # === Detect marker ===
#         aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
#         corners, ids, _ = cv2.aruco.detectMarkers(gray_frame, aruco_dict)

#         # === Estimate pose & draw axis ===
#         if ids is not None:
#             rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(corners, marker_length, camera_matrix, dist_coeffs)
            
#             for i in range(len(ids)):
#                 # Vẽ khung marker
#                 cv2.aruco.drawDetectedMarkers(frame, corners)

#                 # Vẽ hệ trục tọa độ
#                 cv2.drawFrameAxes(frame, camera_matrix, dist_coeffs, rvecs[i], tvecs[i], 0.03) # trục dài 3cm

#         cv2.imshow("ArUco Detection", frame)
        
#         # Nhấn phím 'q' để thoát
#         if cv2.waitKey(1) & 0xFF == ord('q'):
#             break
    
#     # Giải phóng tài nguyên
#     cap.release()
#     cv2.destroyAllWindows()


# def detect_ArUco(imagL, numdispa, queue_imag_ArUco):
#     gray_frame = cv2.cvtColor(imagL, cv2.COLOR_BGR2GRAY)

#     # === Thông số calib camera ===
#     camera_matrix = np.array([[881.91899363,   0.,         696.08797455       ],
#                                 [  0.,         881.91899363, 373.04964066        ],
#                                 [  0.,           0.,           1.        ]])
#     dist_coeffs = np.array([-3.69427728e-01,  9.99569254e-02, -4.69052532e-04,  1.26063285e-04, 4.65302306e-03])
#     marker_length = 0.152    # Kích thước marker (mét, ví dụ 5cm = 0.05)

#     aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
#     corners, ids, _ = cv2.aruco.detectMarkers(gray_frame, aruco_dict)

#     if ids is not None:
#         rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(corners, marker_length, camera_matrix, dist_coeffs)
            
#         for i in range(len(ids)):
#             marker_corners = corners[i][0]
#             center = np.mean(marker_corners, axis=0)
#             aruco_id = int(ids[i][0])
            
#             rvec = rvecs[i][0]
#             # R,_  = cv2.Rodrigues(rvec)

#             if center[0]> numdispa:
#                 if queue_imag_ArUco.full():
#                     queue_imag_ArUco.get()
#                 queue_imag_ArUco.put((aruco_id, center[0], center[1], rvec))
#     else:
#         aruco_id = None
#         center = None
#         rvec = None
#         if queue_imag_ArUco.full():
#             queue_imag_ArUco.get()
#         queue_imag_ArUco.put((aruco_id, center[0], center[1], rvec))




    











# # ===== Check pose ArUco, pose camera
# def rodrigues_to_matrix(rvec, tvec):
#     R, _ = cv2.Rodrigues(rvec)
#     T = np.eye(4)
#     T[:3, :3] = R
#     T[:3, 3] = tvec.flatten()
#     return T

# def plot_frame(ax, T, name, length=0.05):
#     origin = T[:3, 3]
#     x_axis = T[:3, 0] * length + origin
#     y_axis = T[:3, 1] * length + origin
#     z_axis = T[:3, 2] * length + origin
        
#     ax.plot([origin[0], x_axis[0]], [origin[1], x_axis[1]], [origin[2], x_axis[2]], color='r')
#     ax.plot([origin[0], y_axis[0]], [origin[1], y_axis[1]], [origin[2], y_axis[2]], color='g')
#     ax.plot([origin[0], z_axis[0]], [origin[1], z_axis[1]], [origin[2], z_axis[2]], color='b')
#     ax.text(*origin, name, fontsize=10)

# def read_pose_ArUco(path_image):
#     # === Load ảnh và calib camera ===
#     image = cv2.imread(path_image)  # hoặc dùng video stream
#     gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

#     # === Thông số calib camera ===
#     camera_matrix = np.array([[881.91899363,   0.,         696.08797455       ],
#                                     [  0.,         881.91899363, 373.04964066        ],
#                                     [  0.,           0.,           1.        ]])
#     dist_coeffs = np.array([-3.69427728e-01,  9.99569254e-02, -4.69052532e-04,  1.26063285e-04, 4.65302306e-03])
#     marker_length = 0.152    # Kích thước marker (mét, ví dụ 5cm = 0.05)

#     # === Detect marker ===
#     aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
#     corners, ids, _ = cv2.aruco.detectMarkers(gray, aruco_dict)

#     if ids is not None:
#         rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(corners, marker_length, camera_matrix, dist_coeffs)
#         return rvecs, tvecs

#     return None

# def check_pose_camera_vs_ArUco():
    
#     path_image = "./imag/calib_cam2robot/image1L.jpg"
#     rvec, tvec = read_pose_ArUco(path_image)
#     print(tvec)
#     # === Giả sử bạn đã có rvec, tvec từ ArUco detection ===
#     # Ví dụ mẫu:
#     # rvec = np.array([[0.1], [0.2], [0.3]])
#     # tvec = np.array([[0.1], [0.2], [0.5]])

#     T_cam_marker = rodrigues_to_matrix(rvec, tvec)
#     T_marker_cam = np.linalg.inv(T_cam_marker)

#     fig = plt.figure()
#     ax = fig.add_subplot(111, projection='3d')
#     ax.set_xlabel('X')
#     ax.set_ylabel('Y')
#     ax.set_zlabel('Z')

#     # Camera gốc tọa độ (gốc 0,0,0)
#     plot_frame(ax, np.eye(4), 'Camera', length=0.05)

#     # Marker tọa độ trong hệ camera
#     plot_frame(ax, T_cam_marker, 'Marker', length=0.05)

#     ax.view_init(elev=30, azim=45)
#     ax.set_box_aspect([1, 1, 1])
#     plt.title("Pose of Camera and Marker in 3D")
#     plt.show()

# if __name__ == "__main__":
#     # main()
#     check_pose_camera_vs_ArUco()

import cv2
import numpy as np
import cv2.aruco as aruco


class Detect_pose_ArUco:
    def __init__(self):
        self.frame = None

        #khởi tạo detect aruco
        self.aruco_dict = aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.parameters = aruco.DetectorParameters()

        self.detector = aruco.ArucoDetector(self.aruco_dict, self.parameters)

        # ma trận nội tại camera
        self.camera_matrix = np.array([[903.34153406,   0.,         671.48747201],
                                [  0.,         904.47403069, 361.2652312 ],
                                [  0.,           0.,           1.        ]])
        # self.dist_coeffs = np.array([0, 0, 0, 0, 0])
        self.dist_coeffs = np.array([  -0.38507,     0.15493,  6.5188e-05, -0.00078613,   -0.039246])

        self.marker_length = 28 #mm
        



    def estimate_pose_cargo_box(self, frame, id_cargo_box):
        self.frame = frame
        self.id_cargo_box = id_cargo_box
        corners ,ids, _ = self.detector.detectMarkers(self.frame) 
        if ids is None:
            print("Không có ArUco trong ảnh.")
            return None, None, False
        
        for i in range(len(ids)):
            # Vẽ khung marker
            cv2.aruco.drawDetectedMarkers(frame, corners)
        
        
        # print("ids: ", ids)
        indices = np.where(ids.flatten() == self.id_cargo_box)[0]
        if len(indices) == 0:
            print(f"[Warning] Không tìm thấy ArUco id_mecanum = {self.id_cargo_box}")
            return None, frame, False
        


        idx = indices[0]
        # idx = np.where(ids.flatten() == id_mecanum)[0][0]
        corner_aruco_mecanum = corners[idx]
        rvec, tvec, _ = cv2.aruco.estimatePoseSingleMarkers(corner_aruco_mecanum, self.marker_length, self.camera_matrix, self.dist_coeffs)
        R, _ = cv2.Rodrigues(rvec)
        t = tvec.flatten()

        cv2.drawFrameAxes(frame, self.camera_matrix, self.dist_coeffs, rvec, tvec, 5)

        T_marker_in_camera = np.eye(4)
        T_marker_in_camera[:3, :3] = R
        T_marker_in_camera[:3, 3] = t

        return T_marker_in_camera, frame, True


# imag  =cv2.imread("./imag/Calib_cameraR/image_40.jpg") 
# detect_aruco = Detect_pose_ArUco()  
# T_marker_in_camera, frame, success = detect_aruco.estimate_pose_cargo_box(imag, 9)

# if success:
#     cv2.imshow("frame", frame)
#     print("T_marker_in_camera: ", T_marker_in_camera)

#     cv2.waitKey(0)
#     cv2.destroyAllWindows()


# import numpy as np
# import cv2
# import cv2.aruco as aruco

# # --- 1. Nạp dữ liệu hiệu chỉnh camera ---
# # Đây là các giá trị bạn đã có từ quá trình calibration
# # mtx = np.array([[447.8014483, 0., 469.17594728],
# #                 [0., 460.10642127, 411.45990811],
# #                 [0., 0., 1.]])
# mtx = np.array([[592.8761315,    0.,         583.34336615],
#                 [  0.,         593.92899524, 348.04085308],
#                 [  0.,           0.,           1.        ]])
# dist = np.array([[-0.02710249, 0.02818191, -0.00215043, 0.00020469, -0.02247376]])



# # --- 2. Chuẩn bị cho việc phát hiện ArUco marker ---
# # Chọn từ điển ArUco, ví dụ DICT_4X4_50
# aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
# parameters = aruco.DetectorParameters()

# # Kích thước thực tế của marker (ví dụ: 0.05 mét hay 5 cm)
# # QUAN TRỌNG: Đơn vị ở đây sẽ quyết định đơn vị của vector tịnh tiến (tvec)
# marker_length = 0.14

# # --- 3. Đọc ảnh và phát hiện marker ---
# # Giả sử bạn có một ảnh mới tên là 'aruco_image.jpg'
# frame = cv2.imread('./imag/calib_webcam/image_22.jpg')
# if frame is None:
#     print("Không thể đọc ảnh")
# else:
#     gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

#     # Phát hiện các marker trong ảnh
#     corners, ids, rejectedImgPoints = aruco.detectMarkers(gray, aruco_dict, parameters=parameters)

#     # Nếu phát hiện được marker
#     if ids is not None and len(ids) > 0:
#         # Vẽ các marker đã phát hiện
#         aruco.drawDetectedMarkers(frame, corners, ids)

#         # Ước tính pose cho từng marker
#         rvecs, tvecs, _ = aruco.estimatePoseSingleMarkers(corners, marker_length, mtx, dist)

#         # --- 4. Ước tính pose của marker có id = 0 và suy ra tọa độ camera ---
#         for i in range(len(ids)):
#             if ids[i] == 0:
#                 # Lấy rvec và tvec của marker có id = 0
#                 rvec = rvecs[i][0]
#                 tvec = tvecs[i][0]

#                 # Vẽ trục tọa độ lên marker để trực quan hóa
#                 cv2.drawFrameAxes(frame, mtx, dist, rvec, tvec, 0.1)

#                 # In ra tọa độ của marker trong hệ tọa độ camera
#                 print(f"Marker ID: 0")
#                 print(f"   - tvec (Translation Vector): {tvec}")
#                 print(f"   - rvec (Rotation Vector): {rvec}")

#                 # --- 5. Tính tọa độ của camera trong hệ tọa độ của marker ---
#                 # Chuyển đổi vector xoay (rvec) thành ma trận xoay (R)
#                 R, _ = cv2.Rodrigues(rvec)

#                 # Ma trận xoay của camera trong hệ tọa độ marker là R_inv = R.T
#                 R_inv = R.T

#                 # Vector tịnh tiến của camera trong hệ tọa độ marker là -R_inv * tvec
#                 tvec_inv = -np.dot(R_inv, tvec)

#                 # Chuyển đổi ma trận xoay ngược lại thành vector xoay để dễ hình dung
#                 rvec_inv, _ = cv2.Rodrigues(R_inv)

#                 print("\nCamera Pose in Aruco (ID=0) Coordinate System:")
#                 print(f"   - tvec_inv (Camera Position): {tvec_inv*100}")
#                 print(f"   - rvec_inv (Camera Orientation): {rvec_inv}")

#     # Hiển thị kết quả
#     cv2.imshow('Frame', frame)
#     cv2.waitKey(0)
#     cv2.destroyAllWindows()