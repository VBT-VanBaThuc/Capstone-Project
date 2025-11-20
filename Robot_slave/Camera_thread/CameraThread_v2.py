from PyQt5.QtCore import QThread, pyqtSignal, pyqtSlot, QTimer, QMutex
from Camera_thread.Camera.camera_manager import CameraManager
from Camera_thread.Aruco_detect.detect_ArUno import Detect_pose_ArUco

import numpy as np
import cv2.aruco as aruco
import cv2
from scipy.spatial.transform import Rotation as R
import time


class CameraSlaveThread (QThread):
    camera_ready = pyqtSignal(bool, str)
    send_data_pose_aruco = pyqtSignal(list)
    singal_send_frameLR_camera_stereo = pyqtSignal(np.ndarray, np.ndarray)
    signal_send_pose_aruco_to_workflow = pyqtSignal(object,float)
    new_frame_trigger = pyqtSignal(float)

    def __init__(self, id_cam = 0, select_stereo = True):
        super().__init__()
        CAMERA_MATRIX = np.array([[903.34153406,   0.,         671.48747201],
                            [  0.,         904.47403069, 361.2652312 ],
                            [  0.,           0.,           1.        ]], dtype=np.float32)
        DIST_COEFFS = np.array([[-0.00583075881, -1.31026391, -0.00263584257, -0.000613443938, 2.40509129]], dtype=np.float32)
        MARKER_LENGTH = 14.0
        CAMERA_Z_OFFSET = 1.5

        def create_transformation_matrix_fast(x, y, z, r, p, yw): 
            T=np.eye(4,dtype=np.float32);T[:3,3]=[x,y,z]
            T[:3,:3]=R.from_euler('xyz',[r,p,yw],degrees=True).as_matrix()
            return T
        MARKER_MAP={i:create_transformation_matrix_fast(x,y,z,0,0,0) for i,(x,y,z) in {2:(240,160,0),3:(80,160,0)}.items()}
        MARKER_MAP[0] = create_transformation_matrix_fast(80, 40, 0, 0, 0, 0)
        MARKER_MAP[1] = create_transformation_matrix_fast(240, 40, 0, 0, 0, 0)




        # self.cam = CameraManager(cam_id = 0, select= True)
        self.cam = None
        self.aruco_detect = Detect_pose_ArUco()
        self.localizer =  OptimizedArucoLocalizer(CAMERA_MATRIX, DIST_COEFFS, MARKER_MAP, MARKER_LENGTH, CAMERA_Z_OFFSET)

        self._running = True
        self.localization_active = False
        self.mutex = QMutex()

        self.is_detect_aruco_request_from_arm_robot = False
        self.requested_id_aruco = -1
        self.is_new_frame_stereo_request = False
        self.is_new_localization_request = False


    def run(self):
        print("[Camera Thread] Bắt đầu luồng camera.")
        try:
            self.cam = CameraManager(cam_id=0, select=True)
            print("[Camera Thread] Đã khởi tạo CamersaaManager thành công.")
            self.camera_ready.emit(True, "[Camera Thread] Camera đã sẵn sàng")
        except Exception as e:
            print(f"[Camera Thread Error] Không thể khởi tạo CameraManager: {e}")
            self._running = False # Dừng luồng nếu không mở được camera
            self.camera_ready.emit(False, "[Camera Thread] Không thể khởi tạo Camera")
            return
        print("[Camera Thread] Đang thử đọc frame kiểm tra đầu tiên...")
        
        ret, frameL, _, _, _ = self.cam.capture_frame()
        if ret:
            print("[Camera Thread] >> KIỂM TRA THÀNH CÔNG: Đọc được frame đầu tiên! Đèn camera nên sáng.")
        else:
            print("[Camera Thread] >> KIỂM TRA THẤT BẠI: Không thể đọc frame đầu tiên từ camera. Đây là vấn đề chính.")
            self._running = False # Dừng luồng nếu không đọc được
            return
        
        while self._running:
            if self.localization_active:
                ret, frameL, _, _, _ = self.cam.capture_frame()
                timestamp = time.time()
                self.new_frame_trigger.emit(timestamp)

                if ret:
                    T_camera_in_world_raw, _ = self.localizer.find_camera_pose_from_frame(frameL)
                    if T_camera_in_world_raw is not None:
                        # Gửi thẳng dữ liệu đi, không cần chờ yêu cầu
                        self.signal_send_pose_aruco_to_workflow.emit(T_camera_in_world_raw, timestamp)
            else:
                ret, frameL, _, _, _ = self.cam.capture_frame()
                self.msleep(5)
        
        if self.cam:
            print("[Camera Thread] Giải phóng tài nguyên camera.")
            self.cam.release()
        print("[Camera Thread] Luồng đã thực sự kết thúc.")


        # while self._running:
        #     self.mutex.lock()
        #     flag_aruco = self.is_detect_aruco_request_from_arm_robot
        #     flag_stereo = self.is_new_frame_stereo_request
        #     flag_localization = self.is_new_localization_request
        #     self.mutex.unlock()

        #     if flag_aruco:
        #         self.mutex.lock()
        #         id_aruco = self.requested_id_aruco
        #         self.is_detect_aruco_request_from_arm_robot = False
        #         self.mutex.unlock()
                
        #         print("detect_aruco")
        #         ret, frameL, _, _, _ = self.cam.capture_frame()

        #         T_marker_in_camera, frame, success = self.aruco_detect.estimate_pose_cargo_box(frameL, id_aruco)
                
        #         if success:
        #             print("[Camera] đã phát hiện aruco")
        #             self.send_data_pose_aruco.emit([T_marker_in_camera.tolist(), success])

        #         else:
        #             print("[Camera] Không có Aruco trong tầm nhìn")
        #             self.send_data_pose_aruco.emit([None, success])

        #     elif flag_stereo:
        #         self.mutex.lock()
        #         self.is_new_frame_stereo_request = False
        #         self.mutex.unlock()

        #         ret, frameL, frameR, _, _ = self.cam.capture_frame()
        #         if ret:
        #             self.singal_send_frameLR_camera_stereo.emit(frameL, frameR)

                

        #     elif flag_localization:
        #         self.mutex.lock()
        #         self.is_new_localization_request = False
        #         self.mutex.unlock()

        #         # ret, frame, _ = self.cam.capture_frame()
        #         ret, frame, _, _, _ = self.cam.capture_frame()
        #         if ret:
        #             T_camera_in_world_raw, _ = self.localizer.find_camera_pose_from_frame(frame)
        #             self.signal_send_pose_aruco_to_workflow.emit(T_camera_in_world_raw)


        #     self.msleep(20)
        
        # print("[Camera Thread] Luồng điều khiển đã dừng")
        # self.cam.release()


        # self.exec_()

    @pyqtSlot(bool)
    def set_localization_active(self, active):
        self.localization_active = active
    

    @pyqtSlot(int)
    def send_pose_aruco_in_camera(self, id_aruco):
        ret, frameL, _, _, _ = self.cam.capture_frame()

        T_marker_in_camera, frame, success = self.aruco_detect.estimate_pose_cargo_box(frameL, id_aruco)
        

        if success:
            print("[Camera Thread] đã phát hiện aruco")
            self.send_data_pose_aruco.emit([T_marker_in_camera.tolist(), success])

        else:
            print("[Camera Thread] Không có Aruco trong tầm nhìn")
            self.send_data_pose_aruco.emit([None, success])


        # self.mutex.lock()
        # self.requested_id_aruco = id_aruco
        # self.is_detect_aruco_request_from_arm_robot = True
        # self.mutex.unlock()


    @pyqtSlot()
    def send_frameLR_stereo(self):
        ret, frameL, frameR, frameL_undistorted, frameR_undistorted = self.cam.capture_frame()
        if ret:
            self.singal_send_frameLR_camera_stereo.emit(frameL_undistorted, frameR_undistorted)

        # self.mutex.lock()
        # self.is_new_frame_stereo_request = True
        # self.mutex.unlock()


    
    # @pyqtSlot()
    # def send_pose_aruco_in_world_to_workflow(self):
    #     ret, frame,_, _, _ = self.cam.capture_frame()
    #     # ret, frame, _ = self.cam.capture_frame()
    #     T_camera_in_world_raw, draw_data = self.localizer.find_camera_pose_from_frame(frame)
    #     self.signal_send_pose_aruco_to_workflow.emit(T_camera_in_world_raw)

    #     # self.mutex.lock()
    #     # self.is_new_localization_request = True
    #     # self.mutex.unlock()

    def stop(self):
        print("[Camera Thread] Luồng điều khiển đã dừng")
        # self.cam.release()
        self._running = False
        # self.quit()


            

        
class OptimizedArucoLocalizer:
    def __init__(self,camera_matrix,dist_coeffs,marker_map,marker_length,camera_z_offset=0.0):
        FRAME_WIDTH = 1280
        FRAME_HEIGHT = 720
        CAMERA_MATRIX =np.array([[903.34153406,   0.,         671.48747201],
                            [  0.,         904.47403069, 361.2652312 ],
                            [  0.,           0.,           1.        ]], dtype=np.float32)
        DIST_COEFFS = np.array([  -0.38507,     0.15493,  6.5188e-05, -0.00078613,   -0.039246], dtype=np.float32)
        self.MAX_ALLOWED_DISTANCE = 300.0
        self.MIN_ALLOWED_AREA = 50
        self.camera_matrix=camera_matrix; 
        self.dist_coeffs=dist_coeffs; 
        self.marker_map=marker_map; 
        self.marker_length=marker_length; 
        self.camera_z_offset=camera_z_offset
        self.aruco_dict=aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        params=aruco.DetectorParameters(); 
        params.adaptiveThreshWinSizeMin=3; 
        params.adaptiveThreshWinSizeMax=23; 
        params.adaptiveThreshWinSizeStep=10
        self.detector=aruco.ArucoDetector(self.aruco_dict,params); 
        self.map1,self.map2=cv2.initUndistortRectifyMap(camera_matrix,dist_coeffs,None,camera_matrix,(FRAME_WIDTH,FRAME_HEIGHT),cv2.CV_16SC2)
    def _create_tf_rodrigues(self,rvec,tvec): 
        R, _ = cv2.Rodrigues(rvec); 
        T=np.eye(4, dtype=np.float32); 
        T[:3,:3]=R; T[:3,3]=tvec.flatten(); 
        return T
    def _fast_inverse_SE3(self, T): 
        R=T[:3,:3]; 
        t=T[:3,3]; 
        R_inv=R.T; 
        t_inv=-R_inv@t; 
        T_inv=np.eye(4, dtype=np.float32); 
        T_inv[:3,:3]=R_inv; 
        T_inv[:3,3]=t_inv; 
        return T_inv
    def find_camera_pose_from_frame(self,frame):
        # small_frame = cv2.resize(frame, (640, 360), interpolation=cv2.INTER_LINEAR)
        frame_undistorted=cv2.remap(frame,self.map1,self.map2,cv2.INTER_LINEAR) 
        
        corners,ids,_=self.detector.detectMarkers(frame_undistorted)
        draw_data=(ids,corners,None,None,frame_undistorted)
        if ids is not None:
            aruco.drawDetectedMarkers(frame_undistorted, corners, ids)            
        draw_data=(ids,corners,None,None,frame_undistorted); 
        if ids is None: return None,draw_data
        rvecs,tvecs,_=aruco.estimatePoseSingleMarkers(corners,self.marker_length,self.camera_matrix,None); draw_data=(ids,corners,rvecs,tvecs,frame_undistorted)
        draw_data=(ids,corners,rvecs,tvecs,frame_undistorted) # Cập nhật draw_data với ảnh mới        
        
        # T_cam_in_world_raw = None
        # return T_cam_in_world_raw,draw_data
        
        
        
        valid_poses=[];
        for i,marker_id in enumerate(ids.flatten()):
            if marker_id in self.marker_map:
                dist=np.linalg.norm(tvecs[i][0]); area=cv2.contourArea(corners[i])
                if dist<self.MAX_ALLOWED_DISTANCE and area>self.MIN_ALLOWED_AREA:
                    current_tvec=tvecs[i].copy();
                    if self.camera_z_offset!=0.0: current_tvec[0][2]+=self.camera_z_offset
                    T_marker_in_cam=self._create_tf_rodrigues(rvecs[i],current_tvec); T_marker_in_world=self.marker_map[marker_id]
                    T_cam_in_marker=self._fast_inverse_SE3(T_marker_in_cam); T_cam_in_world=T_marker_in_world@T_cam_in_marker
                    weight=area/(dist**2); valid_poses.append({'pose':T_cam_in_world,'weight':weight})
        if not valid_poses: return None,draw_data
        total_weight=sum(p['weight'] for p in valid_poses); norm_weights=[p['weight']/total_weight for p in valid_poses]
        avg_translation=sum(p['pose'][:3,3]*w for p,w in zip(valid_poses,norm_weights))
        quats=np.array([R.from_matrix(p['pose'][:3,:3]).as_quat() for p in valid_poses])
        for i in range(1,len(quats)):
            if np.dot(quats[i],quats[0])<0: quats[i]*=-1
        avg_quat=np.sum(quats*np.array(norm_weights)[:,np.newaxis],axis=0); 
        avg_quat/=np.linalg.norm(avg_quat)
        T_cam_in_world_raw=np.eye(4, dtype=np.float32); 
        T_cam_in_world_raw[:3,3]=avg_translation; 
        T_cam_in_world_raw[:3,:3]=R.from_quat(avg_quat).as_matrix()
        return T_cam_in_world_raw,draw_data

    

    

