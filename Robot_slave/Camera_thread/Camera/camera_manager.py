import cv2
import threading
import os
import sys

class CameraManager:
    def __init__(self, cam_id=0, width = 2560, height = 720, exposure = None, calib_path=None, select = True):  #select = True : stereo; select = False: webcam
        # self.cap = cv2.VideoCapture(cam_id, cv2.CAP_DSHOW)
        self.select = select
        
 
        if self.select:
            self.cap = cv2.VideoCapture(cam_id, cv2.CAP_DSHOW)
            # self.cap = cv2.VideoCapture(cam_id)

            if not self.cap.isOpened():
                raise RuntimeError("Failed to open camera")
            self.lock = threading.Lock()
            # Set default resolution
            self.set_resolution(width, height)
            
            # Set default FPS (quan trọng)
            self.set_fps(30)

            # Optional: manual exposure
            if exposure is not None:
                self.set_exposure(exposure)
            
            #Read parameter calib
            # ==== Load stereo rectification maps ====
            if calib_path is None:
                calib_path = "./Camera_thread/Camera/improved_params2.xml"
            
            if not os.path.exists(calib_path):
                raise FileNotFoundError(f"Không tìm thấy file {calib_path}")

            fs = cv2.FileStorage(calib_path, cv2.FILE_STORAGE_READ)
            if not fs.isOpened():
                raise IOError(f"Không đọc được file {calib_path}")
            
            self.left_parameter_x = fs.getNode("Left_Stereo_Map_x").mat()
            self.left_parameter_y = fs.getNode("Left_Stereo_Map_y").mat()
            self.right_parameter_x = fs.getNode("Right_Stereo_Map_x").mat()
            self.right_parameter_y = fs.getNode("Right_Stereo_Map_y").mat()
            fs.release()

        else:
            self.cap = cv2.VideoCapture(cam_id, cv2.CAP_DSHOW)

            if not self.cap.isOpened():
                raise RuntimeError("Failed to open camera")
            self.lock = threading.Lock()

            # self.set_resolution(1280, 720)
            self.set_fps(30)
            if exposure is not None:
                self.set_exposure(exposure)

            if calib_path is None:
                calib_path = "./Camera_thread/Camera/webcam_map.xml"

            if not os.path.exists(calib_path):
                raise FileNotFoundError(f"Không tìm thấy file {calib_path}")

            fs = cv2.FileStorage(calib_path, cv2.FILE_STORAGE_READ)
            if not fs.isOpened():
                raise IOError(f"Không đọc được file {calib_path}")
            
            fs = cv2.FileStorage(calib_path, cv2.FILE_STORAGE_READ)
            self.map1 = fs.getNode("map_x").mat()
            self.map2 = fs.getNode("map_y").mat()
            self.roi = tuple(fs.getNode("roi").mat().astype(int).flatten())
            fs.release()
            # x, y, w, h = roi
            





    def set_resolution(self, width, height):
        with self.lock:
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)

    def set_exposure(self, value):
        with self.lock:
            self.cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 0.25)  # 0.25 = manual for many webcams
            self.cap.set(cv2.CAP_PROP_EXPOSURE, float(value))

    def set_fps(self, fps):
        with self.lock:
            self.cap.set(cv2.CAP_PROP_FPS, fps)

    def get_resolution(self):
        w = self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)
        h = self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
        return int(w), int(h)

    def capture_frame(self):
        """
        Return:
        - Camera Stereo: ret, frameL_org, frameR_org, undistorted_rectified_L, undistorted_rectified_R
        - Webcam: ret, fram_org, fram_undistord
        """
        with self.lock:
            ret, frame = self.cap.read()
            if not ret:
                if self.select:
                    return ret, None, None, None, None
                else:
                    return ret, None, None
            
            if self.select:
            
                height, width = frame.shape[:2]
                frameL = frame[:, :width//2]
                frameR = frame[:, width//2 :]
                frameL_org = frameL.copy()
                frameR_org = frameR.copy()

                undistorted_rectified_L = cv2.remap(frameL, self.left_parameter_x, self.left_parameter_y, cv2.INTER_LINEAR)
                undistorted_rectified_R = cv2.remap(frameR, self.right_parameter_x, self.right_parameter_y, cv2.INTER_LINEAR)
                return ret, frameL_org, frameR_org, undistorted_rectified_L, undistorted_rectified_R

            else:
                fram_org = frame.copy()
                fram_undistord = frame.copy()
                x,y,w,h = self.roi
                fram_undistord = cv2.remap(fram_undistord, self.map1, self.map2, cv2.INTER_LINEAR)
                fram_undistord = fram_undistord[y:y+h, x:x+w]
                fram_undistord = cv2.resize(fram_undistord, (1280, 720), cv2.INTER_LINEAR)
                
                return ret, fram_org, fram_undistord






    def release(self):
        self.cap.release()