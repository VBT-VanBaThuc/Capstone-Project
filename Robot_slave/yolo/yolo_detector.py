# yolo_detector.py

import torch
import cv2 # Cần cv2 để đọc và xử lý ảnh
import pathlib

# --- THÊM PHẦN NÀY ---
# Lưu lại PosixPath gốc
temp = pathlib.PosixPath
# Tạm thời thay thế PosixPath bằng WindowsPath
pathlib.PosixPath = pathlib.WindowsPath

class YOLOv5Detector:
    def __init__(self, model_path, yolov5_repo_path='./yolov5', conf_thres = 0.5):
        """
        Khởi tạo đối tượng YOLOv5Detector từ nguồn cục bộ.

        Args:
            model_path (str): Đường dẫn đến file trọng số tùy chỉnh (.pt).
            yolov5_repo_path (str): Đường dẫn đến thư mục yolov5 đã clone về.
        """
        self.model = torch.hub.load(yolov5_repo_path, 'custom', path=model_path, source='local', force_reload=True)
        self.model.conf = conf_thres
    def detect(self, image):
        """
        Thực hiện phát hiện đối tượng trên một hình ảnh.
        """
        # Đọc ảnh từ đường dẫn
        # img = cv2.imread(image_path)
        # Chuyển đổi màu từ BGR sang RGB
        img_rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        
        results = self.model(img_rgb)
        return results

    def display_results(self, results):
        """
        Hiển thị kết quả phát hiện.
        """
        results.show()

    def get_rendered_image(self, results):
        """
        Trích xuất hình ảnh đã được vẽ bounding box từ kết quả.

        Args:
            results: Kết quả trả về từ phương thức detect().

        Returns:
            numpy.ndarray: Hình ảnh kết quả dưới dạng mảng NumPy (định dạng BGR của OpenCV).
        """
        # results.render() trả về một list các ảnh đã được vẽ.
        # Vì ta chỉ xử lý 1 ảnh nên lấy phần tử đầu tiên [0].
        rendered_img_rgb = results.render()[0]
        
        # Chuyển đổi lại từ RGB (định dạng của YOLOv5) sang BGR (định dạng của OpenCV)
        rendered_img_bgr = cv2.cvtColor(rendered_img_rgb, cv2.COLOR_RGB2BGR)
        
        return rendered_img_bgr

    def get_bounding_boxes(self, results):
        """
        Trích xuất thông tin bounding box từ kết quả.
        """
        return results.pandas().xyxy[0]