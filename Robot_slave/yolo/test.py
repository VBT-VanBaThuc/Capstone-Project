from yolo_detector import YOLOv5Detector
import os
import cv2

# --- CÁC ĐƯỜNG DẪN DỰA TRÊN CẤU TRÚC THƯ MỤC CỦA BẠN ---

# 1. Đường dẫn đến file trọng số tùy chỉnh
# Giả sử file của bạn tên là 'best.pt' trong thư mục 'weights'
custom_weights_path = './weights/best3.pt' 

# 2. Đường dẫn đến thư mục mã nguồn YOLOv5
yolo_repo_folder = './yolov5' 

# --- KIỂM TRA VÀ CHẠY ---

# Kiểm tra các đường dẫn cần thiết
if not os.path.exists(custom_weights_path):
    print(f"Lỗi: Không tìm thấy file trọng số tại '{custom_weights_path}'")
elif not os.path.exists(yolo_repo_folder):
    print(f"Lỗi: Không tìm thấy thư mục mã nguồn YOLOv5 tại '{yolo_repo_folder}'")
else:
    print("Đang tải mô hình từ nguồn cục bộ...")
    # Khởi tạo detector với cả hai đường dẫn
    detector = YOLOv5Detector(model_path=custom_weights_path, yolov5_repo_path=yolo_repo_folder, confident=0.6)
    print("Tải mô hình thành công!")

    # 3. THAY ĐỔI ĐƯỜNG DẪN ẢNH CỦA BẠN Ở ĐÂY
    # Lấy một ảnh từ thư mục 'img_test_yolo' của bạn
    image_to_detect = './img_test_yolo/image12L.jpg'  # <-- THAY ĐỔI TÊN FILE NÀY

    if not os.path.exists(image_to_detect):
        print(f"Lỗi: Không tìm thấy ảnh tại '{image_to_detect}'")
    else:
        # Thực hiện phát hiện
        print(f"Đang phát hiện đối tượng trong ảnh: {image_to_detect}")
        detection_results = detector.detect(image_to_detect)
        
        # Hiển thị kết quả
        # detector.display_results(detection_results)
        output_image = detector.get_rendered_image(detection_results)
        
        # 2. Hiển thị ảnh bằng cửa sổ của OpenCV
        cv2.imshow("YOLOv5 Detection Result", output_image)
        
        # 3. Chờ người dùng nhấn một phím bất kỳ để đóng cửa sổ
        # Nếu không có dòng này, cửa sổ sẽ hiện lên và tắt ngay lập tức
        print("Nhấn phím bất kỳ trên cửa sổ ảnh để thoát...")
        cv2.waitKey(0)
        cv2.destroyAllWindows()
        
        # In thông tin chi tiết
        bounding_boxes = detector.get_bounding_boxes(detection_results)
        print("\nThông tin chi tiết các đối tượng được phát hiện:")
        print(bounding_boxes)
        # print(bounding_boxes[:])