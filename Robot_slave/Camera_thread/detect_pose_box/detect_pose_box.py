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
from YOLO_CUSTOM.yolo_wrapper import YOLOv5Detector
from itertools import combinations
from shapely.geometry import Polygon


from Camera_thread.Camera.camera_manager import CameraManager




def init_stereo():
    window_size = 7
    min_disp = 0
    num_disp = 16*6
    stereo = cv2.StereoSGBM_create(minDisparity = min_disp,
                                    numDisparities = num_disp,
                                    blockSize = window_size,
                                    uniquenessRatio = 0,
                                    speckleWindowSize = 100,
                                    speckleRange = 32,
                                    disp12MaxDiff = 100,
                                    P1 = 8*window_size**2,
                                    P2 = 40*window_size**2)



    # Used for the filtered image
    stereoR=cv2.ximgproc.createRightMatcher(stereo) # Create another stereo for right this time

    # WLS FILTER Parameters
    lmbda = 80000
    sigma = 0.5
    visual_multiplier = 1.0
    
    wls_filter = cv2.ximgproc.createDisparityWLSFilter(matcher_left=stereo)
    wls_filter.setLambda(lmbda)
    wls_filter.setSigmaColor(sigma)

    kernel= np.ones((5,5),np.uint8)

    #YOLO
    detector = YOLOv5Detector(weights_path="./src/yolov5_custom/weights/best.pt",
                          conf_thres= 0.6)

    return stereo, stereoR, wls_filter, min_disp, num_disp, kernel, detector


def cal_disparity(img_L, img_R):
    select_mode = 0
    stereo, stereoR, wls_filter, min_disp, num_disp, kernel, detector  = init_stereo()

    new_size = (360, 640)
    origional_size = (768, 432)


    if(select_mode):
        img_L = cv2.resize(img_L, origional_size, interpolation=cv2.INTER_AREA)
        img_R = cv2.resize(img_R, origional_size, interpolation=cv2.INTER_AREA)
        img_L_color = img_L.copy()
        img_Left = img_L.copy()

        img_L = img_L[:,118:768]
        img_R = img_R[:,0:650]

    else:
        img_L_color = img_L.copy()
        img_L = cv2.resize(img_L, new_size, interpolation=cv2.INTER_AREA)
        img_R = cv2.resize(img_R, new_size, interpolation=cv2.INTER_AREA)
        img_L_color = cv2.resize(img_L_color, origional_size, interpolation= cv2.INTER_AREA)
        img_Left = img_L.copy()
       
    img_L = cv2.cvtColor(img_L, cv2.COLOR_BGR2GRAY)
    img_R = cv2.cvtColor(img_R, cv2.COLOR_BGR2GRAY)

    # cv2.imshow("imagL", img_L)
    # cv2.imshow("imagR", img_R)


    disparity = stereo.compute(img_L,img_R)

    # Compute the 2 images for the Depth_image
    disp= stereo.compute(img_L,img_R)#.astype(np.float32)/ 16
    dispL= disp
    dispR= stereoR.compute(img_R,img_L)
    dispL= np.int16(dispL)
    dispR= np.int16(dispR)

    dispL= cv2.morphologyEx(dispL,cv2.MORPH_CLOSE, kernel)
    dispR= cv2.morphologyEx(dispR,cv2.MORPH_CLOSE, kernel)
 
    # Using the WLS filter
    filteredImg= wls_filter.filter(dispL,img_L,None,dispR)
        
        

    filteredImg[filteredImg <0] = 0
    disparity_filter = filteredImg.copy()
    disparity_filter = cv2.resize(disparity_filter, (768, 432), interpolation= cv2.INTER_LINEAR)

    # print("filteredImg", filteredImg)
    filteredImg = cv2.normalize(src=filteredImg, dst=filteredImg, beta=0, alpha=255, norm_type=cv2.NORM_MINMAX)
    filteredImg = np.uint8(filteredImg)

    # Converting to float32 
    disparity = disparity.astype(np.float32)
        
    # Scaling down the disparity values and normalizing them 
    disparity = (disparity/16.0 - min_disp)/num_disp

    # Filtering the Results with a closing filter
    disparity= cv2.morphologyEx(disparity,cv2.MORPH_CLOSE, kernel)
    disparity = cv2.resize(disparity, (768, 432), interpolation= cv2.INTER_LINEAR)

        

    result_img, detections = detector.detect(img_L_color)

    cv2.imshow("Frame_Left_color", result_img)

    filteredImg = cv2.resize(filteredImg, (768, 432), interpolation= cv2.INTER_LINEAR)
    disp = cv2.resize(disp, (768, 432), interpolation= cv2.INTER_LINEAR)


    cv2.imshow("WLS_filter",filteredImg)


    # cv2.setMouseCallback("WLS_filter", mouse_callback, (filteredImg))
    # cv2.waitKey(0)
    # cv2.destroyAllWindows()

    height_disp, width_disp = filteredImg.shape[:2]
    print(f"height_disp = {height_disp}, width_disp = {width_disp} ")

    if len(detections) > 0:
        disparity_normalize = disparity_filter.astype(np.float32) / 16.0 / num_disp
        flag_box = True
        

        bbox = detections[0]["bbox"]

        x1, y1, x2, y2 = bbox

        #phần giới hạn disparity map
        min_x_disparity =  int((origional_size[0]/new_size[0])*(16*6))     # int((768/360)*(16*6))
        min_y_disparity = 20
        # if x1 < min_x_disparity:
        #     x1 = min_x_disparity

        max_x_disparity = width_disp - 20
        max_y_disparity = height_disp - 20

        #kiểm tra bbox bị crop ở biên nào
        flag_bbox_at_edge = (x1 <= min_x_disparity or y1 <= min_y_disparity or x2 >= max_x_disparity or y2 >= max_y_disparity)
        crop_left = False
        crop_right = False
        crop_top = False
        crop_bottom = False

        if x1 <= min_x_disparity:
            crop_left = True
        if y1 <= min_y_disparity:
            crop_top = True
        if x2 >= max_x_disparity:
            crop_right = True
        if y2 >= max_y_disparity:
            crop_bottom = True


        print("flag_bbox_at_edge: ", flag_bbox_at_edge)
        print("bbox: ", bbox)
        print("min_x_disparity: ", min_x_disparity)

        img_L_color = img_L_color[y1:y2, x1:x2]

        points, center_xyz = disparity_to_pointcloud(disparity_normalize, bbox)
        points_xyz = points
        if points_xyz is not None:
            inliers, outliers, coeffs = fit_plane_ransac_visual(points_xyz, center_xyz)
            center_xyz, angle_box = draw_top_surface_boundary(inliers, center_xyz, img_L_color, detections, (crop_top, crop_right, crop_bottom, crop_left))
            print("phương trình mặt phẳng: ", coeffs)
            # visualize_plane_and_points(inliers, outliers, coeffs)
        else:
            print("Không đủ điểm.")

        # points,_ = disparity_to_pointcloud(disparity_normalize)

        # show_pointcloud(points)
    else:
        center_xyz = np.array([0., 0., 0.])
        angle_box = 0
        flag_box = False
        print("ko có box")

    return center_xyz, angle_box, flag_box

def mouse_callback(event, x, y, flags, param):
    if event == cv2.EVENT_LBUTTONDOWN:  # Khi nhấn chuột trái
        filteredImg = param
        print(f"pixel_x = {x}, pixel_y = {y}")




        # cv2.setMouseCallback("WLS_filter", mouse_callback, (filter_imag1, disp, num_disp, bbox, img_L_color))

def display_pose_box_2d(imag, canvas, pts_rect_detect):
    # x1, y1, x2, y2 = detections

    # imag = imag[y1:y2, x1:x2]

    height, width = canvas.shape[:2]
    print("Result_estimate_box_face_contour.shape[:2]:  ", canvas.shape[:2])
    height -= 100
    width  -= 100
    imag = cv2.resize(imag, (width, height), interpolation= cv2.INTER_LINEAR)
    
    cv2.polylines(imag, [np.array(pts_rect_detect).reshape(-1, 1, 2)], True, (0, 0, 255), 2)


    cv2.imshow("Result_estimate_box_face_contour", imag)

def sobel_test(image_roi):
    # path_image = "./imag/calib_cam2robot/image2L.jpg"
    # left_image = cv2.imread(path_image)
    left_image_roi = image_roi.copy()
    gray = cv2.cvtColor(left_image_roi, cv2.COLOR_BGR2GRAY)

    # Tính gradient
    grad_x = cv2.Sobel(gray, cv2.CV_16S, 1, 0, ksize=3)
    grad_y = cv2.Sobel(gray, cv2.CV_16S, 0, 1, ksize=3)
    grad = cv2.magnitude(grad_x.astype(np.float32), grad_y.astype(np.float32))

    # Chuyển về ảnh 8-bit và ngưỡng để tìm biên
    grad_uint8 = np.clip(grad, 0, 255).astype(np.uint8)
    _, edge_mask = cv2.threshold(grad_uint8, 30, 255, cv2.THRESH_BINARY)
    edge_mask_filter = cv2.medianBlur(edge_mask, 5)

    
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    edge_mask_dilated = cv2.dilate(edge_mask_filter, kernel)

    cv2.imshow("edge_mask", edge_mask)
    cv2.imshow("edge_mask_filter", edge_mask_filter)

    cv2.imshow("edge_mask_dilated", edge_mask_dilated)


def disparity_to_pointcloud(disparity_map, detections=[0,0,767,431]):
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

    # Lọc bỏ điểm không hợp lệ (Z <= 0)
    valid = (Z > 0).reshape(-1)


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
        depth_center = np.nan  # hoặc một giá trị mặc định nào đó
    # Chuyển thành toạ độ 3D
    X_center = (cx_bbox_pixel - cx) * depth_center / fx
    Y_center = (cy_bbox_pixel - cy) * depth_center / fy
    Z_center = depth_center
    #------------------------------------------------------------------

    return points[valid], np.array([X_center,Y_center, Z_center])

def create_plane_mesh(plane_model, center, size=0.1, color=[0.0, 1.0, 0.0]):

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




def angle_between_vectors(v1, v2): 
    costheta = np.dot(v1,v2)/(np.linalg.norm(v1)*np.linalg.norm(v2))
    return np.degrees(np.arccos(costheta, -1.0, 1.0))

# def check_rectangle_condition(approx, center_xy):

#     R_bbox = np.linalg.norm(center_xy)
#     list_angle_rectangle = []
#     list_temp = []
#     for d in range(50, R_bbox, 50):
#         for i in range(len(approx)):
#             vector_R_check = np.array(approx[i][0]) - np.array(center_xy)
#             R_check = np.linalg.norm(vector_R_check)

#             if(np.abs(d - R_check) <= 50):
#                 list_temp.append(approx[i][0])

        
#         if len(list_temp) >2:
#             list_angle_rectangle.append(list_temp)


#     print(list_angle_rectangle)

#---------------------------------------------------------------------------------------------
def angle_between_vectors(v1, v2):
    cos_theta = np.dot(v1, v2) / (np.linalg.norm(v1) * np.linalg.norm(v2))
    return np.degrees(np.arccos(np.clip(cos_theta, -1.0, 1.0)))


def remove_duplicate_groups(list_of_groups):
    unique_groups = []
    seen = set()

    for group in list_of_groups:
        s= frozenset(tuple(pt) for pt in group)
        if s not in seen:
            seen.add(s)
            unique_groups.append(group)
    
    return unique_groups

def exclude_points_list(points, *excluded):
    
    # exclude_set = {tuple(map(int,pt)) for pt in excluded}
    # return [pt for pt in points_int if tuple(map(int, pt)) not in exclude_set]
    points_int = [tuple(map(int, pt)) for pt in points]
    exclude_set = {tuple(map(int, pt)) for pt in excluded}
    return [pt for pt in points_int if pt not in exclude_set]

def sort_points(points):    ## sắp xếp thứ tự các góc theo ngược chiều kim đồng hồ
    # Tính tâm
    center = np.mean(points, axis=0)
    
    # Tính góc arctangent từ center đến từng điểm
    angles = np.arctan2(points[:, 1] - center[1], points[:, 0] - center[0])
    
    # Sắp xếp theo góc
    sorted_indices = np.argsort(angles)
    return points[sorted_indices]


def compute_inside_ratio(rect_pts, polygon_contour, image_shape):
    mask_poly = np.zeros(image_shape, dtype= np.uint8)
    mask_rect = np.zeros_like(mask_poly)

    polygon_cnt = polygon_contour.reshape(-1, 1, 2).astype(np.int32)
    rect_cnt  = np.array(rect_pts, dtype= np.int32).reshape(-1, 1, 2)

    cv2.fillPoly(mask_poly, [polygon_cnt], 1)
    cv2.fillPoly(mask_rect, [rect_cnt] , 1)

    intersection = np.bitwise_and(mask_poly, mask_rect)
    area_rect = np.sum(mask_rect)
    area_intersection = np.sum(intersection)
    area_polygon = np.sum(mask_poly)


    ratio_area = area_rect/area_polygon
    ratio_intersection = area_rect/(area_polygon + area_rect - area_intersection) 

    vec1 = rect_pts[0] - rect_pts[1]
    vec2 = rect_pts[2] - rect_pts[1]
    vec3 = rect_pts[0] - rect_pts[3]
    vec4 = rect_pts[2] - rect_pts[3]

    angle1 = angle_between_vectors(vec1, vec2)
    angle2 = angle_between_vectors(vec3, vec4)

    avg_angle = (angle1 + angle2)/2
    # raito_angle = 1 - abs(avg_angle - 90) / 90

    sigma = 10
    raito_angle =  np.exp(-((avg_angle - 90) ** 2) / (2 * sigma ** 2))

    return ratio_intersection , ratio_area, raito_angle

def find_best_rectangle(list_corner_rect, approx, image_shape):

    best_score = -1
    best_rect = None
    center_box = np.array([0, 0])


    for rect in list_corner_rect:
        rect_pts = np.array([np.array(p) for p in rect])
        sorted_rect_pts = sort_points(rect_pts)

        ratio_intersection , ratio_area, raito_angle = compute_inside_ratio(sorted_rect_pts, approx, image_shape)

        # if ratio > best_ratio:
        #     best_ratio = ratio
        #     best_rect = sorted_rect_pts
        alpha = 0.5
        beta = 0.2
        gama = 0.3
        score = alpha * ratio_intersection + beta * ratio_area + gama*raito_angle

        if score > best_score:
            best_score = score
            best_rect = sorted_rect_pts
            center_box = ((best_rect[0] + best_rect[2])/2).astype(int)

        

    return best_score, best_rect, center_box

def generate_candidate_rectangles(approx, imag): #trường hợp tâm của bbox yolo không trùng với tâm của box thật
    list_corner_rect = []
    list_diagonal_with_length = []
    n = len(approx)

    for i in range(n):      #lấy 2 góc không liền kề nhau
        for j in range(i+1, n):

            if np.abs(i-j) == 1 or np.abs(i-j) == n-1:
                continue

            len_diagonal = np.linalg.norm(np.asarray(approx[i][0]) - np.asarray(approx[j][0]))
            list_diagonal_with_length.append(((approx[i][0], approx[j][0]), len_diagonal))
            # cv2.line(imag,approx[i][0], approx[j][0], (0, 255, 0), 2 )

    # print("list_diagnal: ", list_diagonal_with_length)
    print("len_diagnal: ", len(list_diagonal_with_length))
    
    #chọn số lượng đường đường chéo dài nhất
    choose_ratio_diagnal = 6

    list_diagonal_with_length.sort(key=lambda x: x[1], reverse=True)
    num_top = max(1, len(list_diagonal_with_length) // choose_ratio_diagnal)
    list_top_diagonals = [pair for pair, length in list_diagonal_with_length[:num_top]]

    # for i in range(len(list_top_diagonals)):
    #     cv2.line(imag,list_top_diagonals[i][0], list_top_diagonals[i][1], (0, 255, 0), 2 )
    print("list_top_diagonals", list_top_diagonals)


    list_corner_rectangle = []

    for A, B in list_top_diagonals:
        print("A: ", A)
        print("B: ", B)

        list_temp = exclude_points_list(approx.reshape(-1,2), A, B)
        print(list_temp)
        print()
        
        mid_point = ((np.asarray(A) + np.asarray(B))/2).astype(int)

        for pt in list_temp:
            pt_opposite = 2*mid_point - pt #tính điểm đối xứng qua tâm
            # print(pt_opposite)
            cv2.circle(imag, (pt_opposite[0], pt_opposite[1]), 8, (0, 0, 255), -1)
            list_corner_rectangle.append((A, pt, B, pt_opposite ))
      
    print("len(list_corner_rectangle) = ", len(list_corner_rectangle))
    # print("approx[:][0]: ",approx.reshape(-1,2))
    return list_corner_rectangle


def get_neighbors(indices, total_points):
    # Sắp index theo thứ tự tuần tự tròn
    sorted_indices = sorted(indices, key=lambda i: (i - indices[0]) % total_points)

    # Lấy điểm trước và sau chuỗi liên tiếp
    left_neighbor = (sorted_indices[0] - 1) % total_points
    right_neighbor = (sorted_indices[-1] + 1) % total_points

    return left_neighbor, right_neighbor
    """
    # Ví dụ:
    indices = [4, 5, 0]         # có thể chưa theo thứ tự
    total_points = len(approx)  # ví dụ 6
    left, right = get_neighbors(indices, total_points)

    print("Neighboring indices:", left, right)
    """
def compute_intersection(p1, p2, q1, q2): #tìm điểm giao nhau 2 đường thẳng
    p1 = np.asarray(p1, dtype=float)
    p2 = np.asarray(p2, dtype=float)
    q1 = np.asarray(q1, dtype=float)
    q2 = np.asarray(q2, dtype=float)

    v1 = p2 - p1
    v2 = q2 - q1
    matrix = np.column_stack((v1, -v2))
    rhs = q1 - p1

    if np.linalg.matrix_rank(matrix) < 2:
        return None  # hai đường song song hoặc trùng nhau

    # Giải phương trình: p1 + t*v1 = q1 + u*v2
    t_u = np.linalg.solve(matrix, rhs)
    intersection = p1 + t_u[0] * v1
    return intersection.astype(int)

def orthogonal_projection(P, A, B): #chiếu điểm P lên đường thằng đi qua A và B
    A = np.array(A, dtype=float)
    B = np.array(B, dtype=float)
    P = np.array(P, dtype=float)

    AB = B - A
    AP = P - A

    t = np.dot(AP, AB) / np.dot(AB, AB)
    P_proj = A + t * AB
    return P_proj.astype(int)

def generate_rectangle_v2(approx, imag, center_bbox, crop_box):
    """
    Sinh ra hình chữ nhật tạm từ các góc của đa giác gần với tâm bbox => đánh giá hình chữ nhật đó dựa vào tiêu chí IoU, diện tích
    """
    crop_top, crop_right, crop_bottom, crop_left = crop_box
    #Tìm góc của đa giác có khoảng cách gần với tâm của bbox rồi xếp theo thứ tự từ nhỏ đến lớn => rồi xếp theo tứ tự góc của đa giác
    approx_points = [pt[0] for pt in approx]
    # print("approx_points: ", approx_points)
    distance = [np.linalg.norm(np.asarray(pt) - np.asarray(center_bbox)) for pt in approx_points]

    sorted_inliers = np.argsort(distance)[:4]
    selected_set = set(sorted_inliers.tolist())

    #Xếp theo đúng thứ tự contour
    list_top_approx = [approx_points[i] for i in range(len(approx_points)) if i in selected_set]
    print("list_top_approx: ", list_top_approx)                         
    print("list_top_approx_shape: ", np.asarray(list_top_approx).shape)
    print(list_top_approx[1][0])

    for i in range(len(list_top_approx)):
        cv2.circle(imag, list_top_approx[i], 4, (255, 255, 0), -1)

    list_corner_rectangle = []
    print("crop_bbox: ", crop_box)

    
    for pt1, pt2 in combinations(list_top_approx, 2):
        mid_point = ((np.asarray(pt1) + np.asarray(pt2))/2).astype(float)
        flag_midpoint_in_polygon = cv2.pointPolygonTest(np.array(approx, dtype=np.float32), mid_point, False) > 0 #nằm ngoài, không nằm trên cạnh

        if flag_midpoint_in_polygon:
            # cv2.line(imag, pt1, pt2, (0, 255,0), 3)
            list_temp = exclude_points_list(list_top_approx, pt1, pt2)
            # print('pt1: ', pt1)
            # print("pt2: ", pt2)
            # print("list_temp: ", list_temp)
            if any(crop_box):
                if ((pt1[0] > pt2[0]) and (crop_bottom or crop_top)) or ((pt1[1] > pt2[1]) and (crop_left or crop_right)): #đảm bảo vecto tạo bởi pt1, pt2 đi từ trái => phải
                    pt_temp = pt2
                    pt2 = pt1
                    pt1 = pt_temp

                for pt_temp in list_temp:
                    pt_temp_side = (pt2[0] - pt1[0])*(pt_temp[1] - pt1[1]) - (pt2[1] - pt1[1])*(pt_temp[0] - pt1[0])  #tích có hướng
                    print("pt_temp_side: ", pt_temp_side)

                    if (pt_temp_side < 0 and crop_bottom) or (pt_temp_side > 0 and crop_top) or (pt_temp_side > 0 and crop_right) or (pt_temp_side < 0 and crop_left):   #nằm trái vecto đường chéo tạo bởi pt1,pt2
                        print("pt_temp: ", pt_temp)
                        print(f"pt1 = {pt1}, pt2 = {pt2}")
                    
                        pt_opposite = 2*mid_point.astype(int) - pt_temp
                        print("pt_opposite = ", pt_opposite)
                        print()

                        # cv2.circle(imag, (pt_opposite[0], pt_opposite[1]), 8, (0, 0, 255), -1)

                        list_corner_rectangle.append((pt1, pt_temp, pt2, pt_opposite))

            else:
                for pt_temp in list_temp:
                    pt_opposite = 2*mid_point.astype(int) - pt_temp
                    list_corner_rectangle.append((pt1, pt_temp, pt2, pt_opposite))


    # return list_corner_rectangle
    
 
    approx1 = approx.copy()
    approx1_points = [pt[0] for pt in approx1]

    approx1_points = np.array(approx1_points)
    x_vals = approx1_points[:, 0]
    y_vals = approx1_points[:, 1]

    x_max = np.max(x_vals)
    y_max = np.max(y_vals)

    threshold = 30  #pixel

    #tìm point sát biên bị crop

    top_edge_points =[]
    right_edge_points = []
    bottom_edge_points = []
    left_edge_points = []
    if crop_top:
        top_edge_points = [pt for pt in approx_points if pt[1] <= threshold]
        # print("top_edge_points: ", top_edge_points)
        if len(top_edge_points) <= 1:
            crop_top = False
        else:
            top_edge_points = sorted(top_edge_points, key = lambda pt:pt[0], reverse=False)  #xếp theo x tăng dần
    
    if crop_right:
        right_edge_points = [pt for pt in approx_points if abs(pt[0] - x_max) <= threshold]
        # print("right_edge_points: ", right_edge_points)
        if len(right_edge_points) <= 1:
            crop_right = False
        else:
            right_edge_points = sorted(right_edge_points, key = lambda pt:pt[1], reverse= False)
    
    if crop_bottom:
        bottom_edge_points = [pt for pt in approx_points if abs(pt[1] - y_max) <= threshold]
        # print("bottom_edge_points: ", bottom_edge_points)
        if len(bottom_edge_points) <= 1:
            crop_bottom = False
        else:
            bottom_edge_points = sorted(bottom_edge_points, key = lambda pt:pt[0], reverse= True)

    if crop_left:
        left_edge_points = [pt for pt in approx_points if pt[0] <= threshold]
        # print("left_edge_points: ", left_edge_points)
        if len(left_edge_points) <= 1:
            crop_left = False
        else:
            left_edge_points = sorted(left_edge_points, key = lambda pt:pt[1], reverse = True)\
            
    crop_box = [crop_top, crop_right, crop_bottom, crop_left]
    print("crop_box: ", crop_box)


    #Trường hợp bị crop ở 1 biên
    if crop_box.count(True) in [1]: 
        if crop_top: 
            edge_points = top_edge_points
        elif crop_bottom:
            edge_points = bottom_edge_points
        elif crop_left:
            edge_points = left_edge_points
        elif crop_right:
            edge_points = right_edge_points

        print("edge_points: ", edge_points)

        #lấy point gần gốc tọa độ   

        if np.linalg.norm(edge_points[0]) > np.linalg.norm(edge_points[1]):
            idx = np.where((approx_points == edge_points[1]).all(axis=1))[0][0]
        else:
            idx = np.where((approx_points == edge_points[0]).all(axis=1))[0][0]

        area = cv2.contourArea(approx, oriented=True)

        if crop_bottom or crop_left: 
            area = -area
            
        #sắp xếp lại thứ tự point approx bắt đầu từ point[idx]
        list_tmp = []
        approx_points_with_idx = []

        if area < 0: #thứ tự point trong approx ngược chiều kim đồng hồ
            for i in range(len(approx_points)):
                list_tmp.append(approx_points[(i+idx)%len(approx_points)])

        else: #thứ tự point trong approx theo chiều kim đồng hồ
            for i in range(len(approx_points)):
                # print("idx: ", idx)
                # print("len(approx_points): ", len(approx_points))
                # print("idx_result: ", ((idx+len(approx_points)) - i)%len(approx_points))
                list_tmp.append(approx_points[((idx+len(approx_points)) - i)%len(approx_points)])

        approx_points_with_idx.append(list_tmp)
        approx_points_with_idx.append(list_tmp[::-1])

        print()
        print("area: ", area)
        print("approx_points_with_idx: ", approx_points_with_idx)

        points_rect_tmp =[]
        # Tìm các đỉnh của mặt box hình chữ nhật ước lượng
        
        for list_pt in approx_points_with_idx:
            list_tmp = []
            i0 = 0
            i1 = 1
            i2 = 2
            while True:
                pt0 = list_pt[i0]
                pt1 = list_pt[i1]
                angle_tmp = 0
                vec1 = np.asarray(pt0) - np.asarray(pt1)

                for j in range(len(list_pt) - i2):
                    # print(f"i2 = {i2},   j = {j}")
                    pt2 = list_pt[i2+j]
                    vec2 = np.asarray(pt2) - np.asarray(pt1)
                    # print()
                    # print("pt2: ", pt2)
                    # print("angle_between_vectors(vec1, vec2) = ", angle_between_vectors(vec1, vec2))
                    angle_cal = angle_between_vectors(vec1, vec2)
                    # print("np.abs(90- np.abs(90 - angle_cal)) = ", np.abs(90- np.abs(90 - angle_cal)))

                    if np.abs(90- np.abs(90 - angle_cal)) > angle_tmp:   #chuyển từ giá trị bé sang so sánh giá trị lớn nhất để lọc lấy góc gần 90 độ
                        pt_tmp = list_pt[i2+j]
                        angle_tmp = np.abs(90- np.abs(90 - angle_cal)) 
                        idx_j = j
                        # i2 += j
                        
                if np.abs(90 - angle_tmp) <=10:
                    if i0 == 0:
                        list_tmp.append(pt0)
                        list_tmp.append(pt1)
                        list_tmp.append(pt_tmp)

                    else:
                        list_tmp.append(pt_tmp)
                    
                    i2 += idx_j
                    i0 = i1
                    i1 = i2
                    i2 += 1
    
                    if i2 == len(list_pt):
                  
                        if (len(list_tmp) == 4):
                        
                            if np.linalg.norm(np.asarray(list_tmp[0]) - np.asarray(list_tmp[2])) < np.linalg.norm(np.asarray(list_tmp[1]) - np.asarray(list_tmp[3])):
                                mid_point = ((np.asarray(list_tmp[1]) + np.asarray(list_tmp[3]))/2).astype(int)
                                point_revised = 2*mid_point - np.asarray(list_tmp[2])
                                list_tmp[0] = point_revised
                                # print("flag ==== ", 1)
                            else:
                                mid_point = np.asarray(list_tmp[0]) + np.asarray(list_tmp[2])
                                point_revised = 2*mid_point - np.asarray(list_tmp[1])
                                list_tmp[0] = point_revised
                                # print("flag ==== ", 2)    
                            # print("list_tmp  in 4: ", list_tmp)

                        elif (len(list_tmp) == 3):
                            mid_point = np.asarray(list_tmp[0]) + np.asarray(list_tmp[2])
                            point_revised = 2*mid_point - np.asarray(list_tmp[1])
                            list_tmp.append(point_revised) 
                        
                        elif (len(list_tmp) == 5):
                            # print("before list_tmp in 5: ", list_tmp)
                            point_tmp = compute_intersection(list_tmp[1], list_tmp[0], list_tmp[3], list_tmp[4])
                            list_tmp = list_tmp[1:-1] #bỏ point đầu cuối
                            # list_tmp[3] = point_tmp
                            list_tmp.append(point_tmp)
                            # print("list_tmp  in 5: ", list_tmp)


                        points_rect_tmp.append(list_tmp)
                        break

                else:
                    i1 +=1
                    i2 = i1 + 1

                # print("pt0 = ", pt0)
                # print("pt1 = ", pt1)
                # print("pt2 = ", pt_tmp)
                if (i2 >= len(list_pt) ) or i1 >= len(list_pt) :
                    break

        
        print()
        print("points_rect_tmp: ", points_rect_tmp)
        print()

        # for pt in points_rect_tmp[0]:
        #     cv2.circle(imag, (pt[0], pt[1]), 8, (0, 0, 255), -1)
        if len(points_rect_tmp) > 0:
            list_corner_rectangle.append(points_rect_tmp[0])

            if len(points_rect_tmp) == 2: 
                list_corner_rectangle.append(points_rect_tmp[1])
    
    #trường hợp 2 crop 2 biên
    if crop_box.count(True) == 2:
        group_edge_points =[]
        group_edge_points.append(top_edge_points)
        group_edge_points.append(right_edge_points)
        group_edge_points.append(bottom_edge_points)
        group_edge_points.append(left_edge_points)

        edge_points = []
        for i in range(len(crop_box)):
            if crop_box[i]:
                edge_points.append(group_edge_points[i][0])
                edge_points.append(group_edge_points[i][1])
        
        # print(f"crop_box.count(True) = {crop_box.count(True)}")
        # print(f"edge_points: ", edge_points)
        # print("edge_points[0]: ", edge_points[0])
        # print("edge_points[-1]: ", edge_points[-1])

        area = cv2.contourArea(approx, oriented=True)   #cùng chiều kim đồng hồ khi aera > 0 và oriented=True

        if area > 0: #nếu cùng chiều kim đồng hồ => xếp lại ngược chiều kim đồng hồ
            approx_points = approx_points[::-1]
        
        idx_start = np.where((approx_points == edge_points[0]).all(axis=1))[0][0]
        idx_end = np.where((approx_points == edge_points[-1]).all(axis =1))[0][0]

        # print("approx_points: ", approx_points)
        # print(f"idx_start = {idx_start}, idx_end = {idx_end}")
        # print(f"point_start = {approx_points[idx_start]}")
        # print(f"point_end = {approx_points[idx_end]}")

        list_tmp = []
        approx_points_with_idx = []

        for i in range(len(approx_points)):
            list_tmp.append(approx_points[(i+idx_start)%len(approx_points)])

            if (i+idx_start)%len(approx_points) == idx_end:
                print("list_tmp: ", list_tmp)
                break
        approx_points_with_idx.append(list_tmp)
        approx_points_with_idx.append(list_tmp[::-1])

        points_rect_tmp =[]
        # Tìm các đỉnh của mặt box hình chữ nhật ước lượng
        
        for list_pt in approx_points_with_idx:
            list_tmp = []
            i0 = 0
            i1 = 1
            i2 = 2
            while True:
                pt0 = list_pt[i0]
                pt1 = list_pt[i1]
                angle_tmp = 0
                vec1 = np.asarray(pt0) - np.asarray(pt1)

                for j in range(len(list_pt) - i2):
                    pt2 = list_pt[i2+j]
                    vec2 = np.asarray(pt2) - np.asarray(pt1)
                    # print()
                    # print("pt2: ", pt2)
                    # print("angle_between_vectors(vec1, vec2) = ", angle_between_vectors(vec1, vec2))
                    angle_cal = angle_between_vectors(vec1, vec2)
                    # print("np.abs(90- np.abs(90 - angle_cal)) = ", np.abs(90- np.abs(90 - angle_cal)))

                    if np.abs(90- np.abs(90 - angle_cal)) > angle_tmp:   #chuyển từ giá trị bé sang so sánh giá trị lớn nhất để lọc lấy góc gần 90 độ
                        pt_tmp = list_pt[i2+j]
                        angle_tmp = np.abs(90- np.abs(90 - angle_cal)) 
                        idx_j = j
                        # i2 += j
                        
                if np.abs(90 - angle_tmp) <=10:
                    if i0 == 0:
                        list_tmp.append(pt0)
                        list_tmp.append(pt1)
                        list_tmp.append(pt_tmp)

                    else:
                        list_tmp.append(pt_tmp)
                    
                    i2 += idx_j
                    i0 = i1
                    i1 = i2
                    i2 += 1
    
                    if i2 == len(list_pt):
                  
                        if (len(list_tmp) == 4):
                            list_tmp[0] = orthogonal_projection(edge_points[1], list_tmp[1], list_tmp[0])
                            list_tmp[3] = orthogonal_projection(edge_points[1], list_tmp[2], list_tmp[3])

                        points_rect_tmp.append(list_tmp)
                        # print("points_rect_tmp: ", points_rect_tmp)
                        break

                else:
                    i1 +=1
                    i2 = i1 + 1

                # print("pt0 = ", pt0)
                # print("pt1 = ", pt1)
                # print("pt2 = ", pt_tmp)
                if (i2 >= len(list_pt) ) or i1 >= len(list_pt) :
                    break

        
        print()
        print("points_rect_tmp: ", points_rect_tmp)
        print()

        # for pt in points_rect_tmp[0]:
        #     cv2.circle(imag, (pt[0], pt[1]), 8, (0, 0, 255), -1)
        if len(points_rect_tmp) > 0:
            list_corner_rectangle.append(points_rect_tmp[0])

            if len(points_rect_tmp) == 2: 
                list_corner_rectangle.append(points_rect_tmp[1])

            
        
    # print(f"crop_box.count(True) = {crop_box.count(True)}")

    return list_corner_rectangle




def check_rectangle_condition(approx, center_bbox, imag, crop_box):

    R_bbox = np.linalg.norm(center_bbox)
    R_bbox = R_bbox.astype(int)
    list_angle_rectangle = []

    # if len(approx) == 4:
    #     return center_bbox, [pt[0] for pt in approx], True
    
    for d in range(30, R_bbox + 50, 30):
        list_temp = []
        for i in range(len(approx)):
            vector_R_check = np.array(approx[i][0]) - np.array(center_bbox)
            R_check = np.linalg.norm(vector_R_check)

            delta = np.abs(d - R_check)
            
            if(np.abs(d - R_check) <= 30):
                list_temp.append(approx[i][0])

        cv2.circle(imag, (center_bbox[0], center_bbox[1]), d, (0, 0, 255), 1)
        
        if len(list_temp) > 2:
            list_angle_rectangle.append(list_temp)

    print("list_angle_rectangle: ", list_angle_rectangle)

    list_midpoint = []
    for i in range(len(list_angle_rectangle)):
        count = 0
        pts = list_angle_rectangle[i]
        list_temp_midpoint = []
        for triplet in combinations(pts, 2):
            A, B = triplet
            mid_point = (np.array(A) + np.array(B))/2
            if(np.linalg.norm(mid_point - center_bbox) < 50):
                # cv2.line(imag, A, B, (0, 255, 0), 2) 

                list_temp_midpoint.append((A, B))
                
                count +=1

        list_midpoint.append(list_temp_midpoint)


    print('list_temp_midpoint: ', list_midpoint)

    list_corner_rectangle = []

    for idx, group in enumerate(list_midpoint):
        print(f"Group index: {idx}")
        count = 0
        # list_corner_rectangle_temp = []

        for A, B in group:
            print("A:", A)
            print("B:", B)
            count +=1
            print("count = ", count)

            list_temp = exclude_points_list(list_angle_rectangle[idx], A, B)
            print(list_temp)
            

            for pt in list_temp:
                # print("pt: ", pt) 
                # print("center_xy: ",center_xy)
                center_bbox = np.array(center_bbox)
                pt_opposite = 2*center_bbox - pt #tính điểm đối xứng qua tâm
                print(pt_opposite)
                cv2.circle(imag, (pt_opposite[0], pt_opposite[1]), 8, (0, 0, 255), -1)
                list_corner_rectangle.append((A, pt, B, pt_opposite ))
            print()


    flag_center_box = False
    # print("list_corner_rectangle: ", list_corner_rectangle)
    print("len(list_corner_rectangle) = ", len(list_corner_rectangle))

    print("any(crop_box): ", any(crop_box))
    if any(crop_box) or len(list_corner_rectangle) == 0:
        print("list_corner_rectangle is empty, tâm bị lệch so với box thật")
        # list_corner_rectangle = generate_candidate_rectangles(approx, imag)
        list_corner_rectangle = generate_rectangle_v2(approx, imag, center_bbox, crop_box)
        print("list_corner_rectangle: ", list_corner_rectangle)
        flag_center_box = True
    else:
        print("list_corner_rectangle: ", list_corner_rectangle)
        # center_bbox = [0, 0]
        # best_rect = []
        # return center_bbox, best_rect, False
    
    image_shape = imag.shape[:2]
    best_ratio, best_rect, center_box_estimate = find_best_rectangle(list_corner_rectangle, approx, image_shape)
    output = imag.copy()
    cv2.polylines(output, [approx.reshape(-1, 1, 2)], True, (0, 255, 0), 2)
    if best_rect is not None:
        cv2.polylines(output, [np.array(best_rect).reshape(-1, 1, 2)], True, (0, 0, 255), 2)
        print(f"Best rectangle inside ratio: {best_ratio:.2f}")


    if flag_center_box:
        center_bbox = center_box_estimate

    print("center_box: ", center_bbox)
    cv2.imshow("Find_box_face_contour", output)

    return center_bbox, best_rect, True

def angle_with_horizontal(vec):  #so với phương ngang của ảnh, hệ tục tọa độ ảnh: y hướng xuống
    theta_rad = np.arctan2(-vec[1], vec[0])
    theta_deg = np.degrees(theta_rad)
    if theta_deg < 0:
        theta_deg += 180
    
    return theta_deg

def cal_angle_box(best_rect):

    vec11 = np.asarray(best_rect[1]) - np.asarray(best_rect[0])
    vec12 = np.asarray(best_rect[2]) - np.asarray(best_rect[3])
    vec21 = np.asarray(best_rect[1]) - np.asarray(best_rect[2])
    vec22 = np.asarray(best_rect[3]) - np.asarray(best_rect[0])

    avg_vec1 = float((np.linalg.norm(vec11) + np.linalg.norm(vec12))/2)
    avg_vec2 = float((np.linalg.norm(vec21) + np.linalg.norm(vec22))/2)

    if avg_vec1 > avg_vec2:
        return (angle_with_horizontal(vec11) + angle_with_horizontal(vec12))/2
    else:
        return (angle_with_horizontal(vec21) + angle_with_horizontal(vec22))/2





#---------------------------------------------------------------------------------------------


def draw_top_surface_boundary(top_surface_points, center_xyz, img_color_L, detections, crop_bbox ,scale=50):

    """
    Hiển thị point cloud `top_surface_points` và vẽ polygon boundary ước lượng từ mặt phẳng,
    nối center_xyz đến các góc polygon, đồng thời vẽ rõ center_xyz trong không gian 3D.
    """

    points_np = np.asarray(top_surface_points.points)
    points_xy = points_np[:, :2]
    center_xy = center_xyz[:2]

    # === Shift về dương để tạo ảnh nhị phân ===
    min_xy = np.min(points_xy, axis=0)
    points_xy_shifted = points_xy - min_xy 
    center_xy_shifted = center_xy - min_xy 

    points_xy_scaled = (points_xy_shifted * scale).astype(np.int32)
    center_uv = (center_xy_shifted * scale).astype(np.int32)

    print("center_xy = ", center_xy)
    print("center_uv = ", center_uv)

    # === Tạo canvas ảnh nhị phân ===
    canvas_size = np.max(points_xy_scaled, axis=0) + 100
    canvas = np.zeros((canvas_size[1], canvas_size[0]), dtype=np.uint8)
    for pt in points_xy_scaled:
        x, y = pt
        if 2 <= x < canvas.shape[1]-2 and 2 <= y < canvas.shape[0]-2:
            canvas[y-2:y+3, x-2:x+3] = 255


    # === Morphology để làm mượt biên và contour ===
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))
    canvas_smooth = cv2.morphologyEx(canvas, cv2.MORPH_CLOSE, kernel, iterations=2)
    canvas_smooth = cv2.morphologyEx(canvas_smooth, cv2.MORPH_OPEN, kernel, iterations=5)
    # canvas_smooth = cv2.erode(canvas_smooth, kernel, iterations=10)
    # canvas_smooth = cv2.dilate(canvas_smooth, kernel, iterations= 10)


    ys, xs = np.where(canvas_smooth > 0)  # Tìm các pixel có giá trị khác 0
    min_x = np.min(xs)
    min_y = np.min(ys)
    canvas_smooth = canvas_smooth[min_y:, min_x:]


    # canvas_smooth = cv2.morphologyEx(canvas_smooth, cv2.MORPH_OPEN, kernel, iterations=20)
    cv2.imshow("Face_box_2D_raw", canvas_smooth)
    # canvas_smooth = cv2.cvtColor(canvas_smooth, cv2.COLOR_GRAY2BGR)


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
    # canvas_copy = canvas_final.copy()

    cv2.drawContours(canvas_final, [approx], -1, 255, thickness=-1)  # fill


    # path_folder = "./imag/calib_cam2robot"
            
    # image_nameL = f"{path_folder}/img_shape_topbox.jpg"
    # cv2.imwrite(image_nameL, canvas)
    # print(f'Lưu ảnh thành công tại {image_nameL}')

    center_xy, best_rect, flag_check = check_rectangle_condition(approx, center_uv, canvas_final, crop_bbox)
    if flag_check:
        angle_box = cal_angle_box(best_rect)
        # angle_box =0
        print('angle_box: ', angle_box)
        display_pose_box_2d(img_color_L, canvas_smooth, best_rect)
    else:
        print("không tìm thấy box hợp lệ")

    # cv2.imshow("canvas_final", canvas_final)
    # cv2.imshow('canvas', canvas)
    cv2.waitKey(0)



    polygon_pts_pixel = approx[:, 0, :]  # (N, 2)
    polygon_pts_shifted = polygon_pts_pixel / scale
    polygon_pts_2d = polygon_pts_shifted + min_xy

    center_2d_shifted = center_xy / scale + min_xy

    # Giả sử mặt phẳng của polygon nằm ở Z = avg_z

    # === Dựng polygon 3D ===
    avg_z = np.mean(points_np[:, 2])
    polygon_pts_3d = np.hstack([polygon_pts_2d, avg_z * np.ones((len(polygon_pts_2d), 1))])
    lines = [[i, (i + 1) % len(polygon_pts_3d)] for i in range(len(polygon_pts_3d))]

    center_xyz = np.array([center_2d_shifted[0], center_2d_shifted[1], avg_z])
    print("center_xyz: ", center_xyz)

    # line_set = o3d.geometry.LineSet(
    #     points=o3d.utility.Vector3dVector(polygon_pts_3d),
    #     lines=o3d.utility.Vector2iVector(lines),
    # )
    # line_set.paint_uniform_color([0, 0, 1])  # Xanh

    # # === Nối center đến các góc polygon ===
    # extra_points = [center_xyz] + list(polygon_pts_3d)
    # extra_lines = [[0, i+1] for i in range(len(polygon_pts_3d))]
    # line_center_to_corners = o3d.geometry.LineSet(
    #     points=o3d.utility.Vector3dVector(extra_points),
    #     lines=o3d.utility.Vector2iVector(extra_lines),
    # )
    # line_center_to_corners.paint_uniform_color([1, 0, 0])  # Đỏ

    # # === Hiển thị sphere ở trung điểm để giả lập nhãn text ===
    # text_spheres = []
    # for i, pt in enumerate(polygon_pts_3d):
    #     dist = np.linalg.norm(pt[:2] - center_xy)
    #     midpoint = (pt + center_xyz) / 2
    #     sphere = o3d.geometry.TriangleMesh.create_sphere(radius=0.3)
    #     sphere.translate(midpoint)
    #     sphere.paint_uniform_color([1, 0, 0])
    #     text_spheres.append(sphere)
    #     # print(f"Corner {i}: ({pt[0]:.2f}, {pt[1]:.2f}) --> Distance: {dist:.2f} cm")

    # # === Tạo sphere làm nổi bật center_xyz ===
    # center_marker = o3d.geometry.TriangleMesh.create_sphere(radius=0.8)
    # center_marker.translate(center_xyz)
    # center_marker.paint_uniform_color([1, 1, 0])  # Vàng

    # # === Hiển thị top_surface_points gốc ===
    # pcd = o3d.geometry.PointCloud()
    # pcd.points = o3d.utility.Vector3dVector(points_np)
    # pcd.paint_uniform_color([0.6, 0.6, 0.6])  # Xám nhạt

    # # === Gộp và hiển thị tất cả ===
    # o3d.visualization.draw_geometries([
    #     pcd,
    #     line_set,
    #     line_center_to_corners,
    #     center_marker
    # ])

    return center_xyz, angle_box

def filter_by_roi(points_xyz, center_xyz, radius=15):
    dx = points_xyz[:, 0] - center_xyz[0]
    dy = points_xyz[:, 1] - center_xyz[1]
    dist = np.sqrt(dx**2 + dy**2)
    return points_xyz[dist < radius]

def extract_top_surface(points_xyz, percentile=10):
    """
    Trích xuất phần 'mặt trên' gần camera nhất theo trục Z.

    Parameters:
        points_xyz (ndarray): Mảng numpy Nx3 (X, Y, Z).
        percentile (float): Phần trăm điểm gần nhất theo Z (mặc định 10%).

    Returns:
        ndarray: Tập điểm được lọc giữ lại.
    """
    Zs = points_xyz[:, 2]  # Lấy toàn bộ tọa độ Z
    k = int((percentile / 100.0) * len(Zs))  # số lượng điểm cần giữ
    if k < 1:  # đảm bảo không bị rỗng
        return points_xyz.copy()
    
    # Dùng argpartition để nhanh hơn so với np.percentile()
    idx = np.argpartition(Zs, k)[:k]
    top_points = points_xyz[idx]
    return top_points


from sklearn.cluster import DBSCAN
def fit_plane_ransac_visual(points_xyz, center_xyz, dist_thresh=0.6, max_iter=2000):
    # Lọc lấy mặt trên trước khi RANSAC
    Zs = points_xyz[:, 2]


    Z_center = center_xyz[2]
    z_eps = 1  # cho phép ±3 cm quanh mặt top
    filtered_points = points_xyz[np.abs(Zs - Z_center) < z_eps]


    # Tạo point cloud từ toàn bộ điểm

    pcd_all = o3d.geometry.PointCloud()
    pcd_all.points = o3d.utility.Vector3dVector(filtered_points)
    pcd_all.paint_uniform_color([0.8, 0.8, 0.8])  # xám nhạt

    # RANSAC
    plane_model, inliers = pcd_all.segment_plane(distance_threshold=dist_thresh, # đơn vị cm
                                                 ransac_n=3,
                                                 num_iterations=max_iter)
    [a, b, c, d] = plane_model

    # Tạo point cloud chỉ gồm mặt phẳng
    inlier_cloud = pcd_all.select_by_index(inliers)
    inlier_cloud.paint_uniform_color([1.0, 0.0, 0.0])  # đỏ

    # Tạo point cloud outlier (phần còn lại)
    outlier_cloud = pcd_all.select_by_index(inliers, invert=True)
    outlier_cloud.paint_uniform_color([0.8, 0.8, 0.8])  # xám

    return inlier_cloud, outlier_cloud, plane_model

def visualize_plane_and_points(inlier_cloud, outlier_cloud, plane_model): #Hàm hiển thị:
    # Tạo mặt phẳng chứa inliers
    center = np.mean(np.asarray(inlier_cloud.points), axis=0)
    plane_mesh = create_plane_mesh(plane_model, center, size=10)  # size theo cm 
    o3d.visualization.draw_geometries([inlier_cloud, outlier_cloud])




def show_pointcloud(points):
    # Tạo đối tượng PointCloud từ mảng điểm
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points)
    
    # Đảo trục Z nếu cần
    points_flipped = points.copy()
    points_flipped[:, 2] *= -1
    pcd.points = o3d.utility.Vector3dVector(points_flipped)

    # Hiển thị
    o3d.visualization.draw_geometries([pcd])



if __name__ == "__main__":
    path_imagL = "./imag/calib_cam2robot/test_detect_pose_box/image9L.jpg"
    path_imagR = "./imag/calib_cam2robot/test_detect_pose_box/image9R.jpg"

    imagL = cv2.imread(path_imagL)
    imagR = cv2.imread(path_imagR)

    cal_disparity(imagL, imagR)