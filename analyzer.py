import socket
import cv2
import numpy as np
import time

# Cấu hình kết nối mạng
UDP_IP = "0.0.0.0"
UDP_PORT = 12345

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind((UDP_IP, UDP_PORT))

# Các biến phục vụ tính toán FPS và Băng thông
fps_start_time = time.time()
fps_counter = 0
current_fps = 0
frame_count = 0
data_size_per_second = 0
current_bandwidth_kbps = 0

# Hạt nhân siêu sắc nét (Laplacian Extreme Sharpening)
sharp_kernel = np.array([
    [-1, -1, -1],
    [-1,  9, -1],
    [-1, -1, -1]
])

print(f"Server đang lắng nghe luồng ảnh từ ESP32-CAM tại cổng {UDP_PORT}...")
print("Nhấn phím 'q' tại cửa sổ ảnh để thoát.")

while True:
    try:
        # 1. Nhận gói tin ảnh UDP thô từ ESP32
        data, addr = sock.recvfrom(65535)
        packet_len = len(data)
        
        # Đếm tổng số frame nhận được và cộng dồn dung lượng gói tin
        frame_count += 1
        fps_counter += 1
        data_size_per_second += packet_len
        
        # 2. Giải mã khung hình JPEG sang RGB
        nparr = np.frombuffer(data, np.uint8)
        img_orig = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
        
        if img_orig is None:
            continue
            
        # Lấy thông số chi tiết của video thô
        height, width, channels = img_orig.shape
        
        # 3. Tính toán FPS và Băng thông (Cập nhật sau mỗi 1 giây)
        time_elapsed = time.time() - fps_start_time
        if time_elapsed >= 1.0:
            current_fps = fps_counter / time_elapsed
            current_bandwidth_kbps = (data_size_per_second * 8) / (1024 * time_elapsed) # Kbps
            
            # Reset bộ đếm chu kỳ mới
            fps_counter = 0
            data_size_per_second = 0
            fps_start_time = time.time()
            
        # 4. Áp dụng luồng thuật toán lọc sắc nét (Pipeline DSP)
        img_sharp = cv2.filter2D(img_orig, -1, sharp_kernel)
        img_filtered = cv2.bilateralFilter(img_sharp, d=5, sigmaColor=25, sigmaSpace=25)
        
        # 5. GHI THÔNG SỐ CHI TIẾT LÊN KHUNG HÌNH (TEXT OVERLAY)
        # Tạo thanh trạng thái nền đen phía dưới để text hiển thị rõ ràng nhất
        status_bar = np.zeros((75, width * 2, 3), dtype=np.uint8)
        
        # Ghép hai ảnh Gốc và Sau Lọc song song theo chiều ngang (Side-by-Side)
        combined_view = np.hstack((img_orig, img_filtered))
        
        # Định nghĩa chuỗi thông tin chi tiết
        line_1 = f"FRAME: #{frame_count} | RES: {width}x{height} (QVGA) | CODEC: JPEG"
        line_2 = f"REAL-TIME FPS: {current_fps:.2f} Hz | RECV PACKET: {packet_len} Bytes"
        line_3 = f"BANDWIDTH: {current_bandwidth_kbps:.2f} Kbps | FORMAT: RGB24"
        
        # Vẽ văn bản thông số lên thanh trạng thái bằng font Hershey
        cv2.putText(status_bar, line_1, (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
        cv2.putText(status_bar, line_2, (10, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1, cv2.LINE_AA)
        cv2.putText(status_bar, line_3, (10, 64), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1, cv2.LINE_AA)
        
        # Đính tiêu đề nhãn trực tiếp lên hai phần ảnh để dễ so sánh
        cv2.putText(combined_view, "ORIGINAL CAM 1", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 2, cv2.LINE_AA)
        cv2.putText(combined_view, "EXTREME SHARPEN CAM 2", (width + 10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 0), 2, cv2.LINE_AA)
        
        # Ghép thanh trạng thái vào khối màn hình chính
        final_display = np.vstack((combined_view, status_bar))
        
        # 6. Render giao diện trực quan ra màn hình Ubuntu
        cv2.imshow("ESP32-CAM DSP Real-time Dashboard", final_display)
        
        # Bắt phím tắt thoát nhanh chương trình
        if cv2.waitKey(1) & 0xFF == ord('q'):
            break
            
    except Exception as e:
        print(f"Lỗi hệ thống: {e}")
        break

sock.close()
cv2.destroyAllWindows()
print("Đã đóng chương trình phân tích dữ liệu.")