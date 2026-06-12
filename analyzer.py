import socket
import cv2
import numpy as np
import pygame
import sys

# ====================================================================
# CẤU HÌNH MẠNG TRUNG GIAN ĐỒNG BỘ THEO ESP32-CAM
# ====================================================================
UDP_IP = "0.0.0.0"       
UDP_PORT = 3333          
BUF_SIZE = 65535         
# ====================================================================

# Kích thước hiển thị Dashboard VGA tiêu chuẩn cho đồ án
CAM1_W, CAM1_H = 640, 480   # CAM 1 (Trái) - Hiện thị chớp lỗi thực tế
CAM2_W, CAM2_H = 640, 480   # CAM 2 (Phải) - Giấu lỗi liên khung mượt mà

WIN_WIDTH = CAM1_W + CAM2_W  # 1280 px
WIN_HEIGHT = CAM2_H          # 480 px

class StreamDashboard:
    def __init__(self):
        pygame.init()
        self.screen = pygame.display.set_mode((WIN_WIDTH, WIN_HEIGHT))
        pygame.display.set_caption("ESP32-CAM REAL HARDWARE ERROR CONCEALMENT (NO SIMULATION)")
        self.clock = pygame.time.Clock()

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((UDP_IP, UDP_PORT))
        self.sock.setblocking(False) 

        # Khởi tạo bộ đệm lưu trữ khung hình cũ hoàn chỉnh (Phục vụ Temporal Giấu lỗi)
        self.prev_frame_vga = np.zeros((CAM2_H, CAM2_W, 3), dtype=np.uint8)

        # Khởi tạo sẵn bề mặt đen tĩnh làm mốc đối chứng lỗi cho CAM 1
        self.surf_spatial_blank = pygame.Surface((CAM1_W, CAM1_H))
        self.surf_spatial_blank.fill((0, 0, 0))

        # Bộ đệm hiển thị ban đầu
        self.surf_cam1 = pygame.Surface((CAM1_W, CAM1_H))
        self.surf_cam2 = pygame.Surface((CAM2_W, CAM2_H))

    def process_cam2_pipeline_optimized(self, src_original):
        """
        CAM 2: Pipeline xử lý hình ảnh nâng cao, khử răng cưa và chống lóa bóng.
        """
        if src_original is None:
            return None

        # --- BƯỚC 1: NÉN DẢI SÁNG (Chống chói và lóa vùng sáng gắt) ---
        ycrcb = cv2.cvtColor(src_original, cv2.COLOR_BGR2YCrCb)
        y_channel, cr, cb = cv2.split(ycrcb)

        y_floating = y_channel.astype(np.float32) / 255.0
        gamma_corrected = np.power(y_floating, 1.25) * 255.0  
        y_channel_compressed = np.clip(gamma_corrected, 0, 230).astype(np.uint8) 

        ycrcb_compressed = cv2.merge([y_channel_compressed, cr, cb])
        src_safe = cv2.cvtColor(ycrcb_compressed, cv2.COLOR_YCrCb2BGR)

        # --- BƯỚC 2: NỘI SUY CUBIC ĐỂ CHUYỂN KHỐI MÀU MỊN ---
        scaled_vga = cv2.resize(src_safe, (CAM2_W, CAM2_H), interpolation=cv2.INTER_CUBIC)

        # --- BƯỚC 3: UNSHARP MASK TĂNG NÉT BIÊN KHỐI TỰ NHIÊN ---
        gaussian_blur = cv2.GaussianBlur(scaled_vga, (5, 5), 1.2)
        sharp_output = cv2.addWeighted(scaled_vga, 1.4, gaussian_blur, -0.4, 0)

        # --- BƯỚC 4: ANTI-ALIASING TRIỆT TIÊU Ô VUÔNG RĂNG CƯA MỜ ---
        smooth_sharp = cv2.GaussianBlur(sharp_output, (3, 3), 0.4)

        # --- BƯỚC 5: TRÍCH BIÊN THÔNG CAO KIỂM SOÁT ---
        kernel_high_pass = np.array([[-1, -1, -1],
                                     [-1,  8, -1], 
                                     [-1, -1, -1]], dtype=np.float32)
        high_pass_map = cv2.filter2D(src_safe, cv2.CV_32F, kernel_high_pass)
        high_pass_resized = cv2.resize(high_pass_map, (CAM2_W, CAM2_H), interpolation=cv2.INTER_CUBIC)
        high_pass_abs = cv2.convertScaleAbs(high_pass_resized)

        _, thresholded_mask = cv2.threshold(high_pass_abs, 22, 255, cv2.THRESH_TOZERO)
        refined_detail = cv2.normalize(thresholded_mask, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)

        # --- BƯỚC 6: HÒA TRỘN TỶ LỆ CÂN BẰNG ĐẦU RA ---
        final_output = cv2.addWeighted(smooth_sharp, 0.97, refined_detail, 0.03, 0)

        return final_output

    def run(self):
        running = True
        while running:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN and event.key == pygame.K_ESCAPE:
                    running = False

            # 1. ANTI-LAG: Xả sạch đệm mạng UDP để bắt gói mới nhất thời gian thực
            latest_data = None
            while True:
                try:
                    data, addr = self.sock.recvfrom(BUF_SIZE)
                    if data:
                        latest_data = data  
                except socket.error:
                    break 

            is_frame_decoded_successfully = False

            # 2. GIẢI MÃ DỮ LIỆU PHẦN CỨNG THỰC TẾ
            if latest_data is not None:
                np_arr = np.frombuffer(latest_data, dtype=np.uint8)
                # cv2.imdecode sẽ tự động trả về None nếu gói tin JPG bị khuyết/mất mẩu dữ liệu do Wi-Fi lag
                decoded_frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
                
                if decoded_frame is not None:
                    is_frame_decoded_successfully = True
                    
                    # --- CAM 1 (BÊN TRÁI): HIỂN THỊ THÔ GỐC ---
                    cam1_processed = cv2.resize(decoded_frame, (CAM1_W, CAM1_H), interpolation=cv2.INTER_NEAREST)
                    img1_rgb = cv2.cvtColor(cam1_processed, cv2.COLOR_BGR2RGB)
                    self.surf_cam1 = pygame.surfarray.make_surface(np.rot90(img1_rgb))

                    # --- CAM 2 (BÊN PHẢI): XỬ LÝ ĐA TẦNG NÂNG CAO ---
                    cam2_processed = self.process_cam2_pipeline_optimized(decoded_frame)
                    img2_rgb = cv2.cvtColor(cam2_processed, cv2.COLOR_BGR2RGB)
                    self.surf_cam2 = pygame.surfarray.make_surface(np.rot90(img2_rgb))

                    # Cập nhật khung hình VGA sạch này vào bộ nhớ quá khứ để làm kho cứu nguy mất gói
                    self.prev_frame_vga = cam2_processed.copy()

            # ========================================================
            # 3. KÍCH HOẠT ĐỐI CHỨNG GIẤU LỖI PHẦN CỨNG THỰC (HARDWARE ERROR CONCEALMENT)
            # ========================================================
            if not is_frame_decoded_successfully:
                # --- CAM 1 (BÊN TRÁI): KHÔNG GIẤU LỖI / SPATIAL BLANKING ---
                # Khi phần cứng bị mất gói thật, CAM 1 lập tức sập nguồn đen thui (gây ra tiếng nháy chớp)
                self.surf_cam1 = self.surf_spatial_blank

                # --- CAM 2 (BÊN PHẢI): TEMPORAL CONCEALMENT (GIẤU LỖI LIÊN KHUNG) ---
                # Lấy khung hình VGA mượt mà cuối cùng lưu trong bộ nhớ đè lên hiển thị. 
                # Mắt người nhìn thấy ảnh đứng im trong vài mili-giây chứ không bị chớp đen giật mình.
                img2_rgb = cv2.cvtColor(self.prev_frame_vga, cv2.COLOR_BGR2RGB)
                self.surf_cam2 = pygame.surfarray.make_surface(np.rot90(img2_rgb))

            # 4. RENDER LÊN MÀN HÌNH DASHBOARD ĐỐI CHỨNG
            self.screen.blit(self.surf_cam1, (0, 0))            # Trái: Nháy chớp dựa trên nhiễu mạng thật
            self.screen.blit(self.surf_cam2, (CAM1_W, 0))       # Phải: Khử răng cưa, nén sáng, giấu lỗi thật

            pygame.display.flip()
            self.clock.tick(60) 

        self.sock.close()
        pygame.quit()
        sys.exit()

if __name__ == "__main__":
    dashboard = StreamDashboard()
    dashboard.run()
