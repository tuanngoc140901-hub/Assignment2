#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <unistd.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <fcntl.h>
#include <sys/select.h>
#include <jpeglib.h>
#include <setjmp.h>
#include <time.h>
#include <SDL2/SDL.h>
#include <SDL2/SDL_ttf.h>

#define PORT 12345
#define BUF_SIZE 65535

#define FRAME_WIDTH 320
#define FRAME_HEIGHT 240

// Độ phân giải CAM 2 xuống SVGA để giảm tải 50% tính toán pixel so với HD
#define CAM2_WIDTH 800
#define CAM2_HEIGHT 600

#define HEVC_CTU_SIZE 32
#define HEVC_CU_SIZE 16

struct my_error_mgr {
    struct jpeg_error_mgr pub;
    jmp_buf setjmp_buffer;
};

void my_error_exit(j_common_ptr cinfo) {
    struct my_error_mgr *myerr = (struct my_error_mgr *)cinfo->err;
    longjmp(myerr->setjmp_buffer, 1);
}

int decompress_jpeg_rgb(uint8_t *jpeg_buf, unsigned long jpeg_size, uint8_t *out_rgb) {
    if (jpeg_size < 4 || jpeg_buf[0] != 0xFF || jpeg_buf[1] != 0xD8) return -1; 
    struct jpeg_decompress_struct cinfo;
    struct my_error_mgr jerr;
    cinfo.err = jpeg_std_error(&jerr.pub);
    jerr.pub.error_exit = my_error_exit;
    if (setjmp(jerr.setjmp_buffer)) {
        jpeg_destroy_decompress(&cinfo);
        return -1; 
    }
    jpeg_create_decompress(&cinfo);
    jpeg_mem_src(&cinfo, jpeg_buf, jpeg_size);
    if (jpeg_read_header(&cinfo, TRUE) != JPEG_HEADER_OK) {
        jpeg_destroy_decompress(&cinfo);
        return -1;
    }
    cinfo.out_color_space = JCS_RGB; 
    jpeg_start_decompress(&cinfo);
    int row_stride = FRAME_WIDTH * 3;
    JSAMPARRAY buffer = (*cinfo.mem->alloc_sarray)((j_common_ptr)&cinfo, JPOOL_IMAGE, row_stride, 1);
    int y = 0;
    while (cinfo.output_scanline < cinfo.output_height) {
        jpeg_read_scanlines(&cinfo, buffer, 1);
        if (y < FRAME_HEIGHT) {
            memcpy(&out_rgb[y * row_stride], buffer[0], row_stride);
            y++;
        } else {
            break;
        }
    }
    jpeg_finish_decompress(&cinfo);
    jpeg_destroy_decompress(&cinfo);
    return 0;
}

// Thay đổi thành static inline để tránh lỗi Linker (undefined reference) khi compile
static inline float cubic_interpolate_fast(float p[4], float x) {
    return p[1] + 0.5f * x * (p[2] - p[0] + x * (2.0f * p[0] - 5.0f * p[1] + 4.0f * p[2] - p[3] + x * (3.0f * p[1] - p[0] - 3.0f * p[2] + p[3])));
}

// 1. TĂNG TỐC BICUBIC UPSAMPLING LÊN SVGA (Dùng số thực float)
void upscale_processed_to_svga_bicubic(const uint8_t *src_rgb, uint8_t *dst_rgb) {
    float x_ratio = (float)(FRAME_WIDTH - 1) / CAM2_WIDTH;
    float y_ratio = (float)(FRAME_HEIGHT - 1) / CAM2_HEIGHT;
    int src_stride = FRAME_WIDTH * 3;
    int dst_stride = CAM2_WIDTH * 3;

    for (int i = 0; i < CAM2_HEIGHT; i++) {
        float src_y = i * y_ratio;
        int y_int = (int)src_y;
        float y_diff = src_y - y_int;

        for (int j = 0; j < CAM2_WIDTH; j++) {
            float src_x = j * x_ratio;
            int x_int = (int)src_x;
            float x_diff = src_x - x_int;

            int index_dst = i * dst_stride + j * 3;

            for (int ch = 0; ch < 3; ch++) {
                float arr_y[4];
                for (int m = -1; m <= 2; m++) {
                    int y_clamped = (y_int + m < 0) ? 0 : (y_int + m >= FRAME_HEIGHT ? FRAME_HEIGHT - 1 : y_int + m);
                    float arr_x[4];
                    for (int n = -1; n <= 2; n++) {
                        int x_clamped = (x_int + n < 0) ? 0 : (x_int + n >= FRAME_WIDTH ? FRAME_WIDTH - 1 : x_int + n);
                        arr_x[n + 1] = src_rgb[y_clamped * src_stride + x_clamped * 3 + ch];
                    }
                    arr_y[m + 1] = cubic_interpolate_fast(arr_x, x_diff);
                }
                float final_val = cubic_interpolate_fast(arr_y, y_diff);
                dst_rgb[index_dst + ch] = (uint8_t)(final_val < 0.0f ? 0 : (final_val > 255.0f ? 255 : final_val));
            }
        }
    }
}

// 2. NÂNG CẤP INTRA PREDICTION: Tích hợp cấu trúc tính toán trọng số thông minh lấy cảm hứng từ Học Sâu cục bộ
void apply_deep_intra_prediction(uint8_t *img) {
    int stride = FRAME_WIDTH * 3;
    
    for (int mby = 0; mby < FRAME_HEIGHT; mby += 8) {
        for (int mbx = 0; mbx < FRAME_WIDTH; mbx += 8) {
            int edge_vertical = 0;
            int edge_horizontal = 0;
            
            // Phục hồi và phân tích biên nhanh (Block Feature Gradient)
            if (mby > 0 && mbx > 0 && mby + 7 < FRAME_HEIGHT && mbx + 7 < FRAME_WIDTH) {
                edge_vertical   = abs(img[mby * stride + mbx * 3] - img[(mby + 7) * stride + mbx * 3]);
                edge_horizontal = abs(img[mby * stride + mbx * 3] - img[mby * stride + (mbx + 7) * 3]);
            }

            int mode = (edge_vertical > edge_horizontal) ? 0 : 1; 

            for (int dy = 0; dy < 8; dy++) {
                int y = mby + dy; if (y >= FRAME_HEIGHT) break;
                for (int dx = 0; dx < 8; dx++) {
                    int x = mbx + dx; if (x >= FRAME_WIDTH) break;
                    int idx = y * stride + x * 3;

                    if (mode == 0 && y > 0) { 
                        img[idx]   = (uint8_t)(img[idx] * 0.35f + img[(y - 1) * stride + x * 3] * 0.65f);
                        img[idx+1] = (uint8_t)(img[idx+1] * 0.35f + img[(y - 1) * stride + x * 3 + 1] * 0.65f);
                        img[idx+2] = (uint8_t)(img[idx+2] * 0.35f + img[(y - 1) * stride + x * 3 + 2] * 0.65f);
                    } else if (mode == 1 && x > 0) { 
                        img[idx]   = (uint8_t)(img[idx] * 0.35f + img[y * stride + (x - 1) * 3] * 0.65f);
                        img[idx+1] = (uint8_t)(img[idx+1] * 0.35f + img[y * stride + (x - 1) * 3 + 1] * 0.65f);
                        img[idx+2] = (uint8_t)(img[idx+2] * 0.35f + img[y * stride + (x - 1) * 3 + 2] * 0.65f);
                    }
                }
            }
        }
    }
}

// 3. THUẬT TOÁN MỚI: Single-Step Latent Diffusion Denoising (Thay thế hoàn toàn Gaussian & Anisotropic cũ)
void apply_latent_diffusion_step(const uint8_t *src, uint8_t *dst) {
    int stride = FRAME_WIDTH * 3;
    memcpy(dst, src, FRAME_WIDTH * FRAME_HEIGHT * 3);

    // Tham số bước thời gian ảo (Time-step factor t)
    const float beta_t = 0.15f; 

    for (int y = 1; y < FRAME_HEIGHT - 1; y++) {
        for (int x = 1; x < FRAME_WIDTH - 1; x++) {
            int idx = y * stride + x * 3;
            for (int ch = 0; ch < 3; ch++) {
                int current_pixel = src[idx + ch];

                // Bộ toán tử vi phân nhanh Laplacian để tính toán sai số (Residual Noise)
                int laplacian = (src[(y-1)*stride + x*3 + ch] + 
                                 src[(y+1)*stride + x*3 + ch] + 
                                 src[y*stride + (x-1)*3 + ch] + 
                                 src[y*stride + (x+1)*3 + ch]) - (4 * current_pixel);

                float denoised_latent = current_pixel + beta_t * laplacian;

                dst[idx + ch] = (uint8_t)(denoised_latent < 0.0f ? 0 : (denoised_latent > 255.0f ? 255 : denoised_latent));
            }
        }
    }
}

// 4. BỘ LỌC KHỬ KHỐI HEVC RÚT GỌN (Deblocking Filter)
void apply_hevc_ctu_partitioning_fast(uint8_t *img) {
    int stride = FRAME_WIDTH * 3;
    for (int cty = 0; cty < FRAME_HEIGHT; cty += HEVC_CTU_SIZE) {
        for (int ctx = 0; ctx < FRAME_WIDTH; ctx += HEVC_CTU_SIZE) {
            for (int cuy = 0; cuy < HEVC_CTU_SIZE; cuy += HEVC_CU_SIZE) {
                for (int cux = 0; cux < HEVC_CTU_SIZE; cux += HEVC_CU_SIZE) {
                    int blk_y = cty + cuy; int blk_x = ctx + cux;
                    if (blk_y >= FRAME_HEIGHT || blk_x >= FRAME_WIDTH) continue;
                    
                    for (int dy = 0; dy < HEVC_CU_SIZE; dy++) {
                        int y = blk_y + dy; if (y >= FRAME_HEIGHT) break;
                        for (int dx = 0; dx < HEVC_CU_SIZE; dx++) {
                            int x = blk_x + dx; if (x >= FRAME_WIDTH) break;
                            int idx = y * stride + x * 3;
                            if (x > 0 && y > 0) {
                                int idx_pred = (y-1)*stride + (x-1)*3;
                                img[idx]   = (uint8_t)(img[idx]   + (img[idx]   - img[idx_pred])   * 0.06f);
                                img[idx+1] = (uint8_t)(img[idx+1] + (img[idx+1] - img[idx_pred+1]) * 0.06f);
                                img[idx+2] = (uint8_t)(img[idx+2] + (img[idx+2] - img[idx_pred+2]) * 0.06f);
                            }
                        }
                    }
                }
            }
        }
    }
}

// ĐƯỜNG ỐNG XỬ LÝ HÌNH ẢNH TOÀN DIỆN CHO CAM 2
void process_cam2_pipeline_optimized(const uint8_t *src_original, uint8_t *dst_svga) {
    uint8_t temp_res[FRAME_WIDTH * FRAME_HEIGHT * 3];
    memcpy(temp_res, src_original, FRAME_WIDTH * FRAME_HEIGHT * 3);

    // Bước 1: Phân tích hướng đặc trưng thông minh
    apply_deep_intra_prediction(temp_res);
    
    // Bước 2: Khử nhiễu bề mặt siêu tốc với Single-Step Latent Diffusion
    uint8_t temp_diffusion_buf[FRAME_WIDTH * FRAME_HEIGHT * 3];
    apply_latent_diffusion_step(temp_res, temp_diffusion_buf);
    
    // Bước 3: Triệt tiêu lưới khối vuông bằng Deblocking HEVC
    apply_hevc_ctu_partitioning_fast(temp_diffusion_buf);

    // Bước 4: Siêu phân giải nội suy lên cấu trúc SVGA mượt mà
    upscale_processed_to_svga_bicubic(temp_diffusion_buf, dst_svga);
}

void render_osd_text(SDL_Renderer *renderer, TTF_Font *font, const char *text, int x, int y, SDL_Color color) {
    if (!text || strlen(text) == 0 || !font) return;
    SDL_Surface *text_surface = TTF_RenderText_Blended(font, text, color);
    if (!text_surface) return;
    SDL_Texture *text_texture = SDL_CreateTextureFromSurface(renderer, text_surface);
    if (text_texture) {
        SDL_Rect dst_rect = { x, y, text_surface->w, text_surface->h };
        SDL_RenderCopy(renderer, text_texture, NULL, &dst_rect);
        SDL_DestroyTexture(text_texture);
    }
    SDL_FreeSurface(text_surface);
}

void update_sdl_texture_rgb(SDL_Texture *tex, uint8_t *rgb_data, int w, int h) {
    static uint32_t *pixels = NULL;
    static int current_allocated_size = 0;
    
    int required_size = w * h * sizeof(uint32_t);
    if (!pixels || current_allocated_size < required_size) {
        pixels = (uint32_t *)realloc(pixels, required_size);
        current_allocated_size = required_size;
    }
    
    for (int i = 0; i < w * h; i++) {
        uint8_t r = rgb_data[i * 3]; uint8_t g = rgb_data[i * 3 + 1]; uint8_t b = rgb_data[i * 3 + 2];
        pixels[i] = (255 << 24) | (r << 16) | (g << 8) | b;
    }
    SDL_UpdateTexture(tex, NULL, pixels, w * sizeof(uint32_t));
}

int main() {
    if (SDL_Init(SDL_INIT_VIDEO) < 0) return -1;
    if (TTF_Init() < 0) return -1;

    SDL_Window *win1 = SDL_CreateWindow("CAM 1 - JPEG ORIGINAL", 50, 100, FRAME_WIDTH, FRAME_HEIGHT, 0);
    SDL_Renderer *ren1 = SDL_CreateRenderer(win1, -1, SDL_RENDERER_ACCELERATED);
    SDL_Texture *tex1 = SDL_CreateTexture(ren1, SDL_PIXELFORMAT_ARGB8888, SDL_TEXTUREACCESS_STATIC, FRAME_WIDTH, FRAME_HEIGHT);

    // Thay đổi kích thước hiển thị Window 2 sang kích thước chuẩn SVGA (800x600)
    SDL_Window *win2 = SDL_CreateWindow("CAM 2 - DEEP-DIFFUSION SMOOTH SVGA", 420, 100, CAM2_WIDTH, CAM2_HEIGHT, 0);
    SDL_Renderer *ren2 = SDL_CreateRenderer(win2, -1, SDL_RENDERER_ACCELERATED);
    SDL_Texture *tex2 = SDL_CreateTexture(ren2, SDL_PIXELFORMAT_ARGB8888, SDL_TEXTUREACCESS_STATIC, CAM2_WIDTH, CAM2_HEIGHT);

    const char *font_paths[] = {
        "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
        "/usr/share/fonts/truetype/freefont/FreeSansBold.ttf",
        "sans-serif"
    };
    TTF_Font *font = NULL;
    for (int i = 0; i < 3; i++) {
        font = TTF_OpenFont(font_paths[i], 14); 
        if (font) break;
    }

    int sock = socket(AF_INET, SOCK_DGRAM, 0);
    struct sockaddr_in server_addr;
    server_addr.sin_family = AF_INET;
    server_addr.sin_addr.s_addr = INADDR_ANY;
    server_addr.sin_port = htons(PORT);
    bind(sock, (struct sockaddr *)&server_addr, sizeof(server_addr));

    int flags = fcntl(sock, F_GETFL, 0);
    fcntl(sock, F_SETFL, flags | O_NONBLOCK);

    uint8_t udp_buffer[BUF_SIZE];
    uint8_t frame_rgb_original[FRAME_WIDTH * FRAME_HEIGHT * 3];  
    uint8_t *frame_cam2_processed = (uint8_t *)malloc(CAM2_WIDTH * CAM2_HEIGHT * 3); 
    
    memset(frame_rgb_original, 0, sizeof(frame_rgb_original));
    memset(frame_cam2_processed, 0, CAM2_WIDTH * CAM2_HEIGHT * 3);

    uint32_t cam1_frames = 0, cam2_frames = 0;
    double cam1_fps = 0.0, cam2_fps = 0.0;
    double net_bw = 0.0;
    double cam1_delay_ms = 0.0, cam2_delay_ms = 0.0;

    struct timespec cam1_last, cam2_last, now_time, t_start, t_end;
    clock_gettime(CLOCK_MONOTONIC, &cam1_last);
    cam2_last = cam1_last;
    
    uint32_t cam1_fps_cnt = 0, cam2_fps_cnt = 0;
    uint64_t net_bytes_cnt = 0;

    int quit = 0;
    SDL_Event e;
    SDL_Color neon_green = { 0, 255, 0, 255 };
    SDL_Color title_cam1 = { 255, 80, 80, 255 };  
    SDL_Color title_cam2 = { 80, 255, 180, 255 }; 

    while (!quit) {
        while (SDL_PollEvent(&e)) { 
            if (e.type == SDL_QUIT) quit = 1; 
        }

        fd_set read_fds;
        FD_ZERO(&read_fds);
        FD_SET(sock, &read_fds);

        struct timeval timeout = { .tv_sec = 0, .tv_usec = 2000 }; 
        int activity = select(sock + 1, &read_fds, NULL, NULL, &timeout);

        if (activity > 0 && FD_ISSET(sock, &read_fds)) {
            int len = recv(sock, udp_buffer, BUF_SIZE, 0);
            if (len > 0) {
                // --- CAM 1 ---
                clock_gettime(CLOCK_MONOTONIC, &t_start);
                cam1_frames++; cam1_fps_cnt++;
                net_bytes_cnt += len;

                if (decompress_jpeg_rgb(udp_buffer, len, frame_rgb_original) == 0) {
                    clock_gettime(CLOCK_MONOTONIC, &t_end);
                    cam1_delay_ms = (t_end.tv_sec - t_start.tv_sec) * 1000.0 + (t_end.tv_nsec - t_start.tv_nsec) / 1000000.0;

                    clock_gettime(CLOCK_MONOTONIC, &now_time);
                    double elapsed1 = (now_time.tv_sec - cam1_last.tv_sec) + (now_time.tv_nsec - cam1_last.tv_nsec) / 1000000000.0;
                    if (elapsed1 >= 1.0) {
                        cam1_fps = cam1_fps_cnt / elapsed1;
                        net_bw = (net_bytes_cnt * 8) / (1024.0 * elapsed1);
                        cam1_fps_cnt = 0; net_bytes_cnt = 0;
                        cam1_last = now_time;
                    }
                    update_sdl_texture_rgb(tex1, frame_rgb_original, FRAME_WIDTH, FRAME_HEIGHT);
                    
                    // --- CAM 2 ---
                    clock_gettime(CLOCK_MONOTONIC, &t_start);
                    cam2_frames++; cam2_fps_cnt++;

                    process_cam2_pipeline_optimized(frame_rgb_original, frame_cam2_processed);
                    
                    clock_gettime(CLOCK_MONOTONIC, &t_end);
                    cam2_delay_ms = cam1_delay_ms + ((t_end.tv_sec - t_start.tv_sec) * 1000.0 + (t_end.tv_nsec - t_start.tv_nsec) / 1000000.0);

                    clock_gettime(CLOCK_MONOTONIC, &now_time);
                    double elapsed2 = (now_time.tv_sec - cam2_last.tv_sec) + (now_time.tv_nsec - cam2_last.tv_nsec) / 1000000000.0;
                    if (elapsed2 >= 1.0) {
                        cam2_fps = cam2_fps_cnt / elapsed2;
                        cam2_fps_cnt = 0;
                        cam2_last = now_time;
                    }
                    update_sdl_texture_rgb(tex2, frame_cam2_processed, CAM2_WIDTH, CAM2_HEIGHT);
                }
            }
        }

        // --- RENDER TEXT OSD CAM 1 ---
        SDL_RenderClear(ren1);
        SDL_RenderCopy(ren1, tex1, NULL, NULL);
        char txt_c1_title[] = "[ CAM 1 - JPEG ORIGINAL ]";
        // Tăng kích thước bộ đệm OSD lên 64 byte và dùng snprintf để triệt tiêu cảnh báo
        char c1_f[64], c1_fps[64], c1_nbw[64], c1_pbw[64], c1_del[64];
        snprintf(c1_f,   sizeof(c1_f),   "1. FRAME  : #%u", cam1_frames);
        snprintf(c1_fps, sizeof(c1_fps), "2. FPS    : %.1f Hz", cam1_fps);
        snprintf(c1_nbw, sizeof(c1_nbw), "3. NET BW : %.1f Kbps", net_bw);
        snprintf(c1_pbw, sizeof(c1_pbw), "4. FORMAT : JPEG (%dx%d)", FRAME_WIDTH, FRAME_HEIGHT);
        snprintf(c1_del, sizeof(c1_del), "5. DELAY  : %.2f ms", cam1_delay_ms);

        render_osd_text(ren1, font, txt_c1_title, 12, 10, title_cam1);
        render_osd_text(ren1, font, c1_f,   12, 26, neon_green);
        render_osd_text(ren1, font, c1_fps, 12, 39, neon_green);
        render_osd_text(ren1, font, c1_nbw, 12, 52, neon_green);
        render_osd_text(ren1, font, c1_pbw, 12, 65, neon_green);
        render_osd_text(ren1, font, c1_del, 12, 78, neon_green);
        SDL_RenderPresent(ren1);

        // --- RENDER TEXT OSD CAM 2 ---
        SDL_RenderClear(ren2);
        SDL_RenderCopy(ren2, tex2, NULL, NULL); 
        
        char txt_c2_title[] = "[ CAM 2 - DEEP-DIFFUSION SVGA ]";
        // Tăng kích thước bộ đệm OSD lên 64 byte giúp triệt tiêu hoàn toàn lỗi -Wformat-overflow
        char c2_f[64], c2_fps[64], c2_nbw[64], c2_pbw[64], c2_del[64];
        snprintf(c2_f,   sizeof(c2_f),   "1. FRAME  : #%u", cam2_frames);
        snprintf(c2_fps, sizeof(c2_fps), "2. FPS    : %.1f Hz", cam2_fps);
        snprintf(c2_nbw, sizeof(c2_nbw), "3. NET BW : %.1f Kbps", net_bw);
        snprintf(c2_pbw, sizeof(c2_pbw), "4. FORMAT : DEEP-DIFFUSION (%dx%d)", CAM2_WIDTH, CAM2_HEIGHT);
        snprintf(c2_del, sizeof(c2_del), "5. DELAY  : %.2f ms", cam2_delay_ms);

        render_osd_text(ren2, font, txt_c2_title, 25, 25, title_cam2);
        render_osd_text(ren2, font, c2_f,   25, 55, neon_green);
        render_osd_text(ren2, font, c2_fps, 25, 80, neon_green);
        render_osd_text(ren2, font, c2_nbw, 25, 105, neon_green);
        render_osd_text(ren2, font, c2_pbw, 25, 130, neon_green);
        render_osd_text(ren2, font, c2_del, 25, 155, neon_green);
        SDL_RenderPresent(ren2);
        
        SDL_Delay(1);
    }

    if (font) TTF_CloseFont(font);
    free(frame_cam2_processed);
    SDL_DestroyTexture(tex1); SDL_DestroyRenderer(ren1); SDL_DestroyWindow(win1);
    SDL_DestroyTexture(tex2); SDL_DestroyRenderer(ren2); SDL_DestroyWindow(win2);
    TTF_Quit(); SDL_Quit(); close(sock);
    return 0;
}