#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/param.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_camera.h"
#include "lwip/sockets.h"
#include "esp_netif.h"

// ====================================================================
// CẤU HÌNH THÔNG TIN MẠNG ĐỂ BẮN ẢNH VỀ MÁY TÍNH
// ====================================================================
#define WIFI_SSID       "Liti Garden Coffee"   
#define WIFI_PASS       "camonquykhach"        
#define HOST_IP_ADDR    "192.168.1.124"        
#define PORT            3333                   
// ====================================================================

static const char *TAG = "ESP32_PURE_STREAMER";

/* Sơ đồ chân Pin chuẩn cho bo mạch ESP32-CAM AI-Thinker */
#define CAM_PIN_PWDN     32
#define CAM_PIN_RESET    -1
#define CAM_PIN_XCLK      0
#define CAM_PIN_SIOD     26
#define CAM_PIN_SIOC     27
#define CAM_PIN_D7       35
#define CAM_PIN_D6       34
#define CAM_PIN_D5       39
#define CAM_PIN_D4       36
#define CAM_PIN_D3       21
#define CAM_PIN_D2       19
#define CAM_PIN_D1       18
#define CAM_PIN_D0        5
#define CAM_PIN_VSYNC    25
#define CAM_PIN_HREF     23
#define CAM_PIN_PCLK     22

static bool wifi_connected = false; 

// Hệ thống xử lý sự kiện mạng Wi-Fi
static void wifi_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_connected = false;
        esp_wifi_connect();
        ESP_LOGI(TAG, "Mất sóng! Đang tự động kết nối lại Wi-Fi...");
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "Kết nối thành công! IP ESP32: " IPSTR, IP2STR(&event->ip_info.ip));
        wifi_connected = true;
    }
}

// Khởi tạo mạng Wi-Fi hiệu suất cao (Tắt modem sleep)
void init_wifi(void) {
    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&cfg);

    esp_event_handler_instance_t instance_any_id;
    esp_event_handler_instance_t instance_got_ip;
    
    esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, &instance_any_id);
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, &instance_got_ip);

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASS,
            .listen_interval = 3,
        },
    };
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_config(WIFI_IF_STA, &wifi_config);
    
    // Ép chip chạy full công suất mạng, giảm ping tối đa khi stream video
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_start();
}

// Khởi tạo cấu hình lấy ảnh gốc từ cảm biến
static esp_err_t init_camera(void) {
    camera_config_t config = {
        .pin_pwdn = CAM_PIN_PWDN, .pin_reset = CAM_PIN_RESET, .pin_xclk = CAM_PIN_XCLK,
        .pin_sscb_sda = CAM_PIN_SIOD, .pin_sscb_scl = CAM_PIN_SIOC,
        .pin_d7 = CAM_PIN_D7, .pin_d6 = CAM_PIN_D6, .pin_d5 = CAM_PIN_D5, .pin_d4 = CAM_PIN_D4,
        .pin_d3 = CAM_PIN_D3, .pin_d2 = CAM_PIN_D2, .pin_d1 = CAM_PIN_D1, .pin_d0 = CAM_PIN_D0,
        .pin_vsync = CAM_PIN_VSYNC, .pin_href = CAM_PIN_HREF, .pin_pclk = CAM_PIN_PCLK,
        
        .xclk_freq_hz = 16000000,           // Mức tần số vàng ổn định cho truyền tải dòng dữ liệu
        .ledc_timer = LEDC_TIMER_0, 
        .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_JPEG, 
        .frame_size = FRAMESIZE_QVGA,       // Kích thước ảnh QVGA gốc
        .jpeg_quality = 15,                 // Nâng chất lượng nét lên một chút (giảm từ 20 xuống 15)
        .fb_count = 2,                      
        .fb_location = CAMERA_FB_IN_PSRAM,  
        .grab_mode = CAMERA_GRAB_WHEN_EMPTY
    };

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        return err;
    }

    // Thiết lập độ sáng tự động thích ứng tối đa với môi trường
    sensor_t *s = esp_camera_sensor_get();
    if (s) {
        s->set_vflip(s, 1);         
        s->set_hmirror(s, 1);       
        s->set_gain_ctrl(s, 1);     // Bật tự động kiểm soát độ thu nhận sáng (AGC)
        s->set_exposure_ctrl(s, 1); // Bật tự động phơi sáng thích ứng (AEC)
        s->set_awb_gain(s, 1);      // Bật tự động cân bằng trắng tự nhiên (AWB)
    }
    return ESP_OK;
}

// Luồng liên tục bắt ảnh và đẩy thẳng qua cổng UDP không giữ lại độ trễ
void udp_stream_task(void *pvParameters) {
    struct sockaddr_in dest_addr;
    dest_addr.sin_addr.s_addr = inet_addr(HOST_IP_ADDR);
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_port = htons(PORT);

    while (1) {
        int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
        if (sock < 0) {
            ESP_LOGE(TAG, "Lỗi khởi tạo socket mạng: errno %d", errno);
            vTaskDelay(1000 / portTICK_PERIOD_MS);
            continue;
        }

        // Mở rộng bộ đệm gửi của Socket để tránh nghẽn hàng đợi UDP nội bộ
        int snd_buf_size = 1460 * 15;
        setsockopt(sock, SOL_SOCKET, SO_SNDBUF, &snd_buf_size, sizeof(snd_buf_size));

        printf("Hệ thống phát ảnh hoạt động! Đang bắn luồng trực tiếp tới %s:%d...\n", HOST_IP_ADDR, PORT);

        while (1) {
            camera_fb_t *fb = esp_camera_fb_get();
            if (!fb) {
                continue;
            }

            if (fb->len <= 65507) { 
                // Gửi trực tiếp toàn bộ mảng Byte ảnh JPEG gốc qua mạng UDP
                sendto(sock, fb->buf, fb->len, 0, (struct sockaddr *)&dest_addr, sizeof(dest_addr));
            }
            
            esp_camera_fb_return(fb);
            
            // TỐI ƯU FPS: Sử dụng mức delay cực tiểu 1ms để nhường lõi xử lý hệ thống mà không gây thắt nút cổ chai FPS
            vTaskDelay(1 / portTICK_PERIOD_MS); 
        }

        if (sock != -1) {
            shutdown(sock, 0);
            close(sock);
        }
    }
    vTaskDelete(NULL);
}

void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // Kích hoạt kết nối mạng nền
    init_wifi();
    
    // Kích hoạt cảm biến camera phần cứng
    if (init_camera() != ESP_OK) {
        ESP_LOGE(TAG, "Khởi động Camera phần cứng thất bại!");
        return; 
    }

    // Đợi kết nối Wi-Fi thông suốt hoàn toàn mới kích hoạt luồng bắn ảnh
    while (!wifi_connected) {
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    vTaskDelay(pdMS_TO_TICKS(500));
    
    // Tạo luồng phát ảnh thuần túy với độ ưu tiên cao (Priority 5)
    xTaskCreate(udp_stream_task, "udp_stream_task", 4096, NULL, 5, NULL);
}
