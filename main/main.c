 #include <stdio.h>

#include <stdlib.h>

#include <string.h>

#include "freertos/FreeRTOS.h"

#include "freertos/task.h"

#include "esp_wifi.h"

#include "esp_event.h"

#include "esp_log.h"

#include "nvs_flash.h"

#include "esp_camera.h"

#include "lwip/sockets.h"


#define AP_WIFI_SSID "ESP32-CAM-NGOC"

#define AP_WIFI_PASS "12345678"

#define PORT 12345


static const char *TAG = "ESP32_SENDER";

static struct sockaddr_in dest_addr;

static bool client_connected = false;


// Cấu hình chân phần cứng chuẩn cho ESP32-CAM AI-Thinker

static camera_config_t camera_config = {

.pin_pwdn = 32, .pin_reset = -1, .pin_xclk = 0,

.pin_sscb_sda = 26, .pin_sscb_scl = 27,

.pin_d7 = 35, .pin_d6 = 34, .pin_d5 = 39, .pin_d4 = 36,

.pin_d3 = 21, .pin_d2 = 19, .pin_d1 = 18, .pin_d0 = 5,

.pin_vsync = 25, .pin_href = 23, .pin_pclk = 22,

.xclk_freq_hz = 10000000,

.ledc_timer = LEDC_TIMER_0,

.ledc_channel = LEDC_CHANNEL_0,

.pixel_format = PIXFORMAT_JPEG,

.frame_size = FRAMESIZE_QVGA,

.jpeg_quality = 25,

.fb_count = 2,

.fb_location = CAMERA_FB_IN_DRAM,

.grab_mode = CAMERA_GRAB_WHEN_EMPTY

};


static void wifi_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data) {

if (event_id == WIFI_EVENT_AP_STACONNECTED) {

ESP_LOGI(TAG, "May tinh da ket noi vao mạng Wi-Fi!");

dest_addr.sin_addr.s_addr = inet_addr("192.168.4.2"); // IP mặc định của máy tính khi nhận từ ESP32

dest_addr.sin_family = AF_INET;

dest_addr.sin_port = htons(PORT);

client_connected = true;

} else if (event_id == WIFI_EVENT_AP_STADISCONNECTED) {

ESP_LOGI(TAG, "May tinh da ngat ket noi.");

client_connected = false;

}

}


void init_wifi_softap(void) {

esp_netif_init();

esp_event_loop_create_default();

esp_netif_create_default_wifi_ap();


wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();

esp_wifi_init(&cfg);

esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL);


wifi_config_t wifi_config = {

.ap = {

.ssid = AP_WIFI_SSID,

.password = AP_WIFI_PASS,

.ssid_len = strlen(AP_WIFI_SSID),

.channel = 1,

.authmode = WIFI_AUTH_WPA2_PSK,

.max_connection = 1

},

};

esp_wifi_set_mode(WIFI_MODE_AP);

esp_wifi_set_config(WIFI_IF_AP, &wifi_config);

esp_wifi_start();

ESP_LOGI(TAG, "SoftAP hoat dong. SSID: %s", AP_WIFI_SSID);

}


void app_main(void) {

esp_err_t ret = nvs_flash_init();

if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {

nvs_flash_erase();

nvs_flash_init();

}


init_wifi_softap();

if (esp_camera_init(&camera_config) != ESP_OK) {

ESP_LOGE(TAG, "Khoi tao Camera that bai!");

return;

}


int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);

int snd_buf_size = 65535;

setsockopt(sock, SOL_SOCKET, SO_SNDBUF, &snd_buf_size, sizeof(snd_buf_size));


while (1) {

if (!client_connected) {

vTaskDelay(500 / portTICK_PERIOD_MS);

continue;

}


camera_fb_t *fb = esp_camera_fb_get();

if (!fb) {

ESP_LOGE(TAG, "Failed to get camera frame buffer");

vTaskDelay(10 / portTICK_PERIOD_MS);

continue;

}


// Kiểm tra tính hợp lệ của khung JPEG

if (fb->len < 12 || fb->buf[0] != 0xFF || fb->buf[1] != 0xD8) {

ESP_LOGE(TAG, "Invalid JPEG frame (len: %d)", fb->len);

esp_camera_fb_return(fb);

vTaskDelay(10 / portTICK_PERIOD_MS);

continue;

}


// Kiểm tra kích thước khung JPEG

if (fb->len > 65507) {

ESP_LOGE(TAG, "Frame too large: %d bytes", fb->len);

esp_camera_fb_return(fb);

vTaskDelay(10 / portTICK_PERIOD_MS);

continue;

}


// Gửi khung JPEG qua UDP

if (sendto(sock, fb->buf, fb->len, 0, (struct sockaddr *)&dest_addr, sizeof(dest_addr)) < 0) {

ESP_LOGE(TAG, "Failed to send frame");

}

esp_camera_fb_return(fb);

vTaskDelay(40 / portTICK_PERIOD_MS); // ~25 FPS

}

} 