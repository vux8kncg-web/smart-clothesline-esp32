#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_rom_sys.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_wifi.h"
#include "esp_http_client.h"
#include "cJSON.h"
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// --- CẤU HÌNH WI-FI & SERVER ---
#define WIFI_SSID               "Nhập tên mạng" //Nhập tên mạng
#define WIFI_PASS               "Nhập mật khẩu mạng tương ứng" //Nhập mật khẩu mạng tương ứng
#define WIFI_CONNECTED_BIT      BIT0

#define BASE_URL                "https://5bb2t0p3-8000.asse.devtunnels.ms"
#define URL_UPDATE              BASE_URL "/api/esp32/update"
#define URL_GET_COMMAND         BASE_URL "/api/esp32/get-command"

// --- KHAI BÁO CHÂN KẾT NỐI ---
#define HX711_DOUT_PIN          GPIO_NUM_4  // Chân nối DT
#define HX711_SCK_PIN           GPIO_NUM_5  // Chân nối SCK
#define SERVO_PIN               GPIO_NUM_13  // Chân nối dây tín hiệu Servo

// --- CẤU HÌNH THÔNG SỐ CÂN & SERVO ---
#define CALIBRATION_FACTOR      420.0        // Hệ số hiệu chỉnh Loadcell 5kg
#define NOISE_THRESHOLD         15.0         // Ngưỡng nhiễu <= 15.0g ép về 0.0g
#define WEIGHT_THRESHOLD        50.0         // Ngưỡng khối lượng tự động mở Servo (50g)
#define ANGLE_OPEN              90           // Góc khi "Đang mở" (90 độ)
#define ANGLE_CLOSE             0            // Góc khi "Đã thu giàn" / "Trống" (0 độ)

// --- CHU KỲ GỌI API (ms) ---
#define GET_CMD_INTERVAL_MS     1500         // Kiểm tra lệnh mỗi 1.5 giây (1.5 - 2s)
#define POST_UPDATE_INTERVAL_MS 3500         // Cập nhật cân nặng mỗi 3.5 giây (3 - 5s)
#define HX711_SAMPLE_COUNT      15           // Lấy trung bình 15 mẫu chống nhiễu gió

static const char *TAG = "SMART_CLOTHESLINE";

static EventGroupHandle_t s_wifi_event_group;
static double tare_offset = 0.0;
static bool is_opened = false;
static bool manual_override = false;         // Tránh logic tự động ghi đè lệnh từ App/AI

// Buffer nhận phản hồi HTTP
#define HTTP_RX_BUF_SIZE 512
static char http_rx_buf[HTTP_RX_BUF_SIZE];
static int http_rx_len = 0;

// ================= HÀM TIỆN ÍCH THỜI GIAN (TƯƠNG ĐƯƠNG millis()) =================
static uint64_t millis(void) {
    return (uint64_t)(esp_timer_get_time() / 1000ULL);
}

// ================= PHẦN ĐIỀU KHIỂN SERVO (LEDC PWM) =================
void servo_init(void) {
    ledc_timer_config_t ledc_timer = {
        .speed_mode       = LEDC_LOW_SPEED_MODE,
        .timer_num        = LEDC_TIMER_0,
        .duty_resolution  = LEDC_TIMER_14_BIT, // Độ phân giải 14-bit (0 -> 16383)
        .freq_hz          = 50,                // Tần số 50Hz (chu kỳ 20ms)
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ledc_timer_config(&ledc_timer);

    ledc_channel_config_t ledc_channel = {
        .speed_mode     = LEDC_LOW_SPEED_MODE,
        .channel        = LEDC_CHANNEL_0,
        .timer_sel      = LEDC_TIMER_0,
        .intr_type      = LEDC_INTR_DISABLE,
        .gpio_num       = SERVO_PIN,
        .duty           = 0,
        .hpoint         = 0
    };
    ledc_channel_config(&ledc_channel);
}

void servo_set_angle(int angle) {
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;

    // Quy đổi góc (0-180 độ) sang độ rộng xung (500us -> 2500us)
    uint32_t pulse_us = 500 + (angle * 2000) / 180;
    uint32_t duty = (pulse_us * 16383) / 20000;

    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

// ================= PHẦN ĐỌC CẢM BIẾN HX711 =================
void hx711_init(void) {
    gpio_reset_pin(HX711_DOUT_PIN);
    gpio_set_direction(HX711_DOUT_PIN, GPIO_MODE_INPUT);

    gpio_reset_pin(HX711_SCK_PIN);
    gpio_set_direction(HX711_SCK_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level(HX711_SCK_PIN, 0);
}

bool hx711_is_ready(void) {
    return gpio_get_level(HX711_DOUT_PIN) == 0;
}

int32_t hx711_read_raw(void) {
    int timeout = 100;
    while (!hx711_is_ready()) {
        vTaskDelay(pdMS_TO_TICKS(10));
        if (--timeout <= 0) {
            ESP_LOGE(TAG, "Loi: Khong doc duoc du lieu tu HX711!");
            return 0;
        }
    }

    uint32_t data = 0;
    portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    portENTER_CRITICAL(&mux);

    for (int i = 0; i < 24; i++) {
        gpio_set_level(HX711_SCK_PIN, 1);
        esp_rom_delay_us(1);
        data = (data << 1) | gpio_get_level(HX711_DOUT_PIN);
        gpio_set_level(HX711_SCK_PIN, 0);
        esp_rom_delay_us(1);
    }

    // Xung thứ 25 (Gain = 128)
    gpio_set_level(HX711_SCK_PIN, 1);
    esp_rom_delay_us(1);
    gpio_set_level(HX711_SCK_PIN, 0);
    esp_rom_delay_us(1);

    portEXIT_CRITICAL(&mux);

    if (data & 0x800000) {
        data |= 0xFF000000;
    }

    return (int32_t)data;
}

double hx711_read_average(int times) {
    int64_t sum = 0;
    for (int i = 0; i < times; i++) {
        sum += hx711_read_raw();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return (double)sum / (double)times;
}

void hx711_tare(int times) {
    ESP_LOGI(TAG, "Dang tru bi (Tare)... Vui long giu yen can!");
    tare_offset = hx711_read_average(times);
    ESP_LOGI(TAG, "Tru bi xong! Offset = %.2f", tare_offset);
}

double hx711_get_grams(int times) {
    double raw_val = hx711_read_average(times);
    double grams = (raw_val - tare_offset) / CALIBRATION_FACTOR;

    if (grams < 0.0) {
        grams = 0.0;
    }
    // Ép về 0.0 nếu <= 15.0g (nhiễu cảm biến hoặc giàn trống)
    if (grams <= NOISE_THRESHOLD) {
        grams = 0.0;
    }
    return grams;
}

// ================= PHẦN KẾT NỐI WI-FI =================
static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        ESP_LOGW(TAG, "Mat ket noi Wi-Fi, dang thu ket noi lai...");
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Da ket noi Wi-Fi! IP: " IPSTR, IP2STR(&event->ip_info.ip));
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

void wifi_init_sta(void) {
    s_wifi_event_group = xEventGroupCreate();

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                                        &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                                        &wifi_event_handler, NULL, NULL));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASS,
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "Dang cho ket noi Wi-Fi...");
    xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);
}

// ================= PHẦN GIAO TIẾP HTTP/HTTPS API =================
static esp_err_t http_event_handler(esp_http_client_event_t *evt) {
    switch (evt->event_id) {
        case HTTP_EVENT_ON_DATA:
            if (http_rx_len + evt->data_len < HTTP_RX_BUF_SIZE - 1) {
                memcpy(http_rx_buf + http_rx_len, evt->data, evt->data_len);
                http_rx_len += evt->data_len;
                http_rx_buf[http_rx_len] = '\0';
            }
            break;
        default:
            break;
    }
    return ESP_OK;
}

// Cổng 1: POST /api/esp32/update
void api_post_update(double weight, const char *rack_status) {
    cJSON *root = cJSON_CreateObject();
    if (!root) return;

    // Làm tròn 1 chữ số thập phân cho gọn
    double rounded_weight = round(weight * 10.0) / 10.0;
    cJSON_AddNumberToObject(root, "weight", rounded_weight);
    cJSON_AddStringToObject(root, "rack_status", rack_status);

    char *json_payload = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!json_payload) return;

    http_rx_len = 0;
    http_rx_buf[0] = '\0';

    esp_http_client_config_t config = {
        .url = URL_UPDATE,
        .method = HTTP_METHOD_POST,
        .event_handler = http_event_handler,
        .timeout_ms = 15000,
        .skip_cert_common_name_check = true,
    };

    esp_http_client_handle_t client = esp_http_client_init(&config);
    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_post_field(client, json_payload, strlen(json_payload));

    esp_err_t err = esp_http_client_perform(client);
    if (err == ESP_OK) {
        int status_code = esp_http_client_get_status_code(client);
        ESP_LOGI(TAG, "POST /update [%d] | Payload: %s | Resp: %s",
                 status_code, json_payload, http_rx_buf);
    } else {
        ESP_LOGE(TAG, "POST /update that bai: %s", esp_err_to_name(err));
    }

    esp_http_client_cleanup(client);
    free(json_payload);
}

// Cổng 2: GET /api/esp32/get-command
void api_get_command(void) {
    http_rx_len = 0;
    http_rx_buf[0] = '\0';

    esp_http_client_config_t config = {
        .url = URL_GET_COMMAND,
        .method = HTTP_METHOD_GET,
        .event_handler = http_event_handler,
        .timeout_ms = 15000,
        .skip_cert_common_name_check = true,
    };

    esp_http_client_handle_t client = esp_http_client_init(&config);
    esp_err_t err = esp_http_client_perform(client);

    if (err == ESP_OK) {
        int status_code = esp_http_client_get_status_code(client);
        if (status_code == 200 && http_rx_len > 0) {
            cJSON *root = cJSON_Parse(http_rx_buf);
            if (root) {
                cJSON *cmd_item = cJSON_GetObjectItem(root, "command");
                if (cJSON_IsString(cmd_item) && cmd_item->valuestring != NULL) {
                    const char *cmd = cmd_item->valuestring;

                    if (strcmp(cmd, "extend") == 0) {
                        ESP_LOGI(TAG, "Nhan lenh tu Server: extend -> Mo gian phoi");
                        servo_set_angle(ANGLE_OPEN);
                        is_opened = true;
                        manual_override = true;
                    } else if (strcmp(cmd, "retract") == 0) {
                        ESP_LOGI(TAG, "Nhan lenh tu Server: retract -> Thu gian phoi");
                        servo_set_angle(ANGLE_CLOSE);
                        is_opened = false;
                        manual_override = true;
                    }
                    // Nếu "none" thì không làm gì
                }
                cJSON_Delete(root);
            }
        }
    } else {
        ESP_LOGE(TAG, "GET /get-command that bai: %s", esp_err_to_name(err));
    }

    esp_http_client_cleanup(client);
}

// ================= CHƯƠNG TRÌNH CHÍNH =================
void app_main(void) {
    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
    // Khởi tạo NVS cho Wi-Fi
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    hx711_init();
    servo_init();

    // Đưa Servo về vị trí thu lại ban đầu
    servo_set_angle(ANGLE_CLOSE);
    is_opened = false;
    manual_override = false;

    // Chờ ổn định nguồn và trừ bì
    vTaskDelay(pdMS_TO_TICKS(1500));
    hx711_tare(30);

    // Kết nối Wi-Fi
    wifi_init_sta();

    uint64_t last_cmd_ms = 0;
    uint64_t last_update_ms = 0;

    while (1) {
        uint64_t now = millis();

        // Chỉ gọi API khi Wi-Fi đang kết nối
        bool wifi_ok = (xEventGroupGetBits(s_wifi_event_group) & WIFI_CONNECTED_BIT) != 0;

        // 1. Kiểm tra lệnh điều khiển motor mỗi 1.5 giây
        if (wifi_ok && (now - last_cmd_ms >= GET_CMD_INTERVAL_MS)) {
            last_cmd_ms = now;
            api_get_command();
        }

        // 2. Đọc cân nặng (15 mẫu) & gửi trạng thái mỗi 3.5 giây
        if (now - last_update_ms >= POST_UPDATE_INTERVAL_MS) {
            last_update_ms = now;

            double weight = hx711_get_grams(HX711_SAMPLE_COUNT);

            // Logic tự động khi không bị ghi đè thủ công bởi lệnh App/AI
            if (weight <= NOISE_THRESHOLD) {
                // Giàn trống -> reset override và thu giàn nếu đang mở
                manual_override = false;
                if (is_opened) {
                    servo_set_angle(ANGLE_CLOSE);
                    is_opened = false;
                }
            } else if (!manual_override && weight >= WEIGHT_THRESHOLD) {
                // Tự động mở giàn khi mới treo đồ >= 50g
                if (!is_opened) {
                    servo_set_angle(ANGLE_OPEN);
                    is_opened = true;
                }
            }

            // Xác định chuỗi rack_status chuẩn theo tài liệu Backend v2.2.0
            const char *rack_status;
            if (weight <= NOISE_THRESHOLD) {
                rack_status = "Trống";
            } else if (is_opened) {
                rack_status = "Đang mở";
            } else {
                rack_status = "Đã thu giàn";
            }

            ESP_LOGI(TAG, "Khoi luong: %.1f g | Trang thai: %s", weight, rack_status);

            if (wifi_ok) {
                api_post_update(weight, rack_status);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}



