#include "wifi_upload.h"
#include <stdio.h>
#include <string.h>
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_http_server.h"
#include "nvs_flash.h"
#include "sd_card.h"

// ==================== 你可以自己改的配置 ====================
#define WIFI_MODE AP  // 选模式：AP=热点模式（电脑直接连ESP32），STATION=连你家路由器
#define AP_SSID     "LaserEngraver"  // 热点名字
#define AP_PASSWD   "12345678"       // 热点密码，至少8位
#define AP_IP       "192.168.4.1"    // 热点的IP，不用改

// 如果用STATION模式，填你家路由器的信息
#define STA_SSID    "你的WiFi名字"
#define STA_PASSWD  "你的WiFi密码"
// ==========================================================

#define MIN(a,b) ((a) < (b) ? (a) : (b))
static const char *TAG = "wifi_upload";
static bool first_write = true;
char buf[5760];

// 用于显示上传进度（字节）
// total: 上传的总字节（http body长度）, received: 已接收的字节
uint32_t g_upload_total_bytes = 0;
uint32_t g_upload_received_bytes = 0;

// ==================== SD卡写文件接口 =======================
esp_err_t sd_card_write_file(const char *filename, uint8_t *data, size_t len)
{
    // 调用你自己写的FAT32写函数，第一次写覆盖旧文件，后面追加
    uint32_t written = fat_write_file(filename, data, len, !first_write);
    
    if(written != len) {
        ESP_LOGE(TAG, "写入失败，只写了%d/%d字节", written, len);
        // 出错了重置状态
        first_write = true;
        fat_close_write();
        return ESP_FAIL;
    }
    
    // 写完这一块，标记下次要追加
    first_write = false;
    return ESP_OK;
}
// ==============================================================================

// 根路径的网页：带文件上传的表单
static esp_err_t root_get_handler(httpd_req_t *req)
{
    // 简单的上传网页，浏览器打开就能看到
    const char *html = 
        "<!DOCTYPE html>"
        "<html><head>"
        "<title>激光雕刻机文件上传</title>"
        "<meta charset='utf-8'>"
        "<style>body{font-family:Arial;margin:20px;} .box{max-width:500px;margin:0 auto;padding:20px;border:1px solid #eee;border-radius:8px;}</style>"
        "</head><body>"
        "<div class='box'>"
        "<h2>激光雕刻机无线传文件</h2>"
        "<p>选择你的NC文件，上传后自动保存到SD卡，不用拔卡！</p>"
        "<form method='POST' action='/upload' enctype='multipart/form-data'>"
        "<input type='file' name='file' accept='.nc,.txt' required>"
        "<br><br>"
        "<button type='submit'>上传文件</button>"
        "</form>"
        "</div>"
        "</body></html>";
    
    httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

// 上传处理：解析POST的文件，写到SD卡
static esp_err_t upload_post_handler(httpd_req_t *req)
{
    ssize_t ret;
    size_t remaining = req->content_len;

    // 初始化上传进度计数
    g_upload_total_bytes = req->content_len;
    g_upload_received_bytes = 0;

    if(g_is_printing) {
    httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "正在雕刻中，不能上传文件！");
    first_write = true;
    return ESP_FAIL;
    }
    g_is_uploading = true;

    // 解析multipart头，拿到文件名
    ret = httpd_req_recv(req, buf, sizeof(buf));
    if(ret <= 0) {
        httpd_resp_send_500(req);
        return ESP_FAIL;
    }

    char filename[64] = {0};
    // 从header里提取文件名
    char *filename_ptr = strstr(buf, "filename=\"");
    if(filename_ptr) {
        filename_ptr += 10;
        strncpy(filename, filename_ptr, 63);
        // 截断到引号
        char *end_ptr = strchr(filename, '"');
        if(end_ptr) *end_ptr = 0;
    }

    if(strlen(filename) == 0) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "没有文件名");
        return ESP_FAIL;
    }

    // 跳过剩下的头
    char *body_ptr = strstr(buf, "\r\n\r\n");
    size_t body_len = 0;
    if(body_ptr) {
        body_ptr += 4;
        body_len = ret - (body_ptr - buf);
    }

    // 先把第一块数据写到文件
    if(body_len > 0) {
        sd_card_write_file(filename, (uint8_t*)body_ptr, body_len);
        g_upload_received_bytes += body_len;
        remaining -= body_len;
    }

    // 接收剩下的文件数据
    while(remaining > 0) {
        ret = httpd_req_recv(req, buf, MIN(remaining, sizeof(buf)));
        ESP_LOGI(TAG, "接收数据: ret=%d, remaining=%d", ret, remaining);
        if(ret <= 0) break;
        sd_card_write_file(filename, (uint8_t*)buf, ret);
        g_upload_received_bytes += ret;
        remaining -= ret;
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    // 跳过结束的boundary
    while(remaining > 0) {
        ret = httpd_req_recv(req, buf, MIN(remaining, sizeof(buf)));
        if(ret <= 0) break;
        remaining -= ret;
    }

    first_write = true;
    fat_close_write();

    // 返回成功页面
    const char *success = "<html><body><h2>上传成功！</h2><p>文件已保存到SD卡，<a href='/'>返回继续上传</a></p></body></html>";
    httpd_resp_send(req, success, HTTPD_RESP_USE_STRLEN);
    g_is_uploading = false;
    // 上传完成，保证进度是满的
    g_upload_received_bytes = g_upload_total_bytes;
    ESP_LOGI(TAG, "文件上传完成: %s", filename);

    return ESP_OK;
}

// 启动WebServer
static httpd_handle_t start_webserver(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_uri_handlers = 8;
    config.recv_wait_timeout = 10;

    httpd_handle_t server = NULL;
    if(httpd_start(&server, &config) == ESP_OK) {
        // 注册URI
        httpd_uri_t root = {
            .uri       = "/",
            .method    = HTTP_GET,
            .handler   = root_get_handler,
            .user_ctx  = NULL
        };
        httpd_register_uri_handler(server, &root);

        httpd_uri_t upload = {
            .uri       = "/upload",
            .method    = HTTP_POST,
            .handler   = upload_post_handler,
            .user_ctx  = NULL
        };
        httpd_register_uri_handler(server, &upload);

        ESP_LOGI(TAG, "WebServer启动成功");
        return server;
    }

    ESP_LOGI(TAG, "WebServer启动失败");
    return NULL;
}

// WiFi事件处理
static void wifi_event_handler(void* arg, esp_event_base_t event_base,
                                int32_t event_id, void* event_data)
{
    if(WIFI_EVENT == event_base) {
        if(event_id == WIFI_EVENT_AP_STACONNECTED) {
            ESP_LOGI(TAG, "有设备连入热点");
        } else if(event_id == WIFI_EVENT_AP_STADISCONNECTED) {
            ESP_LOGI(TAG, "设备断开热点");
        } else if(event_id == WIFI_EVENT_STA_CONNECTED) {
            ESP_LOGI(TAG, "已连接路由器");
        } else if(event_id == WIFI_EVENT_STA_DISCONNECTED) {
            ESP_LOGI(TAG, "路由器断开，重连中...");
            esp_wifi_connect();
        }
    } else if(IP_EVENT == event_base && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "WiFi连接成功，IP: " IPSTR, IP2STR(&event->ip_info.ip));
        // 连接成功后启动WebServer
        start_webserver();
    }
}

// 初始化WiFi
static void wifi_init(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    #if WIFI_MODE == AP
        // 热点模式
        esp_netif_create_default_wifi_ap();
        wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
        ESP_ERROR_CHECK(esp_wifi_init(&cfg));

        ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                                            ESP_EVENT_ANY_ID,
                                                            &wifi_event_handler,
                                                            NULL,
                                                            NULL));

        wifi_config_t wifi_config = {
            .ap = {
                .ssid = AP_SSID,
                .password = AP_PASSWD,
                .ssid_len = strlen(AP_SSID),
                .channel = 1,
                .authmode = WIFI_AUTH_WPA_WPA2_PSK,
                .max_connection = 4,
            },
        };
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
        ESP_ERROR_CHECK(esp_wifi_start());

        // 热点启动后直接启动WebServer
        start_webserver();
        ESP_LOGI(TAG, "热点启动成功，名字: %s, 密码: %s, IP: %s", AP_SSID, AP_PASSWD, AP_IP);
    #else
        // Station模式，连路由器
        esp_netif_create_default_wifi_sta();
        wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
        ESP_ERROR_CHECK(esp_wifi_init(&cfg));

        ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT,
                                                            ESP_EVENT_ANY_ID,
                                                            &wifi_event_handler,
                                                            NULL,
                                                            NULL));
        ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT,
                                                            IP_EVENT_STA_GOT_IP,
                                                            &wifi_event_handler,
                                                            NULL,
                                                            NULL));

        wifi_config_t wifi_config = {
            .sta = {
                .ssid = STA_SSID,
                .password = STA_PASSWD,
                .threshold.authmode = WIFI_AUTH_WPA2_PSK,
            },
        };
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
        ESP_ERROR_CHECK(esp_wifi_start());
        esp_wifi_connect();
    #endif
}

// 对外的初始化函数，你在app_main里调用这个就行
esp_err_t wifi_upload_init(void)
{
    wifi_init();
    return ESP_OK;
}