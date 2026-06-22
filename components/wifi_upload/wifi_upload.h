#ifndef WIFI_UPLOAD_H
#define WIFI_UPLOAD_H

#include "esp_err.h"

/**
 * @brief 初始化WiFi+文件上传WebServer，调用这个就启动了
 */
esp_err_t wifi_upload_init(void);

#endif