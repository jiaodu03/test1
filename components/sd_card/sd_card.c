#include "sd_card.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "string.h"
#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "ctype.h"

static const char *TAG = "SD_CARD";

// ======================================
// 硬件引脚配置
// ======================================
#define SD_SPI_HOST        VSPI_HOST
#define PIN_CLK            GPIO_NUM_18
#define PIN_MOSI           GPIO_NUM_23
#define PIN_MISO           GPIO_NUM_19
#define PIN_CS             GPIO_NUM_5

// 时钟配置
#define SD_INIT_SPEED      400000
#define SD_DEFAULT_SPEED   4000000

// ======================================
// 内部全局状态
// ======================================
static spi_device_handle_t s_spi = NULL;
static bool s_spi_inited = false;

// 互斥标志：打印/上传互斥
bool g_is_printing = false;
volatile bool g_is_uploading = false;

// FAT32 全局状态
static uint32_t fat_part_start = 0;
static uint32_t fat_fat_start = 0;
static uint32_t fat_data_start = 0;
static uint32_t fat_root_cluster = 0;
static uint8_t  fat_sectors_per_cluster = 0;
static uint8_t  fat_num_fats = 0;
static uint32_t fat_size_sectors = 0;
static bool s_fat_inited = false;

// 簇位图，1 表示已用
static uint8_t *s_cluster_map = NULL;
static uint32_t s_total_clusters = 0;

// 写文件的全局状态，支持追加写
static struct {
    bool is_open;
    uint32_t start_cluster;
    uint32_t current_cluster;
    uint32_t file_size;
    char fname[11];
} s_write_state = {0};

// ======================================
// 底层 SPI 传输（防改写）
// ======================================
static uint8_t spi_transfer(uint8_t data) {
    static uint8_t tx[1], rx[1];
    tx[0] = data;
    rx[0] = 0;
    spi_transaction_t t = {
        .length = 8,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    spi_device_polling_transmit(s_spi, &t);
    return rx[0];
}

// ======================================
// 底层 SPI 传输（批量传输）
// ======================================
static void spi_transfer_bulk(uint8_t *tx, uint8_t *rx, size_t len) {
    spi_transaction_t t = {
        .length = len * 8,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    spi_device_polling_transmit(s_spi, &t);
}

// ======================================
// 响应等待（仅接受最高位为0的字节）
// ======================================
static int sd_wait_response(uint32_t timeout_ms) {
    uint8_t resp;
    uint32_t start = xTaskGetTickCount();
    while ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(timeout_ms)) {
        resp = spi_transfer(0xFF);
        if (resp == 0xFF) continue;
        if ((resp & 0x80) == 0) return resp;
    }
    return -1;
}

// ======================================
// 命令发送
// ======================================
static int sd_send_cmd(uint8_t cmd, uint32_t arg) {
    gpio_set_level(PIN_CS, 0);
    vTaskDelay(1);
    spi_transfer(0xFF);   // 唤醒卡

    spi_transfer(0x40 | cmd);
    spi_transfer(arg >> 24);
    spi_transfer(arg >> 16);
    spi_transfer(arg >> 8);
    spi_transfer(arg);

    uint8_t crc;
    if (cmd == 0) crc = 0x95;
    else if (cmd == 8) crc = 0x87;
    else crc = 0x01;
    spi_transfer(crc);

    return sd_wait_response(100);
}

// ======================================
// 块读取
// ======================================
SD_Status_t sd_read_block(uint32_t block_addr, uint8_t *buf) {
    if (buf == NULL) return SD_ERROR;
    // 重试10次，解决SD卡忙的问题
    for(int retry = 0; retry < 10; retry++) {
        int ret = sd_send_cmd(17, block_addr);
        if (ret == 0) {
            uint32_t start = xTaskGetTickCount();
            uint8_t token = 0;
            while ((xTaskGetTickCount() - start) < 1000) {
                token = spi_transfer(0xFF);
                if (token == 0xFE) break;
                vTaskDelay(1);
            }
            if (token == 0xFE) {
                // 批量读512字节，比单字节快10倍！
                uint8_t tx[512];
                memset(tx, 0xFF, 512);
                spi_transfer_bulk(tx, buf, 512);
                spi_transfer(0xFF);
                spi_transfer(0xFF);
                gpio_set_level(PIN_CS, 1);
                return SD_OK;
            }
        }
        vTaskDelay(10);
        gpio_set_level(PIN_CS, 1);
    }
    ESP_LOGE(TAG, "CMD17重试10次都失败");
    return SD_ERROR;
}

// ======================================
// 块写入
// ======================================
SD_Status_t sd_write_block(uint32_t block_addr, uint8_t *buf) {
    if (buf == NULL) return SD_ERROR;
    // 重试10次，解决SD卡忙的问题
    for(int retry = 0; retry < 10; retry++) {
        int ret = sd_send_cmd(24, block_addr);
        if (ret == 0) {
            spi_transfer(0xFE);
            // 批量写512字节，比单字节快10倍！
            spi_transfer_bulk(buf, NULL, 512);
            spi_transfer(0xFF);
            spi_transfer(0xFF);
            
            uint8_t data_resp = spi_transfer(0xFF);
            if ((data_resp & 0x1F) == 0x05) {
                uint32_t start = xTaskGetTickCount();
                uint8_t busy;
                do {
                    busy = spi_transfer(0xFF);
                    if (busy != 0x00) break;
                    if ((xTaskGetTickCount() - start) > pdMS_TO_TICKS(250)) {
                        gpio_set_level(PIN_CS, 1);
                        return SD_TIMEOUT;
                    }
                } while(1);
                gpio_set_level(PIN_CS, 1);
                return SD_OK;
            }
        }
        vTaskDelay(10);
        gpio_set_level(PIN_CS, 1);
    }
    ESP_LOGE(TAG, "CMD24重试10次都失败");
    return SD_ERROR;
}

// ======================================
// SD 卡初始化
// ======================================
SD_Status_t sd_init(void) {
    ESP_LOGI(TAG, "初始化SD卡...");

    // 清理残留
    if (s_spi != NULL) {
        spi_bus_remove_device(s_spi);
        s_spi = NULL;
    }
    if (s_spi_inited) {
        spi_bus_free(SD_SPI_HOST);
        s_spi_inited = false;
    }

    // 配置 CS
    gpio_config_t io_conf = {
        .pin_bit_mask = 1ULL << PIN_CS,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
    };
    gpio_config(&io_conf);
    gpio_set_level(PIN_CS, 1);
    vTaskDelay(10);

    // 初始化 SPI 总线
    if (!s_spi_inited) {
        spi_bus_config_t buscfg = {
            .mosi_io_num = PIN_MOSI,
            .miso_io_num = PIN_MISO,
            .sclk_io_num = PIN_CLK,
            .quadwp_io_num = -1,
            .quadhd_io_num = -1,
            .max_transfer_sz = 512,
        };
        if (spi_bus_initialize(SD_SPI_HOST, &buscfg, SPI_DMA_CH_AUTO) != ESP_OK) {
            ESP_LOGE(TAG, "SPI总线初始化失败");
            return SD_ERROR;
        }
        s_spi_inited = true;
    }

    // 添加低速设备
    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = SD_INIT_SPEED,
        .mode = 0,
        .spics_io_num = -1,
        .queue_size = 7,
    };
    if (spi_bus_add_device(SD_SPI_HOST, &devcfg, &s_spi) != ESP_OK) {
        ESP_LOGE(TAG, "添加SPI设备失败");
        s_spi = NULL;
        return SD_ERROR;
    }

    // 上电时钟
    for (int i = 0; i < 20; i++) spi_transfer(0xFF);
    vTaskDelay(1);

    // CMD0 重试
    int ret = -1;
    for (int trial = 0; trial < 5; trial++) {
        for (int i = 0; i < 10; i++) spi_transfer(0xFF);
        vTaskDelay(5);
        ret = sd_send_cmd(0, 0);
        if (ret == 1) break;
    }
    if (ret != 1) {
        gpio_set_level(PIN_CS, 1);
        ESP_LOGE(TAG, "CMD0失败, 响应: 0x%02X", ret);
        return SD_NO_CARD;
    }

    // CMD8
    ret = sd_send_cmd(8, 0x1AA);
    if (ret != 1) {
        gpio_set_level(PIN_CS, 1);
        ESP_LOGE(TAG, "CMD8失败: 0x%02X", ret);
        return SD_ERROR;
    }
    for (int i = 0; i < 4; i++) spi_transfer(0xFF); // 吃掉 R7 剩余字节

    // ACMD41
    int timeout = 2000;
    while (timeout--) {
        sd_send_cmd(55, 0);
        ret = sd_send_cmd(41, 0x40000000);
        if (ret == 0) break;
        vTaskDelay(10);
    }
    if (timeout <= 0) {
        gpio_set_level(PIN_CS, 1);
        ESP_LOGE(TAG, "ACMD41超时");
        return SD_TIMEOUT;
    }

    // CMD58
    sd_send_cmd(58, 0);
    for (int i = 0; i < 4; i++) spi_transfer(0xFF);

    // 切换到高速时钟
    spi_bus_remove_device(s_spi);
    devcfg.clock_speed_hz = SD_DEFAULT_SPEED;
    spi_bus_add_device(SD_SPI_HOST, &devcfg, &s_spi);

    gpio_set_level(PIN_CS, 1);
    ESP_LOGI(TAG, "SD卡初始化成功");
    return SD_OK;
}

// ======================================
// FAT32 文件系统
// ======================================
static uint32_t fat_get_next_cluster(uint32_t cluster) {
    static uint8_t block[512];
    uint32_t fat_offset = cluster * 4;
    uint32_t block_num = fat_fat_start + (fat_offset / 512);
    uint32_t block_offset = fat_offset % 512;

    sd_read_block(block_num, block);
    return block[block_offset] | (block[block_offset+1]<<8) | (block[block_offset+2]<<16) | (block[block_offset+3]<<24);
}

static void fat_read_cluster(uint32_t cluster, uint8_t *buf) {
    static uint8_t block[512];
    uint32_t sector = fat_data_start + (cluster - 2) * fat_sectors_per_cluster;
    for (int i = 0; i < fat_sectors_per_cluster; i++) {
        sd_read_block(sector + i, block);
        memcpy(buf + i*512, block, 512);
    }
}

// 检查根目录是否有目录项引用了指定的簇（用于避免分配已被引用的簇）
static bool fat_is_cluster_used_in_root(uint32_t target_cluster) {
    uint32_t cluster = fat_root_cluster;
    static uint8_t cluster_buf[512 * 24];
    if (fat_sectors_per_cluster * 512 > sizeof(cluster_buf)) return false;
    while (cluster < 0x0FFFFFF8) {
        fat_read_cluster(cluster, cluster_buf);
        for (int off = 0; off < 512 * fat_sectors_per_cluster; off += 32) {
            uint8_t *entry = cluster_buf + off;
            if (entry[0] == 0x00) return false; // 目录结束
            if (entry[0] == 0xE5) continue; // 已删除
            if (entry[11] & 0x18) continue; // 卷标或子目录
            uint32_t cluster_low  = entry[26] | (entry[27] << 8);
            uint32_t cluster_high = entry[20] | (entry[21] << 8);
            uint32_t start_cluster = cluster_low | (cluster_high << 16);
            if (start_cluster == target_cluster) return true;
        }
        cluster = fat_get_next_cluster(cluster);
    }
    return false;
}

// 检查目标簇是否出现在任意文件的簇链中（遍历根目录的每个文件）
static bool fat_is_cluster_referenced_by_any_file(uint32_t target_cluster) {
    uint32_t dir_cluster = fat_root_cluster;
    static uint8_t cluster_buf[512 * 24];
    if (fat_sectors_per_cluster * 512 > sizeof(cluster_buf)) return false;
    while (dir_cluster < 0x0FFFFFF8) {
        fat_read_cluster(dir_cluster, cluster_buf);
        for (int off = 0; off < 512 * fat_sectors_per_cluster; off += 32) {
            uint8_t *entry = cluster_buf + off;
            if (entry[0] == 0x00) return false; // 目录结束
            if (entry[0] == 0xE5) continue;
            if (entry[11] & 0x18) continue;
            uint32_t cluster_low  = entry[26] | (entry[27] << 8);
            uint32_t cluster_high = entry[20] | (entry[21] << 8);
            uint32_t start = cluster_low | (cluster_high << 16);
            if (start == 0) continue;
            uint32_t c = start;
            uint32_t safety = 0;
            while (c < 0x0FFFFFF8 && safety++ < s_total_clusters) {
                if (c == target_cluster) return true;
                c = fat_get_next_cluster(c);
            }
        }
        dir_cluster = fat_get_next_cluster(dir_cluster);
    }
    return false;
}

// 标记簇为已用（位图）
static void fat_mark_cluster_used(uint32_t cluster) {
    if (!s_cluster_map) return;
    if (cluster < 2 || cluster >= s_total_clusters) return;
    uint32_t idx = cluster / 8;
    uint8_t bit = cluster % 8;
    s_cluster_map[idx] |= (1 << bit);
}

// 检查位图中的簇是否已用
static bool fat_is_cluster_used(uint32_t cluster) {
    if (!s_cluster_map) return false;
    if (cluster < 2 || cluster >= s_total_clusters) return true; // 保守处理
    uint32_t idx = cluster / 8;
    uint8_t bit = cluster % 8;
    return (s_cluster_map[idx] & (1 << bit)) != 0;
}

// 构建已用簇位图：遍历根目录及所有文件簇链来标记
static void fat_build_used_cluster_map(void) {
    // 计算总簇数：数据区大小 / 簇大小
    uint32_t data_sectors = fat_size_sectors - (fat_data_start - fat_part_start);
    uint32_t clusters = data_sectors / fat_sectors_per_cluster + 2; // 簇号从2开始
    s_total_clusters = clusters;
    size_t map_size = (s_total_clusters + 7) / 8;
    s_cluster_map = (uint8_t*)calloc(1, map_size);
    if (!s_cluster_map) {
        ESP_LOGE(TAG, "fat_build_used_cluster_map: 无法分配位图大小 %u", (unsigned)map_size);
        return;
    }

    // 标记保留簇
    fat_mark_cluster_used(0);
    fat_mark_cluster_used(1);

    // 标记根目录簇链
    uint32_t cluster = fat_root_cluster;
    uint32_t safety = 0;
    while (cluster < 0x0FFFFFF8 && safety++ < s_total_clusters) {
        fat_mark_cluster_used(cluster);
        cluster = fat_get_next_cluster(cluster);
    }

    // 遍历根目录项，标记文件簇链
    cluster = fat_root_cluster;
    static uint8_t cluster_buf[512 * 24];
    if (fat_sectors_per_cluster * 512 > sizeof(cluster_buf)) return;
    while (cluster < 0x0FFFFFF8) {
        fat_read_cluster(cluster, cluster_buf);
        for (int off = 0; off < 512 * fat_sectors_per_cluster; off += 32) {
            uint8_t *entry = cluster_buf + off;
            if (entry[0] == 0x00) goto build_done;
            if (entry[0] == 0xE5) continue;
            if (entry[11] & 0x18) continue;
            uint32_t cluster_low  = entry[26] | (entry[27] << 8);
            uint32_t cluster_high = entry[20] | (entry[21] << 8);
            uint32_t start = cluster_low | (cluster_high << 16);
            if (start == 0) continue;
            uint32_t c = start;
            uint32_t loop_safety = 0;
            while (c < 0x0FFFFFF8 && loop_safety++ < s_total_clusters) {
                fat_mark_cluster_used(c);
                c = fat_get_next_cluster(c);
            }
        }
        cluster = fat_get_next_cluster(cluster);
    }
build_done:
    ESP_LOGI(TAG, "fat_build_used_cluster_map: total_clusters=%u map_bytes=%u", (unsigned)s_total_clusters, (unsigned)((map_size)));
}

SD_Status_t fat_init(void) {
    if (s_fat_inited) return SD_OK;

    static uint8_t block[512];
    ESP_LOGI(TAG, "挂载FAT32...");

    if (sd_read_block(0, block) != SD_OK) {
        ESP_LOGE(TAG, "读取MBR失败");
        return SD_ERROR;
    }

    if (block[510] != 0x55 || block[511] != 0xAA) {
        ESP_LOGE(TAG, "无效MBR签名");
        return SD_INVALID_PARTITION;
    }

    // 扫描分区表
    bool found = false;
    for (int i = 0; i < 4; i++) {
        uint8_t *entry = &block[0x1BE + i * 16];
        if (entry[4] == 0x0B || entry[4] == 0x0C) {
            fat_part_start = entry[8] | (entry[9] << 8) | (entry[10] << 16) | (entry[11] << 24);
            found = true;
            break;
        }
    }

    if (found) {
        if (sd_read_block(fat_part_start, block) != SD_OK) {
            ESP_LOGE(TAG, "读取BPB失败");
            return SD_ERROR;
        }
    } else {
        fat_part_start = 0;
    }

    // 解析 BPB
    if ((block[11] | (block[12] << 8)) != 512) {
        ESP_LOGE(TAG, "不支持扇区大小: %u", block[11] | (block[12] << 8));
        return SD_INVALID_PARTITION;
    }
    fat_sectors_per_cluster = block[13];
    uint16_t reserved_sectors = block[14] | (block[15] << 8);
    fat_num_fats = block[16];
    fat_size_sectors = block[36] | (block[37] << 8) | (block[38] << 16) | (block[39] << 24);
    fat_root_cluster = block[44] | (block[45] << 8) | (block[46] << 16) | (block[47] << 24);

    fat_fat_start = fat_part_start + reserved_sectors;
    fat_data_start = fat_part_start + reserved_sectors + fat_num_fats * fat_size_sectors;

    // ESP_LOGI(TAG, "调试: fat_part_start = %lu", fat_part_start);
    // uint8_t root_sector[512];
    // sd_read_block(fat_data_start, root_sector);
    // ESP_LOGI(TAG, "根目录首扇区(fat_data_start=%lu) 前64字节:", fat_data_start);
    // for (int i = 0; i < 64; i++) {
    //     printf("%02X ", root_sector[i]);
    //     if ((i + 1) % 16 == 0) printf("\n");
    // }

    // 构建已用簇位图以避免依赖可能不一致的FAT表
    fat_build_used_cluster_map();

    s_fat_inited = true;
    ESP_LOGI(TAG, "FAT32挂载成功 (fat_part_start=%lu, fat_fat_start=%lu, fat_data_start=%lu, fat_num_fats=%u, fat_size_sectors=%lu, 簇大小=%u字节)",
             fat_part_start, fat_fat_start, fat_data_start, (unsigned)fat_num_fats, (unsigned long)fat_size_sectors, fat_sectors_per_cluster * 512);
    return SD_OK;
}

uint32_t fat_read_file(const char *filename, uint8_t *buf, uint32_t buf_len) {
    if (!filename || !buf || !buf_len) return 0;

    // 构造 8.3 文件名
    char fname[13] = {0};
    memset(fname, ' ', 11);
    char *dot = strchr(filename, '.');
    if (dot) {
        int name_len = dot - filename;
        if (name_len > 8) name_len = 8;
        for (int j = 0; j < name_len; j++) fname[j] = toupper((unsigned char)filename[j]);
        int ext_len = strlen(dot + 1);
        if (ext_len > 3) ext_len = 3;
        for (int j = 0; j < ext_len; j++) fname[8 + j] = toupper((unsigned char)dot[1 + j]);
    } else {
        int name_len = strlen(filename);
        if (name_len > 8) name_len = 8;
        for (int j = 0; j < name_len; j++) fname[j] = toupper((unsigned char)filename[j]);
    }

    // 遍历根目录
    uint32_t cluster = fat_root_cluster;
    uint32_t file_size = 0, start_cluster = 0;
    while (1) {
        static uint8_t cluster_buf[512 * 24];
        if (fat_sectors_per_cluster * 512 > sizeof(cluster_buf)) return 0;
        fat_read_cluster(cluster, cluster_buf);

        bool found = false;
        for (int off = 0; off < 512 * fat_sectors_per_cluster; off += 32) {
            uint8_t *entry = cluster_buf + off;
            if (entry[0] == 0x00) { found = true; break; }
            if (entry[0] == 0xE5) continue;
            if (entry[11] & 0x18) continue;   // 卷标或子目录

            if (memcmp(entry, fname, 11) == 0) {
                // 修正起始簇号拼接：低16位在26-27，高16位在20-21
                uint32_t cluster_low  = entry[26] | (entry[27] << 8);
                uint32_t cluster_high = entry[20] | (entry[21] << 8);
                start_cluster = cluster_low | (cluster_high << 16);
                file_size = entry[28] | (entry[29] << 8) | (entry[30] << 16) | (entry[31] << 24);
                found = true;
                break;
            }
        }
        if (found) break;
        cluster = fat_get_next_cluster(cluster);
        if (cluster >= 0x0FFFFFF8) {
            ESP_LOGE(TAG, "文件未找到: %s", filename);
            return 0;
        }
    }

    if (!start_cluster) return 0;

    // 读取文件数据
    uint32_t offset = 0;
    cluster = start_cluster;
    while (cluster < 0x0FFFFFF8 && offset < file_size && offset < buf_len) {
        static uint8_t cluster_buf_data[512 * 8];
        if (fat_sectors_per_cluster * 512 > sizeof(cluster_buf_data)) break;
        fat_read_cluster(cluster, cluster_buf_data);

        uint32_t copy_len = file_size - offset;
        if (copy_len > 512 * fat_sectors_per_cluster) copy_len = 512 * fat_sectors_per_cluster;
        if (copy_len > buf_len - offset) copy_len = buf_len - offset;
        memcpy(buf + offset, cluster_buf_data, copy_len);
        offset += copy_len;
        cluster = fat_get_next_cluster(cluster);
    }

    ESP_LOGI(TAG, "读取文件 %s (%lu 字节)", filename, offset);
    return offset;
}

uint32_t fat_read_file_offset(const char *filename, uint8_t *buf, uint32_t len, uint32_t offset_bytes) {
    if (!filename || !buf || !len) return 0;

    // 构造 8.3 文件名
    char fname[13] = {0};
    memset(fname, ' ', 11);
    char *dot = strchr(filename, '.');
    if (dot) {
        int name_len = dot - filename;
        if (name_len > 8) name_len = 8;
        for (int j = 0; j < name_len; j++) fname[j] = toupper((unsigned char)filename[j]);
        int ext_len = strlen(dot + 1);
        if (ext_len > 3) ext_len = 3;
        for (int j = 0; j < ext_len; j++) fname[8 + j] = toupper((unsigned char)dot[1 + j]);
    } else {
        int name_len = strlen(filename);
        if (name_len > 8) name_len = 8;
        for (int j = 0; j < name_len; j++) fname[j] = toupper((unsigned char)filename[j]);
    }

    // 遍历根目录找到目录项
    uint32_t cluster = fat_root_cluster;
    uint32_t file_size = 0, start_cluster = 0;
    while (1) {
        static uint8_t cluster_buf[512 * 24];
        if (fat_sectors_per_cluster * 512 > sizeof(cluster_buf)) return 0;
        fat_read_cluster(cluster, cluster_buf);

        bool found = false;
        for (int off = 0; off < 512 * fat_sectors_per_cluster; off += 32) {
            uint8_t *entry = cluster_buf + off;
            if (entry[0] == 0x00) { found = true; break; }
            if (entry[0] == 0xE5) continue;
            if (entry[11] & 0x18) continue;

            if (memcmp(entry, fname, 11) == 0) {
                uint32_t cluster_low  = entry[26] | (entry[27] << 8);
                uint32_t cluster_high = entry[20] | (entry[21] << 8);
                start_cluster = cluster_low | (cluster_high << 16);
                file_size = entry[28] | (entry[29] << 8) | (entry[30] << 16) | (entry[31] << 24);
                found = true;
                break;
            }
        }
        if (found) break;
        cluster = fat_get_next_cluster(cluster);
        if (cluster >= 0x0FFFFFF8) {
            ESP_LOGE(TAG, "fat_read_file_offset: 文件未找到: %s", filename);
            return 0;
        }
    }

    if (!start_cluster) return 0;
    if (offset_bytes >= file_size) return 0;

    uint32_t cluster_size = fat_sectors_per_cluster * 512;
    uint32_t cluster_index = offset_bytes / cluster_size;
    uint32_t inner_offset = offset_bytes % cluster_size;

    // 跳到起始簇并前进 cluster_index 个簇链
    uint32_t c = start_cluster;
    for (uint32_t i = 0; i < cluster_index; i++) {
        c = fat_get_next_cluster(c);
        if (c >= 0x0FFFFFF8) return 0;
    }

    uint32_t remaining = len;
    uint32_t total_read = 0;
    static uint8_t cluster_buf_data[512 * 8];
    if (cluster_size > sizeof(cluster_buf_data)) return 0;

    // 首簇需要从 inner_offset 开始拷贝
    while (remaining > 0 && c < 0x0FFFFFF8) {
        fat_read_cluster(c, cluster_buf_data);
        uint32_t avail = cluster_size - inner_offset;
        uint32_t to_copy = avail;
        if (to_copy > remaining) to_copy = remaining;
        // 也不要超过文件末尾
        uint32_t max_avail_file = file_size - (offset_bytes + total_read);
        if (to_copy > max_avail_file) to_copy = max_avail_file;
        if (to_copy == 0) break;

        memcpy(buf + total_read, cluster_buf_data + inner_offset, to_copy);
        total_read += to_copy;
        remaining -= to_copy;
        inner_offset = 0; // 后续簇从0开始
        if ((offset_bytes + total_read) >= file_size) break;
        c = fat_get_next_cluster(c);
    }

    ESP_LOGI(TAG, "fat_read_file_offset: %s offset=%lu len=%lu read=%lu", filename, (unsigned long)offset_bytes, (unsigned long)len, (unsigned long)total_read);
    return total_read;
}

// 找空闲的簇
static uint32_t fat_find_free_cluster_from(uint32_t start_cluster) {
    uint32_t cluster = (start_cluster < 2) ? 2 : start_cluster;
    while(cluster < 0x0FFFFFF8) {
        // 一次读一整个FAT块，里面有128个簇的信息
        // 首先使用位图判断是否已被标记为已用
        if (s_cluster_map) {
            while (cluster < s_total_clusters) {
                if (!fat_is_cluster_used(cluster)) {
                        return cluster;
                }
                cluster++;
            }
            break;
        }
        // 退回到原始FAT扫描逻辑（无位图时）
        uint32_t block_num = fat_fat_start + (cluster *4 /512);
        static uint8_t block[512];
        if (sd_read_block(block_num, block) != SD_OK) {
            ESP_LOGE(TAG, "fat_find_free_cluster: 读取FAT块失败 %lu", block_num);
            return 0;
        }

        // 遍历这个块里的所有簇
        for(int i=0; i<512; i+=4) {
            uint32_t val = block[i] | (block[i+1]<<8) | (block[i+2]<<16) | (block[i+3]<<24);
            val &= 0x0FFFFFFF;
            if(val == 0) {
                // 验证所有 FAT 副本在同一位置也为 0，避免单副本不一致导致错误分配
                bool all_zero = true;
                for (uint8_t f = 1; f < fat_num_fats; f++) {
                    uint32_t block_num_f = fat_fat_start + f * fat_size_sectors + (cluster * 4 / 512);
                    static uint8_t block_f[512];
                    if (sd_read_block(block_num_f, block_f) != SD_OK) {
                        ESP_LOGE(TAG, "fat_find_free_cluster: 读取FAT副本失败 %lu", block_num_f);
                        all_zero = false;
                        break;
                    }
                    uint32_t val_f = block_f[i] | (block_f[i+1]<<8) | (block_f[i+2]<<16) | (block_f[i+3]<<24);
                    val_f &= 0x0FFFFFFF;
                    if (val_f != 0) { all_zero = false; break; }
                }
                if (all_zero) {
                    return cluster;
                }
                // 否则继续扫描
            }
            cluster++;
            if(cluster >= 0x0FFFFFF8) break;
        }
    }
    return 0; // 满了
}

// 更新FAT表的下一个簇
static void fat_set_next_cluster(uint32_t cluster, uint32_t next_cluster) {
    static uint8_t block[512];
    uint32_t fat_offset = cluster * 4;
    uint32_t block_index = (fat_offset / 512);
    uint32_t block_offset = fat_offset % 512;

    // 更新所有 FAT 副本，保证副本一致
    for (uint8_t f = 0; f < fat_num_fats; f++) {
        uint32_t block_num = fat_fat_start + f * fat_size_sectors + block_index;
        if (sd_read_block(block_num, block) != SD_OK) {
            ESP_LOGE(TAG, "fat_set_next_cluster: 读取FAT块失败: %lu", block_num);
            continue;
        }
        block[block_offset] = next_cluster & 0xFF;
        block[block_offset+1] = (next_cluster >> 8) & 0xFF;
        block[block_offset+2] = (next_cluster >> 16) & 0xFF;
        block[block_offset+3] = (next_cluster >> 24) & 0xFF;
        if (sd_write_block(block_num, block) != SD_OK) {
            ESP_LOGE(TAG, "fat_set_next_cluster: 写FAT块失败: %lu", block_num);
        }
    }
}

// 写一个簇的数据
static void fat_write_cluster(uint32_t cluster, uint8_t *data, size_t len, size_t offset) {
    if (len == 0 || offset >= fat_sectors_per_cluster * 512) return;

    size_t cluster_size = fat_sectors_per_cluster * 512;
    if (len > cluster_size - offset) len = cluster_size - offset;

    static uint8_t cluster_buf[512 * 24];
    if (cluster_size > sizeof(cluster_buf)) return;

    if (offset > 0 || len < cluster_size) {
        fat_read_cluster(cluster, cluster_buf);
    } else {
        memset(cluster_buf, 0, cluster_size);
    }

    memcpy(cluster_buf + offset, data, len);

    uint32_t sector = fat_data_start + (cluster - 2) * fat_sectors_per_cluster;
    for (int i = 0; i < fat_sectors_per_cluster; i++) {
        sd_write_block(sector + i, cluster_buf + i * 512);
    }
}

// 更新根目录的文件大小
static void fat_update_dir_entry(const char *fname, uint32_t start_cluster, uint32_t file_size) {
    // 构造8.3文件名
    char short_fname[11] = {0};
    memset(short_fname, ' ', 11);
    char *dot = strchr(fname, '.');
    if(dot) {
        int name_len = dot - fname;
        if(name_len >8) name_len=8;
        for(int j=0; j<name_len; j++) short_fname[j] = toupper((unsigned char)fname[j]);
        int ext_len = strlen(dot+1);
        if(ext_len>3) ext_len=3;
        for(int j=0; j<ext_len; j++) short_fname[8+j] = toupper((unsigned char)dot[1+j]);
    } else {
        int name_len = strlen(fname);
        if(name_len>8) name_len=8;
        for(int j=0; j<name_len; j++) short_fname[j] = toupper((unsigned char)fname[j]);
    }

    // 遍历根目录找目录项
    uint32_t cluster = fat_root_cluster;
    while(1) {
        static uint8_t cluster_buf[512 * 24];
        fat_read_cluster(cluster, cluster_buf);
        for(int off=0; off<512*fat_sectors_per_cluster; off+=32) {
            uint8_t *entry = cluster_buf + off;
            if(entry[0] == 0x00 || entry[0] == 0xE5) {
                // 新建文件
                if(entry[0] == 0x00) {
                    memcpy(entry, short_fname, 11);
                    entry[11] = 0x20;
                    entry[26] = start_cluster & 0xFF;
                    entry[27] = (start_cluster >>8) &0xFF;
                    entry[20] = (start_cluster >>16) &0xFF;
                    entry[21] = (start_cluster >>24) &0xFF;
                    entry[28] = file_size &0xFF;
                    entry[29] = (file_size >>8) &0xFF;
                    entry[30] = (file_size >>16) &0xFF;
                    entry[31] = (file_size >>24) &0xFF;
                    fat_write_cluster(cluster, cluster_buf, 512*fat_sectors_per_cluster, 0);
                    return;
                }
                continue;
            }
            if(memcmp(entry, short_fname, 11) ==0) {
                // 覆盖旧文件
                entry[26] = start_cluster & 0xFF;
                entry[27] = (start_cluster >>8) &0xFF;
                entry[20] = (start_cluster >>16) &0xFF;
                entry[21] = (start_cluster >>24) &0xFF;
                entry[28] = file_size &0xFF;
                entry[29] = (file_size >>8) &0xFF;
                entry[30] = (file_size >>16) &0xFF;
                entry[31] = (file_size >>24) &0xFF;
                fat_write_cluster(cluster, cluster_buf, 512*fat_sectors_per_cluster, 0);
                return;
            }
        }
        cluster = fat_get_next_cluster(cluster);
        if(cluster >=0x0FFFFFF8) break;
    }
}

// 写文件的主函数
uint32_t fat_write_file(const char *filename, uint8_t *data, size_t len, bool append) {
    if(!filename || !data || !len) return 0;

    // 第一次写，初始化状态
    if(!append || !s_write_state.is_open) {
        memset(&s_write_state, 0, sizeof(s_write_state));
        uint32_t cluster = fat_find_free_cluster_from(2);
        // 如果目录中已有条目引用了该簇，继续查找下一个空闲簇
        while(cluster != 0) {
            if (!fat_is_cluster_used_in_root(cluster)) break;
            cluster = fat_find_free_cluster_from(cluster + 1);
        }
        if(cluster == 0) return 0;
        s_write_state.start_cluster = cluster;
        s_write_state.current_cluster = cluster;
        s_write_state.file_size = 0;
        // 保存文件名
        char *dot = strchr(filename, '.');
        if(dot) {
            int name_len = dot - filename;
            if(name_len>8) name_len=8;
            for(int j=0; j<name_len; j++) s_write_state.fname[j] = toupper((unsigned char)filename[j]);
            int ext_len = strlen(dot+1);
            if(ext_len>3) ext_len=3;
            for(int j=0; j<ext_len; j++) s_write_state.fname[8+j] = toupper((unsigned char)dot[1+j]);
        } else {
            int name_len = strlen(filename);
            if(name_len>8) name_len=8;
            for(int j=0; j<name_len; j++) s_write_state.fname[j] = toupper((unsigned char)filename[j]);
        }
        s_write_state.is_open = true;
        fat_set_next_cluster(cluster, 0x0FFFFFF8);
        // 标记位图中该起始簇为已用
        fat_mark_cluster_used(cluster);
    }

    // 写数据
    size_t remaining = len;
    uint8_t *ptr = data;
    while(remaining > 0) {
        size_t cluster_size = fat_sectors_per_cluster * 512;
        size_t used_in_cluster = s_write_state.file_size % cluster_size;
        size_t free_in_cluster = cluster_size - used_in_cluster;
        size_t write_len = remaining;
        if(write_len > free_in_cluster) write_len = free_in_cluster;
        
        fat_write_cluster(s_write_state.current_cluster, ptr, write_len, used_in_cluster);

        ptr += write_len;
        remaining -= write_len;
        s_write_state.file_size += write_len;

        // 簇满了分配新的
        if(remaining > 0) {
            uint32_t new_cluster = fat_find_free_cluster_from(s_write_state.current_cluster + 1);
            // 避免分配到已经被任何文件链引用的簇（二次校验，防止位图/FAT不一致）
            while(new_cluster != 0) {
                if (!fat_is_cluster_referenced_by_any_file(new_cluster)) break;
                ESP_LOGW(TAG, "fat_write_file: candidate cluster %u already referenced by a file, skipping", (unsigned)new_cluster);
                new_cluster = fat_find_free_cluster_from(new_cluster + 1);
            }
            if(new_cluster == 0) {
                ESP_LOGE(TAG, "FAT32: 没有空闲簇了！写入中止。");
                s_write_state.is_open = false;   // 强制关闭文件
                break;                           // 跳出循环，函数返回已写入字节数
            }
            fat_set_next_cluster(s_write_state.current_cluster, new_cluster);
            fat_set_next_cluster(new_cluster, 0x0FFFFFF8);
            // 标记新分配簇为已用
            fat_mark_cluster_used(new_cluster);
            s_write_state.current_cluster = new_cluster;
        }
    }

    // 如果文件恰好写满一个簇，提前分配下一个簇，避免后续追加时覆盖当前簇
    {
        size_t cluster_size = fat_sectors_per_cluster * 512;
        if ((s_write_state.file_size > 0) && (s_write_state.file_size % cluster_size) == 0) {
            uint32_t next_cluster = fat_find_free_cluster_from(s_write_state.current_cluster + 1);
            if (next_cluster != 0) {
                fat_set_next_cluster(s_write_state.current_cluster, next_cluster);
                fat_set_next_cluster(next_cluster, 0x0FFFFFF8);
                fat_mark_cluster_used(next_cluster);
                s_write_state.current_cluster = next_cluster;
            } else {
                ESP_LOGE(TAG, "FAT32: 无法分配下一个簇，文件可能不完整");
            }
        }
    }

    // 更新目录项
    fat_update_dir_entry(filename, s_write_state.start_cluster, s_write_state.file_size);
    return len - remaining;
}

// 关闭写，重置状态
void fat_close_write(void) {
    memset(&s_write_state, 0, sizeof(s_write_state));
}

void sd_deinit(void) {
    if (s_spi) {
        spi_bus_remove_device(s_spi);
        s_spi = NULL;
    }
    if (s_spi_inited) {
        spi_bus_free(SD_SPI_HOST);
        s_spi_inited = false;
    }
    fat_part_start = fat_fat_start = fat_data_start = fat_root_cluster = 0;
    fat_sectors_per_cluster = 0;
    s_fat_inited = false;
}

// Debug: 打印根目录的所有短文件名、起始簇和大小
void fat_debug_dump_root(void) {
    uint32_t cluster = fat_root_cluster;
    ESP_LOGI(TAG, "fat_debug_dump_root: root_cluster=%u", (unsigned)fat_root_cluster);
    while (cluster < 0x0FFFFFF8) {
        static uint8_t cluster_buf[512 * 24];
        if (fat_sectors_per_cluster * 512 > sizeof(cluster_buf)) return;
        fat_read_cluster(cluster, cluster_buf);
        for (int off = 0; off < 512 * fat_sectors_per_cluster; off += 32) {
            uint8_t *entry = cluster_buf + off;
            if (entry[0] == 0x00) return; // 目录结束
            if (entry[0] == 0xE5) continue; // 已删除
            if (entry[11] & 0x18) continue; // 卷标或子目录
            char name[13] = {0};
            for (int i = 0; i < 11; i++) name[i] = entry[i];
            uint32_t cluster_low  = entry[26] | (entry[27] << 8);
            uint32_t cluster_high = entry[20] | (entry[21] << 8);
            uint32_t start_cluster = cluster_low | (cluster_high << 16);
            uint32_t file_size = entry[28] | (entry[29] << 8) | (entry[30] << 16) | (entry[31] << 24);
            ESP_LOGI(TAG, "DIR: name='%11s' start=%u size=%u", name, (unsigned)start_cluster, (unsigned)file_size);
        }
        cluster = fat_get_next_cluster(cluster);
    }
}

// 删除文件的API，你调用这个就能删SD卡的文件
SD_Status_t fat_delete_file(const char *filename) {
    if(g_is_uploading || g_is_printing) {
        ESP_LOGE(TAG, "正在打印或上传，不能删除文件");
        return SD_ERROR;
    }
    
    // 构造8.3文件名
    char short_fname[11] = {0};
    memset(short_fname, ' ', 11);
    char *dot = strchr(filename, '.');
    if(dot) {
        int name_len = dot - filename;
        if(name_len>8) name_len=8;
        for(int j=0; j<name_len; j++) short_fname[j] = toupper((unsigned char)filename[j]);
        int ext_len = strlen(dot+1);
        if(ext_len>3) ext_len=3;
        for(int j=0; j<ext_len; j++) short_fname[8+j] = toupper((unsigned char)dot[1+j]);
    } else {
        int name_len = strlen(filename);
        if(name_len>8) name_len=8;
        for(int j=0; j<name_len; j++) short_fname[j] = toupper((unsigned char)filename[j]);
    }

    // 遍历根目录找文件
    uint32_t cluster = fat_root_cluster;
    static uint8_t cluster_buf[512 * 24];
    while(cluster < 0x0FFFFFF8) {
        fat_read_cluster(cluster, cluster_buf);
        for(int off=0; off<512*fat_sectors_per_cluster; off+=32) {
            uint8_t *entry = cluster_buf + off;
            if(entry[0] == 0x00) break;
            if(entry[0] == 0xE5) continue;
            if(memcmp(entry, short_fname, 11) == 0) {
                // 找到文件了
                uint32_t cluster_low  = entry[26] | (entry[27] << 8);
                uint32_t cluster_high = entry[20] | (entry[21] << 8);
                uint32_t start_cluster = cluster_low | (cluster_high << 16);
                
                // 1. 把目录项标记为已删除
                entry[0] = 0xE5;
                fat_write_cluster(cluster, cluster_buf, 512*fat_sectors_per_cluster, 0);
                
                // 2. 把文件的所有簇都标记为空闲
                uint32_t c = start_cluster;
                while(c < 0x0FFFFFF8) {
                    uint32_t next = fat_get_next_cluster(c);
                    // 清空FAT表
                    fat_set_next_cluster(c, 0);
                    // 清空位图
                    if(s_cluster_map) {
                        uint32_t idx = c / 8;
                        uint8_t bit = c % 8;
                        s_cluster_map[idx] &= ~(1 << bit);
                    }
                    c = next;
                }
                
                ESP_LOGI(TAG, "文件删除成功: %s", filename);
                return SD_OK;
            }
        }
        cluster = fat_get_next_cluster(cluster);
    }
    
    ESP_LOGE(TAG, "文件未找到: %s", filename);
    return SD_ERROR;
}

// 文件列表API，调用这个就能拿到SD卡的所有文件，给OLED选文件用
uint32_t fat_list_files(file_info_t *files, uint32_t max_files) {
    if(!files || max_files == 0) return 0;
    uint32_t count = 0;
    
    // 遍历根目录
    uint32_t cluster = fat_root_cluster;
    static uint8_t cluster_buf[512 * 24];
    while(cluster < 0x0FFFFFF8 && count < max_files) {
        fat_read_cluster(cluster, cluster_buf);
        for(int off=0; off<512*fat_sectors_per_cluster && count < max_files; off+=32) {
            uint8_t *entry = cluster_buf + off;
            if(entry[0] == 0x00) return count;
            if(entry[0] == 0xE5) continue;
            if(entry[11] & 0x18) continue; // 跳过卷标
            
            // 把文件信息存下来
            char name[13] = {0};
            memcpy(name, entry, 11);
            strncpy(files[count].name, name, 12);
            
            uint32_t cluster_low  = entry[26] | (entry[27] << 8);
            uint32_t cluster_high = entry[20] | (entry[21] << 8);
            files[count].start_cluster = cluster_low | (cluster_high << 16);
            files[count].size = entry[28] | (entry[29] << 8) | (entry[30] << 16) | (entry[31] << 24);
            
            count++;
        }
        cluster = fat_get_next_cluster(cluster);
    }
    return count;
}
