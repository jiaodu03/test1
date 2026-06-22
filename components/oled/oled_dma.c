#include "oled_dma.h"
#include "font.h"
#include <stdio.h>
#include <string.h>
#include "driver/i2c.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "sd_card.h"
#include "esp_log.h"

// 互斥锁：保护显示缓冲区，防止多线程同时修改
static SemaphoreHandle_t oled_mutex = NULL;

// 双缓冲区（双帧缓冲）
// 两块屏幕缓冲区：一块用于绘制(draw)，一块用于DMA显示(display)
// DRAM_ATTR：放在内部RAM，满足DMA传输要求
static uint8_t DRAM_ATTR oled_buffer[2][OLED_PAGE_NUM][OLED_WIDTH];

// 当前正在绘制的缓冲区索引
static volatile uint8_t draw_idx = 0;
// 当前正在DMA显示的缓冲区索引
static volatile uint8_t display_idx = 1;

// DMA传输状态：1=忙 0=空闲
static volatile uint8_t oled_dma_busy = 0;

// DMA发送缓冲区：第0字节固定为0x40（表示I2C数据标志），后面128字节放像素数据
static uint8_t DRAM_ATTR s_tx_buf[129] = {0x40};

/**
 * @brief 向OLED发送指令
 * @param cmd 要发送的命令字节
 */
static void OLED_WriteCmd(uint8_t cmd)
{
    // 0x00 表示“这是命令”，后面跟着具体指令
    uint8_t data[2] = {0x00, cmd};
    i2c_master_write_to_device(OLED_I2C_HANDLE, OLED_ADDR, data, sizeof(data), 100);
}

// SSD1306 驱动芯片初始化命令序列
static void OLED_Init_SSD1306(void)
{
    OLED_WriteCmd(0xAE);
    OLED_WriteCmd(0xD5);
    OLED_WriteCmd(0x80);
    OLED_WriteCmd(0xA8);
    OLED_WriteCmd(0x3F);
    OLED_WriteCmd(0xD3);
    OLED_WriteCmd(0x00);
    OLED_WriteCmd(0x40);
    OLED_WriteCmd(0x8D);
    OLED_WriteCmd(0x14);
    OLED_WriteCmd(0x20);
    OLED_WriteCmd(0x02);
    OLED_WriteCmd(0xA1);
    OLED_WriteCmd(0xC8);
    OLED_WriteCmd(0xDA);
    OLED_WriteCmd(0x12);
    OLED_WriteCmd(0x81);
    OLED_WriteCmd(0xCF);
    OLED_WriteCmd(0xD9);
    OLED_WriteCmd(0xF1);
    OLED_WriteCmd(0xDB);
    OLED_WriteCmd(0x40);
    OLED_WriteCmd(0xA4);
    OLED_WriteCmd(0xA6);
    OLED_WriteCmd(0xAF);
}

// SH1106 驱动芯片初始化命令序列
static void OLED_Init_SH1106(void)
{
    OLED_WriteCmd(0xAE);
    OLED_WriteCmd(0xD5);
    OLED_WriteCmd(0x80);
    OLED_WriteCmd(0xA8);
    OLED_WriteCmd(0x3F);
    OLED_WriteCmd(0xD3);
    OLED_WriteCmd(0x00);
    OLED_WriteCmd(0x40);
    OLED_WriteCmd(0x8D);
    OLED_WriteCmd(0x14);
    OLED_WriteCmd(0x20);
    OLED_WriteCmd(0x02);
    OLED_WriteCmd(0xA1);
    OLED_WriteCmd(0xC8);
    OLED_WriteCmd(0xDA);
    OLED_WriteCmd(0x12);
    OLED_WriteCmd(0x81);
    OLED_WriteCmd(0xCF);
    OLED_WriteCmd(0xD9);
    OLED_WriteCmd(0xF1);
    OLED_WriteCmd(0xDB);
    OLED_WriteCmd(0x40);
    OLED_WriteCmd(0xA4);
    OLED_WriteCmd(0xA6);
    OLED_WriteCmd(0xAF);
}

/**
 * @brief OLED初始化（I2C+DMA+双缓冲）
 */
void OLED_Init(void)
{
    // 1. 配置I2C主机模式（支持DMA）
    i2c_config_t i2c_config = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = GPIO_NUM_21,
        .scl_io_num = GPIO_NUM_22,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,    // 开启内部上拉
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = 400000,             // I2C速度：400K
    };
    ESP_ERROR_CHECK(i2c_param_config(OLED_I2C_HANDLE, &i2c_config));

    // 安装I2C驱动，中断放入IRAM，支持DMA
    ESP_ERROR_CHECK(i2c_driver_install(OLED_I2C_HANDLE, I2C_MODE_MASTER, 0, 0, ESP_INTR_FLAG_IRAM));

    // 2. 等待OLED上电稳定
    vTaskDelay(pdMS_TO_TICKS(100));

    // 根据宏定义选择驱动芯片
    #if OLED_DRIVER == SSD1306
        OLED_Init_SSD1306();
    #elif OLED_DRIVER == SH1106
        OLED_Init_SH1106();
    #endif

    // 3. 初始化双缓冲索引，清空两块显示缓冲区
    draw_idx = 0;
    display_idx = 1;
    memset(oled_buffer[draw_idx], 0, sizeof(oled_buffer[draw_idx]));
    memset(oled_buffer[display_idx], 0, sizeof(oled_buffer[display_idx]));

    // 创建互斥锁
    oled_mutex = xSemaphoreCreateMutex();
}

/**
 * @brief 清空当前绘制缓冲区（加锁安全）
 */
void OLED_Clear(void)
{
    xSemaphoreTake(oled_mutex, portMAX_DELAY);
    memset(oled_buffer[draw_idx], 0, sizeof(oled_buffer[draw_idx]));
    xSemaphoreGive(oled_mutex);
}

/**
 * @brief 内部画点函数（不加锁，给内部API调用）
 */
static void _OLED_DrawPixel(uint8_t x, uint8_t y, uint8_t color, bool highlight) {
    // 超出屏幕范围直接返回
    if(x >= OLED_WIDTH || y >= OLED_HEIGHT) return;

    // 高亮模式：颜色取反
    if(highlight) color = !color;

    // 计算页地址和位地址
    uint8_t page = y / 8;
    uint8_t bit  = y % 8;

    if(color)
        oled_buffer[draw_idx][page][x] |= (1 << bit);  // 点亮
    else
        oled_buffer[draw_idx][page][x] &= ~(1 << bit); // 熄灭
}

/**
 * @brief 外部画点函数（线程安全）
 */
void OLED_DrawPixel(uint8_t x, uint8_t y, uint8_t color, bool highlight) {
    xSemaphoreTake(oled_mutex, portMAX_DELAY);
    _OLED_DrawPixel(x, y, color, highlight);
    xSemaphoreGive(oled_mutex);
}

/**
 * @brief 在OLED上显示字符串（6x8字体）
 * @param highlight true=反色高亮
 */
void OLED_ShowString(uint8_t x, uint8_t y, char *str, bool highlight)
{
    xSemaphoreTake(oled_mutex, portMAX_DELAY);

    while(*str) {
        // 超出宽度自动换行
        if(x > OLED_WIDTH - 6) {
            x = 0;
            y += 8;
        }
        // 超出高度停止绘制
        if(y > OLED_HEIGHT - 8) break;
        
        uint8_t page = y / 8;
        // 逐个字节取字模并写入缓冲区
        for(uint8_t i = 0; i < 6; i++) {
            uint8_t font_byte = Font8x16[*str - 32][i];
            // 反色模式
            if(highlight) {
                font_byte = ~font_byte;
            }
            oled_buffer[draw_idx][page][x+i] = font_byte;
        }
        x += 6;
        str++;
    }

    xSemaphoreGive(oled_mutex);
}

/**
 * @brief 绘制进度条
 * @param percent 0~100
 */
void OLED_DrawProgressBar(uint8_t x, uint8_t y, uint8_t width, uint8_t percent) 
{
    xSemaphoreTake(oled_mutex, portMAX_DELAY);

    // 画上下边框
    for(int i=0; i<width; i++) {
        _OLED_DrawPixel(x+i, y, 1, 0);
        _OLED_DrawPixel(x+i, y+7, 1, 0);
    }
    // 画左右边框
    _OLED_DrawPixel(x, y+1, 1, 1);
    _OLED_DrawPixel(x, y+6, 1, 1);
    _OLED_DrawPixel(x+width-1, y+1, 1, 0);
    _OLED_DrawPixel(x+width-1, y+6, 1, 0);
    
    // 计算填充宽度
    uint8_t fill_width = (width - 2) * percent / 100;
    // 填充进度
    for(int i=0; i<fill_width; i++) {
        for(int j=1; j<7; j++) {
            _OLED_DrawPixel(x+1+i, y+j, 1, 0);
        }
    }

    xSemaphoreGive(oled_mutex);
}

/**
 * @brief 将缓冲区内容刷新到屏幕（DMA非阻塞传输）
 * 采用双缓冲：切换draw/display索引，再把display缓冲区送出
 */
void OLED_UpdateScreen(void)
{
    xSemaphoreTake(oled_mutex, portMAX_DELAY);

    // 如果DMA正在传输，直接退出
    if(oled_dma_busy) {
        xSemaphoreGive(oled_mutex);
        return;
    }

    // 交换双缓冲：切换绘制和显示的缓冲区
    uint8_t temp_idx = draw_idx;
    draw_idx = display_idx;
    display_idx = temp_idx;

    oled_dma_busy = 1;

    // 逐页发送到OLED（DMA方式，CPU不阻塞）
    for(int i = 0; i < OLED_PAGE_NUM; i++) {
        // 设置页地址
        #if OLED_DRIVER == SSD1306
            OLED_WriteCmd(0xB0 + i);
            OLED_WriteCmd(0x00);
            OLED_WriteCmd(0x10);
        #elif OLED_DRIVER == SH1106
            OLED_WriteCmd(0xB0 + i);
            OLED_WriteCmd(0x02);
            OLED_WriteCmd(0x10);
        #endif
        
        // 复制像素到DMA发送缓冲区
        memcpy(s_tx_buf + 1, oled_buffer[display_idx][i], OLED_WIDTH);
        // 通过I2C发送（DMA自动完成）
        i2c_master_write_to_device(OLED_I2C_HANDLE, OLED_ADDR, s_tx_buf, sizeof(s_tx_buf), 100);
    }

    oled_dma_busy = 0;
    xSemaphoreGive(oled_mutex);
}

/**
 * @brief 查询屏幕DMA刷新是否完成
 * @return 1=完成 0=忙
 */
uint8_t OLED_IsUpdateDone(void)
{
    return !oled_dma_busy;
}
