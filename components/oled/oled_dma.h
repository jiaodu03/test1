#ifndef __OLED_DMA_H
#define __OLED_DMA_H

#include "stdio.h"
#include "stdlib.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// -------------------------- 可配置参数 --------------------------
#define OLED_I2C_HANDLE    I2C_NUM_0   // 你用的I2C句柄
#define OLED_ADDR          0x3C     // OLED的I2C地址，大部分是0x3C，少数是0x3D
#define OLED_DRIVER        SH1106  // 你的驱动芯片：SSD1306 或者 SH1106
// ----------------------------------------------------------------

// 驱动芯片选择
#define SSD1306 1
#define SH1106  2

// OLED尺寸
#define OLED_WIDTH  128
#define OLED_HEIGHT 64
#define OLED_PAGE_NUM (OLED_HEIGHT / 8)  // 8页，每页8行

// 外部显存，所有绘图操作先改这里，然后DMA自动发出去
//extern uint8_t oled_buffer[2][OLED_PAGE_NUM][OLED_WIDTH];

// 函数声明
void OLED_Init(void);
void OLED_Clear(void);
void OLED_DrawPixel(uint8_t x, uint8_t y, uint8_t color, bool highlight);
void OLED_ShowString(uint8_t x, uint8_t y, char *str, bool highlight);
void OLED_UpdateScreen(void);  // 启动DMA自动刷新
uint8_t OLED_IsUpdateDone(void); // 检查DMA是否传输完成
void OLED_DrawProgressBar(uint8_t x, uint8_t y, uint8_t width, uint8_t percent);

#endif