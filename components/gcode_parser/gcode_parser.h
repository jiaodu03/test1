#ifndef __GCODE_PARSER_H__
#define __GCODE_PARSER_H__

#include "stdint.h"
#include "stdbool.h"

// 存储G-code命令的结构体
typedef struct {
    float x;
    float y;
    // 速度,参数F
    float feedrate;
    // 激光功率，参数S
    uint16_t power;
    // 激光开关
    bool laser_on;
    // 当前的G代码类型
    uint8_t g_code; // 0: G0, 1: G1, 2: G2, 3: G3
} gcode_state_t;

// 初始化状态
void gcode_init(gcode_state_t* state);

// 解析一行NC代码，输入一行字符串，输出解析后的状态
bool gcode_parse_line(char* line, gcode_state_t* state);

#endif 
