#include "gcode_parser.h"
#include "stdlib.h"
#include "string.h"
#include "stdio.h"
#include <ctype.h>

// 初始化状态
void gcode_init(gcode_state_t* state)
{
    state->x = 0;
    state->y = 0;
    state->feedrate = 1000.00;  // 默认速度1000mm/min
    state->power = 1000;        // 默认最大功率
    state->laser_on = 0; 
    state->g_code = 1;          // 默认G1直线雕刻
}

// 解析一行NC代码，输入一行字符串，输出解析后的状态
bool gcode_parse_line(char* line, gcode_state_t* state)
{
    // 跳过无数值、空数值、注释
    if(line == NULL || line[0] == '\0' || line[0] == ';') return false;

    // 将行里的小写全部转为大写，统一规范
    for(int i = 0; line[i] != '\0'; i++)
    {
        line[i] = toupper(line[i]);
    }

    char *p = line;
    while(*p != '\0')
    {
        // 跳过空格
        while(*p == ' ') p++;
        // 二次判断有没有到结尾，'\0'
        if(*p == '\0')  break;

        // 拿到当前的指令字符，比如G、M、Y、X、F
        char cmd = *p;
        p++;
        // 跳过后面的数字前的空格
        if(!isdigit((unsigned char)*p)) while(*p == ' ') p++;

        switch(cmd) 
        {
            case 'G': 
            { 
                // G代码：G0快速移动，G1直线雕刻
                uint8_t g = 0;
                sscanf(p, "%hhu", &g);
                state->g_code = g;
                // 跳过这几个数字
                while(isdigit((unsigned char)*p)) p++;
                break;
            }
            case 'M': 
            { 
                // M代码：M3开激光，M5关激光
                uint8_t m = 0;
                sscanf(p, "%hhu", &m);
                if(m == 3) 
                {
                    state->laser_on = true;
                } else if(m ==5) 
                {
                    state->laser_on = false;
                }
                // 跳过数字
                while(isdigit((unsigned char)*p)) p++;
                break;
            }
            case 'X': 
            { 
                // X坐标
                float x = 0.0f;
                sscanf(p, "%f", &x);
                state->x = x;
                // 跳过数字，包括小数点
                while(isdigit((unsigned char)*p) || *p == '.') p++;
                break;
            }
            case 'Y': 
            { 
                // Y坐标
                float y = 0.0f;
                sscanf(p, "%f", &y);
                state->y = y;
                while(isdigit((unsigned char)*p) || *p == '.') p++;
                break;
            }
            case 'F': 
            { 
                // 速度F
                float f = 0.0f;
                sscanf(p, "%f", &f);
                state->feedrate = f;
                while(isdigit((unsigned char)*p) || *p == '.') p++;
                break;
            }
            case 'S': 
            { 
                // 功率S
                uint16_t s = 0;
                sscanf(p, "%hu", &s);
                state->power = s;
                while(isdigit((unsigned char)*p)) p++;
                break;
            }
            default: 
            {
                // 其他指令我们暂时不处理，跳过
                while(*p && *p != ' ') p++;
                break;
            }
        }
    }
    return true;
}
