#include "stdio.h"
#include "stdlib.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "driver/ledc.h"
#include <ctype.h>

#include "buttons.h"
#include "oled_dma.h"
#include "wifi_upload.h"
#include "tmc2209.h"
#include "gcode_parser.h"
#include "sd_card.h"

buttons_handle_t my_buttons;
const char* button_name;
uint8_t temp_buf[64];
gcode_state_t state;
volatile bool gcode_task_running = false;

typedef enum{
    FILE_NONE = 0,  // 文件无操作
    FILE_DELETE,    // 删除文件中
    FILE_DEL_OK,    // 删除完成
    FILE_DEL_ERR,   // 删除失败
}file_op_statu_t;
file_op_statu_t file_op_state = FILE_NONE;
bool button_function = 0;
uint32_t oled_2S_time = 0;

// 所有文件列表
file_info_t files[32];
file_info_t files_old[32];
// 总共有多少文件
uint8_t file_count;
// 当前选择文件的索引
int file_now_idx;
// 窗口顶部的索引
int file_top_idx;
// 上次刷新的时间，用来控频
uint32_t last_refresh_tick = 0;

// forward declarations
static void shortname_to_filename(const char *shortname11, char *out, size_t out_len);
static uint32_t get_file_size_by_name(const char *filename);
void oled_file_update(void);
void refresh_file_list(void);


void motor_update_task(void *arg)
{
    while (1)
    {
        TMC2209_Update(&bj_motor_x);
        // 如果你有两个电机：
        // TMC2209_Update(&bj_motor_y);
        vTaskDelay(pdMS_TO_TICKS(10));   // 10ms 一次，减少 CPU 占用，避免 watchdog
    }
}

void gcode_task(void *pvParameters)
{
    // pvParameters is a heap-allocated filename (char*)
    char *filename = (char*)pvParameters;
    if(!filename) {
        vTaskDelete(NULL);
        return;
    }

    gcode_task_running = true;

    uint32_t total_size = get_file_size_by_name(filename);
    if(total_size == 0) {
        ESP_LOGE("GCODE", "找不到文件或文件大小为0: %s", filename);
        free(filename);
        gcode_task_running = false;
        vTaskDelete(NULL);
        return;
    }

    const uint32_t CHUNK = 4096;
    uint8_t *buf = malloc(CHUNK);
    if(!buf) {
        ESP_LOGE("GCODE", "无法分配读缓冲区");
        free(filename);
        gcode_task_running = false;
        vTaskDelete(NULL);
        return;
    }

    gcode_state_t st;
    gcode_init(&st);

    char line[256];
    int line_idx = 0;
    uint32_t processed = 0;
    uint32_t offset = 0;
    uint32_t last_oled_update = 0;
    uint32_t start_time = xTaskGetTickCount();
    char time_str[16] = "Calculating...";
    char coordinate_str[32];
    uint8_t percent = 0;
    sprintf(coordinate_str, "X:%.2f,Y:%.2f,F:%d", st.x, st.y, st.power);

    OLED_Clear();
    char title[] = "Carving...";
    uint8_t title_x = (128 - strlen(title)*6)/2;
    OLED_ShowString(title_x, 0, title, 0);
    OLED_ShowString(0, 8, filename, 0);
    // 画进度条！
    OLED_DrawProgressBar(4, 24, 120, percent);
    // 画百分比
    char pstr[16]; 
    sprintf(pstr, "%d%%", percent);
    OLED_ShowString(50, 32, pstr, 0);
    // 画剩余时间
    OLED_ShowString(0, 40, coordinate_str, 0);
    OLED_ShowString(0, 48, time_str, 0);
    OLED_UpdateScreen();


    while(offset < total_size && gcode_task_running) 
    {
        uint32_t to_read = CHUNK;
        if(offset + to_read > total_size) to_read = total_size - offset;
        uint32_t got = fat_read_file_offset(filename, buf, to_read, offset);
        if(got == 0) {
            ESP_LOGE("GCODE", "读取文件失败: %s", filename);
            break;
        }

        for(uint32_t i=0;i<got;i++) {
            char c = buf[i];
            processed++;
            if(c == '\n' || c == '\r') {
                if(line_idx > 0) {
                    line[line_idx] = '\0';
                    if(gcode_parse_line(line, &st)) {
                        if(st.g_code == 0 || st.g_code == 1) move_to_x(st.x, st.feedrate);
                        ledc_set_duty(LEDC_HIGH_SPEED_MODE, LEDC_CHANNEL_0, st.power);
                        ledc_update_duty(LEDC_HIGH_SPEED_MODE, LEDC_CHANNEL_0);
                    }
                    line_idx = 0;
                }
            } else {
                if(line_idx < (int)sizeof(line)-1) line[line_idx++] = c;
            }
        }

        offset += got;

        uint32_t now = xTaskGetTickCount();
        if(now - last_oled_update > 10) 
        {
            last_oled_update = now;
            // 算进度百分比
            percent = (total_size>0) ? ((uint64_t)processed*100/total_size) : 0;
            // 算剩余时间
            uint32_t elapsed_ms = now - start_time;
            if(elapsed_ms > 10 && processed > 1024)
            {
                // 当前速度：字节/ms
                float speed = (float)processed / elapsed_ms;
                if(speed > 0)
                {
                    uint32_t remain_bytes = total_size - processed;
                    uint32_t remain_ms = (uint32_t)(remain_bytes / speed);
                    uint32_t remain_sec = remain_ms / 1000;
                    uint32_t min = remain_sec / 60;
                    uint32_t sec = remain_sec % 60;
                    sprintf(time_str, "Left: %ld:%02ld", min, sec);
                }
            }

            sprintf(coordinate_str, "X:%.2f,Y:%.2f,F:%d", st.x, st.y, st.power);

            // 清一下旧的进度内容，避免残留
            for(int x=0;x<128;x++) {
                OLED_DrawPixel(x, 24, 0, 0);
                OLED_DrawPixel(x, 39, 0, 0);
            }

            // 画进度条！
            OLED_DrawProgressBar(4, 24, 120, percent);
            // 画百分比
            char pstr[16]; 
            sprintf(pstr, "%d%%", percent);
            OLED_ShowString(50, 32, pstr, 0);
            // 画剩余时间
            OLED_ShowString(0, 40, coordinate_str, 0);
            OLED_ShowString(0, 48, time_str, 0);
            OLED_UpdateScreen();
        }
    }

    free(buf);
    free(filename);

    // 立刻关激光
    ledc_set_duty(LEDC_HIGH_SPEED_MODE, LEDC_CHANNEL_0, 0); 
    ledc_update_duty(LEDC_HIGH_SPEED_MODE, LEDC_CHANNEL_0);

    // 打印完成，显示完成页面
    if(processed >= total_size && gcode_task_running) 
    {
        // 清屏，显示完成
        OLED_Clear();
        OLED_ShowString(40, 20, "Done!", 0);
        OLED_ShowString(20, 36, "Press any key", 0);
        OLED_ShowString(20, 44, "to return", 0);
        OLED_UpdateScreen();

        // 等用户按任意键
        while(1) 
        {
            buttons_scan(&my_buttons);
            // 只要按了任何键，就退出
            if(button_is_pressed(&my_buttons, 0) || button_is_pressed(&my_buttons, 1) ||
               button_is_pressed(&my_buttons, 2) || button_is_pressed(&my_buttons, 3)) {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }

    gcode_task_running = false;
    vTaskDelete(NULL);
}

void app_main() 
{
    ESP_ERROR_CHECK(nvs_flash_init());

    buttons_init(&my_buttons, NULL, 0);
    OLED_Init();
    wifi_upload_init();
    TMC2209_Init(&bj_motor_x);
    sd_init();
    fat_init();
    gcode_init(&state);

    // 加载根目录文件列表（最多32个）并显示
    file_count = fat_list_files(files, 32);
    memcpy(files_old, files, sizeof(files_old));
    file_now_idx = 0;
    file_top_idx = 0;
    oled_file_update();

    ledc_timer_config_t ledc_timer = {
        .speed_mode = LEDC_HIGH_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_8_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = 5000, // 5KHz，激光PWM完美频率
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ledc_timer_config(&ledc_timer);

    ledc_channel_config_t ledc_channel = {
        .gpio_num = GPIO_NUM_2,
        .speed_mode = LEDC_HIGH_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0, // 初始关激光
        .hpoint = 0,
    };
    ledc_channel_config(&ledc_channel);

    xTaskCreate(motor_update_task, "motor_upd", 2048, NULL, tskIDLE_PRIORITY + 1, NULL);

    while(1)
    {
        buttons_scan(&my_buttons);
        refresh_file_list();

        // 上键: index 0, 下键: index 1, 确定键: index 2
        if(button_is_pressed(&my_buttons, 0)) 
        {
            if(button_function == 0)
            {
                // 上键
                if(file_now_idx > 0)
                {
                    file_now_idx--;
                    // 如果选中的文件，跑到窗口的上面去了
                    if(file_now_idx < file_top_idx) file_top_idx = file_now_idx;
                }
            }
            else
            {
                // 删除键
                if(file_op_state == FILE_NONE)
                {
                    SD_Status_t t;
                    char name[13];
                    shortname_to_filename(files[file_now_idx].name, name, sizeof(name));
                    t = fat_delete_file(name);
                    if(t == SD_OK)
                        file_op_state = FILE_DEL_OK;
                    else
                        file_op_state = FILE_DEL_ERR;
                }
                oled_2S_time = xTaskGetTickCount(); 
            }
            oled_file_update();
        }

        if(button_is_pressed(&my_buttons, 1)) 
        {
            if(button_function == 0)
            {
                // 下键
                if(file_now_idx < file_count - 1)
                {
                    file_now_idx++;
                    // 如果选中的文件，跑到窗口的下面去了
                    if(file_now_idx >= file_top_idx + 6) file_top_idx = file_now_idx - 5;
                }
            }
            else
            {
                // 启动键
                if(!gcode_task_running && file_now_idx < file_count)
                {
                    char name[13];
                    memset(name,0,sizeof(name));
                    shortname_to_filename(files[file_now_idx].name, name, sizeof(name));
                    char *s = strdup(name);
                    if(s) 
                    {
                        BaseType_t r = xTaskCreate(gcode_task, "gcode_task", 8192, s, tskIDLE_PRIORITY + 2, NULL);
                        if(r != pdPASS) 
                        {
                            ESP_LOGE("MAIN", "创建gcode_task失败"); 
                            free(s);
                        }
                    }
                }
            }
            oled_file_update();
        }

        if(button_is_pressed(&my_buttons, 2)) 
        {
            // 功能键
            button_function = 1;
            oled_file_update();
        }

        if(button_is_pressed(&my_buttons, 3)) 
        {
            // 停止键
            button_function = 0;
            if(gcode_task_running) 
            {
                TMC2209_Stop(&bj_motor_x); // 立刻停电机
                ledc_set_duty(LEDC_HIGH_SPEED_MODE, LEDC_CHANNEL_0, 0); // 立刻关激光
                ledc_update_duty(LEDC_HIGH_SPEED_MODE, LEDC_CHANNEL_0);
                gcode_task_running = false; // 标记任务结束，打印循环会自动退出
            }
            oled_file_update();
        }

        // 其他按钮调试输出
        for(int i = 0; i < buttons_get_count(&my_buttons); i++) {
            if(button_is_changed(&my_buttons, i)) {
                bool current_state = button_get_state(&my_buttons, i);
                button_name = button_get_name(&my_buttons, i);
                ESP_LOGI("MAIN", "按钮[%d: %s] 改变: %s", i, button_get_name(&my_buttons, i), current_state ? "ON" : "OFF");
            }
        }

        if(file_op_state != FILE_NONE && button_function == 1)
        {
            if((xTaskGetTickCount() - oled_2S_time) > pdMS_TO_TICKS(2000))
            {
                file_op_state = FILE_NONE;
                button_function = 0;
                last_refresh_tick = 0;  
                oled_file_update();
            }
        }

        vTaskDelay(pdMS_TO_TICKS(60));
    }
}

// 将8.3短文件名（11字节，可能包含空格）转换为常规文件名如 "NAME.EXT"
static void shortname_to_filename(const char *shortname11, char *out, size_t out_len)
{
    // shortname11 长度至少11字符
    char name[9] = {0};
    char ext[4] = {0};
    // 拷贝前8字节为name
    for(int i=0;i<8;i++) {
        char c = shortname11[i];
        if(c == ' ') break;
        name[i] = c;
    }
    // 拷贝后3字节为ext
    for(int i=0;i<3;i++) {
        char c = shortname11[8+i];
        if(c == ' ') break;
        ext[i] = c;
    }
    // 构造输出（转小写更友好）
    if(ext[0]) {
        if(out_len > 0) {
            snprintf(out, out_len, "%s.%s", name, ext);
        }
    } else {
        if(out_len > 0) {
            snprintf(out, out_len, "%s", name);
        }
    }
    // nameert to lower-case for nameenience
    for(char *p = out; *p; ++p) *p = tolower((unsigned char)*p);
}

// 通过文件名查找根目录文件大小（返回0表示未找到）
static uint32_t get_file_size_by_name(const char *filename)
{
    file_info_t flist[32];
    uint32_t cnt = fat_list_files(flist, 32);
    char tmp[13];
    for(uint32_t i=0;i<cnt;i++) {
        memset(tmp,0,sizeof(tmp));
        memcpy(tmp, flist[i].name, 11);
        char name[13];
        shortname_to_filename(tmp, name, sizeof(name));
        if(strcmp(name, filename) == 0) return flist[i].size;
    }
    return 0;
}

// oled页面的更新
void oled_file_update(void)
{
    OLED_Clear();

    char oled_buffr[64] = "Select File";
    uint8_t x = (128 - strlen(oled_buffr) * 6) / 2;
    OLED_ShowString(x, 0, oled_buffr, 0);

    if(file_count == 0)
    {
        char str[] = "No File !!";
        OLED_ShowString((128 - sizeof(str)*6) / 2, 24, str, 0);
    }

    if(button_function == 0 && file_count != 0)
    {
        for(int i = 0; i < 6; i++) // 这里后面加判断是否显示进度条
        {
            int file_idx = file_top_idx + i;
            if(file_idx >= file_count)  break ;

            // 把8.3短文件名转成正常的文件名
            char name[13];
            shortname_to_filename(files[file_idx].name, name, sizeof(name));

            char size_str[8];
            uint32_t kb = files[file_idx].size / 1024;
            if(kb > 1024) snprintf(size_str, sizeof(size_str), "%.1fM", kb/1024.0);
            else snprintf(size_str, sizeof(size_str), "%luK", kb);

            uint8_t y = 8 + i*8;
            // 这一行是不是选中的？
            bool is_selected = (file_idx == file_now_idx);
            if(is_selected) 
            {
                for(int py=0; py<8; py++) 
                {
                    for(int x=0; x<128; x++) OLED_DrawPixel(x, y+py, 0, true);
                }
            }

            // 左边画文件名，右边画大小
            OLED_ShowString(0, y, name, is_selected);
            OLED_ShowString(80, y, size_str, is_selected);
        }
        OLED_ShowString(0, 56, "Stop Function Down Up", 0);
    }
    else if(button_function == 1 && file_count != 0)
    {
        char name[13];
        shortname_to_filename(files[file_now_idx].name, name, sizeof(name));

        OLED_Clear();
        switch (file_op_state)
        {
            case FILE_NONE:
                char str[32];
                sprintf(str ,"Function...");
                OLED_ShowString((128 - strlen(str)*6) / 2, 16, str, 0);
                sprintf(str ,"K2=Start   K1=Delete");
                OLED_ShowString((128 - strlen(str)*6) / 2, 48, str, 0);
                sprintf(str ,"%s",name);
                OLED_ShowString((128 - strlen(str)*6) / 2, 32, str, 0);
                break;

            case FILE_DEL_OK:
                char str1[] = "delete file OK!!";
                OLED_ShowString((128 - sizeof(str1)*6) / 2, 24, str1, 0);
                break;

            case FILE_DEL_ERR:
                char str2[] = "delete file ERR!!";
                OLED_ShowString((128 - sizeof(str2)*6) / 2, 24, str2, 0);
                break;
            
            default:
                break;
        }
    }
    
    OLED_UpdateScreen();
}

// 自动刷新文件列表，实时检测SD卡变化
void refresh_file_list(void)
{
    // 1. 保护：如果正在打印/上传，绝对不要碰SD卡，避免冲突！
    if(gcode_task_running || g_is_uploading) {
        return;
    }

    // 2. 控频：最多500ms刷一次，不要太频繁读SD卡
    uint32_t now = xTaskGetTickCount();
    if(now - last_refresh_tick < 500) {
        return;
    }
    last_refresh_tick = now;

    // 3. 重新加载最新的文件列表
    file_info_t files_new[32];
    uint8_t new_count = fat_list_files(files_new, 32);

    // 4. 对比：如果文件列表和上次完全一样，就不用刷新屏幕了！
    if(new_count == file_count) {
        bool changed = false;
        for(int i=0; i<new_count; i++) {
            // 对比文件名和大小，只要有一个不一样，就是有变化
            if(memcmp(files_new[i].name, files_old[i].name, 11) != 0 || 
               files_new[i].size != files_old[i].size) {
                changed = true;
                break;
            }
        }
        if(!changed) {
            return; // 没变化，直接返回，省CPU省屏幕
        }
    }

    // 5. 有变化！更新我们的全局文件列表
    memcpy(files, files_new, sizeof(files));
    memcpy(files_old, files_new, sizeof(files_old));
    file_count = new_count;

    // 6. 边界保护：如果原来选中的文件被删了，自动重置选中到第一个
    if(file_now_idx >= file_count) {
        file_now_idx = 0;
        file_top_idx = 0;
    }

    // 7. 最后更新OLED显示！
    oled_file_update();
}

// #define key_xiao_dou_shi_jian 30
// #define key_chang_an_shi_jian 100

// typedef enum {
//     wei_an_xia,
//     an_xia_xiao_dou,
//     que_ren_an_xia,
//     chang_an_xia
// }key_state_t;

// typedef struct 
// {
//     key_state_t key_state;
//     int key_an_xia_shi_jian;
// }key_t;


// key_t key1;
// bool dian_ping = gpio_read(1);

// void key_update(key_t* key, bool dian_ping)
// {
//     int getTick = getTick();
//     switch(key->key_state)
//     {
//         case wei_an_xia:
//             if(dian_ping == 1)
//             {
//                 key->key_state = an_xia_xiao_dou;
//                 key->key_an_xia_shi_jian = getTick;
//             }
//             break;
//         case an_xia_xiao_dou:
//             if(dian_ping == 0)
//             {
//                 key->key_state = wei_an_xia;
//             }else if(getTick - key->key_an_xia_shi_jian >= key_xiao_dou_shi_jian)
//             {
//                 key->key_state = que_ren_an_xia;
//                 // key->key_state = getTick;
//             }
//             break;
//         case que_ren_an_xia:
//             if(dian_ping == 0)
//             {
//                 // 短按
//                 key->key_state = wei_an_xia;
//                 // 处理短按
//             }else if(getTick - key->key_an_xia_shi_jian >= key_chang_an_shi_jian)
//             {
//                 key->key_state = chang_an_xia;
//             }
//             break;
//         case chang_an_xia:
//             if(dian_ping == 0)
//             {
//                 // 长按
//                 key->key_state = wei_an_xia;
//                 // 处理长按
//             }
//             break;
//     }
// }


// typedef struct 
// {
//     uint8_t g;  // 直线指令
//     uint8_t m;  // 激光状态指令
//     float f;    // 电机运动速度
//     float s;    // 激光功率
//     float x;
//     float y;
// }gcode_t;

// gcode_t my_gcode;


// void gcode(gcode_t* gcode ,uint8_t* data ,uint16_t len)
// {
//     if(gcode == NULL || data == NULL || len == 0)  return;
//     if(*data == '\0' || *data == ';' || *data == ' ') return;

//     uint8_t* p = data; 

//     while (*p != '\0')
//     {
//         uint8_t buf;
//         switch (*p)
//         {
//         case 'g':
//             sscanf(p, "%hhu",buf);
//             gcode->g = buf;
//             while(isdigit((unsigned char)*p)) p++;
//             break;
//         case 'm':
//             sscanf(p, "%hhu",buf);
//             gcode->m = buf;
//             while(isdigit((unsigned char)*p)) p++;
//             break;
//         case 'f':
//             sscanf(p, "%.2f",buf);
//             gcode->f = buf;
//             while(isdigit((unsigned char)*p)) p++;
//             break;
//         case 's':
//             sscanf(p, "%.2f",buf);
//             gcode->s = buf;
//             while(isdigit((unsigned char)*p)) p++;
//             break;
//         case 'x':
//             sscanf(p, "%.2f",buf);
//             gcode->x = buf;
//             while(isdigit((unsigned char)*p)) p++;
//             break;
//         case 'y':
//             sscanf(p, "%.2f",buf);
//             gcode->y = buf;
//             while(isdigit((unsigned char)*p)) p++;
//             break;
        
//         default:
//             while(*p && *p != ' ') p++;
//             break;
//         }
//         while (*p++ == ' ') p++;
//     }
    
// }


// 需要选择2两个按钮引脚，需要确认按钮有几种状态，需要确认结构体中有哪些成员，需要回调函数的函数通用模板（函数指针）
// typedef void (*hui_diao_han_shu) (void);

// typedef enum 
// {
//     key1,
//     key2,
//     key_max,
// }key_cont_t;

// typedef enum
// {
//     wei_an_xia,
//     an_xia_xiao_dou,
//     que_ren_an_xia,
//     chang_an,
//     song_shou,
// }key_zhuang_tai_t;

// typedef struct 
// {
//     key_cont_t pin;
//     hui_diao_han_shu han_shu[6];

//     key_zhuang_tai_t zhuang_tai;
//     uint32_t an_xia_shi_jian;
// }key_data_t;

// #define xiao_dou_shi_jian 30
// #define chang_an_shi_jian 100

// key_data_t my_key = {key_max, {NULL, NULL, NULL}};

// void key_init(void)
// {
//     ;
// }

// void zhu_ce_hui_diao_han_shu(key_data_t *key, key_zhuang_tai_t zhuang_tai ,hui_diao_han_shu han_shu)
// {
//     if(key != NULL || han_shu != NULL) return;

//     key->han_shu[zhuang_tai] = han_shu;
// }

// void hui_diao()
// {
//     printf("按键按下啦！\n");
// }

// void key_scan(void)
// {
//     uint32_t tick = systick();
//     bool dian_ping = gpio_read(1);

//     switch (my_key.zhuang_tai)
//     {
//     case wei_an_xia:
//         if(dian_ping == 1)
//         {
//             my_key.an_xia_shi_jian = tick;
//             my_key.zhuang_tai ++;
//         }
//         break;
//     case an_xia_xiao_dou:
//         if(dian_ping == 1 && (tick - my_key.an_xia_shi_jian >= xiao_dou_shi_jian))
//             my_key.zhuang_tai ++;
//         else if(dian_ping == 0)
//             my_key.zhuang_tai = wei_an_xia;
//         break;
//     case que_ren_an_xia:
//         if(dian_ping == 1 && (tick - my_key.an_xia_shi_jian >= chang_an_shi_jian))
//             my_key.zhuang_tai ++;
//         else
//         {
//             my_key.han_shu[que_ren_an_xia]();
//             my_key.zhuang_tai = song_shou;
//         }
//         break;
//     case chang_an:
//         if(dian_ping == 0)
//             my_key.zhuang_tai ++;
//         else
//         {

//         }
//         break;
//     case song_shou:
//         my_key.zhuang_tai = wei_an_xia;
//         break;
//     default:
//         break;
//     }
// }

// int main()
// {
//     key_init();
//     zhu_ce_hui_diao_han_shu(&my_key, an_xia_xiao_dou, hui_diao);
//     while(1)
//     {
//         key_scan();
//     }
// }

// 按钮状态机，
// #define key_max 6
// #define xiao1dou3shi2jian1 30
// #define chang2an4shi2jian1 100
// typedef enum
// {
//     Wei4An4Xia4,
//     Xiao1Dou3,
//     Que4Ren4An4Xia4,
//     Chang2An4,
//     Song1Shou3,
// }key_zhuang4tai4_t;

// typedef struct 
// {
//     bool key[key_max];
//     key_zhuang4tai4_t key_zhuang4tai4[key_max];
//     uint32_t key_tick[key_max];
// }key_data_t;

// key_data_t my_key;

// void key_scan()
// {
//     for(int i = 0; i < key_max; i++)
//     {
//         uint32_t tick = getTick();
//         my_key.key[i] = read_gpio(i);
//         switch (my_key.key_zhuang4tai4[i])
//         {
//         case Wei4An4Xia4:
//             if(my_key.key[i] == 1) 
//             {
//                 my_key.key_zhuang4tai4[i] ++;
//                 my_key.key_tick[i] = tick;
//             }
//             break;
//         case Xiao1Dou3:
//             if(my_key.key[i] == 0) my_key.key_zhuang4tai4[i] = Wei4An4Xia4;
//             else if(tick - my_key.key_tick[i] >= Xiao1Dou3) my_key.key_zhuang4tai4[i] ++;
//             break;
//         case Que4Ren4An4Xia4:
//             if(my_key.key[i] == 0) 
//             {
//                 my_key.key_zhuang4tai4[i] = Song1Shou3;
//                 // 短按
//             }
//             else if(tick - my_key.key_tick[i] >= Chang2An4) my_key.key_zhuang4tai4[i] ++;
//             break;
//         case Chang2An4:
//             if(my_key.key[i] == 0) 
//             {
//                 my_key.key_zhuang4tai4[i] = Song1Shou3;
//                 // 长按
//             }
//             break;
//         case Song1Shou3:
//             my_key.key_zhuang4tai4[i] = Wei4An4Xia4;
//             break;
        
//         default:
//             break;
//         }
//     }
// }

// 按钮回调函数
// #define key_max 6

// typedef void (*han2shu4) (void);

// typedef struct
// {
//     bool key[key_max];
//     han2shu4 key_han2shu4[key_max];
// }key_tada_t;

// key_tada_t my_key;
// void key1_zhong1duan4hui3diao4han2shu4()
// {
//     ;
// }
// void key2_zhong1duan4hui3diao4han2shu4()
// {
//     ;
// }
// void key3_zhong1duan4hui3diao4han2shu4()
// {
//     ;
// }

// void key_init()
// {
//     my_key.key_han2shu4[0] = key1_zhong1duan4hui3diao4han2shu4;
//     my_key.key_han2shu4[1] = key2_zhong1duan4hui3diao4han2shu4;
//     my_key.key_han2shu4[2] = key3_zhong1duan4hui3diao4han2shu4;
//     my_key.key_han2shu4[2] = NULL;
//     my_key.key_han2shu4[2] = NULL;
//     my_key.key_han2shu4[2] = NULL;
// }

// void key_scan()
// {
//     for(int i = 0; i < key_max; i++)
//     {
//         my_key.key[i] = read_gpio(i);

//         if(my_key.key[i] == 1)
//         {
//             my_key.key_han2shu4[i]();
//         }
//     }
// }

// int main(void)
// {
//     key_init();

//     while (1)
//     {
//         key_scan();
//     }
// }

// 环形缓冲区,re == wr缓冲空，(wr-re)%UART_LEN_MAX == UART_LEN_MAX - 1缓冲为满
// #define UART_LEN_MAX 1000

// typedef struct 
// {
//     uint16_t read;
//     uint16_t write;
//     uint8_t buffer[UART_LEN_MAX];
// }UART_huan3xing3_t;

// UART_huan3xing3_t UART1;

// void uart_get()
// {
//     if((UART1.write - UART1.read)%UART_LEN_MAX == UART_LEN_MAX - 1)
//     {
//         return;
//     }else
//     {
//         UART1.buffer[UART1.write] = uart(1);
//         UART1.write = (UART1.write + 1) % UART_LEN_MAX;
//     } 
// }

// int uart_HXHCQ_scan(char* arr)
// {
//     uint16_t write = UART1.write;
//     uint16_t read = UART1.read;
//     uint16_t data_cnt = (write - read) % UART_LEN_MAX;
//     uint16_t frame_head = 0;
//     uint16_t frame_tail = 0;
//     uint8_t zhen1tou3zhen1wei3[4];
//     if(arr == NULL || data_cnt < 4) return -1;

//     for(int i = 0; i < data_cnt - 1; i++)
//     {
//         uint8_t flag = 0;
//         uint16_t read1 = (read + i) % UART_LEN_MAX;//idx
//         uint16_t read_next = (read1 + 1) % UART_LEN_MAX;//idx
//         // 查找帧头 ## 帧尾 $$
//         if(UART1.buffer[read1] == '#')
//         {
//             frame_head = read1;
//             zhen1tou3zhen1wei3[0] = UART1.buffer[read1];
//             zhen1tou3zhen1wei3[1] = UART1.buffer[read_next];
//             for(int j = i; j < data_cnt - 1; j++)
//             {
//                 uint16_t read2 = (read1 + j) % UART_LEN_MAX;
//                 uint16_t read2_next = (read2 + 1) % UART_LEN_MAX;
//                 if(UART1.buffer[read2] == '$')
//                 {
//                     flag = 1;
//                     frame_tail = read2;
//                     zhen1tou3zhen1wei3[2] = UART1.buffer[read2];
//                     zhen1tou3zhen1wei3[3] = UART1.buffer[read2_next];
//                     break;
//                 }
//             }
//             if(flag == 1) break;
//         }
//     }

//     uint16_t len = (frame_tail - frame_head) % UART_LEN_MAX;

//     if(zhen1tou3zhen1wei3[0] != '#' || zhen1tou3zhen1wei3[3] != '$' || len > data_cnt || len < 4)
//     {
//         return -1;
//     }
        
//     for(int i = 0; i < len; i++)
//     {
//         uint16_t read1 = (frame_head + i) % UART_LEN_MAX;
//         arr[i] = UART1.buffer[read1];
//     }
//     UART1.read = (frame_tail + 1) % UART_LEN_MAX;
//     return len;
// }

// 按键状态机+中断函数
// #define xiao_dou_shi_jian 30
// #define chang_an_shi_jian 100
// #define key_max 4
// typedef void (*zhong_duan_han_shu) (void);
// typedef enum
// {
//     wei_an_xia,
//     xiao_dou,
//     que_ren_an_xia,
//     chang_an,
//     song_shou,
//     status_max,
// }key_status_t;

// typedef struct
// {
//     bool key_pin[key_max];
//     key_status_t key_statu[key_max];
//     uint32_t key_tick[key_max];

//     zhong_duan_han_shu key_zhong_duan[key_max][status_max];
// }key_data_t;

// key_data_t my_key;

// void key_scan(void)
// {
//     uint32_t tick = getTick();
//     for(int i = 0; i < key_max; i++)
//     {
//         my_key.key_pin[i] = getGPIO(i);
//         switch (my_key.key_statu[i])
//         {
//         case wei_an_xia:
//             if(my_key.key_pin[i] == 1)  
//             {
//                 my_key.key_statu[i] ++;
//                 my_key.key_tick[i] = tick;
//             }
//             break;
//         case xiao_dou:
//             if(my_key.key_pin[i] == 0)  my_key.key_statu[i] = wei_an_xia;
//             else if(tick - my_key.key_tick[i] > xiao_dou_shi_jian)   my_key.key_statu[i] ++;
//             break;
//         case que_ren_an_xia:
//             if(my_key.key_pin[i] == 0)
//             {
//                 my_key.key_statu[i] = song_shou;
//                 // 短按
//                 if(my_key.key_zhong_duan[i][que_ren_an_xia] != NULL)
//                     my_key.key_zhong_duan[i][que_ren_an_xia]();
//             }else if(tick - my_key.key_tick[i] > chang_an_shi_jian)  my_key.key_statu[i] ++;
//             break;
//         case chang_an:
//             if(my_key.key_pin[i] == 0)
//             {
//                 my_key.key_statu[i] = song_shou;
//                 // 长按
//                 if(my_key.key_zhong_duan[i][chang_an] != NULL)
//                     my_key.key_zhong_duan[i][chang_an]();
//             }
//             break;
//         case song_shou:
//             my_key.key_statu[i] = wei_an_xia;
//             break;
//         default:
//             break;
//         }
//     }
// }
// void key0_duan_an_zhong_duan()
// {
//     ;
// }
// void key1_duan_an_zhong_duan()
// {
//     ;
// }
// void key2_duan_an_zhong_duan()
// {
//     ;
// }
// void key3_duan_an_zhong_duan()
// {
//     ;
// }
// void key0_chang_an_zhong_duan()
// {
//     ;
// }
// void key1_chang_an_zhong_duan()
// {
//     ;
// }
// void key2_chang_an_zhong_duan()
// {
//     ;
// }
// void key3_chang_an_zhong_duan()
// {
//     ;
// }

// void key_init(void)
// {
//     for(int i = 0; i < key_max; i++)
//     {
//         my_key.key_pin[i] = 0;
//         my_key.key_statu[i] = wei_an_xia;
//         my_key.key_tick[i] = 0;
//     }
//     my_key.key_zhong_duan[0][que_ren_an_xia] = key0_duan_an_zhong_duan;
//     my_key.key_zhong_duan[1][que_ren_an_xia] = key1_duan_an_zhong_duan;
//     my_key.key_zhong_duan[2][que_ren_an_xia] = key2_duan_an_zhong_duan;
//     my_key.key_zhong_duan[3][que_ren_an_xia] = key3_duan_an_zhong_duan;
//     my_key.key_zhong_duan[0][chang_an] = key0_chang_an_zhong_duan;
//     my_key.key_zhong_duan[1][chang_an] = key1_chang_an_zhong_duan;
//     my_key.key_zhong_duan[2][chang_an] = key2_chang_an_zhong_duan;
//     my_key.key_zhong_duan[3][chang_an] = key3_chang_an_zhong_duan;
// }

// 串口环形缓冲区,re = wr 空，wr + 1 = re 满
// #define UART_LEN_MAX 500
// typedef struct 
// {
//     uint16_t read;
//     uint16_t write;
//     uint8_t buffer[UART_LEN_MAX];
// }UART_tada_t;
// UART_tada_t uart1;
// void UART_RX()
// {
//     if((uart1.write + 1) % UART_LEN_MAX == uart1.read )  return;
//     uart1.buffer[uart1.write] = uart(1);
//     uart1.write = (uart1.write + 1) % UART_LEN_MAX;
// }
// int zhen_tou_zhen_wei(uint16_t re, uint16_t uart_count, uint16_t *re1)
// {
//     for(uint16_t i = 0; i < uart_count; i++)
//     {
//         uint16_t re_idx = (re + i) % UART_LEN_MAX;
//         uint16_t re_next = (re_idx + 1) % UART_LEN_MAX;
//         if(uart1.buffer[re_idx] == '#' && uart1.buffer[re_next] == '#')
//         {
//             for(uint16_t j = i; j < uart_count; j++)
//             {
//                 uint16_t re_idx1 = (re + j) % UART_LEN_MAX;
//                 uint16_t re_next1 = (re_idx1 + 1) % UART_LEN_MAX;
//                 if(uart1.buffer[re_idx1] == '$' && uart1.buffer[re_next1] == '$') 
//                 {
//                     *re1 = re_idx;
//                     if(re_next1 > re_idx) return re_next1 - re_idx + 1;
//                     else return UART_LEN_MAX - re_idx + re_next1 + 1;

//                 }
//             }
//         }
//     }
//     return 0;
// }
// void UART_scan(char *arr)
// {
//     if(arr == NULL) return;

//     uint16_t re = uart1.read;
//     uint16_t wr = uart1.write;
//     uint16_t re1 = 0;
//     uint16_t uart_count;
//     if (wr >= re)
//         uart_count = wr - re;
//     else
//         uart_count = UART_LEN_MAX - re + wr;

//     uint16_t len = zhen_tou_zhen_wei(re,uart_count,re1);

//     if(len < 4 || len > UART_LEN_MAX) return;
//     for(uint16_t i = 0; i < len; i++)
//     {
//         uint16_t re_idx = (re1 + i) % UART_LEN_MAX;
//         arr[i] = uart1.buffer[re_idx];
//     }
//     arr[len] = '\0'; // 增强代码健壮性，添加终止符
//     uart1.read = (re1 + len) % UART_LEN_MAX;
// }

// // 按键状态机+中断事件
// #define key_len_max 4
// #define xiao_dou_shi_jian 50
// #define chang_an_shi_jian 200
// typedef enum
// {
//     wei_an_xia,
//     xiao_dou,
//     que_ren_an_xia,
//     chang_an,
//     song_shou,
//     len_max,
// }key_data_t;

// typedef void (*zhong_duan_han_shu) ();

// typedef struct 
// {
//     key_data_t key_data[key_len_max];
//     uint32_t key_tick[key_len_max];

//     zhong_duan_han_shu key_zhong_duan[key_len_max][len_max];
// }key_t;

// key_t key;

// void key0_duan_an_zhong_duan()
// {
//     ;
// }
// void key1_duan_an_zhong_duan()
// {
//     ;
// }
// void key2_duan_an_zhong_duan()
// {
//     ;
// }
// void key3_duan_an_zhong_duan()
// {
//     ;
// }
// void key0_chang_an_zhong_duan()
// {
//     ;
// }
// void key1_chang_an_zhong_duan()
// {
//     ;
// }
// void key2_chang_an_zhong_duan()
// {
//     ;
// }
// void key3_chang_an_zhong_duan()
// {
//     ;
// }

// void key_scan()
// {
//     uint32_t tick = getTick();

//     for(int i = 0; i < key_len_max; i++)
//     {
//         bool dian_pin = getGpio(i);
//         switch (key.key_data[i])
//         {
//         case wei_an_xia:
//             if(dian_pin == 1)
//             {
//                 key.key_tick[i] = tick;
//                 key.key_data[i] = xiao_dou;
//             }
//             break;
//         case xiao_dou:
//             if(dian_pin == 0)
//             {
//                 key.key_data[i] = wei_an_xia;
//             }
//             else if (tick - key.key_tick[i] > xiao_dou_shi_jian)
//                 key.key_data[i] = que_ren_an_xia;
//             break;
//         case que_ren_an_xia:
//             if(dian_pin == 0)
//             {
//                 // 短按
//                 key.key_data[i] = song_shou;
//                 key.key_zhong_duan[i][que_ren_an_xia]();
//             }
//             else if(tick - key.key_tick[i] > chang_an_shi_jian)
//             {
//                 key.key_data[i] = chang_an;
//                 break;
//             }
//             break;
//         case chang_an:
//             if(dian_pin == 0)
//             {
//                 // 长按
//                 key.key_data[i] = song_shou;
//                 key.key_zhong_duan[i][chang_an]();
//             }
//             break;
//         case song_shou:
//             key.key_data[i] = wei_an_xia;
//             break;
        
//         default:
//             break;
//         }
//     }
// }

// void key_init(void)
// {
//     for(int i = 0; i < key_len_max; i++)
//     {
//         key.key_data[i] = wei_an_xia;
//         key.key_tick[i] = 0;
//     }
//     key.key_zhong_duan[0][que_ren_an_xia] = key0_duan_an_zhong_duan;
//     key.key_zhong_duan[1][que_ren_an_xia] = key1_duan_an_zhong_duan;
//     key.key_zhong_duan[2][que_ren_an_xia] = key2_duan_an_zhong_duan;
//     key.key_zhong_duan[3][que_ren_an_xia] = key3_duan_an_zhong_duan;
//     key.key_zhong_duan[0][chang_an] = key0_chang_an_zhong_duan;
//     key.key_zhong_duan[1][chang_an] = key1_chang_an_zhong_duan;
//     key.key_zhong_duan[2][chang_an] = key2_chang_an_zhong_duan;
//     key.key_zhong_duan[3][chang_an] = key3_chang_an_zhong_duan;
// }

// // 串口环形缓冲区,write = read 空，write + 1 = read;
// #define uart_len_max 4096
// typedef struct 
// {
//     uint32_t read;
//     uint32_t write;
//     char buffer[uart_len_max];
// }uart_buffer_t;

// uart_buffer_t uart1;

// void getUART()
// {
//     if((uart1.write + 1) % uart_len_max == uart1.read)  return;

//     uart1.buffer[uart1.write] = getUart();
//     uart1.write ++;
//     uart1.write %= uart_len_max;
// }

// int uart_string(uint32_t *re1)
// {
//     uint32_t read = uart1.read;
//     uint32_t write = uart1.write;
//     uint32_t len = (write - read) % uart_len_max;

//     if(len < 4) return 0;

//     for(int i = 0; i < len - 1; i++)
//     {
//         uint32_t read1 = (read + i) % uart_len_max;
//         uint32_t read1_next = (read1 + 1) % uart_len_max;
//         if(uart1.buffer[read1] == '#' && uart1.buffer[read1_next] == '#')
//         {
//             for(int j = i; j < len - 1; j ++)
//             {
//                 uint32_t read2 = (read + j) % uart_len_max;
//                 uint32_t read2_next = (read2 + 1) % uart_len_max;
//                 if(uart1.buffer[read2] == '$' && uart1.buffer[read2_next] == '$')
//                 {
//                     *re1 = read1;
//                     return (read2_next - read1 + 1) % uart_len_max;
//                 }
//             }
//             break;
//         }
//     }
//     return 0;
// }

// int uart_scan(char *arr)
// {
//     if(arr == NULL) return -1;

//     uint32_t read1 = 0;
//     int len = uart_string(&read1);

//     if(len == 0 || len > uart_len_max) return 0;

//     for(int i = 0; i < len; i ++)
//     {
//         uint16_t re1 = (read1 + i) % uart_len_max;
//         arr[i] = uart1.buffer[re1];
//     }

//     uart1.read = (read1 + len) % uart_len_max;
//     return len;
// }
