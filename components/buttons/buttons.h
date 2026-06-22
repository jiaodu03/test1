#ifndef _BUTTONS_H
#define _BUTTONS_H
// 注意：扫描间隔必须在30ms以上

#include "driver/gpio.h"
#include "esp_log.h"

#define buttons_TAG "gamepad_buttons"
#define MAX_BUTTONS 4

typedef enum {
    BUTTON_TYPE_NORMAL,   // 普通点动按钮
    BUTTON_TYPE_SWITCH    // 拨杆按钮
} button_type_t;

// 按钮配置结构
typedef struct {
    gpio_num_t pin;         // GPIO引脚
    button_type_t type;     // 按钮名称
    const char *name;       // 按钮类型
    bool invert_logic;      // 是否反转逻辑（默认按下为低电平）
} button_config_t;

// 按钮状态结构
typedef struct {
    button_config_t config;   // 配置信息
    bool current_state;      // 当前状态
    bool last_state;         // 上一次状态
    bool is_pressed;         // 是否按下（事件）
    bool is_released;        // 是否释放（事件）
    bool is_changed;         // 状态是否变化（事件）
} button_t;

// 按钮管理器句柄
typedef struct {
    button_t buttons[MAX_BUTTONS];  // 按钮数组
    uint8_t button_count;           // 按钮数量
    bool initialized;               // 初始化标志
} buttons_handle_t;

// 默认按钮配置
static const button_config_t default_button_configs[] = {
    // 摇杆按钮
    {GPIO_NUM_15, BUTTON_TYPE_NORMAL, "S", true},
    {GPIO_NUM_17, BUTTON_TYPE_NORMAL, "X", true},
    {GPIO_NUM_4, BUTTON_TYPE_NORMAL, "Q", true},
    {GPIO_NUM_16, BUTTON_TYPE_NORMAL, "T", true},
};

#define DEFAULT_BUTTON_COUNT (sizeof(default_button_configs) / sizeof(default_button_configs[0]))

// 初始化函数
esp_err_t buttons_init(buttons_handle_t *buttons, button_config_t *configs, uint8_t count);
void buttons_deinit(buttons_handle_t *buttons);     

// 扫描函数
void buttons_scan(buttons_handle_t *buttons);

// 获取函数
bool button_is_pressed(buttons_handle_t *buttons, uint8_t index);       // 是否按下事件,单边沿
bool button_is_released(buttons_handle_t *buttons, uint8_t index);      // 是否释放事件，单边沿
bool button_is_changed(buttons_handle_t *buttons, uint8_t index);       // 状态是否变化事件，双边沿
bool button_get_state(buttons_handle_t *buttons, uint8_t index);        // 获取当前状态
const char* button_get_name(buttons_handle_t *buttons, uint8_t index);  // 获取按钮名称

// 工具函数
void buttons_print_status(buttons_handle_t *buttons);                   // 打印所有按钮状态
uint8_t buttons_get_count(buttons_handle_t *buttons);                   // 获取按钮数量

#endif // GAMEPAD_BUTTONS_H