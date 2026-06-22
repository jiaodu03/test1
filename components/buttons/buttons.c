#include "buttons.h"

static void button_gpio_init(gpio_num_t pin, bool invert_logic) {
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << pin),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = invert_logic ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = invert_logic ? GPIO_PULLDOWN_DISABLE : GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);
}

esp_err_t buttons_init(buttons_handle_t *buttons, button_config_t *configs, uint8_t count) 
{
    if (!buttons) return ESP_ERR_INVALID_ARG;
    
    // 使用默认配置或自定义配置
    if (!configs || count == 0) {
        configs = (button_config_t*)default_button_configs;
        count = DEFAULT_BUTTON_COUNT;
    }
    
    if (count > MAX_BUTTONS) {
        ESP_LOGE(buttons_TAG, "按钮数量超过最大值: %d > %d", count, MAX_BUTTONS);
        return ESP_ERR_INVALID_SIZE;
    }
    
    ESP_LOGI(buttons_TAG, "初始化按钮，数量: %d", count);
    
    // 初始化每个按钮
    for (int i = 0; i < count; i++) {
        buttons->buttons[i].config = configs[i];
        
        // 初始化GPIO
        button_gpio_init(configs[i].pin, configs[i].invert_logic);
        
        // 读取初始状态
        bool initial_state = gpio_get_level(configs[i].pin);
        if (configs[i].invert_logic) {
            initial_state = !initial_state;  // 反转逻辑
        }
        
        buttons->buttons[i].current_state = initial_state;
        buttons->buttons[i].last_state = initial_state;
        buttons->buttons[i].is_pressed = false;
        buttons->buttons[i].is_released = false;
        buttons->buttons[i].is_changed = false;
        
        ESP_LOGI(buttons_TAG, "按钮 %d: %s, 引脚=%d, 类型=%s", 
                 i, configs[i].name, configs[i].pin,
                 configs[i].type == BUTTON_TYPE_NORMAL ? "普通" : "拨杆");
    }
    
    buttons->button_count = count;
    buttons->initialized = true;
    
    ESP_LOGI(buttons_TAG, "按钮初始化完成");
    return ESP_OK;
}

void buttons_deinit(buttons_handle_t *buttons) {
    if (!buttons || !buttons->initialized) return;
    
    buttons->initialized = false;
    buttons->button_count = 0;
    
    ESP_LOGI(buttons_TAG, "按钮已关闭");
}

void buttons_scan(buttons_handle_t *buttons) {
    if (!buttons || !buttons->initialized) return;
    
    for (int i = 0; i < buttons->button_count; i++) {
        button_t *btn = &buttons->buttons[i];
        
        // 保存上一次状态
        btn->last_state = btn->current_state;
        
        // 读取当前状态
        bool raw_state = gpio_get_level(btn->config.pin);
        if (btn->config.invert_logic) {
            raw_state = !raw_state;  // 反转逻辑
        }
        btn->current_state = raw_state;
        
        // 检测状态变化
        btn->is_changed = (btn->current_state != btn->last_state);
        
        if (btn->config.type == BUTTON_TYPE_NORMAL) {
            // 普通按钮：检测按下和释放
            btn->is_pressed = (btn->last_state == false && btn->current_state == true);
            btn->is_released = (btn->last_state == true && btn->current_state == false);
            
            if (btn->is_pressed) {
                ESP_LOGD(buttons_TAG, "按钮 %s 按下", btn->config.name);
            } else if (btn->is_released) {
                ESP_LOGD(buttons_TAG, "按钮 %s 释放", btn->config.name);
            }
        } else {
            // 拨杆按钮：状态变化时记录
            btn->is_pressed = btn->is_changed && btn->current_state;
            btn->is_released = btn->is_changed && !btn->current_state;
            
            if (btn->is_changed) {
                ESP_LOGD(buttons_TAG, "拨杆 %s 切换到: %s", 
                        btn->config.name, btn->current_state ? "ON" : "OFF");
            }
        }
    }
}

bool button_is_pressed(buttons_handle_t *buttons, uint8_t index) {
    if (!buttons || !buttons->initialized || index >= buttons->button_count) {
        return false;
    }
    
    bool pressed = buttons->buttons[index].is_pressed;
    buttons->buttons[index].is_pressed = false;  // 清除标志
    return pressed;
}

bool button_is_released(buttons_handle_t *buttons, uint8_t index) {
    if (!buttons || !buttons->initialized || index >= buttons->button_count) {
        return false;
    }
    
    bool released = buttons->buttons[index].is_released;
    buttons->buttons[index].is_released = false;  // 清除标志
    return released;
}

bool button_is_changed(buttons_handle_t *buttons, uint8_t index) {
    if (!buttons || !buttons->initialized || index >= buttons->button_count) {
        return false;
    }
    
    bool changed = buttons->buttons[index].is_changed;
    buttons->buttons[index].is_changed = false;  // 清除标志
    return changed;
}

bool button_get_state(buttons_handle_t *buttons, uint8_t index) {
    if (!buttons || !buttons->initialized || index >= buttons->button_count) {
        return false;
    }
    
    return buttons->buttons[index].current_state;
}

const char* button_get_name(buttons_handle_t *buttons, uint8_t index) {
    if (!buttons || !buttons->initialized || index >= buttons->button_count) {
        return "UNKNOWN";
    }
    
    return buttons->buttons[index].config.name;
}

void buttons_print_status(buttons_handle_t *buttons) {
    if (!buttons || !buttons->initialized) return;
    
    for (int i = 0; i < buttons->button_count; i++) {
        button_t *btn = &buttons->buttons[i];
        
        if (btn->config.type == BUTTON_TYPE_NORMAL) {
            ESP_LOGI(buttons_TAG, "按钮 %s: %s", 
                    btn->config.name, 
                    btn->current_state ? "按下" : "释放");
        } else {
            ESP_LOGI(buttons_TAG, "拨杆 %s: %s", 
                    btn->config.name, 
                    btn->current_state ? "ON" : "OFF");
        }
    }
}

uint8_t buttons_get_count(buttons_handle_t *buttons) {
    if (!buttons || !buttons->initialized) return 0;
    return buttons->button_count;
}