#include "tmc2209.h"
#include <FastAccelStepper.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <sys/time.h>
#include "esp_log.h"

#define SCREW_LEAD 8.0f   // 螺距，单位
//  可调   加速度  

// ========== 全局 FastAccelStepper 引擎（所有电机共享） ==========
static FastAccelStepperEngine engine;
static bool engine_initialized = false;
static float current_x = 0.0f;

BY_HandleTypeDef bj_motor_x = 
{
    // 引脚
    .DIR_PIN = GPIO_NUM_27,
    .STEP_PIN = GPIO_NUM_26,
    .MS1_PIN = GPIO_NUM_12,
    .MS2_PIN = GPIO_NUM_25,
    .MS3_PIN = GPIO_NUM_33,
    .EN_PIN = GPIO_NUM_32,
};


// 获取微秒时间（用于角度估算）
static int64_t get_time_us(void) {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (int64_t)tv.tv_sec * 1000000LL + tv.tv_usec;
}

// 根据细分设置 MS1~MS3 引脚（TMC2209 真值表）
static void set_microstep_pins(BY_HandleTypeDef* motor) {
    switch(motor->ms) {
        case MICROSTEP_1:    // 000
            gpio_set_level(motor->MS1_PIN, 0);
            gpio_set_level(motor->MS2_PIN, 0);
            gpio_set_level(motor->MS3_PIN, 0);
            break;
        case MICROSTEP_2:    // 001
            gpio_set_level(motor->MS1_PIN, 1);
            gpio_set_level(motor->MS2_PIN, 0);
            gpio_set_level(motor->MS3_PIN, 0);
            break;
        case MICROSTEP_4:    // 010
            gpio_set_level(motor->MS1_PIN, 0);
            gpio_set_level(motor->MS2_PIN, 1);
            gpio_set_level(motor->MS3_PIN, 0);
            break;
        case MICROSTEP_8:    // 011
            gpio_set_level(motor->MS1_PIN, 1);
            gpio_set_level(motor->MS2_PIN, 1);
            gpio_set_level(motor->MS3_PIN, 0);
            break;
        case MICROSTEP_16:   // 111
            gpio_set_level(motor->MS1_PIN, 1);
            gpio_set_level(motor->MS2_PIN, 1);
            gpio_set_level(motor->MS3_PIN, 1);
            break;
        case MICROSTEP_32:   // 100
            gpio_set_level(motor->MS1_PIN, 0);
            gpio_set_level(motor->MS2_PIN, 0);
            gpio_set_level(motor->MS3_PIN, 1);
            break;
        case MICROSTEP_64:   // 101
            gpio_set_level(motor->MS1_PIN, 1);
            gpio_set_level(motor->MS2_PIN, 0);
            gpio_set_level(motor->MS3_PIN, 1);
            break;
        case MICROSTEP_128:  // 110
            gpio_set_level(motor->MS1_PIN, 0);
            gpio_set_level(motor->MS2_PIN, 1);
            gpio_set_level(motor->MS3_PIN, 1);
            break;
        default:             // 默认 16 细分
            gpio_set_level(motor->MS1_PIN, 1);
            gpio_set_level(motor->MS2_PIN, 1);
            gpio_set_level(motor->MS3_PIN, 1);
            break;
    }
}

// 计算每转步数
static uint32_t calc_steps_per_rev(MicroStep_TypeDef ms) {
    return (uint32_t)(360.0f / (STEP_ANGLE / (float)ms));
}

// ------------------- 电机初始化 -------------------
void TMC2209_Init(BY_HandleTypeDef* BJ_MOTOR) 
{
    // 1. 初始化引擎（仅第一次调用时执行）
    if (!engine_initialized) {
        engine.init();
        engine_initialized = true;
    }

    // 2. 初始化 GPIO（MS1~3, EN, DIR）
    gpio_config_t io_conf = {
        .pin_bit_mask = 
            (1ULL << BJ_MOTOR->DIR_PIN) |
            (1ULL << BJ_MOTOR->MS1_PIN) |
            (1ULL << BJ_MOTOR->MS2_PIN) |
            (1ULL << BJ_MOTOR->MS3_PIN) |
            (1ULL << BJ_MOTOR->EN_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);

    // 3. 创建 FastAccelStepper 对象，绑定到 STEP 引脚
    BJ_MOTOR->stepper = engine.stepperConnectToPin(BJ_MOTOR->STEP_PIN);
    if (BJ_MOTOR->stepper == NULL) {
        // 错误处理：可在此处打印日志
        ESP_LOGE("TMC2209", "stepperConnectToPin failed for pin %d", BJ_MOTOR->STEP_PIN);
        return;
    }

    // 4. 设置方向引脚和使能引脚（让库自动管理）
    //    TMC2209: EN 低有效，DIR 由 Forward/Backward 决定
    BJ_MOTOR->stepper->setDirectionPin(BJ_MOTOR->DIR_PIN);
    BJ_MOTOR->stepper->setEnablePin(BJ_MOTOR->EN_PIN, true); // true: EN 低有效 enables stepper

    // 5. 初始电机参数
    BJ_MOTOR->now_angle = 0.0f;
    BJ_MOTOR->target_angle = 0.0f;
    BJ_MOTOR->mode = MODE_POSITION;
    BJ_MOTOR->continuous_rotate = 0;
    BJ_MOTOR->speed_rpm = 60.0f;
    BJ_MOTOR->dir = DIR_CW;
    BJ_MOTOR->ms = MICROSTEP_64;
    BJ_MOTOR->is_enabled = 1;
    BJ_MOTOR->is_moving = 0;

    BJ_MOTOR->steps_per_rev = calc_steps_per_rev(BJ_MOTOR->ms);
    // 设置一个较快的加速度（step/s²）,默认的梯形加减速算法5000，可以用超大值来近似于匀速运动1000000
    BJ_MOTOR->stepper->setAcceleration(1000000);  //50000

    // 计算初始步频并存储
    BJ_MOTOR->speed_steps_per_sec = (BJ_MOTOR->speed_rpm * BJ_MOTOR->steps_per_rev) / 60.0f;
    BJ_MOTOR->stepper->setSpeedInHz((uint32_t)BJ_MOTOR->speed_steps_per_sec);

    // 初始化标记
    for (int i = 0; i < 7; i++) BJ_MOTOR->flag[i] = false;

    // 应用细分引脚设置
    BJ_MOTOR->flag[ms_t] = true;

    // 默认使能电机（TMC2209 EN 低有效 → enableOutputs）
    BJ_MOTOR->stepper->enableOutputs();
    ESP_LOGI("TMC2209", "enableOutputs returned=%d, stepper ptr=%p", BJ_MOTOR->stepper->enableOutputs(), BJ_MOTOR->stepper);

    // 处理一次标志更新
    TMC2209_Update(BJ_MOTOR);
    vTaskDelay(pdMS_TO_TICKS(200));
}

// ------------------- 停止电机 -------------------
void TMC2209_Stop(BY_HandleTypeDef* BJ_MOTOR) 
{
    if (BJ_MOTOR->stepper == NULL) return;
    BJ_MOTOR->stepper->stopMove();
    BJ_MOTOR->is_moving = 0;
    BJ_MOTOR->continuous_rotate = 0;
}

// ------------------- 设置速度 -------------------
void TMC2209_SetSpeed(BY_HandleTypeDef* BJ_MOTOR, float speed_rpm)
{
    if (speed_rpm < 1.0f) speed_rpm = 1.0f;
    if (speed_rpm > 300.0f) speed_rpm = 300.0f;

    BJ_MOTOR->speed_rpm = speed_rpm;
    BJ_MOTOR->speed_steps_per_sec = (speed_rpm * BJ_MOTOR->steps_per_rev) / 60.0f;
    BJ_MOTOR->flag[speed_rpm_t] = true;
}

// ------------------- 设置方向 -------------------
void TMC2209_SetDirection(BY_HandleTypeDef* BJ_MOTOR, Direction_TypeDef dir)
{
    BJ_MOTOR->dir = dir;
    BJ_MOTOR->flag[dir_t] = true;
}

// ------------------- 旋转到指定角度 -------------------
void TMC2209_RotateAngle(BY_HandleTypeDef* BJ_MOTOR, float angle, float speed)
{
    if (BJ_MOTOR->stepper == NULL) return;

    BJ_MOTOR->mode = MODE_POSITION;
    BJ_MOTOR->target_angle = angle;
    BJ_MOTOR->continuous_rotate = 0;

    // 计算相对角度差
    float diff = angle - BJ_MOTOR->now_angle;
    // 计算需要移动的步数
    int32_t steps = (int32_t)((diff / 360.0f) * BJ_MOTOR->steps_per_rev);

    //  设置方向和速度
    if (diff >= 0) {
        BJ_MOTOR->dir = DIR_CW;
    } else {
        BJ_MOTOR->dir = DIR_CCW;
    }
    TMC2209_SetSpeed(BJ_MOTOR, speed);

    // 立即更新硬件：方向和速度
    TMC2209_Update(BJ_MOTOR);   // 先应用 dir_t 和 speed_rpm_t

    // 停止之前可能存在的运动，然后启动相对运动
    BJ_MOTOR->stepper->stopMove();
    auto res = BJ_MOTOR->stepper->move(steps);   // 相对移动（正负代表方向）
    ESP_LOGI("TMC2209", "move steps=%d res=%d", steps, (int)res);
    BJ_MOTOR->is_moving = 1;
}

// ------------------- 连续旋转 -------------------
void TMC2209_RotateContinuous(BY_HandleTypeDef* BJ_MOTOR, Direction_TypeDef dir, float speed)
{
    if (BJ_MOTOR->stepper == NULL) return;

    BJ_MOTOR->mode = MODE_CONTINUOUS;
    BJ_MOTOR->continuous_rotate = 1;

    TMC2209_SetDirection(BJ_MOTOR, dir);
    TMC2209_SetSpeed(BJ_MOTOR, speed);
    TMC2209_Update(BJ_MOTOR);  // 应用方向和速度

    BJ_MOTOR->stepper->stopMove();
    if (dir == DIR_CW) {
        auto res = BJ_MOTOR->stepper->runForward();
        (void)res;
    } else {
        auto res = BJ_MOTOR->stepper->runBackward();
        (void)res;
    }
    BJ_MOTOR->is_moving = 1;
}

// ------------------- 更新函数（需周期性调用，如 10ms 定时器）-------------------
void TMC2209_Update(BY_HandleTypeDef* BJ_MOTOR) 
{
    if (BJ_MOTOR->stepper == NULL) return;

    // 1. 处理细分改变（需先停电机）
    if (BJ_MOTOR->flag[ms_t]) {
        if (BJ_MOTOR->is_moving) {
            TMC2209_Stop(BJ_MOTOR);
        }
        set_microstep_pins(BJ_MOTOR);
        BJ_MOTOR->steps_per_rev = calc_steps_per_rev(BJ_MOTOR->ms);
        // 重新计算步频
        BJ_MOTOR->speed_steps_per_sec = (BJ_MOTOR->speed_rpm * BJ_MOTOR->steps_per_rev) / 60.0f;
        BJ_MOTOR->stepper->setSpeedInHz((uint32_t)BJ_MOTOR->speed_steps_per_sec);
        BJ_MOTOR->flag[ms_t] = false;
    }

    // 2. 使能/失能
    if (BJ_MOTOR->flag[is_enabled_t]) {
        if (BJ_MOTOR->is_enabled) {
            BJ_MOTOR->stepper->enableOutputs();
        } else {
            BJ_MOTOR->stepper->disableOutputs();
        }
        BJ_MOTOR->flag[is_enabled_t] = false;
    }

    // 3. 速度改变
    if (BJ_MOTOR->flag[speed_rpm_t]) {
        BJ_MOTOR->stepper->setSpeedInHz((uint32_t)(BJ_MOTOR->speed_steps_per_sec + 0.5f));
        BJ_MOTOR->flag[speed_rpm_t] = false;
    }

    // 4. 方向改变（连续模式下可以直接用 runForward/runBackward 切换）
    //    但这里保留标志位，由具体运动函数处理，Update 不再额外操作。
    if (BJ_MOTOR->flag[dir_t]) {
        // FastAccelStepper 会根据 move() 或 runForward/Backward 自动设置方向引脚
        BJ_MOTOR->flag[dir_t] = false;
    }

    // 5. 同步当前角度（从 FastAccelStepper 步数计数器换算）
    if (BJ_MOTOR->is_moving) {
        int32_t current_pos = BJ_MOTOR->stepper->getCurrentPosition();
        // 将步数转换为角度（0～360）
        float angle = (float)(current_pos % BJ_MOTOR->steps_per_rev) * 360.0f / BJ_MOTOR->steps_per_rev;
        if (angle < 0) angle += 360.0f;
        BJ_MOTOR->now_angle = angle;

        // 位置模式下检查是否到达目标
        if (BJ_MOTOR->mode == MODE_POSITION) {
            if (!BJ_MOTOR->stepper->isRunning()) {
                // 电机已停止 → 运动完成
                BJ_MOTOR->now_angle = BJ_MOTOR->target_angle;  // 精确对齐
                BJ_MOTOR->is_moving = 0;
            }
        }
        // 连续模式下不停止
    }
}

// 移动函数，输入目标X坐标，自动计算角度，自动加减速
void move_to_x(float target_x, float feedrate) 
{
    // 计算需要移动的距离
    float delta_x = target_x - current_x;
    if(fabs(delta_x) < 0.01f) {
        // 移动太小了，不用动
        return;
    }

    // 距离转角度
    float angle = fabs(target_x) * (360.0f / SCREW_LEAD);
    
    // 速度换算：G代码的F是mm/min，转成TMC2209需要的度/秒
    float speed_rpm = feedrate / SCREW_LEAD;
    if(speed_rpm < 1.0f) speed_rpm = 1.0f;

    // 调用TMC2209的旋转函数，它会自动加减速，绝对不丢步！
    TMC2209_RotateAngle(&bj_motor_x, angle, speed_rpm);

    //  等待电机移动完成
    while(bj_motor_x.is_moving) {
        vTaskDelay(1);
    }

    current_x = target_x;

    // ESP_LOGI("MOVE", "X移动完成: 从%.2f到%.2f，移动了%.2fmm，转了%.1f度", 
    //          current_x, target_x, delta_x, angle);
}

extern "C" int32_t TMC2209_GetCurrentPosition(BY_HandleTypeDef* BJ_MOTOR) {
    if (BJ_MOTOR == NULL) return 0;
    if (BJ_MOTOR->stepper == NULL) return 0;
    return BJ_MOTOR->stepper->getCurrentPosition();
}
