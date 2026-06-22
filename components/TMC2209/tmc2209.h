#ifndef __TMC2209_H
#define __TMC2209_H

#include "driver/gpio.h"      // ESP-IDF GPIO
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// 电机物理参数
#define STEP_ANGLE        1.8f   // 步距角（度）

// 微步细分枚举（TMC2209 支持最高 256 细分）
typedef enum {
    MICROSTEP_1 = 1,
    MICROSTEP_2 = 2,
    MICROSTEP_4 = 4,
    MICROSTEP_8 = 8,
    MICROSTEP_16 = 16,
    MICROSTEP_32 = 32,
    MICROSTEP_64 = 64,
    MICROSTEP_128 = 128,
    MICROSTEP_256 = 256
} MicroStep_TypeDef;

// 方向
typedef enum {
    DIR_CW = 0,     // 顺时针
    DIR_CCW = 1     // 逆时针
} Direction_TypeDef;

// 工作模式
typedef enum {
    MODE_POSITION = 0,    // 位置模式（转到指定角度）
    MODE_CONTINUOUS = 1   // 连续模式（一直转）
} MotorMode_TypeDef;

// 参数变化标记（用于延迟更新）
typedef enum {
    target_angle_t = 0,
    speed_rpm_t = 1,
    dir_t = 2,
    ms_t = 3,
    is_enabled_t = 4,
    mode_flag_t = 5,
    continuous_t = 6
} Flag_TypeDef;

// 前向声明 FastAccelStepper 类（避免头文件包含整个库）
struct FastAccelStepper;

// 电机句柄结构体（大幅简化）
typedef struct {
    // 引脚
    gpio_num_t DIR_PIN;
    gpio_num_t STEP_PIN;
    gpio_num_t MS1_PIN;
    gpio_num_t MS2_PIN;
    gpio_num_t MS3_PIN;
    gpio_num_t EN_PIN;

    // FastAccelStepper 对象指针
    struct FastAccelStepper *stepper;

    // 电机状态
    float now_angle;           // 当前角度（0~360）
    float target_angle;        // 目标角度
    MotorMode_TypeDef mode;    // 工作模式
    uint8_t continuous_rotate; // 连续旋转标志
    float speed_rpm;           // 当前转速（RPM）
    Direction_TypeDef dir;     // 方向
    MicroStep_TypeDef ms;      // 当前细分
    uint8_t is_enabled;        // 使能状态
    uint8_t is_moving;         // 运动标志（用于外部判断）

    // 内部使用（加速计算缓存）
    float speed_steps_per_sec; // 当前步频（Hz）
    uint32_t steps_per_rev;    // 每转步数（= 200 * 细分）

    // 参数变化标记
    bool flag[7];
} BY_HandleTypeDef;

// 全局电机句柄（外部使用）
extern BY_HandleTypeDef bj_motor_x;
// extern BY_HandleTypeDef bj_motor_y;  // 多电机示例

// ----- 接口函数（与原来完全一致）-----
void TMC2209_Init(BY_HandleTypeDef* BJ_MOTOR);
void TMC2209_Stop(BY_HandleTypeDef* BJ_MOTOR);
void TMC2209_Update(BY_HandleTypeDef* BJ_MOTOR);
void TMC2209_RotateAngle(BY_HandleTypeDef* BJ_MOTOR, float angle, float speed);
void TMC2209_RotateContinuous(BY_HandleTypeDef* BJ_MOTOR, Direction_TypeDef dir, float speed);
void TMC2209_SetSpeed(BY_HandleTypeDef* BJ_MOTOR, float speed_rpm);
void TMC2209_SetDirection(BY_HandleTypeDef* BJ_MOTOR, Direction_TypeDef dir);
void move_to_x(float target_x, float feedrate);

// 获取当前步数（C 接口，避免在 C 文件中直接访问 C++ 对象）
int32_t TMC2209_GetCurrentPosition(BY_HandleTypeDef* BJ_MOTOR);


#ifdef __cplusplus
}
#endif

#endif