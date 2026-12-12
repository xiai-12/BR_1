#ifndef ROBOCON_TEST_SERIAL_CMD_H
#define ROBOCON_TEST_SERIAL_CMD_H

#include "main.h"
#include "string.h"
#include "cmsis_os2.h"

#include "Dji/m3508.h"
#include "Key/key.h"
#include "nrf_cmd.h"
#include "Chassis/chassis.h"
#include "Usart/Serial.h"
#include "Filter/filter.h"
#include "PID/pid.h"
#include "Vision/connect.h"
#include "WS2812/ws2812.h"

#include "motor_control.h"

// 电机运动模式选择
typedef  enum MOTOR_MODE
{
    MODE_NONE = 0,
    MODE_1 =1,
    MODE_2 =2,
    MODE_3 =3,
    MODE_4 =4,
    MODE_5 =5
}MOTOR_MODE;

// 是否开启调试模式
typedef  enum MOTOR_DEBUG_MODE
{
    DEBUG_TRUE = 1,
    DEBUG_FALSE = 0,
}MOTOR_DEBUG_MODE;

// 串口命令解析接收结构体
typedef struct Serial_CMD_Struct
{
    volatile MOTOR_MODE motor_mode;      // 模式选择
    volatile MOTOR_DEBUG_MODE debug_mode;// 是否开启调试
    float speed_tar;                     // 目标速度
    float location_tar;                  // 目标位置
    float angle;                         // 角度
    float kt;                            // 前馈系数
    float x;                             // x
    float y;                             // y
    float w;                             // 角速度
    float yaw;                           // 目标偏航角
    float kp;
    float ki;
    float kd;
}Serial_CMD;


// 视觉命令解析接收结构体
typedef struct Vision_CMD_Structor
{
    float vx;
    float vy;
    float w;

    float pos_x;
    float pos_y;
    float yaw;

    float pos_x_tar;
    float pos_y_tar;
    float yaw_tar;

    bool new_tar;
}Vision_CMD;

// 码盘+imu数据接收体
#define LOCATER_ENCODER_PPR              2048.0f
#define LOCATER_ENCODER_SCALE_P_M        0.00771069429f
#define LOCATER_ENCODER_SCALE_Q_M        0.00771069429f

typedef struct Encoder_imu_Structor
{
    float x_total_count;    // x累计值
    float y_total_count;    // y累计值
    float x_turns;          // x圈数
    float y_turns;          // y圈数
    float x_distance;       // x距离，m
    float y_distance;       // y距离，m
    float yaw;              // 航向角
}Locator_CMD;

// pid结构体可外部引用
extern Serial_CMD Serial_cmd_structor;
extern Vision_CMD Vision_cmd_structor;
extern Locator_CMD Encoder_imu_cmd_structor;

void Parse_serial_line(char *cmd);
void Parse_vision_line(const uint8_t* cmd, uint16_t len);

#endif //ROBOCON_TEST_SERIAL_CMD_H
