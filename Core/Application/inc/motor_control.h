#ifndef ROBOCON_TEST_MOTOR_CONTROL_H
#define ROBOCON_TEST_MOTOR_CONTROL_H

#include "main.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "FreeRTOSConfig.h"
#include "task.h"
#include "string.h"

#include "Dji/m3508.h"
#include "Key/key.h"
#include "nrf_cmd.h"
#include "Chassis/chassis.h"
#include "Chassis/chassis_move.h"
#include "Usart/Serial.h"
#include "Filter/filter.h"
#include "PID/pid.h"
#include "Vision/connect.h"
#include "WS2812/ws2812.h"
#include "Dmiao/dm_motor.h"
#include "BSP/bsp_fdcan.h"
#include "BSP/bmi088.h"
#include "Robstride/Robstride.h"
#include "Shengjiang/Shengjiang.h"
#include "BSP/bsp_flash.h"
#include "BSP/bsp_buzzer.h"
#include "Hightorque/Hightor_ctl.h"

void Motor_Reset(void);

#endif //ROBOCON_TEST_MOTOR_CONTROL_H
