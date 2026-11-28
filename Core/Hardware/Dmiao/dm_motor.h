//
// Created by zhaol on 2026/9/24.
//

#ifndef INC_1_CAN_3508_DM_MOTOR_H
#define INC_1_CAN_3508_DM_MOTOR_H

#include "main.h"
#include "dm_motor_ctrl.h"
#include "dm_motor_drv.h"
#include "Usart/Serial.h"

void dm_motor_check_fix(FDCAN_HandleTypeDef* hcan,motor_t* motor);
uint8_t dm_motor_read_mode(motor_t* motor);
void dm_motor_set_pid_param(motor_t* motor, uint8_t rid,float val);
void dm_motor_switch_mode(FDCAN_HandleTypeDef* hcan,motor_t* motor,uint8_t mode);
void dm_motor_callback(FDCAN_RxHeaderTypeDef* hdr,uint8_t* data);

#endif //INC_1_CAN_3508_DM_MOTOR_H
