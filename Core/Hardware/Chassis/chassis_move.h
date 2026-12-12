//
// Created by zhaol on 2026/12/11.
//

#ifndef BR_1_CHASSIS_MOVE_H
#define BR_1_CHASSIS_MOVE_H

#include "motor_control.h"

void Chassis_PosLoop(float tgt_x, float tgt_y, float tgt_w);
void Chassis_LidarPosLoop(float tgt_x, float tgt_y, float tgt_w, float tgt_yaw);
void Chassis_VelLoop(float tgt_vx, float tgt_vy, float tgt_w);
void Chassis_ModeReset(void);

#endif //BR_1_CHASSIS_MOVE_H
