//
// Created by zhaol on 2026/9/24.
//

#include "dm_motor.h"


/*
 * 达秒电机初始流程
 *
 *  bsp_can_init(); // fdcan初始化
    dm_motor_init();// 电机初始化
    SERIAL_printf("cmode:%d\n", dm_motor_read_mode(&dm_motor[Motor1]));
    dm_motor_check_fix(&hfdcan1,&dm_motor[Motor1]);// 电机模式校准
    dm_motor_enable(&hfdcan1,&dm_motor[Motor1]);  // 电机使能
    SERIAL_printf("cmode:%d\n", dm_motor_read_mode(&dm_motor[Motor1]));
    uint8_t key_button = 0;

    // 按键切换模式
    if (Is_Key_Clicked() )
    {
        uint8_t flag  =0 ;
        if (key_button == 4) key_button =0;
        // mit模式
        if (key_button == 0 && flag == 0)
        {
            dm_motor_switch_mode(&hfdcan1,&dm_motor[Motor1],mit_mode);
            SERIAL_printf("cmode:%d\n", dm_motor_read_mode(&dm_motor[Motor1]));
            dm_motor[Motor1].ctrl.vel_set = 2.0f;
            dm_motor[Motor1].ctrl.kp_set = 0.0f;
            dm_motor[Motor1].ctrl.kd_set = 3.0f;
            key_button = 1;
            flag = 1;
        }
        // 位置速度模式
        if (key_button == 1 && flag == 0)
        {
            dm_motor_switch_mode(&hfdcan1,&dm_motor[Motor1],pos_mode);
            SERIAL_printf("cmode:%d\n", dm_motor_read_mode(&dm_motor[Motor1]));
            dm_motor[Motor1].ctrl.pos_set = 30.0f;
            dm_motor[Motor1].ctrl.vel_set = 5.0f;
            key_button = 2;
            flag = 1;
        }
        // 速度模式
        if (key_button == 2 && flag == 0)
        {
            dm_motor_switch_mode(&hfdcan1,&dm_motor[Motor1],spd_mode);
            SERIAL_printf("cmode:%d\n", dm_motor_read_mode(&dm_motor[Motor1]));
            dm_motor[Motor1].ctrl.vel_set = 5.0f;
            key_button = 3;
            flag = 1;
        }
        // 力控混合模式
        if (key_button == 3 && flag == 0)
        {
            dm_motor_switch_mode(&hfdcan1,&dm_motor[Motor1],psi_mode);
            SERIAL_printf("cmode:%d\n", dm_motor_read_mode(&dm_motor[Motor1]));
            dm_motor[Motor1].ctrl.pos_set = -30.0f;
            dm_motor[Motor1].ctrl.vel_set = 3.0f;
            dm_motor[Motor1].ctrl.cur_set = 0.8f;
            key_button = 4;
            flag = 1;
        }
    }


    // 电机传递参数
    if (!key_button)
    {
        dm_motor[Motor1].ctrl.vel_set = 0.0f;
        dm_motor_ctrl_send(&hfdcan1,&dm_motor[Motor1]);
    }
    else
    {
        dm_motor_ctrl_send(&hfdcan1,&dm_motor[Motor1]);
    }
 */

// 电机模式校准
void dm_motor_check_fix(FDCAN_HandleTypeDef* hcan,motor_t* motor)
{
    // 先读取一遍电机的参数值，更新一下电机参数
    motor->tmp.read_flag = 1;    /* ← 关键：必须非 0，否则 receive_motor_data 直接 return */
    for (uint8_t i=0;i< 81;i++)
    {
        read_motor_data(motor->id, i);
        HAL_Delay(5);                          /* 等电机回帧，值会被 RX 中断填进 tmp */
    }
    // 只读部分不管 RO
    /* DEC地址
     *   11-20  36-81 这些均为只读
     */
    // 判断电机保留参数是否与目标参数一致
    // 主要包括：CMODE、MAX_SPD、ACC/DEC、TIMEOUT、环增益、dir
    // uint8_t addr[] = {0,1,2,3,4,5,6,7,8,9,10,21,22,23,24,25,26,27,28,29,30,31,32,33,34,35};
    if (motor->tmp.cmode != motor->ctrl.mode)
    {
        disable_motor_mode(hcan,motor->id,motor->tmp.cmode);
        osDelay(20);
        write_motor_data(motor->id,RID_CMODE,motor->ctrl.mode,0,0,0);
        osDelay(20);
    }
}

// 电机读取当前的模式
uint8_t dm_motor_read_mode(motor_t* motor)
{
    motor->tmp.read_flag = 1;
    read_motor_data(motor->id,RID_CMODE);
    osDelay(10);
    return motor->tmp.cmode;
}

// 设置电机内部的KP_ASR KI_ASR KP_APR KI_APR
// 只能为以上四种
void dm_motor_set_pid_param(motor_t* motor, uint8_t rid,float val)
{
    if (rid != RID_KP_ASR && rid != RID_KI_ASR &&rid != RID_KP_APR && rid != RID_KI_APR) return;

    float_type_u u;
    u.f_val = val;
    write_motor_data(motor->id, rid, u.b_val[0], u.b_val[1], u.b_val[2], u.b_val[3]);
    osDelay(10);

}

// 电机切换模式
void dm_motor_switch_mode(FDCAN_HandleTypeDef* hcan,motor_t* motor,uint8_t mode)
{
    if (motor->tmp.cmode == mode) return;
    else
    {
        motor->ctrl.mode = mode;
        disable_motor_mode(hcan,motor->id,motor->tmp.cmode);
        osDelay(20);
        write_motor_data(motor->id,RID_CMODE,mode,0,0,0);
        osDelay(20);
        dm_motor_clear_para(motor);
        enable_motor_mode(hcan,motor->id,mode);
        osDelay(5);
    }
}

// dm-j4340-2ec 电机回调函数
void dm_motor_callback(FDCAN_RxHeaderTypeDef* hdr, uint8_t* data)
{
    motor_t* motor;

    // 根据反馈帧 CAN ID（= mst_id）选电机
    switch (hdr->Identifier)
    {
    case 0x10: motor = &dm_motor[Motor1]; break;   // Motor1
    case 0x20: motor = &dm_motor[Motor2]; break;   // Motor2
    default:   return;                             // 未知 ID，丢弃
    }

    if (data[2] == 0x33)
        receive_motor_data(motor, data);   // 读参数回帧
    else
        dm_motor_fbdata(motor, data);      // 普通反馈帧
}





