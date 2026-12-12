//
// Created by zhaol on 2026/9/14.
//
#include "m3508.h"

#include <string.h>

// 底盘+升降
M3508_t m3508_data[8];// hfdcan1接m3508
M3508_t m3508_data2[8];// hfdcan2接m3508

// m3508 发送头
FDCAN_TxHeaderTypeDef m3508_tx_header_1,m3508_tx_header_2;

/*
* M3508减速电机套装参数
    额定电压：24V
    空载转速：482rpm ==> 482rpm * 19.2032f(减速比) = 9255.9424 rpm 电机原始转速
    持续最大扭矩：3N·m
    3N·m下最大转速：469rpm ==> 469rpm * 19.2032 = 9006。3008 rpm
    使用环境温度：0-50° C
 */


PID_Improve speed_im = {
    .integral_limit = 1,.integral_limit_val = 20000,
    .variable_integal = 1,.variable_integal_k = 0.003f,
    .deriv_on_meas = 1,
    .deriv_filter = 1, .deriv_filter_alpha = 0.8f,
};

PID_Improve chassis_speed_im = {
    .integral_limit = 1,.integral_limit_val = 20000,
    .variable_integal = 0,.variable_integal_k = 0.003f,
    .deriv_on_meas = 1,
    .deriv_filter = 1, .deriv_filter_alpha = 0.8f,
    .out_dead_zone = 1, .out_dead_zone_val = 40.0f
};

/*
 * 将四个电机的输出电流原始值  映射到  8个uint8_t 字节
 */
static  void C620_RawToByte(int16_t raw_data[4],uint8_t data[8])
{
    for (int i = 0; i < 4; i++)
    {
        const uint16_t tmp = (uint16_t)raw_data[i];
        data[i * 2] = (uint8_t)(tmp >> 8);
        data[i * 2 + 1] = (uint8_t)(tmp & 0xFF);
    }
}


HAL_StatusTypeDef M3508_Init(void)
{
    // tx_header发送头配置  id 1-4
    m3508_tx_header_1.IdType = FDCAN_STANDARD_ID;
    m3508_tx_header_1.DataLength = FDCAN_DLC_BYTES_8;
    m3508_tx_header_1.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    m3508_tx_header_1.FDFormat = FDCAN_CLASSIC_CAN;
    m3508_tx_header_1.Identifier = 0x200;
    m3508_tx_header_1.MessageMarker = 0x01;
    m3508_tx_header_1.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    m3508_tx_header_1.TxFrameType= FDCAN_DATA_FRAME;
    // id  5-8
    m3508_tx_header_2.IdType = FDCAN_STANDARD_ID;
    m3508_tx_header_2.DataLength = FDCAN_DLC_BYTES_8;
    m3508_tx_header_2.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    m3508_tx_header_2.FDFormat = FDCAN_CLASSIC_CAN;
    m3508_tx_header_2.Identifier = 0x1FF;
    m3508_tx_header_2.MessageMarker = 0x01;
    m3508_tx_header_2.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    m3508_tx_header_2.TxFrameType= FDCAN_DATA_FRAME;

    PID_Init(&m3508_data[Motor1_3508].speed_pid,12.0f,0.25f,8.0f,12000,-12000,&chassis_speed_im);
    PID_Init(&m3508_data[Motor2_3508].speed_pid,12.0f,0.20f,8.0f,12000,-12000,&chassis_speed_im);
    PID_Init(&m3508_data[Motor4_3508].speed_pid,14.0f,0.25f,8.0f,12000,-12000,&chassis_speed_im);
    PID_Init(&m3508_data[Motor3_3508].speed_pid,14.0f,0.30f,8.0f,12000,-12000,&chassis_speed_im);

    // PID_Init(&m3508_data[Motor1_3508].speed_pid,18.0f,0.25f,2.0f,15000,-15000,&speed_im);
    // PID_Init(&m3508_data[Motor2_3508].speed_pid,18.0f,0.25f,2.0f,15000,-15000,&speed_im);
    // PID_Init(&m3508_data[Motor3_3508].speed_pid,18.0f,0.25f,2.0f,15000,-15000,&speed_im);
    // PID_Init(&m3508_data[Motor4_3508].speed_pid,18.0f,0.25f,2.0f,15000,-15000,&speed_im);
    //
    // PID_Init(&m3508_data2[Motor5_3508_2].speed_pid,14.0f,0.25f,2.0f,8000,-8000,&speed_im);
    // PID_Init(&m3508_data2[Motor6_3508_2].speed_pid,14.0f,0.25f,2.0f,8000,-8000,&speed_im);
    // PID_Init(&m3508_data2[Motor7_3508_2].speed_pid,14.0f,0.25f,2.0f,8000,-8000,&speed_im);
    // PID_Init(&m3508_data2[Motor8_3508_2].speed_pid,14.0f,0.25f,2.0f,8000,-8000,&speed_im);
    return HAL_OK;
}

// m3508电机速度环
// speed_tar 为外部的速度
int16_t M3508_speed_ctl(M3508_t* motor,float speed_tar)
{
    motor->speed_pid.Tar= speed_tar * Reduce_ration;// 单位 rpm  19.2032-减速比
    motor->speed_pid.Act = 0.95f * (float)motor->speed + 0.05f * motor->speed_pid.Act;
    PID_Controllor(&motor->speed_pid);
    float amp =  (int16_t)(0.98f * motor->speed_pid.Out + 0.02f * motor->speed_pid.Out_last);
    motor->speed_pid.Out_last = amp;
    return (int16_t)amp;
}

// 电机状态清楚
void M3508_Reset(M3508_t* motor)
{
    motor->amp = 0;
    motor->speed = 0;
    motor->angle = 0;
    motor->temp = 0;
    motor->turns = 0;
    motor->angle_last = 0;
    motor->init = 0;
    PID_Reset(&motor->speed_pid);
}

// m3508电机发送函数， amp[4] 为 要发送的电流值(-16384 - 16384)
HAL_StatusTypeDef M3508_SendData(FDCAN_HandleTypeDef* hfdcan,const FDCAN_TxHeaderTypeDef* can_tx_header,int16_t amp[8])
{
    uint8_t data[8] = {0};
    int16_t amp_raw[4]={0};
    if ((can_tx_header == NULL) || (amp == NULL)) return HAL_ERROR;
    if (can_tx_header->Identifier == 0x200)
    {
        for (uint8_t i = 0; i < 4; i++)amp_raw[i] = amp[i];
    }
    else if (can_tx_header->Identifier == 0x1FF)
    {
        for (uint8_t i = 0; i < 4; i++) amp_raw[i] = amp[i + 4];
    }
    C620_RawToByte(amp_raw,data);
    return  HAL_FDCAN_AddMessageToTxFifoQ(hfdcan,can_tx_header,data);
}

// m3508电机回调函数
void  m3508_motor_callback(FDCAN_RxHeaderTypeDef* hdr,M3508_t* motor,uint8_t* hdr_data)
{///////////////00
    motor->rx_header = *hdr;
    motor->rx_data_ptr = hdr_data;
    motor->angle = (uint16_t)((hdr_data[0] << 8) | hdr_data[1]);
    motor->speed = (int16_t)((hdr_data[2] << 8) | hdr_data[3]);
    motor->amp   = (int16_t)((hdr_data[4] << 8) | hdr_data[5]);
    motor->temp  = hdr_data[6];

    if (motor->init == 0) {          // 首帧
        motor->angle_last = motor->angle;
        motor->init = 1;
        motor->turns = 0.0f;
        return;
    }

    // 判断电机是否转圈
    int32_t delta_angle = motor->angle - motor->angle_last;
    if (delta_angle >  4096) delta_angle -= 8192;
    if (delta_angle < -4096) delta_angle += 8192;
    motor->turns += (float)delta_angle/8192.0f;
    motor->angle_last = motor->angle;
}