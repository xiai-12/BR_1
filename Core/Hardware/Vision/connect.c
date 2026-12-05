//
// Created by zhaol on 2026/10/4.
//
#include "connect.h"

Vision_Lia_raw vision_lia_raw={0};

Vision_Lia_raw_pos vision_lia_raw_pos={0};
Vision_Lia_raw_pos_tar vision_lia_raw_tar={0};
/*
 * 共11个字节
 * data                           explain
 *  0,1   -- 0x5A 0xA5             包头
 *  2   -- 0x01                    ID
 *  4,3 -- vx                      vx速度
 *  6,5 -- vy                      vy速度
 *  8,7 -- w                       w速度
 *  9   -- crc                     校验码
 *  10  -- 0xED                    EOF
 */

void Visual_Receive(const uint8_t *data) {
    vision_lia_raw.header1 = data[0];
    vision_lia_raw.header2 = data[1];
    vision_lia_raw.x = (int16_t)(data[4] << 8 | data[3]);
    vision_lia_raw.y = (int16_t)(data[6] << 8 | data[5]);
    vision_lia_raw.w = (int16_t)(data[8] << 8 | data[7]);
    vision_lia_raw.crc = data[9];
    vision_lia_raw.tail = data[10];
}

//  雷达实际位置 16 byte
void Visual_Receice_pos(const uint8_t *data)
{
    vision_lia_raw_pos.header1 = data[0];
    vision_lia_raw_pos.type = data[1];
    vision_lia_raw_pos.data_length = data[2];
    vision_lia_raw_pos.pos_x = (int32_t)(data[3]<<24 | data[4]<<16 | data[5]<<8 | data[6]);
    vision_lia_raw_pos.pos_y = (int32_t)(data[7]<<24 | data[8]<<16 | data[9]<<8 | data[10]);
    vision_lia_raw_pos.yaw = (int32_t)(data[11]<<24 | data[12]<<16 | data[13]<<8 | data[14]);
    vision_lia_raw_pos.tail = data[15];
}

// 视觉目标位置帧 32byte= 实际位置帧 + 目标位置帧
void Visual_Receice_tar(const uint8_t *data)
{
    vision_lia_raw_pos.header1 = data[0];
    vision_lia_raw_pos.type = data[1];
    vision_lia_raw_pos.data_length = data[2];
    vision_lia_raw_pos.pos_x = (int32_t)(data[3]<<24 | data[4]<<16 | data[5]<<8 | data[6]);
    vision_lia_raw_pos.pos_y = (int32_t)(data[7]<<24 | data[8]<<16 | data[9]<<8 | data[10]);
    vision_lia_raw_pos.yaw = (int32_t)(data[11]<<24 | data[12]<<16 | data[13]<<8 | data[14]);
    vision_lia_raw_pos.tail = data[15];

    vision_lia_raw_tar.header1 = data[16];
    vision_lia_raw_tar.type = data[17];
    vision_lia_raw_tar.data_length = data[18];
    vision_lia_raw_tar.tar_x = (int32_t)(data[19]<<24 | data[20]<<16 | data[21]<<8 | data[22]);
    vision_lia_raw_tar.tar_y = (int32_t)(data[23]<<24 | data[24]<<16 | data[25]<<8 | data[26]);
    vision_lia_raw_tar.tar_yaw = (int32_t)(data[27]<<24 | data[28]<<16 | data[29]<<8 | data[30]);
    vision_lia_raw_tar.tail = data[31];
}



