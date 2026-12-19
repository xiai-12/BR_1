#include "motor.h"
#include <stdio.h>


static motor_state_s motor_state_port[MOTOR_PORT_NUM][MOTOR_MAX_NUM];

/* 调试用：记录每个电机最近收到的扩展帧（用于串口观察 0x0F 是否返回） */
volatile uint32_t hightorque_rx_count[MOTOR_MAX_NUM];
volatile uint32_t hightorque_rx_id[MOTOR_MAX_NUM];
volatile uint8_t  hightorque_rx_len[MOTOR_MAX_NUM];
volatile uint8_t  hightorque_rx_data[MOTOR_MAX_NUM][8];
volatile uint32_t hightorque_temp_parse_count;


const port_mapping_s port_maping[MOTOR_PORT_NUM] =  // 通道映射表
{
    {
        .port = PORT1,
        .fdcan = &hfdcan2,          /* Hightorque 电机接在 FDCAN2 */
        .state = motor_state_port[0],
    },

    // {
    //     .port = PORT2,
    //     .fdcan = &hfdcan2,
    //     .state = motor_state_port[1],
    // },
};

/*******************************************END***************************************************/


p_motor_state_s motor_get_state_pointer1(FDCAN_HandleTypeDef *fdcanHandle)
{
    for (uint8_t i = 0; i < MOTOR_PORT_NUM; i++)
    {
        if (fdcanHandle->Instance == port_maping[i].fdcan->Instance)
        {
            return port_maping[i].state;
        }
    }

    MOTOR_ERR();
    return NULL;
}


p_motor_state_s motor_get_state_pointer2(port_t portx)
{
    for (uint8_t i = 0; i < MOTOR_PORT_NUM; i++)
    {
        if (portx == port_maping[i].port)
        {
            return port_maping[i].state;
        }
    }

    MOTOR_ERR();
    return NULL;
}


FDCAN_HandleTypeDef *motor_get_fdcan_pointer(port_t portx)
{
    for (uint8_t i = 0; i < MOTOR_PORT_NUM; i++)
    {
        if (portx == port_maping[i].port)
        {
            return port_maping[i].fdcan;
        }
    }

    MOTOR_ERR();
    return NULL;
}


/**
 * @brief 获取指定端口和ID的电机状态指针
 * @param portx 指定电机所在的端口，可能的值为 PORT1 或 PORT2
 * @param id 29 位扩展 CAN ID
 * @return 返回类型为 `p_motor_state_s` 的指针
 */
p_motor_state_s motor_get_state(port_t portx, uint8_t id)
{
    p_motor_state_s port_state;

    if (id < MOTOR_ID_MIN || id > MOTOR_MAX_NUM)
    {
        return NULL;
    }

    port_state = motor_get_state_pointer2(portx);
    if (port_state == NULL)
    {
        return NULL;
    }

    return &port_state[id - 1];
}


/**
 * @brief 解析电机返回信息
 * @param fdcanHandle
 * @param id 电机ID
 * @param p_data can 帧数据指针
 * @param len can 数据长度
 */
static void motor_process_state(FDCAN_HandleTypeDef *fdcanHandle, const uint32_t id, const uint8_t *p_data, const uint8_t len)
{
    if (p_data == NULL || len == 0U)
    {
        return;
    }

    const data_type_t id_type = (data_type_t)((id >> 16) & 0x3U); // bits[17:16]: 数据类型
    const uint8_t motor_id          = (uint8_t)((id >> 8) & 0x7FU);     // bits[14:8]: 电机 ID
    const uint8_t dir         = (uint8_t)((id >> 15) & 0x1U);     // bit[15]: 1=控制帧, 0=返回帧

    /* motor_process_state 只处理电机返回帧，控制帧直接丢弃 */
    if (dir != 0U)
    {
        return;
    }

    /* 防止无效 ID 导致状态数组越界 */
    if (motor_id < MOTOR_ID_MIN || motor_id > MOTOR_MAX_NUM)
    {
        return;
    }

    p_motor_state_s p_motor_state = motor_get_state_pointer1(fdcanHandle);
    if (p_motor_state == NULL)
    {
        return;
    }
    const uint8_t id_index = motor_id - 1;

    switch (p_data[0])
    {
    // ===================== QUERY_FAULT_POS_VEL_TQE (0x0E) 响应 =====================
    // 返回帧: 查询码(0x0E) | 错误码 | 位置 | 速度 | 力矩, 无模式字段
    // 字段宽度由 CAN ID 类型位决定: TINT16=2B
    case QUERY_FAULT_POS_VEL_TQE:
    {
        if (id_type == TINT16)
        {
            int16_t pos = 0, vel = 0, tqe = 0;

            memcpy((uint8_t *)&pos, p_data + 2, sizeof(int16_t));
            memcpy((uint8_t *)&vel, p_data + 4, sizeof(int16_t));
            memcpy((uint8_t *)&tqe, p_data + 6, sizeof(int16_t));

            p_motor_state[id_index].fault     = p_data[1];
            p_motor_state[id_index].position  = conv_from_turns(pos_int2float(pos, TINT16), MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].velocity  = conv_from_turns(vel_int2float(vel, TINT16), MOTOR_DATA_TYPE_FLAG);
            p_motor_state[id_index].torque    = tqe_int2float(tqe, TINT16);
        }
        break;
    }
    // ===================== 电机固件版本 (0x04) =====================
    // 返回帧: 04 | patch | minor | major (各1字节)
    case QUERY_FW_VERSION:
    {
        p_motor_state[id_index].version.major = p_data[3];
        p_motor_state[id_index].version.minor = p_data[2];
        p_motor_state[id_index].version.patch = p_data[1];
        break;
    }
    // ===================== 电机硬件版本 (0x05) =====================
    // 返回帧: 05 | patch | minor | major (各1字节)
    case QUERY_HW_VERSION:
    {
        p_motor_state[id_index].hw_version.major = p_data[3];
        p_motor_state[id_index].hw_version.minor = p_data[2];
        p_motor_state[id_index].hw_version.patch = p_data[1];
        break;
    }
    // ===================== 电机型号查询响应 =====================
    case QUERY_MODEL:
    {
        const uint8_t model_len = p_data[1];

        if (model_len > 0 && model_len <= 15 && len >= model_len + 2)
        {
            char model_str[25] = {0};

            // 型号数据为 ASCII 字符直读 (如 0x35='5', 0x5F='_')
            for (uint8_t i = 0; i < model_len; i++)
            {
                model_str[i] = (char)p_data[2 + i];
            }

            // 保存电机型号到状态结构体
            memcpy((uint8_t *)p_motor_state[id_index].model, (uint8_t *)model_str, sizeof(model_str));
        }
        break;
    }
    case QUERY_SYSTEM:
    {
        if (len >= 2)
        {
            const uint8_t result = p_data[1];

            //  result == 0 表示成功 (03 00), 非 0 表示失败 (03 XX)
            // motor_config_closed_loop 以"非 0"视为确认成功
            // 成功 → ack = 1(非零); 失败 → ack = 0
            p_motor_state[id_index].ack = (result == 0) ? 1 : 0;
        }
        break;
    }
    // ===================== QUERY_FAULT_VOLT_TEMP (0x0F) 响应 =====================
    // 返回帧(7字节): 查询码(0x0F) | 总线电压 int16 | MOS管温度 int16 | 电机温度 int16 (小端序)
    case QUERY_FAULT_VOLT_TEMP:
    {
        if (len >= 7 && (id_type == TINT16 || id_type == TINT16_NOHDR))
        {
            int16_t vbus = 0, mos_temp = 0, motor_temp = 0;

            memcpy((uint8_t *)&vbus, p_data + 1, sizeof(int16_t));
            memcpy((uint8_t *)&mos_temp, p_data + 3, sizeof(int16_t));
            memcpy((uint8_t *)&motor_temp, p_data + 5, sizeof(int16_t));

            p_motor_state[id_index].bus_voltage = vol_int2float(vbus, TINT16);
            p_motor_state[id_index].mos_temp    = temp_int2float(mos_temp, TINT16);
            p_motor_state[id_index].temp        = temp_int2float(motor_temp, TINT16);
            hightorque_temp_parse_count++;
        }
        break;
    }
    // ===================== 寄存器读取回复 =====================
    // 0x21: 读取 1 个 int8 的回复，cmd=0x21 | addr=0x0E(温度) | temp(int8, 1℃/LSB)
    case 0x21:
    {
        if (len >= 3 && p_data[1] == 0x0E)
        {
            p_motor_state[id_index].temp = (float)(int8_t)p_data[2];
        }
        break;
    }
    // 0x23: 读取 3 个 int8 的回复，cmd=0x23 | addr=0x0D | 电压 | 温度 | 故障码
    case 0x23:
    {
        if (len >= 5 && p_data[1] == 0x0D)
        {
            p_motor_state[id_index].temp  = (float)(int8_t)p_data[3];
            p_motor_state[id_index].fault = p_data[4];
        }
        break;
    }
    default:
        break;
    }
}




/* FDCAN DLC 编码 -> 实际字节数 */
static uint8_t can_dlc2size(uint32_t dlc)
{
    switch (dlc)
    {
        case FDCAN_DLC_BYTES_0:  return 0u;
        case FDCAN_DLC_BYTES_1:  return 1u;
        case FDCAN_DLC_BYTES_2:  return 2u;
        case FDCAN_DLC_BYTES_3:  return 3u;
        case FDCAN_DLC_BYTES_4:  return 4u;
        case FDCAN_DLC_BYTES_5:  return 5u;
        case FDCAN_DLC_BYTES_6:  return 6u;
        case FDCAN_DLC_BYTES_7:  return 7u;
        case FDCAN_DLC_BYTES_8:  return 8u;
        case FDCAN_DLC_BYTES_12: return 12u;
        case FDCAN_DLC_BYTES_16: return 16u;
        case FDCAN_DLC_BYTES_20: return 20u;
        case FDCAN_DLC_BYTES_24: return 24u;
        case FDCAN_DLC_BYTES_32: return 32u;
        case FDCAN_DLC_BYTES_48: return 48u;
        case FDCAN_DLC_BYTES_64: return 64u;
        default: return 8u;
    }
}

void motor_process_rx_frame(FDCAN_HandleTypeDef *fdcanHandle,const FDCAN_RxHeaderTypeDef *hdr,const uint8_t *data)
{
    uint8_t len;

    if (fdcanHandle == NULL || hdr == NULL || data == NULL)
    {
        return;
    }

    if (hdr->IdType != FDCAN_EXTENDED_ID)
    {
        return;
    }

    len = (uint8_t)can_dlc2size(hdr->DataLength);

    /* 调试记录：按返回帧中的电机 ID 保存原始帧 */
    {
        uint8_t dbg_motor_id = (uint8_t)((hdr->Identifier >> 8) & 0x7FU);
        if (dbg_motor_id >= MOTOR_ID_MIN && dbg_motor_id <= MOTOR_MAX_NUM)
        {
            uint8_t idx = dbg_motor_id - 1;
            hightorque_rx_id[idx] = hdr->Identifier;
            hightorque_rx_len[idx] = len;
            for (uint8_t i = 0; i < 8; i++)
            {
                hightorque_rx_data[idx][i] = (i < len) ? data[i] : 0xFF;
            }
            hightorque_rx_count[idx]++;
        }
    }

    if (len == 0u || len > 8u)
    {
        return;
    }

    if (motor_get_state_pointer1(fdcanHandle) == NULL)
    {
        return;
    }

    motor_process_state(fdcanHandle, hdr->Identifier, data, len);
}
