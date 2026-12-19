#include "chassis_move.h"

#define Motor_LB Motor1_3508
#define Motor_RB Motor2_3508
#define Motor_RF Motor3_3508
#define Motor_LF Motor4_3508

static int16_t limit_constrain_(int32_t res)
{
    return (int16_t)(res>15000?15000:(res<-15000?-15000:res));
}

static float wrap_pi(float a)
{
    while (a >  (float)M_PI) a -= 2.0f * (float)M_PI;
    while (a < -(float)M_PI) a += 2.0f * (float)M_PI;
    return a;
}

static void Chassis_OutputToM3508(void)
{
    int16_t amp[8] = {0};
    amp[Motor_LB] = limit_constrain_(M3508_speed_ctl(&m3508_data[Motor_LB], Chassis.targetWheel.LB * RAD_S_TO_RPM));
    amp[Motor_RB] = limit_constrain_(M3508_speed_ctl(&m3508_data[Motor_RB], Chassis.targetWheel.RB * RAD_S_TO_RPM));
    amp[Motor_RF] = limit_constrain_(M3508_speed_ctl(&m3508_data[Motor_RF], Chassis.targetWheel.RF * RAD_S_TO_RPM));
    amp[Motor_LF] = limit_constrain_(M3508_speed_ctl(&m3508_data[Motor_LF], Chassis.targetWheel.LF * RAD_S_TO_RPM));
    M3508_SendData(&hfdcan1, &m3508_tx_header_1, amp);
}

// 1.编码器正结算走点
void Chassis_PosLoop(float tgt_x, float tgt_y, float tgt_w)
{
    Chassis_WheelType_t pos_act;
    pos_act.LB = m3508_data[Motor_LB].turns * 0.3272f;
    pos_act.LF = m3508_data[Motor_LF].turns * 0.3272f;
    pos_act.RF = m3508_data[Motor_RF].turns * 0.3272f;
    pos_act.RB = m3508_data[Motor_RB].turns * 0.3272f;
    Chassis_Velocity_t pos = Chassis_FK_Wheel2Body(&pos_act);   // 编码器正解算

    Chassis.GlobalPos.x   = pos.v_x;
    Chassis.GlobalPos.y   = pos.v_y;
    Chassis.GlobalPos.yaw = pos.w;

    Chassis_Control(Chassis_Body, Chassis_Position, tgt_x, tgt_y, tgt_w, 0.0f);
    Chassis_OutputToM3508();
}

//2.雷达走点
typedef struct {
    uint8_t first_flag;             // 首帧标志
    uint8_t cal_count;              // 校准频率
    Chassis_WheelType_t wheel_last; // 编码器值
    float px, py, pyaw;             // 当前(x,y,yaw)
    float x_loc,y_loc,yaw_loc;      // 当前码盘的(x,y,yaw)
    float x_loc_l,y_loc_l;          // 上次马盘的(x,y,yaw)
} LidarPos_t;

static LidarPos_t lidia_pos;

// void Chassis_LidarPosLoop(float tgt_x, float tgt_y, float tgt_w, float tgt_yaw)
// {
//     Chassis_WheelType_t wheel_now, wheel_delta;
//
//     //turns -> rad   *2*M_PI/Reduce_ration = 0.3272f
//     wheel_now.LB = m3508_data[Motor_LB].turns * 0.3272f;
//     wheel_now.RB = m3508_data[Motor_RB].turns * 0.3272f;
//     wheel_now.RF = m3508_data[Motor_RF].turns * 0.3272f;
//     wheel_now.LF = m3508_data[Motor_LF].turns * 0.3272f;
//
//     static float locator_angle = 0.7853982f;// 45°正转(逆时针)至机体坐标系
//     float x_dis =  Locator_cmd_structor.x_distance;
//     float y_dis = Locator_cmd_structor.y_distance;
//     lidia_pos.yaw_loc = Locator_cmd_structor.yaw + locator_angle;
//     // 旋转到机体坐标系下
//     lidia_pos.x_loc = x_dis * cosf(locator_angle) - y_dis * sinf(locator_angle);
//     lidia_pos.y_loc = x_dis * sinf(locator_angle) + y_dis * cosf(locator_angle);
//
//     if (!lidia_pos.first_flag)
//     {
//         lidia_pos.first_flag = 1;
//         lidia_pos.wheel_last = wheel_now;
//         lidia_pos.pyaw = wrap_pi(Vision_cmd_structor.yaw - LOCATER_LIDAR_YAW_OFFSET);
//
//         lidia_pos.x_loc_l = lidia_pos.x_loc;
//         lidia_pos.y_loc_l = lidia_pos.y_loc;
//
//         float ox = LOCATER_LIDAR_OFFSET_X_M * cosf(lidia_pos.pyaw) + LOCATER_LIDAR_OFFSET_Y_M * sinf(lidia_pos.pyaw);
//         float oy = -LOCATER_LIDAR_OFFSET_X_M * sinf(lidia_pos.pyaw) + LOCATER_LIDAR_OFFSET_Y_M * cosf(lidia_pos.pyaw);
//
//         lidia_pos.px = Vision_cmd_structor.pos_x - ox;
//         lidia_pos.py = Vision_cmd_structor.pos_y - oy;
//     }
//     else
//     {
//         // 编码器正解算
//         wheel_delta.LB = wheel_now.LB - lidia_pos.wheel_last.LB;
//         wheel_delta.LF = wheel_now.LF - lidia_pos.wheel_last.LF;
//         wheel_delta.RF = wheel_now.RF - lidia_pos.wheel_last.RF;
//         wheel_delta.RB = wheel_now.RB - lidia_pos.wheel_last.RB;
//         lidia_pos.wheel_last = wheel_now;
//         Chassis_Velocity_t d = Chassis_FK_Wheel2Body(&wheel_delta);
//         // 码盘
//         float x_loc_d = lidia_pos.x_loc - lidia_pos.x_loc_l;
//         float y_loc_d = lidia_pos.y_loc - lidia_pos.y_loc_l;
//         lidia_pos.x_loc_l = lidia_pos.x_loc;
//         lidia_pos.y_loc_l = lidia_pos.y_loc;
//
//         // P(t) = ∫ R(yaw(t))·v_body(t) dt 积分计算当前于初始坐标系的(x,y,yaw)
//         float alpha = 0.0f;
//         lidia_pos.pyaw = wrap_pi(lidia_pos.pyaw + d.w);
//         lidia_pos.pyaw = wrap_pi(alpha * lidia_pos.yaw_loc + (1-alpha) * lidia_pos.pyaw); // 用码盘来的yaw角作为校准
//         float c = cosf(lidia_pos.pyaw), s = sinf(lidia_pos.pyaw);
//         // lidia_pos.px += d.v_x * c - d.v_y * s;
//         // lidia_pos.py += d.v_x * s + d.v_y * c;
//         // 码盘做校准   码盘为主，编码器正解算为辅
//         float delta_x = (1 - alpha)* d.v_x + alpha*x_loc_d;
//         float delta_y = (1 - alpha)* d.v_y + alpha*y_loc_d;
//         lidia_pos.px += (delta_x * c + delta_y * s);
//         lidia_pos.py += (-delta_x * s + delta_y * c);
//
//         // 雷达每60ms校准一次
//         if (++lidia_pos.cal_count >= 12)
//         {
//             lidia_pos.cal_count = 0;
//             float ox = LOCATER_LIDAR_OFFSET_X_M * cosf(lidia_pos.pyaw) + LOCATER_LIDAR_OFFSET_Y_M * sinf(lidia_pos.pyaw);
//             float oy =-LOCATER_LIDAR_OFFSET_X_M * sinf(lidia_pos.pyaw) + LOCATER_LIDAR_OFFSET_Y_M * cosf(lidia_pos.pyaw);
//             lidia_pos.px  += 0.5f * ((Vision_cmd_structor.pos_x - ox) - lidia_pos.px);
//             lidia_pos.py  += 0.5f * ((Vision_cmd_structor.pos_y - oy) - lidia_pos.py);
//             lidia_pos.pyaw = wrap_pi(lidia_pos.pyaw + 0.5f * wrap_pi(Vision_cmd_structor.yaw - LOCATER_LIDAR_YAW_OFFSET - lidia_pos.pyaw));
//         }
//     }
//
//     Chassis.GlobalPos.x   = lidia_pos.px;
//     Chassis.GlobalPos.y   = lidia_pos.py;
//     Chassis.GlobalPos.yaw = lidia_pos.pyaw;
//
//     Chassis.targetPos.yaw = tgt_yaw;
//     Chassis_Control(Chassis_Global, Chassis_Position, tgt_x, tgt_y, tgt_w, lidia_pos.pyaw);
//     Chassis_OutputToM3508();
// }

void Chassis_LidarPosLoop(float tgt_x, float tgt_y, float tgt_w, float tgt_yaw)
{
    Chassis_WheelType_t wheel_now, wheel_delta;

    wheel_now.LB = m3508_data[Motor_LB].turns * 0.3272f;
    wheel_now.RB = m3508_data[Motor_RB].turns * 0.3272f;
    wheel_now.RF = m3508_data[Motor_RF].turns * 0.3272f;
    wheel_now.LF = m3508_data[Motor_LF].turns * 0.3272f;

    if (!lidia_pos.first_flag)
    {
        lidia_pos.first_flag = 1;
        lidia_pos.wheel_last = wheel_now;
        lidia_pos.pyaw = wrap_pi(Vision_cmd_structor.yaw - LOCATER_LIDAR_YAW_OFFSET);

        float ox = LOCATER_LIDAR_OFFSET_X_M * cosf(lidia_pos.pyaw) + LOCATER_LIDAR_OFFSET_Y_M * sinf(lidia_pos.pyaw);
        float oy = -LOCATER_LIDAR_OFFSET_X_M * sinf(lidia_pos.pyaw) + LOCATER_LIDAR_OFFSET_Y_M * cosf(lidia_pos.pyaw);
        lidia_pos.px = Vision_cmd_structor.pos_x - ox;
        lidia_pos.py = Vision_cmd_structor.pos_y - oy;
    }
    else
    {
        wheel_delta.LB = wheel_now.LB - lidia_pos.wheel_last.LB;
        wheel_delta.LF = wheel_now.LF - lidia_pos.wheel_last.LF;
        wheel_delta.RF = wheel_now.RF - lidia_pos.wheel_last.RF;
        wheel_delta.RB = wheel_now.RB - lidia_pos.wheel_last.RB;
        lidia_pos.wheel_last = wheel_now;

        Chassis_Velocity_t d = Chassis_FK_Wheel2Body(&wheel_delta);
        lidia_pos.pyaw = wrap_pi(lidia_pos.pyaw + d.w);
        float c = cosf(lidia_pos.pyaw), s = sinf(lidia_pos.pyaw);
        lidia_pos.px += d.v_x * c + d.v_y * s;
        lidia_pos.py += -d.v_x * s + d.v_y * c;

        if (++lidia_pos.cal_count >= 6)
        {
            lidia_pos.cal_count = 0;
            float ox = LOCATER_LIDAR_OFFSET_X_M * cosf(lidia_pos.pyaw) + LOCATER_LIDAR_OFFSET_Y_M * sinf(lidia_pos.pyaw);
            float oy = -LOCATER_LIDAR_OFFSET_X_M * sinf(lidia_pos.pyaw) + LOCATER_LIDAR_OFFSET_Y_M * cosf(lidia_pos.pyaw);
            lidia_pos.px  += 0.5f * ((Vision_cmd_structor.pos_x - ox) - lidia_pos.px);
            lidia_pos.py  += 0.5f * ((Vision_cmd_structor.pos_y - oy) - lidia_pos.py);
            lidia_pos.pyaw = wrap_pi(lidia_pos.pyaw + 0.5f * wrap_pi(Vision_cmd_structor.yaw - LOCATER_LIDAR_YAW_OFFSET - lidia_pos.pyaw));
        }
    }

    Chassis.GlobalPos.x   = lidia_pos.px;
    Chassis.GlobalPos.y   = lidia_pos.py;
    Chassis.GlobalPos.yaw = lidia_pos.pyaw;

    Chassis.targetPos.yaw = tgt_yaw;
    Chassis_Control(Chassis_Global, Chassis_Position, tgt_x, tgt_y, tgt_w, lidia_pos.pyaw);
    Chassis_OutputToM3508();
}


// 3.速度控制
void Chassis_VelLoop(float tgt_vx, float tgt_vy, float tgt_w)
{
    Chassis_Control(Chassis_Body, Chassis_Speed, tgt_vx, tgt_vy, tgt_w, 0);
    Chassis_OutputToM3508();
}


void Chassis_ModeReset(void)
{
    memset(&lidia_pos, 0, sizeof(lidia_pos));
}