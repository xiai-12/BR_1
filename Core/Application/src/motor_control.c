#include "motor_control.h"
#include "serial_cmd.h"

int16_t amp_zero[8] = {0};
int16_t amp[8] = {0};
osSemaphoreId_t LzBinarySemHandle;

/* ==================== 模式5：4电机位置环 + 速度环 双闭环同步升降 ==================== */
#define MODE5_GEAR_RATIO       19.2032f
#define MODE5_POSITION_KP      40.0f
#define MODE5_SYNC_KP          60.0f
#define MODE5_MAX_RPM          60.0f
#define MODE5_SYNC_MAX_RPM     15.0f
#define MODE5_PAIR_KP          40.0f
#define MODE5_PAIR_KD          0.12f
#define MODE5_PAIR_MAX_RPM     8.0f
#define MODE5_PAIR_RATE_ALPHA  0.25f
#define MODE5_ACCEL_RPM_S      120.0f
#define MODE5_PERIOD_S         0.005f
#define MODE5_POS_DEADBAND     0.002f

/* 每个电机相对"电机自身正方向"的机械方向系数（+1 同向，-1 反向取反） */
static const float mode5_direction[4] = {-1.0f, 1.0f, -1.0f, 1.0f};
static uint8_t mode5_active;
const osSemaphoreAttr_t LzBinarySem_attributes = {
    .name = "LzBinarySem"
  };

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

Trace motor1_trace={
    .vmax = 0.08f,  //  最大速度，单位 m/s
    .acc = 0.08f    //  加速度，单位 m/s
};
Trace motor2_trace={
    .vmax = 0.08f,  //  最大速度，单位 m/s
    .acc = 0.08f    //  加速度，单位 m/s
};

void Mode5_GetPositions(float positions[4])
{
    for (uint8_t i = 0; i < 4; i++)
    {
        positions[i] = mode5_direction[i] * m3508_data[i + 4].turns / MODE5_GEAR_RATIO;
    }
}

static void Mode5_Control(float target_pos)
{
    static float common_rpm;
    static float pair_speed_error_rpm;
    if (!mode5_active)
    {
        common_rpm = 0.0f;
        pair_speed_error_rpm = 0.0f;
        for (uint8_t i = 0; i < 4; i++)
        {
            PID_Structor *pid = &m3508_data[i + 4].speed_pid;
            PID_Reset(pid);
            pid->Out_last = 0.0f;
        }
        mode5_active = 1U;
    }

    float positions[4];
    Mode5_GetPositions(positions);
    const float average = (positions[0] + positions[1] + positions[2] + positions[3]) * 0.25f;
    const float group_error = target_pos - average;

    float requested_rpm = 0.0f;
    if (fabsf(group_error) > MODE5_POS_DEADBAND)
    {
        requested_rpm = fmaxf(-MODE5_MAX_RPM,
                              fminf(MODE5_MAX_RPM, MODE5_POSITION_KP * group_error));
    }
    float sync_rpm[4];
    for (uint8_t i = 0; i < 4; i++)
    {
        sync_rpm[i] = MODE5_SYNC_KP * (average - positions[i]);
    }

    /* ID5 与 ID8 额外互相纠偏，速度差用来抑制追赶时的过冲。 */
    const uint8_t id5 = 0;   /* 本组第1个 = ID5 */
    const uint8_t id8 = 3;   /* 本组第4个 = ID8 */
    const float speed5 = mode5_direction[id5] * (float)m3508_data[id5 + 4].speed / MODE5_GEAR_RATIO;
    const float speed8 = mode5_direction[id8] * (float)m3508_data[id8 + 4].speed / MODE5_GEAR_RATIO;
    pair_speed_error_rpm += MODE5_PAIR_RATE_ALPHA * ((speed8 - speed5) - pair_speed_error_rpm);
    const float pair_error = positions[id8] - positions[id5];
    const float pair_sync_rpm = fmaxf(-MODE5_PAIR_MAX_RPM, fminf(MODE5_PAIR_MAX_RPM,
                                      MODE5_PAIR_KP * pair_error + MODE5_PAIR_KD * pair_speed_error_rpm));
    sync_rpm[id5] += pair_sync_rpm;
    sync_rpm[id8] -= pair_sync_rpm;

    /* 同比例限幅保留各路纠偏比例，并给纠偏预留公共速度余量。 */
    float min_sync = 0.0f;
    float max_sync = 0.0f;
    for (uint8_t i = 0; i < 4; i++)
    {
        min_sync = fminf(min_sync, sync_rpm[i]);
        max_sync = fmaxf(max_sync, sync_rpm[i]);
    }
    const float peak_sync = fmaxf(-min_sync, max_sync);
    const float sync_scale = peak_sync > MODE5_SYNC_MAX_RPM ? MODE5_SYNC_MAX_RPM / peak_sync : 1.0f;
    const float common_min = -MODE5_MAX_RPM - min_sync * sync_scale;
    const float common_max = MODE5_MAX_RPM - max_sync * sync_scale;
    requested_rpm = fmaxf(common_min, fminf(common_max, requested_rpm));

    const float max_step = MODE5_ACCEL_RPM_S * MODE5_PERIOD_S;
    common_rpm += fmaxf(-max_step, fminf(max_step, requested_rpm - common_rpm));
    common_rpm = fmaxf(common_min, fminf(common_max, common_rpm));

    for (uint8_t i = 0; i < 4; i++)
    {
        float speed_ref = common_rpm + sync_rpm[i] * sync_scale;

        if (common_rpm == 0.0f && fabsf(target_pos - positions[i]) <= MODE5_POS_DEADBAND)
        {
            speed_ref = 0.0f;
        }
        amp[i + 4] = M3508_speed_ctl(&m3508_data[i + 4], mode5_direction[i] * speed_ref);
    }

    M3508_SendData(&hfdcan1, &m3508_tx_header_2, amp);
}

void StartMotorCtlTask(void *argument)
{
    /* USER CODE BEGIN StartMotorCtlTask */
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(5);

    WS2812_Init();
    WS2812_SetLED(0,10,80,20);

    M3508_Init();
    Chassis_Init();

    bsp_can_init();
    RobStride_CAN_Init();

    static uint8_t stop_flag = 0;
    static uint16_t btn_last = 0;

    static float vx_3,vy_3,w_3;

    /* Infinite loop */
    for(;;)
    {

        // 判断是否按下急停
        if (nrf_chassis_cmd.button == 1u && btn_last == 0u)
        {
            stop_flag = !stop_flag;
            Motor_Reset();
            Serial_cmd_structor.location_tar = Serial_cmd_structor.speed_tar = 0;
        }
        btn_last = nrf_chassis_cmd.button;

        // MODE_5 非激活时清标志，下次进入重新初始化
        if (Serial_cmd_structor.motor_mode != MODE_5 || Serial_cmd_structor.debug_mode != DEBUG_FALSE)
        {
            mode5_active = 0U;
        }

        // 按键或者串口开启二选一
        //if ((Serial_cmd_structor.debug_mode == DEBUG_FALSE || nrf_chassis_cmd.keys == 4) && !stop_flag)
        if (Serial_cmd_structor.debug_mode == DEBUG_FALSE)
        {
            switch (Serial_cmd_structor.motor_mode)
            {
                case MODE_NONE:
                    break;
                case MODE_1:
                {
                    // 编码器正解算
                    // turns -> rad   *2*M_PI/Reduce_ration = 0.3272f
                    static Chassis_WheelType_t m3508_pos_act;

                    m3508_pos_act.LB = m3508_data[Motor1_3508].turns * 0.3272f;
                    m3508_pos_act.LF = m3508_data[Motor4_3508].turns * 0.3272f;
                    m3508_pos_act.RF = m3508_data[Motor3_3508].turns * 0.3272f;
                    m3508_pos_act.RB = m3508_data[Motor2_3508].turns * 0.3272f;
                    Chassis_Velocity_t chassis_position = Chassis_FK_Wheel2Body(&m3508_pos_act);// 正解算得到的值单位是 m

                    chassis_wheel_type.LB  =m3508_data[Motor1_3508].speed_pid.Act / RAD_S_TO_RPM / Reduce_ration;
                    chassis_wheel_type.RB  =m3508_data[Motor4_3508].speed_pid.Act / RAD_S_TO_RPM / Reduce_ration;
                    chassis_wheel_type.RF  =m3508_data[Motor3_3508].speed_pid.Act / RAD_S_TO_RPM / Reduce_ration;
                    chassis_wheel_type.LF  =m3508_data[Motor2_3508].speed_pid.Act / RAD_S_TO_RPM / Reduce_ration;

                    chassis_speed = Chassis_FK_Wheel2Body(&chassis_wheel_type);

                    Chassis.GlobalPos.x= chassis_position.v_x;
                    Chassis.GlobalPos.y = chassis_position.v_y;
                    Chassis.GlobalPos.yaw = chassis_position.w;

                    float pos_x   = Serial_cmd_structor.x;
                    float pos_y   = Serial_cmd_structor.y;
                    float pos_w = Serial_cmd_structor.w;

                    Chassis_Control(Chassis_Global, Chassis_Position, pos_x, pos_y, pos_w, 0.0f);

                    amp[0] =  limit_constrain_(M3508_speed_ctl(&m3508_data[Motor1_3508],Chassis.targetWheel.LB * RAD_S_TO_RPM ));
                    amp[1] =  limit_constrain_(M3508_speed_ctl(&m3508_data[Motor2_3508],Chassis.targetWheel.RB * RAD_S_TO_RPM ));
                    amp[2] =  limit_constrain_(M3508_speed_ctl(&m3508_data[Motor3_3508],Chassis.targetWheel.RF * RAD_S_TO_RPM ));
                    amp[3] =  limit_constrain_(M3508_speed_ctl(&m3508_data[Motor4_3508],Chassis.targetWheel.LF * RAD_S_TO_RPM ));
                    M3508_SendData(&hfdcan1,&m3508_tx_header_1,amp);

                    break;
                }
                case MODE_2:
                {
                    static uint8_t lidia_cal_count = 0,first_flag =0;
                    static Chassis_WheelType_t wheel_last,wheel_now,wheel_delta;
                    static float  px = 0.0f, py = 0.0f, pyaw = 0.0f,tgt_x, tgt_y,tgt_w,tgt_yaw;

                    //turns -> rad   *2*M_PI/Reduce_ration = 0.3272f
                    wheel_now.LB = m3508_data[Motor1_3508].turns * 0.3272f;
                    wheel_now.RB = m3508_data[Motor2_3508].turns * 0.3272f;
                    wheel_now.RF = m3508_data[Motor3_3508].turns * 0.3272f;
                    wheel_now.LF = m3508_data[Motor4_3508].turns * 0.3272f;

                    if (!first_flag)
                    {
                        first_flag  = 1;
                        wheel_last = wheel_now;

                        pyaw = wrap_pi(Vision_cmd_structor.yaw - LOCATER_LIDAR_YAW_OFFSET);

                        float off_x = LOCATER_LIDAR_OFFSET_X_CM * cosf(pyaw) - LOCATER_LIDAR_OFFSET_Y_CM * sinf(pyaw);
                        float off_y = LOCATER_LIDAR_OFFSET_X_CM * sinf(pyaw) + LOCATER_LIDAR_OFFSET_Y_CM * cosf(pyaw);
                        px =  Vision_cmd_structor.pos_x - off_x;
                        py =  Vision_cmd_structor.pos_y - off_y;
                    }
                    else
                    {
                        wheel_delta.LB = wheel_now.LB - wheel_last.LB;
                        wheel_delta.LF = wheel_now.LF - wheel_last.LF;
                        wheel_delta.RF = wheel_now.RF - wheel_last.RF;
                        wheel_delta.RB = wheel_now.RB - wheel_last.RB;

                        wheel_last = wheel_now;
                        Chassis_Velocity_t chassis_pos_delta = Chassis_FK_Wheel2Body(&wheel_delta);// 正解算得到的值单位是 m

                        pyaw = wrap_pi(pyaw + chassis_pos_delta.w);
                        float c = cosf(pyaw), s = sinf(pyaw);
                        px += chassis_pos_delta.v_x * c - chassis_pos_delta.v_y * s;
                        py += chassis_pos_delta.v_x * s + chassis_pos_delta.v_y * c;

                        if (++lidia_cal_count >= 6)
                        {
                            lidia_cal_count = 0;
                            float off_x = LOCATER_LIDAR_OFFSET_X_CM * cosf(pyaw) - LOCATER_LIDAR_OFFSET_Y_CM * sinf(pyaw);
                            float off_y = LOCATER_LIDAR_OFFSET_X_CM * sinf(pyaw) + LOCATER_LIDAR_OFFSET_Y_CM * cosf(pyaw);
                            px  += 0.8f * ((Vision_cmd_structor.pos_x - off_x ) - px);
                            py  += 0.8f * ((Vision_cmd_structor.pos_y - off_y ) - py);
                            pyaw  = wrap_pi(pyaw + 0.8f * wrap_pi(Vision_cmd_structor.yaw - LOCATER_LIDAR_YAW_OFFSET - pyaw));
                            //SERIAL_printf("%.3f,%.3f,%.3f,%.3f,%.3f\r\n",tgt_x, tgt_y,Chassis.targetVel.v_x,Chassis.targetVel.v_y,Chassis.targetVel.w);
                            //SERIAL_printf("%d,%d,%d,%d\r\n",amp[0],amp[1],amp[2],amp[3]);
                        }//
                    }

                    Chassis.GlobalPos.x= px;
                    Chassis.GlobalPos.y = py;
                    Chassis.GlobalPos.yaw = pyaw;

                    tgt_x = Serial_cmd_structor.x;
                    tgt_y = Serial_cmd_structor.y;
                    tgt_w = Serial_cmd_structor.w;
                    tgt_yaw = Serial_cmd_structor.yaw;

                    // tgt_x = Vision_cmd_structor.pos_x_tar;
                    // tgt_y = Vision_cmd_structor.pos_y_tar;
                    // tgt_yaw = Vision_cmd_structor.yaw_tar;

                    Chassis.targetPos.yaw = tgt_yaw;
                    Chassis_Control(Chassis_Global, Chassis_Position, tgt_x, tgt_y, tgt_w, pyaw);

                    amp[0] = M3508_speed_ctl(&m3508_data[Motor1_3508],Chassis.targetWheel.LB * RAD_S_TO_RPM );
                    amp[1] = M3508_speed_ctl(&m3508_data[Motor2_3508],Chassis.targetWheel.RB * RAD_S_TO_RPM );
                    amp[2] = M3508_speed_ctl(&m3508_data[Motor3_3508],Chassis.targetWheel.RF * RAD_S_TO_RPM );
                    amp[3] = M3508_speed_ctl(&m3508_data[Motor4_3508],Chassis.targetWheel.LF * RAD_S_TO_RPM );
                    M3508_SendData(&hfdcan1,&m3508_tx_header_1,amp);
                    break;
                }

                case MODE_3:
                {
                    // chassis_wheel_type.LB  =m3508_data[Motor5_3508].speed_pid.Act / RAD_S_TO_RPM / Reduce_ration;
                    // chassis_wheel_type.RB  =m3508_data[Motor6_3508].speed_pid.Act / RAD_S_TO_RPM / Reduce_ration;
                    // chassis_wheel_type.RF  =m3508_data[Motor7_3508].speed_pid.Act / RAD_S_TO_RPM / Reduce_ration;
                    // chassis_wheel_type.LF  =m3508_data[Motor8_3508].speed_pid.Act / RAD_S_TO_RPM / Reduce_ration;
                    //
                    // chassis_speed = Chassis_FK_Wheel2Body(&chassis_wheel_type);

                    //     amp[0] = amp[1] =amp[2] =amp[3] =0;
                    // vx_3 = (nrf_chassis_cmd.link != 0) ? nrf_chassis_cmd.vx : Serial_cmd_structor.x;
                    // vy_3 = (nrf_chassis_cmd.link != 0) ? nrf_chassis_cmd.vy : Serial_cmd_structor.y;
                    // w_3  = (nrf_chassis_cmd.link != 0) ? nrf_chassis_cmd.w : Serial_cmd_structor.w;
                    // Chassis_Control(Chassis_Body,Chassis_Speed,vx_3,vy_3,w_3,0);
                    // //
                    // amp[0] =  M3508_speed_ctl(&m3508_data[Motor1_3508],Chassis.targetWheel.LB * RAD_S_TO_RPM);
                    // amp[1] =  M3508_speed_ctl(&m3508_data[Motor2_3508],Chassis.targetWheel.RB * RAD_S_TO_RPM);
                    // amp[2] =  M3508_speed_ctl(&m3508_data[Motor3_3508],Chassis.targetWheel.RF * RAD_S_TO_RPM);
                    // amp[3] =  M3508_speed_ctl(&m3508_data[Motor4_3508],Chassis.targetWheel.LF * RAD_S_TO_RPM);
                    // M3508_SendData(&hfdcan1,&m3508_tx_header_1,amp);

                        amp[4] = amp[5] =amp[6] =amp[7] =0;
                        amp[4] =  M3508_speed_ctl(&m3508_data2[Motor5_3508_2],Serial_cmd_structor.speed_tar);
                        amp[5] =  M3508_speed_ctl(&m3508_data2[Motor6_3508_2],Serial_cmd_structor.speed_tar);
                        amp[6] =  M3508_speed_ctl(&m3508_data2[Motor7_3508_2],-1.0f * Serial_cmd_structor.speed_tar);
                        amp[7] =  M3508_speed_ctl(&m3508_data2[Motor8_3508_2],-1.0f * Serial_cmd_structor.speed_tar);
                        M3508_SendData(&hfdcan2,&m3508_tx_header_2,amp);

                    break;
                }

                case MODE_4:

                    // id 6 8 正值  5 7 负值4
                    // static uint8_t robstride_flag;
                    // switch (robstride_flag)
                    // {
                    //     case 0:
                    //         RobStride_Motor_Pos_control(&EL05_1,0.0f,2.0f,2.0f);
                    //         Set_RobStride_Motor_parameter(&EL05_1, 0x7016,0.0f);
                    //         robstride_flag = 1;
                    //         break;
                    //     case 1:
                    //         Set_RobStride_Motor_parameter(&EL05_1, 0x7016,0.0f);
                    //         if (osSemaphoreAcquire(LzBinarySemHandle,osWaitForever))robstride_flag =2;
                    //         break;
                    //     default:
                    //         break;
                    // }
                    // Shengj_Trigger();
                    // id 1 57.69turns  id 2 -57.47turns    -24.42turns

                    amp[4] = amp[5] =amp[6] =amp[7] =0;
                    if (Serial_cmd_structor.angle == 0)
                    {
                        amp[4] = M3508_speed_ctl(&m3508_data[Motor5_3508], Serial_cmd_structor.speed_tar);
                    }
                    if (Serial_cmd_structor.angle == 90)
                    {
                        amp[5] = M3508_speed_ctl(&m3508_data[Motor6_3508], Serial_cmd_structor.speed_tar);
                    }
                    if (Serial_cmd_structor.angle == 180)
                    {
                        amp[6] = M3508_speed_ctl(&m3508_data[Motor7_3508], Serial_cmd_structor.speed_tar);
                    }
                    if (Serial_cmd_structor.angle == 270)
                    {
                        amp[7] = M3508_speed_ctl(&m3508_data[Motor8_3508], Serial_cmd_structor.speed_tar);
                    }
                    M3508_SendData(&hfdcan1,&m3508_tx_header_2,amp);

                    // motor1_trace.pos_target = Serial_cmd_structor.location_tar * 0.2638938f / 19.2032f;
                    // motor1_trace.pos_act = m3508_data2[Motor1_3508_2].turns * 0.2638938f / 19.2032f;
                    // Trace_Update(&motor1_trace, 0.005f);
                    // motor2_trace.pos_target = (-1.0f) * Serial_cmd_structor.location_tar * 0.2638938f / 19.2032f;
                    // motor2_trace.pos_act = m3508_data2[Motor2_3508_2].turns * 0.2638938f / 19.2032f;
                    // Trace_Update(&motor2_trace, 0.005f);
                    // amp[Motor1_3508_2] = M3508_speed_ctl(&m3508_data2[Motor1_3508_2], motor1_trace.vref/0.042f * RAD_S_TO_RPM);
                    // amp[Motor2_3508_2] = M3508_speed_ctl(&m3508_data2[Motor2_3508_2], motor2_trace.vref/0.042f * RAD_S_TO_RPM);
                    // M3508_SendData(&hfdcan2,&m3508_tx_header_1, amp);
                    break;
                case MODE_5:
                    Mode5_Control(Serial_cmd_structor.speed_tar);
                    break;
                default:
                    break;
            }
        }
        else
        {
            Chassis.targetVel.v_x = Chassis.targetVel.v_y = Chassis.targetVel.w = 0.0f;
            M3508_SendData(&hfdcan1,&m3508_tx_header_1,amp_zero);
            M3508_SendData(&hfdcan1,&m3508_tx_header_2,amp_zero);
            M3508_SendData(&hfdcan2,&m3508_tx_header_1,amp_zero);
            M3508_SendData(&hfdcan2,&m3508_tx_header_2,amp_zero);

            dm_motor[Motor2].ctrl.vel_set = 0.0f;
            dm_motor_ctrl_send(&hfdcan1,&dm_motor[Motor2]);
        }

        vTaskDelayUntil(&xLastWakeTime, xPeriod);

    }
    /* USER CODE END StartMotorCtlTask */
}

// 电机重置，用于模式切换，防止 speed_tar \ location_tar继承
void Motor_Reset(void)
{
    for (uint8_t i = 0; i < 4; i++)
    {
        M3508_Reset(&m3508_data[i]);
    }
}


void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef hdr;
    uint8_t d[8];
    if (hfdcan == &hfdcan1)
    {
        while (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &hdr, d) == HAL_OK)
        {
            //if (hdr.IdType == FDCAN_EXTENDED_ID) return;
            switch (hdr.Identifier)
            {
                // dji-m3508
                case 0x201:
                    m3508_motor_callback(&hdr,&m3508_data[Motor1_3508],d);
                    break;
                case 0x202:
                    m3508_motor_callback(&hdr,&m3508_data[Motor2_3508],d);
                    break;
                case 0x203:
                    m3508_motor_callback(&hdr,&m3508_data[Motor3_3508],d);
                    break;
                case 0x204:
                    m3508_motor_callback(&hdr,&m3508_data[Motor4_3508],d);
                    break;
                case 0x205:
                    m3508_motor_callback(&hdr,&m3508_data[Motor5_3508],d);
                    break;
                case 0x206:
                    m3508_motor_callback(&hdr,&m3508_data[Motor6_3508],d);
                    break;
                case 0x207:
                    m3508_motor_callback(&hdr,&m3508_data[Motor7_3508],d);
                    break;
                case 0x208:
                    m3508_motor_callback(&hdr,&m3508_data[Motor8_3508],d);
                    break;
                    // dmiao-j4340-2ec
                case 0x010:
                    dm_motor_callback(&hdr,d);
                    break;
                default:
                    break;;
            }
        }
    }
    else if (hfdcan == &hfdcan2)
    {
        while (HAL_FDCAN_GetRxMessage(&hfdcan2, FDCAN_RX_FIFO0, &hdr, d) == HAL_OK)
        {
            if (hdr.IdType == FDCAN_STANDARD_ID)
            {
                switch (hdr.Identifier)
                {
                    // dji-m3508
                    case 0x201:
                        m3508_motor_callback(&hdr,&m3508_data2[Motor1_3508_2],d);
                        break;
                    case 0x202:
                        m3508_motor_callback(&hdr,&m3508_data2[Motor2_3508_2],d);
                        break;
                    case 0x203:
                        m3508_motor_callback(&hdr,&m3508_data2[Motor3_3508_2],d);
                        break;
                    case 0x204:
                        m3508_motor_callback(&hdr,&m3508_data2[Motor4_3508_2],d);
                        break;
                    case 0x205:
                        m3508_motor_callback(&hdr,&m3508_data2[Motor5_3508_2],d);
                        break;
                    case 0x206:
                        m3508_motor_callback(&hdr,&m3508_data2[Motor6_3508_2],d);
                        break;
                    case 0x207:
                        m3508_motor_callback(&hdr,&m3508_data2[Motor7_3508_2],d);
                        break;
                    case 0x208:
                        m3508_motor_callback(&hdr,&m3508_data2[Motor8_3508_2],d);
                        break;
                    case 0x010:
                        dm_motor_callback(&hdr,d);
                        break;
                    case 0x020:
                        dm_motor_callback(&hdr,d);
                        break;
                    default:
                        break;;
                }
            }

            else if (hdr.IdType == FDCAN_EXTENDED_ID)
            {
                switch ((uint8_t) ((hdr.Identifier & 0xFF00) >> 8))
                {
                case 0x01:
                    RobStride_Motor_Analysis(&EL05_1, d, hdr.Identifier);
                    break;
                default:
                    break;
                }
            }
        }
    }
}