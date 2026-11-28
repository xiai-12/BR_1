//
// Created by zhaol on 2026/11/21.
//
#include "Shengjiang.h"

void Shengj_start(void);
act_status_t Shengj_poll(void);
void Shengj_stop(void);

action_t Shengj_act={
    .name = "Shengjiang",
    .start = Shengj_start,
    .poll = Shengj_poll,
    .stop = Shengj_stop,
    .timeout_ms = -1,
    .state = 0
};

#define TURN_TO_M   (0.2638938f / 19.2032f)
#define PI 3.1415926535f

#define motor1 0
#define motor2 1

static float constrain_limit(float val,float v_max,float v_min)
{
    return (v_max<val?v_max:(v_min>val?v_min:val));
}

// Trace motor1_trace={
//     .vmax = 0.08f,  //  最大速度，单位 m/s
//     .acc = 0.08f    //  加速度，单位 m/s
// };
// Trace motor2_trace={
//     .vmax = 0.08f,  //  最大速度，单位 m/s
//     .acc = 0.08f    //  加速度，单位 m/s
// };
PID_Improve sj_speed_im = {
    .integral_limit = 1,.integral_limit_val = 20000,
    .variable_integal = 0,.variable_integal_k = 0.003f,
    .deriv_on_meas = 1,
    .deriv_filter = 1, .deriv_filter_alpha = 0.8f,
};

static int16_t amp[8] = {0};

void Shengj_Trigger(void)
{
    if (SjBinarySemHandle) osSemaphoreRelease(SjBinarySemHandle);
}

void Shengj_start(void)
{
    PID_Init(&m3508_data2[Motor1_3508_2].speed_pid,8.0f,0.25f,8.0f,15000,-15000,&sj_speed_im);
    PID_Init(&m3508_data2[Motor2_3508_2].speed_pid,8.0f,0.20f,8.0f,15000,-15000,&sj_speed_im);
}

act_status_t Shengj_poll(void)
{
    // motor1_trace.pos_target = constrain_limit(Serial_cmd_structor.x, -1.0f, -70.0f) * TURN_TO_M;
    // motor1_trace.pos_act = m3508_data[motor1].turns * TURN_TO_M;
    // Trace_Update(&motor1_trace, 0.005f);
    // motor2_trace.pos_target = constrain_limit(Serial_cmd_structor.y, -1.0f, -23.0f) * TURN_TO_M;
    // motor2_trace.pos_act = m3508_data[motor2].turns * TURN_TO_M;
    // Trace_Update(&motor2_trace, 0.005f);
    // amp[0] = M3508_speed_ctl(&m3508_data[motor1], motor1_trace.vref/0.042f * RAD_S_TO_RPM);
    // amp[1] = M3508_speed_ctl(&m3508_data[motor2], motor2_trace.vref/0.042f * RAD_S_TO_RPM);

    // amp[motor1] = M3508_speed_ctl(&m3508_data2[motor1], Serial_cmd_structor.speed_tar);
    // amp[motor2] = M3508_speed_ctl(&m3508_data2[motor2], Serial_cmd_structor.speed_tar);
    // M3508_SendData(&hfdcan2,&m3508_tx_header_1, amp);
    return ACT_RUNNING;
}

void Shengj_stop(void)
{
    amp[0] = amp[1] = amp[2] = amp[3] = 0;
    M3508_SendData(&hfdcan2,&m3508_tx_header_1, amp);
}

void StartSjTask(void *argument)
{
    Shengj_act.start();
    for (;;)
    {
        osSemaphoreAcquire(SjBinarySemHandle, osWaitForever);
        Shengj_act.poll();
    }
}

