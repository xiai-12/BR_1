#include "motor_control.h"
#include "serial_cmd.h"
#include "Hightorque/motor.h"

int16_t amp_zero[8] = {0};
float robstride_pos[4] = {0.0f};

void StartMotorCtlTask(void *argument)
{
    /* USER CODE BEGIN StartMotorCtlTask */
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xPeriod = pdMS_TO_TICKS(5);

    WS2812_Init();
    WS2812_SetLED(0,20,100,100);

    M3508_Init();
    Chassis_Init();

    RobStride_Motor_Init(&EL05_1,0x01);
    RobStride_Motor_Init(&EL05_2,0x02);
    RobStride_Motor_Init(&EL05_3,0x03);
    RobStride_Motor_Init(&EL05_4,0x04);
    bsp_can_init();
    bsp_can2_init();

    HAL_Delay(200);
    RobStride_Motor_Pos_control(&EL05_1, 0.0f,0.0f,0.0f);
    RobStride_Motor_Pos_control(&EL05_2, 0.0f,0.0f,0.0f);
    RobStride_Motor_Pos_control(&EL05_3, 0.0f,0.0f,0.0f);
    RobStride_Motor_Pos_control(&EL05_4, 0.0f,0.0f,0.0f);
    robstride_pos[0] = EL05_1.Pos_Info.Angle;
    robstride_pos[1] = EL05_2.Pos_Info.Angle;
    robstride_pos[2] = EL05_3.Pos_Info.Angle;
    robstride_pos[3] = EL05_4.Pos_Info.Angle;

    //HAL_GPIO_WritePin(POWER_EN_GPIO_Port,POWER_EN_Pin,GPIO_PIN_SET);

    static uint8_t stop_flag = 0;
    static uint16_t btn_last = 0;
    static uint8_t last_mode = 0xFF;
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

        // 判断是否切换模式
        // if (last_mode != Serial_cmd_structor.motor_mode)
        // {
        //     switch (Serial_cmd_structor.motor_mode){
        //         case MODE_3:
        //             Serial_cmd_structor.x = Serial_cmd_structor.y = Serial_cmd_structor.w = 0.0f;
        //         break;
        //         default:
        //         break;
        //     }
        //
        // }
        // last_mode = Serial_cmd_structor.motor_mode;

        // 按键或者串口开启二选一
        //if ((Serial_cmd_structor.debug_mode == DEBUG_FALSE || nrf_chassis_cmd.keys == 4) && !stop_flag)
        if (Serial_cmd_structor.debug_mode == DEBUG_FALSE)
        {
            if (last_mode != Serial_cmd_structor.motor_mode)
            {
                last_mode = Serial_cmd_structor.motor_mode;
                Chassis_ModeReset();
            }

            switch (Serial_cmd_structor.motor_mode)
            {
                case MODE_NONE:
                    break;
                case MODE_1:
                {
                    Chassis_PosLoop(Serial_cmd_structor.x, Serial_cmd_structor.y, Serial_cmd_structor.w);
                    break;
                }
                case MODE_2:
                    if (Vision_cmd_structor.new_tar)
                    {
                        Chassis_LidarPosLoop(Vision_cmd_structor.pos_x_tar,Vision_cmd_structor.pos_y_tar,0.0f,Vision_cmd_structor.yaw_tar);
                        Vision_cmd_structor.new_tar = 0;
                        Serial_cmd_structor.x = Vision_cmd_structor.pos_x_tar;
                        Serial_cmd_structor.y = Vision_cmd_structor.pos_y_tar;
                        Serial_cmd_structor.yaw = Vision_cmd_structor.yaw_tar;
                        Serial_cmd_structor.w = 0.0f;
                    }
                    else
                    {
                        Chassis_LidarPosLoop(Serial_cmd_structor.x, Serial_cmd_structor.y,Serial_cmd_structor.w, Serial_cmd_structor.yaw);
                    }
                    break;

                case MODE_3:
                {
                    float vx = (nrf_chassis_cmd.link != 0) ? nrf_chassis_cmd.vx : Serial_cmd_structor.x;
                    float vy = (nrf_chassis_cmd.link != 0) ? nrf_chassis_cmd.vy : Serial_cmd_structor.y;
                    float w  = (nrf_chassis_cmd.link != 0) ? nrf_chassis_cmd.w  : Serial_cmd_structor.w;
                    Chassis_VelLoop(vx, vy, w);
                    break;
                }

                case MODE_4:
                    {
                        // id 6 8 正值  5 7 负值4
                        // Shengj_Trigger();
                        // id 1 57.69turns  id 2 -57.47turns    -24.42turns
                        static uint8_t hightor_flag = 0;

                        if (Is_Key_Clicked())
                        {
                            if (hightor_flag == 0)
                            {
                                hightor_flag = 1;
                            }
                            else
                            {
                                hightor_flag = 0;
                                motor_stop(PORT1, 1);
                                motor_stop(PORT1, 2);
                                motor_stop(PORT1, 3);
                                motor_stop(PORT1, 4);
                                break;
                            }
                        }

                        if (hightor_flag == 1)
                        {
                            motor_pos_velmax_acc(PORT1, 1,Serial_cmd_structor.location_tar,Serial_cmd_structor.speed_tar,Serial_cmd_structor.speed_tar/2.0f);
                            motor_pos_velmax_acc(PORT1, 2,Serial_cmd_structor.location_tar,Serial_cmd_structor.speed_tar,Serial_cmd_structor.speed_tar/2.0f);
                            motor_pos_velmax_acc(PORT1, 3,Serial_cmd_structor.location_tar,Serial_cmd_structor.speed_tar,Serial_cmd_structor.speed_tar/2.0f);
                            motor_pos_velmax_acc(PORT1, 4,Serial_cmd_structor.location_tar,Serial_cmd_structor.speed_tar,Serial_cmd_structor.speed_tar/2.0f);
                        }
                        else
                        {
                            motor_stop(PORT1, 1);
                            motor_stop(PORT1, 2);
                            motor_stop(PORT1, 3);
                            motor_stop(PORT1, 4);
                        }

                        break;
                    }
                case MODE_5:
                    {
                        static uint8_t count = 0;
                        if (count >= 4)
                        {
                            if (Is_Key_Clicked())
                            {
                                SERIAL_printf("pp mode\r\n");
                                RobStride_Motor_Pos_control(&EL05_1, Serial_cmd_structor.location_tar+robstride_pos[0],Serial_cmd_structor.speed_tar, Serial_cmd_structor.speed_tar/2.0f);
                                RobStride_Motor_Pos_control(&EL05_2, Serial_cmd_structor.location_tar+robstride_pos[1],Serial_cmd_structor.speed_tar, Serial_cmd_structor.speed_tar/2.0f);
                                RobStride_Motor_Pos_control(&EL05_3, Serial_cmd_structor.location_tar+robstride_pos[2],Serial_cmd_structor.speed_tar, Serial_cmd_structor.speed_tar/2.0f);
                                RobStride_Motor_Pos_control(&EL05_4, Serial_cmd_structor.location_tar+robstride_pos[3],Serial_cmd_structor.speed_tar, Serial_cmd_structor.speed_tar/2.0f);
                            }

                            Set_RobStride_Motor_parameter(&EL05_1, 0x7016, Serial_cmd_structor.location_tar+robstride_pos[0]);
                            Set_RobStride_Motor_parameter(&EL05_2, 0x7016, Serial_cmd_structor.location_tar+robstride_pos[1]);
                            Set_RobStride_Motor_parameter(&EL05_3, 0x7016, Serial_cmd_structor.location_tar+robstride_pos[2]);
                            Set_RobStride_Motor_parameter(&EL05_4, 0x7016, Serial_cmd_structor.location_tar+robstride_pos[3]);
                            count = 0;
                        }
                        count ++;
                        break;
                    }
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

            motor_stop(PORT1, 1);
            motor_stop(PORT1, 2);
            motor_stop(PORT1, 3);
            motor_stop(PORT1, 4);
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
            if (hdr.IdType == FDCAN_EXTENDED_ID)
            {
                uint8_t motor_id = (uint8_t)((hdr.Identifier >> 8) & 0xFF);
                switch (motor_id) {
                    case 0x01: RobStride_Motor_Analysis(&EL05_1, d, hdr.Identifier); break;
                    case 0x02: RobStride_Motor_Analysis(&EL05_2, d, hdr.Identifier); break;
                    case 0x03: RobStride_Motor_Analysis(&EL05_3, d, hdr.Identifier); break;
                    case 0x04: RobStride_Motor_Analysis(&EL05_4, d, hdr.Identifier); break;
                    default: break;
                }
            }
            else if (hdr.IdType == FDCAN_STANDARD_ID)
            {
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
                    default:
                        break;;
                }
            }
            else if (hdr.IdType == FDCAN_EXTENDED_ID)
            {
                motor_process_rx_frame(&hfdcan2, &hdr, d);
            }
        }
    }
}