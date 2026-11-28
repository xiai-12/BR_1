#ifndef __BMI088_H
#define __BMI088_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>
#include "spi.h"

#define BMI088_ACC_CS_PORT      ACC_CS_GPIO_Port
#define BMI088_ACC_CS_PIN       ACC_CS_Pin

#define BMI088_GYRO_CS_PORT     GYRO_CS_GPIO_Port
#define BMI088_GYRO_CS_PIN      GYRO_CS_Pin


#define BMI088_SPI_TIMEOUT_MS    10U

/* 加速度计寄存器。 */
#define BMI088_ACC_CHIP_ID_REG   0x00U
#define BMI088_ACC_CHIP_ID       0x1EU
#define BMI088_ACC_DATA_REG      0x12U
#define BMI088_ACC_TEMP_REG      0x22U
#define BMI088_ACC_CONF_REG      0x40U
#define BMI088_ACC_RANGE_REG     0x41U
#define BMI088_ACC_PWR_CONF_REG  0x7CU
#define BMI088_ACC_PWR_CTRL_REG  0x7DU

/* 陀螺仪寄存器。 */
#define BMI088_GYRO_CHIP_ID_REG  0x00U
#define BMI088_GYRO_CHIP_ID      0x0FU
#define BMI088_GYRO_DATA_REG     0x02U
#define BMI088_GYRO_RANGE_REG    0x0FU
#define BMI088_GYRO_BW_REG       0x10U
#define BMI088_GYRO_LPM1_REG     0x11U

/* 配置：加速度 ±6 g、100 Hz；陀螺仪 ±2000 dps、1000 Hz/116 Hz。 */
#define BMI088_ACC_CONF_VALUE    0xA8U
#define BMI088_ACC_RANGE_VALUE   0x01U
#define BMI088_GYRO_RANGE_VALUE  0x00U
#define BMI088_GYRO_BW_VALUE     0x02U

#define BMI088_ACC_POWER_ACTIVE  0x00U
#define BMI088_ACC_ENABLE        0x04U
#define BMI088_GYRO_NORMAL_MODE  0x00U

#define BMI088_ACC_SCALE_MPS2    (6.0f * 9.80665f / 32768.0f)
#define BMI088_GYRO_SCALE_RAD_S  (2000.0f * 0.017453292519943295f / 32768.0f)

typedef enum
{
    BMI088_OK = 0,
    BMI088_ERROR_PARAM,
    BMI088_ERROR_SPI,
    BMI088_ERROR_ACC_ID,
    BMI088_ERROR_GYRO_ID
} BMI088_Status_t;

typedef struct
{
    /* 数组顺序均为 X、Y、Z，轴向与 BMI088 芯片丝印/数据手册一致。 */
    int16_t accel_raw[3];
    int16_t gyro_raw[3];
    float accel_mps2[3];   /* 加速度，单位 m/s^2，量程 ±6 g */
    float gyro_rad_s[3];   /* 角速度，单位 rad/s，量程 ±2000 dps */
    float temperature_c;   /* 加速度计内部温度，单位 °C */
} BMI088_Data_t;



BMI088_Status_t bmi088_acc_read(uint8_t reg, uint8_t *data,uint16_t length);
BMI088_Status_t bmi088_gyro_read(uint8_t reg, uint8_t *data,uint16_t length);
BMI088_Status_t bmi088_acc_write(uint8_t reg, uint8_t value);
BMI088_Status_t bmi088_gyro_write(uint8_t reg, uint8_t value);
int16_t bmi088_decode_s16_le(const uint8_t *data);

BMI088_Status_t BMI088_ReadData(BMI088_Data_t *data);
BMI088_Status_t bmi088_init(void);
extern BMI088_Data_t imu_data;


#ifdef __cplusplus
}
#endif

#endif /* __BMI088_H */
