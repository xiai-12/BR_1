#include "bmi088.h"

BMI088_Data_t imu_data;

static uint8_t s_bmi088_initialized = 0U;

static BMI088_Status_t bmi088_spi_transfer(uint8_t tx, uint8_t *rx)
{
    if (HAL_SPI_TransmitReceive(&hspi2, &tx, rx, 1U,BMI088_SPI_TIMEOUT_MS) != HAL_OK)
    {
        return BMI088_ERROR_SPI;
    }
    return BMI088_OK;
}

static BMI088_Status_t bmi088_read_regs(GPIO_TypeDef *cs_port,uint16_t cs_pin,uint8_t reg,uint8_t *data,uint16_t length,uint8_t accel_dummy_byte)
{
    BMI088_Status_t status;
    uint8_t discard = 0U;
    uint16_t i;

    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_RESET);

    status = bmi088_spi_transfer((uint8_t)(reg | 0x80U), &discard);

    if ((status == BMI088_OK) && (accel_dummy_byte != 0U))
    {
        status = bmi088_spi_transfer(0x00U, &discard);
    }

    for (i = 0U; (i < length) && (status == BMI088_OK); ++i)
    {
        status = bmi088_spi_transfer(0x00U, &data[i]);
    }

    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);
    return status;
}

static BMI088_Status_t bmi088_write_reg(GPIO_TypeDef *cs_port,uint16_t cs_pin,uint8_t reg,uint8_t value)
{
    BMI088_Status_t status;
    uint8_t discard = 0U;

    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_RESET);

    status = bmi088_spi_transfer((uint8_t)(reg & 0x7FU), &discard);
    if (status == BMI088_OK)
    {
        status = bmi088_spi_transfer(value, &discard);
    }

    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);
    return status;
}

BMI088_Status_t bmi088_acc_read(uint8_t reg, uint8_t *data,uint16_t length)
{
    HAL_GPIO_WritePin(BMI088_GYRO_CS_PORT, BMI088_GYRO_CS_PIN, GPIO_PIN_SET);
    return bmi088_read_regs(BMI088_ACC_CS_PORT, BMI088_ACC_CS_PIN,reg, data, length, 1U);
}

BMI088_Status_t bmi088_gyro_read(uint8_t reg, uint8_t *data,uint16_t length)
{
    HAL_GPIO_WritePin(BMI088_ACC_CS_PORT, BMI088_ACC_CS_PIN, GPIO_PIN_SET);
    return bmi088_read_regs(BMI088_GYRO_CS_PORT, BMI088_GYRO_CS_PIN,reg, data, length, 0U);
}

BMI088_Status_t bmi088_acc_write(uint8_t reg, uint8_t value)
{
    HAL_GPIO_WritePin(BMI088_GYRO_CS_PORT, BMI088_GYRO_CS_PIN, GPIO_PIN_SET);
    return bmi088_write_reg(BMI088_ACC_CS_PORT, BMI088_ACC_CS_PIN,reg, value);
}

BMI088_Status_t bmi088_gyro_write(uint8_t reg, uint8_t value)
{
    HAL_GPIO_WritePin(BMI088_ACC_CS_PORT, BMI088_ACC_CS_PIN, GPIO_PIN_SET);
    return bmi088_write_reg(BMI088_GYRO_CS_PORT, BMI088_GYRO_CS_PIN,reg, value);
}

int16_t bmi088_decode_s16_le(const uint8_t *data)
{
    return (int16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

BMI088_Status_t bmi088_init(void)
{
    BMI088_Status_t status;
    uint8_t id = 0U;

    HAL_GPIO_WritePin(BMI088_ACC_CS_PORT, BMI088_ACC_CS_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BMI088_GYRO_CS_PORT, BMI088_GYRO_CS_PIN, GPIO_PIN_SET);
    HAL_Delay(2U);

    status = bmi088_acc_read(BMI088_ACC_CHIP_ID_REG, &id, 1U);
    if (status != BMI088_OK)
    {
        return status;
    }
    HAL_Delay(1U);

    id = 0U;
    status = bmi088_acc_read(BMI088_ACC_CHIP_ID_REG, &id, 1U);
    if (status != BMI088_OK)
    {
        return status;
    }
    if (id != BMI088_ACC_CHIP_ID)
    {
        return BMI088_ERROR_ACC_ID;
    }

    status = bmi088_gyro_read(BMI088_GYRO_CHIP_ID_REG, &id, 1U);
    if (status != BMI088_OK)
    {
        return status;
    }
    if (id != BMI088_GYRO_CHIP_ID)
    {
        return BMI088_ERROR_GYRO_ID;
    }

    /* 使能加速度计；写入 0x04 后至少等待 450 us。 */
    status = bmi088_acc_write(BMI088_ACC_PWR_CTRL_REG, BMI088_ACC_ENABLE);
    if (status != BMI088_OK)
    {
        return status;
    }
    HAL_Delay(1U);

    status = bmi088_acc_write(BMI088_ACC_PWR_CONF_REG,
                              BMI088_ACC_POWER_ACTIVE);
    if (status != BMI088_OK)
    {
        return status;
    }
    HAL_Delay(1U);

    status = bmi088_acc_write(BMI088_ACC_CONF_REG, BMI088_ACC_CONF_VALUE);
    if (status != BMI088_OK)
    {
        return status;
    }
    status = bmi088_acc_write(BMI088_ACC_RANGE_REG, BMI088_ACC_RANGE_VALUE);
    if (status != BMI088_OK)
    {
        return status;
    }

    status = bmi088_gyro_write(BMI088_GYRO_LPM1_REG,
                               BMI088_GYRO_NORMAL_MODE);
    if (status != BMI088_OK)
    {
        return status;
    }
    HAL_Delay(1U);

    status = bmi088_gyro_write(BMI088_GYRO_RANGE_REG,
                               BMI088_GYRO_RANGE_VALUE);
    if (status != BMI088_OK)
    {
        return status;
    }
    status = bmi088_gyro_write(BMI088_GYRO_BW_REG, BMI088_GYRO_BW_VALUE);
    if (status != BMI088_OK)
    {
        return status;
    }

    HAL_Delay(2U);
    return BMI088_OK;
}

BMI088_Status_t BMI088_ReadData(BMI088_Data_t *data)
{
    BMI088_Status_t status;
    BMI088_Data_t sample = {0};
    uint8_t buffer[6];
    uint16_t temp_u11;
    int16_t temp_s11;
    uint8_t i;

    if (data == NULL)
    {
        return BMI088_ERROR_PARAM;
    }

    if (s_bmi088_initialized == 0U)
    {
        status = bmi088_init();
        if (status != BMI088_OK)
        {
            return status;
        }
        s_bmi088_initialized = 1U;
    }

    status = bmi088_acc_read(BMI088_ACC_DATA_REG, buffer, 6U);
    if (status != BMI088_OK)
    {
        return status;
    }

    for (i = 0U; i < 3U; ++i)
    {
        sample.accel_raw[i] = bmi088_decode_s16_le(&buffer[2U * i]);
        sample.accel_mps2[i] = (float)sample.accel_raw[i] * BMI088_ACC_SCALE_MPS2;
    }

    status = bmi088_gyro_read(BMI088_GYRO_DATA_REG, buffer, 6U);
    if (status != BMI088_OK)
    {
        return status;
    }

    for (i = 0U; i < 3U; ++i)
    {
        sample.gyro_raw[i] = bmi088_decode_s16_le(&buffer[2U * i]);
        sample.gyro_rad_s[i] = (float)sample.gyro_raw[i] * BMI088_GYRO_SCALE_RAD_S;
    }

    status = bmi088_acc_read(BMI088_ACC_TEMP_REG, buffer, 2U);
    if (status != BMI088_OK)
    {
        return status;
    }

    temp_u11 = (uint16_t)(((uint16_t)buffer[0] << 3) | (buffer[1] >> 5));
    temp_s11 = (temp_u11 > 1023U)? (int16_t)((int32_t)temp_u11 - 2048): (int16_t)temp_u11;
    sample.temperature_c = (float)temp_s11 * 0.125f + 23.0f;

    *data = sample;
    return BMI088_OK;
}
