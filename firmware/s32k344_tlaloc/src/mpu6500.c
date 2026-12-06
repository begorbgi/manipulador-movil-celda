
#include "mpu6500.h"
#include "Lpi2c_Ip.h"
#include "Lpi2c_Ip_Sa_PBcfg.h"
#include "tiempo.h"

#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>

#define MPU_I2C_INSTANCE      1U
#define MPU_I2C_TIMEOUT_TICKS 1000000U

#define MPU_REG_WHO_AM_I      0x75U
#define MPU_REG_PWR_MGMT_1    0x6BU
#define MPU_REG_PWR_MGMT_2    0x6CU
#define MPU_REG_ACCEL_CONFIG  0x1CU
#define MPU_REG_GYRO_CONFIG   0x1BU
#define MPU_REG_ACCEL_XOUT_H  0x3BU

#define MPU_WHO_AM_I_VALUE    0x70U

static uint8_t direccion = 0x68U;
static uint32_t ultimo_estado = (uint32_t)LPI2C_IP_ERROR_STATUS;
static uint8_t etapa_error = 0U;

static bool I2c_Ok(Lpi2c_Ip_StatusType estado)
{
    ultimo_estado = (uint32_t)estado;
    return (estado == LPI2C_IP_SUCCESS_STATUS);
}

uint8_t Mpu6500_ErrorStage(void)
{
    return etapa_error;
}

static bool Leer_Registros(uint8_t registro,
                           uint8_t *datos,
                           uint32_t longitud)
{
    uint8_t comando = registro;
    Lpi2c_Ip_StatusType estado;

    etapa_error = 0U;

    if ((datos == NULL) || (longitud == 0U))
    {
        ultimo_estado = (uint32_t)LPI2C_IP_ERROR_STATUS;
        return false;
    }

    Lpi2c_Ip_MasterSetSlaveAddr(
        MPU_I2C_INSTANCE,
        direccion,
        FALSE
    );

    // Primero indicamos qué registro queremos leer.
    etapa_error = 1U;

    estado = Lpi2c_Ip_MasterSendDataBlocking(
        MPU_I2C_INSTANCE,
        &comando,
        1U,
        FALSE,
        MPU_I2C_TIMEOUT_TICKS
    );

    if (!I2c_Ok(estado))
    {
        return false;
    }

    // Después recibimos los datos del registro.
    etapa_error = 2U;

    estado = Lpi2c_Ip_MasterReceiveDataBlocking(
        MPU_I2C_INSTANCE,
        datos,
        longitud,
        TRUE,
        MPU_I2C_TIMEOUT_TICKS
    );

    if (!I2c_Ok(estado))
    {
        return false;
    }

    etapa_error = 0U;
    return true;
}

static bool Escribir_Registro(uint8_t registro, uint8_t valor)
{
    uint8_t datos[2] = {registro, valor};
    Lpi2c_Ip_StatusType estado;

    Lpi2c_Ip_MasterSetSlaveAddr(
        MPU_I2C_INSTANCE,
        direccion,
        FALSE
    );

    etapa_error = 3U;

    estado = Lpi2c_Ip_MasterSendDataBlocking(
        MPU_I2C_INSTANCE,
        datos,
        2U,
        TRUE,
        MPU_I2C_TIMEOUT_TICKS
    );

    if (!I2c_Ok(estado))
    {
        return false;
    }

    etapa_error = 0U;
    return true;
}

bool Mpu6500_Init(uint8_t *who_am_i)
{
    uint8_t id = 0U;
    uint8_t i;

    const uint8_t direcciones[2] = {0x68U, 0x69U};

    if (who_am_i != NULL)
    {
        *who_am_i = 0U;
    }

    // Comprobamos las dos posibles direcciones I2C.
    for (i = 0U; i < 1U; ++i)
    {
        direccion = direcciones[i];

        if (Leer_Registros(MPU_REG_WHO_AM_I, &id, 1U) &&
            (id == MPU_WHO_AM_I_VALUE))
        {
            if (who_am_i != NULL)
            {
                *who_am_i = id;
            }

            break;
        }
    }

    if (i == 1U)
    {
        return false;
    }

    // Despertamos el sensor y seleccionamos su reloj.
    if (!Escribir_Registro(MPU_REG_PWR_MGMT_1, 0x01U))
    {
        return false;
    }

    Tiempo_EsperarUs(10000U);

    // Habilitamos todos los ejes del acelerómetro y giroscopio.
    if (!Escribir_Registro(MPU_REG_PWR_MGMT_2, 0x00U))
    {
        return false;
    }

    // Acelerómetro: rango de +/-2 g.
    if (!Escribir_Registro(MPU_REG_ACCEL_CONFIG, 0x00U))
    {
        return false;
    }

    // Giroscopio: rango de +/-250 grados/s.
    if (!Escribir_Registro(MPU_REG_GYRO_CONFIG, 0x00U))
    {
        return false;
    }

    etapa_error = 0U;
    return true;
}

static int16_t Unir_Bytes(uint8_t alto, uint8_t bajo)
{
    uint16_t valor = ((uint16_t)alto << 8U) | (uint16_t)bajo;
    return (int16_t)valor;
}

bool Mpu6500_ReadRaw(Mpu6500_Raw *data)
{
    uint8_t buf[14];

    if (data == NULL)
    {
        ultimo_estado = (uint32_t)LPI2C_IP_ERROR_STATUS;
        return false;
    }

    if (!Leer_Registros(MPU_REG_ACCEL_XOUT_H, buf, sizeof(buf)))
    {
        return false;
    }

    data->ax = Unir_Bytes(buf[0], buf[1]);
    data->ay = Unir_Bytes(buf[2], buf[3]);
    data->az = Unir_Bytes(buf[4], buf[5]);

    data->temperatura = Unir_Bytes(buf[6], buf[7]);

    data->gx = Unir_Bytes(buf[8], buf[9]);
    data->gy = Unir_Bytes(buf[10], buf[11]);
    data->gz = Unir_Bytes(buf[12], buf[13]);

    return true;
}

uint32_t Mpu6500_LastStatus(void)
{
    return ultimo_estado;
}

uint8_t Mpu6500_Address(void)
{
    return direccion;
}
