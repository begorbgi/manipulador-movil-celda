#ifndef MPU6500_H
#define MPU6500_H

#include <stdint.h>
#include <stdbool.h>

typedef struct
{
    int16_t ax;
    int16_t ay;
    int16_t az;
    int16_t temperatura;
    int16_t gx;
    int16_t gy;
    int16_t gz;
} Mpu6500_Raw;

/* El controlador I2C debe estar inicializado antes de llamar estas funciones. */
bool Mpu6500_Init(uint8_t *who_am_i);
bool Mpu6500_ReadRaw(Mpu6500_Raw *data);
uint32_t Mpu6500_LastStatus(void);
uint8_t Mpu6500_Address(void);
uint8_t Mpu6500_ErrorStage(void);

#endif
