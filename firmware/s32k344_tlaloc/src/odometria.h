#ifndef ODOMETRIA_H
#define ODOMETRIA_H

#include <stdbool.h>
#include <stdint.h>
#include "mecanum.h"

/*
 * Odometria plana de Tlaloc, sin acceso directo a hardware.
 * Marco del cuerpo ROS 2 / Clase7: +X frente, +Y izquierda, +Z arriba.
 *   longitudinal = vx (+X), lateral = vy (+Y), yaw positivo antihorario.
 * Marco global odom: x al frente inicial, y a la izquierda inicial.
 * Orden de ruedas asumido: FL, FR, RL, RR. Angulos SIN normalizar.
 * IMPORTANTE: orden real de ruedas, signo encoder, montaje mecanum y
 * orientacion IMU requieren validacion fisica antes del control.
 */
typedef struct
{
    float x_m;
    float y_m;
    float yaw_rad;
    MecanumVelocidad velocidad;  /* cuerpo: m/s y rad/s; cero si invalida */
    bool valida;                 /* indica si hubo lectura valida en la ultima actualizacion */
} OdometriaPose;

typedef struct
{
    MecanumGeometria geometria;
    OdometriaPose principal;     /* RoboClaw: encoders integrados */
    OdometriaPose omron;         /* validacion independiente */
    OdometriaPose con_imu;       /* traslacion RoboClaw + yaw IMU (NO es EKF) */
    float yaw_imu_rad;           /* orientacion integrada solo con giróscopo */
    bool imu_valida;
} OdometriaEstado;

typedef struct
{
    MecanumRuedas roboclaw_rad_s; /* velocidades de salida de rueda, con signo */
    MecanumRuedas omron_rad_s;    /* velocidades de salida de rueda, con signo */
    float imu_gz_rad_s;          /* eje Z corregido y orientado al marco del robot */
    bool roboclaw_valido;        /* TRUE solo si las 4 ruedas tienen datos nuevos */
    bool omron_valido;           /* TRUE solo si las 4 ruedas tienen datos nuevos */
    bool imu_valida;             /* TRUE solo si lectura I2C valida */
} OdometriaEntrada;

/* Inicializa la odometria en el origen. No modifica perifericos. */
bool Odometria_Init(OdometriaEstado *estado, const MecanumGeometria *geometria);
void Odometria_Reset(OdometriaEstado *estado);

/* Actualiza cada fuente disponible, usando tiempo REAL entre muestras (s).
 * La salida 'con_imu' toma yaw del giroscopio si la IMU es valida, o yaw de
 * ruedas RoboClaw si no lo es. No fusiona estadisticamente sensores.
 * Cuando faltan lecturas, no integra ceros inventados: congela esa estimacion.
 * No realiza lectura, calibracion ni deteccion de hardware.
 */
bool Odometria_Actualizar(OdometriaEstado *estado,
                          const OdometriaEntrada *entrada,
                          float dt_s);

/* Herramientas de conversion para los adaptadores de los sensores.
 * CPR efectivo = cuentas que entrega el sistema POR VUELTA DE RUEDA.
 * Debe incluir x1/x2/x4 y relacion del reductor si corresponde.
 * En caso de CPR no validado (<=0), devuelven FALSE.
 * La escala de signo (+1/-1) se aplica fuera, al mapear cada rueda.
 */
bool Odometria_CuentasARadianes(int32_t cuentas, float cpr_efectivo,
                                float *angulo_rad);
bool Odometria_PpsARadS(float cuentas_por_segundo, float cpr_efectivo,
                        float *velocidad_rad_s);
bool Odometria_DeltaCuentasARadS(int32_t delta_cuentas, float cpr_efectivo,
                                float dt_s, float *velocidad_rad_s);

#endif
