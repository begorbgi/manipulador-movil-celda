#ifndef MECANUM_H
#define MECANUM_H

#include <stdbool.h>

/* Geometria medida en Tlaloc. Modificar aqui si cambia el chasis. */
#define TLALOC_DIAMETRO_RUEDA_M  (0.20608f)
#define TLALOC_RADIO_RUEDA_M     (TLALOC_DIAMETRO_RUEDA_M * 0.5f)
#define TLALOC_DIST_EJES_M      (0.424f) /* centros delanteros-traseros */
#define TLALOC_DIST_LADOS_M     (0.424f) /* centros izquierdos-derechos */
#define TLALOC_SEMILARGO_M      (TLALOC_DIST_EJES_M * 0.5f)
#define TLALOC_SEMIANCHO_M      (TLALOC_DIST_LADOS_M * 0.5f)

typedef struct
{
    float radio_rueda_m;
    float semilargo_m;
    float semiancho_m;
} MecanumGeometria;

typedef struct
{
    float longitudinal_m_s;
    float lateral_m_s;
    float yaw_rad_s;
} MecanumVelocidad;

typedef struct
{
    float fl_rad_s;
    float fr_rad_s;
    float rl_rad_s;
    float rr_rad_s;
} MecanumRuedas;

/* Devuelve las dimensiones medidas de Tlaloc. */
MecanumGeometria Mecanum_GeometriaTlaloc(void);

/* Convencion de cuerpo ROS 2 / matriz Clase7:
 * longitudinal = vx: +X hacia el frente.
 * lateral      = vy: +Y hacia la izquierda.
 * yaw          = wz: +Z antihorario visto desde arriba.
 * Modelo ideal de ruedas mecanum con L = semilargo + semiancho.
 * Se ASUME que las filas 1,2,3,4 de la matriz del profesor se asignan
 * respectivamente a FL, FR, RL, RR. Verificar esta asignacion y el sentido
 * positivo real de cada motor/encoder antes de habilitar movimiento.
 * RoboClaw M1/M2 -> FL/FR/RL/RR: asignacion fisica PENDIENTE.
 * Entrada/salida: velocidad de rueda en rad/s (no RPM ni PPS).
 */
bool Mecanum_CinematicaInversa(const MecanumGeometria *geometria,
                              const MecanumVelocidad *robot,
                              MecanumRuedas *ruedas);

bool Mecanum_CinematicaDirecta(const MecanumGeometria *geometria,
                              const MecanumRuedas *ruedas,
                              MecanumVelocidad *robot);

#endif
