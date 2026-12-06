#include "odometria.h"
#include <math.h>
#include <string.h>

#define ODOMETRIA_DOS_PI (6.2831853071795864769f)

static bool NumeroValido(float x)
{
    return isfinite(x) != 0;
}

static bool VelocidadesValidas(const MecanumRuedas *w)
{
    return NumeroValido(w->fl_rad_s) && NumeroValido(w->fr_rad_s) &&
           NumeroValido(w->rl_rad_s) && NumeroValido(w->rr_rad_s);
}

static void IntegrarPose(OdometriaPose *pose, const MecanumVelocidad *v,
                        float yaw_rate, float dt_s)
{
    /* Punto medio: mejora la integracion cuando el chasis gira y se traslada. */
    const float delta_yaw = yaw_rate * dt_s;
    const float theta_media = pose->yaw_rad + (0.5f * delta_yaw);
    const float c = cosf(theta_media);
    const float s = sinf(theta_media);

    /* Rotacion cuerpo -> odom: +X frente, +Y izquierda. */
    pose->x_m += (v->longitudinal_m_s * c - v->lateral_m_s * s) * dt_s;
    pose->y_m += (v->longitudinal_m_s * s + v->lateral_m_s * c) * dt_s;
    pose->yaw_rad += delta_yaw;
    pose->velocidad = *v;
    pose->velocidad.yaw_rad_s = yaw_rate;
    pose->valida = true;
}

static void MarcarInvalida(OdometriaPose *pose)
{
    pose->valida = false;
    memset(&pose->velocidad, 0, sizeof(pose->velocidad));
}

bool Odometria_Init(OdometriaEstado *estado, const MecanumGeometria *geometria)
{
    if ((estado == NULL) || (geometria == NULL) ||
        !NumeroValido(geometria->radio_rueda_m) ||
        !NumeroValido(geometria->semilargo_m) ||
        !NumeroValido(geometria->semiancho_m) ||
        (geometria->radio_rueda_m <= 0.0f) ||
        (geometria->semilargo_m <= 0.0f) ||
        (geometria->semiancho_m <= 0.0f))
    {
        return false;
    }
    memset(estado, 0, sizeof(*estado));
    estado->geometria = *geometria;
    return true;
}

void Odometria_Reset(OdometriaEstado *estado)
{
    if (estado != NULL)
    {
        const MecanumGeometria geometria = estado->geometria;
        memset(estado, 0, sizeof(*estado));
        estado->geometria = geometria;
    }
}

bool Odometria_Actualizar(OdometriaEstado *estado,
                          const OdometriaEntrada *entrada,
                          float dt_s)
{
    if ((estado == NULL) || (entrada == NULL) ||
        !NumeroValido(dt_s) || (dt_s <= 0.0f))
    {
        return false;
    }

    MecanumVelocidad principal_v = {0};
    MecanumVelocidad omron_v = {0};
    const bool principal_ok = entrada->roboclaw_valido &&
                              VelocidadesValidas(&entrada->roboclaw_rad_s) &&
                              Mecanum_CinematicaDirecta(&estado->geometria,
                                    &entrada->roboclaw_rad_s, &principal_v);
    const bool omron_ok = entrada->omron_valido &&
                          VelocidadesValidas(&entrada->omron_rad_s) &&
                          Mecanum_CinematicaDirecta(&estado->geometria,
                                    &entrada->omron_rad_s, &omron_v);
    const bool imu_ok = entrada->imu_valida && NumeroValido(entrada->imu_gz_rad_s);

    estado->imu_valida = imu_ok;
    if (imu_ok)
    {
        estado->yaw_imu_rad += entrada->imu_gz_rad_s * dt_s;
    }

    if (principal_ok)
    {
        IntegrarPose(&estado->principal, &principal_v, principal_v.yaw_rad_s, dt_s);
        IntegrarPose(&estado->con_imu, &principal_v,
                    imu_ok ? entrada->imu_gz_rad_s : principal_v.yaw_rad_s, dt_s);
    }
    else
    {
        MarcarInvalida(&estado->principal);
        MarcarInvalida(&estado->con_imu);
    }

    if (omron_ok)
    {
        IntegrarPose(&estado->omron, &omron_v, omron_v.yaw_rad_s, dt_s);
    }
    else
    {
        MarcarInvalida(&estado->omron);
    }

    return true;
}

bool Odometria_CuentasARadianes(int32_t cuentas, float cpr_efectivo,
                                float *angulo_rad)
{
    if ((angulo_rad == NULL) || !NumeroValido(cpr_efectivo) ||
        (cpr_efectivo <= 0.0f))
    {
        return false;
    }
    *angulo_rad = ((float)cuentas) * (ODOMETRIA_DOS_PI / cpr_efectivo);
    return true;
}

bool Odometria_PpsARadS(float cuentas_por_segundo, float cpr_efectivo,
                        float *velocidad_rad_s)
{
    if ((velocidad_rad_s == NULL) || !NumeroValido(cuentas_por_segundo) ||
        !NumeroValido(cpr_efectivo) || (cpr_efectivo <= 0.0f))
    {
        return false;
    }
    *velocidad_rad_s = cuentas_por_segundo * (ODOMETRIA_DOS_PI / cpr_efectivo);
    return true;
}

bool Odometria_DeltaCuentasARadS(int32_t delta_cuentas, float cpr_efectivo,
                                float dt_s, float *velocidad_rad_s)
{
    if ((velocidad_rad_s == NULL) || !NumeroValido(dt_s) || (dt_s <= 0.0f) ||
        !NumeroValido(cpr_efectivo) || (cpr_efectivo <= 0.0f))
    {
        return false;
    }
    *velocidad_rad_s = ((float)delta_cuentas) *
                       (ODOMETRIA_DOS_PI / (cpr_efectivo * dt_s));
    return true;
}
