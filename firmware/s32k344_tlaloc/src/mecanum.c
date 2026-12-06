#include "mecanum.h"

MecanumGeometria Mecanum_GeometriaTlaloc(void)
{
    MecanumGeometria g;
    g.radio_rueda_m = TLALOC_RADIO_RUEDA_M;
    g.semilargo_m = TLALOC_SEMILARGO_M;
    g.semiancho_m = TLALOC_SEMIANCHO_M;
    return g;
}

static bool GeometriaValida(const MecanumGeometria *g)
{
    return (g != 0) && (g->radio_rueda_m > 0.0f) &&
           (g->semilargo_m > 0.0f) && (g->semiancho_m > 0.0f);
}

bool Mecanum_CinematicaInversa(const MecanumGeometria *g,
                              const MecanumVelocidad *v,
                              MecanumRuedas *w)
{
    if (!GeometriaValida(g) || (v == 0) || (w == 0))
    {
        return false;
    }

    const float L = g->semilargo_m + g->semiancho_m;
    const float inv_r = 1.0f / g->radio_rueda_m;

    /* Clase7: filas 1..4 asignadas provisionalmente a FL, FR, RL, RR. */
    w->fl_rad_s = (v->longitudinal_m_s - v->lateral_m_s - L * v->yaw_rad_s) * inv_r;
    w->fr_rad_s = (v->longitudinal_m_s + v->lateral_m_s + L * v->yaw_rad_s) * inv_r;
    w->rl_rad_s = (v->longitudinal_m_s + v->lateral_m_s - L * v->yaw_rad_s) * inv_r;
    w->rr_rad_s = (v->longitudinal_m_s - v->lateral_m_s + L * v->yaw_rad_s) * inv_r;
    return true;
}

bool Mecanum_CinematicaDirecta(const MecanumGeometria *g,
                              const MecanumRuedas *w,
                              MecanumVelocidad *v)
{
    if (!GeometriaValida(g) || (w == 0) || (v == 0))
    {
        return false;
    }

    const float L = g->semilargo_m + g->semiancho_m;
    const float k = g->radio_rueda_m * 0.25f;

    /* Pseudoinversa coherente con la matriz de cinemática inversa. */
    v->longitudinal_m_s = k * (w->fl_rad_s + w->fr_rad_s + w->rl_rad_s + w->rr_rad_s);
    v->lateral_m_s = k * (-w->fl_rad_s + w->fr_rad_s + w->rl_rad_s - w->rr_rad_s);
    v->yaw_rad_s = (k / L) * (-w->fl_rad_s + w->fr_rad_s - w->rl_rad_s + w->rr_rad_s);
    return true;
}
