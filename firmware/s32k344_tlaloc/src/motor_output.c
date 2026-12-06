#include "motor_output.h"
#include "roboclaw.h"
#include "Lpuart_Uart_Ip.h"
#include "Lpuart_Uart_Ip_Sa_PBcfg.h"
#include <stdio.h>

#define DOS_PI 6.28318530718f

/* Asignacion fisica rueda -> RoboClaw / canal / signo.
 * Orden del arreglo: FL, FR, RL, RR (igual que MecanumRuedas y la matriz Clase7).
 * Motor 1 = FL y motor 2 = FR en el driver 1; motor 3 = RL y motor 4 = RR en el driver 2.
 * *** VERIFICAR con ruedas al aire: el signo debe hacer que +rad/s mueva la rueda
 *     HACIA ADELANTE. Los motores del lado derecho suelen ir espejados (signo -1). ***
 * 18-nov: las 4 medidas con Motion Studio (sin Reverse en el driver): +duty = hacia atras -> -1.
 *        Confirmar con la primera prueba del firmware (ruedas al aire). */
typedef struct {
    uint8_t direccion;   /* 0x80 o 0x81 */
    uint8_t canal;       /* 1 = M1, 2 = M2 */
    int8_t  signo;       /* +1 o -1 */
    uint32_t qpps;
    const char *nombre;
} MotorMapa;

/* v31 (29-nov): traseras de vuelta a la asignacion original.
 *   Con "Swap Encoder Channels" activado por error en la RoboClaw 0x81, cada motor trasero
 *   se controlaba con el encoder de la otra rueda y la prueba v3 midio una asignacion falsa.
 *   Con el Swap desactivado en 0x81 (29-nov), la prueba integral v4 mostro (Omron):
 *   mandar 0x81 M2 mueve la rueda RR hacia atras y 0x81 M1 mueve RL hacia atras. Por eso:
 *   RL = 0x81 M1 (-1), RR = 0x81 M2 (-1). Validar con la prueba integral v5 (7 de 7).
 * v29 (26-nov): robot volteado. Medido con la prueba integral v3 (ruedas al aire):
 *   FL = 0x80 M1 (-1), FR = 0x80 M2 (-1)  -> sin cambio
 *   RL = 0x81 M2 (+1), RR = 0x81 M1 (+1)  -> traseras intercambiadas y con signo invertido.
 * El QPPS va con el MOTOR fisico: ROBOCLAW_QPPS_RL es el de 0x81 M1 y ROBOCLAW_QPPS_RR
 * el de 0x81 M2 (los nombres vienen de la asignacion anterior). */
static const MotorMapa k_mapa[4] = {
    { ROBOCLAW_A_ADDRESS, 1U, -1, ROBOCLAW_QPPS_FL, "FL" },
    { ROBOCLAW_A_ADDRESS, 2U, -1, ROBOCLAW_QPPS_FR, "FR" },
    { ROBOCLAW_B_ADDRESS, 1U, -1, ROBOCLAW_QPPS_RL, "RL" },   /* v31: 0x81 M1 (QPPS 8250) */
    { ROBOCLAW_B_ADDRESS, 2U, -1, ROBOCLAW_QPPS_RR, "RR" },   /* v31: 0x81 M2 (QPPS 9240) */
};

#if (TLALOC_MOTORES_REALES == 1)
/* v29: arma los paquetes por direccion/canal segun k_mapa (antes se enviaba por posicion fija). */
static void Paquetes(const int32_t c[4], int32_t a[2], int32_t b[2])
{
    uint8_t k;
    a[0] = 0; a[1] = 0; b[0] = 0; b[1] = 0;
    for (k = 0U; k < 4U; ++k) {
        int32_t *dst = (k_mapa[k].direccion == ROBOCLAW_A_ADDRESS) ? a : b;
        dst[(k_mapa[k].canal == 1U) ? 0U : 1U] = c[k];
    }
}
#endif

static void (*s_log)(const char *) = NULL;
static boolean  s_qpps_ok = FALSE;
static boolean  s_falla = FALSE;
static boolean  s_esperando_cero = TRUE;    /* al arrancar se exige un comando cero */
static boolean  s_activo = FALSE;
static boolean  s_cambio = TRUE;
static boolean  s_aviso_cero = FALSE;
static uint32_t s_ultimo_envio = 0U;
#if (TLALOC_MOTORES_REALES == 0)
static uint32_t s_ultimo_log = 0U;
#endif
#if (TLALOC_MOTORES_REALES == 1)
static uint32_t s_ultimo_ok[2] = {0U, 0U};   /* ultima respuesta buena de 0x80 y 0x81 */
static boolean  s_com_ok = TRUE;              /* las dos contestan dentro del limite */
static unsigned s_reintentos_ok = 0U;
#endif
static int32_t  s_cuentas[4] = {0, 0, 0, 0};
static unsigned s_envios_ok = 0U;
static unsigned s_envios_err = 0U;
static unsigned s_escalados = 0U;
static float    s_escala_ultima = 1.0f;

/* Sin libm: valor absoluto y redondeo propios. */
static float Abs(float x) { return (x < 0.0f) ? -x : x; }
static int32_t Redondear(float x)
{
    if (x > 2.0e9f)  { return 2000000000; }
    if (x < -2.0e9f) { return -2000000000; }
    return (x >= 0.0f) ? (int32_t)(x + 0.5f) : -(int32_t)(-x + 0.5f);
}

static void Log(const char *t) { if (s_log != NULL) { s_log(t); } }

static void Marcar(boolean *var, boolean valor)
{
    if (*var != valor) { *var = valor; s_cambio = TRUE; }
}

/* v32 (1-dic): ultimo voltaje que midio cada RoboClaw, para usarlo si el ADC no da dato. */
static boolean  s_rc_bat_ok = FALSE;
static uint32_t s_rc_bat_mV = 0U;
static uint8_t  s_rc_bat_fallas = 0U;   /* lecturas seguidas sin respuesta */

boolean MotorOutput_BateriaRC(uint32_t *mV)
{
    if (mV != NULL) { *mV = s_rc_bat_ok ? s_rc_bat_mV : 0U; }
    return s_rc_bat_ok;
}

#if (TLALOC_MOTORES_REALES == 1) || (TLALOC_RC_DIAGNOSTICO == 1)
static void LeerBaterias(void)
{
    char msg[96];
    uint16_t dv = 0U;
    boolean ok_a = RoboClaw_ReadMainBattery(ROBOCLAW_A_ADDRESS, &dv) ? TRUE : FALSE;
    unsigned va = dv;
    dv = 0U;
    boolean ok_b = RoboClaw_ReadMainBattery(ROBOCLAW_B_ADDRESS, &dv) ? TRUE : FALSE;
    {
        /* La mayor de las lecturas validas (las dos miden la misma bateria). 0.1 V -> mV */
        uint32_t m = 0U;
        if (ok_a && (va > 0U)) { m = (uint32_t)va * 100U; }
        if (ok_b && (dv > 0U) && ((uint32_t)dv * 100U > m)) { m = (uint32_t)dv * 100U; }
        if (m > 0U) {
            s_rc_bat_ok = TRUE; s_rc_bat_mV = m; s_rc_bat_fallas = 0U;
        } else if (++s_rc_bat_fallas >= 3U) {   /* 3 lecturas (~15 s) sin dato: ya no vale */
            s_rc_bat_ok = FALSE; s_rc_bat_mV = 0U; s_rc_bat_fallas = 3U;
        }
    }
    (void)snprintf(msg, sizeof(msg),
        "RC BATERIA 0x80=%s%u.%uV 0x81=%s%u.%uV\r\n",
        ok_a ? "" : "SIN_RESPUESTA ", va/10U, va%10U,
        ok_b ? "" : "SIN_RESPUESTA ", (unsigned)dv/10U, (unsigned)dv%10U);
    Log(msg);
}
#endif

void MotorOutput_Init(void (*log_fn)(const char *))
{
    uint8_t k;
    s_log = log_fn;
    s_qpps_ok = TRUE;
    for (k = 0U; k < 4U; ++k) {
        if (k_mapa[k].qpps == 0U) { s_qpps_ok = FALSE; }
    }
#if (TLALOC_MOTORES_REALES == 1) || (TLALOC_RC_DIAGNOSTICO == 1)
    Lpuart_Uart_Ip_Init(0U, &Lpuart_Uart_Ip_xHwConfigPB_0);   /* LPUART0 -> RoboClaw */
    LeerBaterias();
#endif
#if (TLALOC_MOTORES_REALES == 1)
    if (!s_qpps_ok) {
        Log("MOTOR ERROR: MODO REAL sin QPPS configurado -> salida bloqueada en 0\r\n");
    } else {
        Log("MOTOR: MODO REAL. Esperando paro liberado, comando cero y luego movimiento\r\n");
    }
    (void)RoboClaw_SpeedAccelM1M2(ROBOCLAW_A_ADDRESS, ROBOCLAW_ACCEL_PARO, 0, 0);
    (void)RoboClaw_SpeedAccelM1M2(ROBOCLAW_B_ADDRESS, ROBOCLAW_ACCEL_PARO, 0, 0);
#else
    Log("MOTOR: MODO SIMULACION (no se envia nada a las RoboClaw)\r\n");
    if (!s_qpps_ok) {
        Log("MOTOR: QPPS aun no configurado (en simulacion no se limita por QPPS)\r\n");
    }
#endif
}

/* rad/s de rueda -> cuentas/s del encoder del motor, con signo fisico. */
static int32_t RadSACuentas(float w, int8_t signo)
{
    float c = w * (ROBOCLAW_CUENTAS_POR_VUELTA / DOS_PI) * (float)signo;
    return Redondear(c);
}

/* Calcula s_cuentas a partir de las ruedas; escala las 4 si alguna excede su limite. */
static void Calcular(const MecanumRuedas *r)
{
    float w[4];
    float escala = 1.0f;
    uint8_t k;
    w[0] = r->fl_rad_s; w[1] = r->fr_rad_s; w[2] = r->rl_rad_s; w[3] = r->rr_rad_s;
    if (s_qpps_ok) {
        for (k = 0U; k < 4U; ++k) {
            float limite = (float)k_mapa[k].qpps * ROBOCLAW_USO_MAX_QPPS
                           * DOS_PI / ROBOCLAW_CUENTAS_POR_VUELTA;   /* rad/s */
            float a = Abs(w[k]);
            if ((a > limite) && (limite / a < escala)) { escala = limite / a; }
        }
    }
    if (escala < 1.0f) { ++s_escalados; }
    s_escala_ultima = escala;
    for (k = 0U; k < 4U; ++k) {
        s_cuentas[k] = RadSACuentas(w[k] * escala, k_mapa[k].signo);
    }
}

static void Ceros(void)
{
    s_cuentas[0] = 0; s_cuentas[1] = 0; s_cuentas[2] = 0; s_cuentas[3] = 0;
}

#if (TLALOC_MOTORES_REALES == 1)
/* Un envio a una RoboClaw con un reintento inmediato (el ruido de motores corrompe
 * de vez en cuando una respuesta; el CRC lo detecta y el reintento la rescata). */
static boolean EnviarUna(uint8_t dir, uint32_t accel, int32_t m1, int32_t m2)
{
    if (RoboClaw_SpeedAccelM1M2(dir, accel, m1, m2)) { return TRUE; }
    ++s_envios_err;
    if (RoboClaw_SpeedAccelM1M2(dir, accel, m1, m2)) { ++s_reintentos_ok; return TRUE; }
    ++s_envios_err;
    return FALSE;
}
#endif

/* Envia (o simula) los 4 valores: un paquete SpeedAccelM1M2 por RoboClaw. */
static void Enviar(uint32_t now, uint32_t accel)
{
#if (TLALOC_MOTORES_REALES == 1)
    int32_t a[2], b[2];
    boolean ok_a, ok_b;
    Paquetes(s_cuentas, a, b);
    ok_a = EnviarUna(ROBOCLAW_A_ADDRESS, accel, a[0], a[1]);
    ok_b = EnviarUna(ROBOCLAW_B_ADDRESS, accel, b[0], b[1]);
    if (s_ultimo_ok[0] == 0U) { s_ultimo_ok[0] = now; s_ultimo_ok[1] = now; }
    if (ok_a) { s_ultimo_ok[0] = now; }
    if (ok_b) { s_ultimo_ok[1] = now; }
    if (ok_a && ok_b) { ++s_envios_ok; }
    s_com_ok = (((uint32_t)(now - s_ultimo_ok[0]) <= MOTOR_SIN_RESPUESTA_MAX_MS) &&
                ((uint32_t)(now - s_ultimo_ok[1]) <= MOTOR_SIN_RESPUESTA_MAX_MS)) ? TRUE : FALSE;
    if (!s_com_ok && !s_falla) {
        Marcar(&s_falla, TRUE);
        Log(((uint32_t)(now - s_ultimo_ok[0]) > MOTOR_SIN_RESPUESTA_MAX_MS)
            ? "MOTOR FALLA: RoboClaw 0x80 sin respuesta 300 ms. Salida 0; rearmar con comando cero\r\n"
            : "MOTOR FALLA: RoboClaw 0x81 sin respuesta 300 ms. Salida 0; rearmar con comando cero\r\n");
    }
#else
    (void)now; (void)accel;
    ++s_envios_ok;   /* en simulacion el "envio" siempre funciona */
#endif
}

void MotorOutput_Poll(uint32_t now, boolean cmd_fresh, const MecanumRuedas *ruedas, boolean estop)
{
    boolean es_cero;
    boolean mover;
    uint32_t accel = ROBOCLAW_ACCEL_NORMAL;
    char msg[160];

    if ((uint32_t)(now - s_ultimo_envio) < MOTOR_PERIODO_MS) { return; }
    s_ultimo_envio = now;

    es_cero = (ruedas == NULL) ||
              ((Abs(ruedas->fl_rad_s) < MOTOR_CERO_RAD_S) &&
               (Abs(ruedas->fr_rad_s) < MOTOR_CERO_RAD_S) &&
               (Abs(ruedas->rl_rad_s) < MOTOR_CERO_RAD_S) &&
               (Abs(ruedas->rr_rad_s) < MOTOR_CERO_RAD_S));

    /* Cualquier parada exige luego un comando cero. */
    if (estop || !cmd_fresh) {
        Marcar(&s_esperando_cero, TRUE);
    } else if (es_cero) {
        Marcar(&s_esperando_cero, FALSE);
#if (TLALOC_MOTORES_REALES == 1)
        if (s_falla && s_com_ok) {   /* comunicacion recuperada + cero */
            Marcar(&s_falla, FALSE);
            Log("MOTOR: falla borrada (comunicacion OK y comando cero)\r\n");
        }
#else
        Marcar(&s_falla, FALSE);
#endif
    }

    mover = cmd_fresh && !estop && !s_falla && !s_esperando_cero && !es_cero;
#if (TLALOC_MOTORES_REALES == 1)
    if (!s_qpps_ok) { mover = FALSE; }
#endif

    if (mover) {
        Calcular(ruedas);
        s_aviso_cero = FALSE;
    } else {
        if (cmd_fresh && !estop && !es_cero && s_esperando_cero && !s_aviso_cero) {
            Log("MOTOR: comando con movimiento ignorado; se requiere primero un comando CERO\r\n");
            s_aviso_cero = TRUE;
        }
        if (s_activo || estop) { accel = ROBOCLAW_ACCEL_PARO; }
        Ceros();
    }

    if (mover != s_activo) {
        Marcar(&s_activo, mover);
        Log(mover ? "MOTOR: salida ACTIVA\r\n" : "MOTOR: salida en CERO\r\n");
    }

    Enviar(now, accel);

    /* En simulacion: una linea por segundo mientras haya movimiento. */
#if (TLALOC_MOTORES_REALES == 0)
    if (mover && (uint32_t)(now - s_ultimo_log) >= 1000U) {
        s_ultimo_log = now;
        (void)snprintf(msg, sizeof(msg),
            "MOTOR SIM FL=%ld FR=%ld RL=%ld RR=%ld cuentas/s (con signo) accel=%lu escala=%d%%\r\n",
            (long)s_cuentas[0], (long)s_cuentas[1], (long)s_cuentas[2], (long)s_cuentas[3],
            (unsigned long)accel, (int)(s_escala_ultima * 100.0f + 0.5f));
        Log(msg);
    }
#else
    (void)msg;
#endif
}

boolean MotorOutput_ModoReal(void)      { return (TLALOC_MOTORES_REALES == 1) ? TRUE : FALSE; }
boolean MotorOutput_Falla(void)         { return s_falla; }
boolean MotorOutput_Activo(void)        { return s_activo; }
boolean MotorOutput_EsperandoCero(void) { return s_esperando_cero; }

boolean MotorOutput_HuboCambio(void)
{
    boolean c = s_cambio;
    s_cambio = FALSE;
    return c;
}

void MotorOutput_LogEstado(void)
{
    char msg[200];
    (void)snprintf(msg, sizeof(msg),
        "MOTOR modo=%s qpps=%s limite=%u%% activo=%u esperando_cero=%u falla=%u envios_ok=%u err=%u rescatados=%u escalados=%u\r\n",
        (TLALOC_MOTORES_REALES == 1) ? "REAL" : "SIM",
        s_qpps_ok ? "OK" : "FALTA", (unsigned)(ROBOCLAW_USO_MAX_QPPS * 100.0f + 0.5f),
        (unsigned)s_activo, (unsigned)s_esperando_cero, (unsigned)s_falla,
        s_envios_ok, s_envios_err,
#if (TLALOC_MOTORES_REALES == 1)
        s_reintentos_ok,
#else
        0U,
#endif
        s_escalados);
    Log(msg);
#if (TLALOC_RC_DIAGNOSTICO == 1) || (TLALOC_MOTORES_REALES == 1)
    LeerBaterias();
#endif
}
