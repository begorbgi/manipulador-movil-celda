/* Voltaje de la bateria por ADC (ver bateria.h). */
#include "bateria.h"
#include "Adc_Sar_Ip.h"
#include "Adc_Sar_Ip_PBcfg.h"
#include <stdio.h>

static void (*s_log)(const char *) = NULL;
static boolean  s_adc_ok = FALSE;        /* Init + calibracion correctos */
static boolean  s_convirtiendo = FALSE;
static uint32_t s_inicio_conv_ms = 0U;
static uint32_t s_ultimo_ms = 0U;
static uint32_t s_ultimo_valido_ms = 0U;
static boolean  s_hay_dato = FALSE;
static uint16   s_raw = 0U;
static uint32_t s_pin_mV = 0U, s_raw_mV = 0U, s_filtrado_mV = 0U;
static uint32_t s_lecturas = 0U, s_errores = 0U, s_fuera_rango = 0U;

static void Log(const char *m) { if (s_log != NULL) { s_log(m); } }

static uint32_t CuentasAmV(uint16 raw, uint32_t *pin_mV)
{
    /* pin [mV] = raw * VREF / 16383 ; bateria = pin * divisor * ganancia */
    uint64_t pin_uV = ((uint64_t)raw * (uint64_t)BATERIA_VREF_mV * 1000ULL) / (uint64_t)BATERIA_ADC_CUENTAS;
    uint64_t bat_uV = (pin_uV * (uint64_t)BATERIA_DIVISOR_X1000) / 1000ULL;
    bat_uV = (bat_uV * (uint64_t)BATERIA_GANANCIA_X10000) / 10000ULL;
    *pin_mV = (uint32_t)(pin_uV / 1000ULL);
    return (uint32_t)(bat_uV / 1000ULL);
}

void Bateria_Init(void (*log)(const char *))
{
    char m[120];
    Adc_Sar_Ip_StatusType st;

    s_log = log;
    s_adc_ok = FALSE;

    st = Adc_Sar_Ip_Init(BATERIA_ADC_INSTANCIA, &AdcHwUnit_0);
    if (st != ADC_SAR_IP_STATUS_SUCCESS) {
        snprintf(m, sizeof(m), "BATT: ERROR Adc_Sar_Ip_Init status=%d\r\n", (int)st);
        Log(m);
        return;
    }
    st = Adc_Sar_Ip_DoCalibration(BATERIA_ADC_INSTANCIA);
    if (st != ADC_SAR_IP_STATUS_SUCCESS) {
        /* Sin calibracion el ADC sigue midiendo, solo con un poco mas de error. */
        snprintf(m, sizeof(m), "BATT: aviso, calibracion del ADC fallo status=%d (se sigue midiendo)\r\n", (int)st);
        Log(m);
    }
    Adc_Sar_Ip_ClearStatusFlags(BATERIA_ADC_INSTANCIA,
                                ADC_SAR_IP_NOTIF_FLAG_NORMAL_ENDCHAIN | ADC_SAR_IP_NOTIF_FLAG_NORMAL_EOC);
    s_adc_ok = TRUE;
    Log("BATT: ADC1 listo (PTA13 / J4 pin 5, divisor 100k/10k)\r\n");
}

void Bateria_Poll(uint32_t now_ms)
{
    if (!s_adc_ok) { return; }

    if (s_convirtiendo) {
        uint32_t flags = Adc_Sar_Ip_GetStatusFlags(BATERIA_ADC_INSTANCIA);
        if ((flags & ADC_SAR_IP_NOTIF_FLAG_NORMAL_ENDCHAIN) != 0U) {
            uint32_t bat_mV, pin_mV;
            s_raw = Adc_Sar_Ip_GetConvData(BATERIA_ADC_INSTANCIA, BATERIA_ADC_CANAL);
            Adc_Sar_Ip_ClearStatusFlags(BATERIA_ADC_INSTANCIA,
                                        ADC_SAR_IP_NOTIF_FLAG_NORMAL_ENDCHAIN | ADC_SAR_IP_NOTIF_FLAG_NORMAL_EOC);
            s_convirtiendo = FALSE;
            s_lecturas++;

            bat_mV = CuentasAmV(s_raw, &pin_mV);
            s_pin_mV = pin_mV;
            s_raw_mV = bat_mV;
            if ((bat_mV >= BATERIA_MIN_VALIDO_mV) && (bat_mV <= BATERIA_MAX_VALIDO_mV)) {
                if (!s_hay_dato) {
                    s_filtrado_mV = bat_mV;          /* primer dato: sin filtro */
                    s_hay_dato = TRUE;
                } else {
                    /* filtro EMA 1/8 a 10 Hz (~0.8 s): quita picos de los motores */
                    s_filtrado_mV = (s_filtrado_mV * 7U + bat_mV + 4U) / 8U;
                }
                s_ultimo_valido_ms = now_ms;
            } else {
                s_fuera_rango++;
            }
        } else if ((uint32_t)(now_ms - s_inicio_conv_ms) > 50U) {
            /* La conversion tarda microsegundos; si no termina en 50 ms algo anda mal. */
            s_errores++;
            s_convirtiendo = FALSE;
        } else {
            return;   /* sigue convirtiendo */
        }
    }

    if ((uint32_t)(now_ms - s_ultimo_ms) >= BATERIA_PERIODO_MS) {
        s_ultimo_ms = now_ms;
        s_inicio_conv_ms = now_ms;
        s_convirtiendo = TRUE;
        Adc_Sar_Ip_StartConversion(BATERIA_ADC_INSTANCIA, ADC_SAR_IP_CONV_CHAIN_NORMAL);
    }

    if (s_hay_dato && ((uint32_t)(now_ms - s_ultimo_valido_ms) > BATERIA_SIN_DATO_MS)) {
        s_hay_dato = FALSE;      /* divisor desconectado o ADC sin responder */
        s_filtrado_mV = 0U;
    }
}

uint32_t Bateria_InstantaneoMV(void) { return s_raw_mV; }
uint32_t Bateria_Lecturas(void)      { return s_lecturas; }
boolean  Bateria_AdcIniciado(void)   { return s_adc_ok; }

boolean Bateria_Ok(void)
{
    return (s_adc_ok && s_hay_dato) ? TRUE : FALSE;
}

uint32_t Bateria_mV(void)
{
    return s_hay_dato ? s_filtrado_mV : 0U;
}

void Bateria_LogEstado(void)
{
    char m[180];
    snprintf(m, sizeof(m),
             "BATT: ok=%u filtrado=%lu mV instantaneo=%lu mV pin=%lu mV raw=%u | lecturas=%lu fuera_rango=%lu errores=%lu\r\n",
             (unsigned)Bateria_Ok(), (unsigned long)Bateria_mV(), (unsigned long)s_raw_mV,
             (unsigned long)s_pin_mV, (unsigned)s_raw, (unsigned long)s_lecturas,
             (unsigned long)s_fuera_rango, (unsigned long)s_errores);
    Log(m);
}
