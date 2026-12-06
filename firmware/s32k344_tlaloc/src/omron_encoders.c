#include "omron_encoders.h"

#include "Mcal.h"
#include "Trgmux_Ip.h"
#include "Trgmux_Ip_Cfg.h"
#include "Lcu_Ip.h"
#include "Lcu_Ip_Cfg.h"
#include "Emios_Mcl_Ip.h"
#include "Emios_Mcl_Ip_Sa_PBcfg.h"
#include "Emios_Icu_Ip.h"
#include "Emios_Icu_Ip_SA_PBcfg.h"
#include "Siul2_Port_Ip.h"
#include "Siul2_Dio_Ip.h"
#include "Siul2_Dio_Ip_Cfg.h"

#include <stddef.h>

#define OMRON_EMIOS_INSTANCE 0U
#define OMRON_LCU_OUTPUTS 16U
#define OMRON_COUNTER_MAX 60000U
#define OMRON_COUNTER_MOD (OMRON_COUNTER_MAX + 1U)
#define OMRON_LCU0_OUTEN_ADDR 0x4009828CU

/* Dos contadores por encoder: uno para cada sentido. */
typedef struct
{
    uint8_t cw;
    uint8_t ccw;
    uint32_t previoCW;
    uint32_t previoCCW;
    Omron_Lectura lectura;
} Omron_Estado;

static Omron_Estado encoders[OMRON_NUM_ENCODERS] =
{
    {.cw = 5U, .ccw = 6U},
    {.cw = 7U, .ccw = 4U},
    {.cw = 2U, .ccw = 3U},
    {.cw = 0U, .ccw = 1U}
};

static bool inicializado = false;
static uint32_t instanciasLCU = 0U;
static uint32_t entradasLCU = 0U;
static uint32_t salidasLCU = 0U;

static const Lcu_Ip_SyncOutputValueType lcuOutputs[OMRON_LCU_OUTPUTS] =
{
    {0U, LCU_IP_OUTPUT_ENABLE}, {1U, LCU_IP_OUTPUT_ENABLE},
    {2U, LCU_IP_OUTPUT_ENABLE}, {3U, LCU_IP_OUTPUT_ENABLE},
    {4U, LCU_IP_OUTPUT_ENABLE}, {5U, LCU_IP_OUTPUT_ENABLE},
    {6U, LCU_IP_OUTPUT_ENABLE}, {7U, LCU_IP_OUTPUT_ENABLE},
    {8U, LCU_IP_OUTPUT_ENABLE}, {9U, LCU_IP_OUTPUT_ENABLE},
    {10U, LCU_IP_OUTPUT_ENABLE}, {11U, LCU_IP_OUTPUT_ENABLE},
    {12U, LCU_IP_OUTPUT_ENABLE}, {13U, LCU_IP_OUTPUT_ENABLE},
    {14U, LCU_IP_OUTPUT_ENABLE}, {15U, LCU_IP_OUTPUT_ENABLE}
};

static uint32_t Contador_Delta(uint32_t actual, uint32_t anterior)
{
    if (actual >= anterior)
    {
        return actual - anterior;
    }
    return (OMRON_COUNTER_MOD - anterior) + actual;
}

static void Configurar_EntradaEmios(uint32_t imcr, Siul2_Port_Ip_PortInputMux alt)
{
    Siul2_Port_Ip_SetInputBuffer(NULL_PTR, 0U, FALSE, imcr, alt);
}

static void Leer_Senales(void)
{
    encoders[0].lectura.signalA = (uint32_t)Siul2_Dio_Ip_ReadPin(PTD_L_HALF, 2U);
    encoders[0].lectura.signalB = (uint32_t)Siul2_Dio_Ip_ReadPin(PTD_L_HALF, 3U);

    encoders[1].lectura.signalA = (uint32_t)Siul2_Dio_Ip_ReadPin(PTA_H_HALF, 4U);
    encoders[1].lectura.signalB = (uint32_t)Siul2_Dio_Ip_ReadPin(PTA_H_HALF, 5U);

    encoders[2].lectura.signalA = (uint32_t)Siul2_Dio_Ip_ReadPin(PTB_L_HALF, 2U);
    encoders[2].lectura.signalB = (uint32_t)Siul2_Dio_Ip_ReadPin(PTA_H_HALF, 3U);

    encoders[3].lectura.signalA = (uint32_t)Siul2_Dio_Ip_ReadPin(PTC_L_HALF, 11U);
    encoders[3].lectura.signalB = (uint32_t)Siul2_Dio_Ip_ReadPin(PTC_L_HALF, 10U);
}

bool Omron_Init(void)
{
    uint32_t i;

    inicializado = false;

    /* Los tres anteriores y el cuarto usan las rutas TRGMUX generadas. */
    (void)Trgmux_Ip_Init(&Trgmux_Ip_Sa_xTrgmuxInitPB);

    instanciasLCU = Lcu_Ip_Sa_xLcuInitPB.NumOfLogicInstance;
    entradasLCU = Lcu_Ip_Sa_xLcuInitPB.NumOfLogicInput;
    salidasLCU = Lcu_Ip_Sa_xLcuInitPB.NumOfLogicOutput;

    if ((instanciasLCU < 2U) || (entradasLCU < 16U) || (salidasLCU < 16U))
    {
        return false;
    }

    if (Lcu_Ip_Init(&Lcu_Ip_Sa_xLcuInitPB) != LCU_IP_STATUS_SUCCESS)
    {
        return false;
    }

    if (Lcu_Ip_SetSyncOutputEnable(lcuOutputs, OMRON_LCU_OUTPUTS) != LCU_IP_STATUS_SUCCESS)
    {
        return false;
    }

    /* eMIOS0 con CH23 como maestro; la configuracion viene de ConfigTools. */
    (void)Emios_Mcl_Ip_Init(OMRON_EMIOS_INSTANCE, &Emios_Mcl_Ip_Sa_0_Config);
    (void)Emios_Icu_Ip_Init(OMRON_EMIOS_INSTANCE, &eMios_Icu_Ip_0_Config_PB);

    /* IMCR565..567 y 564: encoders 1 y 2. */
    Configurar_EntradaEmios(53U, PORT_INPUT_MUX_ALT3);
    Configurar_EntradaEmios(54U, PORT_INPUT_MUX_ALT3);
    Configurar_EntradaEmios(55U, PORT_INPUT_MUX_ALT4);
    Configurar_EntradaEmios(52U, PORT_INPUT_MUX_ALT3);

    /* IMCR562/563: encoder 3. */
    Configurar_EntradaEmios(50U, PORT_INPUT_MUX_ALT5);
    Configurar_EntradaEmios(51U, PORT_INPUT_MUX_ALT6);

    /* IMCR560: PTD15 -> CH0; IMCR561: TRGMUX -> CH1. */
    Configurar_EntradaEmios(48U, PORT_INPUT_MUX_ALT2);
    Configurar_EntradaEmios(49U, PORT_INPUT_MUX_ALT5);

    for (i = 0U; i < OMRON_NUM_ENCODERS; ++i)
    {
        Omron_Estado *e = &encoders[i];
        e->lectura = (Omron_Lectura){0};
        e->lectura.canalCW = e->cw;
        e->lectura.canalCCW = e->ccw;

        Emios_Icu_Ip_SetInitialCounterValue(OMRON_EMIOS_INSTANCE, e->cw, 0U);
        Emios_Icu_Ip_SetInitialCounterValue(OMRON_EMIOS_INSTANCE, e->ccw, 0U);
        Emios_Icu_Ip_SetMaxCounterValue(OMRON_EMIOS_INSTANCE, e->cw, OMRON_COUNTER_MAX);
        Emios_Icu_Ip_SetMaxCounterValue(OMRON_EMIOS_INSTANCE, e->ccw, OMRON_COUNTER_MAX);
        Emios_Icu_Ip_EnableEdgeCount(OMRON_EMIOS_INSTANCE, e->cw);
        Emios_Icu_Ip_EnableEdgeCount(OMRON_EMIOS_INSTANCE, e->ccw);

        e->previoCW = (uint32_t)Emios_Icu_Ip_GetEdgeNumbers(OMRON_EMIOS_INSTANCE, e->cw);
        e->previoCCW = (uint32_t)Emios_Icu_Ip_GetEdgeNumbers(OMRON_EMIOS_INSTANCE, e->ccw);
    }

    Leer_Senales();
    inicializado = true;
    return true;
}

void Omron_Update(void)
{
    uint32_t i;
    if (!inicializado)
    {
        return;
    }

    Leer_Senales();
    for (i = 0U; i < OMRON_NUM_ENCODERS; ++i)
    {
        Omron_Estado *e = &encoders[i];
        const uint32_t cw = (uint32_t)Emios_Icu_Ip_GetEdgeNumbers(OMRON_EMIOS_INSTANCE, e->cw);
        const uint32_t ccw = (uint32_t)Emios_Icu_Ip_GetEdgeNumbers(OMRON_EMIOS_INSTANCE, e->ccw);
        const uint32_t dcw = Contador_Delta(cw, e->previoCW);
        const uint32_t dccw = Contador_Delta(ccw, e->previoCCW);

        e->previoCW = cw;
        e->previoCCW = ccw;
        e->lectura.rawCW = cw;
        e->lectura.rawCCW = ccw;
        e->lectura.totalCW += dcw;
        e->lectura.totalCCW += dccw;
        e->lectura.posicion += (int32_t)dcw - (int32_t)dccw;
    }
}

bool Omron_Get(uint8_t id, Omron_Lectura *lectura)
{
    if ((!inicializado) || (id >= OMRON_NUM_ENCODERS) || (lectura == NULL))
    {
        return false;
    }
    *lectura = encoders[id].lectura;
    return true;
}

int32_t Omron_GetPosition(uint8_t id)
{
    if ((!inicializado) || (id >= OMRON_NUM_ENCODERS))
    {
        return 0;
    }
    return encoders[id].lectura.posicion;
}

void Omron_Zero(uint8_t id)
{
    if (inicializado && (id < OMRON_NUM_ENCODERS))
    {
        /* Conservar los contadores fisicos y sus historiales para evitar saltos. */
        Omron_Update();
        encoders[id].lectura.posicion = 0;
    }
}

void Omron_GetDiagnostics(Omron_Diagnostico *diag)
{
    uint32_t i;
    if (diag == NULL)
    {
        return;
    }
    diag->instanciasLCU = instanciasLCU;
    diag->entradasLCU = entradasLCU;
    diag->salidasLCU = salidasLCU;
    for (i = 0U; i < 8U; ++i)
    {
        diag->imcr[i] = (*(volatile const uint32_t *)(uintptr_t)(0x40290B00U + 4U * i)) & 0x0FU;
    }
    diag->lcu0Outen = *(volatile const uint32_t *)(uintptr_t)OMRON_LCU0_OUTEN_ADDR;
}
