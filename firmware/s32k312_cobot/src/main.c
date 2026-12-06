/* ================================================================================================
 *  COBOT 4 GDL - FIRMWARE DE LA S32K312 (S32K312MINI-EVB)
 * ================================================================================================
 *  Que hace este programa:
 *    - Habla con los 4 motores SteadyWin GIM8108-48 por CAN (protocolo CANSimple tipo ODrive).
 *    - Los SOSTIENE en su posicion en cuanto los detecta (auto-bloqueo).
 *    - Recibe comandos de texto por la UART (USB) y los ejecuta: mover, paro, diagnostico...
 *    - Reporta posicion y estado de cada motor (telemetria @E) para la interfaz o la NUC.
 *    - Seguridad: paro enclavado (SW2 o comando), rearme (SW3 o comando), watchdog de
 *      comunicacion y LED de estado. El paro DETIENE y SOSTIENE; nunca suelta los ejes.
 *    - Proteccion de choques: revisa cada movimiento ANTES de hacerlo (brazo y gripper contra
 *      piso, pedestal, hombro y eslabon 2) y vigila a 50 Hz mientras se mueve.
 *    - Cinematica: XYZ <x y z mm> y Q <q1 q2 q3> con la pinza SIEMPRE paralela al piso
 *      (la NXP calcula q4). Solo al salir del reposo va inclinada (esta apoyada en sus topes).
 *    - Homing con 4 sensores Hall (J1 PTD2, J2 PTD3, J3 PTC11, J4 PTA3): HOMING, HALL, PROBAR,
 *      CALIBRACION, REFERENCIAS, IR TRABAJO. Los imanes marcan la pose de trabajo (sin calibrar).
 *
 *  Hardware:
 *    - UART6 (USB de la placa): 460800 baud, 8N1 (lo fija Config Tools).
 *    - FlexCAN0: reloj FXOSC 16 MHz, 500 kbit/s, muestreo 75%. IDs de motor 1..4 = q1..q4.
 *    - PIT0 canal 0: interrupcion cada 20 ms (50 Hz), reloj 30 MHz.
 *    - SW2 (PTB19) = paro, SW3 (PTB26) = rearme (activos en ALTO).
 *    - LED: PTA30 verde = listo, PTA31 azul = moviendose, PTA29 rojo = paro/watchdog/falla.
 *
 *  Como esta organizado (busca el numero para ir a la seccion):
 *     0. Configuracion, tipos, variables y prototipos
 *     1. Utilidades
 *     2. CAN: comunicacion con los motores
 *     3. Tiempo real y esperas
 *     4. Seguridad
 *     5. Retencion de motores
 *     6. Movimiento  (6.1 Inicio y angulos, 6.2 Choques, 6.3 Cinematica, 6.4 Homing con sensores Hall)
 *     7. Consulta y configuracion de motores
 *     8. Telemetria
 *     9. Consola: recepcion y comandos
 *    10. Programa principal
 *
 *  ATENCION: el software no sustituye un paro de emergencia que corte la potencia ni el
 *  soporte mecanico de cargas suspendidas.
 * ================================================================================================ */

/* ==============================================================================================
 * 0. CONFIGURACION, TIPOS, VARIABLES Y PROTOTIPOS
 * ============================================================================================== */

/* ---- 0.1 Librerias ---------------------------------------------------------------------- */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

#include "Mcal.h"
#include "Clock_Ip.h"
#include "Siul2_Port_Ip.h"
#include "Siul2_Dio_Ip.h"
#include "IntCtrl_Ip.h"
#include "Lpuart_Uart_Ip.h"
#include "Lpuart_Uart_Ip_Sa_PBcfg.h"
#include "FlexCAN_Ip.h"
#include "FlexCAN_Ip_Cfg.h"
#include "FlexCAN_Ip_Sa_PBcfg.h"
#include "Pit_Ip.h"
#include "Pit_Ip_SA_PBcfg.h"
#include "S32K312_EMIOS.h"             /* PWM del servo de la pinza (eMIOS1) */
#include "cobot_geometria.h"            /* tablas del modelo de choques (del CAD) */

/* ---- 0.2 Perifericos -------------------------------------------------------------------- */
#define CAN_INST          0U              /* FlexCAN0 */
#define UART_INST         6U              /* LPUART6 = USB de la placa */
#define PIT_CUENTA_20MS   600000U         /* reloj PIT0 = 30 MHz -> 20 ms */
#define LED_VERDE_PIN     14U             /* PTA30 (sin identificador en Config Tools) */

/* ---- 0.3 Buzones (mailboxes) del CAN ------------------------------------------------------ */
#define MB_TX             0U              /* envio de comandos */
#define MB_RX             1U              /* primer buzon de recepcion */
#define MB_RX_N           6U              /* buzones de recepcion: MB1..MB6, funcionan como cola */
#define MB_QUERY          8U              /* consultas RTR (voltaje) */

/* ---- 0.4 Motores y protocolo CANSimple ---------------------------------------------------- */
#define NODE_COUNT        64U
#define MAX_NODE          62U             /* 63 queda reservado (broadcast en CANSimple nuevo) */
#define HB_FLAG           1U              /* ya llego un heartbeat de este motor */
#define ENC_FLAG          2U              /* ya llego un encoder */
#define VOLT_FLAG         4U              /* ya llego un voltaje */
#define HB_TIMEOUT_MS     1200U           /* heartbeat mas viejo que esto = motor no responde */
#define SEEN_TIMEOUT_MS   5000U           /* sin ningun mensaje en este tiempo = ausente */
#define CAN_ID(node,cmd)  (((uint32)(node) << 5U) | (uint32)(cmd))

/* ---- 0.5 Contador de ciclos del nucleo (DWT) para medir el tiempo ------------------------ */
#define CYCLES_MS         120000UL        /* nucleo a 120 MHz -> 120000 ciclos por ms */
#define DEMCR      (*(volatile uint32 *)0xE000EDFCUL)
#define DWT_CTRL   (*(volatile uint32 *)0xE0001000UL)
#define DWT_CYCCNT (*(volatile uint32 *)0xE0001004UL)

/* ---- 0.6 Estado de cada motor (lo llena la interrupcion del CAN) ------------------------- */
typedef struct {
    uint32 sequence, flags, lastSeen, hbTime, encTime, voltTime;
    uint32 hbCount, encCount, voltCount, error, posBits, velBits, voltBits;
    uint8 state, motorFlags;
} NodeRecord;

static volatile NodeRecord nodes[NODE_COUNT];
static float ratios[NODE_COUNT];                 /* reductor de cada motor (48:1) */
/* Compensacion de gravedad (1-dic): ultimo modo y consigna de posicion enviados a cada motor */
static uint8 modoCtrl[NODE_COUNT], modoEntrada[NODE_COUNT];
static float posCmd[NODE_COUNT];
static boolean posCmdOk[NODE_COUNT];
#define GRAV_AL_ENCENDER  0        /* 1 = compensacion de gravedad encendida al arrancar (seccion 6.6) */
static boolean gravOn=(boolean)GRAV_AL_ENCENDER;
static float gravFactor=0.75f;     /* 1.0 = el par completo del modelo. 2-dic: 0.75 por defecto:  */
                                   /* con 1.0 J2 empeoraba subiendo y mejoraba bajando (sobra par);*/
                                   /* con 0.5 al reves. El equilibrio medido esta cerca de 0.75.   */
static float gravCarga=0.0f;       /* masa de la pieza en la pinza [kg]                           */
static boolean enTrayectoria[NODE_COUNT];   /* la NXP le esta mandando la trayectoria (con gravedad) */
static void ParGravedad(const float q[4], float carga, float tau[4]);
static boolean EnviarPosVelPar(uint8 id, float pos, float velVueltas, float parMotor);
static int selected = -1;                        /* motor elegido con USAR */
static boolean pendingSave[NODE_COUNT];          /* ID cambiado sin guardar */
static boolean held[NODE_COUNT];                 /* motor sostenido y verificado */
static uint32 holdRetry[NODE_COUNT];             /* ultimo intento de auto-bloqueo (ms) */

/* ---- 0.7 Estado general ------------------------------------------------------------------- */
static volatile uint32 appMs;                    /* milisegundos desde el arranque */
static uint32 lastCycles, cycleRemainder;
static boolean busy, abortRequested;             /* operacion en curso / se pidio cancelar */
static boolean autoHold=TRUE;                    /* SOLTAR lo apaga, SOSTENER lo enciende */
static float moveSpeed=20.0f, moveAccel=40.0f;   /* perfil de salida: grados/s, grados/s2 */
/* 2-dic: velocidad minima de cada eje en un movimiento de varios ejes. Antes todos se escalaban
 * para llegar juntos y un eje con poco recorrido iba a 2-3 grados/s, donde J2 se pega y se suelta
 * (medido: liso desde ~6 grados/s, en los dos sentidos). Ahora ningun eje baja de velMin (si el
 * perfil lo permite) y llega antes; J4 se calcula en cada punto para mantener la pinza paralela.
 * velMin = 0 -> todos llegan juntos, como antes. Comando: VELMIN <grados/s>. */
#define VEL_MIN_DEFECTO   6.0f
static float velMin=VEL_MIN_DEFECTO;

/* ---- 0.8 CAN ------------------------------------------------------------------------------ */
static Flexcan_Ip_ConfigType canConfig;
static Flexcan_Ip_MsgBuffType rxBuf[MB_RX_N], queryRx;
static volatile uint32 rxPorBuzon[MB_RX_N];      /* diagnostico: tramas recibidas en cada buzon */
static volatile uint32 rxTotal, rearmFailures;
static uint32 lastTxEsr;

/* ---- 0.9 Seguridad y tiempo real ---------------------------------------------------------- */
static volatile uint32 tick50Cuenta=0U;          /* la incrementa el PIT cada 20 ms */
static uint32 tick50Atendido=0U;
static boolean paroActivo=FALSE;                 /* paro enclavado por SW2 o comando PARO */
static uint32 wdMs=0U;                           /* WD <ms>; 0 = apagado */
static uint32 ultimoRx=0U;                       /* ultimo byte recibido por la UART */
static boolean wdDisparado=FALSE;
static uint8 btnParoCuenta=0U, btnRearmeCuenta=0U;
static boolean btnParoPrev=FALSE, btnRearmePrev=FALSE;

/* ---- 0.10 Consola y telemetria ------------------------------------------------------------ */
static Lpuart_Uart_Ip_UserConfigType uartConfig;
static uint8 uartByte;
static volatile uint8 uartQueue[512];            /* cola de bytes recibidos */
static volatile uint32 uartHead, uartTail;
static volatile boolean uartOverflow, uartRxError, emergencyPending;
static char output[256], input[96];
static uint32 inputLength;
static boolean inputOverflow;
static boolean echoOn=TRUE;                      /* ECO 0 para la interfaz grafica */
static uint32 teleHz=0U;                         /* TELE <hz>; 0 = apagada */
static char tele[420];

/* ---- 0.12 Brazo: angulos desde el reposo e inicio (homing) -------------------------------
 *  q = angulo de cada eje en GRADOS medido desde el REPOSO (brazo apoyado en sus topes).
 *  Es el mismo q de la cinematica (MATLAB / NUC). La NXP lo calcula asi:
 *      q = (posicion_motor - ceroVueltas) * 360 / reductor
 *  ceroVueltas (vueltas del motor que corresponden a q = 0) lo calcula INICIO. */
#define N_EJES 4U
static const uint8 EJE_ID[N_EJES] = {1U, 2U, 3U, 4U};                    /* motor de q1..q4 */
static const float Q_MIN[N_EJES]  = { -90.0f, -180.0f, -315.0f, -300.0f}; /* limites [grados] */
static const float Q_MAX[N_EJES]  = {  90.0f,    0.0f,    0.0f,   60.0f}; /* q4 -300..60: pinza paralela siempre (revisar cables) */

/* Como encuentra cada eje su punto de referencia */
typedef enum {
    HOMING_TOPES = 0,   /* el eje YA esta en su referencia al encender (brazo en sus topes) */
    HOMING_HALL  = 1    /* el eje se mueve despacio hasta que se activa su sensor de efecto Hall */
} MetodoHoming;

typedef struct {
    MetodoHoming metodo;
    float qReferencia;               /* q [grados] que tiene el eje en su punto de referencia
                                        (topes: 0; Hall: angulo donde queda el sensor) */
    /* ---- Solo para HOMING_HALL (con TOPES se ignoran) ---- */
    Siul2_Dio_Ip_GpioType *puerto;   /* puerto del sensor, p.ej. PTB_H_HALF */
    uint8 pin;                       /* numero de pin dentro del puerto */
    uint8 nivelActivo;               /* 0 si el sensor jala a GND al detectar el iman, 1 si da ALTO */
    float velBusqueda;               /* grados/s del eslabon; el SIGNO es la direccion de busqueda */
    float recorridoMax;              /* grados maximos buscando; si no lo encuentra, se aborta */
} HomingEje;

/* *** CONFIGURACION DE HOMING ***
 * Hoy los 4 ejes usan TOPES. Para pasar un eje a Hall: cambiar su fila, por ejemplo
 *   {HOMING_HALL, -45.0f, PTB_H_HALF, 5U, 0U, -3.0f, 60.0f},
 * (sensor en q = -45 grados, pin PTB5 activo en bajo, buscar a -3 g/s, maximo 60 grados). */
static const HomingEje HOMING[N_EJES] = {
    /* metodo        qRef   puerto pin nivel  vel   recorrido */
    {HOMING_TOPES,   0.0f,  NULL,  0U,  0U,  0.0f,  0.0f},   /* q1 base   */
    {HOMING_TOPES,   0.0f,  NULL,  0U,  0U,  0.0f,  0.0f},   /* q2 hombro */
    {HOMING_TOPES,   0.0f,  NULL,  0U,  0U,  0.0f,  0.0f},   /* q3 codo   */
    {HOMING_TOPES,   0.0f,  NULL,  0U,  0U,  0.0f,  0.0f},   /* q4 muneca */
};
/* (INICIO usa los topes. El homing con los sensores Hall esta en la seccion 6.4: HOMING.) */
/* Orden en que se hace el homing (importa con Hall: primero los ejes que liberan espacio). */
static const uint8 ORDEN_HOMING[N_EJES] = {1U, 2U, 3U, 0U};   /* q2, q3, q4, q1 */

/* Posturas fijas (grados desde el reposo) */
static const float Q_REPOSO[N_EJES]  = {0.0f,   0.0f,    0.0f,   0.0f};
static const float Q_TRABAJO[N_EJES] = {0.0f, -29.8f,   -2.1f,   0.0f};    /* phi = 0, codo abajo */
static const float Q_LISTA[N_EJES]   = {0.0f, -82.5f, -312.1f, -257.33f};  /* phi = 0, codo arriba */
static float ceroVueltas[N_EJES];                /* vueltas de cada motor que equivalen a q = 0 */
static boolean ceroHecho=FALSE;                  /* FALSE: no se aceptan angulos del brazo */
static boolean protegido=TRUE;                   /* proteccion de choques (LIBRE CONFIRMAR la apaga) */
static boolean paralelo=TRUE;                    /* pinza paralela al piso (PARALELO OFF la apaga) */
static boolean transferencia=FALSE;              /* reservado: movimiento autorizado a inclinar */
/* Homing con sensores Hall (seccion 6.4) */
static uint8 hallCand[N_EJES], hallCuenta[N_EJES];
static boolean hallActivo[N_EJES];               /* estado estable (con antirrebote): TRUE = iman */
static boolean hallListo=FALSE, hallMonitor=FALSE;
static uint32 hallUltimo=0U;
static boolean referenciado[N_EJES];             /* articulacion con referencia de su sensor */
static float posSensor[N_EJES];                  /* vueltas del motor en el flanco del sensor */
static boolean ceroProvisional=FALSE;            /* (ya no se usa: el homing no supone ninguna pose) */
static boolean homingActivo=FALSE;               /* durante el homing no se revisan choques (pose desconocida) */
static boolean homingCompleto=FALSE;

static float qDestino[4];                        /* destino del movimiento en curso (supervisor) */
static boolean destinoActivo=FALSE;

/* ---- 0.11 Prototipos (por seccion) -------------------------------------------------------- */
/* 1. Utilidades */
static uint32 Millis(void);
static void Print(const char *s);
static uint32 U32(const uint8 *p);
static void PutU32(uint8 *p, uint32 v);
static float FloatOf(uint32 bits);
static void PutFloat(uint8 *p, float value);
static float Abs(float x);
static boolean ParseId(const char *s,uint8 *id);
static boolean ParseFloat(const char *s,float min,float max,float *out);
/* 2. CAN */
static void Snapshot(uint8 id, NodeRecord *out);
static boolean FreshHb(const NodeRecord *n);
static boolean Present(const NodeRecord *n);
static void Decode(const Flexcan_Ip_MsgBuffType *m);
void CAN_RxCallback(uint8 instance, Flexcan_Ip_EventType event, uint32 mb, const Flexcan_Ip_StateType *state);
static boolean InitCan(void);
static boolean Send(uint8 node, uint8 cmd, const uint8 *data, uint8 len, boolean remote, uint8 mb);
static boolean Words(uint8 id,uint8 cmd,uint32 a,uint32 b);
static boolean Floats(uint8 id,uint8 cmd,float a,float b);
static void DeactivateQuery(void);
static int QueryVoltage(uint8 id,uint32 timeout);
/* 3. Tiempo real */
void Tick50Hz_Callback(uint8 channel);
static void Service(void);
static void Delay(uint32 ms);
static boolean WaitState(uint8 id,uint8 wanted,uint32 before,uint32 ms);
/* 4. Seguridad */
static boolean Presionado(Siul2_Dio_Ip_GpioType *puerto, uint8 pin, uint8 *cuenta);
static void Led(uint8 pin, boolean encendido);
static void Rearmar(void);
static void StopSelected(boolean all);
static void StopMotion(boolean all);
static void Tarea50Hz(void);
static void GravedadTarea(void);
static void Congelar(uint8 id, float pos);
static float ParGravMedido(uint8 id);
/* 5. Retencion */
static boolean Ready(uint8 id);
static boolean GetSafePosition(uint8 id, float *position);
static boolean HoldOne(uint8 id);
static void HoldAll(void);
static void AutoHold(void);
static void MonitorHeld(void);
static void ReleaseAll(void);
/* 6. Movimiento */
static boolean MoveSet(const uint8 *idsIn, const float *degIn, uint32 count);
static void MoveAll(float degrees);
static void MoveVelocity(float degreesPerSecond,uint32 duration);
/* 6.1 Inicio / homing */
static boolean EjesListos(void);
static boolean ReferenciaTopes(uint32 k, float *posRef);
static boolean SensorHall(uint32 k);
static boolean ReferenciaHall(uint32 k, float *posRef);
static boolean Inicio(void);
static boolean LeerQ(uint32 k, float *qGrados);
static void MostrarQ(void);
/* 6.2 Proteccion de choques */
static const char *Choque(const float q[N_EJES]);
static const char *RevisarCamino(const float q0[N_EJES], const float q1[N_EJES], float qChoque[N_EJES]);
static boolean PermitirMovimiento(const uint8 *ids, const float *deg, uint32 count);
static void SupervisarChoques(void);
static void MostrarChoques(void);
/* 6.3 Cinematica y pinza paralela */
static float Phi(const float q[N_EJES]);
static boolean MunecaParalela(float q2, float q3, float q4ref, float *q4);
static void Directa(const float q[N_EJES], float tcp[3]);
static boolean Inversa(const float p[3], const float qAct[N_EJES], float qSol[N_EJES]);
static boolean MoverA(const float qObj[N_EJES]);
static boolean EsPostura(const float q[N_EJES], const float ref[N_EJES], float tol);
static void IrTrabajo(void);
static void Preparar(void);
static void IrReposo(void);
static void IrAngulos(float q1, float q2, float q3);
static void IrXYZ(float x, float y, float z);
static void Donde(void);
static boolean AjustarMuneca(uint8 *ids, float *deg, uint32 *count);
static boolean Cmd_Brazo(char **args, uint32 argc);
/* 6.4 Homing con sensores Hall */
static void MuestrearHall(void);
static void MostrarHall(void);
static void MostrarCalibracion(void);
static void MostrarReferencias(void);
static void HomingUno(uint32 k, boolean confirmaReposo);
static void HomingTodos(boolean confirmaReposo);
static void AvisarCero(void);
static void Probar(uint32 k, float grados);
static void IrTrabajoHoming(void);
static boolean Cmd_Homing(char **args, uint32 argc);
/* 7. Consulta y configuracion */
static void ShowNode(uint8 id);
static void List(void);
static void Scan(void);
static void ChangeId(uint8 next);
static void Save(void);
/* 8. Telemetria */
static void Telemetry(void);
/* 9. Consola */
static void UartCallback(const uint8 instance,const Lpuart_Uart_Ip_EventType event,const void *user);
static boolean VerificarTrama(char *linea);
static void PollConsole(void);
static void Prompt(void);
static void Help(void);
static void Dispatch(char *command);
static uint32 SepararArgumentos(char *linea, char **args, uint32 max);
static boolean Cmd_SiempreAceptados(char **args, uint32 argc);
static boolean Cmd_Seguridad(char **args, uint32 argc);
static boolean Cmd_Generales(char **args, uint32 argc);
static boolean Cmd_Diagnostico(char **args, uint32 argc);
static boolean Cmd_MovimientoGrupo(char **args, uint32 argc);
static boolean Cmd_MotorSeleccionado(char **args, uint32 argc);

/* ==============================================================================================
 * 1. UTILIDADES
 *    Tiempo, impresion por UART, conversion de bytes y lectura de numeros.
 * ============================================================================================== */

/* Milisegundos desde el arranque, contados con el DWT (120 MHz). */
static uint32 Millis(void)
{
    uint32 current = DWT_CYCCNT;
    uint32 delta = current - lastCycles;
    uint32 whole = delta / CYCLES_MS;
    lastCycles = current;
    cycleRemainder += delta % CYCLES_MS;
    if (cycleRemainder >= CYCLES_MS) { cycleRemainder -= CYCLES_MS; whole++; }
    appMs += whole;
    return appMs;
}

/* Envia texto por la UART (bloqueante). */
static void Print(const char *s)
{
    (void)Lpuart_Uart_Ip_SyncSend(UART_INST, (const uint8 *)s, (uint32)strlen(s), 1000000U);
}

/* Lee un uint32 little-endian de 4 bytes. */
static uint32 U32(const uint8 *p)
{
    return (uint32)p[0] | ((uint32)p[1] << 8U) | ((uint32)p[2] << 16U) | ((uint32)p[3] << 24U);
}

/* Escribe un uint32 little-endian en 4 bytes. */
static void PutU32(uint8 *p, uint32 v)
{
    p[0]=(uint8)v; p[1]=(uint8)(v>>8U); p[2]=(uint8)(v>>16U); p[3]=(uint8)(v>>24U);
}

/* Reinterpreta 32 bits como float (formato CANSimple). */
static float FloatOf(uint32 bits)
{
    float value; (void)memcpy(&value, &bits, sizeof(value)); return value;
}

/* Escribe un float en 4 bytes (formato CANSimple). */
static void PutFloat(uint8 *p, float value)
{
    uint32 bits; (void)memcpy(&bits, &value, sizeof(bits)); PutU32(p,bits);
}

/* Valor absoluto de un float. */
static float Abs(float x) { return x < 0.0f ? -x : x; }

/* Convierte texto a ID de motor (0..62). */
static boolean ParseId(const char *s,uint8 *id)
{
    char *end; unsigned long v;
    if(!s || !isdigit((unsigned char)s[0])) return FALSE;
    v=strtoul(s,&end,10); if(*end!='\0' || v>MAX_NODE) return FALSE;
    *id=(uint8)v;return TRUE;
}

/* Convierte texto a float y revisa que este en [min, max]. */
static boolean ParseFloat(const char *s,float min,float max,float *out)
{
    char *end;
    if(!s || *s=='\0')return FALSE;
    *out=strtof(s,&end);
    return end!=s && *end=='\0' && *out>=min && *out<=max;
}

/* ==============================================================================================
 * 2. CAN: COMUNICACION CON LOS MOTORES
 *    Recepcion por interrupcion, tabla de estado por motor, envio de tramas y consultas.
 *    Protocolo CANSimple: ID de trama = (nodo << 5) | comando.
 * ============================================================================================== */

/* Copia consistente del registro de un motor (el ISR del CAN lo puede estar
 * escribiendo; se repite si cambio a mitad de la copia). */
static void Snapshot(uint8 id, NodeRecord *out)
{
    uint32 a;
    do {
        a=nodes[id].sequence;
        if ((a & 1U) != 0U) continue;
        *out=nodes[id];
        if (a == nodes[id].sequence) return;
    } while (TRUE);
}

/* TRUE si el heartbeat del motor es reciente. */
static boolean FreshHb(const NodeRecord *n)
{
    return (n->flags & HB_FLAG) != 0U && (uint32)(Millis()-n->hbTime) <= HB_TIMEOUT_MS;
}

/* TRUE si el motor mando cualquier mensaje reciente. */
static boolean Present(const NodeRecord *n)
{
    return n->flags != 0U && (uint32)(Millis()-n->lastSeen) <= SEEN_TIMEOUT_MS;
}

/* 1-dic: contadores para TRAZA (que hace la NXP cada segundo). */
static volatile uint32 trzRx=0U;
static uint32 trzTx=0U, trzTxFallo=0U, trzTxMaxUs=0U, trzService=0U, trz50=0U, trz50MaxUs=0U,
              trzTele=0U, trzTeleMaxUs=0U, trzPuntos=0U, trzGrav=0U, trzServMaxUs=0U, trzUlt=0U;
static boolean trazaOn=FALSE;

/* Interpreta una trama recibida: heartbeat (0x01), encoder (0x09) o voltaje (0x17). */
static void Decode(const Flexcan_Ip_MsgBuffType *m)
{
    trzRx++;
    uint8 id, cmd;
    volatile NodeRecord *n;
    uint32 flags=0U;
    /* Ignore extended and remote frames; only three CANSimple telemetry types. */
    if (m->msgId > 0x7FFU || (m->cs & ((1UL<<21U)|(1UL<<20U))) != 0U) return;
    id=(uint8)(m->msgId>>5U); cmd=(uint8)(m->msgId & 31U);
    if (cmd == 1U && m->dataLen >= 5U && m->data[4] >= 1U && m->data[4] <= 13U) flags=HB_FLAG;
    else if (cmd == 9U && m->dataLen == 8U &&
             (U32(m->data)&0x7F800000UL)!=0x7F800000UL &&
             (U32(m->data+4)&0x7F800000UL)!=0x7F800000UL) flags=ENC_FLAG;
    else if (cmd == 0x17U && m->dataLen >= 4U &&
             (U32(m->data)&0x7F800000UL)!=0x7F800000UL) flags=VOLT_FLAG;
    if (flags == 0U) return;
    n=&nodes[id]; n->sequence++;
    n->flags |= flags; n->lastSeen=appMs;
    if (flags == HB_FLAG) {
        n->error=U32(m->data); n->state=m->data[4];
        n->motorFlags=m->dataLen>=6U?m->data[5]:0U;
        n->hbTime=appMs; n->hbCount++;
    } else if (flags == ENC_FLAG) {
        n->posBits=U32(m->data); n->velBits=U32(m->data+4);
        n->encTime=appMs; n->encCount++;
    } else {
        n->voltBits=U32(m->data); n->voltTime=appMs; n->voltCount++;
    }
    n->sequence++;
}

/* Interrupcion del CAN: decodifica la trama y vuelve a armar ese buzon. */
void CAN_RxCallback(uint8 instance, Flexcan_Ip_EventType event, uint32 mb,
                    const Flexcan_Ip_StateType *state)
{
    (void)state;
    uint32 k;
    if (event != FLEXCAN_EVENT_RX_COMPLETE || mb < MB_RX || mb >= MB_RX+MB_RX_N) return;
    k = mb - MB_RX;
    rxTotal++; rxPorBuzon[k]++; Decode(&rxBuf[k]);
    /* Rearmar ESTE buzon. Mientras tanto, las tramas que lleguen caen en los otros
     * buzones libres (con 4 motores llegan ~440 tramas/s, a veces seguidas). */
    if (FlexCAN_Ip_Receive(instance,(uint8)mb,&rxBuf[k],FALSE)!=FLEXCAN_STATUS_SUCCESS) rearmFailures++;
}

/* Inicia FlexCAN0 a 500 kbit/s con 6 buzones de recepcion en cola. */
static boolean InitCan(void)
{
    Flexcan_Ip_DataInfoType info={0};
    canConfig=FlexCAN_Config0;
    canConfig.flexcanMode=FLEXCAN_NORMAL_MODE;
    canConfig.bitrate.preDivider=1U; canConfig.bitrate.propSeg=5U;
    canConfig.bitrate.phaseSeg1=4U; canConfig.bitrate.phaseSeg2=3U; canConfig.bitrate.rJumpwidth=1U;
    info.msg_id_type=FLEXCAN_MSG_ID_STD; info.data_length=8U;
    info.fd_enable=FALSE; info.enable_brs=FALSE; info.is_polling=FALSE;
    if (FlexCAN_Ip_Init(CAN_INST,&FlexCAN_State0,&canConfig)!=FLEXCAN_STATUS_SUCCESS) return FALSE;
    if (FlexCAN_Ip_SetRxMbGlobalMask(CAN_INST,0U)!=FLEXCAN_STATUS_SUCCESS) return FALSE;
    /* Mascaras INDIVIDUALES (IRMQ=1): con varios buzones que aceptan todo, cada trama
     * cae en el primer buzon LIBRE, como una cola. Mascara 0 = aceptar cualquier ID,
     * igual que antes con la mascara global. Se hace en modo freeze (antes de arrancar). */
    if (FlexCAN_Ip_SetRxMaskType(CAN_INST,FLEXCAN_RX_MASK_INDIVIDUAL)!=FLEXCAN_STATUS_SUCCESS) return FALSE;
    { uint8 b;
      for (b=0U;b<16U;b++)
          if (FlexCAN_Ip_SetRxIndividualMask(CAN_INST,b,0U)!=FLEXCAN_STATUS_SUCCESS) return FALSE; }
    { uint8 b;
      for (b=0U;b<MB_RX_N;b++)
          if (FlexCAN_Ip_ConfigRxMb(CAN_INST,(uint8)(MB_RX+b),&info,0U)!=FLEXCAN_STATUS_SUCCESS) return FALSE; }
    if (FlexCAN_Ip_SetStartMode(CAN_INST)!=FLEXCAN_STATUS_SUCCESS) return FALSE;
    { uint8 b;
      for (b=0U;b<MB_RX_N;b++)
          if (FlexCAN_Ip_Receive(CAN_INST,(uint8)(MB_RX+b),&rxBuf[b],FALSE)!=FLEXCAN_STATUS_SUCCESS) return FALSE; }
    return TRUE;
}

/* Envia una trama CANSimple y espera a que salga (con timeout). */
static boolean SendBase(uint8 node, uint8 cmd, const uint8 *data, uint8 len, boolean remote, uint8 mb);
static boolean Send(uint8 node, uint8 cmd, const uint8 *data, uint8 len, boolean remote, uint8 mb)
{
    uint32 c0=DWT_CYCCNT, us; boolean ok=SendBase(node,cmd,data,len,remote,mb);
    us=(DWT_CYCCNT-c0)/(CYCLES_MS/1000U); if(us>trzTxMaxUs) trzTxMaxUs=us;
    if(ok) trzTx++; else trzTxFallo++;
    return ok;
}
/* 1-dic (rev): tiempo maximo que se espera a que salga UNA trama. El controlador CAN reintenta
 * solo cuando hay un error de bit/forma; cada reintento tarda ~0.25 ms. Antes se abortaba en
 * cuanto el TEC subia 8 (= UN solo error), o sea se tiraba la trama justo cuando el hardware
 * la iba a reenviar bien: ese era el "[TX FAIL] nodo=2 ... TEC=8" del log.
 * Durante la trayectoria (cada 10 ms) se usa un tiempo corto para no romper el ritmo. */
#define TX_TIMEOUT_MS         20U     /* comandos normales                                   */
#define TX_TIMEOUT_STREAM_MS   4U     /* puntos de trayectoria: ~15 reintentos y se rinde    */
#define ESR1_FLTCONF_MASK   0x30UL    /* ESR1[5:4]: 00 activo, 01 pasivo, 1x BUS-OFF         */
static uint32 txTimeoutMs=TX_TIMEOUT_MS;
static uint32 txFallosNodo[NODE_COUNT];       /* diagnostico: tramas perdidas por motor (BUS) */
static uint32 txUltAviso=0U, txAvisosOmitidos=0U;
static boolean SendBase(uint8 node, uint8 cmd, const uint8 *data, uint8 len, boolean remote, uint8 mb)
{
    Flexcan_Ip_DataInfoType info={0};
    Flexcan_Ip_StatusType st;
    uint32 start=Millis();
    if (node > MAX_NODE || len > 8U) return FALSE;
    info.msg_id_type=FLEXCAN_MSG_ID_STD; info.data_length=len;
    info.fd_enable=FALSE; info.enable_brs=FALSE; info.is_polling=TRUE; info.is_remote=remote;
    lastTxEsr=0U;
    (void)FlexCAN_Ip_GetErrorStatus(CAN_INST); /* clear old latched causes */
    FlexCAN_Ip_MainFunctionWrite(CAN_INST,mb);
    if (FlexCAN_Ip_GetTransferStatus(CAN_INST,mb)==FLEXCAN_STATUS_BUSY) return FALSE;
    st=FlexCAN_Ip_Send(CAN_INST,mb,&info,CAN_ID(node,cmd),data);
    if (st!=FLEXCAN_STATUS_SUCCESS) return FALSE;
    do {
        FlexCAN_Ip_MainFunctionWrite(CAN_INST,mb);
        st=FlexCAN_Ip_GetTransferStatus(CAN_INST,mb);
        /* La trama salio: el CAN reintenta solo hasta entregarla, asi que si se completo
         * llego bien aunque el TEC haya subido en el camino. */
        if (st==FLEXCAN_STATUS_SUCCESS) return TRUE;
        lastTxEsr|=FlexCAN_Ip_GetErrorStatus(CAN_INST);
        /* Se deja que el hardware reintente. Solo se rinde por tiempo o si el controlador
         * entro en BUS-OFF (ahi ya no transmite nada hasta recuperarse). */
        if (st!=FLEXCAN_STATUS_BUSY) break;
        if ((lastTxEsr & ESR1_FLTCONF_MASK) >= 0x20UL) break;
    } while ((uint32)(Millis()-start)<txTimeoutMs);
    (void)FlexCAN_Ip_AbortTransfer(CAN_INST,mb);
    if (node<NODE_COUNT) txFallosNodo[node]++;
    /* El aviso se imprime como maximo cada 200 ms: Print bloquea ~2 ms y durante una trayectoria
     * un aviso por trama rompia el ritmo de 10 ms. */
    if ((uint32)(Millis()-txUltAviso)>=200U) {
        txUltAviso=Millis();
        snprintf(output,sizeof(output),"[TX FAIL] nodo=%u cmd=%02X ESR=%08lX TEC=%u (+%lu avisos omitidos); usar recuperar si persiste.\r\n",
            (unsigned)node,(unsigned)cmd,(unsigned long)lastTxEsr,
            (unsigned)FlexCAN_Ip_GetControllerTxErrorCounter(CAN_INST),(unsigned long)txAvisosOmitidos); Print(output);
        txAvisosOmitidos=0U;
    } else txAvisosOmitidos++;
    return FALSE;
}

/* Envia dos uint32 a un motor. */
static boolean Words(uint8 id,uint8 cmd,uint32 a,uint32 b)
{
    uint8 data[8]; boolean ok; PutU32(data,a); PutU32(data+4,b); ok=Send(id,cmd,data,8U,FALSE,MB_TX);
    if(ok && cmd==0x0BU && id<NODE_COUNT) { modoCtrl[id]=(uint8)a; modoEntrada[id]=(uint8)b; }   /* gravedad */
    return ok;
}

/* Envia dos float a un motor. */
static boolean Floats(uint8 id,uint8 cmd,float a,float b)
{
    uint8 data[8]; boolean ok; PutFloat(data,a); PutFloat(data+4,b); ok=Send(id,cmd,data,8U,FALSE,MB_TX);
    if(ok && cmd==0x0CU && id<NODE_COUNT) { posCmd[id]=a; posCmdOk[id]=TRUE; }   /* gravedad */
    return ok;
}

/* RTR mailboxes become RX. Always deactivate MB8 so it cannot retain traffic. */

static void DeactivateQuery(void)
{
    if (FlexCAN_Ip_GetTransferStatus(CAN_INST,MB_QUERY)!=FLEXCAN_STATUS_BUSY)
        (void)FlexCAN_Ip_Receive(CAN_INST,MB_QUERY,&queryRx,TRUE);
    (void)FlexCAN_Ip_AbortTransfer(CAN_INST,MB_QUERY);
}

/* Pregunta el voltaje a un motor (trama RTR). 1 = respondio, 0 = no, -1 = fallo TX. */
static int QueryVoltage(uint8 id,uint32 timeout)
{
    const uint8 zeros[8]={0}; NodeRecord n; uint32 count,start;
    Snapshot(id,&n); count=n.voltCount;
    if (!Send(id,0x17U,zeros,8U,TRUE,MB_QUERY)) return -1;
    if (FlexCAN_Ip_Receive(CAN_INST,MB_QUERY,&queryRx,TRUE)!=FLEXCAN_STATUS_SUCCESS) {
        DeactivateQuery(); return -1;
    }
    start=Millis();
    do {
        Service(); if(abortRequested) break;
        FlexCAN_Ip_MainFunctionRead(CAN_INST,MB_QUERY);
        if(FlexCAN_Ip_GetTransferStatus(CAN_INST,MB_QUERY)==FLEXCAN_STATUS_SUCCESS) {
            Decode(&queryRx);
            (void)FlexCAN_Ip_Receive(CAN_INST,MB_QUERY,&queryRx,TRUE);
        }
        Snapshot(id,&n); if(n.voltCount!=count) { DeactivateQuery(); return 1; }
    } while ((uint32)(Millis()-start)<timeout);
    DeactivateQuery(); return 0;
}

/* ==============================================================================================
 * 3. TIEMPO REAL Y ESPERAS
 *    PIT a 50 Hz y las funciones que esperan sin dejar de atender la consola y la seguridad.
 * ============================================================================================== */

/* Interrupcion del PIT (cada 20 ms). Solo cuenta: el trabajo se hace en Tarea50Hz. */
void Tick50Hz_Callback(uint8 channel)
{
    (void)channel;
    tick50Cuenta++;
}

/* Todo lo que debe seguir corriendo mientras se espera algo:
 * consola (incluye paro), tareas de 50 Hz y telemetria. */
/* 1-dic: diagnostico de tiempos (comando TIEMPOS). */
static uint32 diagMaxServUs=0U, diagMaxHuecoUs=0U, diagUltServ=0U, diagEnvios=0U, diagMaxEnvioMs=0U;
static void Service(void)
{
    uint32 c0=DWT_CYCCNT, us;
    if(diagUltServ!=0U) { us=(c0-diagUltServ)/(CYCLES_MS/1000U); if(us>diagMaxHuecoUs) diagMaxHuecoUs=us; }
    uint32 c1; boolean toca50;
    (void)Millis(); PollConsole(); MuestrearHall();
    toca50=(boolean)(tick50Cuenta!=tick50Atendido);              /* la tarea solo trabaja con tick nuevo */
    c1=DWT_CYCCNT; Tarea50Hz();
    if(toca50) trz50++;
    us=(DWT_CYCCNT-c1)/(CYCLES_MS/1000U); if(us>trz50MaxUs) trz50MaxUs=us;
    c1=DWT_CYCCNT; Telemetry();
    us=(DWT_CYCCNT-c1)/(CYCLES_MS/1000U); if(us>trzTeleMaxUs) trzTeleMaxUs=us;
    us=(DWT_CYCCNT-c0)/(CYCLES_MS/1000U); if(us>diagMaxServUs) diagMaxServUs=us;
    if(us>trzServMaxUs) trzServMaxUs=us;
    trzService++;
    diagUltServ=DWT_CYCCNT;
    if(trazaOn && (uint32)(Millis()-trzUlt)>=1000U) {           /* TRAZA: resumen cada segundo */
        trzUlt=Millis();
        snprintf(output,sizeof(output),"[TRAZA %lu ms] %s | ciclos=%lu (max %lu us) | tarea50Hz=%lu (max %lu us) | tele=%lu (max %lu us)\r\n",
                 (unsigned long)trzUlt,destinoActivo?"MOVIENDO":(busy?"ocupado":"quieto"),(unsigned long)trzService,(unsigned long)trzServMaxUs,
                 (unsigned long)trz50,(unsigned long)trz50MaxUs,(unsigned long)trzTele,(unsigned long)trzTeleMaxUs);
        Print(output);
        snprintf(output,sizeof(output),"[TRAZA] CAN enviadas=%lu fallidas=%lu (max %lu us) recibidas=%lu | trayectoria=%lu puntos | gravedad quieto=%lu\r\n",
                 (unsigned long)trzTx,(unsigned long)trzTxFallo,(unsigned long)trzTxMaxUs,(unsigned long)trzRx,
                 (unsigned long)trzPuntos,(unsigned long)trzGrav);
        Print(output);
        trzService=0U; trzServMaxUs=0U; trz50=0U; trz50MaxUs=0U; trzTele=0U; trzTeleMaxUs=0U;
        trzTx=0U; trzTxFallo=0U; trzTxMaxUs=0U; trzRx=0U; trzPuntos=0U; trzGrav=0U;
    }
}

/* Espera atendiendo Service(); se corta si se pidio paro. */
static void Delay(uint32 ms)
{
    uint32 start=Millis(); while ((uint32)(Millis()-start)<ms && !abortRequested) Service();
}

/* Espera a que un motor reporte el estado pedido en un heartbeat NUEVO. */
static boolean WaitState(uint8 id,uint8 wanted,uint32 before,uint32 ms)
{
    NodeRecord n; uint32 start=Millis();
    do {
        Service(); if (abortRequested) return FALSE;
        Snapshot(id,&n);
        if (n.hbCount != before && FreshHb(&n)) {
            if (n.error!=0U) return FALSE;
            if (n.state==wanted) return TRUE;
        }
    } while ((uint32)(Millis()-start)<ms);
    return FALSE;
}

/* ==============================================================================================
 * 4. SEGURIDAD
 *    Botones de paro y rearme, watchdog de comunicacion y LED de estado.
 *    El paro DETIENE y SOSTIENE: nunca suelta los ejes.
 * ============================================================================================== */

/* Botones activos en bajo. Cuenta lecturas seguidas presionado (filtra rebotes). */
static boolean Presionado(Siul2_Dio_Ip_GpioType *puerto, uint8 pin, uint8 *cuenta)
{
    if(Siul2_Dio_Ip_ReadPin(puerto,pin)==1U) {if(*cuenta<2U)(*cuenta)++;}   /* botones activos en ALTO */
    else *cuenta=0U;
    return (boolean)(*cuenta>=2U);           /* 2 lecturas = 40 ms */
}

/* Enciende o apaga un LED de la placa (activos en bajo). */
static void Led(uint8 pin, boolean encendido)   /* LEDs activos en bajo */
{
    Siul2_Dio_Ip_WritePin(PTA_H_HALF,pin,encendido?0U:1U);
}

/* Libera el paro enclavado (solo con SW2 suelto). */
static void Rearmar(void)
{
    if(!paroActivo){Print("No hay paro activo.\r\n");return;}
    if(btnParoCuenta!=0U){Print("Suelta el boton de paro (SW2) antes de rearmar.\r\n");return;}
    paroActivo=FALSE;
    Print("[REARME] Paro liberado: se aceptan movimientos.\r\n");
}

/* PARAR intenta congelar consigna. SOLTAR es la unica orden voluntaria de IDLE. */
static void StopSelected(boolean all)
{
    abortRequested=TRUE;
    StopMotion(all);
}

/* PARAR: cancela desplazamiento, intenta fijar consigna en donde esta el eje. */
static void StopMotion(boolean all)
{
    uint8 id; float position; NodeRecord n;
    for(id=0U;id<=MAX_NODE;id++) {
        if(!all && selected!=(int)id) continue;
        Snapshot(id,&n);
        if(!FreshHb(&n) || n.state!=8U) continue;
        if(GetSafePosition(id,&position)) {
            enTrayectoria[id]=FALSE;
            Congelar(id,position);                 /* 1-dic (rev): sin quitar el par de gravedad */
            if(posCmdOk[id] && posCmd[id]==position) held[id]=TRUE;
        }
    }
    Print("PARAR enviado: posicion actual como consigna; NO se libera voluntariamente.\r\n");
}

/* Tareas periodicas: corren una vez por cada tick del PIT (50 Hz). */
static void Tarea50Hz(void)
{
    uint32 n=tick50Cuenta; boolean p,r,falla=FALSE,alguno=FALSE; uint8 id; NodeRecord nd;
    if(n==tick50Atendido) return;
    tick50Atendido=n;

    /* 1) Botones */
    p=Presionado(BTN_PARO_PORT,BTN_PARO_PIN,&btnParoCuenta);
    r=Presionado(BTN_REARME_PORT,BTN_REARME_PIN,&btnRearmeCuenta);
    if(p && !btnParoPrev) {
        if(!paroActivo){paroActivo=TRUE;Print("\r\n[PARO] Boton SW2: movimiento detenido, ejes sostenidos. Rearmar con SW3 o REARMAR.\r\n");}
        StopSelected(TRUE);
    }
    if(r && !btnRearmePrev) Rearmar();
    btnParoPrev=p; btnRearmePrev=r;

    /* 2) Watchdog de comunicacion */
    if(wdMs>0U && !wdDisparado && (uint32)(Millis()-ultimoRx)>wdMs) {
        wdDisparado=TRUE;
        Print("\r\n[WD] Sin mensajes: movimiento detenido, ejes sostenidos.\r\n");
        StopSelected(TRUE);
    }

    /* 3) Proteccion de choques: mira 0.25 s adelante mientras el brazo se mueve */
    SupervisarChoques();

    /* 4) LEDs de estado (rojo parpadeando = proteccion de choques apagada) */
    for(id=0U;id<=MAX_NODE;id++) {
        if(!held[id]) continue;
        alguno=TRUE; Snapshot(id,&nd);
        if(nd.error!=0U || !FreshHb(&nd)) falla=TRUE;
    }
    Led(LED_ROJO_PIN, (boolean)(paroActivo || wdDisparado || falla || (!protegido && ((n/12U)%2U)==0U)));
    Led(LED_AZUL_PIN, (boolean)(busy && !paroActivo));
    Led(LED_VERDE_PIN,(boolean)(alguno && !busy && !paroActivo && !wdDisparado && !falla));

    /* 5) Compensacion de gravedad (motores sosteniendo en posicion) */
    GravedadTarea();
}

/* ==============================================================================================
 * 5. RETENCION DE MOTORES
 *    Poner cada motor en lazo cerrado sosteniendo su posicion actual (auto-bloqueo),
 *    vigilar que siga sostenido, y soltarlos (IDLE) solo por orden explicita.
 * ============================================================================================== */

/* TRUE si el motor esta en IDLE, sin error y con heartbeat reciente. */
static boolean Ready(uint8 id)
{
    NodeRecord n; Snapshot(id,&n);
    if(!FreshHb(&n) || n.state!=1U || n.error!=0U) {
        Print("Bloqueado: requiere heartbeat reciente, IDLE(1), error cero.\r\n"); return FALSE;
    }
    return TRUE;
}

/* Obtiene una lectura reciente. No calcula home ni escribe en memoria. */
static boolean GetSafePosition(uint8 id, float *position)
{
    NodeRecord n;
    Snapshot(id,&n);
    if(!FreshHb(&n) || n.error!=0U ||
       (n.state!=1U && n.state!=8U) ||
       (n.flags&ENC_FLAG)==0U ||
       (uint32)(Millis()-n.encTime)>250U) return FALSE;
    *position=FloatOf(n.posBits);
    return (*position>=-100000.0f && *position<=100000.0f);
}

/* 3=position, 1=passthrough. Se carga consigna ANTES del CLOSED LOOP. */
static boolean HoldOne(uint8 id)
{
    NodeRecord n; float position; uint32 before;
    if(!GetSafePosition(id,&position)) {
        snprintf(output,sizeof(output),"[HOLD] ID=%u sin HB/encoder reciente o con error.\r\n",(unsigned)id);
        Print(output); held[id]=FALSE; return FALSE;
    }
    Snapshot(id,&n);
    if(!Words(id,0x0BU,3U,1U) || !Floats(id,0x0CU,position,0.0f)) return FALSE;
    if(n.state==1U) {
        before=n.hbCount;
        if(!Words(id,7U,8U,0U) || !WaitState(id,8U,before,1500U)) {
            Print("[HOLD] No se confirmo CLOSED LOOP.\r\n");
            held[id]=FALSE; return FALSE;
        }
    }
    if(!Floats(id,0x0CU,position,0.0f)) return FALSE;
    held[id]=TRUE;
    snprintf(output,sizeof(output),"[HOLD] ID=%u en control de posicion; consigna actual (mrev)=%ld\r\n",
         (unsigned)id,(long)(position*1000.0f));Print(output);
    return TRUE;
}

/* Sostiene todos los motores con heartbeat reciente. */
static void HoldAll(void)
{
    uint8 id; uint32 ok=0U,fail=0U; NodeRecord n;
    /* Se exige heartbeat (no solo respuesta de voltaje) y lectura reciente. */
    for(id=0U;id<=MAX_NODE && !abortRequested;id++) {
        Snapshot(id,&n);
        if(FreshHb(&n)) {
            if(HoldOne(id)) ok++; else fail++;
        }
    }
    snprintf(output,sizeof(output),"[SOSTENER] Correctos=%lu fallos=%lu. Verifica todos los estados.\r\n",
             (unsigned long)ok,(unsigned long)fail); Print(output);
}

/* BLOQUEO AUTOMATICO: cualquier motor con heartbeat, encoder fresco y sin error
 * que no este sostenido se pone en CLOSED LOOP con su posicion ACTUAL como consigna.
 * Corre en el lazo principal (no dentro de Service) para evitar recursion.
 * Reintenta cada 1 s si falla. SOLTAR lo desactiva; SOSTENER lo reactiva. */
static void AutoHold(void)
{
    uint8 id; NodeRecord n; float pos; uint32 now;
    if(!autoHold || busy) return;
    for(id=0U;id<=MAX_NODE;id++) {
        if(held[id]) continue;
        Snapshot(id,&n);
        if(!FreshHb(&n)) continue;
        now=Millis();
        if(holdRetry[id]!=0U && (uint32)(now-holdRetry[id])<1000U) continue;
        holdRetry[id]=now|1U;
        if(!GetSafePosition(id,&pos)) continue;   /* sin encoder o con error: no se toca */
        abortRequested=FALSE; busy=TRUE;
        if(HoldOne(id)) {
            holdRetry[id]=0U;
            snprintf(output,sizeof(output),"[AUTO] ID=%u detectado: BLOQUEADO en su posicion.\r\n",(unsigned)id);
            Print(output);
        }
        busy=FALSE; abortRequested=FALSE;
    }
}

/* Advertencia si un motor que se creia sostenido pierde estado/telemetria. */
static void MonitorHeld(void)
{
    static uint32 lastCheck=0U;
    uint8 id; NodeRecord n; uint32 now=Millis();
    if((uint32)(now-lastCheck)<300U) return;
    lastCheck=now;
    for(id=0U;id<=MAX_NODE;id++) {
        if(!held[id]) continue;
        Snapshot(id,&n);
        if(!FreshHb(&n) || n.state!=8U || n.error!=0U ||
           (n.flags&ENC_FLAG)==0U || (uint32)(now-n.encTime)>400U) {
            held[id]=FALSE;
            snprintf(output,sizeof(output),"[ALERTA] ID=%u: retencion NO verificada, HB/encoder/estado/error.\r\n",(unsigned)id);
            Print(output);
            if(ceroHecho && id>=1U && id<=4U) {     /* un eje del brazo se perdio: el cero ya no es confiable */
                ceroHecho=FALSE; ceroProvisional=FALSE; homingCompleto=FALSE;
                referenciado[0]=FALSE; referenciado[1]=FALSE; referenciado[2]=FALSE; referenciado[3]=FALSE;
                Print("[ALERTA] Referencia del brazo INVALIDADA: repetir el HOMING.\r\n");
            }
        }
    }
}

/* SOLTAR: manda IDLE a todos (los ejes quedan libres) y apaga el auto-bloqueo. */
static void ReleaseAll(void)
{
    uint8 id; NodeRecord n; uint32 ok=0U,fail=0U;
    for(id=0U;id<=MAX_NODE;id++) {
        Snapshot(id,&n);
        if(FreshHb(&n) && (n.state==8U || n.state==1U)) {
            if(Words(id,7U,1U,0U)) {held[id]=FALSE;ok++;} else fail++;
        }
    }
    autoHold=FALSE;
    snprintf(output,sizeof(output),"SOLTAR: IDLE enviado=%lu errores TX=%lu. EJES PUEDEN CAER. Auto-bloqueo APAGADO (SOSTENER lo reactiva).\r\n",
        (unsigned long)ok,(unsigned long)fail);Print(output);
}

/* ==============================================================================================
 * 6. MOVIMIENTO
 *    Movimientos relativos de uno o varios motores (llegan juntos) y por velocidad.
 * ============================================================================================== */

/* Mueve VARIOS motores A LA VEZ, cada uno con su desplazamiento relativo de salida.
 * La velocidad y aceleracion de cada eje se escalan por |grados|/max|grados|: todos los
 * perfiles trapezoidales duran lo mismo y los ejes LLEGAN JUNTOS. Los objetivos salen
 * uno tras otro por CAN (~0.25 ms por trama), practicamente simultaneos.
 * '!' o PARAR: StopMotion congela TODOS en su posicion y aqui solo se termina. */
/* 29-nov: tolerancia de llegada. Antes 0.3 grados y 0.3 grados/s: con el brazo montado y la
 * pinza, un eje quedaba a ~0.2-0.3 grados oscilando y MoveSet terminaba en INCOMPLETO aunque el
 * brazo SI estaba en la pose (medido: q = 0.018, -29.787, -2.073, 0.219 con objetivo 0, -29.8,
 * -2.1, 0). Si vuelve a pasar, el mensaje "[MOVE] ID=.. no llego" dice cual y por cuanto. */
#define MOVE_TOL_GRADOS  0.5f
#define MOVE_TOL_VEL     1.0f
#define STREAM_FALLOS_MAX 3U     /* 1-dic (rev): 3 puntos SEGUIDOS perdidos del MISMO motor (30 ms) = CAN caido */

static boolean EnviarPosConPar(uint8 id, float pos, float parMotor);

/* 1-dic (rev): par de gravedad en el MOTOR para el eje 'id' con los angulos medidos (0 si no aplica). */
static float ParGravMedido(uint8 id)
{
    float q[N_EJES], tau[N_EJES]; uint32 k;
    if(!gravOn || !ceroHecho || homingActivo || ratios[id]<1.0f) return 0.0f;
    for(k=0U;k<N_EJES;k++) if(!LeerQ(k,&q[k])) return 0.0f;
    ParGravedad(q,gravCarga,tau);
    for(k=1U;k<N_EJES;k++) if(EJE_ID[k]==id) return tau[k]*gravFactor/ratios[id];
    return 0.0f;
}

/* 1-dic (rev): congela el motor en 'pos' en modo posicion directo SIN quitarle el par de gravedad.
 * Antes se mandaba par 0 y el brazo "caia" hasta 50 ms despues (siguiente GravedadTarea). */
static void Congelar(uint8 id, float pos)
{
    (void)Words(id,0x0BU,3U,1U);
    if(gravOn) (void)EnviarPosConPar(id,pos,ParGravMedido(id));
    else       (void)Floats(id,0x0CU,pos,0.0f);
}

/* ---- 2-dic: plan de trayectoria por eje --------------------------------------------------------
 * Cada eje tiene su propio trapecio (velocidad v, aceleracion a). La velocidad base es la de siempre
 * (moveSpeed * recorrido / recorrido mayor, para llegar juntos), pero ningun eje baja de velMin: el
 * que tiene poco recorrido va mas rapido y llega antes. Todos tienen el mismo tiempo de rampa
 * (a = moveAccel * v / moveSpeed).
 * Pinza paralela: si la orden mueve J4 junto con J2 y/o J3, J4 NO tiene trapecio propio; en cada
 * instante vale  dq4 = dq3 - dq2 + c * s(t)  (phi = -(q2 - q3 + q4 + off) no cambia), donde
 * c = lo que J4 debe moverse ademas de (dq3 - dq2) para nivelar la pinza, repartido con el perfil
 * normalizado s(t) del eje mas largo. Asi la pinza va paralela todo el camino aunque J2 llegue antes.
 * Si con eso J4 tendria que ir mas rapido que el perfil, se baja la velocidad minima lo necesario
 * (ver PlanPreparar; con 0 es el plan sincronizado de siempre).
 * Las variables son estaticas: la pila es de 4 KB y MoveSet no es reentrante (busy). */
typedef struct {
    uint32 n;                          /* ejes de la orden                                        */
    float d[NODE_COUNT];               /* desplazamiento de salida [grados], con signo            */
    float v[NODE_COUNT], a[NODE_COUNT];/* velocidad [g/s] y aceleracion [g/s2] de cada eje (>= 0) */
    sint32 junta[NODE_COUNT];          /* 0..3 = q1..q4; -1 = no es del brazo                      */
    sint32 iEsc, i2, i3, iLargo;       /* J4 esclavo (-1 = no), J2, J3 y el eje mas largo           */
    float c;                           /* correccion de q4 que no sale de (dq3 - dq2)              */
    float T;                           /* duracion total [s]                                      */
    boolean desfasado;                 /* TRUE: algun eje llega antes (velMin activa)             */
} PlanMov;
static PlanMov planMov;
static const PlanMov *planChoques=NULL;           /* si no es NULL, PermitirMovimiento revisa este camino */
static float planDq[NODE_COUNT], planDv[NODE_COUNT];
static float velSuma[NODE_COUNT]; static uint32 velMuestras[NODE_COUNT];   /* criterio de llegada */
static float Raiz(float x);
static const char *RevisarPlan(const float q0[N_EJES], const PlanMov *p, float qChoque[N_EJES]);

/* Avance (>= 0) y velocidad de un trapecio (o triangulo) de d grados en el instante t. */
static void Trapecio(float d, float v, float a, float t, float *pos, float *vel)
{
    float ta, tc, vp;
    if(d<=0.0f || v<=0.0f || a<=0.0f) { *pos=(d>0.0f)?d:0.0f; *vel=0.0f; return; }
    if(d>v*v/a) { ta=v/a; tc=(d-v*v/a)/v; vp=v; }
    else        { vp=Raiz(d*a); ta=vp/a; tc=0.0f; }
    if(t<=0.0f)                { *pos=0.0f; *vel=0.0f; }
    else if(t<ta)              { *pos=0.5f*a*t*t; *vel=a*t; }
    else if(t<ta+tc)           { *pos=0.5f*a*ta*ta+vp*(t-ta); *vel=vp; }
    else if(t<2.0f*ta+tc)      { float r=2.0f*ta+tc-t; *pos=d-0.5f*a*r*r; *vel=a*r; }
    else                       { *pos=d; *vel=0.0f; }
}

static float DuracionTrapecio(float d, float v, float a)
{
    if(d<=0.0f || v<=0.0f || a<=0.0f) return 0.0f;
    if(d>v*v/a) return d/v+v/a;
    return 2.0f*Raiz(d/a);
}

/* Desplazamiento dq [grados] y velocidad dv [g/s] de cada eje del plan en el instante t [s]. */
static void PlanEval(const PlanMov *p, float t, float *dq, float *dv)
{
    uint32 i; float x, y, dl;
    for(i=0U;i<p->n;i++) {
        if((sint32)i==p->iEsc) continue;
        Trapecio(Abs(p->d[i]),p->v[i],p->a[i],t,&x,&y);
        dq[i]=(p->d[i]<0.0f)?-x:x; dv[i]=(p->d[i]<0.0f)?-y:y;
    }
    if(p->iEsc>=0) {
        float s=1.0f, ds=0.0f;
        dl=Abs(p->d[p->iLargo]);
        if(dl>0.0f) { Trapecio(dl,p->v[p->iLargo],p->a[p->iLargo],t,&x,&y); s=x/dl; ds=y/dl; }
        dq[p->iEsc]=((p->i3>=0)?dq[p->i3]:0.0f)-((p->i2>=0)?dq[p->i2]:0.0f)+p->c*s;
        dv[p->iEsc]=((p->i3>=0)?dv[p->i3]:0.0f)-((p->i2>=0)?dv[p->i2]:0.0f)+p->c*ds;
    }
}

/* Arma el plan con velocidad minima vmin (0 = todos llegan juntos). */
static void PlanArmar(PlanMov *p, const uint8 *ids, const float *deg, uint32 count, float vmin)
{
    uint32 i, k; float dmax=0.0f, dur, durMax=-1.0f, vm;
    p->n=count; p->iEsc=-1; p->i2=-1; p->i3=-1; p->iLargo=0; p->c=0.0f; p->desfasado=FALSE;
    for(i=0U;i<count;i++) {
        p->d[i]=deg[i]; p->junta[i]=-1;
        for(k=0U;k<N_EJES;k++) if(ids[i]==EJE_ID[k]) p->junta[i]=(sint32)k;
        if(p->junta[i]==1) p->i2=(sint32)i;
        if(p->junta[i]==2) p->i3=(sint32)i;
        if(p->junta[i]==3 && paralelo && !transferencia) p->iEsc=(sint32)i;
        if(Abs(deg[i])>dmax) dmax=Abs(deg[i]);
    }
    if(p->i2<0 && p->i3<0) p->iEsc=-1;                   /* J4 solo: no hay que seguir a nadie */
    vm=(vmin<moveSpeed)?vmin:moveSpeed;
    for(i=0U;i<count;i++) {
        p->v[i]=(dmax>0.0f)?moveSpeed*Abs(deg[i])/dmax:0.0f;
        if(vm>0.0f && p->v[i]<vm && Abs(deg[i])>0.0f) { p->v[i]=vm; p->desfasado=TRUE; }
        p->a[i]=moveAccel*p->v[i]/moveSpeed;
        if((sint32)i==p->iEsc) continue;
        dur=DuracionTrapecio(Abs(deg[i]),p->v[i],p->a[i]);
        if(dur>durMax) { durMax=dur; p->iLargo=(sint32)i; }
    }
    p->T=(durMax>0.0f)?durMax:0.0f;
    if(p->iEsc>=0)
        p->c=deg[p->iEsc]-(((p->i3>=0)?deg[p->i3]:0.0f)-((p->i2>=0)?deg[p->i2]:0.0f));
}

/* Velocidad maxima de J4 (esclavo) en todo el plan [g/s]; 0 si no hay esclavo. */
static float PlanVelMaxEsclavo(const PlanMov *p)
{
    uint32 j; float vmax=0.0f;
    if(p->iEsc<0) return 0.0f;
    for(j=0U;j<=200U;j++) {
        PlanEval(p,p->T*(float)j/200.0f,planDq,planDv);
        if(Abs(planDv[p->iEsc])>vmax) vmax=Abs(planDv[p->iEsc]);
    }
    return vmax;
}

/* Plan para MoveSet. Si con velMin J4 tendria que ir mas rapido que el perfil (pasa cuando J2 y J3
 * giran en sentidos opuestos: J4 suma sus velocidades), se busca la MAYOR velocidad minima que lo
 * respeta (con 0 = sincronizado, J4 nunca pasa del perfil). */
static void PlanPreparar(const uint8 *ids, const float *deg, uint32 count)
{
    uint32 it; float lim=moveSpeed*1.05f+0.1f, lo=0.0f, hi=velMin, mid;
    PlanArmar(&planMov,ids,deg,count,velMin);
    if(!planMov.desfasado || planMov.iEsc<0) return;
    if(PlanVelMaxEsclavo(&planMov)<=lim) return;
    for(it=0U;it<8U;it++) {
        mid=0.5f*(lo+hi);
        PlanArmar(&planMov,ids,deg,count,mid);
        if(PlanVelMaxEsclavo(&planMov)<=lim) lo=mid; else hi=mid;
    }
    PlanArmar(&planMov,ids,deg,count,lo);
    /* (prefijo [VELMIN], no [MOVE]: brazo_nxp decide con las lineas [MOVE] OK / INCOMPLETO) */
    snprintf(output,sizeof(output),"[VELMIN] Reducida a %ld.%01ld g/s en este movimiento para que J4 no pase de %ld g/s.\r\n",
             (long)lo,(long)(lo*10.0f)%10L,(long)moveSpeed);
    Print(output);
}

static boolean MoveSet(const uint8 *idsIn, const float *degIn, uint32 count)
{
    uint8 ids[NODE_COUNT]; float origins[NODE_COUNT],targets[NODE_COUNT],deg[NODE_COUNT];
    uint8 id; uint32 i,j,start,stable[NODE_COUNT]={0},timeout,report;
    NodeRecord n; boolean done[NODE_COUNT]={0};
    float lastErr[NODE_COUNT]={0}, lastVel[NODE_COUNT]={0};   /* 29-nov: para reportar quien no llego */
    boolean failure=FALSE,completed=FALSE;
    float dmax=0.0f,k,tmove;
    /* 1-dic: con GRAVEDAD ON la NXP genera la trayectoria (mismo trapecio) y la manda cada 10 ms
     * con velocidad y par de gravedad adicionales, en vez de dejar que el motor la planee. */
    /* 2-dic: la NXP genera la trayectoria SIEMPRE que hay referencia (no solo con gravedad), con el
     * plan por eje de PlanPreparar (velocidad minima + J4 esclavo). La gravedad solo suma su par.
     * Medido: con factor 0 (solo trayectoria) J2 se porta igual que con el trapecio del motor. */
    boolean stream=FALSE, streamPosible; float q0[N_EJES],qr[N_EJES],tau[N_EJES],tt;
    sint32 junta[NODE_COUNT]; uint32 tUlt=0U,kq;
    uint8 fallosSeguidos[NODE_COUNT]={0};   /* 1-dic (rev): POR MOTOR (el parche usaba uno compartido) */
    if(count==0U || count>NODE_COUNT) {Print("No hay motores para mover.\r\n");return FALSE;}
    for(i=0U;i<count;i++) {
        ids[i]=idsIn[i]; deg[i]=degIn[i];
        for(j=0U;j<i;j++) if(ids[j]==ids[i]) {Print("ID repetido en la orden. No se mueve ninguno.\r\n");return FALSE;}
        if(Abs(deg[i])>dmax) dmax=Abs(deg[i]);
    }
    if(dmax<=0.0f) {Print("Desplazamiento cero.\r\n");return FALSE;}
    /* Se decide ANTES de revisar choques si la NXP genera la trayectoria, para revisar el camino
     * que de verdad se va a recorrer. */
    streamPosible=(boolean)(ceroHecho && !homingActivo);
    for(kq=0U;kq<N_EJES && streamPosible;kq++) if(!LeerQ(kq,&q0[kq])) streamPosible=FALSE;
    if(streamPosible) { PlanPreparar(ids,deg,count); planChoques=&planMov; }
    /* Proteccion de choques: se simula el camino completo antes de mover (seccion 6.2). */
    if(!PermitirMovimiento(ids,deg,count)) { planChoques=NULL; return FALSE; }
    planChoques=NULL;
    /* Prevalidar TODOS antes de empezar. */
    for(i=0U;i<count;i++) {
        id=ids[i];
        if(ratios[id]<1.0f || !GetSafePosition(id,&origins[i])) {
            snprintf(output,sizeof(output),"ID=%u sin reductor, encoder fresco o estado valido. No se mueve ninguno.\r\n",(unsigned)id);
            Print(output);destinoActivo=FALSE;return FALSE;
        }
        targets[i]=origins[i]+deg[i]*ratios[id]/360.0f;
    }
    /* Trayectoria generada por la NXP: con referencia y todas las q legibles (2-dic: con o sin gravedad). */
    if(streamPosible) {
        stream=TRUE;            /* q0 ya se leyo arriba: es el mismo inicio con el que se revisaron los choques */
        for(i=0U;i<count;i++) { junta[i]=-1; for(kq=0U;kq<N_EJES;kq++) if(ids[i]==EJE_ID[kq]) junta[i]=(sint32)kq; }
    }
    /* Asegurar closed loop (normalmente ya estan bloqueados).
     * 1-dic (rev): con trayectoria NO se vuelve a llamar HoldOne si el motor ya sostiene en modo
     * posicion directo: HoldOne ponia la consigna en la posicion MEDIDA (que por la gravedad esta
     * un poco abajo de la ordenada) y con par 0 -> el brazo caia y daba un jalon al arrancar cada
     * movimiento. Ademas la trayectoria arranca desde la CONSIGNA anterior (si esta a menos de
     * 0.5 grados de lo medido), asi no hay salto en el primer punto. */
    for(i=0U;i<count;i++) {
        id=ids[i]; Snapshot(id,&n);
        if(abortRequested) {failure=TRUE;goto finish;}
        if(stream && held[id] && FreshHb(&n) && n.state==8U && posCmdOk[id] &&
           modoCtrl[id]==3U && modoEntrada[id]==1U) {
            if(Abs(posCmd[id]-origins[i])*360.0f/ratios[id] < 0.5f) {
                origins[i]=posCmd[id]; targets[i]=origins[i]+deg[i]*ratios[id]/360.0f;
            }
            continue;
        }
        if(!HoldOne(id)) {failure=TRUE;goto finish;}
    }
    if(stream) {
        for(i=0U;i<count;i++) {
            if(modoCtrl[ids[i]]!=3U || modoEntrada[ids[i]]!=1U)
                if(abortRequested || !Words(ids[i],0x0BU,3U,1U)) {failure=TRUE;goto finish;}
            enTrayectoria[ids[i]]=TRUE;
        }
        txTimeoutMs=TX_TIMEOUT_STREAM_MS;
    } else {
    /* Preparar trayectorias escaladas. Se revisa el paro entre cada trama. */
    for(i=0U;i<count;i++) {
        id=ids[i];
        k=Abs(deg[i])/dmax; if(k<0.01f) k=0.01f;
        if(abortRequested ||
           !Floats(id,0x11U,moveSpeed*k*ratios[id]/360.0f,0.0f) ||
           !Floats(id,0x12U,moveAccel*k*ratios[id]/360.0f,moveAccel*k*ratios[id]/360.0f) ||
           !Floats(id,0x0CU,origins[i],0.0f) ||
           !Words(id,0x0BU,3U,5U)) {failure=TRUE;goto finish;}
    }
    /* Arranque casi simultaneo: solo objetivos, uno tras otro. */
    for(i=0U;i<count;i++) {
        if(abortRequested || !Floats(ids[i],0x0CU,targets[i],0.0f)) {failure=TRUE;goto finish;}
    }
    }
    snprintf(output,sizeof(output),"[MOVE] %lu motor(es) en marcha. '!' detiene y sostiene.\r\n",(unsigned long)count);
    Print(output);
    /* Duracion de un trapecio (o triangulo) del eje mas largo. */
    if(dmax>moveSpeed*moveSpeed/moveAccel) tmove=dmax/moveSpeed+moveSpeed/moveAccel;
    else {tmove=dmax/moveAccel; {float g=tmove>1.0f?tmove:1.0f;int it;for(it=0;it<20;it++)g=0.5f*(g+tmove/g);tmove=2.0f*g;} /* sqrt sin libm */}
    if(stream && planMov.T>tmove) tmove=planMov.T;
    timeout=(uint32)(tmove*1000.0f)+3000U;
    for(i=0U;i<count;i++) { velSuma[i]=0.0f; velMuestras[i]=0U; }
    start=Millis(); report=start;
    while((uint32)(Millis()-start)<timeout) {
        boolean everybody=TRUE;
        Service();
        if(abortRequested) {failure=TRUE;break;}
        if(stream && (uint32)(Millis()-tUlt)>=10U) {         /* siguiente punto de la trayectoria */
            if(tUlt!=0U && (uint32)(Millis()-tUlt)>diagMaxEnvioMs) diagMaxEnvioMs=(uint32)(Millis()-tUlt);
            diagEnvios++; trzPuntos++;
            tUlt=Millis(); tt=(float)(Millis()-start)/1000.0f;
            PlanEval(&planMov,tt,planDq,planDv);                 /* 2-dic: cada eje con su trapecio */
            if(gravOn) {
                for(kq=0U;kq<N_EJES;kq++) qr[kq]=q0[kq];
                for(i=0U;i<count;i++) if(junta[i]>=0) qr[junta[i]]=q0[junta[i]]+planDq[i];
                ParGravedad(qr,gravCarga,tau);
            }
            for(i=0U;i<count;i++) {
                float par=0.0f; id=ids[i];
                if(gravOn && junta[i]>=1) par=tau[junta[i]]*gravFactor/ratios[id];
                /* 1-dic (rev): una trama perdida NO corta el movimiento (el motor sigue con el punto
                 * anterior y su velocidad; 10 ms despues llega el siguiente). Se cuenta POR MOTOR:
                 * si el MISMO motor pierde STREAM_FALLOS_MAX seguidas, su CAN esta caido. */
                if(!EnviarPosVelPar(id,origins[i]+planDq[i]*ratios[id]/360.0f,planDv[i]*ratios[id]/360.0f,par)) {
                    if(++fallosSeguidos[i]>=STREAM_FALLOS_MAX) {
                        snprintf(output,sizeof(output),"[MOVE] ID=%u: %u puntos seguidos sin salir por CAN. Se detiene.\r\n",
                                 (unsigned)id,(unsigned)STREAM_FALLOS_MAX); Print(output);
                        failure=TRUE; break;
                    }
                } else fallosSeguidos[i]=0U;
            }
            if(failure) break;
        }
        for(i=0U;i<count;i++) {
            id=ids[i];Snapshot(id,&n);
            if(!FreshHb(&n) || n.state!=8U || n.error!=0U ||
               (n.flags&ENC_FLAG)==0U || (uint32)(Millis()-n.encTime)>250U) {
                /* 2-dic: decir POR QUE se corta (antes solo salia "INCOMPLETO ... no llego", igual
                 * que cuando el eje de verdad no alcanza su objetivo). */
                if(!FreshHb(&n) || (n.flags&ENC_FLAG)==0U || (uint32)(Millis()-n.encTime)>250U)
                    snprintf(output,sizeof(output),"[MOVE] ID=%u PERDIDO: sin heartbeat/encoder por CAN (edad HB %lu ms, enc %lu ms).\r\n",
                             (unsigned)id,(unsigned long)(Millis()-n.hbTime),(unsigned long)(Millis()-n.encTime));
                else if(n.error!=0U)
                    snprintf(output,sizeof(output),"[MOVE] ID=%u PERDIDO: error del motor %08lX.\r\n",(unsigned)id,(unsigned long)n.error);
                else
                    snprintf(output,sizeof(output),"[MOVE] ID=%u PERDIDO: salio de lazo cerrado (estado %u).\r\n",(unsigned)id,(unsigned)n.state);
                Print(output);
                failure=TRUE;break;
            }
            if(!done[i]) {
                float err=Abs(FloatOf(n.posBits)-targets[i])*360.0f/ratios[id];
                float vel=Abs(FloatOf(n.velBits))*360.0f/ratios[id];
                lastErr[i]=err; lastVel[i]=vel;
                /* 2-dic: la velocidad se PROMEDIA en la ventana de 250 ms. Antes bastaba UNA lectura
                 * arriba de 1 g/s para reiniciar la ventana: la muneca, que da pequenos tirones al
                 * acomodarse, nunca juntaba 250 ms y el movimiento esperaba hasta el timeout (+3 s).
                 * El error de posicion se sigue exigiendo en TODA la ventana. */
                /* 2-dic (rev NUC): con trayectoria de la NXP NO se acepta "llego" antes de terminar el
                 * plan: el motor solo conoce el ULTIMO punto mandado. Antes, un movimiento < 0.5 grados
                 * (tolerancia) daba OK en el primer ciclo y el eje se quedaba en el punto de partida
                 * ("xyz 800 -15 415" -> OK y no se movia), y en los grandes podia quedar hasta 0.5 grados
                 * corto (~7 mm en la punta) si el criterio se cumplia durante el frenado. */
                if(err<=MOVE_TOL_GRADOS && (!stream || (uint32)(Millis()-start) >= (uint32)(planMov.T*1000.0f)+20U)) {
                    if(stable[i]==0U) { stable[i]=Millis()|1U; velSuma[i]=0.0f; velMuestras[i]=0U; }
                    velSuma[i]+=vel; velMuestras[i]++;
                    if((uint32)(Millis()-stable[i])>=250U) {
                        if(velSuma[i]/(float)velMuestras[i] < MOVE_TOL_VEL) done[i]=TRUE;
                        else { stable[i]=Millis()|1U; velSuma[i]=0.0f; velMuestras[i]=0U; }   /* otra ventana */
                    }
                } else stable[i]=0U;
            }
            if(!done[i]) everybody=FALSE;
        }
        if(failure)break;
        if(everybody){completed=TRUE;break;}
        if((uint32)(Millis()-report)>=500U) {
            Print("[MOVIENDO] Supervisando motores...\r\n");report=Millis();
        }
    }
finish:
    txTimeoutMs=TX_TIMEOUT_MS;
    for(i=0U;i<count;i++) enTrayectoria[ids[i]]=FALSE;
    /* Si llega: conserva TRAP_TRAJ con el objetivo (sostiene).
     * Si se interrumpe: congelar cada eje donde este. NUNCA se manda IDLE aqui. */
    if(failure || !completed) {
        Print(abortRequested?"[MOVE] PARO: movimiento cancelado, ejes sostenidos.\r\n"
                            :"[MOVE] INCOMPLETO: congelando posiciones actuales.\r\n");
        for(i=0U;i<count;i++) if(!done[i]) {          /* 29-nov: decir cual no llego y por que */
            snprintf(output,sizeof(output),"[MOVE]   ID=%u no llego: error %ld mgrados, vel %ld mgrados/s (limites %ld / %ld)\r\n",
                     (unsigned)ids[i],(long)(lastErr[i]*1000.0f),(long)(lastVel[i]*1000.0f),
                     (long)(MOVE_TOL_GRADOS*1000.0f),(long)(MOVE_TOL_VEL*1000.0f));
            Print(output);
        }
        for(i=0U;i<count;i++) {
            id=ids[i];
            if(GetSafePosition(id,&origins[i])) Congelar(id,origins[i]);   /* con su par de gravedad */
        }
    } else {
        Print("[MOVE] OK: objetivos alcanzados; motores permanecen habilitados.\r\n");
        if(stream) for(i=0U;i<count;i++) Congelar(ids[i],targets[i]);   /* 2-dic (rev NUC): consigna = OBJETIVO exacto */
        if(gravOn) for(i=0U;i<count;i++) {      /* gravedad: sostener en modo posicion directo */
            id=ids[i];
            if(!stream && (id==EJE_ID[1] || id==EJE_ID[2] || id==EJE_ID[3])) { (void)Words(id,0x0BU,3U,1U); (void)Floats(id,0x0CU,targets[i],0.0f); }
        }
    }
    abortRequested=FALSE;
    destinoActivo=FALSE;
    return (boolean)(completed && !failure);
}

/* Todos los motores con heartbeat reciente, mismo desplazamiento. */
static void MoveAll(float degrees)
{
    uint8 ids[NODE_COUNT],id; float deg[NODE_COUNT]; uint32 count=0U; NodeRecord n;
    for(id=0U;id<=MAX_NODE;id++) {
        Snapshot(id,&n);
        if(FreshHb(&n)) {ids[count]=id;deg[count]=degrees;count++;}
    }
    (void)MoveSet(ids,deg,count);
}

/* Conserva comando VEL: al finalizar retiene la posicion alcanzada. */
static void MoveVelocity(float degreesPerSecond,uint32 duration)
{
    uint8 id=(uint8)selected; uint32 start;float pos;NodeRecord n;
    float recorrido=degreesPerSecond*(float)duration/1000.0f;   /* grados que avanzaria */
    if(!PermitirMovimiento(&id,&recorrido,1U)) return;          /* proteccion de choques */
    if(ratios[id]<1.0f || !HoldOne(id)) {destinoActivo=FALSE;return;}
    if(!Words(id,0x0BU,2U,1U) ||
       !Floats(id,0x0DU,degreesPerSecond*ratios[id]/360.0f,0.0f)) {
        StopMotion(FALSE);destinoActivo=FALSE;return;
    }
    start=Millis();
    while((uint32)(Millis()-start)<duration && !abortRequested) {
        Service();Snapshot(id,&n);
        if(!FreshHb(&n) || n.error!=0U || n.state!=8U ||
            (uint32)(Millis()-n.encTime)>250U) break;
    }
    if(GetSafePosition(id,&pos)) {
        (void)Floats(id,0x0DU,0.0f,0.0f);
        (void)Words(id,0x0BU,3U,1U);
        (void)Floats(id,0x0CU,pos,0.0f);
        Print("VEL finalizado; se intenta mantener posicion actual.\r\n");
    } else Print("VEL: sin encoder fresco; NO se confirma retencion.\r\n");
    abortRequested=FALSE;
    destinoActivo=FALSE;
}

/* ----------------------------------------------------------------------------------------------
 * 6.1 INICIO (HOMING) Y ANGULOS DEL BRAZO
 *     INICIO encuentra el punto de referencia de cada eje y calcula ceroVueltas, para que
 *     q = 0 sea la postura de reposo. Cada eje usa el metodo de su fila en HOMING[]:
 *       - TOPES: el eje ya esta en la referencia -> solo se toma la "foto" del encoder.
 *       - HALL : el eje se mueve despacio hasta que su sensor se activa -> foto en ese punto.
 *     Despues: ceroVueltas = foto - qReferencia * reductor / 360
 * ---------------------------------------------------------------------------------------------- */

/* Revisa que los 4 ejes esten sostenidos, con reductor y con encoder reciente. */
static boolean EjesListos(void)
{
    uint32 k; uint8 id; float p;
    for(k=0U;k<N_EJES;k++) {
        id=EJE_ID[k];
        if(!held[id] || ratios[id]<1.0f || !GetSafePosition(id,&p)) {
            snprintf(output,sizeof(output),"[INICIO] q%lu (ID=%u) no esta sostenido o sin encoder.\r\n",
                     (unsigned long)(k+1U),(unsigned)id);
            Print(output); return FALSE;
        }
    }
    return TRUE;
}

/* TOPES: el eje ya esta apoyado en su tope; la referencia es su posicion actual. */
static boolean ReferenciaTopes(uint32 k, float *posRef)
{
    return GetSafePosition(EJE_ID[k],posRef);
}

/* Lee el sensor Hall del eje k. TRUE = iman detectado. */
static boolean SensorHall(uint32 k)
{
    const HomingEje *h=&HOMING[k];
    if(h->puerto==NULL) return FALSE;
    return (boolean)(Siul2_Dio_Ip_ReadPin(h->puerto,h->pin)==h->nivelActivo);
}

/* HALL: mueve el eje en velocidad hasta que el sensor se activa (3 lecturas seguidas),
 * toma la posicion en ese instante y lo deja sostenido ahi.
 * Se cancela con PARO / ! / perdida del motor o si recorre mas de recorridoMax.
 * *** Aun sin probar en el robot: verificar direccion y velocidad con el brazo sin carga. *** */
static boolean ReferenciaHall(uint32 k, float *posRef)
{
    const HomingEje *h=&HOMING[k];
    uint8 id=EJE_ID[k]; float inicio,pos; uint8 cuenta=0U; boolean ok=FALSE;
    uint32 t0,tMax; NodeRecord n;
    if(h->puerto==NULL || h->velBusqueda==0.0f || h->recorridoMax<=0.0f) {
        Print("[INICIO] Eje con HALL sin pin, velocidad o recorrido configurado.\r\n"); return FALSE;
    }
    if(!GetSafePosition(id,&inicio)) return FALSE;
    if(SensorHall(k)) {                       /* ya esta sobre el iman: la referencia es aqui */
        *posRef=inicio; return TRUE;
    }
    /* Modo velocidad (2) con entrada directa (1) y velocidad lenta de busqueda */
    if(!Words(id,0x0BU,2U,1U) || !Floats(id,0x0DU,h->velBusqueda*ratios[id]/360.0f,0.0f)) {
        StopMotion(TRUE); return FALSE;
    }
    tMax=(uint32)(1000.0f*h->recorridoMax/Abs(h->velBusqueda))+2000U;   /* tiempo maximo */
    t0=Millis();
    while((uint32)(Millis()-t0)<tMax) {
        Service();
        if(abortRequested || paroActivo) break;
        Snapshot(id,&n);
        if(!FreshHb(&n) || n.error!=0U || n.state!=8U || !GetSafePosition(id,&pos)) break;
        if(Abs(pos-inicio)*360.0f/ratios[id] > h->recorridoMax) {
            Print("[INICIO] Sensor Hall no encontrado dentro del recorrido maximo.\r\n"); break;
        }
        if(SensorHall(k)) { if(++cuenta>=3U) { *posRef=pos; ok=TRUE; break; } }
        else cuenta=0U;
    }
    /* Siempre termina sostenido donde quedo (velocidad 0 -> modo posicion -> consigna actual) */
    (void)Floats(id,0x0DU,0.0f,0.0f);
    if(GetSafePosition(id,&pos)) { (void)Words(id,0x0BU,3U,1U); (void)Floats(id,0x0CU,pos,0.0f); }
    return ok;
}

/* INICIO: hace el homing de los 4 ejes en ORDEN_HOMING y calcula ceroVueltas.
 * Si algun eje falla, NO cambia nada (el cero anterior, si habia, se pierde por seguridad). */
static boolean Inicio(void)
{
    uint32 i,k; float posRef[N_EJES]; boolean ok;
    ceroHecho=FALSE;
    if(!EjesListos()) { Print("[INICIO] Cancelado: no se hizo el cero.\r\n"); return FALSE; }
    for(i=0U;i<N_EJES;i++) {
        k=ORDEN_HOMING[i];
        if(HOMING[k].metodo==HOMING_HALL) ok=ReferenciaHall(k,&posRef[k]);
        else                              ok=ReferenciaTopes(k,&posRef[k]);
        if(!ok || abortRequested) {
            snprintf(output,sizeof(output),"[INICIO] Fallo el homing de q%lu. No se hizo el cero.\r\n",(unsigned long)(k+1U));
            Print(output); return FALSE;
        }
    }
    for(k=0U;k<N_EJES;k++)
        ceroVueltas[k]=posRef[k]-HOMING[k].qReferencia*ratios[EJE_ID[k]]/360.0f;
    ceroHecho=TRUE;
    protegido=TRUE;                           /* con cero nuevo se vuelve a proteger */
    ceroProvisional=FALSE; homingCompleto=FALSE;
    for(k=0U;k<N_EJES;k++) referenciado[k]=FALSE;
    Print("[INICIO] Listo: q1..q4 medidos desde el reposo. Ya se aceptan angulos del brazo.\r\n");
    AvisarCero();
    MostrarQ();
    return TRUE;
}

/* Angulo del eje k (0..3 = q1..q4) en grados desde el reposo. */
static boolean LeerQ(uint32 k, float *qGrados)
{
    float p; uint8 id=EJE_ID[k];
    if(!ceroHecho || !GetSafePosition(id,&p)) return FALSE;
    *qGrados=(p-ceroVueltas[k])*360.0f/ratios[id];
    return TRUE;
}

/* ANGULOS: imprime q1..q4 en milesimas de grado. */
static void MostrarQ(void)
{
    uint32 k,len; float q; int w;
    if(!ceroHecho){Print("Sin referencia: primero HOMING.\r\n");return;}
    w=snprintf(output,sizeof(output),"q [mdeg]:"); len=(uint32)w;
    for(k=0U;k<N_EJES;k++) {
        if(LeerQ(k,&q)) w=snprintf(output+len,sizeof(output)-len," q%lu=%ld",(unsigned long)(k+1U),(long)(q*1000.0f));
        else            w=snprintf(output+len,sizeof(output)-len," q%lu=?",(unsigned long)(k+1U));
        if(w>0) len+=(uint32)w;
    }
    (void)snprintf(output+len,sizeof(output)-len,"\r\n"); Print(output);
}

/* ----------------------------------------------------------------------------------------------
 * 6.2 PROTECCION DE CHOQUES
 *     Antes de mover, la NXP simula el camino completo y lo RECHAZA si en algun punto el brazo
 *     o el gripper chocarian. Mientras se mueve, cada 20 ms predice donde estara en 0.25 s y,
 *     si eso choca, DETIENE y SOSTIENE todo.
 *     Modelo (el mismo del gemelo de MATLAB, validado contra el CAD; es conservador):
 *       - Limites de cada eje (Q_MIN / Q_MAX).
 *       - Capsulas en el plano del brazo: tubo 3, carcasa de q4, codo, tubo 4, carcasa del
 *         gripper y dedos, contra el piso, el pedestal y el hombro.
 *       - Eslabon 4 + gripper contra el eslabon 2: los puntos de su silueta se buscan en un
 *         mapa de distancias del eslabon 2 (tablas en cobot_geometria.h).
 *     El eslabon 3 no se revisa contra el gripper: por el desfase lateral nunca se tocan
 *     (revisado en 3D en todo el rango de q4: minimo 17 mm).
 * ---------------------------------------------------------------------------------------------- */

/* Geometria (m). Ver Cobot_4GDL_CLIK_Gemelo.m */
#define GEO_A2        0.41761f
#define GEO_A3        0.38000f
#define GEO_D1        0.17995f
#define GEO_Z_PISO   (-0.074f)
#define GEO_Z_BASE    0.0195f
#define GEO_R_BASE    0.121f
#define GEO_R_HOMBRO  0.0552f
#define GEO_R_HOMBRO_ABAJO 0.113f
#define GEO_Z_CUERPO  0.1247f
#define GEO_R_CUERPO  0.0993f
#define GEO_MARGEN    0.005f
#define GRADO         0.017453292519943f
#define PI_F          3.14159265358979f
#define PASO_CAMINO_MM 3.0f            /* ningun punto del brazo avanza mas de 3 mm entre revisiones */
#define HORIZONTE_S   0.25f            /* el supervisor mira 0.25 s hacia adelante */
#define TOL_LIMITE    1.0f             /* grados de tolerancia en los limites (ruido del encoder) */
#define TOL_PARALELO  1.0f             /* grados: tolerancia de "paralela" */

static const float TH_OFF[N_EJES] = {0.0f, 13.091f, -165.361f, 180.0f};   /* grados */
static const float SIGNO_DH[N_EJES] = {1.0f, 1.0f, -1.0f, 1.0f};

/* Capsulas: {x_ini, x_fin, desfase, radio}. x a lo largo de la pinza desde el eje de q4,
 * desfase hacia "abajo de la pinza". Las tres primeras son del eslabon 3 (ver CapsulasPlano). */
static const float CAP_TUBO4[4]  = {0.0000f, 0.1200f,  0.0000f, 0.0484f};
static const float CAP_PINZA[4]  = {0.0850f, 0.2152f, -0.0212f, 0.0462f};
static const float CAP_DEDOS[4]  = {0.2160f, 0.2966f,  0.0027f, 0.0163f};

typedef struct { float x, y; } Pto;    /* punto del plano del brazo: x = distancia horizontal
                                          al eje de q1, y = altura (z) */

/* seno y coseno sin libm (error < 1e-6) */
static void SenoCoseno(float a, float *s, float *c)
{
    float a2,sn,cs; int cuad;
    while(a> PI_F) a-=2.0f*PI_F;
    while(a<-PI_F) a+=2.0f*PI_F;
    cuad=0;
    if(a> 0.5f*PI_F) {a-=PI_F; cuad=1;}
    else if(a<-0.5f*PI_F) {a+=PI_F; cuad=1;}
    a2=a*a;
    sn=a*(1.0f-a2/6.0f*(1.0f-a2/20.0f*(1.0f-a2/42.0f*(1.0f-a2/72.0f*(1.0f-a2/110.0f)))));
    cs=1.0f-a2/2.0f*(1.0f-a2/12.0f*(1.0f-a2/30.0f*(1.0f-a2/56.0f*(1.0f-a2/90.0f*(1.0f-a2/132.0f)))));
    if(cuad){sn=-sn;cs=-cs;}
    *s=sn; *c=cs;
}

static float Dist2(Pto a, Pto b) { float dx=a.x-b.x, dy=a.y-b.y; return dx*dx+dy*dy; }

/* Distancia^2 de p al segmento a-b */
static float Dist2Segmento(Pto p, Pto a, Pto b)
{
    float abx=b.x-a.x, aby=b.y-a.y, l2=abx*abx+aby*aby, t=0.0f; Pto c;
    if(l2>1e-12f) { t=((p.x-a.x)*abx+(p.y-a.y)*aby)/l2; if(t<0.0f)t=0.0f; if(t>1.0f)t=1.0f; }
    c.x=a.x+t*abx; c.y=a.y+t*aby;
    return Dist2(p,c);
}

/* Revisa una capsula (segmento a-b de radio r) contra piso, pedestal y hombro. */
static const char *RevisarCapsula(Pto a, Pto b, float r, Pto p2)
{
    static const Pto B0={0.0f,GEO_Z_BASE}, B1={0.0f,GEO_Z_CUERPO};
    uint32 i; Pto s; float t, lim;
    for(i=0U;i<25U;i++) {
        t=(float)i/24.0f; s.x=a.x+t*(b.x-a.x); s.y=a.y+t*(b.y-a.y);
        if(s.y-r < GEO_Z_PISO+GEO_MARGEN) return "piso";
        if(Abs(s.x)<=GEO_R_BASE+r && s.y-r < GEO_Z_BASE+GEO_MARGEN) return "pedestal";
        lim = r + ((s.y>=p2.y)?GEO_R_HOMBRO:GEO_R_HOMBRO_ABAJO) + GEO_MARGEN;
        if(Dist2(s,p2) < lim*lim) return "hombro";
        lim = r + GEO_R_CUERPO + GEO_MARGEN;
        if(Dist2Segmento(s,B0,B1) < lim*lim) return "hombro";
    }
    return NULL;
}

/* ---- Caja del robot (agregado 29-nov-2026) ---------------------------------------------
 * Con el brazo montado en el AMR, enfrente de la base esta la caja de MDF con el LiDAR, el paro
 * y las perillas. Se modela como UNA caja prohibida (en 3D, por eso usa q1) que va desde la
 * pared trasera de la caja hasta el frente del robot, todo el ancho, y desde abajo hasta la
 * parte de arriba del LiDAR, con 3 cm de margen.
 * Marco: origen en el eje de q1 a la altura del origen DH (primer motor, 28 cm del suelo),
 * x al frente del robot (q1 = 0 apunta al frente), z hacia arriba. Medidas del 29-nov:
 *   eje de q1 a 18.5 cm del borde trasero del chasis (57 cm de largo), centrado a lo ancho;
 *   pared trasera de la caja a 25.5 cm del borde trasero; chasis 33.5 cm de ancho;
 *   LiDAR: parte de arriba a 33.6 cm del suelo.
 * El desfase lateral del plano del brazo se revisa hacia los dos lados (no se sabe el signo).
 * Tambien se revisa el ESLABON 2 (tubo de abajo), que antes no se revisaba porque nunca se
 * acercaba a nada. En la pose de trabajo el tubo va horizontal: su direccion es la del eslabon
 * DH 2 girada TUBO2_DELTA hacia abajo. Comprobado contra la medicion: en TRABAJO lo mas bajo
 * del brazo sobre la caja da 41.5 cm del suelo (medido: 41.7 cm). */
#define CAJA_X_MIN    0.040f   /* pared trasera de la caja: 7.0 cm adelante del eje - 3 cm  */
#define CAJA_X_MAX    0.415f   /* frente del chasis: 38.5 cm adelante del eje + 3 cm         */
#define CAJA_Y_MAX    0.1975f  /* medio ancho del chasis 16.75 cm + 3 cm                     */
#define CAJA_Z_MAX    0.086f   /* LiDAR 33.6 cm + 3 cm - 28 cm (altura del origen)           */
#define CAJA_LATERAL  0.0755f  /* desfase lateral del plano del brazo (= GEO_LATERAL)        */
#define TUBO2_DELTA   16.709f  /* grados: tubo del eslabon 2 respecto a la linea DH a2       */
#define TUBO2_LARGO   0.400f   /* m: del eje del hombro a la union del codo                  */
#define TUBO2_R       0.045f   /* m: radio efectivo (tubo + pieza blanca de la union)        */

static const char *CajaCapsula(Pto a, Pto b, float r, float c1, float s1)
{
    uint32 i; sint32 sg; float t,x,z,X,Y;
    for(i=0U;i<25U;i++) {
        t=(float)i/24.0f; x=a.x+t*(b.x-a.x); z=a.y+t*(b.y-a.y);
        if(z-r > CAJA_Z_MAX) continue;
        for(sg=-1;sg<=1;sg+=2) {
            X=x*c1-(float)sg*CAJA_LATERAL*s1; Y=x*s1+(float)sg*CAJA_LATERAL*c1;
            if(X>=CAJA_X_MIN-r && X<=CAJA_X_MAX+r && Abs(Y)<=CAJA_Y_MAX+r) return "caja del robot (LiDAR)";
        }
    }
    return NULL;
}

static const char *RevisarCaja(const float q[N_EJES], Pto p2, Pto p3, Pto p4, Pto u4, Pto v4, Pto u34, float c2, float s2)
{
    const float *cap[3]={CAP_TUBO4,CAP_PINZA,CAP_DEDOS};
    float s1,c1,sd,cd; Pto a,b; const char *m; uint32 k;
    SenoCoseno(q[0]*GRADO,&s1,&c1);
    SenoCoseno(TUBO2_DELTA*GRADO,&sd,&cd);
    /* Eslabon 2 (tubo de abajo) */
    b.x=p2.x+TUBO2_LARGO*(c2*cd+s2*sd); b.y=p2.y+TUBO2_LARGO*(s2*cd-c2*sd);
    if((m=CajaCapsula(p2,b,TUBO2_R,c1,s1))!=NULL) return m;
    /* Eslabon 3: tubo, carcasa de q4 y conector del codo (mismas capsulas que RevisarCapsula) */
    if((m=CajaCapsula(p3,p4,0.0191f,c1,s1))!=NULL) return m;
    b.x=p4.x+0.06f*u34.x; b.y=p4.y+0.06f*u34.y;
    if((m=CajaCapsula(p4,b,0.0545f,c1,s1))!=NULL) return m;
    if((m=CajaCapsula(p3,p3,0.0848f,c1,s1))!=NULL) return m;
    /* Eslabon 4 y gripper */
    for(k=0U;k<3U;k++) {
        a.x=p4.x+cap[k][0]*u4.x+cap[k][2]*v4.x; a.y=p4.y+cap[k][0]*u4.y+cap[k][2]*v4.y;
        b.x=p4.x+cap[k][1]*u4.x+cap[k][2]*v4.x; b.y=p4.y+cap[k][1]*u4.y+cap[k][2]*v4.y;
        if((m=CajaCapsula(a,b,cap[k][3],c1,s1))!=NULL) return m;
    }
    return NULL;
}

/* Modelo de choques. q en grados desde el reposo. NULL = postura segura; si no, el motivo. */
static const char *Choque(const float q[N_EJES])
{
    static const char *const MOTIVO_LIM[N_EJES]={"limite de q1","limite de q2","limite de q3","limite de q4"};
    float th2,th3,th4,e2,e3,e4,s2,c2,s3,c3,s4,c4,xs,ys,x2,y2; Pto p2,p3,p4,a,b,u2,v2,u4,v4,u34,w;
    const char *m; uint32 k; sint32 i,j; boolean reposo,enTope3;
    const float *cap[3]={CAP_TUBO4,CAP_PINZA,CAP_DEDOS};

    for(k=0U;k<N_EJES;k++)
        if(q[k]<Q_MIN[k]-TOL_LIMITE || q[k]>Q_MAX[k]+TOL_LIMITE) return MOTIVO_LIM[k];

    /* Puntos del brazo en su plano (igual que puntos_plano del gemelo) */
    th2=(SIGNO_DH[1]*q[1]+TH_OFF[1])*GRADO; th3=(SIGNO_DH[2]*q[2]+TH_OFF[2])*GRADO; th4=(SIGNO_DH[3]*q[3]+TH_OFF[3])*GRADO;
    e2=-th2; e3=e2-th3; e4=e3-th4;
    SenoCoseno(e2,&s2,&c2); SenoCoseno(e3,&s3,&c3); SenoCoseno(e4,&s4,&c4);
    p2.x=0.0f; p2.y=GEO_D1;
    p3.x=p2.x+GEO_A2*c2; p3.y=p2.y+GEO_A2*s2;
    p4.x=p3.x+GEO_A3*c3; p4.y=p3.y+GEO_A3*s3;
    u2.x=c2; u2.y=s2;  v2.x=s2; v2.y=-c2;           /* eje x2 / y2 del eslabon 2 */
    u4.x=c4; u4.y=s4;  v4.x=s4; v4.y=-c4;           /* a lo largo / "abajo" de la pinza */
    u34.x=-c3; u34.y=-s3;                           /* de la muneca hacia el codo */

    /* Caja del robot (LiDAR, paro, perillas): se revisa SIEMPRE, tambien en reposo. */
    if((m=RevisarCaja(q,p2,p3,p4,u4,v4,u34,c2,s2))!=NULL) return m;

    /* Excepciones por los topes (el modelo marca como choque el contacto con los topes, que es
     * intencional; revisado en 3D):
     *  - reposo: brazo apoyado (|q2| < 2, q3 > -1) y muneca entre -195 y +10: no se revisan las
     *    capsulas (en 3D la pinza gira libre ahi: minimo 11 mm al hombro). Fuera de ese rango, o
     *    contra el eslabon 2 (+15 o mas), el mapa del eslabon 2 si lo detecta.
     *  - eslabon 3 sobre su tope (q3 > -1) y q2 > -60: el eslabon 3 se mueve pegado al 2 y su
     *    distancia al hombro no cambia; no se revisan sus capsulas (si las del eslabon 4/gripper).
     *  El mapa del eslabon 2 sigue activo siempre. */
    reposo=(boolean)(Abs(q[1])<2.0f && q[2]>-1.0f && q[3]>-195.0f && q[3]<10.0f);
    enTope3=(boolean)(q[2]>-1.0f && q[1]>-60.0f);

    if(!reposo) {
        if(!enTope3) {
            /* Eslabon 3: tubo, carcasa de q4 y conector del codo */
            if((m=RevisarCapsula(p3,p4,0.0191f,p2))!=NULL) return m;
            b.x=p4.x+0.06f*u34.x; b.y=p4.y+0.06f*u34.y;
            if((m=RevisarCapsula(p4,b,0.0545f,p2))!=NULL) return m;
            if((m=RevisarCapsula(p3,p3,0.0848f,p2))!=NULL) return m;
        }
        /* Eslabon 4 y gripper */
        for(k=0U;k<3U;k++) {
            a.x=p4.x+cap[k][0]*u4.x+cap[k][2]*v4.x; a.y=p4.y+cap[k][0]*u4.y+cap[k][2]*v4.y;
            b.x=p4.x+cap[k][1]*u4.x+cap[k][2]*v4.x; b.y=p4.y+cap[k][1]*u4.y+cap[k][2]*v4.y;
            if((m=RevisarCapsula(a,b,cap[k][3],p2))!=NULL) return m;
        }
    }

    /* Eslabon 4 + gripper contra el eslabon 2: cada punto de la silueta se pasa al marco DH 2
     * y se busca su distancia en el mapa. Fuera del mapa = lejos del eslabon 2.
     * Atajo: si la muneca esta mas lejos del mapa que el punto mas lejano de la silueta, no
     * hace falta revisar punto por punto. */
    w.x=p4.x-p3.x; w.y=p4.y-p3.y;
    x2=w.x*u2.x+w.y*u2.y; y2=w.x*v2.x+w.y*v2.y;
    xs=(x2<CAMPO_X0)?(CAMPO_X0-x2):((x2>CAMPO_X0+CAMPO_PASO*(float)(CAMPO_NX-1U))?(x2-CAMPO_X0-CAMPO_PASO*(float)(CAMPO_NX-1U)):0.0f);
    ys=(y2<CAMPO_Y0)?(CAMPO_Y0-y2):((y2>CAMPO_Y0+CAMPO_PASO*(float)(CAMPO_NY-1U))?(y2-CAMPO_Y0-CAMPO_PASO*(float)(CAMPO_NY-1U)):0.0f);
    if(xs*xs+ys*ys > SIL_L4_RMAX*SIL_L4_RMAX) return NULL;
    for(k=0U;k<SIL_L4_N;k++) {
        xs=(float)SIL_L4[k][0]*1e-4f; ys=(float)SIL_L4[k][1]*1e-4f;
        w.x=p4.x+xs*u4.x+ys*v4.x-p3.x; w.y=p4.y+xs*u4.y+ys*v4.y-p3.y;
        x2=w.x*u2.x+w.y*u2.y; y2=w.x*v2.x+w.y*v2.y;
        i=(sint32)((x2-CAMPO_X0)*(1.0f/CAMPO_PASO)+0.5f); j=(sint32)((y2-CAMPO_Y0)*(1.0f/CAMPO_PASO)+0.5f);
        if(x2<CAMPO_X0 || y2<CAMPO_Y0 || i>=(sint32)CAMPO_NX || j>=(sint32)CAMPO_NY) continue;
        if(CAMPO_L2[(uint32)i*CAMPO_NY+(uint32)j] < CAMPO_UMBRAL_MM) return "eslabon 2";
    }
    return NULL;
}

/* 2-dic: la revision de un camino largo tardaba hasta 1.5 s sin atender la consola ni los botones
 * (medido: 1.47 s antes de un giro de codo de 277 grados). Ahora cada 5 ms se llama a Service():
 * '!', SW2, el watchdog y la gravedad siguen funcionando. Si se pide paro, la revision devuelve
 * MOTIVO_PARO y el movimiento no se hace. (Solo se llama con busy = TRUE: la consola no acepta
 * comandos nuevos, solo PARAR / PARO / '!'.) */
static const char *const MOTIVO_PARO = "paro";
static uint32 revUltServicio=0U;
static boolean RevisionAtender(void)
{
    if((uint32)(Millis()-revUltServicio)>=5U) { revUltServicio=Millis(); Service(); }
    return abortRequested;
}

/* Revisa el camino recto (en angulos) de q0 a q1: ningun punto avanza mas de 3 mm entre revisiones.
 * Devuelve NULL si todo es seguro; si no, el motivo y en qChoque la primera postura mala. */
static const char *RevisarCamino(const float q0[N_EJES], const float q1[N_EJES], float qChoque[N_EJES])
{
    float desp, q[N_EJES], t; uint32 k,i,n; const char *m;
    /* Cuanto avanza el punto mas lejano (mm): brazo de palanca desde q2 1.10 m, q3 0.70 m,
     * q4 0.31 m. q1 no cambia nada del modelo (piso y pedestal son simetricos). */
    desp=(Abs(q1[1]-q0[1])*1.10f+Abs(q1[2]-q0[2])*0.70f+Abs(q1[3]-q0[3])*0.31f)*GRADO*1000.0f;
    /* 29-nov: con la caja del robot, q1 SI importa (la caja no es simetrica alrededor de q1). */
    desp+=Abs(q1[0]-q0[0])*1.10f*GRADO*1000.0f;
    n=(uint32)(desp/PASO_CAMINO_MM)+1U;
    revUltServicio=Millis();
    for(i=0U;i<=n;i++) {
        /* 29-nov: un camino largo (p. ej. 180 grados de q3) tarda cientos de ms en revisarse.
         * La interrupcion del CAN marca cada mensaje con appMs, y appMs solo avanza cuando se
         * llama a Millis(): sin esta linea, al terminar la revision TODOS los encoders parecian
         * viejos -> "sin encoder fresco", [ALERTA] retencion NO verificada y referencia borrada. */
        (void)Millis();
        if(RevisionAtender()) return MOTIVO_PARO;          /* 2-dic: paro atendido mientras revisa */
        t=(float)i/(float)n;
        for(k=0U;k<N_EJES;k++) q[k]=q0[k]+t*(q1[k]-q0[k]);
        if((m=Choque(q))!=NULL) { for(k=0U;k<N_EJES;k++) qChoque[k]=q[k]; return m; }
    }
    return NULL;
}

/* 2-dic: revisa el camino REAL del plan (cada eje con su trapecio; J4 esclavo), muestreado en el
 * tiempo. Paso: el de RevisarCamino multiplicado por cuanto mas rapido que el promedio puede ir
 * algun eje (v * T / d), asi ningun punto avanza mas de ~3 mm entre revisiones. */
static const char *RevisarPlan(const float q0[N_EJES], const PlanMov *p, float qChoque[N_EJES])
{
    float vel=0.0f, v, q[N_EJES]; uint32 i,k,n; const char *m;
    static const float PALANCA[N_EJES]={1.10f,1.10f,0.70f,0.31f};   /* m, como en RevisarCamino */
    /* 2-dic (rev NUC): el paso se calcula con la VELOCIDAD maxima de la punta (suma de palanca *
     * velocidad de cada eje) por la duracion: ningun punto avanza mas de ~3 mm entre revisiones.
     * Antes se usaba v*T/d por eje: con un eje de recorrido minimo (q1 = 0.096 grados a la pose A)
     * subido a velMin, el factor salia ~300 y la revision tardaba MAS DE 2 MINUTOS antes de mover. */
    for(i=0U;i<p->n;i++) {
        if(p->junta[i]<0) continue;
        v=((sint32)i==p->iEsc)?PlanVelMaxEsclavo(p):p->v[i];
        vel+=v*PALANCA[p->junta[i]]*GRADO*1000.0f;      /* mm/s */
    }
    n=(uint32)(vel*p->T/PASO_CAMINO_MM)+1U;
    revUltServicio=Millis();
    for(i=0U;i<=n;i++) {
        (void)Millis();
        if(RevisionAtender()) return MOTIVO_PARO;
        PlanEval(p,p->T*(float)i/(float)n,planDq,planDv);
        for(k=0U;k<N_EJES;k++) q[k]=q0[k];
        for(k=0U;k<p->n;k++) if(p->junta[k]>=0) q[p->junta[k]]+=planDq[k];
        if((m=Choque(q))!=NULL) { for(k=0U;k<N_EJES;k++) qChoque[k]=q[k]; return m; }
    }
    return NULL;
}

static void ReportarChoque(const char *prefijo, const char *motivo, const float q[N_EJES])
{
    snprintf(output,sizeof(output),"%s chocaria con: %s en q = (%ld, %ld, %ld, %ld) grados\r\n",
             prefijo,motivo,(long)q[0],(long)q[1],(long)q[2],(long)q[3]);
    Print(output);
}

/* Decide si se permite un movimiento relativo de los motores ids[] (grados de salida).
 * Motores que no son del brazo (ID fuera de 1..4) no se revisan. */
static boolean PermitirMovimiento(const uint8 *ids, const float *deg, uint32 count)
{
    float q0[N_EJES], q1[N_EJES], qc[N_EJES]; uint32 i,k; boolean brazo=FALSE; const char *m;
    destinoActivo=FALSE;
    for(i=0U;i<count;i++) if(ids[i]>=1U && ids[i]<=N_EJES) brazo=TRUE;
    if(!brazo) return TRUE;
    if(!protegido) { Print("[LIBRE] Proteccion de choques APAGADA: el movimiento NO se revisa.\r\n"); return TRUE; }
    if(!ceroHecho) {
        Print("[CHOQUE] Sin cero no se sabe donde esta el brazo: primero HOMING (o LIBRE CONFIRMAR).\r\n");
        return FALSE;
    }
    for(k=0U;k<N_EJES;k++) {
        if(!LeerQ(k,&q0[k])) { Print("[CHOQUE] Sin encoder reciente de algun eje. No se mueve.\r\n"); return FALSE; }
        q1[k]=q0[k];
    }
    for(i=0U;i<count;i++) if(ids[i]>=1U && ids[i]<=N_EJES) q1[ids[i]-1U]+=deg[i];
    /* Pinza paralela (seccion 6.3): el destino debe quedar paralelo y, si ya lo esta, el camino
     * tambien (en linea recta eso pasa si q4 cambia lo mismo que q3 - q2). Excepciones: ir al
     * reposo, salir del reposo y PREPARAR/REPOSO (transferencia). */
    if(paralelo && !transferencia && !EsPostura(q1,Q_REPOSO,2.0f) && !EsPostura(q0,Q_REPOSO,2.0f)) {
        if(Abs(Phi(q1))>TOL_PARALELO) {
            snprintf(output,sizeof(output),"[PARALELO] Rechazado: la pinza quedaria inclinada %ld grados.\r\n",(long)Phi(q1));
            Print(output); return FALSE;
        }
        /* phi es lineal en los angulos: si cambia poco "sin envolver", todo el camino queda
         * entre phi inicial y final. Un cambio de rama se ve como ~360 grados. */
        if(Abs(Phi(q0))<=2.0f && Abs((q1[1]-q0[1])-(q1[2]-q0[2])+(q1[3]-q0[3]))>3.0f) {
            Print("[PARALELO] Rechazado: en el camino la muneca tendria que dar la vuelta (cambio de rama).\r\n"
                  "           Para cambiar de rama usar PREPARAR o REPOSO.\r\n");
            return FALSE;
        }
    }
    m=(planChoques!=NULL)?RevisarPlan(q0,planChoques,qc):RevisarCamino(q0,q1,qc);   /* 2-dic: camino real */
    if(m==MOTIVO_PARO) { Print("[MOVE] PARO: movimiento cancelado, ejes sostenidos.\r\n"); return FALSE; }
    if(m!=NULL) {
        ReportarChoque("[CHOQUE] Movimiento rechazado:",m,qc);
        if(EsPostura(q0,Q_REPOSO,2.0f)) Print("         Desde el reposo, usar TRABAJO.\r\n");
        return FALSE;
    }
    for(k=0U;k<N_EJES;k++) qDestino[k]=q1[k];
    destinoActivo=TRUE;                       /* el supervisor no mira mas alla del destino */
    return TRUE;
}

/* Supervisor (cada 20 ms desde Tarea50Hz): si el brazo se mueve y en HORIZONTE_S llegaria a
 * una postura con choque, detiene y sostiene todo. Respaldo de PermitirMovimiento. */
static void SupervisarChoques(void)
{
    float q[N_EJES], qp[N_EJES], qc[N_EJES], v; uint32 k; boolean moviendo=FALSE; NodeRecord n; const char *m;
    if(!protegido || !ceroHecho || homingActivo) return;
    for(k=0U;k<N_EJES;k++) {
        if(!LeerQ(k,&q[k])) return;
        Snapshot(EJE_ID[k],&n);
        v=FloatOf(n.velBits)*360.0f/ratios[EJE_ID[k]];       /* grados/s del eslabon */
        if(Abs(v)>1.0f) moviendo=TRUE;
        qp[k]=q[k]+v*HORIZONTE_S;
        if(destinoActivo) {                   /* no predecir mas alla del destino ordenado */
            if(v>0.0f && qp[k]>qDestino[k]) qp[k]=(qDestino[k]>q[k])?qDestino[k]:q[k];
            if(v<0.0f && qp[k]<qDestino[k]) qp[k]=(qDestino[k]<q[k])?qDestino[k]:q[k];
        }
    }
    if(!moviendo) return;
    m=NULL;
    for(k=1U;k<=3U && m==NULL;k++) {          /* 3 posturas hacia adelante (rapido: cada 20 ms) */
        float t=(float)k/3.0f, qq[N_EJES]; uint32 j;
        for(j=0U;j<N_EJES;j++) qq[j]=q[j]+t*(qp[j]-q[j]);
        m=Choque(qq); if(m!=NULL) for(j=0U;j<N_EJES;j++) qc[j]=qq[j];
    }
    if(m!=NULL) {
        abortRequested=TRUE;
        StopMotion(TRUE);
        ReportarChoque("\r\n[CHOQUE] PARO AUTOMATICO: el brazo",m,qc);
    }
}

/* CHOQUES: estado de la proteccion y revision de la postura actual. */
static void MostrarChoques(void)
{
    float q[N_EJES]; uint32 k; const char *m;
    Print(protegido?"Proteccion de choques: ENCENDIDA\r\n":"Proteccion de choques: APAGADA (LIBRE)\r\n");
    if(!ceroHecho){Print("Sin referencia: no se puede revisar la postura. Usar HOMING.\r\n");return;}
    for(k=0U;k<N_EJES;k++) if(!LeerQ(k,&q[k])){Print("Sin encoder reciente.\r\n");return;}
    m=Choque(q);
    if(m==NULL) Print("Postura actual: libre de choques.\r\n");
    else ReportarChoque("Postura actual: la revision dice que",m,q);
}

/* ----------------------------------------------------------------------------------------------
 * 6.3 CINEMATICA Y PINZA PARALELA AL PISO
 *     Misma cinematica que Cobot_4GDL_CLIK_Gemelo.m (tabla DH del CAD, a4 = 0.280 m al centro
 *     de los dedos). Con la pinza paralela al piso (phi = 0) la muneca NO es libre:
 *         q4 = q3 - q2 - 27.73   (+-360 para quedar dentro de +-175)
 *     y como esa relacion es una recta, un movimiento en linea recta (en angulos) entre dos
 *     posturas paralelas de la misma "rama" de la muneca mantiene la pinza paralela TODO el
 *     camino (MoveSet mueve los 4 ejes sincronizados).
 *
 *     q4 va de -300 a 60 grados, asi la muneca alcanza a compensar todo el camino de TRABAJO
 *     (codo abajo) a LISTA (codo arriba): la pinza va paralela SIEMPRE. Unica excepcion: salir
 *     del reposo, donde esta apoyada en sus topes (inclinada -27.7) y llega paralela a TRABAJO.
 *     Revisar que los cables del servo de la pinza permitan ese giro de la muneca.
 * ---------------------------------------------------------------------------------------------- */

#define GEO_A4        0.28000f         /* eje de q4 -> centro de los dedos (TCP) */
#define GEO_LATERAL   0.07550f         /* desfase lateral del plano del brazo */
#define SUMA_OFF      27.73f           /* TH_OFF[1] + TH_OFF[2] + TH_OFF[3] (con sus signos) */


static float Raiz(float x)                 /* raiz cuadrada sin libm */
{
    float g; uint32 i;
    if(x<=0.0f) return 0.0f;
    g=(x>1.0f)?x:1.0f;
    for(i=0U;i<40U;i++) g=0.5f*(g+x/g);
    return g;
}

static float Atan(float z)                 /* arcotangente sin libm (error < 1e-6) */
{
    float s=1.0f,z2,r; boolean inv=FALSE;
    if(z<0.0f){z=-z;s=-1.0f;}
    if(z>1.0f){z=1.0f/z;inv=TRUE;}
    z=z/(1.0f+Raiz(1.0f+z*z));             /* dos medias: |z| <= tan(pi/16) */
    z=z/(1.0f+Raiz(1.0f+z*z));
    z2=z*z;
    r=4.0f*z*(1.0f-z2*(1.0f/3.0f-z2*(1.0f/5.0f-z2*(1.0f/7.0f-z2*(1.0f/9.0f)))));
    if(inv) r=0.5f*PI_F-r;
    return s*r;
}

static float Atan2(float y, float x)
{
    if(x>0.0f) return Atan(y/x);
    if(x<0.0f) return (y>=0.0f)?Atan(y/x)+PI_F:Atan(y/x)-PI_F;
    return (y>0.0f)?0.5f*PI_F:((y<0.0f)?-0.5f*PI_F:0.0f);
}

static float Envolver180(float a)          /* grados a (-180, 180] */
{
    while(a> 180.0f) a-=360.0f;
    while(a<=-180.0f) a+=360.0f;
    return a;
}

/* Inclinacion de la pinza respecto al piso [grados]: 0 = paralela, -90 = hacia abajo. */
static float Phi(const float q[N_EJES])
{
    return Envolver180(-(q[1]-q[2]+q[3]+SUMA_OFF));
}

/* q4 que deja la pinza paralela, en la rama mas cercana a q4ref. FALSE si no cabe en +-175. */
static boolean MunecaParalela(float q2, float q3, float q4ref, float *q4)
{
    float base=q3-q2-SUMA_OFF, c, mejor=0.0f, dmin=1e9f; sint32 k; boolean hay=FALSE;
    for(k=-2;k<=2;k++) {
        c=base+360.0f*(float)k;
        if(c<Q_MIN[3] || c>Q_MAX[3]) continue;
        if(Abs(c-q4ref)<dmin){dmin=Abs(c-q4ref);mejor=c;hay=TRUE;}
    }
    if(hay) *q4=mejor;
    return hay;
}

/* Cinematica directa: posicion del TCP (centro de los dedos) en el marco base [m]. */
static void Directa(const float q[N_EJES], float tcp[3])
{
    float th2,th3,th4,e2,e3,e4,s1,c1,s2,c2,s3,c3,s4,c4,r;
    th2=(SIGNO_DH[1]*q[1]+TH_OFF[1])*GRADO; th3=(SIGNO_DH[2]*q[2]+TH_OFF[2])*GRADO; th4=(SIGNO_DH[3]*q[3]+TH_OFF[3])*GRADO;
    e2=-th2; e3=e2-th3; e4=e3-th4;
    SenoCoseno(q[0]*GRADO,&s1,&c1); SenoCoseno(e2,&s2,&c2); SenoCoseno(e3,&s3,&c3); SenoCoseno(e4,&s4,&c4);
    r=GEO_A2*c2+GEO_A3*c3+GEO_A4*c4;                       /* distancia horizontal en el plano */
    tcp[0]=r*c1+GEO_LATERAL*s1;
    tcp[1]=r*s1-GEO_LATERAL*c1;
    tcp[2]=GEO_D1+GEO_A2*s2+GEO_A3*s3+GEO_A4*s4;
}

/* Cinematica inversa con la pinza PARALELA. p = TCP en el marco base [m].
 * Prueba codo arriba y codo abajo; se queda con la solucion dentro de limites, sin choque en
 * la postura final y mas cercana a qAct. FALSE si ninguna sirve. */
static boolean Inversa(const float p[3], const float qAct[N_EJES], float qSol[N_EJES])
{
    float rr,r,wx,wy,c,b,sb,cb,e2,q[N_EJES],d,dmin=1e9f; sint32 sgn; uint32 k; boolean hay=FALSE;
    rr=p[0]*p[0]+p[1]*p[1]-GEO_LATERAL*GEO_LATERAL;
    if(rr<=0.0f) return FALSE;
    r=Raiz(rr);
    q[0]=(Atan2(p[1],p[0])+Atan2(GEO_LATERAL,r))/GRADO;
    wx=r-GEO_A4; wy=p[2]-GEO_D1;                           /* eje de q4 (pinza horizontal) */
    c=(wx*wx+wy*wy-GEO_A2*GEO_A2-GEO_A3*GEO_A3)/(2.0f*GEO_A2*GEO_A3);
    if(c>1.0f || c<-1.0f) return FALSE;                    /* fuera de alcance */
    for(sgn=-1;sgn<=1;sgn+=2) {
        b=(float)sgn*Atan2(Raiz(1.0f-c*c),c);              /* angulo relativo del codo */
        SenoCoseno(b,&sb,&cb);
        e2=Atan2(wy,wx)-Atan2(GEO_A3*sb,GEO_A2+GEO_A3*cb);
        q[1]=Envolver180(-e2/GRADO-TH_OFF[1]);
        if(q[1]>Q_MAX[1]) q[1]-=360.0f;
        q[2]=Envolver180(b/GRADO+TH_OFF[2]);               /* q3 = -(th3 - off3), th3 = -b */
        if(q[2]>Q_MAX[2]) q[2]-=360.0f;
        if(q[2]<Q_MIN[2]) q[2]+=360.0f;
        if(!MunecaParalela(q[1],q[2],qAct[3],&q[3])) continue;
        if(Choque(q)!=NULL) continue;
        d=0.0f; for(k=0U;k<N_EJES;k++) if(Abs(q[k]-qAct[k])>d) d=Abs(q[k]-qAct[k]);
        if(d<dmin){dmin=d;hay=TRUE;for(k=0U;k<N_EJES;k++) qSol[k]=q[k];}
    }
    return hay;
}

/* Lleva el brazo a qObj (grados absolutos desde el reposo) en linea recta. */
static boolean MoverA(const float qObj[N_EJES])
{
    float q[N_EJES], d[N_EJES]; uint8 ids[N_EJES]; uint32 k,n=0U;
    if(!ceroHecho){Print("Sin referencia: primero HOMING.\r\n");return FALSE;}
    if(ceroProvisional){Print("Referencia PROVISIONAL: termina el HOMING antes de mover el brazo.\r\n");return FALSE;}
    for(k=0U;k<N_EJES;k++) {
        if(!LeerQ(k,&q[k])){Print("Sin encoder reciente.\r\n");return FALSE;}
        if(Abs(qObj[k]-q[k])>0.05f){ids[n]=EJE_ID[k];d[n]=qObj[k]-q[k];n++;}
    }
    if(n==0U){Print("El brazo ya esta ahi.\r\n");return TRUE;}
    return MoveSet(ids,d,n);
}

static boolean EsPostura(const float q[N_EJES], const float ref[N_EJES], float tol)
{
    uint32 k; for(k=0U;k<N_EJES;k++) if(Abs(q[k]-ref[k])>tol) return FALSE; return TRUE;
}
static boolean RamaLista(const float q[N_EJES]) { return (boolean)(q[2]-q[1] < -152.0f); }   /* codo arriba */

/* TRABAJO: del reposo a la pose de trabajo (pinza paralela, codo abajo). */
static void IrTrabajo(void)
{
    float q[N_EJES]; uint32 k;
    for(k=0U;k<N_EJES;k++) if(!LeerQ(k,&q[k])){Print("Sin referencia o sin encoder: primero HOMING.\r\n");return;}
    (void)MoverA(Q_TRABAJO);
}

/* PREPARAR: de TRABAJO a LISTA (codo arriba), con la pinza paralela todo el camino. */
static void Preparar(void)
{
    float q[N_EJES]; uint32 k;
    for(k=0U;k<N_EJES;k++) if(!LeerQ(k,&q[k])){Print("Sin referencia o sin encoder: primero HOMING.\r\n");return;}
    (void)q;
    /* 1-dic: DESACTIVADO. El cambio a LISTA gira el codo ~310 grados y baja mucho el brazo, por
     * zonas que solo conoce la NUC. Los movimientos los planea la NUC (q / xyz). */
    Print("PREPARAR desactivado: el cambio a LISTA baja el brazo por zonas que solo revisa la NUC. Usar Q o XYZ.\r\n");
}

/* REPOSO: regresa al reposo por LISTA -> TRABAJO -> reposo. */
static void IrReposo(void)
{
    float q[N_EJES]; uint32 k;
    for(k=0U;k<N_EJES;k++) if(!LeerQ(k,&q[k])){Print("Sin cero o sin encoder.\r\n");return;}
    if(RamaLista(q)) {
        if(!MoverA(Q_LISTA)) return;
        if(!MoverA(Q_TRABAJO)) return;                           /* pinza paralela todo el camino */
    } else if(!EsPostura(q,Q_TRABAJO,1.0f)) { if(!MoverA(Q_TRABAJO)) return; }
    (void)MoverA(Q_REPOSO);
}

/* Q <q1> <q2> <q3>: angulos absolutos; q4 lo calcula la NXP para dejar la pinza paralela. */
static void IrAngulos(float q1, float q2, float q3)
{
    float q[N_EJES], o[N_EJES]; uint32 k;
    for(k=0U;k<N_EJES;k++) if(!LeerQ(k,&q[k])){Print("Sin referencia o sin encoder: primero HOMING.\r\n");return;}
    o[0]=q1; o[1]=q2; o[2]=q3;
    if(!MunecaParalela(q2,q3,q[3],&o[3])){Print("Con esos angulos la muneca no alcanza a dejar la pinza paralela.\r\n");return;}
    (void)MoverA(o);
}

/* XYZ <x> <y> <z> [mm]: lleva el centro de los dedos a ese punto con la pinza paralela. */
static void IrXYZ(float x, float y, float z)
{
    float q[N_EJES], o[N_EJES], p[3]; uint32 k;
    for(k=0U;k<N_EJES;k++) if(!LeerQ(k,&q[k])){Print("Sin referencia o sin encoder: primero HOMING.\r\n");return;}
    p[0]=x*0.001f; p[1]=y*0.001f; p[2]=z*0.001f;
    if(!Inversa(p,q,o)){Print("[XYZ] Punto fuera de alcance, fuera de limites o con choque (pinza paralela).\r\n");return;}
    snprintf(output,sizeof(output),"[XYZ] q = (%ld, %ld, %ld, %ld) mdeg\r\n",
             (long)(o[0]*1000.0f),(long)(o[1]*1000.0f),(long)(o[2]*1000.0f),(long)(o[3]*1000.0f));
    Print(output);
    (void)MoverA(o);
}

/* DONDE: angulos, posicion del TCP e inclinacion de la pinza. */
static void Donde(void)
{
    float q[N_EJES], p[3]; uint32 k;
    for(k=0U;k<N_EJES;k++) if(!LeerQ(k,&q[k])){Print("Sin referencia o sin encoder: primero HOMING.\r\n");return;}
    Directa(q,p);
    snprintf(output,sizeof(output),"q = (%ld, %ld, %ld, %ld) mdeg | TCP = (%ld, %ld, %ld) mm | pinza %ld.%01ld grados%s\r\n",
             (long)(q[0]*1000.0f),(long)(q[1]*1000.0f),(long)(q[2]*1000.0f),(long)(q[3]*1000.0f),
             (long)(p[0]*1000.0f),(long)(p[1]*1000.0f),(long)(p[2]*1000.0f),
             (long)Phi(q),(long)(Abs(Phi(q)*10.0f))%10L,
             (Abs(Phi(q))<=TOL_PARALELO)?" (paralela)":"");
    Print(output);
}

/* En modo paralelo la NXP calcula q4 sola en MULTI/MOVER: con el destino de q1..q3 busca el q4
 * que deja la pinza paralela (corrige tambien si ya estaba un poco inclinada). Si se pide q4 a
 * mano se ignora ese valor y solo se nivela la pinza. */
static boolean AjustarMuneca(uint8 *ids, float *deg, uint32 *count)
{
    uint32 i,n=0U,k; float q[N_EJES],q4n,d; boolean pidioQ4=FALSE;
    if(!paralelo) return TRUE;
    for(i=0U;i<*count;i++) {                      /* quitar q4 de la lista (lo calcula la NXP) */
        if(ids[i]==EJE_ID[3]) { pidioQ4=TRUE; continue; }
        ids[n]=ids[i]; deg[n]=deg[i]; n++;
    }
    *count=n;
    if(pidioQ4) Print("[PARALELO] q4 lo calcula la NXP: se ignora el valor y solo se nivela la pinza.\r\n");
    if(!ceroHecho) {                              /* sin cero: solo compensar q2/q3 */
        float d2=0.0f,d3=0.0f;
        for(i=0U;i<n;i++){ if(ids[i]==EJE_ID[1]) d2=deg[i]; if(ids[i]==EJE_ID[2]) d3=deg[i]; }
        if(d3-d2!=0.0f) { ids[*count]=EJE_ID[3]; deg[*count]=d3-d2; (*count)++; }
        return (boolean)(*count>0U);
    }
    for(k=0U;k<N_EJES;k++) if(!LeerQ(k,&q[k])) { Print("[PARALELO] Sin encoder reciente.\r\n"); return FALSE; }
    for(i=0U;i<n;i++) for(k=0U;k<3U;k++) if(ids[i]==EJE_ID[k]) q[k]+=deg[i];
    if(!MunecaParalela(q[1],q[2],q[3],&q4n)) {
        Print("[PARALELO] Rechazado: en ese destino la pinza no puede quedar paralela (limite de q4).\r\n");
        return FALSE;
    }
    d=q4n-q[3];
    if(Abs(d)>0.05f) { ids[*count]=EJE_ID[3]; deg[*count]=d; (*count)++; }
    if(*count==0U) { Print("[PARALELO] La pinza ya esta paralela.\r\n"); return FALSE; }
    return TRUE;
}

/* ----------------------------------------------------------------------------------------------
 * 6.4 HOMING CON SENSORES HALL (KY-003)
 *     Los imanes marcan la POSE DE TRABAJO: J1 al frente, J2 con el eslabon 2 paralelo al piso,
 *     J3 con el eslabon 3 paralelo al piso y J4 con la pinza paralela al piso. El homing mueve
 *     UNA articulacion a la vez (J4 -> J3 -> J2 -> J1):
 *       A. Sostiene los 4 motores (aunque se hayan SOLTADO) y DESCARTA la referencia anterior:
 *          el brazo pudo moverse a mano, asi que no se usa ninguna pose vieja ni supuesta.
 *          Mientras dura el homing NO se revisan choques (la pose es desconocida); la seguridad
 *          es: una articulacion a la vez, despacio, maximo 45 grados por sentido, deteccion de
 *          atoramiento (tope u obstaculo) y el paro siempre activo.
 *       B. Si el sensor ya esta prendido, sale despacio hacia positivo y vuelve a entrar.
 *       C. Busca hacia NEGATIVO (max 45 grados) y se detiene en cuanto el sensor se prende.
 *       D. Si no lo encontro (o se atoro), busca hacia POSITIVO hasta 45 grados mas alla de
 *          donde empezo; al encontrarlo lo cruza y regresa despacio para tomar el MISMO borde
 *          (el que se ve llegando hacia negativo).
 *       E. Ese punto es la pose de trabajo de la articulacion (offset de software):
 *              ceroVueltas = posicion - q_trabajo * reductor / 360
 *     Si falla: HOMING NO POSIBLE, la articulacion queda sostenida y el brazo queda SIN
 *     referencia (no se puede mover con cinematica hasta repetir el homing).
 *     Sensores: polling cada 10 ms, antirrebote de 30 ms.
 * ---------------------------------------------------------------------------------------------- */

/* ---- Pines de los sensores (los que ya funcionaron en la prueba) ---- */
#define HALL_MUESTREO_MS   10U
#define HALL_ANTIRREBOTE   3U                 /* lecturas iguales seguidas = 30 ms */
static Siul2_Dio_Ip_GpioType *const HALL_PUERTO[N_EJES] = {PTD_L_HALF, PTD_L_HALF, PTC_L_HALF, PTA_L_HALF};
static const uint8 HALL_PIN[N_EJES]        = {2U, 3U, 11U, 3U};   /* J1 PTD2, J2 PTD3, J3 PTC11, J4 PTA3 */
static const uint8 HALL_ACTIVO_BAJO[N_EJES] = {1U, 1U, 1U, 1U};   /* KY-003: 0 = iman detectado */

/* ---- Parametros del homing por articulacion ----
 *   dir          : -1 = busca hacia negativo (todas).
 *   velBusqueda  : grados/s al buscar el iman.                      (5)
 *   velFina      : grados/s al salir del iman y volver a entrar.    (2)
 *   recorridoMax : grados maximos que busca en cada sentido.        (45)
 *   salidaMax    : grados maximos para salir del iman / volver.     (15)
 *   tiempoMax    : segundos maximos por tramo.
 *   ajuste       : grados a sumar si al terminar la articulacion queda un poco desviada de la
 *                  pose de trabajo (por como quedo pegado el iman). Empieza en 0. */
typedef struct {
    sint8 dir;
    float velBusqueda, velFina, recorridoMax, salidaMax, tiempoMax, ajuste;
} CalHall;

static const CalHall CAL_HALL[N_EJES] = {
    /* dir velBusq velFina recorrido salida tiempo  ajuste */
    {  -1,  5.0f,   2.0f,   45.0f,    15.0f,  30.0f,  0.0f },   /* J1 base   (frente)            */
    {  -1,  5.0f,   2.0f,   45.0f,    15.0f,  30.0f,  0.0f },   /* J2 hombro (eslabon 2 paralelo) */
    {  -1,  5.0f,   2.0f,   45.0f,    15.0f,  30.0f,  0.0f },   /* J3 codo   (eslabon 3 paralelo) */
    {  -1,  5.0f,   2.0f,   45.0f,    15.0f,  30.0f,  0.0f },   /* J4 muneca (pinza paralela)     */
};
#define HALL_TOL_REF       10.0f    /* grados: si el iman aparece mas lejos que esto de donde se
                                       esperaba, avisa que el brazo no arranco en reposo */
#define HALL_RAMPA_MS      500U     /* rampa de velocidad: de 0 a la velocidad pedida en 0.5 s */
#define HALL_ATASCO_INICIO 3000U    /* no revisa atoramiento los primeros 3 s (el motor arranca lento) */
#define HALL_ATASCO_MS     2000U    /* ventana de revision: 2 s                                    */
#define HALL_ATASCO_FRAC   0.10f    /* atorado si en la ventana avanzo menos del 10% de lo pedido   */
#define PROBAR_MAX_GRADOS  5.0f     /* PROBAR: movimiento corto maximo */

static uint8 HallCrudo(uint32 k) { return (uint8)Siul2_Dio_Ip_ReadPin(HALL_PUERTO[k],HALL_PIN[k]); }
static boolean HallDetecta(uint32 k, uint8 crudo) { return (boolean)(HALL_ACTIVO_BAJO[k] ? (crudo==0U) : (crudo!=0U)); }

/* Polling cada 10 ms (desde Service) con antirrebote de 3 lecturas. */
static void MuestrearHall(void)
{
    uint32 k, ahora=Millis(); uint8 c; float q;
    if(hallListo && (uint32)(ahora-hallUltimo)<HALL_MUESTREO_MS) return;
    hallUltimo=ahora;
    for(k=0U;k<N_EJES;k++) {
        c=HallCrudo(k);
        if(!hallListo){hallCand[k]=c;hallCuenta[k]=HALL_ANTIRREBOTE;hallActivo[k]=HallDetecta(k,c);continue;}
        if(c==hallCand[k]) { if(hallCuenta[k]<HALL_ANTIRREBOTE) hallCuenta[k]++; }
        else { hallCand[k]=c; hallCuenta[k]=1U; }
        if(hallCuenta[k]>=HALL_ANTIRREBOTE && HallDetecta(k,c)!=hallActivo[k]) {
            hallActivo[k]=HallDetecta(k,c);
            if(hallMonitor) {
                if(ceroHecho && LeerQ(k,&q))
                    snprintf(output,sizeof(output),"[HALL] J%lu -> %s en q%lu = %ld mdeg\r\n",(unsigned long)(k+1U),
                             hallActivo[k]?"DETECTADO":"LIBRE",(unsigned long)(k+1U),(long)(q*1000.0f));
                else snprintf(output,sizeof(output),"[HALL] J%lu -> %s\r\n",(unsigned long)(k+1U),hallActivo[k]?"DETECTADO":"LIBRE");
                Print(output);
            }
        }
    }
    hallListo=TRUE;
}

static boolean MovimientoListo(uint32 k)        /* direccion, velocidades, recorrido y tiempo */
{
    const CalHall *c=&CAL_HALL[k];
    return (boolean)((c->dir==1 || c->dir==-1) && c->velBusqueda>0.0f && c->velFina>0.0f &&
                     c->velFina<=c->velBusqueda && c->recorridoMax>0.0f && c->salidaMax>0.0f && c->tiempoMax>0.0f);
}
/* ===== OFFSET DE LA POSE DE TRABAJO (grados de motor; cambia solo estos numeros) =====
 * Cuanto MAS debe girar cada articulacion en la pose de trabajo respecto a donde la deja su
 * sensor, para que quede fisicamente paralela (por como quedo montado cada sensor/iman).
 *   + = mas hacia positivo, - = mas hacia negativo.  Se aplica en el siguiente HOMING.
 * Corrige la referencia de toda la cinematica (no solo la pose de trabajo): despues del homing,
 * IR TRABAJO deja el eslabon paralelo y XYZ/Q/DONDE quedan medidos desde esa posicion real. */
static const float OFFSET_TRABAJO[N_EJES] = {
    0.0f,     /* J1 base                         */
    0.9f,     /* J2 hombro: +0.9 grados -> eslabon 2 paralelo al piso */
    0.0f,     /* J3 codo   (ajustar si hace falta) */
    0.0f,     /* J4 muneca (ajustar si hace falta) */
};
static float QIman(uint32 k) { return Q_TRABAJO[k]+CAL_HALL[k].ajuste-OFFSET_TRABAJO[k]; }   /* q donde se prende el sensor */
static boolean CalibracionLista(uint32 k) { return MovimientoListo(k); }

/* Le avisa a la interfaz el cero actual de cada motor (grados de salida x 1000). */
static void AvisarCero(void)
{
    uint32 k;
    if(!ceroHecho) return;
    snprintf(output,sizeof(output),"@CERO,%ld,%ld,%ld,%ld\r\n",
             (long)(ceroVueltas[0]*360.0f/ratios[EJE_ID[0]]*1000.0f),(long)(ceroVueltas[1]*360.0f/ratios[EJE_ID[1]]*1000.0f),
             (long)(ceroVueltas[2]*360.0f/ratios[EJE_ID[2]]*1000.0f),(long)(ceroVueltas[3]*360.0f/ratios[EJE_ID[3]]*1000.0f));
    Print(output);
    (void)k;
}

/* HALL: estado de los 4 sensores (y q si hay cero). */
static void MostrarHall(void)
{
    uint32 k; float q;
    Print("====== SENSORES HALL ======\r\n");
    for(k=0U;k<N_EJES;k++) {
        if(ceroHecho && LeerQ(k,&q))
            snprintf(output,sizeof(output),"J%lu | crudo=%u | %-9s | q%lu = %ld mdeg%s\r\n",(unsigned long)(k+1U),
                     (unsigned)HallCrudo(k),hallActivo[k]?"DETECTADO":"LIBRE",(unsigned long)(k+1U),(long)(q*1000.0f),
                     ceroProvisional?" (cero provisional)":"");
        else snprintf(output,sizeof(output),"J%lu | crudo=%u | %s\r\n",(unsigned long)(k+1U),(unsigned)HallCrudo(k),
                     hallActivo[k]?"DETECTADO":"LIBRE");
        Print(output);
    }
}

/* CALIBRACION: parametros del homing de cada articulacion. */
static void MostrarCalibracion(void)
{
    uint32 k; const CalHall *c;
    Print("=== PARAMETROS HOMING ===\r\n");
    for(k=0U;k<N_EJES;k++) {
        c=&CAL_HALL[k];
        snprintf(output,sizeof(output),"J%lu: %s | dir=%d vel=%ld/%ld mg/s | max %ld g | iman en q = %ld mdeg (ajuste %ld mdeg)\r\n",
                 (unsigned long)(k+1U),MovimientoListo(k)?"LISTA":"INCOMPLETA",(int)c->dir,(long)(c->velBusqueda*1000.0f),
                 (long)(c->velFina*1000.0f),(long)c->recorridoMax,(long)(QIman(k)*1000.0f),(long)(c->ajuste*1000.0f));
        Print(output);
    }
}

/* REFERENCIAS: lo guardado por el homing. */
static void MostrarReferencias(void)
{
    uint32 k;
    snprintf(output,sizeof(output),"Cero: %s | homing completo: %s\r\n",
             !ceroHecho?"NO":(ceroProvisional?"PROVISIONAL (supuesto reposo)":"SI"),homingCompleto?"SI":"NO");
    Print(output);
    for(k=0U;k<N_EJES;k++) {
        if(referenciado[k])
            snprintf(output,sizeof(output),"J%lu: REFERENCIADO | sensor en %ld mvueltas de motor | pose de trabajo en el iman = %ld mdeg | cero = %ld mvueltas\r\n",
                     (unsigned long)(k+1U),(long)(posSensor[k]*1000.0f),(long)(QIman(k)*1000.0f),(long)(ceroVueltas[k]*1000.0f));
        else snprintf(output,sizeof(output),"J%lu: sin referencia de sensor\r\n",(unsigned long)(k+1U));
        Print(output);
    }
}

/* Detiene la articulacion k suave (rampa a 0) y la deja SOSTENIDA donde quedo. */
static void DetenerEje(uint32 k, float velActual)
{
    uint8 id=EJE_ID[k]; uint32 t0=Millis(),t,tUlt=0U; float v,pos; NodeRecord n;
    for(;;) {                                         /* rampa a cero en 0.2 s */
        Service(); t=(uint32)(Millis()-t0);
        if(t>=200U) break;
        if(t-tUlt>=20U){v=velActual*(1.0f-(float)t/200.0f);(void)Floats(id,0x0DU,v*ratios[id]/360.0f,0.0f);tUlt=t;}
    }
    (void)Floats(id,0x0DU,0.0f,0.0f);
    t0=Millis();                                      /* confirmar que se detuvo (max 1 s) */
    while((uint32)(Millis()-t0)<1000U) {
        Service(); Snapshot(id,&n);
        if(Abs(FloatOf(n.velBits))*360.0f/ratios[id]<0.3f && (uint32)(Millis()-t0)>100U) break;
    }
    if(GetSafePosition(id,&pos)) {                    /* modo posicion, sostener ahi */
        (void)Words(id,0x0BU,3U,1U); (void)Floats(id,0x0CU,pos,0.0f);
    } else {
        Print("[HOMING] Sin encoder al detener: se congela todo.\r\n"); StopMotion(TRUE);
    }
}

typedef enum { MV_OK=0, MV_RECORRIDO, MV_TIEMPO, MV_FALLA, MV_PARO, MV_CHOQUE, MV_ATASCO } ResultadoMov;
static const char *const TEXTO_MV[] = {"ok","recorrido maximo sin encontrar el cambio del sensor",
    "tiempo maximo sin encontrar el cambio del sensor","falla del motor (heartbeat, error, estado o encoder)",
    "paro","el movimiento chocaria","se atoro (tope u obstaculo): casi no avanza"};

/* Mueve la articulacion k a velocidad 'vel' (grados/s, con signo) hasta que su sensor quede en
 * 'quiero' (TRUE = detectado). Devuelve en *posCambio la posicion del motor en ese flanco. */
static ResultadoMov MoverHastaCambio(uint32 k, float vel, boolean quiero, float recorridoMax, float tiempoMax, float *posCambio)
{
    uint8 id=EJE_ID[k]; float inicio,pos,vcmd=0.0f,q[N_EJES],posVent=0.0f,avance; uint32 t0,t,tUlt=0U,j,tVent=0U,envios=0U,fallos=0U; NodeRecord n;
    boolean reintento=FALSE;
    ResultadoMov r=MV_TIEMPO; const char *m; boolean primero=TRUE;
    if(!GetSafePosition(id,&inicio) || !Words(id,0x0BU,2U,1U)) { StopMotion(TRUE); return MV_FALLA; }
    t0=Millis();
    for(;;) {
        Service(); t=(uint32)(Millis()-t0);
        if(abortRequested || paroActivo) { r=MV_PARO; break; }
        Snapshot(id,&n);
        if(!FreshHb(&n) || n.error!=0U || n.state!=8U || !GetSafePosition(id,&pos)) { r=MV_FALLA; break; }
        for(j=0U;j<N_EJES;j++) if(j!=k && !held[EJE_ID[j]]) break;
        if(j<N_EJES) { r=MV_FALLA; break; }               /* otra articulacion dejo de sostenerse */
        if(hallActivo[k]==quiero) { *posCambio=pos; r=MV_OK; break; }
        if(Abs(pos-inicio)*360.0f/ratios[id] > recorridoMax) { r=MV_RECORRIDO; break; }
        if((float)t > tiempoMax*1000.0f) { r=MV_TIEMPO; break; }
        if(t>=HALL_ATASCO_INICIO) {                       /* atoramiento: medido con la POSICION */
            if(tVent==0U) { tVent=t; posVent=pos; }
            else if(t-tVent>=HALL_ATASCO_MS) {
                avance=Abs(pos-posVent)*360.0f/ratios[id];
                if(avance<HALL_ATASCO_FRAC*Abs(vel)*(float)(t-tVent)/1000.0f) {
                    snprintf(output,sizeof(output),"[J%lu] Avanzo %ld mgrados en %lu ms (se esperaban %ld). Vel. medida %ld mg/s, "
                             "pedida %ld mg/s. Ordenes CAN: %lu enviadas, %lu fallidas.\r\n",
                             (unsigned long)(k+1U),(long)(avance*1000.0f),(unsigned long)(t-tVent),
                             (long)(Abs(vel)*(float)(t-tVent)),(long)(FloatOf(n.velBits)*360000.0f/ratios[id]),
                             (long)(vcmd*1000.0f),(unsigned long)envios,(unsigned long)fallos);
                    Print(output);
                    if(!reintento) {                       /* una vez: volver a poner modo velocidad */
                        reintento=TRUE;
                        Print("        Se reenvia el modo velocidad y se vuelve a intentar...\r\n");
                        if(!Words(id,0x0BU,2U,1U)) fallos++;
                        tVent=t; posVent=pos; primero=TRUE; continue;
                    }
                    r=MV_ATASCO; break;
                }
                tVent=t; posVent=pos;
            }
        }
        if(ceroHecho && protegido && !homingActivo) {     /* prediccion de choque (0.25 s adelante) */
            for(j=0U;j<N_EJES;j++) if(!LeerQ(j,&q[j])) break;
            if(j==N_EJES) {
                q[k]+=vel*HORIZONTE_S;
                if((m=Choque(q))!=NULL) { ReportarChoque("[HOMING] Detenido:",m,q); r=MV_CHOQUE; break; }
            }
        }
        if(primero || t-tUlt>=20U) {                      /* rampa suave de arranque */
            vcmd=vel*((t<HALL_RAMPA_MS)?((float)t/(float)HALL_RAMPA_MS):1.0f);
            envios++; if(!Floats(id,0x0DU,vcmd*ratios[id]/360.0f,0.0f)) fallos++;
            tUlt=t; primero=FALSE;
        }
    }
    DetenerEje(k,vcmd);
    return r;
}

/* Revisa todo antes de mover la articulacion k. */
static boolean VerificarHoming(uint32 k)
{
    float q0[N_EJES], q1[N_EJES], qc[N_EJES]; uint32 j; const CalHall *c=&CAL_HALL[k]; const char *m;
    if(!MovimientoListo(k)) {
        snprintf(output,sizeof(output),"[J%lu] Parametros de movimiento incompletos en CAL_HALL.\r\n",(unsigned long)(k+1U));
        Print(output); return FALSE;
    }
    if(paroActivo){Print("[HOMING] Paro activo: REARMAR primero.\r\n");return FALSE;}
    for(j=0U;j<N_EJES;j++) {
        NodeRecord n; uint8 id=EJE_ID[j]; Snapshot(id,&n);
        if(!held[id] || !FreshHb(&n) || n.error!=0U || ratios[id]<1.0f) {
            snprintf(output,sizeof(output),"[HOMING] J%lu (ID=%u) no esta presente, sostenido o tiene error.\r\n",(unsigned long)(j+1U),(unsigned)id);
            Print(output); return FALSE;
        }
    }
    if(ceroHecho && protegido && !homingActivo) {    /* los 45 grados de busqueda, sin choque */
        for(j=0U;j<N_EJES;j++) { if(!LeerQ(j,&q0[j])) {Print("[HOMING] Sin encoder.\r\n");return FALSE;} q1[j]=q0[j]; }
        q1[k]+=(float)c->dir*c->recorridoMax;
        m=RevisarCamino(q0,q1,qc);
        if(m==MOTIVO_PARO) { Print("[HOMING] Paro: no se mueve.\r\n"); return FALSE; }
        if(m!=NULL) {
            ReportarChoque("[HOMING] No es seguro buscar el sensor: el camino",m,qc);
            snprintf(output,sizeof(output),"[J%lu] No se mueve.\r\n",(unsigned long)(k+1U)); Print(output); return FALSE;
        }
    }
    return TRUE;
}

/* Grados que le quedan a la articulacion k de sus 45 (desde donde empezo). */
static float Restante(uint32 k, float posInicio)
{
    float p, r;
    if(!GetSafePosition(EJE_ID[k],&p)) return 0.0f;
    r=CAL_HALL[k].recorridoMax-Abs(p-posInicio)*360.0f/ratios[EJE_ID[k]];
    return (r>0.0f)?r:0.0f;
}

/* Homing de UNA articulacion (k = 0..3 -> J1..J4). Devuelve FALSE si algo falla (queda sostenida). */
static boolean HomingArticulacion(uint32 k)
{
    const CalHall *c=&CAL_HALL[k]; float p0,p,ref=0.0f,dir=(float)c->dir,recorrido; ResultadoMov r=MV_FALLA;
    uint8 id=EJE_ID[k]; const char *tramo="verificar";
    snprintf(output,sizeof(output),"\r\n[J%lu] Buscando referencia%s...\r\n",(unsigned long)(k+1U),(k==0U)?" frontal":"");
    Print(output);
    Delay(50U);                                           /* sensores con antirrebote al dia */
    if(!VerificarHoming(k)) return FALSE;
    if(!GetSafePosition(id,&p0)) { Print("[HOMING] Sin encoder.\r\n"); return FALSE; }
    if(hallActivo[k]) {                                   /* B. ya sobre el iman */
        snprintf(output,sizeof(output),"[J%lu] Ya esta sobre el iman: sale despacio hacia positivo y vuelve a entrar...\r\n",
                 (unsigned long)(k+1U)); Print(output);
        tramo="salir del iman hacia positivo";
        r=MoverHastaCambio(k,-dir*c->velFina,FALSE,c->salidaMax,c->tiempoMax,&p);
        if(r!=MV_OK) goto falla;
        tramo="volver a entrar despacio";
        r=MoverHastaCambio(k,dir*c->velFina,TRUE,c->salidaMax,c->tiempoMax,&ref);
        if(r!=MV_OK) goto falla;
    } else {
        tramo="buscar hacia negativo";                    /* C. hacia negativo */
        r=MoverHastaCambio(k,dir*c->velBusqueda,TRUE,Restante(k,p0),c->tiempoMax,&ref);
        if(r==MV_RECORRIDO || r==MV_ATASCO) {             /* D. hacia positivo */
            snprintf(output,sizeof(output),"[J%lu] No lo encontro hacia negativo (%s).\r\n"
                     "[J%lu] Busca hacia POSITIVO (hasta %ld grados mas alla de donde empezo)...\r\n",
                     (unsigned long)(k+1U),(r==MV_ATASCO)?"se atoro":"45 grados sin iman",
                     (unsigned long)(k+1U),(long)c->recorridoMax);
            Print(output);
            if(!GetSafePosition(id,&p)) { r=MV_FALLA; goto falla; }
            recorrido=Abs(p-p0)*360.0f/ratios[id]+c->recorridoMax;
            tramo="buscar hacia positivo";
            r=MoverHastaCambio(k,-dir*c->velBusqueda,TRUE,recorrido,2.0f*c->tiempoMax,&p);
            if(r!=MV_OK) goto falla;
            snprintf(output,sizeof(output),"[J%lu] Sensor detectado hacia positivo: lo cruza y regresa despacio...\r\n",
                     (unsigned long)(k+1U)); Print(output);
            tramo="cruzar el iman hacia positivo";
            r=MoverHastaCambio(k,-dir*c->velFina,FALSE,c->salidaMax,c->tiempoMax,&p);
            if(r!=MV_OK) goto falla;
            tramo="volver a entrar despacio";
            r=MoverHastaCambio(k,dir*c->velFina,TRUE,c->salidaMax,c->tiempoMax,&ref);
            if(r!=MV_OK) goto falla;
        } else if(r!=MV_OK) goto falla;
    }
    snprintf(output,sizeof(output),"[J%lu] Sensor detectado: detenido.\r\n",(unsigned long)(k+1U)); Print(output);
    posSensor[k]=ref;
    ceroVueltas[k]=ref-QIman(k)*ratios[id]/360.0f;
    referenciado[k]=TRUE;
    snprintf(output,sizeof(output),"[J%lu] Referencia registrada.\r\n",(unsigned long)(k+1U)); Print(output);
    return TRUE;
falla:
    snprintf(output,sizeof(output),"[J%lu] Fallo en el paso: %s (sensor ahora: %s).\r\n",(unsigned long)(k+1U),tramo,
             hallActivo[k]?"PRENDIDO":"apagado");
    Print(output);
    snprintf(output,sizeof(output),"[J%lu] ERROR: %s.\r\n       HOMING NO POSIBLE. Articulacion detenida y sostenida; no se continua.\r\n",
             (unsigned long)(k+1U),(r==MV_RECORRIDO)?"no encontro su iman en ninguno de los dos sentidos":TEXTO_MV[r]);
    Print(output);
    return FALSE;
}

/* Antes de cualquier homing: sostiene los 4 motores (aunque se hayan SOLTADO) y reactiva el
 * auto-bloqueo. Asi el homing nunca se niega porque un motor quedo libre. */
static boolean EmpezarHoming(void)
{
    uint32 k; uint8 id; NodeRecord n;
    for(k=0U;k<N_EJES;k++) {
        id=EJE_ID[k];
        if(held[id]) continue;
        Snapshot(id,&n);
        if(!FreshHb(&n) || !HoldOne(id)) {
            snprintf(output,sizeof(output),"[HOMING] J%lu (ID=%u) no responde o tiene error: revisa alimentacion y CAN.\r\n",
                     (unsigned long)(k+1U),(unsigned)id);
            Print(output); return FALSE;
        }
    }
    autoHold=TRUE;
    return TRUE;
}

/* Con las 4 referencias: el brazo queda referenciado y con proteccion de choques. */
static void TerminarHomingSiCompleto(void)
{
    uint32 k; boolean todos=TRUE;
    for(k=0U;k<N_EJES;k++) if(!referenciado[k]) todos=FALSE;
    if(todos) { ceroHecho=TRUE; ceroProvisional=FALSE; protegido=TRUE; homingCompleto=TRUE; AvisarCero(); }
}

/* HOMING <n>: una sola articulacion. Si el brazo ya tenia referencia completa, solo se actualiza
 * esa articulacion; si no, queda sin referencia hasta tener las 4. */
static void HomingUno(uint32 k, boolean confirmaReposo)
{
    boolean ok, teniaCero=(boolean)(ceroHecho && homingCompleto);
    (void)confirmaReposo;
    if(!CalibracionLista(k)) { MostrarCalibracion(); Print("[HOMING] Parametros incompletos.\r\n"); return; }
    abortRequested=FALSE;
    if(!EmpezarHoming()) return;
    homingActivo=TRUE;
    ok=HomingArticulacion(k);
    homingActivo=FALSE;
    if(teniaCero) { if(ok) AvisarCero(); }
    else TerminarHomingSiCompleto();
    MostrarReferencias();
}

static const uint8 ORDEN_HALL[N_EJES]={3U,2U,1U,0U};       /* J4 -> J3 -> J2 -> J1 */

/* HOMING TODOS */
static void HomingTodos(boolean confirmaReposo)
{
    uint32 i,k; boolean faltan=FALSE;
    Print("\r\n========== HOMING COBOT ==========\r\n\r\nVerificando parametros...\r\n");
    (void)confirmaReposo;
    for(k=0U;k<N_EJES;k++) if(!CalibracionLista(k)) faltan=TRUE;
    if(faltan) { MostrarCalibracion(); Print("[HOMING] Parametros incompletos.\r\n"); return; }
    Print("Verificando motores...\r\n");
    abortRequested=FALSE;                                            /* empieza siempre desde cero */
    ceroHecho=FALSE; ceroProvisional=FALSE; homingCompleto=FALSE;     /* nada de poses viejas */
    for(k=0U;k<N_EJES;k++) { referenciado[k]=FALSE; ceroVueltas[k]=0.0f; posSensor[k]=0.0f; }
    if(!EmpezarHoming()) { Print("HOMING NO POSIBLE. Brazo SIN referencia.\r\n"); return; }
    Print("[HOMING] Referencia anterior descartada. Sin revision de choques durante el homing:\r\n"
          "         una articulacion a la vez, despacio, max 45 grados por sentido. Mano en el paro.\r\n");
    homingActivo=TRUE;
    for(i=0U;i<N_EJES;i++) {
        if(!HomingArticulacion(ORDEN_HALL[i])) {
            homingActivo=FALSE;
            Print("\r\nHOMING NO POSIBLE. Brazo sostenido donde quedo y SIN referencia (repetir HOMING).\r\n");
            return;
        }
    }
    homingActivo=FALSE;
    TerminarHomingSiCompleto();
    Print("\r\nHOMING COMPLETADO\r\nArticulaciones referenciadas: 4/4\r\nBrazo detenido en posicion segura.\r\n"
          "Para ir a la pose de trabajo: IR TRABAJO\r\n");
}

/* PROBAR <n> <grados>: movimiento CORTO de una articulacion (|grados| <= 5) para comprobar a
 * mano la direccion del sensor. Muestra cada cambio del sensor con su angulo. Necesita cero
 * (INICIO en reposo, o un homing anterior) para revisar choques. No mantiene la pinza paralela. */
static void Probar(uint32 k, float grados)
{
    uint8 id=EJE_ID[k]; boolean monitorAntes=hallMonitor;
    if(Abs(grados)>PROBAR_MAX_GRADOS) {
        snprintf(output,sizeof(output),"PROBAR: maximo %ld grados por movimiento.\r\n",(long)PROBAR_MAX_GRADOS); Print(output); return;
    }
    if(!ceroHecho){Print("PROBAR necesita cero: con el brazo en reposo usa INICIO primero.\r\n");return;}
    hallMonitor=TRUE; transferencia=TRUE;            /* solo esta articulacion; sin correccion de q4 */
    (void)MoveSet(&id,&grados,1U);
    transferencia=FALSE; hallMonitor=monitorAntes;
    MostrarHall();
}

/* IR TRABAJO: solo con el homing completo. */
static void IrTrabajoHoming(void)
{
    if(!homingCompleto){Print("IR TRABAJO: primero HOMING TODOS (las 4 articulaciones referenciadas).\r\n");return;}
    IrTrabajo();
}

/* ----------------------------------------------------------------------------------------------
 * 6.5 PINZA (servo JX CLS-12V7346 en PTA2)
 *     PWM por eMIOS1, igual que el programa de prueba del gripper:
 *       canal 23 = contador (bus A), 120 MHz / 40 = 3 MHz, periodo 9091 cuentas -> ~330 Hz
 *       canal 19 = salida OPWMB en PTA2; ancho de pulso = 620 + 10 * posicion  [us]
 *     Posicion LOGICA 0..180 (la misma escala del programa de prueba, no son grados reales).
 *     No usa Config Tools: el reloj, el pin y el eMIOS se configuran aqui.
 *     Comandos: PINZA | PINZA ABRIR | PINZA CERRAR | PINZA <0..180>
 * ---------------------------------------------------------------------------------------------- */

/* ===== AJUSTES DE LA PINZA (cambia solo estos numeros) ===== */
#define PINZA_ABIERTA       130U    /* posicion con la pinza ABIERTA                        */
#define PINZA_CERRADA        40U    /* posicion que ya APRIETA una pieza                    */
#define PINZA_MIN             0U    /* limites de PINZA <n> (para no forzar el servo)        */
#define PINZA_MAX           180U
#define PINZA_AL_ENCENDER   PINZA_ABIERTA   /* posicion al encender la NXP               */
#define PINZA_PULSO_MIN_US  620U    /* pulso en la posicion 0   (programa de prueba)        */
#define PINZA_PULSO_MAX_US 2420U    /* pulso en la posicion 180                             */
/* ===== Base de tiempo (no cambiar si el nucleo esta a 120 MHz) ===== */
#define PINZA_DIVISOR        40U    /* 120 MHz / 40 = 3 MHz                                  */
#define PINZA_CUENTAS_US      3U    /* cuentas por microsegundo                              */
#define PINZA_PERIODO      9091U    /* 9091 / 3 MHz = 3.03 ms -> ~330 Hz                     */
#define PINZA_CANAL_BUS      23U    /* eMIOS1 canal 23: contador (bus A)                     */
#define PINZA_CANAL_PWM      19U    /* eMIOS1 canal 19: salida a PTA2                        */
#define PINZA_MSCR_PTA2       2U    /* PTA2 en SIUL2, funcion ALT2 = eMIOS1 canal 19         */

static uint32 pinzaPos=PINZA_AL_ENCENDER;
static boolean pinzaLista=FALSE;

static uint32 PinzaCuentas(uint32 pos)          /* posicion 0..180 -> ancho de pulso en cuentas */
{
    uint32 us=PINZA_PULSO_MIN_US+((pos*(PINZA_PULSO_MAX_US-PINZA_PULSO_MIN_US))+90U)/180U;
    return us*PINZA_CUENTAS_US;
}

/* Configura reloj, eMIOS1 (canales 23 y 19) y el pin PTA2. Se llama una vez al arrancar. */
static void PinzaInit(void)
{
    eMIOS_Type *const e=IP_EMIOS_1;
#ifdef CLOCK_IP_HAS_EMIOS1_CLK
    Clock_Ip_EnableModuleClock(EMIOS1_CLK);
#endif
    e->MCR&=~eMIOS_MCR_GPREN_MASK;                                /* detener mientras se configura */
    e->MCR=eMIOS_MCR_GPRE(PINZA_DIVISOR-1U)|eMIOS_MCR_FRZ(1U)|eMIOS_MCR_GTBE(1U);
    /* Canal 23: contador MCB ascendente = bus A */
    e->CH.UC[PINZA_CANAL_BUS].C=0U;
    e->CH.UC[PINZA_CANAL_BUS].C|=eMIOS_C_FREN_MASK;
    e->CH.UC[PINZA_CANAL_BUS].C2|=eMIOS_C2_UCEXTPRE(0U);
    e->CH.UC[PINZA_CANAL_BUS].A=PINZA_PERIODO;
    e->CH.UC[PINZA_CANAL_BUS].CNT=0U;
    e->CH.UC[PINZA_CANAL_BUS].C|=eMIOS_C_MODE(0x50U);            /* MCB up counter */
    e->CH.UC[PINZA_CANAL_BUS].C|=eMIOS_C_UCPREN(1U);
    /* Canal 19: OPWMB sobre el bus A, activo en alto */
    e->CH.UC[PINZA_CANAL_PWM].C=0U;
    e->CH.UC[PINZA_CANAL_PWM].C=(e->CH.UC[PINZA_CANAL_PWM].C&~eMIOS_C_BSL(3U))|eMIOS_C_BSL(0U);
    e->CH.UC[PINZA_CANAL_PWM].A=eMIOS_A_A(0U);
    e->CH.UC[PINZA_CANAL_PWM].B=eMIOS_B_B(PinzaCuentas(pinzaPos));
    e->CH.UC[PINZA_CANAL_PWM].C|=eMIOS_C_MODE(0x60U);            /* OPWMB (con bandera) */
    e->CH.UC[PINZA_CANAL_PWM].C|=eMIOS_C_EDPOL(1U);
    e->CH.UC[PINZA_CANAL_PWM].C2=(e->CH.UC[PINZA_CANAL_PWM].C2&~eMIOS_C2_UCPRECLK(1U))|eMIOS_C2_UCPRECLK(1U);
    e->CH.UC[PINZA_CANAL_PWM].C2&=~eMIOS_C2_UCEXTPRE(0xFU);
    e->CH.UC[PINZA_CANAL_PWM].C|=eMIOS_C_UCPREN(1U);
    e->MCR|=eMIOS_MCR_GPREN_MASK;                                 /* arrancar */
    IP_SIUL2->MSCR[PINZA_MSCR_PTA2]=SIUL2_MSCR_SSS(2U)|SIUL2_MSCR_OBE_MASK;   /* PTA2 = eMIOS1_CH19 */
    pinzaLista=TRUE;
}

static void AvisarPinza(void)                    /* para la interfaz */
{
    snprintf(output,sizeof(output),"@PINZA,%lu,%lu,%lu\r\n",(unsigned long)pinzaPos,
             (unsigned long)PINZA_ABIERTA,(unsigned long)PINZA_CERRADA);
    Print(output);
}

static void PinzaA(uint32 pos)
{
    if((sint32)pos<(sint32)PINZA_MIN) pos=PINZA_MIN;
    if(pos>PINZA_MAX) pos=PINZA_MAX;
    if(!pinzaLista) { Print("[PINZA] PWM no iniciado.\r\n"); return; }
    IP_EMIOS_1->CH.UC[PINZA_CANAL_PWM].B=eMIOS_B_B(PinzaCuentas(pos));   /* se aplica al siguiente periodo */
    pinzaPos=pos;
    snprintf(output,sizeof(output),"[PINZA] posicion %lu (%s) | pulso %lu us\r\n",(unsigned long)pos,
             (pos==PINZA_ABIERTA)?"abierta":((pos==PINZA_CERRADA)?"cerrada":"intermedia"),
             (unsigned long)(PinzaCuentas(pos)/PINZA_CUENTAS_US));
    Print(output);
    AvisarPinza();
}

static void MostrarPinza(void)
{
    snprintf(output,sizeof(output),"[PINZA] posicion %lu | abierta=%lu cerrada=%lu | limites %lu..%lu | PWM %s\r\n",
             (unsigned long)pinzaPos,(unsigned long)PINZA_ABIERTA,(unsigned long)PINZA_CERRADA,
             (unsigned long)PINZA_MIN,(unsigned long)PINZA_MAX,pinzaLista?"activo (PTA2)":"NO iniciado");
    Print(output);
    AvisarPinza();
}

/* ----------------------------------------------------------------------------------------------
 * 6.6 COMPENSACION DE GRAVEDAD (1-dic-2026)
 *     Con las masas y centros de masa de datos_dinamicos_cobot.m, la NXP calcula el par que necesita
 *     cada articulacion para sostener su peso (igual que par_cobot(q,0,0,dyn,carga) en MATLAB) y se
 *     lo manda al motor como par adicional (torque feed-forward del comando 0x0C) mientras SOSTIENE
 *     en modo posicion. Asi el motor no tiene que esperar a desviarse para empujar.
 *       - Solo J2, J3 y J4 (J1 gira en eje vertical: su par de gravedad es 0).
 *       - Se actualiza 20 veces por segundo con los angulos medidos.
 *       - En los MOVIMIENTOS: la NXP genera la trayectoria (el mismo trapecio de PERFIL) y cada
 *         10 ms le manda a cada motor posicion + velocidad + par de gravedad de ese punto, asi el
 *         motor acompana el cambio de carga (por ejemplo al cruzar la vertical). Con GRAVEDAD OFF
 *         los movimientos son exactamente como antes (trayectoria planeada por el motor).
 *       - En el homing no se usa.
 *       - Par en el motor = par en la articulacion / reductor (48) * GRAV_FACTOR.
 *     Comandos: GRAVEDAD | GRAVEDAD ON | GRAVEDAD OFF | GRAVEDAD FACTOR <0..1.5> | GRAVEDAD CARGA <kg>
 * ---------------------------------------------------------------------------------------------- */
#define GRAV_PERIODO_MS   50U      /* cada cuanto se actualiza                                    */
#define GRAV_MAX_MOTOR_NM 1.0f     /* limite del par adicional en el MOTOR [N*m] (seguridad)       */

static uint32 gravUltimo=0U;
static float gravTau[4], gravMotor[4];

/* ---- Datos de datos_dinamicos_cobot.m (MATLAB) ---- */
static const float GRAV_A[4]     = {0.0f, 0.41761f, 0.38000f, 0.28000f};   /* a4 del modelo dinamico */
static const float GRAV_D[4]     = {0.17995f, -0.07550f, 0.0f, 0.0f};
static const float GRAV_ALFA[4]  = {-90.0f, 0.0f, 0.0f, 0.0f};             /* grados */
static const float GRAV_OFF[4]   = {0.0f, 13.091f, -165.361f, 180.0f};     /* grados */
static const float GRAV_SIGNO[4] = {1.0f, 1.0f, -1.0f, 1.0f};
static const float GRAV_M[4]     = {1.261353f, 1.521438f, 1.249316f, 0.315544f};   /* kg */
static const float GRAV_C[4][3]  = {                                        /* centro de masa, marco DH i [m] */
    {-0.005211f,  0.026883f, -0.001154f},
    {-0.058517f,  0.025246f,  0.001401f},
    {-0.062273f, -0.000167f,  0.073830f},
    {-0.188765f, -0.003552f,  0.002314f} };
#define GRAV_G 9.80665f

/* Par de gravedad (el que el motor debe hacer para sostener) en el eje de SALIDA de cada
 * articulacion [N*m], con el signo de +q. Igual que par_cobot(q,0,0,dyn,carga) en MATLAB.
 * q en grados desde el reposo; carga = masa de la pieza en el centro de los dedos [kg]. */
static void ParGravedad(const float q[4], float carga, float tau[4])
{
    float o[5][3], z[5][3], R[3][3], Rn[3][3], c[4][3], th, ct, st, ca, sa, A[3][3];
    uint32 i, j, k, kk; float f[3], r[3], t;
    for(i=0U;i<3U;i++){ for(j=0U;j<3U;j++) R[i][j]=(i==j)?1.0f:0.0f; o[0][i]=0.0f; }
    z[0][0]=0.0f; z[0][1]=0.0f; z[0][2]=1.0f;
    for(i=0U;i<4U;i++) {
        th=(GRAV_SIGNO[i]*q[i]+GRAV_OFF[i])*GRADO;
        SenoCoseno(th,&st,&ct); SenoCoseno(GRAV_ALFA[i]*GRADO,&sa,&ca);
        A[0][0]=ct; A[0][1]=-st*ca; A[0][2]= st*sa;
        A[1][0]=st; A[1][1]= ct*ca; A[1][2]=-ct*sa;
        A[2][0]=0.0f; A[2][1]=sa;   A[2][2]= ca;
        for(j=0U;j<3U;j++) o[i+1][j]=o[i][j]+R[j][0]*GRAV_A[i]*ct+R[j][1]*GRAV_A[i]*st+R[j][2]*GRAV_D[i];
        for(j=0U;j<3U;j++) for(k=0U;k<3U;k++) Rn[j][k]=R[j][0]*A[0][k]+R[j][1]*A[1][k]+R[j][2]*A[2][k];
        for(j=0U;j<3U;j++) { for(k=0U;k<3U;k++) R[j][k]=Rn[j][k]; z[i+1][j]=R[j][2]; }
        for(j=0U;j<3U;j++) c[i][j]=o[i+1][j]+R[j][0]*GRAV_C[i][0]+R[j][1]*GRAV_C[i][1]+R[j][2]*GRAV_C[i][2];
    }
    for(i=0U;i<4U;i++) {                       /* tau_i = s_i * z_(i-1) . sum (c_k - o_(i-1)) x F_k */
        t=0.0f;
        for(kk=i;kk<5U;kk++) {
            float m; const float *p;
            if(kk<4U) { m=GRAV_M[kk]; p=c[kk]; } else { m=carga; p=o[4]; }
            if(m<=0.0f) continue;
            for(j=0U;j<3U;j++) r[j]=p[j]-o[i][j];
            f[0]=0.0f; f[1]=0.0f; f[2]=m*GRAV_G;   /* fuerza que el motor sostiene (contra -g) */
            t+=z[i][0]*(r[1]*f[2]-r[2]*f[1])+z[i][1]*(r[2]*f[0]-r[0]*f[2])+z[i][2]*(r[0]*f[1]-r[1]*f[0]);
        }
        tau[i]=GRAV_SIGNO[i]*t;
    }
}

/* Set_Input_Pos con velocidad y par adicionales: pos [vueltas motor], vel_ff [vueltas/s, int16
 * 0.001], par_ff [N*m motor, int16 0.001]. Guarda la consigna para seguir compensando. */
static boolean EnviarPosVelPar(uint8 id, float pos, float velVueltas, float parMotor)
{
    uint8 data[8]; sint32 t,v; boolean ok;
    if(parMotor> GRAV_MAX_MOTOR_NM) parMotor= GRAV_MAX_MOTOR_NM;
    if(parMotor<-GRAV_MAX_MOTOR_NM) parMotor=-GRAV_MAX_MOTOR_NM;
    if(velVueltas> 30.0f) velVueltas= 30.0f;
    if(velVueltas<-30.0f) velVueltas=-30.0f;
    t=(sint32)(parMotor*1000.0f+((parMotor>=0.0f)?0.5f:-0.5f));
    v=(sint32)(velVueltas*1000.0f+((velVueltas>=0.0f)?0.5f:-0.5f));
    PutFloat(data,pos);
    data[4]=(uint8)((uint32)v&0xFFU); data[5]=(uint8)(((uint32)v>>8)&0xFFU);
    data[6]=(uint8)((uint32)t&0xFFU); data[7]=(uint8)(((uint32)t>>8)&0xFFU);
    ok=Send(id,0x0CU,data,8U,FALSE,MB_TX);
    if(ok && id<NODE_COUNT) { posCmd[id]=pos; posCmdOk[id]=TRUE; }
    return ok;
}
static boolean EnviarPosConPar(uint8 id, float pos, float parMotor) { return EnviarPosVelPar(id,pos,0.0f,parMotor); }

static void GravedadTarea(void)
{
    float q[N_EJES]; uint32 k; uint8 id;
    if(!gravOn || !ceroHecho || homingActivo) return;
    if((uint32)(Millis()-gravUltimo)<GRAV_PERIODO_MS) return;
    gravUltimo=Millis();
    for(k=0U;k<N_EJES;k++) if(!LeerQ(k,&q[k])) return;
    ParGravedad(q,gravCarga,gravTau);
    for(k=1U;k<N_EJES;k++) {
        id=EJE_ID[k];
        gravMotor[k]=gravTau[k]*gravFactor/((ratios[id]>=1.0f)?ratios[id]:48.0f);
        if(held[id] && posCmdOk[id] && modoCtrl[id]==3U && modoEntrada[id]==1U && !enTrayectoria[id])
            { (void)EnviarPosConPar(id,posCmd[id],gravMotor[k]); trzGrav++; }
    }
}

/* Al apagarla: reenviar la consigna con par 0. */
static void GravedadApagar(void)
{
    uint32 k; uint8 id;
    for(k=1U;k<N_EJES;k++) {
        id=EJE_ID[k];
        if(held[id] && posCmdOk[id] && modoCtrl[id]==3U && modoEntrada[id]==1U) (void)EnviarPosConPar(id,posCmd[id],0.0f);
    }
}

static void MostrarGravedad(void)
{
    float q[N_EJES]; uint32 k; boolean ok=TRUE;
    for(k=0U;k<N_EJES;k++) if(!ceroHecho || !LeerQ(k,&q[k])) ok=FALSE;
    if(ok) ParGravedad(q,gravCarga,gravTau);
    snprintf(output,sizeof(output),"[GRAVEDAD] %s | factor %ld/100 | carga %ld g%s\r\n",gravOn?"ENCENDIDA":"apagada",
             (long)(gravFactor*100.0f),(long)(gravCarga*1000.0f),ok?"":" | sin referencia (falta HOMING)");
    Print(output);
    if(!ok) return;
    for(k=1U;k<N_EJES;k++) {
        uint8 id=EJE_ID[k]; float err=0.0f;
        if(posCmdOk[id]) { NodeRecord n; Snapshot(id,&n); err=(FloatOf(n.posBits)-posCmd[id])*360.0f/ratios[id]; }
        snprintf(output,sizeof(output),"  J%lu: par articulacion %ld mN*m | par motor %ld mN*m | error de posicion %ld mgrados%s\r\n",
                 (unsigned long)(k+1U),(long)(gravTau[k]*1000.0f),
                 (long)(gravTau[k]*gravFactor/((ratios[id]>=1.0f)?ratios[id]:48.0f)*1000.0f),(long)(err*1000.0f),
                 (modoCtrl[id]==3U && modoEntrada[id]==1U)?"":" (en trayectoria: sin compensar)");
        Print(output);
    }
}

/* ==============================================================================================
 * 7. CONSULTA Y CONFIGURACION DE MOTORES
 *    Buscar, listar, ver estado, cambiar ID y guardar configuracion en el motor.
 * ============================================================================================== */

/* Imprime el estado de un motor. */
static void ShowNode(uint8 id)
{
    NodeRecord n; Snapshot(id,&n);
    snprintf(output,sizeof(output),"%c ID=%u %s HB=%lu state=%u error=%08lX ratio_x100=%ld\r\n",
        selected==(int)id?'*':' ',(unsigned)id,Present(&n)?"presente":"sin datos recientes",
        (unsigned long)n.hbCount,(unsigned)n.state,(unsigned long)n.error,(long)(ratios[id]*100.0f));Print(output);
    if ((n.flags&ENC_FLAG)!=0U) {
        snprintf(output,sizeof(output),"  pos_motor_mrev=%ld vel_motor_mrev_s=%ld edad_enc_ms=%lu\r\n",
            (long)(FloatOf(n.posBits)*1000.0f),(long)(FloatOf(n.velBits)*1000.0f),
            (unsigned long)(Millis()-n.encTime));Print(output);
    }
    if ((n.flags&VOLT_FLAG)!=0U) {
        float v=FloatOf(n.voltBits);
        if(v>=0.0f && v<=100.0f) {snprintf(output,sizeof(output),"  bus_mV=%ld edad_ms=%lu\r\n",
            (long)(v*1000.0f),(unsigned long)(Millis()-n.voltTime));Print(output);}
    }
}

/* Imprime todos los motores presentes. */
static void List(void)
{
    uint8 id; uint32 count=0U; NodeRecord n;
    for(id=0U;id<NODE_COUNT;id++) { Snapshot(id,&n); if(Present(&n)) { ShowNode(id); count++; } }
    snprintf(output,sizeof(output),"IDs presentes=%lu (no distingue motores que compartan ID).\r\n",(unsigned long)count);Print(output);
}

/* Busca IDs 0..62 y sostiene los encontrados. */
static void Scan(void)
{
    uint8 id; NodeRecord n; int response;
    Print("Buscando IDs 0..62 (500 kbit/s).\r\n");
    Delay(1200U);
    for(id=0U;id<=MAX_NODE && !abortRequested;id++) {
        Snapshot(id,&n);
        if(!Present(&n) || (n.flags&VOLT_FLAG)==0U) {
            response=QueryVoltage(id,35U);
            if(response<0) {
                Print("Busqueda detenida por fallo TX.\r\n");
                break;
            }
        }
    }
    List();
    if(!abortRequested) {
        Print("BUSCAR: habilitando retencion de los motores con HB y encoder recientes.\r\n");
        HoldAll();
    }
}

/* Cambia el ID de un motor (temporal hasta GUARDAR). */
static void ChangeId(uint8 next)
{
    uint8 old=(uint8)selected;NodeRecord n;uint32 before;int probe;
    if(next==old) {Print("Ese ya es el ID seleccionado.\r\n");return;}
    if(!Ready(old)) return;
    Snapshot(next,&n);
    if(Present(&n)) {Print("Destino ocupado: no se cambia ID.\r\n");return;}
    probe=QueryVoltage(next,150U);
    if(probe<0)return;
    Snapshot(next,&n);
    if(probe==1 || Present(&n)) {Print("Destino respondio: no se cambia ID.\r\n");return;}
    before=n.hbCount;
    if(!Words(old,6U,(uint32)next,0U))return;
    if(!WaitState(next,1U,before,2000U)) {
        selected=-1;
        Print("Cambio no confirmado. Ninguno seleccionado: ejecutar buscar.\r\n");return;
    }
    ratios[next]=ratios[old];selected=(int)next;pendingSave[next]=TRUE;pendingSave[old]=FALSE;
    /* Invalidate old observations only after the new heartbeat is confirmed. */
    IntCtrl_Ip_DisableIrq(FlexCAN0_1_IRQn);
    (void)memset((void *)&nodes[old],0,sizeof(nodes[old]));
    IntCtrl_Ip_EnableIrq(FlexCAN0_1_IRQn);
    snprintf(output,sizeof(output),"ID temporal %u -> %u CONFIRMADO por heartbeat. Seleccionado=%u.\r\n",
        (unsigned)old,(unsigned)next,(unsigned)next);Print(output);
    Print("Sin guardar se pierde al reiniciar el motor. GUARDAR CONFIRMAR guarda TODA la configuracion y reinicia.\r\n");
}

/* Guarda TODA la configuracion del motor en su flash y lo reinicia. */
static void Save(void)
{
    uint8 id=(uint8)selected;const uint8 zeros[8]={0};NodeRecord n;uint32 before;
    if(!Ready(id))return;
    Print("Guardando TODA la configuracion actual del controlador; se reinicia.\r\n");
    if(!Send(id,0x1FU,zeros,0U,FALSE,MB_TX))return;
    Delay(1800U);Snapshot(id,&n);before=n.hbCount;
    if(WaitState(id,1U,before,2500U)) {
        pendingSave[id]=FALSE;
        Print("Motor responde en el ID seleccionado despues del guardado. Verificar persistencia tras cortar/restaurar alimentacion.\r\n");
    } else Print("Sin confirmacion de reinicio; ejecutar buscar. No asumir guardado correcto.\r\n");
}

/* ==============================================================================================
 * 8. TELEMETRIA
 *    Linea @E con posicion, velocidad y estado de cada motor (para la interfaz o la NUC).
 * ============================================================================================== */

/* Telemetria para la interfaz: UNA linea por muestra con todos los motores vistos.
 * @E,<ms>;<id>,<pos_mdeg>,<vel_mdeg_s>,<estado>,<error_hex>,<sostenido>,<edad_enc_ms>,<reductor_x100>;...
 * pos/vel son del eje de SALIDA (si el reductor es desconocido se usa 1).
 * La UART es bloqueante: ~10 ms por linea con 4 motores a 115200; usar <= 20 Hz. */
static void Telemetry(void)
{
    static uint32 last=0U;
    uint32 now,len,age; uint8 id; NodeRecord n; float r,p,v; int w;
    if(teleHz==0U) return;
    now=Millis();
    if((uint32)(now-last) < 1000U/teleHz) return;
    last=now;
    w=snprintf(tele,sizeof(tele),"@E,%lu",(unsigned long)now); len=(uint32)w;
    for(id=0U;id<=MAX_NODE;id++) {
        Snapshot(id,&n);
        if(!Present(&n) || (n.flags&ENC_FLAG)==0U) continue;
        r=ratios[id]>=1.0f?ratios[id]:1.0f;
        p=FloatOf(n.posBits)*360000.0f/r; v=FloatOf(n.velBits)*360000.0f/r;
        if(p>2.0e9f) {p=2.0e9f;} else if(p<-2.0e9f) {p=-2.0e9f;}
        if(v>2.0e9f) {v=2.0e9f;} else if(v<-2.0e9f) {v=-2.0e9f;}
        age=(uint32)(now-n.encTime);
        if(len+70U>=sizeof(tele)) break;
        w=snprintf(tele+len,sizeof(tele)-len,";%u,%ld,%ld,%u,%lX,%u,%lu,%ld",
            (unsigned)id,(long)p,(long)v,(unsigned)n.state,(unsigned long)n.error,
            (unsigned)(held[id]?1U:0U),(unsigned long)age,(long)(r*100.0f));
        if(w<0) break;
        len+=(uint32)w;
    }
    if(len+3U<sizeof(tele)) {tele[len++]='\r';tele[len++]='\n';tele[len]='\0';}
    Print(tele);
}

/* ==============================================================================================
 * 9. CONSOLA: RECEPCION Y COMANDOS
 *    Lee lineas de la UART, verifica tramas $...*HH y ejecuta cada comando.
 *    Para agregar un comando: ponlo en el grupo Cmd_... que corresponda.
 * ============================================================================================== */

/* Interrupcion de la UART: guarda cada byte en la cola. '!' o ESC activan el paro
 * inmediato sin esperar Enter. */
static void UartCallback(const uint8 instance,const Lpuart_Uart_Ip_EventType event,const void *user)
{
    uint32 next;
    (void)user;
    if(event==LPUART_UART_IP_EVENT_RX_FULL) {
        if(uartByte=='!' || uartByte==27U) emergencyPending=TRUE;
        else {
            next=(uartHead+1U)&511U;
            if(next==uartTail) uartOverflow=TRUE;
            else {uartQueue[uartHead]=uartByte;uartHead=next;}
        }
        Lpuart_Uart_Ip_SetRxBuffer(instance,&uartByte,1U);
    } else if(event==LPUART_UART_IP_EVENT_ERROR) uartRxError=TRUE;
}

/* $comando*HH : HH = XOR (en hex) de los caracteres entre '$' y '*'. Si es valida,
 * corta la cadena en '*' y devuelve TRUE. */
static boolean VerificarTrama(char *linea)
{
    char *ast=strrchr(linea,'*'); char *p; uint8 x=0U; char *end; unsigned long hh;
    if(ast==NULL || ast==linea+1 || strlen(ast)!=3U) return FALSE;
    for(p=linea+1;p<ast;p++) x^=(uint8)*p;
    hh=strtoul(ast+1,&end,16);
    if(*end!='\0' || hh!=(unsigned long)x) return FALSE;
    *ast='\0';
    return TRUE;
}

static void PollConsole(void)

{
    uint8 c;
    if(emergencyPending) {
        IntCtrl_Ip_DisableIrq(LPUART6_IRQn);emergencyPending=FALSE;uartTail=uartHead;IntCtrl_Ip_EnableIrq(LPUART6_IRQn);
        inputLength=0U;inputOverflow=FALSE;StopSelected(TRUE);if(!busy)Prompt();return;
    }
    if(uartOverflow || uartRxError) {
        boolean restart=uartRxError;
        IntCtrl_Ip_DisableIrq(LPUART6_IRQn);
        uartOverflow=FALSE;uartRxError=FALSE;uartTail=uartHead;
        IntCtrl_Ip_EnableIrq(LPUART6_IRQn);
        if(restart){(void)Lpuart_Uart_Ip_AbortReceivingData(UART_INST);(void)Lpuart_Uart_Ip_AsyncReceive(UART_INST,&uartByte,1U);}
        inputLength=0U;inputOverflow=TRUE;
        Print("UART saturada/error: linea descartada; enviar Enter y repetir.\r\n");
        if(busy)StopSelected(TRUE);
        return;
    }
    if(uartTail==uartHead)return;
    c=uartQueue[uartTail];uartTail=(uartTail+1U)&511U;
    ultimoRx=Millis();                       /* cualquier byte alimenta el watchdog */
    if(c=='\r' || c=='\n') {
        if(inputLength==0U && !inputOverflow)return;
        Print("\r\n");
        if(inputOverflow){inputLength=0U;inputOverflow=FALSE;Print("Linea demasiado larga: descartada completa.\r\n");}
        else {
            input[inputLength]='\0';inputLength=0U;
            if(wdDisparado){wdDisparado=FALSE;Print("[WD] Comunicacion restablecida.\r\n");}
            if(input[0]=='$') {
                if(VerificarTrama(input)) Dispatch(input+1);
                else Print("$ERR,CHECKSUM\r\n");
            } else Dispatch(input);
        }
        if(!busy)Prompt();
        return;
    }
    if(c==8U || c==127U){if(!inputOverflow && inputLength>0U){inputLength--;if(echoOn)Print("\b \b");}return;}
    if(c<32U || c>126U)return;
    if(inputOverflow)return;
    if(inputLength<sizeof(input)-1U){input[inputLength++]=(char)c;if(echoOn)(void)Lpuart_Uart_Ip_SyncSend(UART_INST,&c,1U,1000000U);}
    else inputOverflow=TRUE;
}

/* Imprime el indicador de la consola. */
static void Prompt(void)
{
    if(selected<0)Print("\r\nCAN[sin seleccionar]> ");
    else {snprintf(output,sizeof(output),"\r\nCAN[%d%s]> ",selected,pendingSave[selected]?",ID temporal":"");Print(output);}
}

/* Lista de comandos. */
static void Help(void)
{
    Print("\r\n=== CONSOLA GIM: AUTO-BLOQUEO / PARO / MULTI / TELEMETRIA ===\r\n"
          "(auto)                Todo motor detectado se BLOQUEA en su posicion\r\n"
          "buscar                Consultar IDs 0..62 y SOSTENER los encontrados\r\n"
          "sostener              Sostener TODOS y reactivar auto-bloqueo\r\n"
          "soltar                IDLE de TODOS (pueden caer) y apagar auto-bloqueo\r\n"
          "lista                 Ver IDs presentes\r\n"
          "usar <id>              Elegir un motor para comandos individuales\r\n"
          "estado                Estado del seleccionado\r\n"
          "reductor <relacion>   Relacion motor/salida del seleccionado\r\n"
          "mover <grados>        Mover seleccionado, seguir sosteniendo\r\n"
          "mover todos <grados>  Mover todos a la vez, llegan juntos\r\n"
          "multi <id> <g> [<id> <g>..]  Hasta 4 motores a la vez (ningun eje baja de VELMIN)\r\n"
          "perfil <g/s> <g/s2>   Velocidad/aceleracion de salida (1..60, 1..120)\r\n"
          "velmin [<g/s>]        Velocidad minima por eje (6; 0 = todos llegan juntos)\r\n"
          "gravedad [on|off]     Compensacion de gravedad (factor <0..1.5> [0.75], carga <kg>)\r\n"
          "tiempos               Diagnostico: tiempos del ciclo de la NXP (y los pone en cero)\r\n"
          "traza on|off          Imprime cada segundo que hizo la NXP (ciclos, tareas, CAN, trayectoria)\r\n"
          "inicio                Homing: brazo en reposo -> q1..q4 = 0 (INICIO REPETIR para rehacer)\r\n"
          "angulos               Ver q1..q4 en mdeg desde el reposo\r\n"
          "--- Homing con sensores Hall (J1 PTD2, J2 PTD3, J3 PTC11, J4 PTA3) ---\r\n"
          "hall                  Estado de los 4 sensores (y angulo si hay cero)\r\n"
          "hall monitor on|off   Mostrar cada cambio de un sensor con su angulo\r\n"
          "probar <n> <grados>   Mover SOLO la articulacion n (max 5 grados), para pruebas\r\n"
          "calibracion           Parametros del homing\r\n"
          "homing <1..4>         Referenciar una articulacion\r\n"
          "homing todos          J4 -> J3 -> J2 -> J1 (negativo y, si no, positivo; max 45 g c/u)\r\n"

          "referencias           Posiciones de referencia guardadas\r\n"
          "ir trabajo            Pose de trabajo (solo con el homing completo)\r\n"
          "choques               Estado de la proteccion y revision de la postura actual\r\n"
          "libre confirmar       APAGA la proteccion de choques (LED rojo parpadea)\r\n"
          "proteger              Vuelve a encender la proteccion de choques\r\n"
          "--- Brazo (pinza paralela al piso; q4 lo calcula la NXP) ---\r\n"
          "trabajo               Reposo -> pose de trabajo (codo abajo)\r\n"
          "preparar              (DESACTIVADO: los movimientos los planea la NUC)\r\n"
          "xyz <x> <y> <z>       Centro de los dedos a ese punto [mm, base; piso z=-74]\r\n"
          "q <q1> <q2> <q3>      Angulos absolutos desde el reposo [grados]\r\n"
          "donde                 Angulos, posicion del TCP e inclinacion de la pinza\r\n"
          "reposo                Regresa al reposo (por LISTA y TRABAJO)\r\n"
          "paralelo on|off       Pinza paralela automatica (on al encender)\r\n"
          "--- Pinza (servo en PTA2) ---\r\n"
          "pinza                 Posicion actual\r\n"
          "pinza abrir | cerrar  Abrir (130) / cerrar (40); se cambian en PINZA_ABIERTA/CERRADA\r\n"
          "pinza <0..180>        Posicion logica\r\n"
          "tele <hz>             Telemetria @E de encoders (0=apagada, max 20)\r\n"
          "eco <0|1>             Eco de lo tecleado (la interfaz usa 0)\r\n"
          "vel <grados/s> <ms>   Velocidad temporal; luego intenta sostener\r\n"
          "parar                 Congela TODOS sin liberar\r\n"
          "paro / rearmar        Paro ENCLAVADO (igual que SW2) / liberarlo (igual que SW3)\r\n"
          "wd <ms>               Watchdog de comunicacion (0 = apagado, 100..5000)\r\n"
          "seg                   Estado de paro, watchdog y botones\r\n"
          "tasas                 Diagnostico: mensajes/s de cada motor y errores CAN (2 s)\r\n"
          "$comando*HH           Comando con verificacion (HH = XOR hex entre $ y *)\r\n"
          "!                     Cancela movimiento y congela TODOS (sin Enter)\r\n"
          "id <nuevo> unico      Cambia ID temporal del seleccionado\r\n"
          "guardar confirmar     Guarda configuracion completa del motor\r\n"
          "bus / recuperar       Diagnostico / reinicio de CAN\r\n"
          "ganancias <id> <p> <v> <i>  Ganancias del motor (RAM): pos, vel, integrador\r\n"
          "Nunca sustituye freno fisico. NO probar bajo peso suspendido.\r\n");
}

/* ---- 9.1 Separar la linea en palabras (y pasarlas a minusculas) ------------------------- */
static uint32 SepararArgumentos(char *linea, char **args, uint32 max)
{
    uint32 argc=0U; char *p=linea;
    while(*p!='\0') {
        while(isspace((unsigned char)*p))p++;
        if(*p=='\0')break;
        if(argc>=max){Print("Demasiados argumentos.\r\n");return 0U;}
        args[argc++]=p;
        while(*p!='\0' && !isspace((unsigned char)*p)){*p=(char)tolower((unsigned char)*p);p++;}
        if(*p!='\0')*p++='\0';
    }
    return argc;
}

/* ---- 9.2 Comandos que se aceptan SIEMPRE, aunque haya una operacion en curso -------------
 *   parar | paro | eco <0|1> | tele <hz>                                                      */
static boolean Cmd_SiempreAceptados(char **args, uint32 argc)
{
    float value;
    if(strcmp(args[0],"parar")==0 && (argc==1U || (argc==2U && strcmp(args[1],"todos")==0))) {
        StopSelected(TRUE);return TRUE;   /* PARAR siempre congela TODOS (mas seguro) */
    }
    if(strcmp(args[0],"paro")==0 && argc==1U) {
        if(!paroActivo){paroActivo=TRUE;Print("[PARO] Activado por comando: ejes sostenidos.\r\n");}
        StopSelected(TRUE);return TRUE;
    }
    /* Inofensivos: la interfaz los manda al conectar, a veces durante el auto-bloqueo. */
    if(strcmp(args[0],"eco")==0 && argc==2U && (strcmp(args[1],"0")==0 || strcmp(args[1],"1")==0)) {
        echoOn=(args[1][0]=='1');Print(echoOn?"Eco activado.\r\n":"Eco apagado.\r\n");return TRUE;
    }
    if(strcmp(args[0],"tele")==0 && argc==2U && ParseFloat(args[1],0.0f,20.0f,&value)) {
        teleHz=(uint32)value;
        snprintf(output,sizeof(output),"Telemetria a %lu Hz.\r\n",(unsigned long)teleHz);Print(output);return TRUE;
    }
    return FALSE;
}

/* ---- 9.3 Seguridad: rearmar | wd <ms> | seg ---------------------------------------------- */
static boolean Cmd_Seguridad(char **args, uint32 argc)
{
    float value;
    if(strcmp(args[0],"rearmar")==0 && argc==1U){Rearmar();return TRUE;}
    if(strcmp(args[0],"wd")==0 && argc==2U && ParseFloat(args[1],0.0f,5000.0f,&value)) {
        wdMs=(uint32)value; ultimoRx=Millis(); wdDisparado=FALSE;
        if(wdMs==0U) Print("Watchdog apagado.\r\n");
        else {
            if(wdMs<100U) wdMs=100U;
            snprintf(output,sizeof(output),"Watchdog: detiene y sostiene si no llega nada en %lu ms.\r\n",(unsigned long)wdMs);
            Print(output);
        }
        return TRUE;
    }
    if(strcmp(args[0],"seg")==0 && argc==1U) {
        snprintf(output,sizeof(output),"PARO=%s WD=%lu ms%s SW2=%s SW3=%s ticks50Hz=%lu\r\n",
            paroActivo?"ACTIVO":"no",(unsigned long)wdMs,wdDisparado?" (DISPARADO)":"",
            btnParoCuenta?"presionado":"suelto",btnRearmeCuenta?"presionado":"suelto",(unsigned long)tick50Cuenta);
        Print(output);return TRUE;
    }
    return FALSE;
}

/* ---- 9.4 Generales: ayuda | perfil <g/s> <g/s2> | sostener | soltar ---------------------- */
static boolean Cmd_Generales(char **args, uint32 argc)
{
    float value;
    if(strcmp(args[0],"ayuda")==0 && argc==1U){Help();return TRUE;}
    if(strcmp(args[0],"perfil")==0 && argc==3U) {
        float a;
        if(ParseFloat(args[1],1.0f,60.0f,&value) && ParseFloat(args[2],1.0f,120.0f,&a)) {
            moveSpeed=value;moveAccel=a;
            snprintf(output,sizeof(output),"Perfil: %ld g/s, %ld g/s2 (salida).\r\n",(long)moveSpeed,(long)moveAccel);
            Print(output);return TRUE;
        }
    }
    if(strcmp(args[0],"velmin")==0 && (argc==1U || argc==2U)) {   /* 2-dic */
        if(argc==2U) {
            if(!ParseFloat(args[1],0.0f,20.0f,&value)) { Print("Uso: velmin <0..20> (grados/s; 0 = todos llegan juntos)\r\n"); return TRUE; }
            velMin=value;
        }
        snprintf(output,sizeof(output),"Velocidad minima por eje: %ld.%01ld g/s%s\r\n",(long)velMin,(long)(velMin*10.0f)%10L,
                 (velMin>0.0f)?" (el eje con poco recorrido llega antes; la pinza sigue paralela)":" (APAGADA: todos llegan juntos)");
        Print(output); return TRUE;
    }
    if(strcmp(args[0],"traza")==0 && argc==2U && (strcmp(args[1],"on")==0 || strcmp(args[1],"off")==0)) {
        trazaOn=(boolean)(strcmp(args[1],"on")==0); trzUlt=Millis();
        Print(trazaOn?"[TRAZA] Encendida: un resumen por segundo de lo que hace la NXP.\r\n":"[TRAZA] Apagada.\r\n");
        return TRUE;
    }
    if(strcmp(args[0],"tiempos")==0 && argc==1U) {
        snprintf(output,sizeof(output),"[TIEMPOS] Service(): max %lu us | hueco max entre Service(): %lu us\r\n"
                 "[TIEMPOS] Trayectoria con gravedad: %lu puntos enviados | hueco max %lu ms (objetivo 10 ms)\r\n",
                 (unsigned long)diagMaxServUs,(unsigned long)diagMaxHuecoUs,(unsigned long)diagEnvios,(unsigned long)diagMaxEnvioMs);
        Print(output);
        diagMaxServUs=0U; diagMaxHuecoUs=0U; diagEnvios=0U; diagMaxEnvioMs=0U;
        Print("[TIEMPOS] Contadores en cero.\r\n");
        return TRUE;
    }
    if(strcmp(args[0],"gravedad")==0) {
        if(argc==1U){MostrarGravedad();return TRUE;}
        if(argc==2U && strcmp(args[1],"on")==0) {
            uint32 k; uint8 id;
            for(k=1U;k<N_EJES;k++) {            /* motores que quedaron en trayectoria: pasar a sostener directo */
                id=EJE_ID[k];
                if(held[id] && posCmdOk[id] && modoCtrl[id]==3U && modoEntrada[id]==5U) { (void)Words(id,0x0BU,3U,1U); (void)Floats(id,0x0CU,posCmd[id],0.0f); }
            }
            gravOn=TRUE; gravUltimo=0U; Print("[GRAVEDAD] Encendida.\r\n"); return TRUE;
        }
        if(argc==2U && strcmp(args[1],"off")==0){gravOn=FALSE;GravedadApagar();Print("[GRAVEDAD] Apagada (par adicional = 0).\r\n");return TRUE;}
        if(argc==3U && strcmp(args[1],"factor")==0 && ParseFloat(args[2],0.0f,1.5f,&value)){gravFactor=value;MostrarGravedad();return TRUE;}
        if(argc==3U && strcmp(args[1],"carga")==0 && ParseFloat(args[2],0.0f,2.0f,&value)){gravCarga=value;MostrarGravedad();return TRUE;}
        Print("Uso: gravedad | gravedad on|off | gravedad factor <0..1.5> | gravedad carga <kg>\r\n"); return TRUE;
    }
    if(strcmp(args[0],"inicio")==0) {
        if(ceroHecho && !(argc==2U && strcmp(args[1],"repetir")==0)) {
            Print("Ya hay cero. Para rehacerlo (brazo en reposo): INICIO REPETIR\r\n"); return TRUE;
        }
        busy=TRUE; (void)Inicio(); busy=FALSE; abortRequested=FALSE; return TRUE;
    }
    if(strcmp(args[0],"angulos")==0 && argc==1U){MostrarQ();return TRUE;}
    if(strcmp(args[0],"choques")==0 && argc==1U){MostrarChoques();return TRUE;}
    if(strcmp(args[0],"libre")==0) {
        if(argc==2U && strcmp(args[1],"confirmar")==0) {
            protegido=FALSE;
            Print("[LIBRE] Proteccion de choques APAGADA (LED rojo parpadea). Solo para sacar el brazo\r\n"
                  "        de una postura atorada o sin cero. Volver con PROTEGER o INICIO.\r\n");
        } else Print("LIBRE CONFIRMAR apaga la proteccion de choques. Usalo con cuidado.\r\n");
        return TRUE;
    }
    if(strcmp(args[0],"proteger")==0 && argc==1U) {
        protegido=TRUE; Print("Proteccion de choques ENCENDIDA.\r\n");
        if(!ceroHecho) Print("Ojo: sin cero el brazo no se puede mover hasta hacer INICIO.\r\n");
        return TRUE;
    }
    if(strcmp(args[0],"sostener")==0 && argc==1U){busy=TRUE;autoHold=TRUE;HoldAll();busy=FALSE;return TRUE;}
    if(strcmp(args[0],"soltar")==0 && argc==1U){busy=TRUE;ReleaseAll();busy=FALSE;return TRUE;}
    return FALSE;
}

/* ---- 9.5 Diagnostico: lista | buscar | usar <id> | bus | tasas | recuperar ---------------- */
static boolean Cmd_Diagnostico(char **args, uint32 argc)
{
    uint8 id;
    if(strcmp(args[0],"lista")==0 && argc==1U){List();return TRUE;}
    if(strcmp(args[0],"buscar")==0 && argc==1U){busy=TRUE;Scan();busy=FALSE;return TRUE;}
    if(strcmp(args[0],"usar")==0 && argc==2U && ParseId(args[1],&id)) {
        NodeRecord n;Snapshot(id,&n);busy=TRUE;
        if(!Present(&n))(void)QueryVoltage(id,150U);
        busy=FALSE;Snapshot(id,&n);
        if(!Present(&n)){Print("Ese ID no respondio. Seleccion anterior conservada.\r\n");return TRUE;}
        selected=(int)id;ShowNode(id);
        if(ratios[id]<1.0f)Print("Reductor desconocido: indicar reductor <relacion> antes de mover.\r\n");
        return TRUE;
    }
    if(strcmp(args[0],"bus")==0 && argc==1U){
        snprintf(output,sizeof(output),"RX=%lu rearme_fallos=%lu ESR=%08lX TEC=%u REC=%u FXOSC=16MHz CAN=500k\r\n",
            (unsigned long)rxTotal,(unsigned long)rearmFailures,(unsigned long)FlexCAN_Ip_GetErrorStatus(CAN_INST),
            (unsigned)FlexCAN_Ip_GetControllerTxErrorCounter(CAN_INST),
            (unsigned)FlexCAN_Ip_GetControllerRxErrorCounter(CAN_INST));Print(output);
        snprintf(output,sizeof(output),"RX por buzon MB1..MB6: %lu %lu %lu %lu %lu %lu (si MB2..MB6 reciben, antes se perdian tramas)\r\n",
            (unsigned long)rxPorBuzon[0],(unsigned long)rxPorBuzon[1],(unsigned long)rxPorBuzon[2],
            (unsigned long)rxPorBuzon[3],(unsigned long)rxPorBuzon[4],(unsigned long)rxPorBuzon[5]);
        Print(output);
        snprintf(output,sizeof(output),"TX perdidas por motor: ID1=%lu ID2=%lu ID3=%lu ID4=%lu (desde el arranque)\r\n",
            (unsigned long)txFallosNodo[1],(unsigned long)txFallosNodo[2],(unsigned long)txFallosNodo[3],(unsigned long)txFallosNodo[4]);
        Print(output);return TRUE;
    }
    /* 1-dic (rev): GANANCIAS <id> <pos_gain> <vel_gain> <vel_int_gain>  (CANSimple 0x1A y 0x1B).
     * Unidades del controlador del motor: pos_gain [(vueltas/s)/vuelta], vel_gain [N*m/(vueltas/s)],
     * vel_int_gain [N*m/vuelta]. Quedan en RAM: GUARDAR CONFIRMAR las grabaria en el motor.
     * Para quitar oscilacion: bajar primero vel_int_gain, luego pos_gain, en pasos de ~20%. */
    if(strcmp(args[0],"ganancias")==0 && argc==5U && ParseId(args[1],&id)) {
        float pg,vg,vi; NodeRecord n; Snapshot(id,&n);
        if(!ParseFloat(args[2],0.0f,500.0f,&pg) || !ParseFloat(args[3],0.0f,10.0f,&vg) || !ParseFloat(args[4],0.0f,100.0f,&vi)) {
            Print("Uso: ganancias <id> <pos_gain 0..500> <vel_gain 0..10> <vel_int_gain 0..100>\r\n"); return TRUE;
        }
        if(!FreshHb(&n)){Print("Ese motor no responde.\r\n");return TRUE;}
        busy=TRUE;
        if(Floats(id,0x1AU,pg,0.0f) && Floats(id,0x1BU,vg,vi))
             snprintf(output,sizeof(output),"[GANANCIAS] ID=%u pos=%ld/1000 vel=%ld/1000 int=%ld/1000 (en RAM del motor)\r\n",
                      (unsigned)id,(long)(pg*1000.0f),(long)(vg*1000.0f),(long)(vi*1000.0f));
        else snprintf(output,sizeof(output),"[GANANCIAS] ID=%u: fallo al enviar.\r\n",(unsigned)id);
        Print(output); busy=FALSE; return TRUE;
    }
    if(strcmp(args[0],"tasas")==0 && argc==1U) {
        /* Mensajes por segundo de cada motor durante 2 s. */
        static uint32 hb0[NODE_COUNT], enc0[NODE_COUNT];
        uint32 t0, rx0, dt, k; uint8 tec0, rec0;
        busy=TRUE;
        for(k=0U;k<NODE_COUNT;k++){hb0[k]=nodes[k].hbCount;enc0[k]=nodes[k].encCount;}
        rx0=rxTotal; tec0=FlexCAN_Ip_GetControllerTxErrorCounter(CAN_INST); rec0=FlexCAN_Ip_GetControllerRxErrorCounter(CAN_INST);
        t0=Millis();
        while((uint32)(Millis()-t0)<2000U) Service();
        dt=Millis()-t0;
        snprintf(output,sizeof(output),"TASAS en %lu ms: tramas totales/s=%lu | TEC %u->%u | REC %u->%u\r\n",
            (unsigned long)dt,(unsigned long)((rxTotal-rx0)*1000U/dt),(unsigned)tec0,
            (unsigned)FlexCAN_Ip_GetControllerTxErrorCounter(CAN_INST),(unsigned)rec0,
            (unsigned)FlexCAN_Ip_GetControllerRxErrorCounter(CAN_INST));
        Print(output);
        for(k=0U;k<NODE_COUNT;k++) {
            uint32 h=nodes[k].hbCount-hb0[k], e=nodes[k].encCount-enc0[k];
            if(h==0U && e==0U && nodes[k].hbCount==0U && nodes[k].encCount==0U) continue;
            snprintf(output,sizeof(output),"  ID=%lu  heartbeat/s=%lu  encoder/s=%lu  (totales HB=%lu ENC=%lu)\r\n",
                (unsigned long)k,(unsigned long)(h*1000U/dt),(unsigned long)(e*1000U/dt),
                (unsigned long)nodes[k].hbCount,(unsigned long)nodes[k].encCount);
            Print(output);
        }
        Print("  Esperado por motor: heartbeat ~10/s, encoder ~100/s.\r\n");
        busy=FALSE; return TRUE;
    }
    if(strcmp(args[0],"recuperar")==0 && argc==1U){
        busy=TRUE;(void)FlexCAN_Ip_Deinit(CAN_INST);
        IntCtrl_Ip_DisableIrq(FlexCAN0_1_IRQn);(void)memset((void *)nodes,0,sizeof(nodes));IntCtrl_Ip_EnableIrq(FlexCAN0_1_IRQn);
        Print(InitCan()?"CAN reiniciado; ejecutar buscar.\r\n":"Fallo al reiniciar CAN.\r\n");busy=FALSE;return TRUE;
    }
    return FALSE;
}

/* ---- 9.6 Movimiento sin seleccionar motor: multi ... | mover todos <g> -------------------- */
static boolean Cmd_MovimientoGrupo(char **args, uint32 argc)
{
    float value;
    if(strcmp(args[0],"multi")==0 && argc>=3U && argc<=9U && (argc%2U)==1U) {
        uint8 mid[5]; float mdeg[5]; uint32 m,cnt=(argc-1U)/2U;
        for(m=0U;m<cnt;m++) {
            if(!ParseId(args[1U+2U*m],&mid[m]) || !ParseFloat(args[2U+2U*m],-180.0f,180.0f,&mdeg[m]) || mdeg[m]==0.0f) {
                Print("Uso: multi <id> <grados> [<id> <grados> ...] (grados != 0, max 4 motores)\r\n");return TRUE;
            }
        }
        if(!AjustarMuneca(mid,mdeg,&cnt)) return TRUE;          /* pinza paralela: agrega q4 */
        busy=TRUE;(void)MoveSet(mid,mdeg,cnt);busy=FALSE;return TRUE;
    }
    if(strcmp(args[0],"mover")==0 && argc==3U && strcmp(args[1],"todos")==0 &&
       ParseFloat(args[2],-180.0f,180.0f,&value) && value!=0.0f) {
        if(paralelo){Print("[PARALELO] MOVER TODOS inclinaria la pinza. Usar MULTI (q4 se calcula solo) o PARALELO OFF.\r\n");return TRUE;}
        busy=TRUE; MoveAll(value);busy=FALSE;return TRUE;
    }
    return FALSE;
}

/* ---- 9.7 Sobre el motor elegido con USAR: estado | reductor | mover | vel | id | guardar -- */
static boolean Cmd_MotorSeleccionado(char **args, uint32 argc)
{
    float value; uint8 id; char *end; unsigned long duration;
    if(strcmp(args[0],"estado")==0 && argc==1U){busy=TRUE;(void)QueryVoltage((uint8)selected,150U);ShowNode((uint8)selected);busy=FALSE;return TRUE;}
    if(strcmp(args[0],"reductor")==0 && argc==2U && ParseFloat(args[1],1.0f,200.0f,&value)) {
        ratios[selected]=value;Print("Reductor configurado solo en la NXP para este ID.\r\n");return TRUE;
    }
    if(strcmp(args[0],"mover")==0 && argc==2U && ParseFloat(args[1],-180.0f,180.0f,&value) && value!=0.0f) {
        uint8 sid[2]; float sdeg[2]; uint32 cnt=1U; sid[0]=(uint8)selected; sdeg[0]=value;
        if(!AjustarMuneca(sid,sdeg,&cnt)) return TRUE;           /* pinza paralela: agrega q4 */
        busy=TRUE;(void)MoveSet(sid,sdeg,cnt);busy=FALSE;return TRUE;
    }
    if(strcmp(args[0],"vel")==0 && argc==3U && ParseFloat(args[1],-7.5f,7.5f,&value) && value!=0.0f && isdigit((unsigned char)args[2][0])) {
        duration=strtoul(args[2],&end,10);
        if(paralelo && selected>=2 && selected<=4){Print("[PARALELO] VEL en q2/q3/q4 inclinaria la pinza. Usar MOVER o PARALELO OFF.\r\n");return TRUE;}
        if(*end=='\0' && duration>=100U && duration<=3000U){busy=TRUE;MoveVelocity(value,(uint32)duration);busy=FALSE;return TRUE;}
    }
    if(strcmp(args[0],"id")==0 && argc==3U && ParseId(args[1],&id) && strcmp(args[2],"unico")==0) {
        busy=TRUE;ChangeId(id);busy=FALSE;return TRUE;
    }
    if(strcmp(args[0],"guardar")==0 && argc==2U && strcmp(args[1],"confirmar")==0) {busy=TRUE;Save();busy=FALSE;return TRUE;}
    return FALSE;
}

/* ---- 9.7c Homing con sensores Hall ---------------------------------------------------------- */
static boolean Cmd_Homing(char **args, uint32 argc)
{
    float g; uint8 n;
    if(strcmp(args[0],"hall")==0) {
        if(argc==1U){MostrarHall();return TRUE;}
        if(argc==3U && strcmp(args[1],"monitor")==0) {
            if(strcmp(args[2],"on")==0){hallMonitor=TRUE;Print("Monitor Hall: cada cambio se muestra.\r\n");return TRUE;}
            if(strcmp(args[2],"off")==0){hallMonitor=FALSE;Print("Monitor Hall apagado.\r\n");return TRUE;}
        }
        Print("Uso: hall | hall monitor on|off\r\n"); return TRUE;
    }
    if(strcmp(args[0],"calibracion")==0 && argc==1U){MostrarCalibracion();return TRUE;}
    if(strcmp(args[0],"referencias")==0 && argc==1U){MostrarReferencias();return TRUE;}
    if(strcmp(args[0],"ir")==0 && argc==2U && strcmp(args[1],"trabajo")==0){busy=TRUE;IrTrabajoHoming();busy=FALSE;return TRUE;}
    if(strcmp(args[0],"homing")==0 && (argc==2U || argc==3U)) {
        boolean rep_=(boolean)(argc==3U && strcmp(args[2],"reposo")==0);
        if(argc==3U && !rep_){Print("Uso: homing <1..4|todos> [reposo]\r\n");return TRUE;}
        if(strcmp(args[1],"todos")==0){busy=TRUE;HomingTodos(rep_);busy=FALSE;abortRequested=FALSE;return TRUE;}
        if(args[1][0]>='1' && args[1][0]<='4' && args[1][1]=='\0') {
            n=(uint8)(args[1][0]-'0'); busy=TRUE; HomingUno((uint32)(n-1U),rep_); busy=FALSE; abortRequested=FALSE; return TRUE;
        }
        Print("Uso: homing <1..4|todos>\r\n"); return TRUE;
    }
    if(strcmp(args[0],"probar")==0) {
        if(argc==3U && args[1][0]>='1' && args[1][0]<='4' && args[1][1]=='\0' && ParseFloat(args[2],-PROBAR_MAX_GRADOS,PROBAR_MAX_GRADOS,&g))
            {busy=TRUE;Probar((uint32)(args[1][0]-'1'),g);busy=FALSE;}
        else Print("Uso: probar <1..4> <grados -5..5>   (mueve solo esa articulacion)\r\n");
        return TRUE;
    }
    return FALSE;
}

/* ---- 9.7b Brazo: cinematica y pinza paralela ---------------------------------------------- */
static boolean Cmd_Brazo(char **args, uint32 argc)
{
    float a,b,c;
    if(strcmp(args[0],"pinza")==0) {
        if(argc==1U){MostrarPinza();return TRUE;}
        if(argc==2U) {
            if(paroActivo){Print("PARO activo: rearmar antes de mover la pinza.\r\n");return TRUE;}
            if(strcmp(args[1],"abrir")==0){PinzaA(PINZA_ABIERTA);return TRUE;}
            if(strcmp(args[1],"cerrar")==0){PinzaA(PINZA_CERRADA);return TRUE;}
            if(ParseFloat(args[1],(float)PINZA_MIN,(float)PINZA_MAX,&a)){PinzaA((uint32)(a+0.5f));return TRUE;}
        }
        snprintf(output,sizeof(output),"Uso: pinza | pinza abrir | pinza cerrar | pinza <%lu..%lu>\r\n",
                 (unsigned long)PINZA_MIN,(unsigned long)PINZA_MAX);
        Print(output); return TRUE;
    }
    if(strcmp(args[0],"donde")==0 && argc==1U){Donde();return TRUE;}
    if(strcmp(args[0],"paralelo")==0 && argc==2U) {
        if(strcmp(args[1],"on")==0){paralelo=TRUE;Print("Pinza paralela: ENCENDIDO (q4 lo calcula la NXP).\r\n");return TRUE;}
        if(strcmp(args[1],"off")==0){paralelo=FALSE;Print("Pinza paralela: APAGADO. q4 se mueve a mano; la pinza puede inclinarse.\r\n");return TRUE;}
    }
    if(strcmp(args[0],"trabajo")==0 && argc==1U){busy=TRUE;IrTrabajo();busy=FALSE;return TRUE;}
    if(strcmp(args[0],"preparar")==0 && argc==1U){busy=TRUE;Preparar();busy=FALSE;return TRUE;}
    if(strcmp(args[0],"reposo")==0 && argc==1U){busy=TRUE;IrReposo();busy=FALSE;return TRUE;}
    if(strcmp(args[0],"q")==0 && argc==4U) {
        if(ParseFloat(args[1],-90.0f,90.0f,&a) && ParseFloat(args[2],-180.0f,0.0f,&b) && ParseFloat(args[3],-315.0f,0.0f,&c))
            {busy=TRUE;IrAngulos(a,b,c);busy=FALSE;}
        else Print("Uso: q <q1 -90..90> <q2 -180..0> <q3 -315..0>  (grados; q4 automatico)\r\n");
        return TRUE;
    }
    if(strcmp(args[0],"xyz")==0 && argc==4U) {
        if(ParseFloat(args[1],-1100.0f,1100.0f,&a) && ParseFloat(args[2],-1100.0f,1100.0f,&b) && ParseFloat(args[3],-74.0f,1300.0f,&c))
            {busy=TRUE;IrXYZ(a,b,c);busy=FALSE;}
        else Print("Uso: xyz <x> <y> <z>  (mm, marco de la base; el piso esta en z = -74)\r\n");
        return TRUE;
    }
    return FALSE;
}

/* ---- 9.8 Despachador: decide que grupo atiende cada comando ------------------------------
 *   El ORDEN importa: primero lo que se acepta siempre, luego los bloqueos (ocupado, paro),
 *   luego cada grupo. Un comando que no coincide con nada termina en el mensaje de error.     */
static void Dispatch(char *command)
{
    char *args[10]; uint32 argc=SepararArgumentos(command,args,10U);
    if(argc==0U) return;

    if(Cmd_SiempreAceptados(args,argc)) return;

    /* Bloqueos */
    if(busy){Print("Ocupado: solo PARAR, PARO o ! durante una operacion.\r\n");return;}
    if(paroActivo && (strcmp(args[0],"mover")==0 || strcmp(args[0],"multi")==0 || strcmp(args[0],"vel")==0 ||
                      strcmp(args[0],"inicio")==0 || strcmp(args[0],"trabajo")==0 || strcmp(args[0],"preparar")==0 ||
                      strcmp(args[0],"reposo")==0 || strcmp(args[0],"q")==0 || strcmp(args[0],"xyz")==0 ||
                      strcmp(args[0],"homing")==0 || strcmp(args[0],"probar")==0 || strcmp(args[0],"ir")==0)) {
        Print("PARO activo: rearmar con SW3 o REARMAR antes de mover.\r\n");return;
    }

    if(Cmd_Seguridad(args,argc)) return;
    abortRequested=FALSE;                /* desde aqui, una orden nueva limpia la cancelacion */
    if(Cmd_Generales(args,argc)) return;
    if(Cmd_Diagnostico(args,argc)) return;
    if(Cmd_Homing(args,argc)) return;
    if(Cmd_Brazo(args,argc)) return;
    if(Cmd_MovimientoGrupo(args,argc)) return;

    /* Lo que sigue necesita un motor elegido con USAR */
    if(selected<0){Print("Sin motor seleccionado. Primero buscar y usar <id>.\r\n");return;}
    if(Cmd_MotorSeleccionado(args,argc)) return;

    /* Ningun grupo lo atendio */
    if(strcmp(args[0],"guardar")==0)Print("Usar GUARDAR CONFIRMAR: guarda todos los parametros actuales (no solo ID) y reinicia.\r\n");
    else if(strcmp(args[0],"id")==0)Print("Usar ID <0..62> UNICO; primero aislar motores si comparten ID.\r\n");
    else Print("Comando/argumentos invalidos. Usar ayuda.\r\n");
}

/* ==============================================================================================
 * 10. PROGRAMA PRINCIPAL
 *    Inicializacion y lazo cooperativo.
 * ============================================================================================== */

/* Inicializa todo y corre el lazo principal. */
int main(void)
{
    if(Clock_Ip_Init(&Clock_Ip_aClockConfig[0])!=CLOCK_IP_SUCCESS)for(;;){}
    Siul2_Port_Ip_Init(NUM_OF_CONFIGURED_PINS_PortContainer_0_BOARD_InitPeripherals,
        g_pin_mux_InitConfigArr_PortContainer_0_BOARD_InitPeripherals);
    IntCtrl_Ip_Init(&IntCtrlConfig_0);
    uartConfig=Lpuart_Uart_Ip_xHwConfigPB_6;
    uartConfig.Callback=UartCallback;
    Lpuart_Uart_Ip_Init(UART_INST,&uartConfig);
    DEMCR|=1UL<<24U;DWT_CYCCNT=0U;DWT_CTRL|=1UL;lastCycles=DWT_CYCCNT;
    IP_SIUL2->MSCR[87U]|=SIUL2_MSCR_IBE_MASK;                        /* PTC23 (ERR del transceptor CAN) como entrada */
    Siul2_Dio_Ip_WritePin(PTC_H_HALF,4U,1U);Siul2_Dio_Ip_WritePin(PTC_H_HALF,5U,1U); /* PTC20/21: STB y EN del TJA1043 -> CAN activo */
    /* Relaciones de reducción por motor */
    ratios[1] = 48.0f;
    ratios[2] = 48.0f;
    ratios[3] = 48.0f;
    ratios[4] = 48.0f;
    if(!InitCan()){Print("ERROR: no inicia CAN.\r\n");for(;;){}}
    if(Lpuart_Uart_Ip_AsyncReceive(UART_INST,&uartByte,1U)!=LPUART_UART_IP_STATUS_SUCCESS) {
        Print("ERROR: no inicia RX UART.\r\n");for(;;){}
    }
    /* PIT0 canal 0: interrupcion cada 20 ms (Tick50Hz_Callback) */
    Pit_Ip_Init(0U,&PIT_0_InitConfig_PB);
    Pit_Ip_InitChannel(0U,PIT_0_CH_0);
    Pit_Ip_EnableChannelInterrupt(0U,0U);
    if(Pit_Ip_StartChannel(0U,0U,PIT_CUENTA_20MS)!=PIT_IP_SUCCESS) Print("ERROR: no inicia PIT0.\r\n");
    Led(LED_ROJO_PIN,FALSE); Led(LED_AZUL_PIN,FALSE); Led(LED_VERDE_PIN,FALSE);
    PinzaInit();                                                     /* PWM del servo en PTA2 */
    ultimoRx=Millis();

    Help();Print("AUTO-BLOQUEO ACTIVO: cada motor detectado se sostiene en su posicion.\r\n");
    Prompt();
    /* Lazo cooperativo: consola (incluye paro '!'), telemetria, vigilancia y auto-bloqueo. */
    for(;;){Service();if(!busy){MonitorHeld();AutoHold();}}
}
