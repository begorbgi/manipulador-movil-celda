/* TLALOC v32 (1-dic): bateria. Si el ADC (divisor en PTA13) no da dato valido, tlaloc/status
 *   usa el voltaje que miden las RoboClaw. Nuevos campos: batt_src ("adc", "roboclaw" o
 *   "ninguna"), batt_rc_mV (RoboClaw) y batt_adc_inst_mV (ultima conversion del ADC aunque
 *   este fuera de rango: 0 = el ADC no convierte), para diagnosticar desde ROS.
 *   Solo cambia el JSON de status (y motor_output.c guarda la lectura de las RoboClaw).
 * TLALOC v30 (26-nov): las cuentas Omron se leen justo antes de publicar tlaloc/encoders,
 *   para que uptime_ms corresponda al instante de la lectura (antes podian tener hasta 10 ms
 *   de retraso -> ruido en la velocidad calculada en ROS). Solo cambia OmronMqttPoll.
 * TLALOC v29 (26-nov): robot volteado (ruedas en X). Omron reasignados por posicion:
 *   FL=idx1(-1) FR=idx0(+1) RL=idx3(-1) RR=idx2(+1), medido con la prueba integral v3.
 *   Va junto con motor_output.c v29 (traseras: RL=0x81 M2, RR=0x81 M1, signo +1).
 * TLALOC v28 (24-nov): main normal (proyecto 30) + recuperacion de la IMU con reconfiguracion.
 * TLALOC: Ethernet + lwIP MQTT status test (motors off).
 * PHY link can need ~4 seconds to become UP.
 */
#include "Mcal.h"
#include "Clock_Ip.h"
#include "Clock_Ip_PBcfg.h"
#include "Siul2_Port_Ip.h"
#include "Siul2_Port_Ip_Cfg.h"
#include "Siul2_Dio_Ip.h"
#include "Siul2_Dio_Ip_Cfg.h"
#include "IntCtrl_Ip.h"
#include "IntCtrl_Ip_Cfg.h"
#include "Lpuart_Uart_Ip.h"
#include "Lpuart_Uart_Ip_Sa_PBcfg.h"
#include "Eth_43_GMAC_PBcfg.h"
#include "Eth_43_GMAC.h"
#include "Gmac_Ip.h"
#include "tiempo.h"
#include "tlaloc_netif.h"
#include "tlaloc_network_config.h"
#include "lwip/init.h"
#include "lwip/timeouts.h"
#include "lwip/ip4_addr.h"
#include "lwip/netif.h"
#include "lwip/apps/mqtt.h"
#include "lwip/ip_addr.h"
#include "lwip/stats.h"
#include "netif/ethernet.h"
#include <string.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include "mecanum.h"
#include "motor_output.h"
#include "bateria.h"   /* v25: voltaje por ADC (divisor) en PTA13 */
#include "omron_encoders.h"
#include "Lpi2c_Ip.h"
#include "Lpi2c_Ip_Sa_PBcfg.h"

#define UART_DEBUG 6U
#define PHY_RESET_PIN 5U
static void Log(const char *s) { (void)Lpuart_Uart_Ip_SyncSend(UART_DEBUG,(const uint8*)s,(uint32)strlen(s),1000000U); }

/* lwIP requires a monotonic millisecond clock. DWT wraps after ~26.8 s at 160 MHz.
 * Poll sys_now() frequently; elapsed-cycle subtraction handles wraps. */
static uint32_t last_cycles=0U, elapsed_remainder=0U, elapsed_ms=0U;
u32_t sys_now(void)
{
    uint32_t now=Tiempo_Ciclos();
    uint32_t delta=now-last_cycles;
    uint32_t milliseconds=delta/160000U;
    uint32_t remainder=delta%160000U;
    elapsed_remainder+=remainder;
    if(elapsed_remainder>=160000U) { elapsed_remainder-=160000U; milliseconds++; }
    elapsed_ms+=milliseconds;
    last_cycles=now;
    return elapsed_ms;
}

/* MQTT: bare-metal, all lwIP calls and callbacks run in main's context. */
#define MQTT_BROKER_PORT 1883U
#define MQTT_RETRY_MS 15000U
#define MQTT_INITIAL_DELAY_MS 15000U
#define MQTT_STATUS_MS 1000U   /* status cada 1 s (antes 5 s) para que ROS vea pronto el paro */
#define OMRON_POLL_MS 10U
#define OMRON_MQTT_MS 20U
#define OMRON_MQTT_TOPIC "tlaloc/encoders"
/* v26: signo para que "rueda hacia ADELANTE" = cuentas POSITIVAS en las 4 ruedas.
 * Medido 18-nov (2a prueba, firmware normal): crudas izquierda -, derecha + al ir adelante.
 * CPR medido ~2000 cuentas/vuelta (500 P/R x4), igual que COUNTS_PER_REV en ROS. */
/* v29 (26-nov, robot volteado): posicion (FL, FR, RL, RR) -> indice Omron y signo.
 * Medido con la prueba integral v3: cada rueda sola hacia ADELANTE movio
 * FL->idx1 negativo, FR->idx0 positivo, RL->idx3 negativo, RR->idx2 positivo. */
static const uint8_t OMRON_IDX[4]   = { 1U, 0U, 3U, 2U };
static const int32_t OMRON_SIGNO[4] = { -1, +1, -1, +1 };
static int32_t OmronCuentas(uint8_t pos) { return OMRON_SIGNO[pos] * Omron_GetPosition(OMRON_IDX[pos]); }
#define IMU_I2C_INSTANCE 1U
#define IMU_I2C_ADDR 0x68U
#define IMU_I2C_TIMEOUT_US 30000U /* microsegundos: margen para lecturas I2C */
#define IMU_POLL_MS 100U
#define IMU_MQTT_TOPIC "tlaloc/imu"
#define MQTT_TEST_TOPIC "tlaloc/cmd_test"
#define MQTT_VEL_TOPIC  "tlaloc/cmd_vel"
/* Caducidad de un comando. Valor inicial de prueba, NO tiempo certificado. */
#define CMD_TIMEOUT_MS 300U
#define CMD_VALID_MIN_MS 1U
#define CMD_MAX_RUEDA_RAD_S 12.0f
/* Sin comandos aceptados durante este tiempo, se acepta una nueva secuencia seq
 * (p. ej. cmd_vel_bridge reiniciado). Dentro de un flujo continuo se mantiene la
 * proteccion contra duplicados y desorden. */
#define CMD_SEQ_RESYNC_MS 1000U
#define MQTT_TEST_MAX_PAYLOAD 256U
static mqtt_client_t *s_mqtt = NULL;
static ip_addr_t s_broker_ip;
static struct mqtt_connect_client_info_t s_mqtt_info = {
    .client_id = "tlaloc-s32k344",
    .client_user = TLALOC_MQTT_USER,
    .client_pass = TLALOC_MQTT_PASS,
    .keep_alive = 30U,
    .will_topic = "tlaloc/status",
    .will_msg = "{\"online\":false,\"motors_enabled\":false}",
    .will_msg_len = 0U,
    .will_qos = 0U,
    .will_retain = 0U
};
static boolean s_mqtt_connecting=FALSE;
static uint32_t s_mqtt_attempt_ms=0U;
static uint32_t s_mqtt_pub_ms=0U;
static unsigned s_mqtt_published=0U, s_mqtt_publish_errors=0U;
/* Encoders fisicos: muestreo local rapido, publicacion MQTT a 10 Hz. */
static boolean s_omron_ready=FALSE;
static uint32_t s_omron_last_poll_ms=0U;
static uint32_t s_omron_last_pub_ms=0U;
static unsigned s_omron_published=0U, s_omron_publish_errors=0U;

static uint32_t s_link_up_since=0U;
static boolean s_first_mqtt_attempt=FALSE;
/* El callback de payload puede recibir el mensaje en varios fragmentos. */
static char s_test_payload[MQTT_TEST_MAX_PAYLOAD + 1U];
static char s_test_topic[40];
static u32_t s_test_expected=0U;
static u32_t s_test_received=0U;
static boolean s_test_valid=FALSE;
static unsigned s_test_messages=0U;
static unsigned s_test_rejected=0U;
static boolean s_test_subscribed=FALSE;
static boolean s_vel_subscribed=FALSE;
static unsigned s_vel_messages=0U;
static unsigned s_vel_rejected=0U;
/* Referencia de movimiento segura: NUNCA conectada a RoboClaw en esta etapa. */
static boolean s_cmd_fresh=FALSE;
static uint32_t s_cmd_last_ms=0U;
static uint32_t s_cmd_valid_ms=CMD_TIMEOUT_MS;
/* Identificador de sesion diagnostico; no es contador persistente ni identificador garantizado unico.
 * Se genera en la PRIMERA conexion MQTT (ver MqttConnection): el contador de ciclos en ese
 * instante depende de ARP/TCP/broker y cambia entre arranques. Antes se calculaba 11 ciclos
 * despues de poner DWT_CYCCNT a cero, por lo que era identico en cada arranque. */
static uint32_t s_boot_id=0U;
static boolean s_boot_id_set=FALSE;
static MecanumVelocidad s_cmd_vel={0.0f,0.0f,0.0f};
static MecanumRuedas s_cmd_wheels={0.0f,0.0f,0.0f,0.0f};
static unsigned s_cmd_timeouts=0U;
static unsigned s_cmd_invalid_stops=0U;
static unsigned s_cmd_link_stops=0U;
static unsigned s_cmd_mqtt_stops=0U;
/* Proteccion de orden: estado valido dentro de la sesion MQTT actual. */
static boolean s_cmd_seq_valid=FALSE;
static uint32_t s_cmd_seq_last=0U;
static uint64_t s_cmd_timestamp_last=0ULL;
static unsigned s_cmd_replay_rejected=0U;
static unsigned s_cmd_seq_resyncs=0U;

/* ===== Paro de emergencia (entrada) =====
 * Pin: PTE23 (GPIO151) = conector J5, pin 9 de la FRDM-A-S32K344.
 * Cableado: contacto NC del paro entre PTE23 y GND. Pull-up interno.
 *   Paro sin presionar -> contacto cerrado -> pin = 0 -> normal.
 *   Paro presionado o cable roto -> contacto abierto -> pin = 1 -> PARO.
 * El firmware configura el pin por si mismo (no hace falta ConfigTools). */
#define ESTOP_PORT          PTE_H_HALF
#define ESTOP_PIN           7U       /* PTE23 = PTE_H_HALF pin 7 */
#define ESTOP_PIN_IDX       151U     /* indice SIUL2 (MSCR) de PTE23 */
#define ESTOP_DEBOUNCE_MS   20U
/* Contacto del paro conectado al pin (pull-up interno, contacto a GND):
 *   NA (normalmente abierto): presionado -> pin 0 -> PARO   => ESTOP_NIVEL_PARO 0U
 *   NC (normalmente cerrado): presionado -> pin 1 -> PARO   => ESTOP_NIVEL_PARO 1U
 * Con NA un cable suelto se ve como "normal" (decision del equipo: los motores
 * del AMR los corta el contacto NC + rele, sin depender de este pin). */
#define ESTOP_NIVEL_PARO    1U
static boolean s_estop_ok_cfg=FALSE;    /* TRUE si el pin se pudo configurar */
static boolean s_estop_active=TRUE;     /* arranca en PARO hasta leer el pin */
static uint8   s_estop_raw_last=ESTOP_NIVEL_PARO;
static uint32_t s_estop_raw_since=0U;
static unsigned s_estop_changes=0U;
static unsigned s_estop_rejected=0U;
static boolean s_estop_status_pending=TRUE;

/* MPU-6500 / MPU-9250: lectura I2C a 10 Hz, sin motores.
 * Registro WHO_AM_I: MPU6500=0x70, MPU9250=0x71.
 * Unidad base: aceleracion [m/s2] y giro [rad/s].
 * Sin fusion, la IMU NO entrega orientacion absoluta fiable. */
static boolean s_imu_ready=FALSE;
static uint8 s_imu_who=0U;
static uint32_t s_imu_last_poll_ms=0U;
static unsigned s_imu_published=0U, s_imu_errors=0U;
static float s_imu_ax=0.0f, s_imu_ay=0.0f, s_imu_az=0.0f;
static float s_imu_gx=0.0f, s_imu_gy=0.0f, s_imu_gz=0.0f;

/* Bias del gyro medido en reposo, en unidades RAW.
 * No corregimos el acelerometro aqui: ROS necesita conservar la gravedad. */
#define IMU_CAL_SAMPLES      500U
#define IMU_CAL_INTERVAL_US  5000U
#define IMU_CAL_MAX_FAILED   20U   /* fallos CONSECUTIVOS que abortan la calibracion */
#define IMU_CAL_MAX_TOTAL_FAILED 150U /* fallos totales maximos (~23% de 650 intentos) */
/* v28 (24-nov): con los motores girando, el ruido deja a la IMU con SDA atorado en 0.
 * 3 fallas seguidas (~0.3 s a 10 Hz) -> liberar bus + reconfigurar la IMU. Se REPITE cada
 * 3 fallas hasta que vuelva (antes solo se intentaba una vez, al llegar a 10). */
#define IMU_POLL_MAX_CONSEC_FAILED 3U
static uint32_t s_imu_i2c_stage=0U;
static int s_imu_i2c_status=0;
static int32_t s_imu_bias_gx=0, s_imu_bias_gy=0, s_imu_bias_gz=0;


/* Tras un TIMEOUT, el driver RTD Lpi2c_Ip deja I2cIdle=FALSE y TODAS las llamadas
 * siguientes devuelven LPI2C_IP_BUSY_STATUS (2) sin tocar el bus. Esto explica el patron
 * "intentos_fallidos=20 etapa=1 status=2". Reinicializar el maestro lo devuelve a reposo.
 * No modifica pines (SIUL2) ni la configuracion generada. */
static unsigned s_imu_i2c_recoveries=0U;
static unsigned s_imu_bus_clears=0U;
static unsigned s_imu_consec_fail=0U;
static unsigned s_imu_reconfig_ok=0U, s_imu_reconfig_fail=0U;

/* Configuracion de arranque de un pin (la misma que aplico Siul2_Port_Ip_Init). */
static const Siul2_Port_Ip_PinSettingsConfig *ImuPinCfg(uint32 pin_idx)
{
    uint32 i;
    for (i=0U; i<NUM_OF_CONFIGURED_PINS_PortContainer_0_BOARD_InitPeripherals; ++i) {
        if (g_pin_mux_InitConfigArr_PortContainer_0_BOARD_InitPeripherals[i].pinPortIdx==pin_idx) {
            return &g_pin_mux_InitConfigArr_PortContainer_0_BOARD_InitPeripherals[i];
        }
    }
    return NULL_PTR;
}

/* PTC6/PTC7 tienen el buffer de entrada habilitado: se pueden leer sin quitarles la funcion I2C.
 * En reposo ambos deben estar en 1 (pull-up). SDA=0 en reposo = un esclavo tiene el bus tomado. */
static void ImuBusLevels(uint8 *sda, uint8 *scl)
{
    *sda=(uint8)Siul2_Dio_Ip_ReadPin(LPI2C1_SDA_PORT,LPI2C1_SDA_PIN);
    *scl=(uint8)Siul2_Dio_Ip_ReadPin(LPI2C1_SCL_PORT,LPI2C1_SCL_PIN);
}

/* Liberacion estandar del bus I2C. Si el MCU se reinicia (o hay ruido) a mitad de una lectura,
 * el MPU6500 puede quedarse esperando pulsos de reloj con SDA en 0; ningun reset del MCU lo
 * libera, solo apagar el sensor. Aqui se generan hasta 9 pulsos de SCL como GPIO y un STOP,
 * y despues se restaura EXACTAMENTE la configuracion de pines generada por ConfigTools.
 * Devuelve TRUE si SDA quedo en 1. */
static boolean ImuBusClear(void)
{
    const Siul2_Port_Ip_PinSettingsConfig *sda_cfg=ImuPinCfg(70U); /* PTC6 */
    const Siul2_Port_Ip_PinSettingsConfig *scl_cfg=ImuPinCfg(71U); /* PTC7 */
    Siul2_Port_Ip_PinSettingsConfig sda_gpio, scl_gpio;
    uint8 sda=0U, scl=0U, i;
    if ((sda_cfg==NULL_PTR) || (scl_cfg==NULL_PTR)) return FALSE;
    /* Si SCL ya esta en 0, algo lo jala a GND (corto o sensor sin alimentacion):
     * no se debe forzar SCL a 1 contra eso. */
    if (Siul2_Dio_Ip_ReadPin(LPI2C1_SCL_PORT,LPI2C1_SCL_PIN)==0U) return FALSE;
    ++s_imu_bus_clears;

    scl_gpio=*scl_cfg;
    scl_gpio.mux=PORT_MUX_AS_GPIO;
    scl_gpio.outputBuffer=PORT_OUTPUT_BUFFER_ENABLED;
    scl_gpio.initValue=1U;
    sda_gpio=*sda_cfg;
    sda_gpio.mux=PORT_MUX_AS_GPIO;
    sda_gpio.outputBuffer=PORT_OUTPUT_BUFFER_DISABLED; /* SDA solo se lee: no se fuerza a 1 */
    sda_gpio.initValue=1U;
    (void)Siul2_Port_Ip_Init(1U,&sda_gpio);
    (void)Siul2_Port_Ip_Init(1U,&scl_gpio);
    Tiempo_EsperarUs(10U);

    for (i=0U; i<9U; ++i) {
        if (Siul2_Dio_Ip_ReadPin(LPI2C1_SDA_PORT,LPI2C1_SDA_PIN)!=0U) break;
        Siul2_Dio_Ip_WritePin(LPI2C1_SCL_PORT,LPI2C1_SCL_PIN,0U);
        Tiempo_EsperarUs(5U);
        Siul2_Dio_Ip_WritePin(LPI2C1_SCL_PORT,LPI2C1_SCL_PIN,1U);
        Tiempo_EsperarUs(5U);
    }
    if (Siul2_Dio_Ip_ReadPin(LPI2C1_SDA_PORT,LPI2C1_SDA_PIN)!=0U) {
        /* STOP: SDA 0 -> 1 con SCL en 1. El 1 lo pone el pull-up (salida desactivada). */
        Siul2_Dio_Ip_WritePin(LPI2C1_SCL_PORT,LPI2C1_SCL_PIN,0U);
        Tiempo_EsperarUs(5U);
        sda_gpio.outputBuffer=PORT_OUTPUT_BUFFER_ENABLED;
        sda_gpio.initValue=0U;
        (void)Siul2_Port_Ip_Init(1U,&sda_gpio);
        Tiempo_EsperarUs(5U);
        Siul2_Dio_Ip_WritePin(LPI2C1_SCL_PORT,LPI2C1_SCL_PIN,1U);
        Tiempo_EsperarUs(5U);
        sda_gpio.outputBuffer=PORT_OUTPUT_BUFFER_DISABLED;
        (void)Siul2_Port_Ip_Init(1U,&sda_gpio);
        Tiempo_EsperarUs(10U);
    }

    /* Restaurar funcion I2C con la configuracion original. */
    (void)Siul2_Port_Ip_Init(1U,sda_cfg);
    (void)Siul2_Port_Ip_Init(1U,scl_cfg);
    Tiempo_EsperarUs(10U);
    ImuBusLevels(&sda,&scl);
    return (sda!=0U && scl!=0U) ? TRUE : FALSE;
}

static void ImuI2cRecover(void)
{
    Lpi2c_Ip_MasterDeinit(IMU_I2C_INSTANCE);
    Lpi2c_Ip_MasterInit(IMU_I2C_INSTANCE,
        &I2c_Lpi2cMaster_HwChannel1_Channel0);
    Lpi2c_Ip_MasterSetSlaveAddr(IMU_I2C_INSTANCE,IMU_I2C_ADDR,FALSE);
    ++s_imu_i2c_recoveries;
}

static boolean ImuRead(uint8 reg, uint8 *dst, uint32 n)
{
    uint8 address=reg;
    Lpi2c_Ip_StatusType st;
    s_imu_i2c_stage=1U;
    st=Lpi2c_Ip_MasterSendDataBlocking(IMU_I2C_INSTANCE,
        &address,1U,FALSE,IMU_I2C_TIMEOUT_US);
    if(st!=LPI2C_IP_SUCCESS_STATUS) {
        s_imu_i2c_status=(int)st;
        ImuI2cRecover();
        return FALSE;
    }
    s_imu_i2c_stage=2U;
    st=Lpi2c_Ip_MasterReceiveDataBlocking(IMU_I2C_INSTANCE,
        dst,n,TRUE,IMU_I2C_TIMEOUT_US);
    if(st!=LPI2C_IP_SUCCESS_STATUS) {
        s_imu_i2c_status=(int)st;
        ImuI2cRecover();
        return FALSE;
    }
    s_imu_i2c_stage=0U;
    s_imu_i2c_status=0;
    return TRUE;
}

static boolean ImuWrite(uint8 reg,uint8 value)
{
    uint8 frame[2]={reg,value};
    if (Lpi2c_Ip_MasterSendDataBlocking(IMU_I2C_INSTANCE,
        frame,2U,TRUE,IMU_I2C_TIMEOUT_US)!=LPI2C_IP_SUCCESS_STATUS) {
        ImuI2cRecover();
        return FALSE;
    }
    return TRUE;
}

/* Se leen solo los registros del giroscopio 0x43..0x48.
 * No se aceptan muestras incompletas: exige 500 lecturas validas. */
static boolean ImuCalibrateGyro(void)
{
    int32_t sx=0,sy=0,sz=0;
    uint32_t valid=0U, failed=0U, consec=0U;
    uint8 d[6];
    char msg[150];
    Log("IMU: mantener inmovil durante la calibracion (500 muestras)\r\n");
    /* Breve estabilizacion despues de configurar el MPU. */
    Tiempo_EsperarUs(100000U);
    while(valid<IMU_CAL_SAMPLES) {
        int16_t x,y,z;
        if(!ImuRead(0x43U,d,sizeof(d))) {
            ++failed;
            ++consec;
            ++s_imu_errors;
            /* Registrar el primero y despues 1 de cada 10 para no saturar el UART. */
            if(failed==1U || (failed%10U)==0U) {
                (void)snprintf(msg,sizeof(msg),
                    "IMU CAL I2C fallo: validas=%lu intentos_fallidos=%lu seguidos=%lu etapa=%lu status=%d\r\n",
                    (unsigned long)valid,(unsigned long)failed,(unsigned long)consec,
                    (unsigned long)s_imu_i2c_stage,s_imu_i2c_status);
                Log(msg);
            }
            if(consec==5U) {
                /* Varios fallos seguidos: intentar liberar el bus antes de rendirse. */
                (void)ImuBusClear();
                ImuI2cRecover();
            }
            if(consec>=IMU_CAL_MAX_FAILED || failed>=IMU_CAL_MAX_TOTAL_FAILED) {
                Log("IMU CAL ERROR: demasiados fallos I2C\r\n");
                return FALSE;
            }
            Tiempo_EsperarUs(10000U);
            continue;
        }
        consec=0U;
        x=(int16_t)(((uint16_t)d[0]<<8U)|d[1]);
        y=(int16_t)(((uint16_t)d[2]<<8U)|d[3]);
        z=(int16_t)(((uint16_t)d[4]<<8U)|d[5]);
        sx+=(int32_t)x;
        sy+=(int32_t)y;
        sz+=(int32_t)z;
        ++valid;
        Tiempo_EsperarUs(IMU_CAL_INTERVAL_US);
    }
    s_imu_bias_gx=sx/(int32_t)IMU_CAL_SAMPLES;
    s_imu_bias_gy=sy/(int32_t)IMU_CAL_SAMPLES;
    s_imu_bias_gz=sz/(int32_t)IMU_CAL_SAMPLES;
    (void)snprintf(msg,sizeof(msg),
        "IMU CAL OK: gx=%ld gy=%ld gz=%ld RAW, fallos_i2c=%lu\r\n",
        (long)s_imu_bias_gx,(long)s_imu_bias_gy,(long)s_imu_bias_gz,
        (unsigned long)failed);
    Log(msg);
    return TRUE;
}

static void ImuInit(void)
{
    char msg[110];
    uint8 who=0U;
    uint8 intento;
    boolean leido=FALSE;
    uint8 sda=0U, scl=0U;
    ImuBusLevels(&sda,&scl);
    (void)snprintf(msg,sizeof(msg),"IMU I2C reposo: SDA=%u SCL=%u (esperado 1 y 1)\r\n",
                   (unsigned)sda,(unsigned)scl);
    Log(msg);
    if (scl==0U) {
        Log("IMU I2C: SCL en 0 en reposo -> corto a GND o MPU6500 sin alimentacion\r\n");
    } else if (sda==0U) {
        boolean ok=ImuBusClear();
        ImuBusLevels(&sda,&scl);
        (void)snprintf(msg,sizeof(msg),"IMU I2C liberacion de bus: %s (SDA=%u SCL=%u)\r\n",
                       ok?"OK":"FALLO",(unsigned)sda,(unsigned)scl);
        Log(msg);
    }
    Lpi2c_Ip_MasterInit(IMU_I2C_INSTANCE,
        &I2c_Lpi2cMaster_HwChannel1_Channel0);
    Lpi2c_Ip_MasterSetSlaveAddr(IMU_I2C_INSTANCE,IMU_I2C_ADDR,FALSE);
    /* Un fallo aislado al arrancar no debe deshabilitar la IMU todo el arranque. */
    for (intento=0U; (intento<3U) && !leido; ++intento) {
        if (ImuRead(0x75U,&who,1U)) { leido=TRUE; }
        else { Tiempo_EsperarUs(20000U); }
    }
    if(!leido) {
        /* status: 3=NACK (nadie responde en 0x68: cable, VCC, AD0), 8=bus ocupado,
         * 9=TIMEOUT (linea retenida en 0 o sin pull-up). */
        (void)snprintf(msg,sizeof(msg),
            "IMU ERROR: WHO_AM_I sin respuesta I2C, status=%d (revisar SDA/SCL/AD0/NCS)\r\n",
            s_imu_i2c_status);
        Log(msg);
        return;
    }
    s_imu_who=who;
    (void)snprintf(msg,sizeof(msg),"IMU WHO_AM_I=0x%02X\r\n",(unsigned)who);
    Log(msg);
    if(who!=0x70U && who!=0x71U) {
        Log("IMU ERROR: ID inesperado; no publicar lecturas\r\n");
        return;
    }
    /* Encender sensores, rango acelerometro +-2g, gyro +-250 dps. */
    if (!ImuWrite(0x6BU,0x01U) || !ImuWrite(0x1BU,0x00U) ||
        !ImuWrite(0x1CU,0x00U)) {
        Log("IMU ERROR: no se pudo configurar el sensor\r\n");
        return;
    }
    /* Si no se puede calibrar, no publicar datos como calibrados. */
    if(!ImuCalibrateGyro()) {
        Log("IMU ERROR: calibracion fallida; publicacion deshabilitada\r\n");
        return;
    }
    s_imu_ready=TRUE;
    Log("IMU INIT OK (I2C1, 0x68, 10 Hz; gyro calibrado)\r\n");
}

/* Formato fijo sin %%f: newlib-nano del proyecto no enlaza _printf_float. */
static void ImuDecimal(float value, char *dst, size_t capacity, unsigned precision)
{
    uint32 factor=(precision==5U)?100000U:1000U;
    boolean negative=(value<0.0f)?TRUE:FALSE;
    float positive=negative?-value:value;
    uint32 scaled=(uint32)(positive*(float)factor+0.5f);
    (void)snprintf(dst,capacity,"%s%lu.%0*lu",negative?"-":"",
        (unsigned long)(scaled/factor),(int)precision,
        (unsigned long)(scaled%factor));
}

static void ImuPoll(uint32_t now)
{
    uint8 d[14];
    int16_t ax,ay,az,gx,gy,gz;
    char payload[228];
    char ax_text[24],ay_text[24],az_text[24],gx_text[24],gy_text[24],gz_text[24];
    int n;
    err_t err;
    if(!s_imu_ready) {
        /* Si la IMU fallo al arrancar (p. ej. el bus quedo trabado por otro dispositivo al
         * resetear el MCU), reintentar cada 5 s durante el primer minuto. Mas tarde no:
         * la calibracion necesita el robot quieto. */
        static uint32_t s_imu_reintento_ms=0U;
        if (now<60000U && (uint32_t)(now-s_imu_reintento_ms)>=5000U) {
            s_imu_reintento_ms=now;
            Log("IMU: reintentando inicializacion (mantener el robot quieto)\r\n");
            Lpi2c_Ip_MasterDeinit(IMU_I2C_INSTANCE);
            ImuInit();
            s_imu_last_poll_ms=sys_now();
        }
        return;
    }
    if((uint32_t)(now-s_imu_last_poll_ms)<IMU_POLL_MS) return;
    s_imu_last_poll_ms=now;
    if(!ImuRead(0x3BU,d,sizeof(d))) {
        ++s_imu_errors;
        ++s_imu_consec_fail;
        if (s_imu_consec_fail>=IMU_POLL_MAX_CONSEC_FAILED) {
            /* Liberar bus y volver a configurar el sensor (si se reinicio por el ruido,
             * despierta en modo sleep). NO se recalibra: el robot podria moverse; se conserva
             * el bias medido al arrancar. Se reintenta cada IMU_POLL_MAX_CONSEC_FAILED fallas. */
            uint8 who=0U;
            s_imu_consec_fail=0U;
            (void)ImuBusClear();
            ImuI2cRecover();
            if (ImuRead(0x75U,&who,1U) && (who==0x70U || who==0x71U) &&
                ImuWrite(0x6BU,0x01U) && ImuWrite(0x1BU,0x00U) && ImuWrite(0x1CU,0x00U)) {
                ++s_imu_reconfig_ok;
                if (s_imu_reconfig_ok<=20U) { Log("IMU: bus liberado y sensor reconfigurado, vuelve a leer\r\n"); }
            } else {
                ++s_imu_reconfig_fail;
                if (s_imu_reconfig_fail<=20U) { Log("IMU: recuperacion fallida, se reintenta en 0.3 s\r\n"); }
            }
        }
        return;
    }
    s_imu_consec_fail=0U;
    ax=(int16_t)(((uint16_t)d[0]<<8U)|d[1]);
    ay=(int16_t)(((uint16_t)d[2]<<8U)|d[3]);
    az=(int16_t)(((uint16_t)d[4]<<8U)|d[5]);
    gx=(int16_t)(((uint16_t)d[8]<<8U)|d[9]);
    gy=(int16_t)(((uint16_t)d[10]<<8U)|d[11]);
    gz=(int16_t)(((uint16_t)d[12]<<8U)|d[13]);
    s_imu_ax=((float)ax)*(9.80665f/16384.0f);
    s_imu_ay=((float)ay)*(9.80665f/16384.0f);
    s_imu_az=((float)az)*(9.80665f/16384.0f);
    s_imu_gx=((float)((int32_t)gx-s_imu_bias_gx))*(0.01745329252f/131.0f);
    s_imu_gy=((float)((int32_t)gy-s_imu_bias_gy))*(0.01745329252f/131.0f);
    s_imu_gz=((float)((int32_t)gz-s_imu_bias_gz))*(0.01745329252f/131.0f);
    if(s_mqtt==NULL || !mqtt_client_is_connected(s_mqtt)) return;
    /* Contrato MQTT preliminar: validar con imu_bridge antes de dar por integrado ROS. */
    ImuDecimal(s_imu_ax,ax_text,sizeof(ax_text),3U);
    ImuDecimal(s_imu_ay,ay_text,sizeof(ay_text),3U);
    ImuDecimal(s_imu_az,az_text,sizeof(az_text),3U);
    ImuDecimal(s_imu_gx,gx_text,sizeof(gx_text),5U);
    ImuDecimal(s_imu_gy,gy_text,sizeof(gy_text),5U);
    ImuDecimal(s_imu_gz,gz_text,sizeof(gz_text),5U);
    n=snprintf(payload,sizeof(payload),
        "{\"boot_id\":\"%lu\",\"uptime_ms\":%lu,\"ax\":%s,\"ay\":%s,\"az\":%s,\"gx\":%s,\"gy\":%s,\"gz\":%s}",
        (unsigned long)s_boot_id,(unsigned long)now,
        ax_text,ay_text,az_text,gx_text,gy_text,gz_text);
    if(n<=0 || (size_t)n>=sizeof(payload)) {++s_imu_errors;return;}
    err=mqtt_publish(s_mqtt,IMU_MQTT_TOPIC,payload,(u16_t)n,0U,0U,NULL,NULL);
    if(err==ERR_OK) ++s_imu_published; else ++s_imu_errors;
}


/* Toda transicion a estado no seguro borra referencias anteriores.
 * La funcion NO envia comandos a motores; solo administra la referencia. */
static void CmdStop(const char *reason)
{
    s_cmd_vel.longitudinal_m_s=0.0f;
    s_cmd_vel.lateral_m_s=0.0f;
    s_cmd_vel.yaw_rad_s=0.0f;
    s_cmd_wheels.fl_rad_s=0.0f;
    s_cmd_wheels.fr_rad_s=0.0f;
    s_cmd_wheels.rl_rad_s=0.0f;
    s_cmd_wheels.rr_rad_s=0.0f;
    if (s_cmd_fresh && reason!=NULL) {
        Log("CMD_SAFE STOP: "); Log(reason); Log("\r\n");
    }
    s_cmd_fresh=FALSE;
    s_cmd_valid_ms=CMD_TIMEOUT_MS;
}

/* Ejecutar en cada vuelta de main, NO solo cuando llegan mensajes MQTT. */
static void CmdSafetyPoll(boolean link_up, uint32_t now)
{
    if (s_estop_active) {
        if (s_cmd_fresh) { CmdStop("ESTOP"); }
        return;
    }
    if (!link_up) {
        if (s_cmd_fresh) { ++s_cmd_link_stops; CmdStop("LINK_DOWN"); }
        return;
    }
    if ((s_mqtt==NULL) || !mqtt_client_is_connected(s_mqtt)) {
        if (s_cmd_fresh) { ++s_cmd_mqtt_stops; CmdStop("MQTT_DOWN"); }
        return;
    }
    if (s_cmd_fresh && (uint32_t)(now-s_cmd_last_ms)>=s_cmd_valid_ms) {
        ++s_cmd_timeouts;
        CmdStop("COMANDO_CADUCADO");
    }
}

/* PTE23 se configura desde Pins/ConfigTools durante Siul2_Port_Ip_Init
 * al inicio de main. Aqui solo comprobamos la configuracion generada y leemos
 * el estado inicial; NO se reconfigura el pin en tiempo de ejecucion. */
static void EstopInit(void)
{
    const Siul2_Port_Ip_PinSettingsConfig *cfg=ImuPinCfg(ESTOP_PIN_IDX);
    char msg[96];
    if (cfg==NULL_PTR ||
        cfg->mux!=PORT_MUX_AS_GPIO ||
        cfg->pullConfig!=PORT_INTERNAL_PULL_UP_ENABLED ||
        cfg->inputBuffer!=PORT_INPUT_BUFFER_ENABLED ||
        cfg->outputBuffer!=PORT_OUTPUT_BUFFER_DISABLED) {
        Log("ESTOP ERROR: revisar PTE23 en Pins/ConfigTools; paro forzado ACTIVO\r\n");
        s_estop_ok_cfg=FALSE;
        s_estop_active=TRUE;
        return;
    }
    Tiempo_EsperarUs(100U);
    s_estop_ok_cfg=TRUE;
    s_estop_raw_last=(uint8)Siul2_Dio_Ip_ReadPin(ESTOP_PORT,ESTOP_PIN);
    s_estop_raw_since=sys_now();
    s_estop_active=(s_estop_raw_last==ESTOP_NIVEL_PARO) ? TRUE : FALSE;
    s_estop_status_pending=TRUE;
    (void)snprintf(msg,sizeof(msg),"ESTOP INIT: PTE23 (J5 pin 9) nivel=%u -> %s\r\n",
                   (unsigned)s_estop_raw_last, s_estop_active ? "PARO ACTIVO" : "normal");
    Log(msg);
}

/* Ejecutar en cada vuelta de main. Antirrebote: el nivel debe sostenerse 20 ms. */
static void EstopPoll(uint32_t now)
{
    uint8 raw;
    boolean nuevo;
    if (!s_estop_ok_cfg) { s_estop_active=TRUE; return; }
    raw=(uint8)Siul2_Dio_Ip_ReadPin(ESTOP_PORT,ESTOP_PIN);
    if (raw!=s_estop_raw_last) {
        s_estop_raw_last=raw;
        s_estop_raw_since=now;
        return;
    }
    if ((uint32_t)(now-s_estop_raw_since) < ESTOP_DEBOUNCE_MS) return;
    nuevo=(raw==ESTOP_NIVEL_PARO) ? TRUE : FALSE;
    if (nuevo!=s_estop_active) {
        s_estop_active=nuevo;
        ++s_estop_changes;
        s_estop_status_pending=TRUE;   /* publicar status de inmediato */
        if (nuevo) {
            CmdStop("ESTOP");
            Log("ESTOP ACTIVADO: comandos bloqueados\r\n");
        } else {
            Log("ESTOP LIBERADO: se requiere rearmar desde ROS\r\n");
        }
    }
}

/* Un assert de lwIP ya no quedara silencioso. No habilitar motores en este diagnostico. */
void Tlaloc_LwipAssert(const char *reason)
{
    Log("\r\nLWIP ASSERT: ");
    if (reason != NULL) Log(reason);
    Log("\r\nHALT: revisar asercion en lwIP\r\n");
    for (;;) { }
}

/* Prueba de cinemática SIN mover motores.
 * Orden fijo de JSON: vx, vy, wz, seq, timestamp_ms, valid_ms.
 * ROS 2 y mecanum.c: +X frente, +Y izquierda, +Z giro antihorario.
 */
static void MqttEspacios(const char **p)
{
    while (**p==' ' || **p=='\t' || **p=='\n' || **p=='\r') ++(*p);
}
static boolean MqttLiteral(const char **p, const char *literal)
{
    size_t n=strlen(literal);
    MqttEspacios(p);
    if (strncmp(*p,literal,n)!=0) return FALSE;
    *p+=n;
    return TRUE;
}
static boolean MqttNumero(const char **p, float *out)
{
    char *end;
    MqttEspacios(p);
    *out=strtof(*p,&end);
    if(end==*p) return FALSE;
    *p=end;
    return TRUE;
}
/* Parser decimal sin signo: exige digitos, sin signo ni decimales.
 * Previene overflow para los campos seq y timestamp_ms. */
static boolean MqttUInt64(const char **p, uint64_t *out)
{
    uint64_t n=0ULL;
    const char *s;
    boolean digits=FALSE;
    MqttEspacios(p);
    s=*p;
    while (*s>='0' && *s<='9') {
        uint32_t d=(uint32_t)(*s-'0');
        if (n>(UINT64_MAX-(uint64_t)d)/10ULL) return FALSE;
        n=n*10ULL+(uint64_t)d;
        digits=TRUE;
        ++s;
    }
    if (!digits) return FALSE;
    *out=n;
    *p=s;
    return TRUE;
}

/* Solo prueba: JSON simple de orden fijo: vx,vy,wz,seq,timestamp_ms,valid_ms.
 * La estampa se verifica solo en orden; NO hay reloj UTC sincronizado. */
static void MqttProcesarVelocidad(const char *payload)
{
    float vx=0.0f, vy=0.0f, wz=0.0f;
    uint64_t seq64=0ULL, timestamp64=0ULL, valid64=0ULL;
    const char *p=payload;
    boolean valido=TRUE;
    MecanumVelocidad v;
    MecanumRuedas ruedas;
    MecanumGeometria g;
    char msg[220];

    valido = MqttLiteral(&p,"{") &&
             MqttLiteral(&p,"\"vx\"") && MqttLiteral(&p,":") && MqttNumero(&p,&vx) &&
             MqttLiteral(&p,",") && MqttLiteral(&p,"\"vy\"") && MqttLiteral(&p,":") && MqttNumero(&p,&vy) &&
             MqttLiteral(&p,",") && MqttLiteral(&p,"\"wz\"") && MqttLiteral(&p,":") && MqttNumero(&p,&wz) &&
             MqttLiteral(&p,",") && MqttLiteral(&p,"\"seq\"") && MqttLiteral(&p,":") && MqttUInt64(&p,&seq64) &&
             MqttLiteral(&p,",") && MqttLiteral(&p,"\"timestamp_ms\"") && MqttLiteral(&p,":") && MqttUInt64(&p,&timestamp64) &&
             MqttLiteral(&p,",") && MqttLiteral(&p,"\"valid_ms\"") && MqttLiteral(&p,":") && MqttUInt64(&p,&valid64) &&
             MqttLiteral(&p,"}");
    MqttEspacios(&p);
    if (s_estop_active) {
        /* Con el paro activo se rechaza todo comando, aunque sea valido. */
        ++s_vel_rejected;
        ++s_estop_rejected;
        CmdStop("ESTOP");
        return;
    }
    if (!valido || *p!='\0' || seq64>UINT32_MAX ||
        valid64<CMD_VALID_MIN_MS || valid64>CMD_TIMEOUT_MS ||
        !(vx>=-0.40f && vx<=0.40f) ||
        !(vy>=-0.40f && vy<=0.40f) ||
        !(wz>=-0.70f && wz<=0.70f)) {
        ++s_vel_rejected;
        ++s_cmd_invalid_stops;
        CmdStop("COMANDO_INVALIDO");
        Log("CMD_VEL RECHAZADO: formato, orden o limites invalidos\r\n");
        return;
    }
    /* Tras una pausa larga sin comandos aceptados, aceptar una secuencia nueva. */
    if (s_cmd_seq_valid && (uint32_t)(sys_now()-s_cmd_last_ms)>=CMD_SEQ_RESYNC_MS) {
        s_cmd_seq_valid=FALSE;
        ++s_cmd_seq_resyncs;
        Log("CMD_ORDER: pausa larga, se acepta nueva secuencia seq\r\n");
    }
    /* No permitir mensajes duplicados, fuera de orden ni estampas retrocediendo.
     * Esto NO prueba antiguedad real porque no sincronizamos relojes aun. */
    if (s_cmd_seq_valid &&
        ((uint32_t)seq64 <= s_cmd_seq_last || timestamp64 < s_cmd_timestamp_last)) {
        ++s_vel_rejected;
        ++s_cmd_replay_rejected;
        ++s_cmd_invalid_stops;
        CmdStop("SEQ_TIMESTAMP_REPLAY");
        Log("CMD_VEL RECHAZADO: duplicado/fuera de orden\r\n");
        return;
    }
    v.longitudinal_m_s=vx;
    v.lateral_m_s=vy;
    v.yaw_rad_s=wz;
    g=Mecanum_GeometriaTlaloc();
    if (!Mecanum_CinematicaInversa(&g,&v,&ruedas)) {
        ++s_vel_rejected;
        ++s_cmd_invalid_stops;
        CmdStop("GEOMETRIA_INVALIDA");
        Log("CMD_VEL RECHAZADO: geometria invalida\r\n");
        return;
    }
    /* Limite adicional en la salida calculada para las ruedas. */
    if (!(ruedas.fl_rad_s>=-CMD_MAX_RUEDA_RAD_S && ruedas.fl_rad_s<=CMD_MAX_RUEDA_RAD_S) ||
        !(ruedas.fr_rad_s>=-CMD_MAX_RUEDA_RAD_S && ruedas.fr_rad_s<=CMD_MAX_RUEDA_RAD_S) ||
        !(ruedas.rl_rad_s>=-CMD_MAX_RUEDA_RAD_S && ruedas.rl_rad_s<=CMD_MAX_RUEDA_RAD_S) ||
        !(ruedas.rr_rad_s>=-CMD_MAX_RUEDA_RAD_S && ruedas.rr_rad_s<=CMD_MAX_RUEDA_RAD_S)) {
        ++s_vel_rejected;
        ++s_cmd_invalid_stops;
        CmdStop("LIMITE_RUEDAS");
        Log("CMD_VEL RECHAZADO: limite de velocidad de rueda\r\n");
        return;
    }
    /* Solo un mensaje valido renueva la caducidad. La salida a motores la decide
     * MotorOutput_Poll (paro, comando cero previo, fallas, modo SIM/REAL). */
    s_cmd_vel=v;
    s_cmd_wheels=ruedas;
    s_cmd_last_ms=sys_now();
    s_cmd_valid_ms=(uint32_t)valid64;
    s_cmd_seq_last=(uint32_t)seq64;
    s_cmd_timestamp_last=timestamp64;
    s_cmd_seq_valid=TRUE;
    s_cmd_fresh=TRUE;
    ++s_vel_messages;
    /* Registrar 1 de cada 20 (~1 s a 20 Hz) para no saturar el UART de diagnostico. */
    if ((s_vel_messages % 20U) != 1U) { return; }
    (void)snprintf(msg,sizeof(msg),
                   "CMD_VEL OK vx=%ld mm/s vy=%ld mm/s wz=%ld mrad/s\r\n",
                   (long)(vx*1000.0f),(long)(vy*1000.0f),(long)(wz*1000.0f));
    Log(msg);
    (void)snprintf(msg,sizeof(msg),
                   "RUEDAS FL=%ld FR=%ld RL=%ld RR=%ld mrad/s\r\n",
                   (long)(ruedas.fl_rad_s*1000.0f),
                   (long)(ruedas.fr_rad_s*1000.0f),
                   (long)(ruedas.rl_rad_s*1000.0f),
                   (long)(ruedas.rr_rad_s*1000.0f));
    Log(msg);
}

static void MqttVelSubscribeResult(void *arg, err_t err)
{
    (void)arg;
    s_vel_subscribed=(err==ERR_OK)?TRUE:FALSE;
    Log((err==ERR_OK)?"MQTT SUBSCRIBED: tlaloc/cmd_vel\r\n":
                       "MQTT SUBSCRIBE FAILED: tlaloc/cmd_vel\r\n");
}

/* El broker confirma la suscripcion con un SUBACK. */
static void MqttSubscribeResult(void *arg, err_t err)
{
    (void)arg;
    if (err == ERR_OK) {
        s_test_subscribed=TRUE;
        Log("MQTT SUBSCRIBED: " MQTT_TEST_TOPIC "\r\n");
    } else {
        s_test_subscribed=FALSE;
        Log("MQTT SUBSCRIBE FAILED\r\n");
    }
}

/* Indica el topic y el tamano total, no entrega aun el payload. */
static void MqttIncomingPublish(void *arg, const char *topic, u32_t total_len)
{
    (void)arg;
    s_test_expected=total_len;
    s_test_received=0U;
    s_test_valid=FALSE;
    s_test_topic[0]='\0';
    if (topic == NULL ||
        (strcmp(topic,MQTT_TEST_TOPIC)!=0 && strcmp(topic,MQTT_VEL_TOPIC)!=0) ||
        total_len > MQTT_TEST_MAX_PAYLOAD) {
        ++s_test_rejected;
        /* Si el mensaje se declara sobre cmd_vel, se falla a cero.
         * Topic desconocido o demasiado largo no puede activar motores. */
        if (topic!=NULL && strcmp(topic,MQTT_VEL_TOPIC)==0) {
            ++s_vel_rejected;
            ++s_cmd_invalid_stops;
            CmdStop("LONGITUD_INVALIDA");
        }
        return;
    }
    (void)strcpy(s_test_topic,topic);
    s_test_valid=TRUE;
    if (total_len == 0U) {
        s_test_valid=FALSE;
        if(strcmp(s_test_topic,MQTT_VEL_TOPIC)==0) {
            ++s_vel_rejected;
            ++s_cmd_invalid_stops;
            CmdStop("MENSAJE_VACIO");
            Log("CMD_VEL RECHAZADO: mensaje vacio\r\n");
        } else {
            ++s_test_messages;
            Log("MQTT RX tlaloc/cmd_test: [vacio]\r\n");
        }
    }
}

/* Copia cada fragmento; solo procesa cuando llega el ultimo. */
static void MqttIncomingData(void *arg, const u8_t *data, u16_t len, u8_t flags)
{
    (void)arg;
    if (!s_test_valid) return;
    if (data == NULL || s_test_received + (u32_t)len > s_test_expected ||
        s_test_received + (u32_t)len > MQTT_TEST_MAX_PAYLOAD) {
        s_test_valid=FALSE;
        ++s_test_rejected;
        if (strcmp(s_test_topic,MQTT_VEL_TOPIC)==0) {
            ++s_vel_rejected;
            ++s_cmd_invalid_stops;
            CmdStop("FRAGMENTO_INVALIDO");
        }
        return;
    }
    (void)memcpy(&s_test_payload[s_test_received],data,len);
    s_test_received += (u32_t)len;
    if ((flags & MQTT_DATA_FLAG_LAST) != 0U) {
        if (s_test_received == s_test_expected) {
            s_test_payload[s_test_received]='\0';
            if(strcmp(s_test_topic,MQTT_VEL_TOPIC)==0) {
                MqttProcesarVelocidad(s_test_payload);
            } else {
                ++s_test_messages;
                Log("MQTT RX tlaloc/cmd_test: ");
                Log(s_test_payload);
                Log("\r\n");
            }
        } else {
            ++s_test_rejected;
            if (strcmp(s_test_topic,MQTT_VEL_TOPIC)==0) {
                ++s_vel_rejected;
                ++s_cmd_invalid_stops;
                CmdStop("PAYLOAD_INCOMPLETO");
            }
        }
        s_test_valid=FALSE;
    }
}

static void MqttConnection(mqtt_client_t *c, void *arg, mqtt_connection_status_t status)
{
    (void)c; (void)arg;
    s_mqtt_connecting=FALSE;
    if (status == MQTT_CONNECT_ACCEPTED) {
        Log("MQTT CONNECTED to configured broker\r\n");
        if (!s_boot_id_set) {
            /* Ninguna publicacion ocurre antes de este punto, asi que todas usan este valor. */
            char bmsg[64];
            uint32_t ms=sys_now();
            s_boot_id=Tiempo_Ciclos() ^ (ms<<16) ^ (ms>>16) ^ 0x544C414CUL;
            if (s_boot_id==0U) s_boot_id=1U;
            s_boot_id_set=TRUE;
            (void)snprintf(bmsg,sizeof(bmsg),"BOOT_ID generado=%lu\r\n",(unsigned long)s_boot_id);
            Log(bmsg);
        }
        /* Nueva sesion MQTT: el publicador ROS puede haber reiniciado su contador seq. */
        s_cmd_seq_valid=FALSE;
        s_estop_status_pending=TRUE;   /* informar el estado del paro al conectar */
        s_test_subscribed=FALSE;
        s_vel_subscribed=FALSE;
        if (mqtt_subscribe(s_mqtt,MQTT_TEST_TOPIC,0U,MqttSubscribeResult,NULL)!=ERR_OK) {
            Log("MQTT SUBSCRIBE REQUEST FAILED\r\n");
        }
        if (mqtt_subscribe(s_mqtt,MQTT_VEL_TOPIC,0U,MqttVelSubscribeResult,NULL)!=ERR_OK) {
            Log("MQTT SUBSCRIBE REQUEST FAILED: tlaloc/cmd_vel\r\n");
        }
        s_mqtt_pub_ms=sys_now()-MQTT_STATUS_MS; /* first publication promptly */
    } else {
        if (s_cmd_fresh) { ++s_cmd_mqtt_stops; CmdStop("MQTT_DISCONNECTED"); }
        s_test_subscribed=FALSE;
        s_vel_subscribed=FALSE;
        Log("MQTT DISCONNECTED / CONNECTION REFUSED\r\n");
        s_mqtt_attempt_ms=sys_now();
    }
}
/* Si Omron_Init falla, no publicar ceros como si fueran lecturas validas.
 * La lectura se mantiene incluso si la red MQTT se desconecta. */
static void OmronPoll(uint32_t now)
{
    if (!s_omron_ready) return;
    if ((uint32_t)(now - s_omron_last_poll_ms) >= OMRON_POLL_MS) {
        Omron_Update();
        s_omron_last_poll_ms = now;
    }
}

/* 10 Hz: suficiente para validar posiciones, sin saturar el loop NO_SYS.
 * IMPORTANTE: indices 0..3 aun deben asociarse a FL/FR/RL/RR fisicamente. */
static void OmronMqttPoll(uint32_t now)
{
    char payload[160];
    int n;
    err_t result;
    if (!s_omron_ready || s_mqtt == NULL || !mqtt_client_is_connected(s_mqtt)) return;
    if ((uint32_t)(now - s_omron_last_pub_ms) < OMRON_MQTT_MS) return;
    s_omron_last_pub_ms += OMRON_MQTT_MS;
    if ((uint32_t)(now - s_omron_last_pub_ms) >= OMRON_MQTT_MS) s_omron_last_pub_ms = now; /* tras una pausa, no publicar en rafaga */
    Omron_Update();   /* v30: lectura en el mismo instante que uptime_ms */
    n = snprintf(payload, sizeof(payload),
        "{\"boot_id\":\"%lu\",\"uptime_ms\":%lu,\"counts\":[%ld,%ld,%ld,%ld]}",
        (unsigned long)s_boot_id, (unsigned long)now,
        (long)OmronCuentas(0U), (long)OmronCuentas(1U),
        (long)OmronCuentas(2U), (long)OmronCuentas(3U));
    if ((n <= 0) || ((size_t)n >= sizeof(payload))) {
        ++s_omron_publish_errors;
        return;
    }
    result = mqtt_publish(s_mqtt, OMRON_MQTT_TOPIC, payload, (u16_t)n,
                          0U, 0U, NULL, NULL);
    if (result == ERR_OK) ++s_omron_published;
    else ++s_omron_publish_errors;
}

static void MqttPoll(boolean link_up, uint32_t now)
{
    char payload[360];   /* v32: campos de bateria nuevos */
    int payload_len;
    if (s_mqtt == NULL) return;
    if (!link_up) {
        if (s_cmd_fresh) { ++s_cmd_link_stops; CmdStop("PHY_LINK_DOWN"); }
        if (mqtt_client_is_connected(s_mqtt)) mqtt_disconnect(s_mqtt);
        s_mqtt_connecting=FALSE;
        s_test_subscribed=FALSE;
        s_vel_subscribed=FALSE;
        s_mqtt_attempt_ms=now;
        return;
    }
    if (mqtt_client_is_connected(s_mqtt)) {
        if (s_estop_status_pending || (uint32_t)(now-s_mqtt_pub_ms) >= MQTT_STATUS_MS) {
            err_t e;
            uint32_t bat_rc_mV = 0U;
            boolean bat_adc_ok = Bateria_Ok();
            boolean bat_rc_ok = MotorOutput_BateriaRC(&bat_rc_mV);
            uint32_t bat_mV = bat_adc_ok ? Bateria_mV() : (bat_rc_ok ? bat_rc_mV : 0U);
            payload_len=snprintf(payload,sizeof(payload),
                "{\"online\":true,\"motors_enabled\":%s,\"motor_mode\":\"%s\",\"motor_active\":%s,"
                "\"motor_fault\":%s,\"motor_wait_zero\":%s,\"estop\":%s,\"estop_changes\":%u,"
                "\"batt_ok\":%s,\"batt_mV\":%lu,\"batt_src\":\"%s\",\"batt_rc_mV\":%lu,\"batt_adc_inst_mV\":%lu,"
                "\"boot_id\":%lu,\"uptime_ms\":%lu}",
                (MotorOutput_ModoReal() && !s_estop_active && !MotorOutput_Falla()) ? "true" : "false",
                MotorOutput_ModoReal() ? "real" : "sim",
                MotorOutput_Activo() ? "true" : "false",
                MotorOutput_Falla() ? "true" : "false",
                MotorOutput_EsperandoCero() ? "true" : "false",
                s_estop_active ? "true" : "false",s_estop_changes,
                (bat_adc_ok || bat_rc_ok) ? "true" : "false",(unsigned long)bat_mV,
                bat_adc_ok ? "adc" : (bat_rc_ok ? "roboclaw" : "ninguna"),
                (unsigned long)bat_rc_mV,(unsigned long)Bateria_InstantaneoMV(),
                (unsigned long)s_boot_id,(unsigned long)now);
            s_estop_status_pending=FALSE;
            if (payload_len>0 && (size_t)payload_len<sizeof(payload)) {
                e=mqtt_publish(s_mqtt,"tlaloc/status",payload,(u16_t)payload_len,0U,0U,NULL,NULL);
                if(e==ERR_OK) { ++s_mqtt_published; } else { ++s_mqtt_publish_errors; }
            } else { ++s_mqtt_publish_errors; }
            s_mqtt_pub_ms=now;
        }
    } else if (!s_mqtt_connecting && ((uint32_t)(now-s_mqtt_attempt_ms)>=MQTT_RETRY_MS)) {
        err_t e;
        char diag[100];
        /* Una sola prueba inicial despues de que LINK haya estado estable. */
        if ((!s_first_mqtt_attempt) && ((uint32_t)(now-s_link_up_since) < MQTT_INITIAL_DELAY_MS)) return;
        s_first_mqtt_attempt=TRUE;
        s_mqtt_attempt_ms=now;
        Log("MQTT DIAG: antes de mqtt_client_connect\r\n");
        e=mqtt_client_connect(s_mqtt,&s_broker_ip,MQTT_BROKER_PORT,MqttConnection,NULL,&s_mqtt_info);
        (void)snprintf(diag,sizeof(diag),"MQTT DIAG: regreso mqtt_client_connect err=%d\r\n",(int)e);
        Log(diag);
        if(e==ERR_OK) { s_mqtt_connecting=TRUE; Log("MQTT CONNECTING...\r\n"); }
        else { Log("MQTT TCP CONNECT START FAILED\r\n"); }
    }
}

static boolean LinkUp(void)
{
    uint16 a=0U,b=0U;
    if (Eth_43_GMAC_ReadMii(0U,0U,1U,&a)!=E_OK) return FALSE;
    if (Eth_43_GMAC_ReadMii(0U,0U,1U,&b)!=E_OK) return FALSE;
    return ((b&0x0004U)!=0U)?TRUE:FALSE;
}

int main(void)
{
    ip4_addr_t ip, mask, gateway;
    Eth_ModeType mode=ETH_MODE_DOWN;
    uint32_t last_link_check=0U,last_status=0U;
    char msg[220];
    boolean phy_link=FALSE;
    /* Orden validado en firmware MQTT: pines -> reloj.
     * Conservar perfil PB de reloj NUC y parche EthIf RX para lwIP. */
    Siul2_Port_Ip_Init(
        NUM_OF_CONFIGURED_PINS_PortContainer_0_BOARD_InitPeripherals,
        g_pin_mux_InitConfigArr_PortContainer_0_BOARD_InitPeripherals
    );
    Clock_Ip_Init(&Mcu_aClockConfigPB[0]);
    (void)IntCtrl_Ip_Init(&IntCtrlConfig_0);
    Lpuart_Uart_Ip_Init(UART_DEBUG,&Lpuart_Uart_Ip_xHwConfigPB_6);
    Tiempo_Init(); last_cycles=Tiempo_Ciclos();
    /* boot_id se genera en la primera conexion MQTT (MqttConnection). */
    Log("\r\nTLALOC - lwIP MQTT ETAPA 1 (motores apagados)\r\n");
    Siul2_Dio_Ip_WritePin(PTE_H_HALF,PHY_RESET_PIN,0U);
    Tiempo_EsperarUs(10000U);
    Siul2_Dio_Ip_WritePin(PTE_H_HALF,PHY_RESET_PIN,1U);
    Tiempo_EsperarUs(100000U);
    Eth_43_GMAC_Init(NULL_PTR);
    if (Eth_43_GMAC_SetControllerMode(0U,ETH_MODE_ACTIVE)!=E_OK ||
        Eth_43_GMAC_GetControllerMode(0U,&mode)!=E_OK || mode!=ETH_MODE_ACTIVE) {
        Log("ERROR: GMAC no activo\r\n"); while(1) {}
    }
    /* Inicializar decodificacion Omron, sin habilitar motores. */
    s_omron_ready = Omron_Init() ? TRUE : FALSE;
    if (s_omron_ready) {
        Log("OMRON INIT OK (4 encoders; giro manual, motores OFF)\r\n");
    } else {
        Log("ERROR OMRON INIT: no se publicaran cuentas falsas\r\n");
    }
    /* La MPU6500 necesita ~100 ms despues de energizarse antes de contestar por I2C. */
    Tiempo_EsperarUs(200000U);
    ImuInit();
    Bateria_Init(Log);
    EstopInit();
    MotorOutput_Init(Log);
    s_imu_last_poll_ms=sys_now();
    s_omron_last_poll_ms = sys_now();
    s_omron_last_pub_ms = sys_now();
    Log("GMAC ACTIVE; inicializando lwIP\r\n");
    lwip_init();
    IP4_ADDR(&ip,TLALOC_IP_A,TLALOC_IP_B,TLALOC_IP_C,TLALOC_IP_D);
    IP4_ADDR(&mask,TLALOC_MASK_A,TLALOC_MASK_B,TLALOC_MASK_C,TLALOC_MASK_D);
    IP4_ADDR(&gateway,0,0,0,0);
    if (netif_add(&g_tlaloc_netif,&ip,&mask,&gateway,NULL,TlalocNetif_Init,ethernet_input)==NULL) {
        Log("ERROR: netif_add\r\n"); while(1) {}
    }
    netif_set_default(&g_tlaloc_netif);
    netif_set_up(&g_tlaloc_netif);
    phy_link=LinkUp();
    if(phy_link) netif_set_link_up(&g_tlaloc_netif); else netif_set_link_down(&g_tlaloc_netif);
    IP_ADDR4(&s_broker_ip,TLALOC_BROKER_A,TLALOC_BROKER_B,TLALOC_BROKER_C,TLALOC_BROKER_D);
    s_mqtt=mqtt_client_new();
    if(s_mqtt==NULL) { Log("ERROR: MQTT client memory\r\n"); while(1) {} }
    mqtt_set_inpub_callback(s_mqtt,MqttIncomingPublish,MqttIncomingData,NULL);
    s_mqtt_attempt_ms=sys_now()-MQTT_RETRY_MS;
    s_link_up_since=sys_now();
    Log("MQTT DIAG: primer intento 15s despues de LINK UP\r\n");
    (void)snprintf(msg,sizeof(msg),
        "IP=%u.%u.%u.%u; broker=%u.%u.%u.%u:1883; MQTT status cada 1s\r\n",
        (unsigned)TLALOC_IP_A,(unsigned)TLALOC_IP_B,(unsigned)TLALOC_IP_C,(unsigned)TLALOC_IP_D,
        (unsigned)TLALOC_BROKER_A,(unsigned)TLALOC_BROKER_B,(unsigned)TLALOC_BROKER_C,(unsigned)TLALOC_BROKER_D);
    Log(msg);
    for (;;) {
        uint32_t now=sys_now();
        /* Mantener al dia los contadores aun cuando MQTT no este conectado. */
        OmronPoll(now);
        ImuPoll(now);
        Bateria_Poll(now);
        TlalocNetif_Poll();
        sys_check_timeouts();
        EstopPoll(sys_now());
        CmdSafetyPoll(phy_link,sys_now());
        MotorOutput_Poll(sys_now(), s_cmd_fresh, &s_cmd_wheels, s_estop_active);
        if (MotorOutput_HuboCambio()) { s_estop_status_pending=TRUE; }

        /* Prueba controlada: Ethernet debe responder antes de iniciar MQTT. */
        MqttPoll(phy_link,now);
        OmronMqttPoll(sys_now());
        if ((uint32_t)(now-last_link_check)>=1000U) {
            boolean cur=LinkUp();
            last_link_check=now;
            if(cur!=phy_link) {
                phy_link=cur;
                if(cur) {
                    netif_set_link_up(&g_tlaloc_netif);
                    s_link_up_since=now;
                    Log("PHY LINK UP\r\n");
                } else {
                    netif_set_link_down(&g_tlaloc_netif);
                    s_first_mqtt_attempt=FALSE;
                    Log("PHY LINK DOWN\r\n");
                }
            }
        }
        if ((uint32_t)(now-last_status)>=5000U) {
            (void)snprintf(msg,sizeof(msg),
                "OMRON ready=%u counts=[%ld,%ld,%ld,%ld] pub=%u err=%u [MOTORES OFF]\r\n",
                (unsigned)s_omron_ready,
                (long)OmronCuentas(0U), (long)OmronCuentas(1U),
                (long)OmronCuentas(2U), (long)OmronCuentas(3U),
                s_omron_published, s_omron_publish_errors);
            Log(msg);
            /* Ver los contadores de hardware y los niveles A/B del encoder 0.
             * Ayuda a distinguir entradas estaticas, ruido y fallos de conteo. */
            if (s_omron_ready) {
                Omron_Lectura r0;
                if (Omron_Get(0U, &r0)) {
                    (void)snprintf(msg,sizeof(msg),
                        "OMRON0 A=%lu B=%lu rawCW=%lu rawCCW=%lu totalCW=%lu totalCCW=%lu pos=%ld\r\n",
                        (unsigned long)r0.signalA, (unsigned long)r0.signalB,
                        (unsigned long)r0.rawCW, (unsigned long)r0.rawCCW,
                        (unsigned long)r0.totalCW, (unsigned long)r0.totalCCW,
                        (long)r0.posicion);
                    Log(msg);
                }
            }
            (void)snprintf(msg,sizeof(msg),
                "IMU ready=%u WHO=0x%02X pub=%u err=%u i2c_recover=%u bus_clear=%u reconfig_ok=%u reconfig_fail=%u [ver tlaloc/imu]\r\n",
                (unsigned)s_imu_ready,(unsigned)s_imu_who,s_imu_published,s_imu_errors,
                s_imu_i2c_recoveries,s_imu_bus_clears,s_imu_reconfig_ok,s_imu_reconfig_fail);
            Log(msg);
            Log("MQTT DIAG: bucle principal vivo\r\n");
            (void)snprintf(msg,sizeof(msg),
                "LWIP RX=%u TX=%u ERR_RX=%u ERR_TX=%u LINK=%s | GMAC RX=%lu BCAST=%lu CRC=%lu TX=%lu\r\n",
                g_tlaloc_rx_frames,g_tlaloc_tx_frames,g_tlaloc_rx_errors,g_tlaloc_tx_errors,
                phy_link?"UP":"DOWN",
                (unsigned long)Gmac_Ip_GetCounter(0U,GMAC_CTR_RX_PACKETS_COUNT_GOOD_BAD),
                (unsigned long)Gmac_Ip_GetCounter(0U,GMAC_CTR_RX_BROADCAST_PACKETS_GOOD),
                (unsigned long)Gmac_Ip_GetCounter(0U,GMAC_CTR_RX_CRC_ERROR_PACKETS),
                (unsigned long)Gmac_Ip_GetCounter(0U,GMAC_CTR_TX_PACKET_COUNT_GOOD));
            Log(msg);
            (void)snprintf(msg,sizeof(msg),
                "TXDIAG calls=%u arp=%u ip=%u provide_fail=%u copy_fail=%u transmit_fail=%u\r\n",
                g_tx_calls,g_tx_arp,g_tx_ip,g_tx_provide_fail,g_tx_copy_fail,g_tx_transmit_fail);
            Log(msg);
            (void)snprintf(msg,sizeof(msg),
                "TXDIAG confirmed=%lu last_type=0x%04X frame_len=%u dst=%02X...%02X req=%u tx_ret=%u\r\n",
                (unsigned long)EthIf_TxConfirmations[0],
                g_tx_last_type,g_tx_last_len,g_tx_last_dst0,g_tx_last_dst5,
                g_tx_last_bufreq,g_tx_last_transmit_ret);
            Log(msg);
            (void)snprintf(msg,sizeof(msg),
                "NETDIAG arp=%lu ipv4=%lu icmp=%lu tcp=%lu input_err=%lu\r\n",
                g_tlaloc_diag_arp, g_tlaloc_diag_ipv4, g_tlaloc_diag_icmp,
                g_tlaloc_diag_tcp, g_tlaloc_diag_input_err);
            Log(msg);
            (void)snprintf(msg,sizeof(msg),
                "LWIPSTATS ip_rx=%u ip_drop=%u ip_chkerr=%u tcp_rx=%u tcp_drop=%u tcp_chkerr=%u tcp_lenerr=%u tcp_proterr=%u icmp_rx=%u\r\n",
                (unsigned)lwip_stats.ip.recv,
                (unsigned)lwip_stats.ip.drop,
                (unsigned)lwip_stats.ip.chkerr,
                (unsigned)lwip_stats.tcp.recv,
                (unsigned)lwip_stats.tcp.drop,
                (unsigned)lwip_stats.tcp.chkerr,
                (unsigned)lwip_stats.tcp.lenerr,
                (unsigned)lwip_stats.tcp.proterr,
                (unsigned)lwip_stats.icmp.recv);
            Log(msg);
            (void)snprintf(msg,sizeof(msg),"MQTT connected=%u published=%u errors=%u\r\n",
                (unsigned)(s_mqtt!=NULL && mqtt_client_is_connected(s_mqtt)),
                s_mqtt_published,s_mqtt_publish_errors);
            Log(msg);
            (void)snprintf(msg,sizeof(msg),
                "MQTT RX subscribed=%u received=%u rejected=%u\r\n",
                (unsigned)s_test_subscribed,s_test_messages,s_test_rejected);
            Log(msg);
            (void)snprintf(msg,sizeof(msg),
                "CMD_VEL subscribed=%u accepted=%u rejected=%u [MOTORES OFF]\r\n",
                (unsigned)s_vel_subscribed,s_vel_messages,s_vel_rejected);
            Log(msg);
            (void)snprintf(msg,sizeof(msg),
                "CMD_SAFE fresh=%u age_ms=%lu valid_ms=%lu timeouts=%u invalid=%u link_stops=%u mqtt_stops=%u [MOTORES OFF]\r\n",
                (unsigned)s_cmd_fresh,
                (unsigned long)(s_cmd_fresh ? ((uint32_t)(sys_now()-s_cmd_last_ms)) : 0U),
                (unsigned long)s_cmd_valid_ms,
                s_cmd_timeouts,s_cmd_invalid_stops,s_cmd_link_stops,s_cmd_mqtt_stops);
            Log(msg);
            (void)snprintf(msg,sizeof(msg),
                "CMD_ORDER last_seq=%lu replay_rejected=%u resyncs=%u [SIN VALIDACION EDAD ABSOLUTA]\r\n",
                (unsigned long)s_cmd_seq_last,s_cmd_replay_rejected,s_cmd_seq_resyncs);
            Log(msg);
            MotorOutput_LogEstado();
            Bateria_LogEstado();
            (void)snprintf(msg,sizeof(msg),"ESTOP activo=%u nivel_pin=%u cambios=%u cmd_rechazados=%u\r\n",
                (unsigned)s_estop_active,(unsigned)s_estop_raw_last,s_estop_changes,s_estop_rejected);
            Log(msg);
            (void)snprintf(msg,sizeof(msg),"BOOT boot_id=%lu uptime_ms=%lu [0 = pendiente hasta conectar MQTT]\r\n",
                (unsigned long)s_boot_id,(unsigned long)now);
            Log(msg);
            last_status=now;
        }
    }
}
