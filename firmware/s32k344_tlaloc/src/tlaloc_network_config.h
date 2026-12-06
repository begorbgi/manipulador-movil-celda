#ifndef TLALOC_NETWORK_CONFIG_H
#define TLALOC_NETWORK_CONFIG_H
/* Perfil de red de laboratorio: NO cambia el driver Ethernet de NXP.
 * 1 = NUC Ubuntu broker 192.168.50.122:1883
 * 0 = Windows broker 192.168.0.10:1883
 * La S32K344 usa .200 en cada subred. Confirma que la IP este libre.
 * La NUC y la placa deben estar en la misma subred o tener una ruta.
 */
#define TLALOC_RED_NUC 1U

#if TLALOC_RED_NUC
#define TLALOC_IP_A 192U
#define TLALOC_IP_B 168U
#define TLALOC_IP_C 50U
#define TLALOC_IP_D 200U
#define TLALOC_BROKER_A 192U
#define TLALOC_BROKER_B 168U
#define TLALOC_BROKER_C 50U
#define TLALOC_BROKER_D 122U
#else
#define TLALOC_IP_A 192U
#define TLALOC_IP_B 168U
#define TLALOC_IP_C 0U
#define TLALOC_IP_D 200U
#define TLALOC_BROKER_A 192U
#define TLALOC_BROKER_B 168U
#define TLALOC_BROKER_C 0U
#define TLALOC_BROKER_D 10U
#endif

#define TLALOC_MASK_A 255U
#define TLALOC_MASK_B 255U

#define TLALOC_MASK_C 255U
#define TLALOC_MASK_D 0U

/* Credenciales MQTT (usuario 'tlaloc' en /etc/mosquitto/passwd de la NUC) */
#define TLALOC_MQTT_USER "tlaloc"
#define TLALOC_MQTT_PASS "CAMBIAR_ANTES_DE_COMPILAR"

#endif
