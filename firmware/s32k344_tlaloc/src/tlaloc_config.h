#ifndef TLALOC_CONFIG_H
#define TLALOC_CONFIG_H

/* Los tres modulos pueden utilizarse independientemente. */
#define TLALOC_USAR_ROBOCLAW 1
#define TLALOC_USAR_OMRON    1
#define TLALOC_USAR_IMU      1

#define TLALOC_DEBUG_UART   6U
#define TLALOC_IMU_US       20000U
#define TLALOC_OMRON_US     20000U
#define TLALOC_PRINT_US    30000000U
#define TLALOC_ROBO_US     250000U
#define TLALOC_PROBE_US   3000000U

/* No se conoce la resolucion efectiva (cuentas/vuelta) de cada encoder.
 * Definirla por separado cuando se confirme su modelo, montaje y decodificacion.
 * En 0, se muestran cuentas y cuentas/s sin inventar radianes.
 */
#define TLALOC_OMRON_CPR_1 2000.0f
#define TLALOC_OMRON_CPR_2 2000.0f
#define TLALOC_OMRON_CPR_3 2000.0f
#define TLALOC_OMRON_CPR_4 2000.0f

/* Resolucion provisional de los CHIHAI, por vuelta del eje de salida:
 * 17 PPR (candidato) x 4 flancos x reduccion nominal 49:1 = 3332.
 * Calibracion manual de 3 vueltas: promedio ~=3352, compatible con 3332
 * dentro de la incertidumbre de alineacion. Pendiente validar con OMRON.
 * Orden: ROBO1 M1, ROBO1 M2, ROBO2 M1, ROBO2 M2.
 */
#define TLALOC_ROBO_CPR_1 3332.0f
#define TLALOC_ROBO_CPR_2 3332.0f
#define TLALOC_ROBO_CPR_3 3332.0f
#define TLALOC_ROBO_CPR_4 3332.0f

#endif
