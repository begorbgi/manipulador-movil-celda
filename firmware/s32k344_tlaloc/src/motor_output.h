#ifndef MOTOR_OUTPUT_H
#define MOTOR_OUTPUT_H

/* Etapa de salida a motores (RoboClaw) de Tlaloc.
 *
 * MODOS (elegir con TLALOC_MOTORES_REALES):
 *   0 = SIMULACION (por defecto): calcula exactamente lo que mandaria a cada
 *       RoboClaw y lo imprime por el UART de diagnostico. NO inicializa LPUART0
 *       y NO envia ningun byte a las RoboClaw.
 *   1 = REAL: envia SpeedAccelM1M2 a 0x80 y 0x81 por LPUART0 (38400).
 *       Solo cambiar a 1 cuando TODO lo de la lista "ANTES DE MODO REAL" este hecho.
 *
 * Reglas de seguridad (en ambos modos):
 *   - Sin comando fresco, con paro activo o con falla: salida = 0.
 *   - Despues de CUALQUIER parada se exige recibir un comando CERO antes de
 *     aceptar movimiento (igual que motion_safety_gate en ROS).
 *   - Se manda a las RoboClaw cada 50 ms aunque sea cero (mantiene vivo su
 *     "Serial Timeout"; configurarlo en Motion Studio).
 *   - Si la velocidad de alguna rueda excede el limite, se escalan LAS CUATRO
 *     por el mismo factor (se conserva la direccion de movimiento).
 *   - Cada envio fallido se reintenta 1 vez. Si una RoboClaw pasa 300 ms sin
 *     respuesta buena -> FALLA: salida 0 hasta recibir comando cero con
 *     comunicacion recuperada.
 */

#include "Mcal.h"
#include "mecanum.h"

#define TLALOC_MOTORES_REALES        1      /* 0 = SIMULACION, 1 = REAL */

/* Lecturas de diagnostico de las RoboClaw (bateria) aunque estemos en simulacion.
 * Solo LEE; nunca manda velocidad. Poner 1 cuando las RoboClaw esten conectadas
 * al LPUART0 para comprobar el cableado serie sin mover nada. */
#define TLALOC_RC_DIAGNOSTICO        1

/* Cuentas del encoder del motor por vuelta de RUEDA.
 * 20-nov (robot armado): 3 vueltas a mano RL=12777, RR=12837 -> ~4269/vuelta.
 * Coincide con la relacion medida motor/Omron (2.13-2.15 x 2000) en las 4 ruedas.
 * (El valor anterior 3352 no corresponde al robot armado.) */
#define ROBOCLAW_CUENTAS_POR_VUELTA  4270.0f

/* QPPS de cada motor, en el orden FL, FR, RL, RR.
 * *** PENDIENTE: leerlos en Motion Studio. Con 0 el MODO REAL se niega a mover. *** */
#define ROBOCLAW_QPPS_FL             9240U  /* autotune 20-nov (robot armado) */
#define ROBOCLAW_QPPS_FR             9570U  /* autotune 20-nov (robot armado) */
#define ROBOCLAW_QPPS_RL             8250U  /* autotune (valor en uso en la prueba v3) */
#define ROBOCLAW_QPPS_RR             9240U  /* autotune 18-nov */
/* Limite de velocidad: fraccion del QPPS que se permite pedir.
 * PRIMERAS PRUEBAS EN MODO REAL: 0.25 (~0.5 vueltas de rueda por segundo).
 * Subir a 0.50 y luego 0.80 solo cuando todo se haya probado. */
#define ROBOCLAW_USO_MAX_QPPS        0.25f

/* Aceleraciones [cuentas/s^2]. 2600 ~ 0.5 m/s^2 en el robot; 8000 ~ 1.5 m/s^2.
 * *** PROVISIONAL: ajustar en las pruebas con ruedas al aire. *** */
#define ROBOCLAW_ACCEL_NORMAL        2600U
#define ROBOCLAW_ACCEL_PARO          8000U

#define MOTOR_PERIODO_MS             50U    /* envio a RoboClaw cada 50 ms (20 Hz) */
/* Comunicacion (v27): cada envio se reintenta una vez; FALLA solo si una RoboClaw
 * pasa este tiempo sin ninguna respuesta buena (su Timeout propio es 500 ms). */
#define MOTOR_SIN_RESPUESTA_MAX_MS   300U
#define MOTOR_CERO_RAD_S             0.01f  /* |w| menor que esto = comando cero */

void    MotorOutput_Init(void (*log_fn)(const char *));

/* Llamar en cada vuelta de main.
 * cmd_fresh: hay un comando valido y vigente.  ruedas: rad/s FL, FR, RL, RR.
 * estop: paro de emergencia activo. */
void    MotorOutput_Poll(uint32_t now_ms, boolean cmd_fresh,
                         const MecanumRuedas *ruedas, boolean estop);

boolean MotorOutput_ModoReal(void);
boolean MotorOutput_Falla(void);
boolean MotorOutput_Activo(void);        /* TRUE si se esta pidiendo movimiento != 0 */
boolean MotorOutput_EsperandoCero(void);
boolean MotorOutput_HuboCambio(void);    /* TRUE una vez por cada cambio de estado */
void    MotorOutput_LogEstado(void);     /* linea de diagnostico para el UART */
/* v32: voltaje de bateria segun las RoboClaw (se lee cada 5 s con el diagnostico). */
boolean MotorOutput_BateriaRC(uint32_t *mV);

#endif
