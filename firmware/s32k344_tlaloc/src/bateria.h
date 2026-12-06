/* Voltaje de la bateria (LiPo 6S) con un divisor de resistencias en el ADC.
 *
 * Hardware:
 *   + Bateria (despues del interruptor) -- R1 100k --+-- R2 10k -- GND
 *                                                    |
 *                                                    +-- C 10..100 nF -- GND
 *                                                    +-- J4 pin 5 = PTA13 = ADC1_P1
 *   Relacion del divisor: (100k + 10k) / 10k = 11  ->  25.2 V en la bateria = 2.29 V en el pin.
 *
 * ConfigTools (ya hecho): PTA13 -> ADC1 adc1_p1, pull deshabilitado.
 *   Adc_Sar_Ip: AdcHwUnit_0 = ADC1, one shot, 14 bits, promedio de 16 muestras,
 *   canal P1 en la cadena Normal, sin interrupciones (se lee por polling).
 *
 * Misma API que el modulo anterior del INA226, asi que el JSON de estado (batt_ok, batt_mV)
 * y el nodo battery_monitor de ROS no cambian.
 */
#ifndef BATERIA_H
#define BATERIA_H

#include "Std_Types.h"
#include <stdint.h>

/* ---- Ajustes ---------------------------------------------------------------------------- */
#define BATERIA_ADC_INSTANCIA   1U      /* ADC1 */
#define BATERIA_ADC_CANAL       1U      /* P1 = canal de precision 1 (PTA13) */
#define BATERIA_ADC_CUENTAS     16383U  /* 14 bits */
#define BATERIA_VREF_mV         3300U   /* referencia del ADC en la FRDM (VREFH = 3.3 V) */
#define BATERIA_DIVISOR_X1000   11000U  /* (R1 + R2) / R2 * 1000 = (100k + 10k) / 10k */

/* Calibracion con multimetro (1.0000 = 10000):
 *   nuevo = actual * V_multimetro / V_que_reporta_el_robot
 *   Ej.: multimetro 24.10 V, robot 24.40 V -> 10000 * 24.10 / 24.40 = 9877 */
#define BATERIA_GANANCIA_X10000 10226U  /* calibrado 18-nov: 24.0 V y 20.0 V */

#define BATERIA_PERIODO_MS      100U    /* una conversion cada 100 ms */
#define BATERIA_MIN_VALIDO_mV   15000U  /* menos de esto = divisor desconectado o suelto (una 6S nunca baja de ~18 V) */
#define BATERIA_MAX_VALIDO_mV   34000U  /* mas de esto = fuera de rango / ADC saturado */
#define BATERIA_SIN_DATO_MS     1000U   /* sin conversion valida en este tiempo -> batt_ok=false */

void Bateria_Init(void (*log)(const char *));
void Bateria_Poll(uint32_t now_ms);

boolean  Bateria_Ok(void);        /* ADC funcionando y voltaje dentro de rango */
uint32_t Bateria_mV(void);        /* voltaje filtrado [mV] (0 si no hay dato) */
void     Bateria_LogEstado(void); /* linea de diagnostico para la consola */
/* v32 (1-dic) diagnostico: ultima conversion aunque este fuera de rango, y cuantas hubo. */
uint32_t Bateria_InstantaneoMV(void);
uint32_t Bateria_Lecturas(void);
boolean  Bateria_AdcIniciado(void);

#endif
