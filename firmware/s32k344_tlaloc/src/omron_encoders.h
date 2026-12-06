#ifndef OMRON_ENCODERS_H
#define OMRON_ENCODERS_H

#include <stdint.h>
#include <stdbool.h>

#define OMRON_NUM_ENCODERS 4U

typedef struct
{
    uint8_t canalCW;
    uint8_t canalCCW;
    uint32_t rawCW;
    uint32_t rawCCW;
    uint32_t totalCW;
    uint32_t totalCCW;
    int32_t posicion;
    uint32_t signalA;
    uint32_t signalB;
} Omron_Lectura;

typedef struct
{
    uint32_t instanciasLCU;
    uint32_t entradasLCU;
    uint32_t salidasLCU;
    uint32_t imcr[8];
    uint32_t lcu0Outen;
} Omron_Diagnostico;

/* Llamar una vez, despues de inicializar el reloj y los pines. */
bool Omron_Init(void);

/* Actualiza los cuatro encoders; llamar periodicamente sin interrupciones largas. */
void Omron_Update(void);

/* Obtiene una copia de la ultima lectura (id: 0 a 3). */
bool Omron_Get(uint8_t id, Omron_Lectura *lectura);

/* Devuelve la posicion neta en cuentas; requiere Omron_Update periodico. */
int32_t Omron_GetPosition(uint8_t id);

/* Establece la posicion logica actual como cero, sin reiniciar el hardware. */
void Omron_Zero(uint8_t id);

/* Datos utiles para revisar la inicializacion en PuTTY. */
void Omron_GetDiagnostics(Omron_Diagnostico *diag);

#endif
