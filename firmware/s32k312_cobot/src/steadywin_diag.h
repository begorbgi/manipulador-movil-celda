#ifndef STEADYWIN_DIAG_H
#define STEADYWIN_DIAG_H
#include <stdint.h>
#include <stdbool.h>
/* Adaptadores al proyecto S32DS. El callback TX debe enviar CAN estandar, DLC=8.
   Debe devolver true SOLO si el controlador CAN acepto la trama para TX.
   Ello NO confirma que el motor haya recibido el mensaje. */
typedef bool (*sw_can_send_t)(uint16_t can_id, const uint8_t data[8]);
typedef void (*sw_uart_text_t)(const char *text);
typedef struct {
    uint16_t tx_id, rx_id; /* IDs CAN reales del driver y host, segun configuracion */
    uint32_t timeout_ms, interval_ms;
    sw_can_send_t send;
    sw_uart_text_t log;
} sw_diag_config_t;
void sw_diag_init(const sw_diag_config_t *cfg, uint32_t now_ms);
void sw_diag_tick(uint32_t now_ms);
/* Llamar desde el procesamiento de la cola RX; NO hacer printf bloqueante en ISR. */
void sw_diag_receive(uint16_t can_id, const uint8_t data[8], uint8_t dlc, uint32_t now_ms);
#endif
