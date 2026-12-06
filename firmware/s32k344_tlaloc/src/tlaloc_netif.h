
#ifndef TLALOC_NETIF_H
#define TLALOC_NETIF_H

#include "Eth_GeneralTypes.h"
#include "lwip/netif.h"

/* Interfaz de red lwIP */
extern struct netif g_tlaloc_netif;

/* Diagnosticos generales RX / TX */
extern volatile unsigned g_tlaloc_rx_frames;
extern volatile unsigned g_tlaloc_tx_frames;
extern volatile unsigned g_tlaloc_tx_errors;
extern volatile unsigned g_tlaloc_rx_errors;

/* Diagnosticos de transmision */
extern volatile unsigned g_tx_calls;
extern volatile unsigned g_tx_provide_fail;
extern volatile unsigned g_tx_copy_fail;
extern volatile unsigned g_tx_transmit_fail;
extern volatile unsigned g_tx_arp;
extern volatile unsigned g_tx_ip;

/* Ultima trama transmitida */
extern volatile unsigned g_tx_last_len;
extern volatile unsigned g_tx_last_type;
extern volatile unsigned g_tx_last_dst0;
extern volatile unsigned g_tx_last_dst5;
extern volatile unsigned g_tx_last_bufreq;
extern volatile unsigned g_tx_last_transmit_ret;

/* Confirmaciones del driver Ethernet */
extern volatile uint32 EthIf_TxConfirmations[10];

extern volatile uint32 g_ethif_tx_ok;
extern volatile uint32 g_ethif_tx_fail;

/* Diagnosticos RX antes de lwIP */
extern volatile unsigned long g_tlaloc_diag_arp;
extern volatile unsigned long g_tlaloc_diag_ipv4;
extern volatile unsigned long g_tlaloc_diag_icmp;
extern volatile unsigned long g_tlaloc_diag_tcp;
extern volatile unsigned long g_tlaloc_diag_input_err;

/* Inicializacion de interfaz lwIP */
err_t TlalocNetif_Init(struct netif *netif);

/* Recepcion Ethernet desde EthIf.c */
void TlalocNetif_Input(
    Eth_FrameType frame_type,
    const uint8 *payload,
    uint16 len
);

/* Procesamiento de tramas Ethernet */
void TlalocNetif_Poll(void);

#endif /* TLALOC_NETIF_H */
