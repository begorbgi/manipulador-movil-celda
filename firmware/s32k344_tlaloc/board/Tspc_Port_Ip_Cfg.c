/*==================================================================================================
*   Project              : RTD AUTOSAR 4.9 
*   Platform             : CORTEXM
*   Peripheral           : SIUL2
*   Dependencies         : none
*
*   Autosar Version      : 4.9.0
*   Autosar Revision     : ASR_REL_4_9_REV_0000
*   Autosar Conf.Variant :
*   SW Version           : 7.0.0
*   Build Version        : S32K3_S32M27x_Real-Time_Drivers_AUTOSAR_R23-11_Version_7_0_0_QLP03_D2512_ASR_REL_4_9_REV_0000_20251210
*
*   Copyright 2020 - 2025 NXP
*
*   NXP Confidential. This software is owned or controlled by NXP and may only be
*   used strictly in accordance with the applicable license terms. By expressly
*   accepting such terms or by downloading, installing, activating and/or otherwise
*   using the software, you are agreeing that you have read, and that you agree to
*   comply with and are bound by, such license terms. If you do not agree to be
*   bound by the applicable license terms, then you may not retain, install,
*   activate or otherwise use the software.
==================================================================================================*/

/**
*   @file      Tspc_Port_Ip_Cfg.h
*
*   @addtogroup Port_CFG
*   @{
*/

#ifdef __cplusplus
extern "C"{
#endif


/*==================================================================================================
                                         INCLUDE FILES
 1) system and project includes
 2) needed interfaces from external units
 3) internal and external interfaces from this unit
==================================================================================================*/
#include "Tspc_Port_Ip_Cfg.h"

/*==================================================================================================
*                              SOURCE FILE VERSION INFORMATION
==================================================================================================*/
#define TSPC_PORT_IP_VENDOR_ID_CFG_C                       43
#define TSPC_PORT_IP_AR_RELEASE_MAJOR_VERSION_CFG_C        4
#define TSPC_PORT_IP_AR_RELEASE_MINOR_VERSION_CFG_C        9
#define TSPC_PORT_IP_AR_RELEASE_REVISION_VERSION_CFG_C     0
#define TSPC_PORT_IP_SW_MAJOR_VERSION_CFG_C                7
#define TSPC_PORT_IP_SW_MINOR_VERSION_CFG_C                0
#define TSPC_PORT_IP_SW_PATCH_VERSION_CFG_C                0

/*==================================================================================================
*                                     FILE VERSION CHECKS
==================================================================================================*/
/* Check if Tspc_Port_Ip_Cfg.c and Tspc_Port_Ip_Cfg.h are of the same vendor */
#if (TSPC_PORT_IP_VENDOR_ID_CFG_C != TSPC_PORT_IP_VENDOR_ID_CFG_H)
    #error "Tspc_Port_Ip_Cfg.c and Tspc_Port_Ip_Cfg.h have different vendor ids"
#endif
/* Check if Tspc_Port_Ip_Cfg.c and Tspc_Port_Ip_Cfg.h are of the same Autosar version */
#if ((TSPC_PORT_IP_AR_RELEASE_MAJOR_VERSION_CFG_C    != TSPC_PORT_IP_AR_RELEASE_MAJOR_VERSION_CFG_H) || \
    (TSPC_PORT_IP_AR_RELEASE_MINOR_VERSION_CFG_C    != TSPC_PORT_IP_AR_RELEASE_MINOR_VERSION_CFG_H) || \
    (TSPC_PORT_IP_AR_RELEASE_REVISION_VERSION_CFG_C != TSPC_PORT_IP_AR_RELEASE_REVISION_VERSION_CFG_H) \
    )
    #error "AutoSar Version Numbers of Tspc_Port_Ip_Cfg.c and Tspc_Port_Ip_Cfg.h are different"
#endif
/* Check if Tspc_Port_Ip_Cfg.c and Tspc_Port_Ip_Cfg.h are of the same Software version */
#if ((TSPC_PORT_IP_SW_MAJOR_VERSION_CFG_C != TSPC_PORT_IP_SW_MAJOR_VERSION_CFG_H) || \
    (TSPC_PORT_IP_SW_MINOR_VERSION_CFG_C != TSPC_PORT_IP_SW_MINOR_VERSION_CFG_H) || \
    (TSPC_PORT_IP_SW_PATCH_VERSION_CFG_C != TSPC_PORT_IP_SW_PATCH_VERSION_CFG_H)    \
    )
    #error "Software Version Numbers of Tspc_Port_Ip_Cfg.c and Tspc_Port_Ip_Cfg.h are different"
#endif

/*==================================================================================================
                             LOCAL TYPEDEFS (STRUCTURES, UNIONS, ENUMS)
==================================================================================================*/

/*==================================================================================================
                                             LOCAL MACROS
==================================================================================================*/

/*==================================================================================================
                                            LOCAL CONSTANTS
==================================================================================================*/

/*==================================================================================================
                                           LOCAL VARIABLES
==================================================================================================*/

/*==================================================================================================
                                           GLOBAL CONSTANTS
==================================================================================================*/

/*==================================================================================================
                                           GLOBAL VARIABLES
==================================================================================================*/

/* clang-format off */

/*
 * TEXT BELOW IS USED AS SETTING FOR TOOLS *************************************
PortContainer_0_BOARD_InitPeripherals:
- options: {callFromInitBoot: 'true', coreID: M7_0}
- pin_list:
  - {pin_num: E16, peripheral: LPUART0, signal: lpuart0_tx, pin_signal: PTA3, direction: OUTPUT}
  - {pin_num: D17, peripheral: LPUART0, signal: lpuart0_rx, pin_signal: PTA2, pullSelect: pullDown, pullEnable: disabled, inputBufferEnable: enabled}
  - {pin_num: A12, peripheral: LPUART6, signal: lpuart6_tx, pin_signal: PTA16, direction: OUTPUT}
  - {pin_num: A11, peripheral: LPUART6, signal: lpuart6_rx, pin_signal: PTA15, identifier: LPUART6_RX}
  - {pin_num: F16, peripheral: TRGMUX, signal: trgmux_in5, pin_signal: PTD2, identifier: OMRON1_A, pullSelect: pullUp, pullEnable: enabled}
  - {pin_num: F17, peripheral: TRGMUX, signal: trgmux_in4, pin_signal: PTD3, identifier: OMRON1_B, pullSelect: pullUp, pullEnable: enabled}
  - {pin_num: E4, peripheral: TRGMUX, signal: trgmux_in14, pin_signal: PTA20, pullSelect: pullUp, pullEnable: enabled}
  - {pin_num: D1, peripheral: TRGMUX, signal: trgmux_in15, pin_signal: PTA21, pullSelect: pullUp, pullEnable: enabled}
  - {pin_num: T11, peripheral: TRGMUX, signal: trgmux_in3, pin_signal: PTB2, identifier: OMRON3_A, pullSelect: pullUp, pullEnable: enabled}
  - {pin_num: C1, peripheral: TRGMUX, signal: trgmux_in13, pin_signal: PTA19, pullSelect: pullUp, pullEnable: enabled}
  - {pin_num: T15, peripheral: TRGMUX, signal: trgmux_in10, pin_signal: PTC11, pullSelect: pullUp, pullEnable: enabled}
  - {pin_num: T17, peripheral: TRGMUX, signal: trgmux_in11, pin_signal: PTC10, pullSelect: pullUp, pullEnable: enabled}
  - {pin_num: T12, peripheral: LCU1, signal: lcu1_out6, pin_signal: PTC19}
  - {pin_num: L4, peripheral: SIUL2, signal: 'gpio, 111', pin_signal: PTD15, identifier: ENC4_PULSE_IN, direction: INPUT}
  - {pin_num: C12, peripheral: LPI2C1, signal: lpi2c1_sda, pin_signal: PTC6, direction: INPUT/OUTPUT, pullSelect: pullUp, pullEnable: enabled}
  - {pin_num: B12, peripheral: LPI2C1, signal: lpi2c1_scl, pin_signal: PTC7, direction: INPUT/OUTPUT, pullSelect: pullUp, pullEnable: enabled}
  - {pin_num: N3, peripheral: EMAC, signal: emac_mii_rmii_mdc, pin_signal: PTD17}
  - {pin_num: P2, peripheral: EMAC, signal: emac_mii_rmii_mdio, pin_signal: PTD16, direction: INPUT/OUTPUT}
  - {pin_num: U2, peripheral: EMAC, signal: 'emac_mii_rmii_txd, 0', pin_signal: PTB5, identifier: ETH_TXD0}
  - {pin_num: U3, peripheral: EMAC, signal: 'emac_mii_rmii_txd, 1', pin_signal: PTB4, identifier: ETH_TXD1}
  - {pin_num: R3, peripheral: EMAC, signal: emac_mii_rmii_tx_en, pin_signal: PTE9}
  - {pin_num: U7, peripheral: EMAC, signal: emac_mii_rmii_tx_clk, pin_signal: PTC0}
  - {pin_num: U8, peripheral: EMAC, signal: 'emac_mii_rmii_rxd, 0', pin_signal: PTD9}
  - {pin_num: R8, peripheral: EMAC, signal: 'emac_mii_rmii_rxd, 1', pin_signal: PTD8}
  - {pin_num: U9, peripheral: EMAC, signal: emac_mii_rmii_rx_dv, pin_signal: PTC15}
  - {pin_num: P6, peripheral: EMAC, signal: emac_mii_rmii_rx_er, pin_signal: PTC16}
  - {pin_num: T8, peripheral: EMAC, signal: emac_mii_rx_clk, pin_signal: PTC1}
  - {pin_num: F9, peripheral: SIUL2, signal: 'gpio, 149', pin_signal: PTE21, direction: OUTPUT, InitValue: state_1}
  - {pin_num: D8, peripheral: SIUL2, signal: 'gpio, 151', pin_signal: PTE23, direction: INPUT, pullSelect: pullUp, pullEnable: enabled}
  - {pin_num: A9, peripheral: ADC1, signal: adc1_p1, pin_signal: PTA13, inputBufferEnable: enabled}
 * BE CAREFUL MODIFYING THIS COMMENT - IT IS YAML SETTINGS FOR TOOLS ***********
 */
/* clang-format on */

/* No registers that support TSPC were configured*/

/*==================================================================================================
                                      LOCAL FUNCTION PROTOTYPES
==================================================================================================*/

/*==================================================================================================
                                           LOCAL FUNCTIONS
==================================================================================================*/

/*==================================================================================================
                                           GLOBAL FUNCTIONS
==================================================================================================*/


#ifdef __cplusplus
}
#endif

/** @} */
