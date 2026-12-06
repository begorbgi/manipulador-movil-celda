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

#ifndef SIUL2_PORT_IP_CFG_H
#define SIUL2_PORT_IP_CFG_H

/**
*   @file      Siul2_Port_Ip_Cfg.h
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
#include "S32K344_SIUL2.h"
#include "Siul2_Port_Ip_Types.h"

/*==================================================================================================
*                              SOURCE FILE VERSION INFORMATION
==================================================================================================*/
#define SIUL2_PORT_IP_VENDOR_ID_CFG_H                       43
#define SIUL2_PORT_IP_AR_RELEASE_MAJOR_VERSION_CFG_H        4
#define SIUL2_PORT_IP_AR_RELEASE_MINOR_VERSION_CFG_H        9
#define SIUL2_PORT_IP_AR_RELEASE_REVISION_VERSION_CFG_H     0
#define SIUL2_PORT_IP_SW_MAJOR_VERSION_CFG_H                7
#define SIUL2_PORT_IP_SW_MINOR_VERSION_CFG_H                0
#define SIUL2_PORT_IP_SW_PATCH_VERSION_CFG_H                0

/*==================================================================================================
*                                     FILE VERSION CHECKS
==================================================================================================*/
/* Check if the files Siul2_Port_Ip_Cfg.h and Siul2_Port_Ip_Types.h are of the same version */
#if (SIUL2_PORT_IP_VENDOR_ID_CFG_H != SIUL2_PORT_IP_TYPES_VENDOR_ID_H)
    #error "Siul2_Port_Ip_Cfg.h and Siul2_Port_Ip_Types.h have different vendor ids"
#endif
/* Check if Siul2_Port_Ip_Cfg.h and Siul2_Port_Ip_Types.h are of the same Autosar version */
#if ((SIUL2_PORT_IP_AR_RELEASE_MAJOR_VERSION_CFG_H    != SIUL2_PORT_IP_TYPES_AR_RELEASE_MAJOR_VERSION_H) || \
     (SIUL2_PORT_IP_AR_RELEASE_MINOR_VERSION_CFG_H    != SIUL2_PORT_IP_TYPES_AR_RELEASE_MINOR_VERSION_H) || \
     (SIUL2_PORT_IP_AR_RELEASE_REVISION_VERSION_CFG_H != SIUL2_PORT_IP_TYPES_AR_RELEASE_REVISION_VERSION_H) \
    )
    #error "AutoSar Version Numbers of Siul2_Port_Ip_Cfg.h and Siul2_Port_Ip_Types.h are different"
#endif
/* Check if Siul2_Port_Ip_Cfg.h and Siul2_Port_Ip_Types.h are of the same Software version */
#if ((SIUL2_PORT_IP_SW_MAJOR_VERSION_CFG_H != SIUL2_PORT_IP_TYPES_SW_MAJOR_VERSION_H) || \
     (SIUL2_PORT_IP_SW_MINOR_VERSION_CFG_H != SIUL2_PORT_IP_TYPES_SW_MINOR_VERSION_H) || \
     (SIUL2_PORT_IP_SW_PATCH_VERSION_CFG_H != SIUL2_PORT_IP_TYPES_SW_PATCH_VERSION_H)    \
    )
    #error "Software Version Numbers of Siul2_Port_Ip_Cfg.h and Siul2_Port_Ip_Types.h are different"
#endif
/*==================================================================================================
                                           CONSTANTS
==================================================================================================*/

/*==================================================================================================
                                      DEFINES AND MACROS
==================================================================================================*/
#define SIUL2_MSCR_SSS_MASK                      (0xFU)
#define SIUL2_MSCR_SSS_SHIFT                     (0U)
#define SIUL2_MSCR_SSS_WIDTH                     (4U)
#define SIUL2_MSCR_SSS(x)                        (((uint32)(((uint32)(x)) << SIUL2_MSCR_SSS_SHIFT)) & SIUL2_MSCR_SSS_MASK)

#define SIUL2_MSCR_SRE_MASK                      (0x4000U)
#define SIUL2_MSCR_SRE_SHIFT                     (14U)
#define SIUL2_MSCR_SRE_WIDTH                     (1U)
#define SIUL2_MSCR_SRE(x)                        (((uint32)(((uint32)(x)) << SIUL2_MSCR_SRE_SHIFT)) & SIUL2_MSCR_SRE_MASK)


/*! @brief Definitions for PortContainer_0_BOARD_InitPeripherals Functional Group */

/*! @brief User number of configured pins */
#define NUM_OF_CONFIGURED_PINS_PortContainer_0_BOARD_InitPeripherals 30

#define PORT_START_SEC_CONFIG_DATA_UNSPECIFIED
#include "Port_MemMap.h"

/*! @brief User configuration structure */
extern const Siul2_Port_Ip_PinSettingsConfig g_pin_mux_InitConfigArr_PortContainer_0_BOARD_InitPeripherals[NUM_OF_CONFIGURED_PINS_PortContainer_0_BOARD_InitPeripherals];

#define PORT_STOP_SEC_CONFIG_DATA_UNSPECIFIED
#include "Port_MemMap.h"

/*! @brief Defines for user pin and port configurations */
#define LPUART0_TX_PIN          3u
#define LPUART0_TX_PORT         PTA_L_HALF
#define LPUART0_RX_PIN          2u
#define LPUART0_RX_PORT         PTA_L_HALF
#define LPUART6_TX_PIN          0u
#define LPUART6_TX_PORT         PTA_H_HALF
#define LPUART6_RX_PIN          15u
#define LPUART6_RX_PORT         PTA_L_HALF
#define OMRON1_A_PIN            2u
#define OMRON1_A_PORT           PTD_L_HALF
#define OMRON1_B_PIN            3u
#define OMRON1_B_PORT           PTD_L_HALF
#define OMRON2_A_PIN            4u
#define OMRON2_A_PORT           PTA_H_HALF
#define OMRON2_B_PIN            5u
#define OMRON2_B_PORT           PTA_H_HALF
#define OMRON3_A_PIN            2u
#define OMRON3_A_PORT           PTB_L_HALF
#define OMRON3_B_PIN            3u
#define OMRON3_B_PORT           PTA_H_HALF
#define OMRON4_A_PIN            11u
#define OMRON4_A_PORT           PTC_L_HALF
#define OMRON4_B_PIN            10u
#define OMRON4_B_PORT           PTC_L_HALF
#define ENC4_PULSE_OUT_PIN      3u
#define ENC4_PULSE_OUT_PORT     PTC_H_HALF
#define ENC4_PULSE_IN_PIN       15u
#define ENC4_PULSE_IN_PORT      PTD_L_HALF
#define LPI2C1_SDA_PIN          6u
#define LPI2C1_SDA_PORT         PTC_L_HALF
#define LPI2C1_SCL_PIN          7u
#define LPI2C1_SCL_PORT         PTC_L_HALF
#define ETH_MDC_PIN             1u
#define ETH_MDC_PORT            PTD_H_HALF
#define ETH_MDIO_PIN            0u
#define ETH_MDIO_PORT           PTD_H_HALF
#define ETH_TXD0_PIN            5u
#define ETH_TXD0_PORT           PTB_L_HALF
#define ETH_TXD1_PIN            4u
#define ETH_TXD1_PORT           PTB_L_HALF
#define ETH_TX_EN_PIN           9u
#define ETH_TX_EN_PORT          PTE_L_HALF
#define ETH_REF_CLK_PIN         0u
#define ETH_REF_CLK_PORT        PTC_L_HALF
#define ETH_RXD0_PIN            9u
#define ETH_RXD0_PORT           PTD_L_HALF
#define ETH_RXD1_PIN            8u
#define ETH_RXD1_PORT           PTD_L_HALF
#define ETH_RX_DV_PIN           15u
#define ETH_RX_DV_PORT          PTC_L_HALF
#define ETH_RX_ER_PIN           0u
#define ETH_RX_ER_PORT          PTC_H_HALF
#define ETH_RX_CLK_PIN          1u
#define ETH_RX_CLK_PORT         PTC_L_HALF
#define ETH_PHY_RESET_PIN       5u
#define ETH_PHY_RESET_PORT      PTE_H_HALF
#define BTN_PARO_PIN            7u
#define BTN_PARO_PORT           PTE_H_HALF
#define ADC_VOLTAJE_PIN         13u
#define ADC_VOLTAJE_PORT        PTA_L_HALF

/*==================================================================================================
                                           ENUMS
==================================================================================================*/

/*==================================================================================================
                               STRUCTURES AND OTHER TYPEDEFS
==================================================================================================*/

/*==================================================================================================
                               GLOBAL VARIABLE DECLARATIONS
==================================================================================================*/

/*==================================================================================================
                               FUNCTION PROTOTYPES
==================================================================================================*/

#ifdef __cplusplus
}
#endif

#endif /* SIUL2_PORT_IP_CFG_H */

