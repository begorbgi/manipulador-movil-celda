/*==================================================================================================
*   Project              : RTD AUTOSAR 4.9
*   Platform             : CORTEXM
*   Peripheral           : DMA,CACHE,TRGMUX,LCU,EMIOS,FLEXIO
*   Dependencies         : none
*
*   Autosar Version      : 4.9.0
*   Autosar Revision     : ASR_REL_4_9_REV_0000
*   Autosar Conf.Variant :
*   SW Version           : 7.0.0
*   Build Version        : S32K3_RTD_7_0_0_QLP03_D2512_ASR_REL_4_9_REV_0000_20251210
*
*   Copyright 2020 - 2025 NXP
*
*
*   NXP Confidential and Proprietary. This software is owned or controlled by NXP and may only be
*   used strictly in accordance with the applicable license terms. By expressly
*   accepting such terms or by downloading, installing, activating and/or otherwise
*   using the software, you are agreeing that you have read, and that you agree to
*   comply with and are bound by, such license terms. If you do not agree to be
*   bound by the applicable license terms, then you may not retain, install,
*   activate or otherwise use the software.
==================================================================================================*/

/**
*   @file    Trgmux_Ip.c
*
*   @version 7.0.0
*
*   @brief   AUTOSAR Mcl - Trgmux Ip driver source file.
*   @details
*
*   @addtogroup TRGMUX_IP_DRIVER TRGMUX IP Driver
*   @{
*/

#ifdef __cplusplus
extern "C"{
#endif

/*==================================================================================================
*                                        INCLUDE FILES
* 1) system and project includes
* 2) needed interfaces from external units
* 3) internal and external interfaces from this unit
==================================================================================================*/
#include "Trgmux_Ip.h"
#include "Trgmux_Ip_HwAcc.h"

#include "SchM_Mcl.h"

/*==================================================================================================
                               SOURCE FILE VERSION INFORMATION
==================================================================================================*/
#define TRGMUX_IP_VENDOR_ID_C                       43
#define TRGMUX_IP_AR_RELEASE_MAJOR_VERSION_C        4
#define TRGMUX_IP_AR_RELEASE_MINOR_VERSION_C        9
#define TRGMUX_IP_AR_RELEASE_REVISION_VERSION_C     0
#define TRGMUX_IP_SW_MAJOR_VERSION_C                7
#define TRGMUX_IP_SW_MINOR_VERSION_C                0
#define TRGMUX_IP_SW_PATCH_VERSION_C                0

/*==================================================================================================
                                      FILE VERSION CHECKS
==================================================================================================*/

/* Check if Trgmux_Ip.c file and Trgmux_Ip.h file are of the same vendor */
#if (TRGMUX_IP_VENDOR_ID_C != TRGMUX_IP_VENDOR_ID)
    #error "Trgmux_Ip.c and Trgmux_Ip.h have different vendor ids"
#endif

/* Check if Trgmux_Ip.c file and Trgmux_Ip.h file are of the same Autosar version */
#if ((TRGMUX_IP_AR_RELEASE_MAJOR_VERSION_C != TRGMUX_IP_AR_RELEASE_MAJOR_VERSION) || \
     (TRGMUX_IP_AR_RELEASE_MINOR_VERSION_C != TRGMUX_IP_AR_RELEASE_MINOR_VERSION) || \
     (TRGMUX_IP_AR_RELEASE_REVISION_VERSION_C != TRGMUX_IP_AR_RELEASE_REVISION_VERSION) \
    )
    #error "AutoSar Version Numbers of Trgmux_Ip.c and Trgmux_Ip.h are different"
#endif

/* Check if Trgmux_Ip.c file and Trgmux_Ip.h file are of the same Software version */
#if ((TRGMUX_IP_SW_MAJOR_VERSION_C != TRGMUX_IP_SW_MAJOR_VERSION) || \
     (TRGMUX_IP_SW_MINOR_VERSION_C != TRGMUX_IP_SW_MINOR_VERSION) || \
     (TRGMUX_IP_SW_PATCH_VERSION_C != TRGMUX_IP_SW_PATCH_VERSION) \
    )
    #error "Software Version Numbers of Trgmux_Ip.c and Trgmux_Ip.h are different"
#endif

/* Check if Trgmux_Ip.c file and Trgmux_Ip_HwAcc.h file are of the same vendor */
#if (TRGMUX_IP_VENDOR_ID_C != TRGMUX_IP_HWACC_VENDOR_ID)
    #error "Trgmux_Ip.c and Trgmux_Ip_HwAcc.h have different vendor ids"
#endif

/* Check if Trgmux_Ip.c file and Trgmux_Ip_HwAcc.h file are of the same Autosar version */
#if ((TRGMUX_IP_AR_RELEASE_MAJOR_VERSION_C != TRGMUX_IP_HWACC_AR_RELEASE_MAJOR_VERSION) || \
     (TRGMUX_IP_AR_RELEASE_MINOR_VERSION_C != TRGMUX_IP_HWACC_AR_RELEASE_MINOR_VERSION) || \
     (TRGMUX_IP_AR_RELEASE_REVISION_VERSION_C != TRGMUX_IP_HWACC_AR_RELEASE_REVISION_VERSION) \
    )
    #error "AutoSar Version Numbers of Trgmux_Ip.c and Trgmux_Ip_HwAcc.h are different"
#endif

/* Check if Trgmux_Ip.c file and Trgmux_Ip_HwAcc.h file are of the same Software version */
#if ((TRGMUX_IP_SW_MAJOR_VERSION_C != TRGMUX_IP_HWACC_SW_MAJOR_VERSION) || \
     (TRGMUX_IP_SW_MINOR_VERSION_C != TRGMUX_IP_HWACC_SW_MINOR_VERSION) || \
     (TRGMUX_IP_SW_PATCH_VERSION_C != TRGMUX_IP_HWACC_SW_PATCH_VERSION) \
    )
    #error "Software Version Numbers of Trgmux_Ip.c and Trgmux_Ip_HwAcc.h are different"
#endif

#ifndef DISABLE_MCAL_INTERMODULE_ASR_CHECK
/* Check if Trgmux_Ip.c file and SchM_Mcl header file are of the same Autosar version */
#if ((TRGMUX_IP_AR_RELEASE_MAJOR_VERSION_C != SCHM_MCL_AR_RELEASE_MAJOR_VERSION) || \
     (TRGMUX_IP_AR_RELEASE_MINOR_VERSION_C != SCHM_MCL_AR_RELEASE_MINOR_VERSION))
    #error "AutoSar Version Numbers of Trgmux_Ip.c and SchM_Mcl.h are different"
#endif
#endif

#if (STD_ON == TRGMUX_IP_IS_AVAILABLE)
/*==================================================================================================
*                           LOCAL TYPEDEFS (STRUCTURES, UNIONS, ENUMS)
==================================================================================================*/

/*==================================================================================================
*                                          LOCAL MACROS
==================================================================================================*/
#define MCL_START_SEC_CODE
#include "Mcl_MemMap.h"

#ifdef MCAL_ENABLE_USER_MODE_SUPPORT
    #if (STD_ON == TRGMUX_IP_USER_MODE_SUPPORT_IS_AVAILABLE)
        #define Trgmux_Ip_HwAcc_Init(pTrgmux,TrgmuxCount) \
                (OsIf_Trusted_Call_Return2param(hwAcc_Init_Uint, pTrgmux,TrgmuxCount))
        #define Trgmux_Ip_HwAcc_SetInputForOutput(pTrgmux, Instance, Input, Output) \
                (OsIf_Trusted_Call4params(hwAcc_SetInputForOutput, pTrgmux, Instance, Input, Output))
        #define Trgmux_Ip_HwAcc_SetLockForOutput(pTrgmux, Output) \
                (OsIf_Trusted_Call2params(hwAcc_SetLockForOutput, pTrgmux, Output))
        #define Trgmux_Ip_HwAcc_GetLockForOutput(pTrgmux, Output) \
                (OsIf_Trusted_Call_Return2param(hwAcc_GetLockForOutput_Uint, pTrgmux, Output))
    #else
        #define Trgmux_Ip_HwAcc_Init(pTrgmux,TrgmuxCount) \
                (hwAcc_Init(pTrgmux, TrgmuxCount))
        #define Trgmux_Ip_HwAcc_SetInputForOutput(pTrgmux, Instance, Input, Output) \
                (hwAcc_SetInputForOutput(pTrgmux, Instance, Input, Output))
        #define Trgmux_Ip_HwAcc_SetLockForOutput(pTrgmux, Output) \
                (hwAcc_SetLockForOutput(pTrgmux, Output))
        #define Trgmux_Ip_HwAcc_GetLockForOutput(pTrgmux, Output) \
                (hwAcc_GetLockForOutput(pTrgmux, Output))
    #endif /* STD_ON == TRGMUX_IP_USER_MODE_SUPPORT_IS_AVAILABLE */
#else
    #define Trgmux_Ip_HwAcc_Init(pTrgmux, TrgmuxCount) \
            (hwAcc_Init(pTrgmux, TrgmuxCount))
    #define Trgmux_Ip_HwAcc_SetInputForOutput(pTrgmux, Instance, Input, Output) \
            (hwAcc_SetInputForOutput(pTrgmux, Instance, Input, Output))
    #define Trgmux_Ip_HwAcc_SetLockForOutput(pTrgmux, Output) \
            (hwAcc_SetLockForOutput(pTrgmux, Output))
    #define Trgmux_Ip_HwAcc_GetLockForOutput(pTrgmux, Output) \
            (hwAcc_GetLockForOutput(pTrgmux, Output))
#endif /* MCAL_ENABLE_USER_MODE_SUPPORT */

#define MCL_STOP_SEC_CODE
#include "Mcl_MemMap.h"

/*==================================================================================================
*                                         LOCAL CONSTANTS
==================================================================================================*/

/*==================================================================================================
*                                         LOCAL VARIABLES
==================================================================================================*/

/*==================================================================================================
*                                        GLOBAL CONSTANTS
==================================================================================================*/

/*==================================================================================================
*                                        GLOBAL VARIABLES
==================================================================================================*/
#define MCL_START_SEC_VAR_INIT_UNSPECIFIED_NO_CACHEABLE
#include "Mcl_MemMap.h"

static TRGMUX_Type * const Trgmux_Ip_paxBaseInst[TRGMUX_INSTANCE_COUNT] = IP_TRGMUX_BASE_PTRS;

#define MCL_STOP_SEC_VAR_INIT_UNSPECIFIED_NO_CACHEABLE
#include "Mcl_MemMap.h"

#define MCL_START_SEC_VAR_CLEARED_UNSPECIFIED_NO_CACHEABLE
#include "Mcl_MemMap.h"

/* Pointer to the TRGMUX Initialization Configuration. Based on this configuration pointer,
   the TRGMUX Driver obtains all information for the Logic Triggers and corresponding
   Triggers Configurations.
   The Pointer is loaded when Trgmux_Ip_Init() is called. */
static const Trgmux_Ip_InitType * Trgmux_Ip_pxInit;

#define MCL_STOP_SEC_VAR_CLEARED_UNSPECIFIED_NO_CACHEABLE
#include "Mcl_MemMap.h"

/*==================================================================================================
*                                    LOCAL FUNCTION PROTOTYPES
==================================================================================================*/
#define MCL_START_SEC_CODE
#include "Mcl_MemMap.h"

#if (TRGMUX_IP_MULTIPARTITION_IS_AVAILABLE == STD_ON)
static Trgmux_Ip_StatusType Static_Trgmux_Ip_ValidateMultiPartitionChannelCall(uint8 UserId);
#endif /* TRGMUX_IP_MULTIPARTITION_IS_AVAILABLE == STD_ON */

uint32 hwAcc_Init_Uint(TRGMUX_Type * const pTrgmux, uint8 TrgmuxCount);
uint32 hwAcc_GetLockForOutput_Uint(const TRGMUX_Type * const pTrgmux, const uint32 Output);
/*==================================================================================================
*                                         LOCAL FUNCTIONS
==================================================================================================*/
#if (STD_ON == TRGMUX_IP_MULTIPARTITION_IS_AVAILABLE)
static Trgmux_Ip_StatusType Static_Trgmux_Ip_ValidateMultiPartitionChannelCall(uint8 UserId)
{
    Trgmux_Ip_StatusType Valid = TRGMUX_IP_STATUS_WRONG_PARTITION;
    uint8 CurrentUserId = (uint8)OsIf_GetUserId();

    /* Check that the core can access Channel Trgmux */
    if (CurrentUserId == UserId)
    {
        Valid = TRGMUX_IP_STATUS_SUCCESS;
    }
    else
    {
        /* Do nothing */
    }
    return Valid;
}
#endif /* STD_ON == TRGMUX_IP_MULTIPARTITION_IS_AVAILABLE */

/**
* @brief            This function is a wrapper around hwAcc_Init.
* @details          This routine returns the hardware init status in uint32 format.
*
* @return           The hardware init status.
* @retval           uint32.
*/
uint32 hwAcc_Init_Uint(TRGMUX_Type * const pTrgmux, uint8 TrgmuxCount)
{
    /* Returns the initial status in uint32 format */
    return (uint32)hwAcc_Init(pTrgmux, TrgmuxCount);
}

/**
* @brief            This function is a wrapper around hwAcc_GetLockForOutput.
* @details          This routine returns the lock status in uint32 format.
*
* @return           The lock status.
* @retval           uint32.
*/
uint32 hwAcc_GetLockForOutput_Uint(const TRGMUX_Type * const pTrgmux, const uint32 Output)
{
    uint32 Status;

    if (TRUE == hwAcc_GetLockForOutput(pTrgmux, Output))
    {
        Status = 1UL;
    }
    else
    {
        Status = 0UL;
    }

    /* Returns the lock status in uint32 format */
    return Status;
}

/*==================================================================================================
*                                        GLOBAL FUNCTIONS
==================================================================================================*/
Trgmux_Ip_StatusType Trgmux_Ip_Init(const Trgmux_Ip_InitType * const pxTrgmuxInit)
{
    TRGMUX_Type * LocTrgmuxBase;
    uint32 LocInstanceIdx;
    uint32 LocHwInst;
    uint32 LocTriggerIdx;
    uint32 LocInput;
    uint32 LocOutput;
    uint8 LocInst;
    boolean LocLock;
    Trgmux_Ip_StatusType Status = TRGMUX_IP_STATUS_SUCCESS;

    TRGMUX_IP_DEV_ASSERT(NULL_PTR != pxTrgmuxInit);
    /* Enter exclusive area to protect TRGMUXn */
    SchM_Enter_Mcl_MCL_EXCLUSIVE_AREA_19();

    for(LocInstanceIdx = 0U; LocInstanceIdx < pxTrgmuxInit->NumOfLogicInstance; LocInstanceIdx++)
    {
        LocHwInst = pxTrgmuxInit->paxLogicInstance[LocInstanceIdx];
        /* Clear register */
        LocTrgmuxBase = Trgmux_Ip_paxBaseInst[LocHwInst];

#ifdef MCAL_ENABLE_USER_MODE_SUPPORT
    #if (STD_ON == TRGMUX_IP_USER_MODE_SUPPORT_IS_AVAILABLE)
    /*LDRA_NOANALYSIS*/
        if((Std_ReturnType)TRGMUX_IP_STATUS_SUCCESS != Trgmux_Ip_HwAcc_Init(LocTrgmuxBase, TRGMUX_IP_TRGMUXn_INSTANCE_COUNT(LocHwInst)))
    /*LDRA_ANALYSIS*/
    #else
        if(TRGMUX_IP_STATUS_SUCCESS != Trgmux_Ip_HwAcc_Init(LocTrgmuxBase,TRGMUX_IP_TRGMUXn_INSTANCE_COUNT(LocHwInst)))
    #endif /* #if (STD_ON == TRGMUX_IP_USER_MODE_SUPPORT_IS_AVAILABLE) */
#else
        if(TRGMUX_IP_STATUS_SUCCESS != Trgmux_Ip_HwAcc_Init(LocTrgmuxBase,TRGMUX_IP_TRGMUXn_INSTANCE_COUNT(LocHwInst)))
#endif /* #ifdef MCAL_ENABLE_USER_MODE_SUPPORT */
        {
            Status =  TRGMUX_IP_STATUS_LOCKED;
        }
        else
        {
            /* Do nothing */
        }
    }

    if(TRGMUX_IP_STATUS_SUCCESS == Status)
    {
        /* Set register with configured value */
        for(LocTriggerIdx = 0U; LocTriggerIdx < pxTrgmuxInit->NumOfLogicTriger; LocTriggerIdx++)
        {
            LocInst = pxTrgmuxInit->paxLogicTrigger[LocTriggerIdx]->HwInstId;
            LocOutput = pxTrgmuxInit->paxLogicTrigger[LocTriggerIdx]->Output;
            LocInput = pxTrgmuxInit->paxLogicTrigger[LocTriggerIdx]->Input;
            LocTrgmuxBase = Trgmux_Ip_paxBaseInst[LocInst];
            Trgmux_Ip_HwAcc_SetInputForOutput(LocTrgmuxBase, LocInst, LocInput, LocOutput);
        }

        /* Set register lock */
        for(LocTriggerIdx = 0U; LocTriggerIdx < pxTrgmuxInit->NumOfLogicTriger; LocTriggerIdx++)
        {
            LocLock = pxTrgmuxInit->paxLogicTrigger[LocTriggerIdx]->Lock;
            if(TRUE == LocLock)
            {
                LocInst = pxTrgmuxInit->paxLogicTrigger[LocTriggerIdx]->HwInstId;
                LocTrgmuxBase = Trgmux_Ip_paxBaseInst[LocInst];
                LocOutput = pxTrgmuxInit->paxLogicTrigger[LocTriggerIdx]->Output;
                Trgmux_Ip_HwAcc_SetLockForOutput(LocTrgmuxBase, LocOutput);
            }
        }

        Trgmux_Ip_pxInit = pxTrgmuxInit;
    }
    else
    {
        /* Do nothing*/
    }

    /* Exit exclusive area to protect TRGMUXn */
    SchM_Exit_Mcl_MCL_EXCLUSIVE_AREA_19();

    return Status;
}

Trgmux_Ip_StatusType Trgmux_Ip_SetInput(const uint32 LogicTrigger, const uint32 Input)
{
    uint32 LocHwInst = Trgmux_Ip_pxInit->paxLogicTrigger[LogicTrigger]->HwInstId;
    uint32 LocOutput = Trgmux_Ip_pxInit->paxLogicTrigger[LogicTrigger]->Output;
#if (STD_ON == TRGMUX_IP_MULTIPARTITION_IS_AVAILABLE)
    uint8 UserId = Trgmux_Ip_pxInit->paxLogicTrigger[LogicTrigger]->UserId;
#endif /* STD_ON == TRGMUX_IP_MULTIPARTITION_IS_AVAILABLE */
    TRGMUX_Type * LocTrgmuxBase = Trgmux_Ip_paxBaseInst[LocHwInst];
    Trgmux_Ip_StatusType Status = TRGMUX_IP_STATUS_SUCCESS;

#if (STD_ON == TRGMUX_IP_MULTIPARTITION_IS_AVAILABLE)
    Status = Static_Trgmux_Ip_ValidateMultiPartitionChannelCall(UserId);
    if(TRGMUX_IP_STATUS_SUCCESS == Status)
    {
#endif /* STD_ON == TRGMUX_IP_MULTIPARTITION_IS_AVAILABLE */
    #if (STD_ON == TRGMUX_IP_USER_MODE_SUPPORT_IS_AVAILABLE)
        /*LDRA_NOANALYSIS*/
        if(0UL != Trgmux_Ip_HwAcc_GetLockForOutput(LocTrgmuxBase, LocOutput))
        /*LDRA_ANALYSIS*/
    #else
        if(FALSE != Trgmux_Ip_HwAcc_GetLockForOutput(LocTrgmuxBase, LocOutput))
    #endif
        {
            Status = TRGMUX_IP_STATUS_LOCKED;
        }

        if(TRGMUX_IP_STATUS_LOCKED != Status)
        {
            /* Enter exclusive area to protect TRGMUXn */
            SchM_Enter_Mcl_MCL_EXCLUSIVE_AREA_20();
            Trgmux_Ip_HwAcc_SetInputForOutput(LocTrgmuxBase, (uint8)LocHwInst, Input, LocOutput);
            /* Exit exclusive area to protect TRGMUXn */
            SchM_Exit_Mcl_MCL_EXCLUSIVE_AREA_20();
        }
        else
        {
            /* Do nothing */
        }
#if (STD_ON == TRGMUX_IP_MULTIPARTITION_IS_AVAILABLE)
    }
#endif /* STD_ON == TRGMUX_IP_MULTIPARTITION_IS_AVAILABLE */

    return Status;
}

Trgmux_Ip_StatusType Trgmux_Ip_SetLock(const uint32 LogicTrigger)
{
    uint32 LocHwInst = Trgmux_Ip_pxInit->paxLogicTrigger[LogicTrigger]->HwInstId;
    uint32 LocOutput = Trgmux_Ip_pxInit->paxLogicTrigger[LogicTrigger]->Output;
#if (STD_ON == TRGMUX_IP_MULTIPARTITION_IS_AVAILABLE)
    uint8 UserId = Trgmux_Ip_pxInit->paxLogicTrigger[LogicTrigger]->UserId;
#endif /* STD_ON == TRGMUX_IP_MULTIPARTITION_IS_AVAILABLE */
    TRGMUX_Type * LocTrgmuxBase = Trgmux_Ip_paxBaseInst[LocHwInst];
    Trgmux_Ip_StatusType Status = TRGMUX_IP_STATUS_SUCCESS;

#if (STD_ON == TRGMUX_IP_MULTIPARTITION_IS_AVAILABLE)
    Status = Static_Trgmux_Ip_ValidateMultiPartitionChannelCall(UserId);
    if(TRGMUX_IP_STATUS_SUCCESS == Status)
    {
#endif /* STD_ON == TRGMUX_IP_MULTIPARTITION_IS_AVAILABLE */
    #if (STD_ON == TRGMUX_IP_USER_MODE_SUPPORT_IS_AVAILABLE)
        /*LDRA_NOANALYSIS*/
        if(0UL != Trgmux_Ip_HwAcc_GetLockForOutput(LocTrgmuxBase, LocOutput))
        /*LDRA_ANALYSIS*/
    #else
        if(FALSE != Trgmux_Ip_HwAcc_GetLockForOutput(LocTrgmuxBase, LocOutput))
    #endif
        {
            Status = TRGMUX_IP_STATUS_LOCKED;
        }

        if(TRGMUX_IP_STATUS_LOCKED != Status)
        {
            /* Enter exclusive area to protect TRGMUXn */
            SchM_Enter_Mcl_MCL_EXCLUSIVE_AREA_21();
            Trgmux_Ip_HwAcc_SetLockForOutput(LocTrgmuxBase, LocOutput);
            /* Exit exclusive area to protect TRGMUXn */
            SchM_Exit_Mcl_MCL_EXCLUSIVE_AREA_21();
        }
        else
        {
            /*Do nothing*/
        }
#if (STD_ON == TRGMUX_IP_MULTIPARTITION_IS_AVAILABLE)
    }
#endif /* STD_ON == TRGMUX_IP_MULTIPARTITION_IS_AVAILABLE */

    return Status;
}

#define MCL_STOP_SEC_CODE
#include "Mcl_MemMap.h"

#endif /* TRGMUX_IP_IS_AVAILABLE */

#ifdef __cplusplus
}
#endif

/** @} */
