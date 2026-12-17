/**
 * \author Mr.Nobody
 * \file Adf_Reg.h
 * \ingroup Adf
 * \brief Adf module Reg component header file
 *
 * This component contains the functionality for register operations. It is
 * private to the module (the register access is not shared with other
 * modules). The registers are in two blocks: the clock generator register
 * (CKGCR) is in the global block of the ADF1 instance, every other register
 * belongs to the register block of the digital filter (ADF1_Filter0).
 *
 */
#ifndef ADF_REG_ADF_REG_H
#define ADF_REG_ADF_REG_H
#ifdef __cplusplus
extern "C" {
#endif
/* ============================= INCLUDES =================================== */
#include "Adf_Types.h"                      /* Module types definition        */
/* ============================= TYPEDEFS =================================== */

/** \brief Raw register value */
typedef uint32_t adf_RegValue_t;

/** \brief Raw register bit mask */
typedef uint32_t adf_RegMask_t;

/** \brief Address of a register as an integer (the register address of the DMA) */
typedef uint32_t adf_RegAddr_t;

/** \brief List of the ADF registers used by the module */
typedef enum
{
    ADF_REG_CKGCR = 0u, /**< ADF clock generator control register (global block)    */
    ADF_REG_SITFCR,     /**< ADF serial interface control register                  */
    ADF_REG_BSMXCR,     /**< ADF bitstream matrix control register                  */
    ADF_REG_DFLTCR,     /**< ADF digital filter control register                    */
    ADF_REG_DFLTCICR,   /**< ADF CIC configuration register                         */
    ADF_REG_DFLTRSFR,   /**< ADF reshape filter configuration register              */
    ADF_REG_DFLTIER,    /**< ADF filter interrupt enable register                   */
    ADF_REG_DFLTISR,    /**< ADF filter interrupt status register                   */
    ADF_REG_SADCR,      /**< ADF sound activity detector control register           */
    ADF_REG_SADCFGR,    /**< ADF sound activity detector configuration register     */
    ADF_REG_SADANLVR,   /**< ADF sound activity detector ambient noise level        */
    ADF_REG_DFLTDR,     /**< ADF digital filter data register                       */
    ADF_REG_CNT         /**< Count of available registers                           */
}   adf_RegId_t;

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** \brief Register value without any bit set */
#define ADF_REG_BITS_CLEAR      ( 0u )

/* ========================= EXPORTED MACROS ================================ */

/* ========================= EXPORTED VARIABLES ============================= */

/* ======================== EXPORTED FUNCTIONS ============================== */

/* ---------------------------- Generic accessors --------------------------- */
void                Adf_Set_RegBit          ( adf_RegId_t regId, adf_RegMask_t bitMask );
void                Adf_Reset_RegBit        ( adf_RegId_t regId, adf_RegMask_t bitMask );
adf_RegValue_t      Adf_Get_RegBit          ( adf_RegId_t regId, adf_RegMask_t bitMask );
void                Adf_Set_RegVal          ( adf_RegId_t regId, adf_RegMask_t regMask, adf_RegValue_t regValue );
adf_RegValue_t      Adf_Get_RegVal          ( adf_RegId_t regId, adf_RegMask_t regMask );
void                Adf_Write_Reg           ( adf_RegId_t regId, adf_RegValue_t regValue );
adf_RegAddr_t       Adf_Get_RegAddr         ( adf_RegId_t regId );

/* ----------------------------- Register protocol -------------------------- */
adf_RequestState_t  Adf_Reg_Wait_RegBitSet  ( adf_RegId_t regId, adf_RegMask_t bitMask );
adf_RequestState_t  Adf_Reg_Wait_RegBitClr  ( adf_RegId_t regId, adf_RegMask_t bitMask );
adf_RequestState_t  Adf_Reg_Wait_RegVal     ( adf_RegId_t regId, adf_RegMask_t regMask, adf_RegValue_t regValue );

#ifdef __cplusplus
}
#endif
#endif /* ADF_REG_ADF_REG_H */
