/**
 * \author Mr.Nobody
 * \file Adf_Reg.c
 * \ingroup Adf
 * \brief Adf module Reg component source file
 *
 * This component contains the functionality for register operations of the
 * ADF peripheral: the address of a register is built from the base address of
 * the global register block (ADF1) or of the register block of the digital
 * filter (ADF1_Filter0) and the byte offset of the register inside the CMSIS
 * structure of that block. The CMSIS headers describe the ADF with the types of
 * the MDF (MDF_TypeDef, MDF_Filter_TypeDef).
 *
 */

/* ============================= INCLUDES =================================== */
#include "Adf_Reg.h"                        /* Module Reg component header    */
#include "Stm32.h"                          /* Device registers definition    */
#include "stddef.h"                         /* offsetof() definition          */

#if defined(ADF1)

/* ========================== PRIVATE DECLARATIONS =========================== */

/** \brief Count of read-back iterations of a wait on a register bit */
#define ADF_REG_WAIT_TIMEOUT_RAW     ( 10000u )

/** \brief Byte offset of a register inside its CMSIS register block */
typedef uint32_t adf_RegOffset_t;

/** \brief Register block that holds a register */
typedef enum
{
    ADF_REG_SCOPE_GLOBAL = 0u, /**< Global register block (ADF1)                  */
    ADF_REG_SCOPE_FILTER,      /**< Register block of the filter (ADF1_Filter0)   */
    ADF_REG_SCOPE_CNT          /**< Count of the register blocks                  */
}   adf_RegScope_t;

/** \brief Location of a register */
typedef struct
{
    adf_RegScope_t  Scope;  /**< Register block that holds the register  */
    adf_RegOffset_t Offset; /**< Byte offset inside the register block   */
}   adf_RegInfo_t;

/* =========================== LOCAL VARIABLES ============================== */

/** \brief Base address of the global register block */
static MDF_TypeDef * const adf_GlobalBase = ADF1;

/** \brief Base address of the register block of the filter */
static MDF_Filter_TypeDef * const adf_FilterBase = ADF1_Filter0;

/** \brief Location of every used ADF register, indexed by adf_RegId_t */
static const adf_RegInfo_t adf_RegInfo[ ADF_REG_CNT ] =
{
    { ADF_REG_SCOPE_GLOBAL, offsetof( MDF_TypeDef,        CKGCR    ) }, /**< ADF_REG_CKGCR    */
    { ADF_REG_SCOPE_FILTER, offsetof( MDF_Filter_TypeDef, SITFCR   ) }, /**< ADF_REG_SITFCR   */
    { ADF_REG_SCOPE_FILTER, offsetof( MDF_Filter_TypeDef, BSMXCR   ) }, /**< ADF_REG_BSMXCR   */
    { ADF_REG_SCOPE_FILTER, offsetof( MDF_Filter_TypeDef, DFLTCR   ) }, /**< ADF_REG_DFLTCR   */
    { ADF_REG_SCOPE_FILTER, offsetof( MDF_Filter_TypeDef, DFLTCICR ) }, /**< ADF_REG_DFLTCICR */
    { ADF_REG_SCOPE_FILTER, offsetof( MDF_Filter_TypeDef, DFLTRSFR ) }, /**< ADF_REG_DFLTRSFR */
    { ADF_REG_SCOPE_FILTER, offsetof( MDF_Filter_TypeDef, DFLTIER  ) }, /**< ADF_REG_DFLTIER  */
    { ADF_REG_SCOPE_FILTER, offsetof( MDF_Filter_TypeDef, DFLTISR  ) }, /**< ADF_REG_DFLTISR  */
    { ADF_REG_SCOPE_FILTER, offsetof( MDF_Filter_TypeDef, SADCR    ) }, /**< ADF_REG_SADCR    */
    { ADF_REG_SCOPE_FILTER, offsetof( MDF_Filter_TypeDef, SADCFGR  ) }, /**< ADF_REG_SADCFGR  */
    { ADF_REG_SCOPE_FILTER, offsetof( MDF_Filter_TypeDef, SADANLVR ) }, /**< ADF_REG_SADANLVR */
    { ADF_REG_SCOPE_FILTER, offsetof( MDF_Filter_TypeDef, DFLTDR   ) }, /**< ADF_REG_DFLTDR   */
};

_Static_assert( ( sizeof( adf_RegInfo ) / sizeof( adf_RegInfo_t ) ) == ADF_REG_CNT,
                 "Adf_Reg: adf_RegInfo has incorrect size." );


/* ========================== PRIVATE FUNCTIONS ============================== */

/**
 * \brief Builds the register address of a register.
 *
 * \param regId [in] : Register identification.
 *
 * \return Address of the register, or ADF_NULL_PTR for an invalid parameter.
 */
static volatile uint32_t * Adf_Reg_GetAddr( adf_RegId_t regId )
{
    volatile uint32_t *regAddr = ADF_NULL_PTR;

    if( ADF_REG_CNT > regId )
    {
        const adf_RegInfo_t * const regInfo = &adf_RegInfo[ regId ];

        if( ADF_REG_SCOPE_GLOBAL == regInfo->Scope )
        {
            regAddr = (volatile uint32_t *)( (uint8_t *)adf_GlobalBase + regInfo->Offset );
        }
        else
        {
            regAddr = (volatile uint32_t *)( (uint8_t *)adf_FilterBase + regInfo->Offset );
        }
    }
    else
    {
        /* Invalid register ID, no address is built */
        regAddr = ADF_NULL_PTR;
    }

    return ( regAddr );
}

/* ========================= EXPORTED FUNCTIONS =============================== */

/**
 * \brief Sets the register bit(s) with the given mask.
 *
 * \param regId   [in] : Register identification
 * \param bitMask [in] : Mask to apply to the register
 */
void Adf_Set_RegBit( adf_RegId_t regId, adf_RegMask_t bitMask )
{
    volatile uint32_t *regAddr = Adf_Reg_GetAddr( regId );

    if( ADF_NULL_PTR != regAddr )
    {
        *regAddr |= bitMask;
    }
    else
    {
        /* Invalid register ID, no action required */
    }
}


/**
 * \brief Resets the register bit(s) with the given mask.
 *
 * \param regId   [in] : Register identification
 * \param bitMask [in] : Mask to apply to the register
 */
void Adf_Reset_RegBit( adf_RegId_t regId, adf_RegMask_t bitMask )
{
    volatile uint32_t *regAddr = Adf_Reg_GetAddr( regId );

    if( ADF_NULL_PTR != regAddr )
    {
        *regAddr &= ~bitMask;
    }
    else
    {
        /* Invalid register ID, no action required */
    }
}


/**
 * \brief Gets the register bit(s) value with the given mask.
 *
 * \param regId   [in] : Register identification
 * \param bitMask [in] : Mask to apply to the register
 *
 * \return Register bit value with applied mask, ADF_REG_BITS_CLEAR for an invalid parameter.
 */
adf_RegValue_t Adf_Get_RegBit( adf_RegId_t regId, adf_RegMask_t bitMask )
{
    volatile uint32_t *regAddr  = Adf_Reg_GetAddr( regId );
    adf_RegValue_t     retValue = ADF_REG_BITS_CLEAR;

    if( ADF_NULL_PTR != regAddr )
    {
        retValue = ( *regAddr & bitMask );
    }
    else
    {
        /* Invalid register ID, no bit is set */
        retValue = ADF_REG_BITS_CLEAR;
    }

    return ( retValue );
}


/**
 * \brief Updates the register value with the given mask and value.
 *
 * \param regId    [in] : Register identification
 * \param regMask  [in] : Mask to apply to the register
 * \param regValue [in] : Value to set in the register
 */
void Adf_Set_RegVal( adf_RegId_t regId, adf_RegMask_t regMask, adf_RegValue_t regValue )
{
    volatile uint32_t *regAddr = Adf_Reg_GetAddr( regId );

    if( ADF_NULL_PTR != regAddr )
    {
        *regAddr = ( ( *regAddr & ~regMask ) | ( regValue & regMask ) );
    }
    else
    {
        /* Invalid register ID, no action required */
    }
}


/**
 * \brief Gets the register value with the given mask.
 *
 * \param regId   [in] : Register identification
 * \param regMask [in] : Mask to apply to the register
 *
 * \return Register value with applied mask, ADF_REG_BITS_CLEAR for an invalid parameter.
 */
adf_RegValue_t Adf_Get_RegVal( adf_RegId_t regId, adf_RegMask_t regMask )
{
    volatile uint32_t *regAddr  = Adf_Reg_GetAddr( regId );
    adf_RegValue_t     retValue = ADF_REG_BITS_CLEAR;

    if( ADF_NULL_PTR != regAddr )
    {
        retValue = ( *regAddr & regMask );
    }
    else
    {
        /* Invalid register ID, no bit is set */
        retValue = ADF_REG_BITS_CLEAR;
    }

    return ( retValue );
}


/**
 * \brief Writes the whole register (the status flags that are cleared by writing one need it:
 *        a read-modify-write would clear every flag that is set).
 *
 * \param regId    [in] : Register identification
 * \param regValue [in] : Value to write
 */
void Adf_Write_Reg( adf_RegId_t regId, adf_RegValue_t regValue )
{
    volatile uint32_t *regAddr = Adf_Reg_GetAddr( regId );

    if( ADF_NULL_PTR != regAddr )
    {
        *regAddr = regValue;
    }
    else
    {
        /* Invalid register ID, no action required */
    }
}


/**
 * \brief Gets the address of a register (the data register is the source of the DMA transfer).
 *
 * \param regId [in] : Register identification
 *
 * \return Address of the register, 0 for an invalid parameter.
 */
adf_RegAddr_t Adf_Get_RegAddr( adf_RegId_t regId )
{
    volatile uint32_t *regAddr = Adf_Reg_GetAddr( regId );
    adf_RegAddr_t      retAddr = 0u;

    if( ADF_NULL_PTR != regAddr )
    {
        retAddr = (adf_RegAddr_t)(uintptr_t)regAddr;
    }
    else
    {
        /* Invalid register ID, no address */
        retAddr = 0u;
    }

    return ( retAddr );
}


/**
 * \brief Waits (bounded) until every bit of the mask is set in the register.
 *
 * \param regId   [in] : Register identification
 * \param bitMask [in] : Mask of the bit(s) to wait for
 *
 * \return ADF_REQUEST_OK once every bit of the mask is set, ADF_REQUEST_ERROR on timeout.
 */
adf_RequestState_t Adf_Reg_Wait_RegBitSet( adf_RegId_t regId, adf_RegMask_t bitMask )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;
    adf_RegValue_t     bitValue = ADF_REG_BITS_CLEAR;

    for( uint32_t idx = 0u;
         ( ADF_REG_WAIT_TIMEOUT_RAW > idx ) &&
         ( bitMask                 != bitValue ) ;
         idx++ )
    {
        bitValue = Adf_Get_RegBit( regId, bitMask );
    }

    if( bitMask == bitValue )
    {
        retState = ADF_REQUEST_OK;
    }
    else
    {
        retState = ADF_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Waits (bounded) until every bit of the mask is cleared in the register.
 *
 * \param regId   [in] : Register identification
 * \param bitMask [in] : Mask of the bit(s) to wait for
 *
 * \return ADF_REQUEST_OK once every bit of the mask is cleared, ADF_REQUEST_ERROR on timeout.
 */
adf_RequestState_t Adf_Reg_Wait_RegBitClr( adf_RegId_t regId, adf_RegMask_t bitMask )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;
    adf_RegValue_t     bitValue = bitMask;

    for( uint32_t idx = 0u;
         ( ADF_REG_WAIT_TIMEOUT_RAW > idx ) &&
         ( ADF_REG_BITS_CLEAR      != bitValue ) ;
         idx++ )
    {
        bitValue = Adf_Get_RegBit( regId, bitMask );
    }

    if( ADF_REG_BITS_CLEAR == bitValue )
    {
        retState = ADF_REQUEST_OK;
    }
    else
    {
        retState = ADF_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Waits (bounded) until the masked bits of the register read as the given value (the fields that
 *        are resynchronized to the processing clock take a few clock periods to be applied).
 *
 * \param regId    [in] : Register identification
 * \param regMask  [in] : Mask of the field(s) to compare
 * \param regValue [in] : Expected value of the masked field(s)
 *
 * \return ADF_REQUEST_OK once the masked bits equal the value, ADF_REQUEST_ERROR on timeout.
 */
adf_RequestState_t Adf_Reg_Wait_RegVal( adf_RegId_t regId, adf_RegMask_t regMask, adf_RegValue_t regValue )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;
    adf_RegValue_t     expected = ( regValue & regMask );
    adf_RegValue_t     current  = ~expected;

    for( uint32_t idx = 0u;
         ( ADF_REG_WAIT_TIMEOUT_RAW > idx ) &&
         ( expected                != current ) ;
         idx++ )
    {
        current = Adf_Get_RegVal( regId, regMask );
    }

    if( expected == current )
    {
        retState = ADF_REQUEST_OK;
    }
    else
    {
        retState = ADF_REQUEST_ERROR;
    }

    return ( retState );
}

#endif /* ADF1 */
