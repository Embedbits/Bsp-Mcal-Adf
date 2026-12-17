/**
 * \author Mr.Nobody
 * \file Adf_Sad.c
 * \ingroup Adf
 * \brief Adf module sound activity detector source file (STM32H5 lines with the ADF peripheral)
 *
 * The configuration of the sound activity detector (SAD), its enabling and disabling, its state, the ambient noise
 * level and the report of its event to the callback. The detector watches the samples of the digital filter, so the
 * filter has to run: Adf_Set_SadActive starts the acquisition when the filter is stopped. The registers of the
 * detector are protected while it is enabled, the configuration is changed only while it is disabled. On the lines
 * without the ADF peripheral every exported function checks it (defined(ADF1)) and only returns ADF_REQUEST_ERROR.
 *
 */
/* ============================== INCLUDES ================================== */
#include "Adf.h"                            /* Own private declarations       */
#include "Adf_Reg.h"                        /* Module Reg component header    */
#include "Stm32.h"                          /* Device registers definition    */

#if defined(ADF1)

/* ========================== PRIVATE DECLARATIONS =========================== */

/** \brief SADST field value: the detector learns the noise */
#define ADF_SADST_LEARN                 ( 0u )

/** \brief SADST field value: the detector monitors the signal */
#define ADF_SADST_MONITOR               ( 1u )

/** \brief SADST field value: the detector found a sound */
#define ADF_SADST_DETECT                ( 3u )

/** \brief Mask of the level fields (15 bits) */
#define ADF_SAD_LEVEL_MASK              ( 0x7FFFu )

/** \brief Mask of the fields of the SAD control register that the configuration writes */
#define ADF_SADCR_CONFIG_MASK           ( MDF_SADCR_SADMOD_Msk | MDF_SADCR_FRSIZE_Msk | MDF_SADCR_HYSTEN_Msk | \
                                          MDF_SADCR_DETCFG_Msk | MDF_SADCR_DATCAP_Msk                          )

/** \brief Mask of the fields of the SAD configuration register that the configuration writes */
#define ADF_SADCFGR_CONFIG_MASK         ( MDF_SADCFGR_SNTHR_Msk | MDF_SADCFGR_ANSLP_Msk | MDF_SADCFGR_LFRNB_Msk | \
                                          MDF_SADCFGR_HGOVR_Msk | MDF_SADCFGR_ANMIN_Msk                         )

/* =========================== LOCAL VARIABLES ============================== */

/** \brief SADMOD field value of the working modes, indexed by adf_SadMode_t (the noise mode is 1x, the value 2) */
static const uint32_t adf_SadModeCode[ ADF_SAD_MODE_CNT ] = { 0u, 1u, 2u };

_Static_assert( ( sizeof( adf_SadModeCode ) / sizeof( uint32_t ) ) == ADF_SAD_MODE_CNT,
                 "Adf_Sad: adf_SadModeCode has incorrect size." );


/** \brief DATCAP field value of the capture modes, indexed by adf_SadCapture_t (always is 1x, the value 3) */
static const uint32_t adf_SadCaptureCode[ ADF_SAD_CAPTURE_CNT ] = { 0u, 1u, 3u };

_Static_assert( ( sizeof( adf_SadCaptureCode ) / sizeof( uint32_t ) ) == ADF_SAD_CAPTURE_CNT,
                 "Adf_Sad: adf_SadCaptureCode has incorrect size." );

/* ========================== PRIVATE FUNCTIONS ============================== */

/**
 * \brief Reads the state of the detector from the hardware.
 *
 * \param sadState [out] : State of the detector (learning, monitoring or sound detected).
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR for a state that the device does not define.
 */
static adf_RequestState_t AdfSad_Read_State( adf_SadState_t * const sadState )
{
    adf_RequestState_t   retState = ADF_REQUEST_OK;
    const adf_RegValue_t stateBits = ( Adf_Get_RegVal( ADF_REG_SADCR, MDF_SADCR_SADST_Msk ) >> MDF_SADCR_SADST_Pos );

    if( ADF_SADST_LEARN == stateBits )
    {
        *sadState = ADF_SAD_LEARNING;
    }
    else if( ADF_SADST_MONITOR == stateBits )
    {
        *sadState = ADF_SAD_MONITORING;
    }
    else if( ADF_SADST_DETECT == stateBits )
    {
        *sadState = ADF_SAD_SOUND_DETECTED;
    }
    else
    {
        /* The reserved state value */
        retState = ADF_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Writes the configuration registers of the detector and verifies them by read-back (the detector is
 *        disabled).
 *
 * \param sadConfig [in] : Valid configuration of the detector.
 *
 * \return ADF_REQUEST_OK when the registers hold the configuration, ADF_REQUEST_ERROR otherwise.
 */
static adf_RequestState_t AdfSad_Program( const adf_SadConfig_t * const sadConfig )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;
    adf_RegValue_t     crValue  = ( ( adf_SadModeCode[ sadConfig->Mode ]       << MDF_SADCR_SADMOD_Pos ) |
                                    ( (uint32_t)sadConfig->FrameSize           << MDF_SADCR_FRSIZE_Pos ) |
                                    ( adf_SadCaptureCode[ sadConfig->Capture ] << MDF_SADCR_DATCAP_Pos )   );
    adf_RegValue_t     cfgValue = ( ( (uint32_t)sadConfig->Threshold           << MDF_SADCFGR_SNTHR_Pos ) |
                                    ( (uint32_t)sadConfig->NoiseSlope          << MDF_SADCFGR_ANSLP_Pos ) |
                                    ( (uint32_t)sadConfig->LearnFrames         << MDF_SADCFGR_LFRNB_Pos ) |
                                    ( (uint32_t)sadConfig->Hangover            << MDF_SADCFGR_HGOVR_Pos ) |
                                    ( (uint32_t)sadConfig->NoiseMin            << MDF_SADCFGR_ANMIN_Pos )   );

    if( ADF_FUNCTION_ACTIVE == sadConfig->Hysteresis )
    {
        crValue |= MDF_SADCR_HYSTEN;
    }
    else
    {
        /* The hysteresis is off */
    }

    if( ADF_FUNCTION_ACTIVE == sadConfig->EventOnExit )
    {
        crValue |= MDF_SADCR_DETCFG;
    }
    else
    {
        /* The event is generated when the detector enters the monitoring state only */
    }

    /* The registers are protected while the detector is active */
    retState = Adf_Reg_Wait_RegBitClr( ADF_REG_SADCR, MDF_SADCR_SADACTIVE );

    if( ADF_REQUEST_OK == retState )
    {
        Adf_Set_RegVal( ADF_REG_SADCR, ADF_SADCR_CONFIG_MASK, crValue );
        Adf_Set_RegVal( ADF_REG_SADCFGR, ADF_SADCFGR_CONFIG_MASK, cfgValue );

        const adf_RequestState_t crState  = Adf_Reg_Wait_RegVal( ADF_REG_SADCR, ADF_SADCR_CONFIG_MASK, crValue );
        const adf_RequestState_t cfgState = Adf_Reg_Wait_RegVal( ADF_REG_SADCFGR, ADF_SADCFGR_CONFIG_MASK, cfgValue );

        if( ( ADF_REQUEST_ERROR == crState  ) ||
            ( ADF_REQUEST_ERROR == cfgState )    )
        {
            retState = ADF_REQUEST_ERROR;
        }
        else
        {
            /* The registers hold the configuration */
        }
    }
    else
    {
        /* The detector stays active */
    }

    return ( retState );
}

/* ========================= EXPORTED FUNCTIONS =============================== */

/**
 * \brief Checks the configuration of the detector (nothing is written).
 *
 * \param sadConfig [in] : Configuration of the detector.
 *
 * \return ADF_REQUEST_OK for a valid configuration, ADF_REQUEST_ERROR otherwise (the hysteresis cannot be used in the
 *         noise mode).
 */
adf_RequestState_t AdfSad_Check_Config( const adf_SadConfig_t * const sadConfig )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

    if( ( ADF_SAD_MODE_CNT      >  sadConfig->Mode        ) &&
        ( ADF_SAD_FRAME_CNT     >  sadConfig->FrameSize   ) &&
        ( ADF_FUNCTION_ACTIVE   >= sadConfig->Hysteresis  ) &&
        ( ADF_SAD_THRESHOLD_CNT >  sadConfig->Threshold   ) &&
        ( ADF_SAD_NOISE_MIN_MAX >= sadConfig->NoiseMin    ) &&
        ( ADF_SAD_LEARN_CNT     >  sadConfig->LearnFrames ) &&
        ( ADF_SAD_SLOPE_MAX     >= sadConfig->NoiseSlope  ) &&
        ( ADF_SAD_HANGOVER_CNT  >  sadConfig->Hangover    ) &&
        ( ADF_FUNCTION_ACTIVE   >= sadConfig->EventOnExit ) &&
        ( ADF_SAD_CAPTURE_CNT   >  sadConfig->Capture     )    )
    {
        retState = ADF_REQUEST_OK;
    }
    else
    {
        retState = ADF_REQUEST_ERROR;
    }

    if( ( ADF_REQUEST_OK      == retState              ) &&
        ( ADF_SAD_MODE_NOISE  == sadConfig->Mode       ) &&
        ( ADF_FUNCTION_ACTIVE == sadConfig->Hysteresis )    )
    {
        /* The hysteresis cannot be used when the estimated noise level is compared */
        retState = ADF_REQUEST_ERROR;
    }
    else
    {
        /* The hysteresis fits the mode */
    }

    return ( retState );
}


/**
 * \brief Disables the sound activity detector and waits until it is inactive (its state is reset).
 *
 * \return ADF_REQUEST_OK when the detector is inactive, ADF_REQUEST_ERROR on a timeout.
 */
adf_RequestState_t AdfSad_Disable( void )
{
    adf_ModuleData_t * const data = AdfPriv_Get_Data();
    adf_RequestState_t       retState = ADF_REQUEST_ERROR;

    Adf_Reset_RegBit( ADF_REG_SADCR, MDF_SADCR_SADEN );
    retState = Adf_Reg_Wait_RegBitClr( ADF_REG_SADCR, MDF_SADCR_SADACTIVE );
    data->SadActive = ADF_FUNCTION_INACTIVE;

    return ( retState );
}


/**
 * \brief Serves the sound detection event (the interrupt of the filter): the state of the detector is read and
 *        passed to the callback.
 */
void AdfSad_Service( void )
{
    const adf_ModuleData_t * const data     = AdfPriv_Get_Data();
    adf_SadState_t                 sadState = ADF_SAD_IDLE;
    const adf_RequestState_t       readState = AdfSad_Read_State( &sadState );

    if( ( ADF_REQUEST_OK == readState                ) &&
        ( ADF_NULL_PTR   != data->Config.SadCallback )    )
    {
        data->Config.SadCallback( sadState );
    }
    else
    {
        /* The state is not defined or there is no callback */
    }
}

#endif /* ADF1 */

/**
 * \brief Sets the configuration of the sound activity detector. The detector has to be disabled.
 *
 * \param sadConfig [in] : Pointer to the configuration of the detector.
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR for an invalid configuration, an enabled detector, or when the
 *         module is not initialized (nothing is written when the request is rejected).
 */
adf_RequestState_t Adf_Set_SadConfig( const adf_SadConfig_t * const sadConfig )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

#if defined(ADF1)
    adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ( ADF_NULL_PTR          != sadConfig         ) &&
        ( ADF_FUNCTION_ACTIVE   == data->Initialized ) &&
        ( ADF_FUNCTION_INACTIVE == data->SadActive   )    )
    {
        retState = AdfSad_Check_Config( sadConfig );
    }
    else
    {
        /* Null pointer, the module is not initialized or the detector is enabled */
        retState = ADF_REQUEST_ERROR;
    }

    if( ADF_REQUEST_OK == retState )
    {
        retState = AdfSad_Program( sadConfig );

        if( ADF_REQUEST_OK == retState )
        {
            data->Sad           = *sadConfig;
            data->SadProgrammed = ADF_FUNCTION_ACTIVE;
        }
        else
        {
            /* The registers may hold a part of the new configuration: they are written again by Adf_Set_SadActive */
            data->SadProgrammed = ADF_FUNCTION_INACTIVE;
        }
    }
    else
    {
        /* The request is rejected before a register is written */
    }
#else
    (void)sadConfig;
#endif /* ADF1 */

    return ( retState );
}


/**
 * \brief Enables the sound activity detector. The configuration of the module (or the last Adf_Set_SadConfig) is
 *        written first when the registers do not hold it. The detector watches the samples of the filter, so the
 *        acquisition is started when the filter is stopped (the filter has to be configured). The detector learns
 *        the noise first and cannot detect a sound before it is done.
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR when the module is not initialized, the filter was not
 *         configured, or a step failed (the detector is disabled then).
 */
adf_RequestState_t Adf_Set_SadActive( void )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

#if defined(ADF1)
    adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ( ADF_FUNCTION_ACTIVE == data->Initialized ) &&
        ( ADF_FUNCTION_ACTIVE == data->Configured  )    )
    {
        retState = ADF_REQUEST_OK;

        if( ( ADF_FUNCTION_INACTIVE == data->SadProgrammed ) &&
            ( ADF_FUNCTION_INACTIVE == data->SadActive     )    )
        {
            retState = AdfSad_Program( &data->Sad );
        }
        else
        {
            /* The registers hold the configuration or the detector is enabled already */
        }

        if( ( ADF_REQUEST_OK        == retState        ) &&
            ( ADF_FUNCTION_INACTIVE == data->SadActive )    )
        {
            data->SadProgrammed = ADF_FUNCTION_ACTIVE;

            Adf_Write_Reg( ADF_REG_DFLTISR, MDF_DFLTISR_SDDETF );
            Adf_Set_RegBit( ADF_REG_SADCR, MDF_SADCR_SADEN );
            retState = Adf_Reg_Wait_RegBitSet( ADF_REG_SADCR, MDF_SADCR_SADACTIVE );
        }
        else
        {
            /* The detector is enabled already, or the registers could not be programmed */
        }

        if( ADF_REQUEST_OK == retState )
        {
            data->SadActive = ADF_FUNCTION_ACTIVE;
            AdfAcq_Update_Ier();
            retState = ADF_REQUEST_OK;
        }
        else
        {
            /* The detector did not start */
            (void)AdfSad_Disable();
        }
    }
    else
    {
        /* The module is not initialized or the filter was not configured */
        retState = ADF_REQUEST_ERROR;
    }

    if( ( ADF_REQUEST_OK        == retState        ) &&
        ( ADF_FUNCTION_INACTIVE == data->Acquiring )    )
    {
        /* The detector works on the samples of the filter: the filter is started */
        retState = Adf_Set_AcquisitionStart();

        if( ADF_REQUEST_ERROR == retState )
        {
            (void)AdfSad_Disable();
            AdfAcq_Update_Ier();
        }
        else
        {
            /* The filter runs */
        }
    }
    else
    {
        /* The filter runs already or a previous step failed */
    }
#endif /* ADF1 */

    return ( retState );
}


/**
 * \brief Disables the sound activity detector (its state is reset). The acquisition of the filter goes on.
 *
 * \return ADF_REQUEST_OK on success (also when the detector was disabled), ADF_REQUEST_ERROR when the module is not
 *         initialized or the detector did not stop in time.
 */
adf_RequestState_t Adf_Set_SadInactive( void )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

#if defined(ADF1)
    const adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ADF_FUNCTION_ACTIVE == data->Initialized )
    {
        retState = AdfSad_Disable();
        AdfAcq_Update_Ier();
    }
    else
    {
        /* The module is not initialized */
        retState = ADF_REQUEST_ERROR;
    }
#endif /* ADF1 */

    return ( retState );
}


/**
 * \brief Gets the state of the sound activity detector: not enabled, learning the noise, monitoring or a sound
 *        detected.
 *
 * \param sadState [out] : Pointer that receives the state.
 *
 * \return ADF_REQUEST_OK on success (a disabled detector is idle), ADF_REQUEST_ERROR for a null pointer, when the
 *         module is not initialized, or for a state the device does not define.
 */
adf_RequestState_t Adf_Get_SadState( adf_SadState_t * const sadState )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

#if defined(ADF1)
    const adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ( ADF_NULL_PTR        != sadState          ) &&
        ( ADF_FUNCTION_ACTIVE == data->Initialized )    )
    {
        if( ADF_FUNCTION_ACTIVE == data->SadActive )
        {
            retState = AdfSad_Read_State( sadState );
        }
        else
        {
            /* The detector is not enabled */
            *sadState = ADF_SAD_IDLE;
            retState  = ADF_REQUEST_OK;
        }
    }
    else
    {
        /* Null pointer or the module is not initialized */
        retState = ADF_REQUEST_ERROR;
    }
#else
    (void)sadState;
#endif /* ADF1 */

    return ( retState );
}


/**
 * \brief Gets the ambient noise level that the detector estimated. The hardware refreshes the value after the flag of
 *        the sound level is cleared, so the flag is cleared here and the next call returns the next value. A
 *        disabled detector has no level (0).
 *
 * \param noiseLevel [out] : Pointer that receives the noise level.
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR for a null pointer or when the module is not initialized.
 */
adf_RequestState_t Adf_Get_NoiseLevel( adf_Level_t * const noiseLevel )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

#if defined(ADF1)
    const adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ( ADF_NULL_PTR        != noiseLevel        ) &&
        ( ADF_FUNCTION_ACTIVE == data->Initialized )    )
    {
        if( ADF_FUNCTION_ACTIVE == data->SadActive )
        {
            const adf_RegValue_t level = Adf_Get_RegVal( ADF_REG_SADANLVR, ADF_SAD_LEVEL_MASK );

            *noiseLevel = (adf_Level_t)level;
            Adf_Write_Reg( ADF_REG_DFLTISR, MDF_DFLTISR_SDLVLF );
        }
        else
        {
            /* The detector is not enabled, there is no noise level */
            *noiseLevel = 0u;
        }

        retState = ADF_REQUEST_OK;
    }
    else
    {
        /* Null pointer or the module is not initialized */
        retState = ADF_REQUEST_ERROR;
    }
#else
    (void)noiseLevel;
#endif /* ADF1 */

    return ( retState );
}
