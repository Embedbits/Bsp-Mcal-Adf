/**
 * \author Mr.Nobody
 * \file Adf_Acq.c
 * \ingroup Adf
 * \brief Adf module acquisition source file (STM32H5 lines with the ADF peripheral)
 *
 * The acquisition (start, stop, single samples), the stream of the samples (POLL, ISR and DMA transfer mode),
 * the error reports and the interrupt of the filter. The stream of the POLL and ISR mode is filled from the
 * receive FIFO of the filter; in the DMA mode one Gpdma channel moves the samples (the channel is armed again by
 * the transfer complete interrupt of a circular stream, the Gpdma module has no cyclic transfer yet). The DMA
 * request of the filter is enabled when the acquisition starts in the DMA mode, because the DMAEN bit is
 * protected while the filter runs, so a stream can be armed while the sound activity detector already runs the
 * filter. On the lines without the ADF peripheral every exported function checks it (defined(ADF1)) and only
 * returns ADF_REQUEST_ERROR.
 *
 */
/* ============================== INCLUDES ================================== */
#include "Adf.h"                            /* Own private declarations       */
#include "Adf_Reg.h"                        /* Module Reg component header    */
#include "Stm32.h"                          /* Device registers definition    */
#include "Nvic_Port.h"                      /* NVIC Port module definitions   */
#include "Gpdma_Port.h"                     /* GPDMA Port module definitions  */

#if defined(ADF1)

/* ========================== PRIVATE DECLARATIONS =========================== */

/** \brief ACQMOD field value: asynchronous continuous acquisition */
#define ADF_ACQMOD_ASYNC_CONTINUOUS     ( 0u )

/** \brief ACQMOD field value: asynchronous single acquisition */
#define ADF_ACQMOD_ASYNC_SINGLE         ( 1u )

/** \brief ACQMOD field value: synchronous continuous acquisition */
#define ADF_ACQMOD_SYNC_CONTINUOUS      ( 2u )

/** \brief ACQMOD field value: synchronous single acquisition */
#define ADF_ACQMOD_SYNC_SINGLE          ( 3u )

/** \brief TRGSRC field value: no trigger signal selected (the reset value, TRGO) */
#define ADF_TRGSRC_NONE                 ( 0u )

/** \brief TRGSRC field value: adf_trgi (EXTI line 15) */
#define ADF_TRGSRC_EXTI15               ( 2u )

/** \brief TRGSENS field value: rising edge */
#define ADF_TRGSENS_RISING              ( 0u )

/** \brief TRGSENS field value: falling edge */
#define ADF_TRGSENS_FALLING             ( 1u )

/** \brief Mask of the sample word with 24 significant bits */
#define ADF_SAMPLE_MASK_24              ( 0xFFFFFF00u )

/** \brief Mask of the sample word with 16 significant bits */
#define ADF_SAMPLE_MASK_16              ( 0xFFFF0000u )

/** \brief Highest count of the samples that one pass of the FIFO service reads (the loop is bounded) */
#define ADF_FIFO_DRAIN_MAX              ( 16u )

/** \brief Divisor that gives the half of a stream buffer */
#define ADF_HALF_DIVISOR                ( 2u )

/** \brief Count of the data items per DMA request */
#define ADF_DMA_BURST_LEN               ( 1u )

/** \brief Count of the transfers of the Gpdma transfer list */
#define ADF_DMA_TRANSFERS_CNT           ( 1u )

/** \brief Gpdma errors that are reported */
#define ADF_DMA_ERROR_MASK              ( (gpdma_ErrorMaskId_t)( (uint32_t)GPDMA_ERROR_TRANSFER      | \
                                                                 (uint32_t)GPDMA_ERROR_CONFIG_UPDATE | \
                                                                 (uint32_t)GPDMA_ERROR_CONFIG_ERROR  | \
                                                                 (uint32_t)GPDMA_ERROR_TRIG_OVERRUN    ) )

/** \brief Mask of the status flags that are cleared by writing one */
#define ADF_ISR_CLEAR_ALL               ( MDF_DFLTISR_DOVRF  | MDF_DFLTISR_SDDETF | MDF_DFLTISR_RFOVRF | \
                                          MDF_DFLTISR_CKABF  | MDF_DFLTISR_SATF   | MDF_DFLTISR_SDLVLF   )

/* ======================== FORWARD DECLARATIONS ============================ */

static void AdfAcq_Isr          ( void );
static void AdfAcq_Dma_Complete ( void );
static void AdfAcq_Dma_Half     ( void );
static void AdfAcq_Dma_Error    ( gpdma_ErrorMaskId_t errorMask );

/* =========================== LOCAL VARIABLES ============================== */

/** \brief Transfer list of the Gpdma channel (it is used by the hardware, it must be static) */
static gpdma_XferList_t adf_DmaXferList;

/* ========================== PRIVATE FUNCTIONS ============================== */

/**
 * \brief Gets the mask of the sample word for a resolution.
 *
 * \param resolution [in] : Resolution of the samples.
 *
 * \return Mask of the significant bits of the sample word.
 */
static adf_RegMask_t AdfAcq_Get_SampleMask( adf_Resolution_t resolution )
{
    adf_RegMask_t sampleMask = ADF_SAMPLE_MASK_24;

    if( ADF_RESOLUTION_16 == resolution )
    {
        sampleMask = ADF_SAMPLE_MASK_16;
    }
    else
    {
        /* 24 significant bits */
        sampleMask = ADF_SAMPLE_MASK_24;
    }

    return ( sampleMask );
}


/**
 * \brief Reports an error of the filter: the error is added to the errors of the stream and the callback is called.
 *
 * \param errorMask [in] : Errors to report (ADF_ERROR_*).
 */
static void AdfAcq_Report_Error( adf_ErrorMask_t errorMask )
{
    adf_ModuleData_t * const data = AdfPriv_Get_Data();

    data->ErrorMask = (adf_ErrorMask_t)( data->ErrorMask | errorMask );

    if( ADF_NULL_PTR != data->Config.ErrorCallback )
    {
        data->Config.ErrorCallback( errorMask );
    }
    else
    {
        /* No error callback */
    }
}


/**
 * \brief Stores a sample into the stream buffer and reports the half and the end of the buffer.
 *
 * \param sample [in] : Sample.
 */
static void AdfAcq_Store_Sample( adf_Sample_t sample )
{
    adf_ModuleData_t * const data = AdfPriv_Get_Data();
    const adf_SampleCnt_t    half = ( data->StreamCnt / ADF_HALF_DIVISOR );

    data->StreamBuffer[ data->StreamPos ] = sample;
    data->StreamPos++;

    if( data->StreamPos == half )
    {
        if( ADF_NULL_PTR != data->Config.StreamHalfCallback )
        {
            data->Config.StreamHalfCallback();
        }
        else
        {
            /* No half buffer callback */
        }
    }
    else
    {
        /* Not at the half of the buffer */
    }

    if( data->StreamPos >= data->StreamCnt )
    {
        if( ADF_BUFFER_CIRCULAR == data->StreamMode )
        {
            data->StreamPos = 0u;
        }
        else
        {
            /* A one shot buffer is complete: the stream ends, the filter keeps running */
            data->StreamActive = ADF_FUNCTION_INACTIVE;
            AdfAcq_Update_Ier();
        }

        if( ADF_NULL_PTR != data->Config.StreamCompleteCallback )
        {
            data->Config.StreamCompleteCallback();
        }
        else
        {
            /* No end of buffer callback */
        }
    }
    else
    {
        /* The buffer is not full */
    }
}


/**
 * \brief Initializes the Gpdma channel of the filter for the stream, arms it and enables its interrupts.
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR when the Gpdma module rejects a step.
 */
static adf_RequestState_t AdfAcq_Dma_Init( void )
{
    adf_ModuleData_t * const      data       = AdfPriv_Get_Data();
    const adf_DmaConfig_t * const dma        = &data->Config.Dma;
    gpdma_ConfigStruct_t          dmaConfig  = { 0 };
    gpdma_TransferConfig_t        xferConfig = { 0 };
    gpdma_RequestState_t          dmaState   = GPDMA_REQUEST_OK;
    adf_RequestState_t            retState   = ADF_REQUEST_ERROR;

    if( ADF_FUNCTION_ACTIVE == data->DmaChannelInit )
    {
        dmaState = Gpdma_Deinit( dma->PeriphId, dma->ChannelId );
        data->DmaChannelInit = ADF_FUNCTION_INACTIVE;
    }
    else
    {
        /* No previous channel to release */
    }

    xferConfig.Direction                = GPDMA_DIR_PERIPH_TO_MEMORY;
    xferConfig.EventMode                = GPDMA_TRANSFER_EVENT_BLOCK;
    xferConfig.TriggerType              = GPDMA_TRG_NOT_USED;
    xferConfig.TriggerMode              = GPDMA_TRIGGER_BLOCK;
    xferConfig.RequestSource            = GPDMA_REQ_ADF1_FLT0;
    xferConfig.RequestMode              = GPDMA_PERIPH_REQ_SINGLE;
    xferConfig.BlockSize                = (gpdma_BlockSize_t)( data->StreamCnt * sizeof( adf_Sample_t ) );
    xferConfig.BlockRepetitionCount     = 0u;
    xferConfig.SourceAddr               = (gpdma_SrcAddr_t)Adf_Get_RegAddr( ADF_REG_DFLTDR );
    xferConfig.SourceDataSize           = GPDMA_DATA_SIZE_32BITS;
    xferConfig.SourceBurstLength        = ADF_DMA_BURST_LEN;
    xferConfig.SourceAddrMode           = GPDMA_ADDR_STATIC;
    xferConfig.SourcePortId             = GPDMA_PORT_DEFAULT;
    xferConfig.SourceDataOp             = GPDMA_SRC_DATA_PRESERVE;
    xferConfig.DestinationAddr          = (gpdma_DstAddr_t)(uintptr_t)data->StreamBuffer;
    xferConfig.DestinationDataSize      = GPDMA_DATA_SIZE_32BITS;
    xferConfig.DestinationBurstLength   = ADF_DMA_BURST_LEN;
    xferConfig.DestinationAddrMode      = GPDMA_ADDR_INCREMENT;
    xferConfig.DestinationPortId        = GPDMA_PORT_DEFAULT;
    xferConfig.DestinationDataOp        = GPDMA_DEST_DATA_PRESERVE;

    if( GPDMA_REQUEST_OK == dmaState )
    {
        dmaState = Gpdma_Get_DefaultConfig( &dmaConfig );
    }
    else
    {
        /* The previous channel could not be released */
    }

    dmaConfig.PeriphId            = dma->PeriphId;
    dmaConfig.ChannelId           = dma->ChannelId;
    dmaConfig.ChannelPrio         = dma->Priority;
    dmaConfig.TransferExecMode    = GPDMA_XFER_EXEC_CONTINUOUS;
    dmaConfig.TransferConfig      = &xferConfig;
    dmaConfig.TransfersCount      = ADF_DMA_TRANSFERS_CNT;
    dmaConfig.XferListAccessMode  = GPDMA_TRANSFER_LIST_ACCESS_SINGLE;
    dmaConfig.XferList            = &adf_DmaXferList;
    dmaConfig.TransferLockState   = GPDMA_TRANSFER_LIST_LOCKED;
    dmaConfig.TransferCompleteIsr = AdfAcq_Dma_Complete;
    dmaConfig.HalfTransferIsr     = AdfAcq_Dma_Half;
    dmaConfig.ErrorIsr            = AdfAcq_Dma_Error;
    dmaConfig.ErrorMask           = ADF_DMA_ERROR_MASK;

    if( GPDMA_REQUEST_OK == dmaState )
    {
        dmaState = Gpdma_Init( &dmaConfig );
    }
    else
    {
        /* The default configuration is not available */
    }

    if( GPDMA_REQUEST_OK == dmaState )
    {
        data->DmaChannelInit = ADF_FUNCTION_ACTIVE;
        dmaState = Gpdma_Set_InterruptActive( dma->PeriphId, dma->ChannelId );
    }
    else
    {
        /* The channel could not be initialized */
    }

    if( GPDMA_REQUEST_OK == dmaState )
    {
        dmaState = Gpdma_Set_ChannelActive( dma->PeriphId, dma->ChannelId );
    }
    else
    {
        /* The channel interrupts could not be enabled */
    }

    if( GPDMA_REQUEST_OK == dmaState )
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
 * \brief Arms the Gpdma channel of the filter again for the whole stream buffer.
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR when the Gpdma module rejects a step.
 */
static adf_RequestState_t AdfAcq_Dma_Arm( void )
{
    const adf_ModuleData_t * const data      = AdfPriv_Get_Data();
    const adf_DmaConfig_t * const  dma       = &data->Config.Dma;
    const gpdma_BlockSize_t        blockSize = (gpdma_BlockSize_t)( data->StreamCnt * sizeof( adf_Sample_t ) );
    gpdma_RequestState_t           dmaState  = Gpdma_Set_BlockSize( dma->PeriphId, dma->ChannelId, blockSize );
    adf_RequestState_t             retState  = ADF_REQUEST_ERROR;

    if( GPDMA_REQUEST_OK == dmaState )
    {
        dmaState = Gpdma_Set_DestinationAddr( dma->PeriphId,
                                              dma->ChannelId,
                                              (gpdma_DstAddr_t)(uintptr_t)data->StreamBuffer );
    }
    else
    {
        /* The block size could not be set */
    }

    if( GPDMA_REQUEST_OK == dmaState )
    {
        dmaState = Gpdma_Set_ChannelActive( dma->PeriphId, dma->ChannelId );
    }
    else
    {
        /* The destination could not be set */
    }

    if( GPDMA_REQUEST_OK == dmaState )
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
 * \brief Releases the Gpdma channel of the filter (the channel is stopped, its interrupts disabled).
 *
 * \return ADF_REQUEST_OK on success (also when no channel was initialized), ADF_REQUEST_ERROR otherwise.
 */
static adf_RequestState_t AdfAcq_Dma_Release( void )
{
    adf_ModuleData_t * const      data     = AdfPriv_Get_Data();
    const adf_DmaConfig_t * const dma      = &data->Config.Dma;
    adf_RequestState_t            retState = ADF_REQUEST_OK;

    if( ADF_FUNCTION_ACTIVE == data->DmaChannelInit )
    {
        gpdma_RequestState_t irqState  = Gpdma_Set_InterruptInactive( dma->PeriphId, dma->ChannelId );
        gpdma_RequestState_t deinState = Gpdma_Deinit( dma->PeriphId, dma->ChannelId );

        data->DmaChannelInit = ADF_FUNCTION_INACTIVE;

        if( ( GPDMA_REQUEST_OK != irqState  ) ||
            ( GPDMA_REQUEST_OK != deinState )    )
        {
            retState = ADF_REQUEST_ERROR;
        }
        else
        {
            /* The channel is released */
        }
    }
    else
    {
        /* No channel to release */
    }

    return ( retState );
}


/**
 * \brief Transfer complete of the Gpdma channel: a circular stream is armed again, the end of the buffer is
 *        reported, a one shot stream ends.
 */
static void AdfAcq_Dma_Complete( void )
{
    adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ADF_BUFFER_CIRCULAR == data->StreamMode )
    {
        const adf_RequestState_t armState = AdfAcq_Dma_Arm();

        if( ADF_REQUEST_ERROR == armState )
        {
            /* The stream could not continue */
            AdfAcq_Report_Error( ADF_ERROR_DMA );
        }
        else
        {
            /* The channel receives the next buffer */
        }
    }
    else
    {
        data->StreamActive = ADF_FUNCTION_INACTIVE;
        AdfAcq_Update_Ier();
    }

    if( ADF_NULL_PTR != data->Config.StreamCompleteCallback )
    {
        data->Config.StreamCompleteCallback();
    }
    else
    {
        /* No end of buffer callback */
    }
}


/**
 * \brief Half transfer of the Gpdma channel: the half of the buffer is reported.
 */
static void AdfAcq_Dma_Half( void )
{
    const adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ADF_NULL_PTR != data->Config.StreamHalfCallback )
    {
        data->Config.StreamHalfCallback();
    }
    else
    {
        /* No half buffer callback */
    }
}


/**
 * \brief Error of the Gpdma channel: reported as the DMA error of the filter.
 *
 * \param errorMask [in] : Gpdma error bit mask (not interpreted).
 */
static void AdfAcq_Dma_Error( gpdma_ErrorMaskId_t errorMask )
{
    (void)errorMask;

    AdfAcq_Report_Error( ADF_ERROR_DMA );
}


/**
 * \brief Interrupt of the filter: serves the events of the filter.
 */
static void AdfAcq_Isr( void )
{
    AdfAcq_Service();

    __DSB();
}


/**
 * \brief Gets the value of the ACQMOD field for a configuration.
 *
 * \param config [in] : Configuration of the filter.
 *
 * \return Value of the ACQMOD field (a trigger makes the acquisition synchronous).
 */
static uint32_t AdfAcq_Get_AcqModeCode( const adf_FilterConfig_t * const config )
{
    uint32_t acqCode = ADF_ACQMOD_ASYNC_CONTINUOUS;

    if( ADF_ACQ_SINGLE == config->AcqMode )
    {
        if( ADF_TRIGGER_NONE != config->TriggerSrc )
        {
            acqCode = ADF_ACQMOD_SYNC_SINGLE;
        }
        else
        {
            acqCode = ADF_ACQMOD_ASYNC_SINGLE;
        }
    }
    else
    {
        if( ADF_TRIGGER_NONE != config->TriggerSrc )
        {
            acqCode = ADF_ACQMOD_SYNC_CONTINUOUS;
        }
        else
        {
            acqCode = ADF_ACQMOD_ASYNC_CONTINUOUS;
        }
    }

    return ( acqCode );
}


/**
 * \brief Checks that the filter can be started: the module is initialized, the filter is configured and stopped.
 *
 * \param data [in] : State of the module.
 *
 * \return ADF_REQUEST_OK when the filter can be started, ADF_REQUEST_ERROR otherwise.
 */
static adf_RequestState_t AdfAcq_Check_Startable( const adf_ModuleData_t * const data )
{
    adf_RequestState_t retState     = ADF_REQUEST_ERROR;
    adf_FlagState_t    filterActive = ADF_FLAG_ACTIVE;
    adf_RequestState_t activeState  = AdfPriv_Get_FilterActive( &filterActive );

    if( ( ADF_FUNCTION_ACTIVE == data->Initialized ) &&
        ( ADF_FUNCTION_ACTIVE == data->Configured  ) &&
        ( ADF_REQUEST_OK      == activeState       ) &&
        ( ADF_FLAG_INACTIVE   == filterActive      )    )
    {
        retState = ADF_REQUEST_OK;
    }
    else
    {
        /* The module is not initialized, the filter is not configured or it is running */
        retState = ADF_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Programs the control register of the filter (not the enable bit) and enables the filter, the flags are
 *        cleared and the interrupts enabled first.
 *
 * \param data [in] : State of the module (the filter is startable, see AdfAcq_Check_Startable).
 *
 * \return ADF_REQUEST_OK when the filter is active, ADF_REQUEST_ERROR otherwise.
 */
static adf_RequestState_t AdfAcq_Start_Filter( adf_ModuleData_t * const data )
{
    const adf_FilterConfig_t * const config   = &data->Filter;
    const adf_RegMask_t              mask     = ( MDF_DFLTCR_NBDIS_Msk  | MDF_DFLTCR_TRGSRC_Msk |
                                                  MDF_DFLTCR_TRGSENS_Msk | MDF_DFLTCR_ACQMOD_Msk |
                                                  MDF_DFLTCR_FTH_Msk     | MDF_DFLTCR_DMAEN_Msk    );
    uint32_t                         trgSrc   = ADF_TRGSRC_NONE;
    uint32_t                         trgSens  = ADF_TRGSENS_RISING;
    adf_RegValue_t                   value    = ADF_REG_BITS_CLEAR;
    adf_RequestState_t               retState = ADF_REQUEST_ERROR;

    if( ADF_TRIGGER_EXTI15 == config->TriggerSrc )
    {
        trgSrc = ADF_TRGSRC_EXTI15;
    }
    else
    {
        /* No trigger signal is selected */
    }

    if( ADF_TRIGGER_EDGE_FALLING == config->TriggerEdge )
    {
        trgSens = ADF_TRGSENS_FALLING;
    }
    else
    {
        /* The rising edge is the active one */
    }

    value = ( ( (adf_RegValue_t)config->DiscardCnt << MDF_DFLTCR_NBDIS_Pos   ) |
              ( trgSrc                             << MDF_DFLTCR_TRGSRC_Pos  ) |
              ( trgSens                            << MDF_DFLTCR_TRGSENS_Pos ) |
              ( AdfAcq_Get_AcqModeCode( config )   << MDF_DFLTCR_ACQMOD_Pos  )   );

    if( ADF_XFER_MODE_DMA == data->Config.XferMode )
    {
        value |= MDF_DFLTCR_DMAEN;
    }
    else
    {
        /* The samples are not moved by the DMA */
    }

    Adf_Set_RegVal( ADF_REG_DFLTCR, mask, value );
    retState = Adf_Reg_Wait_RegVal( ADF_REG_DFLTCR, mask, value );

    if( ADF_REQUEST_OK == retState )
    {
        Adf_Write_Reg( ADF_REG_DFLTISR, ADF_ISR_CLEAR_ALL );
        data->Acquiring = ADF_FUNCTION_ACTIVE;
        AdfAcq_Update_Ier();

        Adf_Set_RegBit( ADF_REG_DFLTCR, MDF_DFLTCR_DFLTEN );
        retState = Adf_Reg_Wait_RegBitSet( ADF_REG_DFLTCR, MDF_DFLTCR_DFLTACTIVE );
    }
    else
    {
        /* The control register was not accepted */
    }

    if( ADF_REQUEST_ERROR == retState )
    {
        data->Acquiring = ADF_FUNCTION_INACTIVE;
        AdfAcq_Update_Ier();
    }
    else
    {
        /* The filter is active */
    }

    return ( retState );
}

/* ========================= EXPORTED FUNCTIONS =============================== */

/**
 * \brief Registers the interrupt handler of the filter, sets its priority and enables it.
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR when the Nvic module rejects a step.
 */
adf_RequestState_t AdfAcq_Init( void )
{
    const adf_ModuleData_t * const data         = AdfPriv_Get_Data();
    adf_RequestState_t             retState     = ADF_REQUEST_OK;
    const nvic_RequestState_t      handlerState = Nvic_Set_PeriphIrq_Handler( NVIC_PERIPH_IRQ_ADF1_FLT0, AdfAcq_Isr );
    const nvic_RequestState_t      prioState    = Nvic_Set_PeriphIrq_Prio( NVIC_PERIPH_IRQ_ADF1_FLT0,
                                                                           data->Config.IrqPriority );
    const nvic_RequestState_t      activeState  = Nvic_Set_PeriphIrq_Active( NVIC_PERIPH_IRQ_ADF1_FLT0 );

    if( ( NVIC_REQUEST_OK != handlerState ) ||
        ( NVIC_REQUEST_OK != prioState    ) ||
        ( NVIC_REQUEST_OK != activeState  )    )
    {
        retState = ADF_REQUEST_ERROR;
    }
    else
    {
        /* The interrupt of the filter is enabled */
    }

    return ( retState );
}


/**
 * \brief Disables the interrupt of the filter and releases its Gpdma channel.
 */
void AdfAcq_Deinit( void )
{
    (void)Nvic_Set_PeriphIrq_Inactive( NVIC_PERIPH_IRQ_ADF1_FLT0 );
    (void)AdfAcq_Dma_Release();
}


/**
 * \brief Writes the interrupt enable register of the filter from the state of its functions: the FIFO overrun
 *        while a stream is armed, the FIFO threshold interrupt for a stream of the ISR mode, the reshape overrun,
 *        the saturation and (not for the PDM interface) the clock absence while the acquisition runs, and the sound
 *        detection while the sound activity detector is enabled.
 */
void AdfAcq_Update_Ier( void )
{
    const adf_ModuleData_t * const data = AdfPriv_Get_Data();
    adf_RegValue_t                 ier  = ADF_REG_BITS_CLEAR;

    if( ADF_FUNCTION_ACTIVE == data->StreamActive )
    {
        ier |= MDF_DFLTIER_DOVRIE;

        if( ADF_XFER_MODE_ISR == data->Config.XferMode )
        {
            ier |= MDF_DFLTIER_FTHIE;
        }
        else
        {
            /* The samples are read by Adf_Task or moved by the DMA */
        }
    }
    else
    {
        /* No stream, the FIFO overrun is not reported */
    }

    if( ADF_FUNCTION_ACTIVE == data->Acquiring )
    {
        ier |= ( MDF_DFLTIER_RFOVRIE | MDF_DFLTIER_SATIE );

        if( ADF_SITF_PDM != data->Config.Sitf.Mode )
        {
            ier |= MDF_DFLTIER_CKABIE;
        }
        else
        {
            /* The PDM interface has no clock absence detector */
        }
    }
    else
    {
        /* The acquisition is stopped */
    }

    if( ADF_FUNCTION_ACTIVE == data->SadActive )
    {
        ier |= MDF_DFLTIER_SDDETIE;
    }
    else
    {
        /* The sound activity detector is disabled */
    }

    Adf_Write_Reg( ADF_REG_DFLTIER, ier );
}


/**
 * \brief Reads the samples that are in the receive FIFO of the filter into its stream buffer (POLL and ISR mode); the
 *        half and the end of the buffer are reported. At most ADF_FIFO_DRAIN_MAX samples are read per call.
 */
void AdfAcq_Drain( void )
{
    const adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ADF_FUNCTION_ACTIVE == data->Initialized )
    {
        const adf_RegMask_t sampleMask = AdfAcq_Get_SampleMask( data->Filter.Resolution );
        adf_FlagState_t     more       = ADF_FLAG_ACTIVE;

        for( uint32_t idx = 0u;
             ( ADF_FIFO_DRAIN_MAX >  idx  ) &&
             ( ADF_FLAG_ACTIVE    == more ) ;
             idx++ )
        {
            const adf_RegValue_t notEmpty = Adf_Get_RegBit( ADF_REG_DFLTISR, MDF_DFLTISR_RXNEF );

            if( ( ADF_REG_BITS_CLEAR  != notEmpty           ) &&
                ( ADF_FUNCTION_ACTIVE == data->StreamActive )    )
            {
                const adf_RegValue_t word = Adf_Get_RegVal( ADF_REG_DFLTDR, MDF_DFLTDR_DR_Msk );

                AdfAcq_Store_Sample( (adf_Sample_t)( word & sampleMask ) );
            }
            else
            {
                /* The FIFO is empty or no stream wants the samples */
                more = ADF_FLAG_INACTIVE;
            }
        }
    }
    else
    {
        /* The module is not initialized */
    }
}


/**
 * \brief Serves the events of the filter (the interrupt of the filter): the samples of an ISR stream, the errors,
 *        the clock absence and the sound detection. The flags are cleared and the callbacks are called.
 */
void AdfAcq_Service( void )
{
    const adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ADF_FUNCTION_ACTIVE == data->Initialized )
    {
        const adf_RegMask_t  allFlags  = ( ADF_ISR_CLEAR_ALL | MDF_DFLTISR_FTHF | MDF_DFLTISR_RXNEF );
        const adf_RegValue_t flags     = Adf_Get_RegVal( ADF_REG_DFLTISR, allFlags );
        adf_ErrorMask_t      errors    = ADF_ERROR_NONE;
        adf_RegMask_t        clearMask = ADF_REG_BITS_CLEAR;

        if( ( ADF_XFER_MODE_ISR  == data->Config.XferMode                                ) &&
            ( ADF_REG_BITS_CLEAR != ( flags & ( MDF_DFLTISR_FTHF | MDF_DFLTISR_RXNEF ) ) )    )
        {
            AdfAcq_Drain();
        }
        else
        {
            /* No samples to read by the interrupt */
        }

        if( ADF_REG_BITS_CLEAR != ( flags & MDF_DFLTISR_DOVRF ) )
        {
            errors    |= ADF_ERROR_FIFO_OVERRUN;
            clearMask |= MDF_DFLTISR_DOVRF;
        }
        else
        {
            /* No FIFO overrun */
        }

        if( ADF_REG_BITS_CLEAR != ( flags & MDF_DFLTISR_RFOVRF ) )
        {
            errors    |= ADF_ERROR_RESHAPE_OVERRUN;
            clearMask |= MDF_DFLTISR_RFOVRF;
        }
        else
        {
            /* No reshape filter overrun */
        }

        if( ADF_REG_BITS_CLEAR != ( flags & MDF_DFLTISR_SATF ) )
        {
            errors    |= ADF_ERROR_SATURATION;
            clearMask |= MDF_DFLTISR_SATF;
        }
        else
        {
            /* No saturation */
        }

        if( ADF_REG_BITS_CLEAR != ( flags & MDF_DFLTISR_CKABF ) )
        {
            errors    |= ADF_ERROR_CLOCK_ABSENCE;
            clearMask |= MDF_DFLTISR_CKABF;
        }
        else
        {
            /* No clock absence */
        }

        if( ADF_REG_BITS_CLEAR != ( flags & MDF_DFLTISR_SDDETF ) )
        {
            clearMask |= MDF_DFLTISR_SDDETF;
        }
        else
        {
            /* No sound detection event */
        }

        if( ADF_REG_BITS_CLEAR != clearMask )
        {
            Adf_Write_Reg( ADF_REG_DFLTISR, clearMask );
        }
        else
        {
            /* Nothing to clear */
        }

        if( ADF_ERROR_NONE != errors )
        {
            AdfAcq_Report_Error( errors );
        }
        else
        {
            /* No error */
        }

        if( ADF_REG_BITS_CLEAR != ( flags & MDF_DFLTISR_SDDETF ) )
        {
            AdfSad_Service();
        }
        else
        {
            /* No sound detection event */
        }
    }
    else
    {
        /* The module is not initialized */
    }
}

#endif /* ADF1 */

/**
 * \brief Serves the stream of the POLL transfer mode: the samples of the receive FIFO are read into the stream
 *        buffer. Call it often enough that the FIFO is not full (a lost sample is reported as an error).
 */
void Adf_Task( void )
{
#if defined(ADF1)
    const adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ( ADF_FUNCTION_ACTIVE == data->Initialized     ) &&
        ( ADF_XFER_MODE_POLL  == data->Config.XferMode ) &&
        ( ADF_FUNCTION_ACTIVE == data->StreamActive    )    )
    {
        AdfAcq_Drain();
    }
    else
    {
        /* The module is not initialized, no stream is armed, or the samples are read by the interrupt or the DMA */
    }
#endif /* ADF1 */

    return;
}


/**
 * \brief Starts the acquisition: the control register is programmed from the configuration of the filter
 *        (acquisition mode, trigger, discarded samples, DMA request in the DMA mode) and the filter is enabled.
 *        The filter has to be configured and stopped. With a trigger the acquisition starts when the trigger
 *        comes (the filter waits for it).
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR otherwise.
 */
adf_RequestState_t Adf_Set_AcquisitionStart( void )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

#if defined(ADF1)
    adf_ModuleData_t * const data = AdfPriv_Get_Data();

    retState = AdfAcq_Check_Startable( data );

    if( ADF_REQUEST_OK == retState )
    {
        retState = AdfAcq_Start_Filter( data );
    }
    else
    {
        /* The filter cannot be started */
    }
#endif /* ADF1 */

    return ( retState );
}


/**
 * \brief Stops the acquisition (the filter is reset, the samples in its FIFO are lost). An armed stream stays armed
 *        and continues when the acquisition is started again. The sound activity detector, when it is enabled, is
 *        disabled by Adf_Set_SadInactive and not by this function.
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR when the module is not initialized or the filter did not stop
 *         in time.
 */
adf_RequestState_t Adf_Set_AcquisitionStop( void )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

#if defined(ADF1)
    adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ADF_FUNCTION_ACTIVE == data->Initialized )
    {
        Adf_Reset_RegBit( ADF_REG_DFLTCR, MDF_DFLTCR_DFLTEN );
        retState = Adf_Reg_Wait_RegBitClr( ADF_REG_DFLTCR, MDF_DFLTCR_DFLTACTIVE );
        data->Acquiring = ADF_FUNCTION_INACTIVE;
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
 * \brief Gets a sample without waiting: the oldest sample of the receive FIFO (the sample word, the significant
 *        bits follow the resolution of the filter). A filter whose stream is armed cannot be read this way.
 *
 * \param sample [out] : Pointer that receives the sample.
 *
 * \return ADF_REQUEST_OK when a sample was read, ADF_REQUEST_ERROR when there is no sample, a stream is armed, the
 *         filter was not configured, or for a null pointer.
 */
adf_RequestState_t Adf_Get_Sample( adf_Sample_t * const sample )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

#if defined(ADF1)
    const adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ( ADF_NULL_PTR          != sample             ) &&
        ( ADF_FUNCTION_ACTIVE   == data->Initialized  ) &&
        ( ADF_FUNCTION_ACTIVE   == data->Configured   ) &&
        ( ADF_FUNCTION_INACTIVE == data->StreamActive )    )
    {
        const adf_RegValue_t notEmpty = Adf_Get_RegBit( ADF_REG_DFLTISR, MDF_DFLTISR_RXNEF );

        if( ADF_REG_BITS_CLEAR != notEmpty )
        {
            const adf_RegMask_t  sampleMask = AdfAcq_Get_SampleMask( data->Filter.Resolution );
            const adf_RegValue_t word       = Adf_Get_RegVal( ADF_REG_DFLTDR, MDF_DFLTDR_DR_Msk );

            *sample  = (adf_Sample_t)( word & sampleMask );
            retState = ADF_REQUEST_OK;
        }
        else
        {
            /* The FIFO is empty */
            retState = ADF_REQUEST_ERROR;
        }
    }
    else
    {
        /* Null pointer, the filter was not configured or a stream owns the samples */
        retState = ADF_REQUEST_ERROR;
    }
#else
    (void)sample;
#endif /* ADF1 */

    return ( retState );
}


/**
 * \brief Gets the state of the filter: stopped, waiting for its trigger, or acquiring.
 *
 * \param filterState [out] : Pointer that receives the state.
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR for a null pointer or when the module is not initialized.
 */
adf_RequestState_t Adf_Get_FilterState( adf_FilterState_t * const filterState )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

#if defined(ADF1)
    const adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ( ADF_NULL_PTR        != filterState       ) &&
        ( ADF_FUNCTION_ACTIVE == data->Initialized )    )
    {
        const adf_RegValue_t activeBit = Adf_Get_RegBit( ADF_REG_DFLTCR, MDF_DFLTCR_DFLTACTIVE );
        const adf_RegValue_t runBit    = Adf_Get_RegBit( ADF_REG_DFLTCR, MDF_DFLTCR_DFLTRUN );

        if( ADF_REG_BITS_CLEAR == activeBit )
        {
            *filterState = ADF_FILTER_STATE_STOPPED;
        }
        else if( ADF_REG_BITS_CLEAR == runBit )
        {
            *filterState = ADF_FILTER_STATE_WAITING;
        }
        else
        {
            *filterState = ADF_FILTER_STATE_RUNNING;
        }

        retState = ADF_REQUEST_OK;
    }
    else
    {
        /* Null pointer or the module is not initialized */
        retState = ADF_REQUEST_ERROR;
    }
#else
    (void)filterState;
#endif /* ADF1 */

    return ( retState );
}


/**
 * \brief Arms a stream of the samples: the buffer is filled by Adf_Task (POLL), the filter interrupt (ISR) or a
 *        Gpdma channel (DMA, the channel is armed here), and the half and the end of the buffer are reported by the
 *        callbacks. The filter has to be configured; the stream may be armed while the filter already runs (for
 *        example started by the sound activity detector). A one shot stream ends when the buffer is full (the
 *        acquisition goes on).
 *
 * \param streamRequest [in] : Pointer to the stream request (buffer, count of the samples, one shot or circular).
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR for an invalid request, a filter that was not configured, an
 *         armed stream, or when the DMA channel cannot be armed.
 */
adf_RequestState_t Adf_Set_StreamStart( const adf_StreamRequest_t * const streamRequest )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

#if defined(ADF1)
    adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ( ADF_NULL_PTR              != streamRequest             ) &&
        ( ADF_FUNCTION_ACTIVE       == data->Initialized         ) &&
        ( ADF_FUNCTION_ACTIVE       == data->Configured          ) &&
        ( ADF_FUNCTION_INACTIVE     == data->StreamActive        ) &&
        ( ADF_NULL_PTR              != streamRequest->Buffer     ) &&
        ( ADF_HALF_DIVISOR          <= streamRequest->SampleCnt  ) &&
        ( ADF_STREAM_SAMPLE_CNT_MAX >= streamRequest->SampleCnt  ) &&
        ( ADF_BUFFER_MODE_CNT       >  streamRequest->BufferMode )    )
    {
        data->StreamBuffer = streamRequest->Buffer;
        data->StreamCnt    = streamRequest->SampleCnt;
        data->StreamMode   = streamRequest->BufferMode;
        data->StreamPos    = 0u;
        data->ErrorMask    = ADF_ERROR_NONE;
        data->StreamActive = ADF_FUNCTION_ACTIVE;
        retState           = ADF_REQUEST_OK;

        if( ADF_XFER_MODE_DMA == data->Config.XferMode )
        {
            retState = AdfAcq_Dma_Init();
        }
        else
        {
            /* The samples are read from the FIFO */
        }

        if( ADF_REQUEST_ERROR == retState )
        {
            /* The stream could not be armed */
            (void)AdfAcq_Dma_Release();
            data->StreamActive = ADF_FUNCTION_INACTIVE;
        }
        else
        {
            AdfAcq_Update_Ier();
        }
    }
    else
    {
        /* The request is rejected, nothing was changed */
        retState = ADF_REQUEST_ERROR;
    }
#else
    (void)streamRequest;
#endif /* ADF1 */

    return ( retState );
}


/**
 * \brief Stops the stream: the samples are not stored any more (the Gpdma channel of a DMA stream is stopped).
 *        The acquisition is not stopped.
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR when no stream is armed, the module is not initialized, or
 *         the Gpdma channel did not stop.
 */
adf_RequestState_t Adf_Set_StreamStop( void )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

#if defined(ADF1)
    adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ( ADF_FUNCTION_ACTIVE == data->Initialized  ) &&
        ( ADF_FUNCTION_ACTIVE == data->StreamActive )    )
    {
        retState           = AdfAcq_Dma_Release();
        data->StreamActive = ADF_FUNCTION_INACTIVE;
        AdfAcq_Update_Ier();
    }
    else
    {
        /* No stream is armed or the module is not initialized */
        retState = ADF_REQUEST_ERROR;
    }
#endif /* ADF1 */

    return ( retState );
}


/**
 * \brief Gets the errors that were reported since the last start of a stream (ADF_ERROR_* bit mask).
 *
 * \param errorMask [out] : Pointer that receives the error mask.
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR for a null pointer or when the module is not initialized.
 */
adf_RequestState_t Adf_Get_XferError( adf_ErrorMask_t * const errorMask )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

#if defined(ADF1)
    const adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ( ADF_NULL_PTR        != errorMask         ) &&
        ( ADF_FUNCTION_ACTIVE == data->Initialized )    )
    {
        *errorMask = data->ErrorMask;
        retState   = ADF_REQUEST_OK;
    }
    else
    {
        /* Null pointer or the module is not initialized */
        retState = ADF_REQUEST_ERROR;
    }
#else
    (void)errorMask;
#endif /* ADF1 */

    return ( retState );
}


/**
 * \brief Sets the priority of the filter interrupt.
 *
 * \param irqPriority [in] : Priority (forwarded to the Nvic module).
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR when the module is not initialized or the Nvic module rejects
 *         the priority.
 */
adf_RequestState_t Adf_Set_IrqPriority( adf_IrqPrio_t irqPriority )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

#if defined(ADF1)
    adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ADF_FUNCTION_ACTIVE == data->Initialized )
    {
        const nvic_RequestState_t nvicState = Nvic_Set_PeriphIrq_Prio( NVIC_PERIPH_IRQ_ADF1_FLT0, irqPriority );

        if( NVIC_REQUEST_OK == nvicState )
        {
            data->Config.IrqPriority = irqPriority;
            retState                 = ADF_REQUEST_OK;
        }
        else
        {
            /* The Nvic module rejected the priority */
            retState = ADF_REQUEST_ERROR;
        }
    }
    else
    {
        /* The module is not initialized */
        retState = ADF_REQUEST_ERROR;
    }
#else
    (void)irqPriority;
#endif /* ADF1 */

    return ( retState );
}


/**
 * \brief Gets the priority of the filter interrupt.
 *
 * \param irqPriority [out] : Pointer that receives the priority.
 *
 * \return ADF_REQUEST_OK on success, ADF_REQUEST_ERROR for a null pointer or when the module is not initialized.
 */
adf_RequestState_t Adf_Get_IrqPriority( adf_IrqPrio_t * const irqPriority )
{
    adf_RequestState_t retState = ADF_REQUEST_ERROR;

#if defined(ADF1)
    const adf_ModuleData_t * const data = AdfPriv_Get_Data();

    if( ( ADF_NULL_PTR        != irqPriority       ) &&
        ( ADF_FUNCTION_ACTIVE == data->Initialized )    )
    {
        *irqPriority = data->Config.IrqPriority;
        retState     = ADF_REQUEST_OK;
    }
    else
    {
        /* Null pointer or the module is not initialized */
        retState = ADF_REQUEST_ERROR;
    }
#else
    (void)irqPriority;
#endif /* ADF1 */

    return ( retState );
}
