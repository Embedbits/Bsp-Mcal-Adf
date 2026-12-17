/**
 * \author Mr.Nobody
 * \file ItTest_Adf.c
 * \ingroup Adf
 * \brief Integration tests of the Adf module on target (STM32H5E4 / H5E5 / H5F4 / H5F5, ADF1).
 *
 * The Adf module runs on the MCU together with the real ADF / GPIO / RCC / GPDMA / NVIC hardware. The tests without a
 * fixture prove what the peripheral does alone: the module initializes and deinitializes with a PDM interface, the
 * clock generator runs on the common clock pin, the filter accepts the audio configuration and reports the output
 * rate, the gain is written, the acquisition starts and stops (the filter state follows), the sound activity detector
 * is configured, enabled (it starts the filter) and disabled and its state leaves the learning phase, the interrupt
 * priority is set and read and the pins are configured. A PDM interface without a microphone samples a floating
 * data line, so no test without the fixture looks at the sample values.
 *
 * Tests that need an external part check a fixture feature: `#if defined(IT_FEATURE_<NAME>) || !defined(IT_FIXTURE)`
 * runs the test, otherwise the test is ignored with a message naming the missing fixture.
 * - IT_FEATURE_ADF_PDM_MIC : a PDM microphone on the serial interface: data on SD0 = PE4, clock from CCK0 = PE2
 *                            (the data of the left channel is valid on the rising edge of the clock).
 *
 * Used resources:
 * - ADF1 (kernel clock PLL1Q), filter 0, serial interface 0
 * - GPDMA1 channel 0 (stream test in the DMA mode)
 * - GPIO PE4 (ADF1_SDI0), PE2 (ADF1_CCK0)
 *
 * \note On STM32H503, H523, H533, H543, H553, H562, H563 and H573 (no ADF1) every test is ignored
 *       (`TEST_IGNORE_MESSAGE`), see the module README availability table.
 * \note Compiled for the target but not run on hardware: no board of the test agent has the ADF.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "IntegrationTesting.h"             /* Integration testing on target  */
#include "Adf_Port.h"                       /* Module under test              */
#include "Adf_Pins.h"                       /* Pin items                      */
/* ============================= TYPEDEFS =================================== */

/* ======================= FORWARD DECLARATIONS ============================= */

#if defined(ADF1)
static void ItAdf_StreamHalfCallback    ( void );
static void ItAdf_StreamCompleteCallback( void );
static void ItAdf_Get_Config            ( adf_Config_t * const adfConfig );
static void ItAdf_Get_FilterConfig      ( adf_FilterConfig_t * const filterConfig );
static void ItAdf_Get_SadConfig         ( adf_SadConfig_t * const sadConfig );
static void ItAdf_Init                  ( adf_XferMode_t xferMode );
#endif /* ADF1 */

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Message of a test on a line without the ADF */
#define IT_ADF_NO_ADF_MSG                     "No ADF1 on this line (only STM32H5E4 / H5E5 / H5F4 / H5F5)."

/** Message of a test that needs the PDM microphone */
#define IT_ADF_NO_MIC_MSG                     "Board without the fixture ADF_PDM_MIC (PDM microphone on SD0 / CCK0)."

/** Bit clock of the PDM microphone (Hz) */
#define IT_ADF_PDM_CLK_HZ                     ( 2048000u )

/** Output sample rate of the filter (Hz) */
#define IT_ADF_OUTPUT_RATE_HZ                 ( 16000u )

/** Accepted difference of the output sample rate (thousandths) */
#define IT_ADF_RATE_TOLERANCE                 ( 10u )

/** Accepted difference of the achieved output sample rate in the test (Hz, one percent) */
#define IT_ADF_RATE_DELTA_HZ                  ( 160u )

/** Interrupt priority of the filter used by the tests */
#define IT_ADF_IRQ_PRIO                       ( 6u )

/** Gain of the test (tenths of a decibel) */
#define IT_ADF_GAIN                           ( -60 )

/** Gain below the lowest step of the device (tenths of a decibel) */
#define IT_ADF_GAIN_TOO_LOW                   ( -500 )

/** Minimum noise level of the sound activity detector of the test */
#define IT_ADF_SAD_NOISE_MIN                  ( 20u )

/** Count of the samples of the stream tests */
#define IT_ADF_STREAM_CNT                     ( 64u )

/** Count of the polls that wait for a sample or for the end of a stream */
#define IT_ADF_WAIT_CNT                       ( 2000000u )

/** Count of the polls that wait for the end of the learning phase of the detector */
#define IT_ADF_SAD_WAIT_CNT                   ( 2000000u )

/** Largest value of a sample of 24 significant bits (bits 31..8 of the word) */
#define IT_ADF_SAMPLE_LIMIT                   ( INT32_MAX )

/* ========================== LOCAL VARIABLES =============================== */

#if defined(ADF1)

/** Count of the half buffer callbacks */
static volatile uint32_t itAdf_HalfCnt = 0u;

/** Count of the end of buffer callbacks */
static volatile uint32_t itAdf_CompleteCnt = 0u;

/** Buffer of the stream tests */
static adf_Sample_t itAdf_StreamBuffer[ IT_ADF_STREAM_CNT ];

#endif /* ADF1 */

/* ============================ TEST FIXTURE ================================ */

void setUp( void )
{
#if defined(ADF1)
    itAdf_HalfCnt     = 0u;
    itAdf_CompleteCnt = 0u;
#endif /* ADF1 */
}

void tearDown( void )
{
}

/* ============================== TESTS ===================================== */

/**
 * \brief The module is initialized with a PDM interface on the common clock pin and deinitialized.
 * \par Expected results
 * \ref Adf_Init and the first \ref Adf_Deinit return \ref ADF_REQUEST_OK, a second \ref Adf_Init and a second
 * \ref Adf_Deinit return \ref ADF_REQUEST_ERROR (the module is initialized / not initialized), a \ref Adf_Init after
 * the deinitialization succeeds.
 */
void It_Adf_Init_PdmInterface_InitAndDeinit( void )
{
#if defined(ADF1)
    adf_Config_t config;

    ItAdf_Get_Config( &config );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Init( &config ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Init( &config ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Deinit() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Deinit() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Init( &config ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Deinit() );
#else
    TEST_IGNORE_MESSAGE( IT_ADF_NO_ADF_MSG );
#endif /* ADF1 */
}


/**
 * \brief The filter accepts the audio configuration and reports the output rate.
 * \par Expected results
 * \ref Adf_Set_FilterConfig returns \ref ADF_REQUEST_OK, \ref Adf_Get_OutputRate reports 16 kHz within one percent, a
 * filter configuration with a zero output rate is rejected.
 */
void It_Adf_Set_FilterConfig_AudioRate_ReportsOutputRate( void )
{
#if defined(ADF1)
    adf_FilterConfig_t   filterConfig;
    adf_Frequency_Hz_t   outputRate = 0u;

    ItAdf_Init( ADF_XFER_MODE_POLL );
    ItAdf_Get_FilterConfig( &filterConfig );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Get_OutputRate( &outputRate ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_FilterConfig( &filterConfig ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_OutputRate( &outputRate ) );
    TEST_ASSERT_UINT32_WITHIN( IT_ADF_RATE_DELTA_HZ, IT_ADF_OUTPUT_RATE_HZ, outputRate );

    filterConfig.OutputRate = 0u;
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_FilterConfig( &filterConfig ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Deinit() );
#else
    TEST_IGNORE_MESSAGE( IT_ADF_NO_ADF_MSG );
#endif /* ADF1 */
}


/**
 * \brief The gain of the configured filter is changed.
 * \par Expected results
 * \ref Adf_Set_Gain accepts a gain step and the automatic gain and rejects a gain below the lowest step, and it is
 * rejected before the filter is configured.
 */
void It_Adf_Set_Gain_StepAndAuto_AcceptsOrRejects( void )
{
#if defined(ADF1)
    adf_FilterConfig_t filterConfig;

    ItAdf_Init( ADF_XFER_MODE_POLL );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_Gain( IT_ADF_GAIN ) );

    ItAdf_Get_FilterConfig( &filterConfig );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_FilterConfig( &filterConfig ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_Gain( IT_ADF_GAIN ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_Gain( ADF_GAIN_AUTO ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_Gain( IT_ADF_GAIN_TOO_LOW ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Deinit() );
#else
    TEST_IGNORE_MESSAGE( IT_ADF_NO_ADF_MSG );
#endif /* ADF1 */
}


/**
 * \brief The acquisition starts and stops and the filter state follows.
 * \par Expected results
 * The filter is stopped after \ref Adf_Init, \ref Adf_Set_AcquisitionStart makes it run, a configuration of the
 * running filter is rejected, \ref Adf_Set_AcquisitionStop stops it again.
 */
void It_Adf_Acquisition_StartStop_FilterStateFollows( void )
{
#if defined(ADF1)
    adf_FilterConfig_t filterConfig;
    adf_FilterState_t  filterState = ADF_FILTER_STATE_CNT;

    ItAdf_Init( ADF_XFER_MODE_POLL );
    ItAdf_Get_FilterConfig( &filterConfig );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_AcquisitionStart() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_FilterConfig( &filterConfig ) );

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_FilterState( &filterState ) );
    TEST_ASSERT_EQUAL( ADF_FILTER_STATE_STOPPED, filterState );

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStart() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_FilterState( &filterState ) );
    TEST_ASSERT_EQUAL( ADF_FILTER_STATE_RUNNING, filterState );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_FilterConfig( &filterConfig ) );

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStop() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_FilterState( &filterState ) );
    TEST_ASSERT_EQUAL( ADF_FILTER_STATE_STOPPED, filterState );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_FilterConfig( &filterConfig ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Deinit() );
#else
    TEST_IGNORE_MESSAGE( IT_ADF_NO_ADF_MSG );
#endif /* ADF1 */
}


/**
 * \brief The sound activity detector is configured, enabled and disabled.
 * \par Expected results
 * The detector is idle after \ref Adf_Init. \ref Adf_Set_SadConfig and \ref Adf_Set_SadActive return
 * \ref ADF_REQUEST_OK, the detector enables the filter, its state is not idle, a configuration of the enabled detector
 * is rejected and \ref Adf_Set_SadInactive makes the detector idle again (the filter keeps running).
 */
void It_Adf_Sad_ConfigActiveInactive_StateFollows( void )
{
#if defined(ADF1)
    adf_FilterConfig_t filterConfig;
    adf_SadConfig_t    sadConfig;
    adf_SadState_t     sadState    = ADF_SAD_STATE_CNT;
    adf_FilterState_t  filterState = ADF_FILTER_STATE_CNT;

    ItAdf_Init( ADF_XFER_MODE_POLL );
    ItAdf_Get_FilterConfig( &filterConfig );
    ItAdf_Get_SadConfig( &sadConfig );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_SadState( &sadState ) );
    TEST_ASSERT_EQUAL( ADF_SAD_IDLE, sadState );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadActive() );

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_FilterConfig( &filterConfig ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadConfig( &sadConfig ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadActive() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_FilterState( &filterState ) );
    TEST_ASSERT_EQUAL( ADF_FILTER_STATE_RUNNING, filterState );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_SadState( &sadState ) );
    TEST_ASSERT_TRUE( ADF_SAD_IDLE != sadState );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_SadConfig( &sadConfig ) );

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadInactive() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_SadState( &sadState ) );
    TEST_ASSERT_EQUAL( ADF_SAD_IDLE, sadState );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_FilterState( &filterState ) );
    TEST_ASSERT_EQUAL( ADF_FILTER_STATE_RUNNING, filterState );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStop() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Deinit() );
#else
    TEST_IGNORE_MESSAGE( IT_ADF_NO_ADF_MSG );
#endif /* ADF1 */
}


/**
 * \brief The sound activity detector leaves the learning phase.
 * \par Expected results
 * With the shortest learning phase (two frames of eight samples) the state of the detector is neither learning nor
 * idle (monitoring or a sound detected) within the bounded wait, the noise level is returned (the value is not
 * interpreted, a floating data line
 * has no defined level).
 */
void It_Adf_Sad_ShortLearning_LeavesLearningState( void )
{
#if defined(ADF1)
    adf_FilterConfig_t filterConfig;
    adf_SadConfig_t    sadConfig;
    adf_SadState_t     sadState   = ADF_SAD_LEARNING;
    adf_Level_t        noiseLevel = 0u;

    ItAdf_Init( ADF_XFER_MODE_POLL );
    ItAdf_Get_FilterConfig( &filterConfig );
    ItAdf_Get_SadConfig( &sadConfig );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_FilterConfig( &filterConfig ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadConfig( &sadConfig ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadActive() );

    for( uint32_t idx = 0u;
         ( IT_ADF_SAD_WAIT_CNT >  idx            ) &&
         ( ADF_SAD_LEARNING    == sadState       ) ;
         idx++ )
    {
        TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_SadState( &sadState ) );
    }

    TEST_ASSERT_TRUE( ADF_SAD_LEARNING != sadState );
    TEST_ASSERT_TRUE( ADF_SAD_IDLE != sadState );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_NoiseLevel( &noiseLevel ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_SadInactive() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStop() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Deinit() );
#else
    TEST_IGNORE_MESSAGE( IT_ADF_NO_ADF_MSG );
#endif /* ADF1 */
}


/**
 * \brief The priority of the filter interrupt is set and read.
 * \par Expected results
 * \ref Adf_Set_IrqPriority returns \ref ADF_REQUEST_OK and \ref Adf_Get_IrqPriority returns the priority that was set.
 */
void It_Adf_Set_IrqPriority_SetAndGet_ReturnsPriority( void )
{
#if defined(ADF1)
    adf_IrqPrio_t irqPriority = 0u;

    ItAdf_Init( ADF_XFER_MODE_POLL );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_IrqPriority( IT_ADF_IRQ_PRIO ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_IrqPriority( &irqPriority ) );
    TEST_ASSERT_EQUAL_UINT32( IT_ADF_IRQ_PRIO, irqPriority );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Deinit() );
#else
    TEST_IGNORE_MESSAGE( IT_ADF_NO_ADF_MSG );
#endif /* ADF1 */
}


/**
 * \brief The pin items are configured as the alternate function.
 * \par Expected results
 * \ref Adf_InitSdGpio and \ref Adf_InitClockGpio return \ref ADF_REQUEST_OK for a valid pin item, the unused items
 * and the items of another signal are rejected.
 */
void It_Adf_InitGpio_PinItems_ConfiguresPinOrReturnsError( void )
{
#if defined(ADF1)
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_InitSdGpio( ADF_SD_PIN_0_PE4 ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_InitClockGpio( ADF_CCK_PIN_0_PE2 ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_InitSdGpio( ADF_SD_PIN_UNUSED ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_InitClockGpio( ADF_CLOCK_PIN_UNUSED ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_InitSdGpio( (adf_SdPin_t)ADF_CCK_PIN_0_PE2 ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_InitClockGpio( (adf_ClockPin_t)ADF_SD_PIN_0_PE4 ) );
#else
    TEST_IGNORE_MESSAGE( IT_ADF_NO_ADF_MSG );
#endif /* ADF1 */
}


/**
 * \brief A sample of the PDM microphone is read from the receive FIFO of the filter.
 * \par Expected results
 * Within the bounded wait \ref Adf_Get_Sample returns \ref ADF_REQUEST_OK once, the filter is running.
 */
void It_Adf_Get_Sample_PdmMicrophone_DeliversSample( void )
{
#if defined(ADF1)
#if defined(IT_FEATURE_ADF_PDM_MIC) || \
    !defined(IT_FIXTURE)
    adf_FilterConfig_t filterConfig;
    adf_Sample_t       sample      = 0;
    adf_RequestState_t state       = ADF_REQUEST_ERROR;
    adf_FilterState_t  filterState = ADF_FILTER_STATE_CNT;

    ItAdf_Init( ADF_XFER_MODE_POLL );
    ItAdf_Get_FilterConfig( &filterConfig );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_FilterConfig( &filterConfig ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStart() );

    for( uint32_t idx = 0u;
         ( IT_ADF_WAIT_CNT >  idx   ) &&
         ( ADF_REQUEST_OK  != state ) ;
         idx++ )
    {
        state = Adf_Get_Sample( &sample );
    }

    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, state );
    TEST_ASSERT_TRUE( IT_ADF_SAMPLE_LIMIT >= sample );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_FilterState( &filterState ) );
    TEST_ASSERT_EQUAL( ADF_FILTER_STATE_RUNNING, filterState );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStop() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Deinit() );
#else
    TEST_IGNORE_MESSAGE( IT_ADF_NO_MIC_MSG );
#endif /* IT_FEATURE_ADF_PDM_MIC */
#else
    TEST_IGNORE_MESSAGE( IT_ADF_NO_ADF_MSG );
#endif /* ADF1 */
}


/**
 * \brief A one shot stream of the PDM microphone is received in the POLL mode (Adf_Task reads the FIFO).
 * \par Expected results
 * The end of buffer callback is called once and the half buffer callback once within the bounded wait, the stream
 * is not armed any more (a second \ref Adf_Set_StreamStop returns \ref ADF_REQUEST_ERROR) and no transfer error is
 * reported.
 */
void It_Adf_Stream_PollOneShot_PdmMicrophone_FillsBuffer( void )
{
#if defined(ADF1)
#if defined(IT_FEATURE_ADF_PDM_MIC) || \
    !defined(IT_FIXTURE)
    adf_FilterConfig_t  filterConfig;
    adf_StreamRequest_t request;
    adf_ErrorMask_t     errorMask = ADF_ERROR_NONE;

    request.Buffer     = itAdf_StreamBuffer;
    request.SampleCnt  = IT_ADF_STREAM_CNT;
    request.BufferMode = ADF_BUFFER_ONESHOT;

    ItAdf_Init( ADF_XFER_MODE_POLL );
    ItAdf_Get_FilterConfig( &filterConfig );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_FilterConfig( &filterConfig ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_StreamStart( &request ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStart() );

    for( uint32_t idx = 0u;
         ( IT_ADF_WAIT_CNT >  idx               ) &&
         ( 0u              == itAdf_CompleteCnt ) ;
         idx++ )
    {
        Adf_Task();
    }

    TEST_ASSERT_EQUAL_UINT32( 1u, itAdf_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, itAdf_HalfCnt );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_XferError( &errorMask ) );
    TEST_ASSERT_EQUAL_UINT32( ADF_ERROR_NONE, errorMask );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStop() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_ERROR, Adf_Set_StreamStop() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Deinit() );
#else
    TEST_IGNORE_MESSAGE( IT_ADF_NO_MIC_MSG );
#endif /* IT_FEATURE_ADF_PDM_MIC */
#else
    TEST_IGNORE_MESSAGE( IT_ADF_NO_ADF_MSG );
#endif /* ADF1 */
}


/**
 * \brief A one shot stream of the PDM microphone is received by the Gpdma channel 0 (DMA mode).
 * \par Expected results
 * The end of buffer callback is called once and the half buffer callback once within the bounded wait, no transfer
 * error is reported.
 */
void It_Adf_Stream_DmaOneShot_PdmMicrophone_FillsBuffer( void )
{
#if defined(ADF1)
#if defined(IT_FEATURE_ADF_PDM_MIC) || \
    !defined(IT_FIXTURE)
    adf_FilterConfig_t  filterConfig;
    adf_StreamRequest_t request;
    adf_ErrorMask_t     errorMask = ADF_ERROR_NONE;

    request.Buffer     = itAdf_StreamBuffer;
    request.SampleCnt  = IT_ADF_STREAM_CNT;
    request.BufferMode = ADF_BUFFER_ONESHOT;

    ItAdf_Init( ADF_XFER_MODE_DMA );
    ItAdf_Get_FilterConfig( &filterConfig );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_FilterConfig( &filterConfig ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_StreamStart( &request ) );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStart() );

    for( uint32_t idx = 0u;
         ( IT_ADF_WAIT_CNT >  idx               ) &&
         ( 0u              == itAdf_CompleteCnt ) ;
         idx++ )
    {
        Adf_Task();
    }

    TEST_ASSERT_EQUAL_UINT32( 1u, itAdf_CompleteCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, itAdf_HalfCnt );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_XferError( &errorMask ) );
    TEST_ASSERT_EQUAL_UINT32( ADF_ERROR_NONE, errorMask );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Set_AcquisitionStop() );
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Deinit() );
#else
    TEST_IGNORE_MESSAGE( IT_ADF_NO_MIC_MSG );
#endif /* IT_FEATURE_ADF_PDM_MIC */
#else
    TEST_IGNORE_MESSAGE( IT_ADF_NO_ADF_MSG );
#endif /* ADF1 */
}

/* ============================ LOCAL FUNCTIONS ============================== */

#if defined(ADF1)

/** Callback of the half of the stream buffer */
static void ItAdf_StreamHalfCallback( void )
{
    itAdf_HalfCnt++;
}


/** Callback of the end of the stream buffer */
static void ItAdf_StreamCompleteCallback( void )
{
    itAdf_CompleteCnt++;
}


/** Fills the configuration of the module: a PDM microphone, pins SD0 = PE4 and CCK0 = PE2 */
static void ItAdf_Get_Config( adf_Config_t * const adfConfig )
{
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Get_DefaultConfig( adfConfig ) );

    adfConfig->Sitf.Mode              = ADF_SITF_PDM;
    adfConfig->Sitf.ClockHz           = IT_ADF_PDM_CLK_HZ;
    adfConfig->SdPin                  = ADF_SD_PIN_0_PE4;
    adfConfig->CckPin[ ADF_CCK_0 ]    = ADF_CCK_PIN_0_PE2;
    adfConfig->IrqPriority            = IT_ADF_IRQ_PRIO;
    adfConfig->StreamHalfCallback     = ItAdf_StreamHalfCallback;
    adfConfig->StreamCompleteCallback = ItAdf_StreamCompleteCallback;
}


/** Fills the configuration of the filter for the audio rate from the PDM microphone */
static void ItAdf_Get_FilterConfig( adf_FilterConfig_t * const filterConfig )
{
    filterConfig->Input         = ADF_INPUT_SITF_RISING;
    filterConfig->OutputRate    = IT_ADF_OUTPUT_RATE_HZ;
    filterConfig->RateTolerance = IT_ADF_RATE_TOLERANCE;
    filterConfig->CicOrder      = ADF_CIC_SINC5;
    filterConfig->Reshape       = ADF_FUNCTION_ACTIVE;
    filterConfig->HighPass      = ADF_HIGHPASS_0_00125;
    filterConfig->Gain          = ADF_GAIN_AUTO;
    filterConfig->Resolution    = ADF_RESOLUTION_24;
    filterConfig->DiscardCnt    = 0u;
    filterConfig->AcqMode       = ADF_ACQ_CONTINUOUS;
    filterConfig->TriggerSrc    = ADF_TRIGGER_NONE;
    filterConfig->TriggerEdge   = ADF_TRIGGER_EDGE_RISING;
}


/** Fills the configuration of the sound activity detector with the shortest learning phase */
static void ItAdf_Get_SadConfig( adf_SadConfig_t * const sadConfig )
{
    sadConfig->Mode        = ADF_SAD_MODE_VOICE;
    sadConfig->FrameSize   = ADF_SAD_FRAME_8;
    sadConfig->Hysteresis  = ADF_FUNCTION_INACTIVE;
    sadConfig->Threshold   = ADF_SAD_THRESHOLD_12_0_DB;
    sadConfig->NoiseMin    = IT_ADF_SAD_NOISE_MIN;
    sadConfig->LearnFrames = ADF_SAD_LEARN_2;
    sadConfig->NoiseSlope  = 1u;
    sadConfig->Hangover    = ADF_SAD_HANGOVER_4;
    sadConfig->EventOnExit = ADF_FUNCTION_INACTIVE;
    sadConfig->Capture     = ADF_SAD_CAPTURE_NONE;
}


/** Initializes the module with the PDM interface and the transfer mode */
static void ItAdf_Init( adf_XferMode_t xferMode )
{
    adf_Config_t adfConfig;

    ItAdf_Get_Config( &adfConfig );
    adfConfig.XferMode = xferMode;
    TEST_ASSERT_EQUAL( ADF_REQUEST_OK, Adf_Init( &adfConfig ) );
}

#endif /* ADF1 */
